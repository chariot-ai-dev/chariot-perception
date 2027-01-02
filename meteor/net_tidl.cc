// The network on the C7x: ONNX Runtime's C API with TI's execution provider, both opened with dlopen.
#include "meteor/net.hh"

#include <dlfcn.h>

#include <cstring>
#include <mutex>
#include <vector>

#include "meteor/cells.hh"
#include "meteor/view_maker.hh"
#include "onnxruntime_c_api.h"

namespace meteor {
namespace {

struct Libs {
    const OrtApi* api = nullptr; OrtEnv* env = nullptr; std::string error;
    // The provider's options are a table it fills itself; only its size matters here (24 pairs of 2 x 512 bytes and a
    // count): this block is larger.
    struct alignas(16) Options { unsigned char b[65536]; };
    OrtStatus* (*init)(Options*) = nullptr; OrtStatus* (*set)(Options*, const char*, const char*) = nullptr;
    OrtStatus* (*append)(OrtSessionOptions*, const Options*) = nullptr;
    void* (*shm_alloc)(int32_t align, int32_t size) = nullptr; void (*shm_free)(void*) = nullptr;

    explicit Libs(const std::string& lock_file) {
        void* rt = open("libonnxruntime.so.1"); void* vx = rt ? open("libvx_tidl_rt.so") : nullptr;     // TI's own build of the first: it has the provider's functions and loads the provider itself
        if (!vx) return;
        const OrtApiBase* (*base)() = nullptr;
        if (!sym(rt, "OrtGetApiBase", base) || !sym(rt, "OrtSessionOptionsInitialize_Tidl", init) || !sym(rt, "OrtSessionOptionsSet_Tidl", set) ||
            !sym(rt, "OrtSessionOptionsAppendExecutionProvider_Tidl", append) || !sym(vx, "TIDLRT_allocSharedMem", shm_alloc) || !sym(vx, "TIDLRT_freeSharedMem", shm_free)) return;
        if (error = take_accelerator(lock_file); !error.empty()) return;
        const OrtApi* a = base()->GetApi(ORT_API_VERSION);
        if (!a) { error = std::string("ONNX Runtime ") + base()->GetVersionString() + " is older than this program needs"; return; }
        if (OrtStatus* s = a->CreateEnv(ORT_LOGGING_LEVEL_WARNING, "meteor", &env)) { error = a->GetErrorMessage(s); a->ReleaseStatus(s); return; }
        api = a;
    }
    void* open(const char* n) { void* h = dlopen(n, RTLD_NOW | RTLD_GLOBAL); if (!h) error = dlerror(); return h; }
    template <class F> bool sym(void* h, const char* n, F& f) { f = reinterpret_cast<F>(dlsym(h, n)); if (!f) error = std::string("no ") + n; return f; }
};
// kept until the process ends: TI's library does not survive being closed and opened again
Libs& libs(const std::string& lock_file) { static Libs* l = new Libs(lock_file); return *l; }

class TidlNet final : public Net {
public:
    explicit TidlNet(const std::string& lock_file) : l_(libs(lock_file)) {}
    ~TidlNet() override {
        const OrtApi* a = l_.api;
        for (auto& b : b_) { if (b.io) a->ReleaseIoBinding(b.io); for (OrtValue* v : b.values) a->ReleaseValue(v); }
        for (auto& b : b_) for (void* p : b.shm) l_.shm_free(p);      // before the session: with the last one TI's library closes its memory
        if (session_) a->ReleaseSession(session_);
        if (so_) a->ReleaseSessionOptions(so_);
        if (mem_) a->ReleaseMemoryInfo(mem_);
    }
    bool open(const std::string& dir, int buffers) {
        const OrtApi* a = l_.api; if (!a) return fail(l_.error);
        auto opt = std::make_unique<Libs::Options>(); std::memset(opt.get(), 0, sizeof *opt);
        if (!ok(a->CreateSessionOptions(&so_)) || !ok(a->SetIntraOpNumThreads(so_, 1)) || !ok(a->SetInterOpNumThreads(so_, 1)) ||
            !ok(l_.init(opt.get())) || !ok(l_.set(opt.get(), "artifacts_folder", (dir + "/artifacts").c_str())) || !ok(l_.set(opt.get(), "debug_level", "0")) ||
            !ok(l_.append(so_, opt.get())) || !ok(a->CreateSession(l_.env, (dir + "/model.onnx").c_str(), so_, &session_)) ||
            !ok(a->CreateCpuMemoryInfo(OrtArenaAllocator, OrtMemTypeDefault, &mem_))) return false;
        OrtAllocator* al = nullptr; size_t ni = 0, no = 0;
        if (!ok(a->GetAllocatorWithDefaultOptions(&al)) || !ok(a->SessionGetInputCount(session_, &ni)) || !ok(a->SessionGetOutputCount(session_, &no))) return false;
        if (ni != 1 || no != 3) return fail("the model has " + std::to_string(ni) + " inputs and " + std::to_string(no) + " outputs, not 1 and 3");
        std::vector<int64_t> in; std::string in_name;
        if (!shape(0, true, al, in, in_name)) return false;
        if (in.size() != 4 || in[0] < 1 || in[0] > 8 || in[1] != 3 || in[2] != 288 || in[3] != 384) return fail("the model's input is not views x 3 x 288 x 384");
        views_ = int(in[0]); b_.resize(size_t(buffers));
        for (auto& b : b_) {
            if (!ok(a->CreateIoBinding(session_, &b.io)) || !tensor(b, in, &b.in) || !ok(a->BindInput(b.io, in_name.c_str(), b.values.back()))) return false;
            for (size_t i = 0; i < 3; ++i) {
                std::vector<int64_t> s; std::string n; if (!shape(i, false, al, s, n)) return false;
                float** to = n == "sem" ? &b.sem : n == "depth" ? &b.dist : n == "gu" ? &b.use : nullptr;
                if (!to || *to) return fail("unexpected output '" + n + "'");
                const int64_t want = n == "sem" ? kSemOut : n == "depth" ? kDistOut : 0;
                if (s.size() != 4 || s[0] != views_ || s[2] != kCellsH || s[3] != kCellsW || (want ? s[1] != want : s[1] < 1 || s[1] > kUseMax)) return fail("output '" + n + "' has another shape");
                if (!want) use_ch_ = int(s[1]);
                if (!tensor(b, s, to) || !ok(a->BindOutput(b.io, n.c_str(), b.values.back()))) return false;
            }
        }
        for (int i = 0; i < 2 * buffers; ++i) { std::memset(b_[size_t(i % buffers)].in, 0, size_t(views_) * kInputFloats * 4); if (!run(i % buffers)) return false; }
        return true;
    }
    int views() const override { return views_; }
    int buffers() const override { return int(b_.size()); }
    float* input(int b, int v) override { return b_[size_t(b)].in + size_t(v) * kInputFloats; }
    bool run(int b) override { static std::mutex one; std::lock_guard<std::mutex> g(one); return ok(l_.api->RunWithBinding(session_, nullptr, b_[size_t(b)].io)); }
    const float* sem(int b, int v) const override { return b_[size_t(b)].sem + size_t(v) * kSemOut * kCells; }
    const float* dist(int b, int v) const override { return b_[size_t(b)].dist + size_t(v) * kDistOut * kCells; }
    const float* use(int b, int v) const override { return b_[size_t(b)].use + size_t(v) * size_t(use_ch_) * kCells; }
    int use_channels() const override { return use_ch_; }
    std::string error() const override { return error_; }

private:
    struct Buffer { OrtIoBinding* io = nullptr; std::vector<OrtValue*> values; std::vector<void*> shm; float *in = nullptr, *sem = nullptr, *dist = nullptr, *use = nullptr; };
    bool fail(const std::string& e) { error_ = e; return false; }
    bool ok(OrtStatus* s) { if (!s) return true; error_ = l_.api->GetErrorMessage(s); l_.api->ReleaseStatus(s); return false; }
    bool shape(size_t i, bool in, OrtAllocator* al, std::vector<int64_t>& s, std::string& name) {
        const OrtApi* a = l_.api; char* n = nullptr;
        if (!ok(in ? a->SessionGetInputName(session_, i, al, &n) : a->SessionGetOutputName(session_, i, al, &n))) return false;
        name = n; al->Free(al, n);
        OrtTypeInfo* t = nullptr; if (!ok(in ? a->SessionGetInputTypeInfo(session_, i, &t) : a->SessionGetOutputTypeInfo(session_, i, &t))) return false;
        const OrtTensorTypeAndShapeInfo* x = nullptr; ONNXTensorElementDataType e = ONNX_TENSOR_ELEMENT_DATA_TYPE_UNDEFINED; size_t d = 0;
        bool r = ok(a->CastTypeInfoToTensorInfo(t, &x)); if (r && !x) r = fail(name + " is no tensor");
        r = r && ok(a->GetTensorElementType(x, &e)) && ok(a->GetDimensionsCount(x, &d)); if (r) { s.resize(d); r = ok(a->GetDimensions(x, s.data(), d)); }
        a->ReleaseTypeInfo(t); return r && (e == ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT || fail(name + " is not float"));
    }
    bool tensor(Buffer& b, const std::vector<int64_t>& s, float** p) {
        size_t n = 4; for (int64_t d : s) n *= size_t(d);
        void* m = l_.shm_alloc(64, int32_t(n)); if (!m) return fail("no shared memory");
        b.shm.push_back(m); std::memset(m, 0, n); *p = static_cast<float*>(m); OrtValue* v = nullptr;
        if (!ok(l_.api->CreateTensorWithDataAsOrtValue(mem_, m, n, s.data(), s.size(), ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT, &v))) return false;
        b.values.push_back(v); return true;
    }
    Libs& l_; OrtSessionOptions* so_ = nullptr; OrtSession* session_ = nullptr; OrtMemoryInfo* mem_ = nullptr;
    std::vector<Buffer> b_; int views_ = 0, use_ch_ = 0; std::string error_;
};
}  // namespace

std::unique_ptr<Net> open_tidl(const std::string& folder, int buffers, std::string& error, const std::string& lock_file) {
    auto n = std::make_unique<TidlNet>(lock_file);
    if (buffers < 1 || !n->open(folder, buffers)) { error = buffers < 1 ? "no buffers asked for" : n->error(); return nullptr; }
    if (!ti_maps_given()) { error = "TI's library maps physical memory by itself: this program does not export appMemMap"; return nullptr; }
    return n;
}

}  // namespace meteor
