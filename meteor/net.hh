// net.hh: one compiled network, a fixed number of views per call. The buffers are the backend's own: the C7x reads and
// writes them without a copy on our side.
#pragma once
#include <memory>
#include <string>

#include "meteor/ti_access.hh"

namespace meteor {

class Net {
public:
    virtual ~Net() = default;
    virtual int views() const = 0;                       // per call
    virtual int buffers() const = 0;
    virtual float* input(int buffer, int view) = 0;      // kInputFloats each
    virtual bool run(int buffer) = 0;                    // blocks. One call at a time over ALL networks of the process
    virtual const float* sem(int buffer, int view) const = 0;    // 13 x 36 x 48
    virtual const float* dist(int buffer, int view) const = 0;   // 33 x 36 x 48
    virtual const float* use(int buffer, int view) const = 0;    // use_channels() x 36 x 48
    virtual int use_channels() const = 0;
    virtual std::string error() const = 0;               // of the last run() that failed
};

// A model folder: model.onnx and artifacts/, compiled for the board by TI's tools. nullptr: `error` says why (no such
// library on this computer, wrong shapes, no accelerator). Opens ONNX Runtime and TI's libraries at run time: nothing of
// them is needed to build, and without them the rest of the program works. Warms the network up (some calls).
// The first call takes the accelerator for this process (ti_access.hh); a second process is refused. It can wait for ever in
// TI's library: whoever calls it needs a limit of time.
std::unique_ptr<Net> open_tidl(const std::string& folder, int buffers, std::string& error, const std::string& lock_file = kAcceleratorLock);

}  // namespace meteor
