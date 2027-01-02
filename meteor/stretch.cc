#include "meteor/stretch.hh"

#include <fstream>
#include <sstream>

namespace meteor {

NearTable load_near(const std::string& file, std::string& why) {
    why.clear(); std::ifstream f(file); if (!f) { why = file + ": not there: near distances stay as the network gives them"; return {}; }
    NearTable t; int got = 0; std::string l;
    auto bad = [&](const std::string& w) { why = file + ": " + w + ": near distances stay as the network gives them"; return NearTable{}; };
    while (std::getline(f, l)) {
        l = l.substr(0, l.find('#')); std::istringstream s(l); std::string k, rest; if (!(s >> k)) continue;
        int bit = 0; bool ok = true; auto pair = [&](float& a, float& b) { ok = bool(s >> a >> b) && a > 0 && b > a && b <= kFarM; };
        if (k == "start") { bit = 1; for (float& x : t.start) ok = ok && (s >> x) && x >= 1 && x <= Stretch::kMax; }
        else if (k == "things") { bit = 2; pair(t.thing_full, t.thing_none); }
        else if (k == "persons") { bit = 4; pair(t.person_full, t.person_none); }
        if (!bit || (got & bit) || !ok || (s >> rest)) return bad("line '" + l + "'");
        got |= bit;
    }
    return got == 7 ? t : bad("not all of start, things, persons");
}

}  // namespace meteor
