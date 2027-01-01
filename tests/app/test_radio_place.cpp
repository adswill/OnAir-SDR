// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A location per network radio (#1056): the real settings store (app/state/rx_prefs.cpp) over a store in memory.
#include "../../app/platform/platform.h"
#include "../../app/state/radio_place.h"
#include "../../app/state/rx_own_prefs.h"
#include "../../app/state/streamer_keys.h"
#include <cstdio>
#include <map>

namespace {
struct Mem : plat::Prefs {
    std::map<std::string, double> d; std::map<std::string, long> i; std::map<std::string, bool> b; std::map<std::string, std::string> s;
    bool has(const char* k) override { return d.count(k) || i.count(k) || b.count(k) || s.count(k); }
    double getD(const char* k, double x) override { return d.count(k) ? d[k] : x; }
    long getI(const char* k, long x) override { return i.count(k) ? i[k] : x; }
    bool getB(const char* k, bool x) override { return b.count(k) ? b[k] : x; }
    std::string getS(const char* k, const std::string& x) override { return s.count(k) ? s[k] : x; }
    void setD(const char* k, double v) override { d[k] = v; }
    void setI(const char* k, long v) override { i[k] = v; }
    void setB(const char* k, bool v) override { b[k] = v; }
    void setS(const char* k, const std::string& v) override { s[k] = v; }
    std::vector<plat::Channel> getChannels() override { return {}; }
    void setChannels(const std::vector<plat::Channel>&) override {}
    std::string setAside() override { return ""; }
};
Mem gMem;
int gBad = 0;
void check(bool ok, const char* what) { printf("%s %s\n", ok ? "ok  " : "FAIL", what); if (!ok) gBad++; }
}
namespace plat { Prefs& basePrefs() { return gMem; } }

int main() {
    plat::Prefs& p = plat::prefs();
    p.setD("adsbLat", 54.9); p.setD("adsbLon", 23.9); p.setD("rxAltM", 80);

    const std::string kiwi = radioplace::placeOf("radio.kiwisdr.host a:8073", ""), srvA = radioplace::placeOf("radio.onair-server.h:1", "RTL-SDR 1"), srvB = radioplace::placeOf("radio.onair-server.h:1", "HackRF One");
    check(kiwi != srvA && srvA != srvB && srvA.find(' ') == std::string::npos, "every radio has a location of its own, two behind one server too");
    check(radioplace::placeOf("", "x").empty(), "no radio, no location");

    plat::setRadioPlace(kiwi);
    check(!p.has("adsbLat") && !p.has("adsbLon"), "a remote radio without a location says 'not set', not the station's");
    p.setD("adsbLat", -33.5); p.setD("adsbLon", 151.2); p.setD("rxAltM", 12); p.setB("adsbLocCleared", false);
    check(p.getD("adsbLat", 0) == -33.5 && p.getD("rxAltM", 0) == 12, "its location reads back");
    p.setI("fmStepKhz", 50);
    check(gMem.i.count("fmStepKhz") == 1, "every other setting stays where it was");

    plat::gPrefRx = 2;
    check(p.getD("adsbLat", 0) == 54.9, "another receiver on a local radio keeps the station's location");
    plat::setRadioPlace(srvA);
    p.setD("adsbLat", 10);
    plat::setRadioPlace(srvB);
    check(!p.has("adsbLat"), "the other radio of the same server does not get it");
    plat::gPrefRx = 1;
    check(p.getD("adsbLat", 0) == -33.5, "the first receiver still has its own");

    gMem.b["streamerMode"] = true;
    check(!p.has("adsbLat") && p.getD("adsbLat", 0) == 0, "Streamer mode hides it as well");
    gMem.b["streamerMode"] = false;
    check(streamer::keyClass((kiwi + ".lat").c_str()) == streamer::KeyClass::Location, "a stored location counts as a location");

    plat::setRadioPlace("");
    check(p.getD("adsbLat", 0) == 54.9 && p.getD("adsbLon", 0) == 23.9 && p.getD("rxAltM", 0) == 80, "the station's location is untouched");

    {   // what every receiver keeps for itself: RX 2 never writes over RX 1's
        RxOwnPrefs one(p, 1);
        one.setD("wfMin", -90); one.setI("fmDeemph", 75); one.setS("vfoRows", "r1"); one.setD("freqMhz", 100.1);
        plat::gPrefRx = 2;
        RxOwnPrefs two(p, 2);
        check(two.has("wfMin") && two.getD("wfMin", 0) == -90 && two.getI("fmDeemph", 0) == 75, "a new receiver starts with RX 1's settings");
        check(!two.has("freqMhz"), "but not with its frequency");
        two.setD("wfMin", -120); two.setI("fmDeemph", 50); two.setS("vfoRows", "r2"); two.setD("freqMhz", 433.9);
        check(two.getD("wfMin", 0) == -120 && two.getS("vfoRows", "") == "r2", "RX 2 reads its own back");
        check(p.getD("freqMhz", 0) == 433.9 && gMem.d.count("rx2_rx2_freqMhz") == 0, "the keys that had a prefix already keep their names");
        plat::gPrefRx = 1;
        check(one.getD("wfMin", 0) == -90 && one.getI("fmDeemph", 0) == 75 && one.getS("vfoRows", "") == "r1" && p.getD("freqMhz", 0) == 100.1, "RX 1's settings are untouched");
    }
    printf(gBad ? "%d failed\n" : "all passed\n", gBad);
    return gBad ? 1 : 0;
}
