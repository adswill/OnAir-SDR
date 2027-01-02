// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Kept (app/state/kept.h): a screen's settings are the same after a restart, only changed ones are written, damaged ones are held in range.
#include "../../app/state/kept.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include "../common/test_util.h"

struct Store : plat::Prefs {
    std::map<std::string, double> n;
    std::map<std::string, std::string> t;
    int writes = 0, flushes = 0;
    double num(const char* k, double d) { const auto i = n.find(k); return i == n.end() ? d : i->second; }
    void put(const char* k, double v) { n[k] = v; writes++; }
    bool has(const char* k) override { return n.count(k) || t.count(k); }
    double getD(const char* k, double d) override { return num(k, d); }
    long getI(const char* k, long d) override { return (long)num(k, (double)d); }
    bool getB(const char* k, bool d) override { return num(k, d) != 0; }
    std::string getS(const char* k, const std::string& d) override { const auto i = t.find(k); return i == t.end() ? d : i->second; }
    void setD(const char* k, double v) override { put(k, v); }
    void setI(const char* k, long v) override { put(k, (double)v); }
    void setB(const char* k, bool v) override { put(k, v); }
    void setS(const char* k, const std::string& v) override { t[k] = v; writes++; }
    std::vector<plat::Channel> getChannels() override { return {}; }
    void setChannels(const std::vector<plat::Channel>&) override {}
    void flush() override { flushes++; }
    std::string setAside() override { return {}; }
};
static Store gStore;
namespace plat { Prefs& prefs() { return gStore; } }

struct Panel {   // as the program starts: the defaults
    bool follow = true; int band = 1; float level = 0.5f; double mhz = 145.0; char groups[8] = "";
    Kept kept;
    bool tick() { return kept.sync({{"follow", &follow}, {"band", &band, 0, 3}, {"level", &level, 0, 2}, {"mhz", &mhz, 1, 6000}, {"groups", groups, sizeof groups}}); }
};

int main() {
    {
        static Panel p;
        CHECK(p.tick() && !p.tick(), "the first tick reads, the next does not");
        CHECK(p.follow && p.band == 1 && p.level == 0.5f && p.mhz == 145.0 && !p.groups[0], "the defaults stay when nothing is saved");
        CHECK(gStore.writes == 0, "%d writes without a change", gStore.writes);
        p.follow = false; p.band = 3; p.level = 1.25f; p.mhz = 433.92; snprintf(p.groups, sizeof p.groups, "12,7");
        p.tick(); p.tick();
        CHECK(gStore.writes == 5 && gStore.flushes == 1, "five changes: %d writes, %d flushes", gStore.writes, gStore.flushes);
        p.band = 2; p.tick();
        CHECK(gStore.writes == 6, "one change writes one setting (%d)", gStore.writes);
    }
    {
        static Panel p;   // the next start
        CHECK(p.tick(), "a new start reads the settings");
        CHECK(!p.follow && p.band == 2 && p.level == 1.25f && p.mhz == 433.92 && !std::strcmp(p.groups, "12,7"), "not as they were left: %d %d %g %g '%s'", p.follow, p.band, p.level, p.mhz, p.groups);
    }
    {
        gStore.n["band"] = 99; gStore.n["level"] = NAN; gStore.n["mhz"] = -5; gStore.t["groups"] = "a text that is far too long";
        static Panel p;
        p.tick();
        CHECK(p.band == 3 && p.level == 0.f && p.mhz == 1.0, "damaged values are not held in range: %d %g %g", p.band, p.level, p.mhz);
        CHECK(std::strlen(p.groups) == 7, "the text does not fit its field");
        const int w = gStore.writes;
        p.tick(); p.tick();
        CHECK(gStore.writes == w, "writes again and again without a change");
    }
    printf(fails ? "kept: FAILED (%d)\n" : "kept: ok\n", fails);
    return fails ? 1 : 0;
}
