// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The DVB mode catalogue: counts, reference figures, link fit, ranking, the T2-Lite rules and the filter text.
#include "dect2/tv/dvb_modes.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

using namespace dect2::vgen;

static int failures = 0;
#define CHECK(cond, ...)                                          \
    do {                                                          \
        if (!(cond)) {                                            \
            std::printf("FAIL line %d: %s  ", __LINE__, #cond);   \
            std::printf(__VA_ARGS__);                             \
            std::printf("\n");                                    \
            failures++;                                           \
        }                                                         \
    } while (0)

static bool nearly(double a, double b) { return std::fabs(a - b) <= 1e-6 * std::max(1.0, std::fabs(b)); }

static const DvbMode* find(DvbSystem s, const std::string& name) {
    for (const DvbMode& m : dvbModes(s))
        if (modeName(m) == name) return &m;
    return nullptr;
}

static void counts() {
    const size_t want[kNumDvbSystems] = {480, 35600, 7120, 5, 312, 714};
    for (int i = 0; i < kNumDvbSystems; i++) {
        const DvbSystem s = (DvbSystem)i;
        CHECK(dvbModes(s).size() == want[i], "%s has %zu modes", dvbSystemName(s), dvbModes(s).size());
        bool inRange = true;
        for (const DvbMode& m : dvbModes(s))
            for (size_t p = 0; p < modeParams(s).size(); p++)
                inRange &= m.value[p] >= 0 && m.value[p] < (int)modeParams(s)[p].values.size();
        CHECK(inRange, "%s: a value outside its parameter", dvbSystemName(s));
    }
    size_t lite = 0, liteNarrow = 0, s2NoCn = 0;
    for (const DvbMode& m : dvbModes(DvbSystem::T2)) lite += m.value[kT2ProfileParam] == 1;
    for (const DvbMode& m : dvbModes(DvbSystem::T2Narrow)) liteNarrow += m.value[kT2ProfileParam] == 1;
    for (const DvbMode& m : dvbModes(DvbSystem::S2)) s2NoCn += !m.hasCn;
    CHECK(lite == 7040, "%zu Lite modes", lite);
    CHECK(liteNarrow == 1408, "%zu narrow Lite modes", liteNarrow);
    CHECK(s2NoCn == 144, "%zu S2 modes without C/N", s2NoCn);
}

static void references() {
    struct Ref { DvbSystem s; const char* name; double bw, rate; bool hasCn; double cn; };
    const Ref refs[] = {
        {DvbSystem::T, "T-8MHz-2K-GI1/4-QPSK-1/2", 7.6116071428571432, 4.9764705882352942, true, 3.5},
        {DvbSystem::T, "T-8MHz-8K-GI1/4-64-QAM-2/3", 7.608258929, 19.905882353, true, 16.7},
        {DvbSystem::T2, "T2-5MHz-1K-GI1/16-PP4-QPSK-1/2-N", 4.7600446428571432, 4.1872393401805166, true, 1.42},
        {DvbSystem::T2Narrow, "T2-1.7MHz-1K-GI1/16-PP4-QPSK-1/2-N", 1.536958076584507, 1.3520065052625116, true, 1.42},
        {DvbSystem::T2, "T2-8MHz-32KE-GI1/128-PP7-256-QAM-3/5-N", 7.768136161, 36.162504683, true, 16.43},
        {DvbSystem::S, "S-QPSK-1/2", 1.35, 0.92156862745098034, true, 4.145276818377809},
        {DvbSystem::S2, "S2-QPSK-1/4-N-POff-RO0.20", 1.2, 0.49024315173899663, true, -2.35},
        {DvbSystem::S2X, "S2X-QPSK 13/45-N-POff-RO0.20", 1.2, 0.56780547860880271, true, -2.03},
        {DvbSystem::S2X, "S2X-BPSK-S 1/5-VL1-RO0.05", 1.05, 0.073072532, true, -9.9},
        {DvbSystem::S2, "S2-16APSK-3/4-S-POn-RO0.35", 1.35, 2.761633428, false, 0},
        {DvbSystem::T2Narrow, "T2-1.7MHz-8K-GI1/4-PP1-QPSK-1/3-S-Lite", 1.5353814783230633, 0.7114682663884542, false, 0},
        {DvbSystem::T2, "T2-8MHz-16K-GI1/32-PP7-64-QAM-2/5-S-Lite", 7.607700892857143, 16.756556036556038, false, 0},
    };
    for (const Ref& r : refs) {
        const DvbMode* m = find(r.s, r.name);
        CHECK(m, "no mode %s", r.name);
        if (!m) continue;
        CHECK(nearly(m->bwMHz, r.bw), "%s: %.12f MHz", r.name, m->bwMHz);
        CHECK(nearly(m->rateMbps, r.rate), "%s: %.12f Mbit/s", r.name, m->rateMbps);
        CHECK(m->hasCn == r.hasCn, "%s: hasCn %d", r.name, m->hasCn);
        if (r.hasCn) CHECK(nearly(m->cnDb, r.cn), "%s: %.6f dB", r.name, m->cnDb);
    }
    if (const DvbMode* m = find(DvbSystem::T2, "T2-8MHz-16K-GI1/32-PP7-64-QAM-2/5-S-Lite")) {
        const double capacity = fitMode(*m, {1000, 8, 30}).capacityMbps;
        CHECK(nearly(capacity, 4.0), "capped capacity %.6f", capacity);
    }
}

static void fitEdges() {
    const DvbMode* m = find(DvbSystem::T, "T-8MHz-8K-GI1/4-64-QAM-2/3");
    CHECK(m, "no mode for the edge tests");
    if (!m) return;
    const LinkInput exact{m->rateMbps * 1000, m->bwMHz, m->cnDb};
    CHECK(fitMode(*m, exact).ok, "the exact limits pass");
    CHECK(!fitMode(*m, {exact.kbps * 1.001, exact.bwMHz, exact.cnDb}).ok, "too much bitrate");
    CHECK(!fitMode(*m, {exact.kbps, exact.bwMHz * 0.999, exact.cnDb}).ok, "too little bandwidth");
    CHECK(!fitMode(*m, {exact.kbps, exact.bwMHz, exact.cnDb - 0.01}).ok, "too little C/N");
    bool none = true;
    for (int i = 0; i < kNumDvbSystems; i++)
        for (const DvbMode& x : dvbModes((DvbSystem)i)) none &= x.hasCn || !fitMode(x, {1, 1000, 60}).ok;
    CHECK(none, "a mode without a C/N figure passes");
}

static std::string best(DvbSystem s, const LinkInput& link) {
    const auto list = availableModes(s, openFilter(), link);
    return list.empty() ? std::string() : modeName(*list.front().mode);
}

static void ranking() {
    std::string name = best(DvbSystem::T, {19000, 8, 20});
    CHECK(name == "T-6MHz-8K-GI1/32-64-QAM-3/4", "best T: %s", name.c_str());
    name = best(DvbSystem::S2, {2000, 3, 6});
    CHECK(name == "S2-8PSK-3/5-N-POff-RO0.20", "best S2: %s", name.c_str());
    CHECK(best(DvbSystem::T, {1000, 8, 3}).empty(), "nothing in DVB-T at 3 dB");
    CHECK(best(DvbSystem::T2, {1000, 2, 30}).empty(), "no DVB-T2 mode in 2 MHz");
    const auto narrow = availableModes(DvbSystem::T2Narrow, openFilter(), {1000, 1.6, 30});
    CHECK(!narrow.empty() && narrow.front().fit.bwMHz < 1.6, "1.7 MHz carries 1 Mbit/s");
    for (const std::string& v : modeParams(DvbSystem::T2)[0].values) CHECK(v != "1.7 MHz", "DVB-T2 lists 1.7 MHz");
}

static void liteRules() {
    bool base32 = false, base16 = false;
    std::string broken;
    for (const DvbMode& m : dvbModes(DvbSystem::T2)) {
        const bool lite = m.value[kT2ProfileParam] == 1;
        const int fft = m.value[1], gi = m.value[3], pp = m.value[4], mod = m.value[5], cr = m.value[kT2CodeRateParam];
        const bool pp4At32 = fft == 4 && gi == 1 && pp == 3, pp2At16 = fft == 4 && gi == 2 && pp == 1;
        bool ok;
        if (lite) {
            ok = fft != 0 && fft != 5 && pp != 7 && m.value[7] == 1 && cr != 4 && cr != 5 && !(mod == 3 && (cr == 2 || cr == 3)) &&
                 m.capMbps == 4.0 && !pp4At32 && !pp2At16 && !fitMode(m, {5000, 100, 60}).ok;
        } else {
            base32 |= pp4At32;
            base16 |= pp2At16;
            ok = cr < 6 && m.capMbps == 0;
        }
        if (!ok && broken.empty()) broken = modeName(m);
    }
    CHECK(broken.empty(), "a profile rule is broken by %s", broken.c_str());
    CHECK(base32 && base16, "16K 1/32 PP4 and 16K 1/16 PP2 are Base modes");

    const LinkInput easy{1000, 100, 60};
    ModeFilter f = openFilter();
    f[kT2ProfileParam] = 1;
    const auto lite = availableModes(DvbSystem::T2, f, easy);
    CHECK(!lite.empty(), "Lite modes are offered");
    bool onlyLite = true;
    for (const ModeChoice& c : lite) onlyLite &= c.mode->value[kT2ProfileParam] == 1;
    CHECK(onlyLite, "the Profile filter lets a Base mode through");

    f = openFilter();
    f[kT2CodeRateParam] = 6;
    int matching = 0;
    onlyLite = true;
    for (const DvbMode& m : dvbModes(DvbSystem::T2))
        if (matches(m, f)) {
            matching++;
            onlyLite &= m.value[kT2ProfileParam] == 1;
        }
    CHECK(matching > 0 && onlyLite, "rate 1/3 belongs to T2-Lite alone");
    CHECK(availableModes(DvbSystem::T2, f, easy).empty(), "rate 1/3 is never proposed");
}

static void filterStrings() {
    ModeFilter f = openFilter();
    filterFromText(DvbSystem::T2, "4,3,0,6,1,0,0,1", f);
    CHECK(f[0] == 4 && f[3] == 6 && f[7] == 1 && f[kT2ProfileParam] == -1, "eight fields leave the profile open");
    f[kT2ProfileParam] = 1;
    const std::string text = filterText(DvbSystem::T2, f);
    CHECK(text == "4,3,0,6,1,0,0,1,1", "%s", text.c_str());
    ModeFilter back = openFilter();
    filterFromText(DvbSystem::T2, text, back);
    CHECK(back == f, "round trip");
    ModeFilter bad = openFilter();
    filterFromText(DvbSystem::T, "99,-5,x,0", bad);
    CHECK(bad[0] == -1 && bad[1] == -1 && bad[2] == -1 && bad[3] == 0, "%s", filterText(DvbSystem::T, bad).c_str());
}

int main() {
    counts();
    references();
    fitEdges();
    ranking();
    liteRules();
    filterStrings();
    if (failures) std::printf("%d failures\n", failures);
    else std::printf("dvb_modes: ok\n");
    return failures ? 1 : 0;
}
