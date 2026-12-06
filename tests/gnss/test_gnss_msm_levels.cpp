// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// RTCM 3 MSM levels 1, 2, 3, 5 and 6 (audit G3-15): each decodes with the layout of its level (RTCM 10403.3), next to the MSM4 and MSM7 of
// test_gnss_rtcm.cpp. A GPS message with two satellites and two signals, every cell present.
#include "dect2/gnss/rtcm3.h"
#include <cmath>
#include <cstdio>
#include <vector>

using namespace dect2::rtcm;
static int fails = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)
#define NEAR(a, b, t) do { const double _a = (a), _b = (b); if (!(std::fabs(_a - _b) <= (t))) { std::printf("FAIL line %d: %s = %.12g, want %.12g\n", __LINE__, #a, _a, _b); fails++; } } while (0)

struct BW {
    std::vector<uint8_t> b; int n = 0;
    void u(uint64_t v, int bits) { for (int i = bits - 1; i >= 0; i--) { if (n % 8 == 0) b.push_back(0); if ((v >> i) & 1u) b.back() |= (uint8_t)(0x80 >> (n % 8)); n++; } }
    void s(int64_t v, int bits) { u((uint64_t)v & ((1ull << bits) - 1), bits); }
};

static std::vector<uint8_t> encode(int level) {
    const int ns = 2, ng = 2, nc = ns * ng;
    const bool hi = level >= 6, rate = level == 5 || level == 7;
    BW w; w.u(1070 + level, 12); w.u(77, 12); w.u(345600000, 30); w.u(0, 1); w.u(0, 3); w.u(0, 7); w.u(0, 2); w.u(0, 2); w.u(0, 1); w.u(0, 3);
    w.u((1ull << 63) | (1ull << 62), 64);                  // satellites 1 and 2
    w.u((1u << 30) | (1u << 17), 32);                      // signals 2 (1C) and 15 (2S)
    for (int i = 0; i < nc; i++) w.u(1, 1);
    for (int i = 0; i < ns; i++) w.u(70 + i, 8);
    if (rate) for (int i = 0; i < ns; i++) w.u(15, 4);
    for (int i = 0; i < ns; i++) w.u(512, 10);              // 0.5 ms
    if (rate) for (int i = 0; i < ns; i++) w.s(-50 + i, 14);
    if (level != 2) for (int c = 0; c < nc; c++) w.s(100 * (c + 1), hi ? 20 : 15);
    if (level != 1) for (int c = 0; c < nc; c++) w.s(3000 * (c + 1), hi ? 24 : 22);
    if (level != 1) for (int c = 0; c < nc; c++) w.u(hi ? 100 : 5, hi ? 10 : 4);
    if (level != 1) for (int c = 0; c < nc; c++) w.u(c & 1, 1);
    if (level >= 4) for (int c = 0; c < nc; c++) w.u(hi ? 16 * 40 : 40, hi ? 10 : 6);
    if (rate) for (int c = 0; c < nc; c++) w.s(200 * (c + 1), 15);
    return w.b;
}

int main() {
    const double ms = 299792458.0 / 1000.0;
    for (int level : {1, 2, 3, 5, 6}) {
        const auto f = frame(encode(level));
        Decoder d; std::vector<Message> out;
        d.feed(f.data(), f.size(), out);
        CHECK(out.size() == 1 && d.stats().unhandled == 0);
        if (out.size() != 1) continue;
        const ObsEpoch& o = out[0].obs;
        CHECK(out[0].kind == MsgKind::Obs && o.msm == level && o.sys == Sys::GPS && o.stationId == 77 && o.sats.size() == 2);
        if (o.sats.size() != 2) continue;
        for (int i = 0; i < 2; i++) {
            const ObsSat& s = o.sats[(size_t)i];
            CHECK(s.sig.size() == 2);
            NEAR(s.roughRangeM, (70 + i + 0.5) * ms, 1e-3);
            for (int j = 0; j < 2 && s.sig.size() == 2; j++) {
                const ObsSignal& g = s.sig[(size_t)j];
                const int c = i * 2 + j;
                const bool hi = level >= 6;
                if (level != 2) NEAR(g.pseudorangeM, s.roughRangeM + 100.0 * (c + 1) * std::ldexp(1.0, hi ? -29 : -24) * ms, 1e-3); else CHECK(std::isnan(g.pseudorangeM));
                if (level != 1) NEAR(g.phaseRangeM, (s.roughRangeM / ms + 3000.0 * (c + 1) * std::ldexp(1.0, hi ? -31 : -29)) * ms, 1e-3); else CHECK(std::isnan(g.phaseRangeM));
                if (level >= 4) NEAR(g.cn0, 40.0, 1e-9); else NEAR(g.cn0, 0.0, 0);
                if (level == 5) NEAR(g.rangeRateMps, -50.0 + i + 0.0001 * 200 * (c + 1), 1e-9); else CHECK(std::isnan(g.rangeRateMps));
            }
        }
    }
    if (fails) { std::printf("%d failure(s)\n", fails); return 1; }
    std::printf("gnss_msm_levels ok\n");
    return 0;
}
