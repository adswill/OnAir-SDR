// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// NOAA APT anywhere in the box: the receiver's own test signal with the carrier -2500 .. +2500 Hz off the centre (and a Doppler drift) must
// give the same picture as at exact tuning (correlation with the generator's pixels); controls: noise only and a steady carrier give no
// picture lines; exact tuning stays as good as before.
#include "dect2/wxsat/wxsat_gen.h"
#include "dect2/wxsat/wxsat_proto.h"
#include "dect2/wxsat/wxsat_rx.h"
#include "dect2/wxsat/wxsat_tel.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

namespace {

constexpr double kRate = 960e3;

// picture correlation over the decoded lines (best line-number offset of the 64-line test picture); -1: fewer than 12 lines
double correlation(const WxsatTelemetry& t) {
    std::vector<const WxLine*> ls;
    if (t.image) for (const auto& l : t.image->line) if (l && (int)l->px.size() >= 2080) ls.push_back(l.get());
    if (ls.size() < 12) return -1;
    double best = -1;
    for (int off = 0; off < 64; off++) {
        double n = 0, sx = 0, sy = 0, sxx = 0, syy = 0, sxy = 0;
        for (size_t k = 1; k < ls.size(); k++)
            for (int seg = 0; seg < 2; seg++)
                for (int x = 0; x < 909; x += 3) {
                    const double r = wxsat::wxTestPixel(seg, x, ls[k]->idx + off), y = ls[k]->px[(size_t)((seg ? 1126 : 86) + x)];
                    n++; sx += r; sy += y; sxx += r * r; syy += y * y; sxy += r * y;
                }
        const double d = std::sqrt((n * sxx - sx * sx) * (n * syy - sy * sy));
        if (d > 0) best = std::max(best, (n * sxy - sx * sy) / d);
    }
    return best;
}

WxsatTelemetry runBuf(WxsatReceiver& rx, const std::vector<cf32>& blk, int blocks, WxsatGenerator* gen) {
    std::vector<cf32> buf = blk;
    WxsatTelemetry t;
    uint64_t seq = 0;
    for (int i = 0; i < blocks; i++) {
        if (gen) gen->generate(buf.data(), buf.size());
        rx.feed(buf.data(), buf.size());
        if (rx.telemetry(t, seq)) seq = t.seq;
    }
    rx.flush();
    if (rx.telemetry(t, seq)) seq = t.seq;
    return t;
}

} // namespace

int main() {
    const int blocks = (int)(14 * kRate / 65536);
    for (double cfo : {0.0, -2500.0, -1500.0, -500.0, 500.0, 1500.0, 2500.0}) {
        WxsatGenConfig g; g.profile = kWxApt; g.rate = kRate; g.snrDb = 25; g.cfoHz = cfo; g.driftHzPerS = (cfo != 0 ? 20 : 0); g.seed = 5;
        WxsatGenerator gen(g);
        WxsatReceiver rx(kWxApt);
        rx.configure(kRate);
        const WxsatTelemetry t = runBuf(rx, std::vector<cf32>(65536), blocks, &gen);
        const double c = correlation(t);
        printf("APT carrier %+6.0f Hz: lines %llu, correlation %.3f\n", cfo, (unsigned long long)t.lines, c);
        CHECK(c > 0.95, "carrier %+.0f Hz: correlation %.3f (lines %llu)", cfo, c, (unsigned long long)t.lines);
    }
    {   // controls: noise only, and a steady carrier (an unmodulated FM carrier is a flat discriminator output), give no picture lines
        std::mt19937 rng(9);
        std::normal_distribution<float> nd(0.f, 1.f);
        for (int kind = 0; kind < 2; kind++) {
            WxsatReceiver rx(kWxApt);
            rx.configure(kRate);
            std::vector<cf32> buf(65536);
            double ph = 0;
            WxsatTelemetry t;
            uint64_t seq = 0;
            for (int i = 0; i < blocks; i++) {
                for (auto& v : buf) {
                    ph += 2 * 3.141592653589793 * 1800.0 / kRate;
                    const cf32 c = kind ? cf32((float)std::cos(ph), (float)std::sin(ph)) : cf32(0.f, 0.f);
                    v = c + (kind ? 0.05f : 1.f) * cf32(nd(rng), nd(rng));
                }
                rx.feed(buf.data(), buf.size());
                if (rx.telemetry(t, seq)) seq = t.seq;
            }
            rx.flush();
            if (rx.telemetry(t, seq)) seq = t.seq;
            printf("APT control %s: lines %llu\n", kind ? "steady carrier" : "noise", (unsigned long long)t.lines);
            CHECK(correlation(t) < 0.5, "%s: a picture", kind ? "steady carrier" : "noise");
        }
    }
    return testSummary("wxsat_apt_tune");
}
