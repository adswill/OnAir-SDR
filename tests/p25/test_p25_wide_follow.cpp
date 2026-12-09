// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The whole-span bank in follow-only mode, as the P25 trunking follower runs it when whole-span decoding is off: two P25 carriers in one capture,
// the bank starts a decoder only for a frequency the follower asked for. No grant: no decoder. One granted carrier: exactly one decoder, on it.
// Follow-only off: both carriers get a decoder.
#include "dect2/engine/modes.h"
#include "dect2/engine/mode_synth.h"
#include "dect2/engine/wide_modes.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

int main() {
    const double fs = 2.4e6, centre = 419.2e6;
    const int kP25 = 51;   // the active standard of P25 Phase 1 (its generator is the engine mode above it)
    const ModeTuning* mt = modeTuning(kP25 + 1);
    const double off = mt ? -mt->tuneOffsetHz : 0;
    const double hz[2] = {-87500.0 + off, 62500.0 + off};
    const float lvl[2] = {1.f, 0.6f};

    std::unique_ptr<ModeSynth> g[2];
    for (int k = 0; k < 2; k++) {
        SynthConfig c;
        c.mode = kP25 + 1;
        c.snrDb = 35;
        c.cfoHz = hz[k] - off;
        g[k] = makeModeSynth(kP25 + 1, c, fs);
        if (!g[k]) { CHECK(false, "no P25 generator"); return testSummary("p25 wide follow"); }
    }

    WideModes wm;
    wm.configure(kP25, fs, off);
    wm.setCenterHz(centre);
    RxTelemetry t;
    uint64_t seq = 0;
    const size_t blk = (size_t)(fs * 0.1);
    std::vector<cf32> sum(blk), tmp(blk);
    int best[2];   // the best state the row of each carrier reached in a run (-1: no row)

    auto run = [&](double secs) {
        size_t peak = 0;
        best[0] = best[1] = -1;
        for (double s = 0; s < secs; s += 0.1) {
            std::fill(sum.begin(), sum.end(), cf32(0, 0));
            for (int k = 0; k < 2; k++) {
                g[k]->generate(tmp.data(), blk);
                for (size_t i = 0; i < blk; i++) sum[i] += tmp[i] * lvl[k];
            }
            wm.feed(kP25, sum.data(), blk);
            peak = std::max(peak, wm.liveCount(kP25));
            wm.telemetry(kP25, t, seq);
            for (const auto& r : t.wide)
                for (int k = 0; k < 2; k++)
                    if (r.active && std::fabs(r.hz - hz[k]) < 2000) best[k] = std::max(best[k], r.state);
        }
        return peak;
    };

    wm.setFollowOnly(true, {});
    const size_t none = run(5);
    CHECK(none == 0, "no call granted: %zu decoders ran", none);

    wm.setFollowOnly(true, {centre + hz[1]});
    const size_t one = run(10);
    CHECK(one == 1, "one carrier granted: %zu decoders ran", one);
    CHECK(best[1] >= 1, "the granted carrier: %s", best[1] < 0 ? "no decoder" : "did not lock");
    CHECK(best[0] < 0, "the carrier nobody asked for got a row");

    wm.setFollowOnly(false, {});
    const size_t all = run(10);
    CHECK(all == 2, "follow-only off: %zu decoders ran", all);
    CHECK(best[0] >= 0 && best[1] >= 0, "follow-only off: rows for both carriers (%d, %d)", best[0], best[1]);

    printf("follow only: none %zu, one %zu, off %zu\n", none, one, all);
    return testSummary("p25 wide follow");
}
