// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// NOAA APT through the engine as the app runs it: the synthetic source plays the test signal at the mode's tuning, and the decoded
// picture must be the test picture (correlation of image A and B with the generator's pixels).
#include "dect2/engine/engine.h"
#include "dect2/wxsat/wxsat_proto.h"
#include "dect2/wxsat/wxsat_rx.h"
#include "dect2/wxsat/wxsat_tel.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <thread>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

int main() {
    const ModeTuning mt = wxsatTuning(kWxApt);
    Engine e;
    DeviceInfo dev;
    TuneSettings t;
    t.centerHz = mt.defMhz * 1e6;
    t.bandwidthMhz = mt.bandwidthMhz;
    t.sampleRate = mt.sampleRate;
    t.synth.mode = mt.stdMode;
    t.synth.snrDb = 30;
    t.synth.pace = 8.0;
    FileOptions fo;
    e.setStandard(mt.stdMode);
    CHECK(e.start(dev, t, fo), "engine start");
    RxTelemetry rx;
    uint64_t seq = 0;
    const auto t0 = std::chrono::steady_clock::now();
    while (std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() < 30.0) {
        if (e.latestRx(rx, seq)) seq = rx.seq;
        if (rx.wxsat.lines >= 24) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    e.stop();
    std::vector<const WxLine*> ls;
    if (rx.wxsat.image)
        for (const auto& l : rx.wxsat.image->line) if (l && (int)l->px.size() >= 2080) ls.push_back(l.get());
    CHECK(ls.size() >= 12, "%zu lines", ls.size());
    // the decoder numbers lines from its first one: take the picture line offset that matches best (the test picture repeats every 64 lines)
    double best = -1;
    for (int off = 0; off < 64 && ls.size() >= 12; off++) {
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
    printf("  %zu lines, picture correlation %.3f\n", ls.size(), best);
    CHECK(best > 0.95, "picture correlation %.3f", best);
    return testSummary("wxsat_apt_engine");
}
