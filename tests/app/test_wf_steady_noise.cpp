// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The waterfall's noise keeps its colour at every window size and zoom (WfView::steadyNoise), and a carrier stays above it.
#include "gfx/wf_view.h"
#include <cmath>
#include <cstdio>
#include <random>

static int fails = 0;
static void check(bool ok, const char* what, double got) {
    if (ok) return;
    fails++;
    printf("FAIL %s: %.1f\n", what, got);
}

constexpr int W = 8192, H = 512, kCarrier = 6000;
constexpr double kDbSpan = 55;   // the automatic range

// noise of one transform a row, a steady carrier 25 dB over it
static std::vector<uint8_t> history(int width, unsigned seed) {
    std::vector<uint8_t> lv((size_t)width * H);
    std::mt19937 random(seed);
    std::exponential_distribution<float> power(1.f);
    for (size_t i = 0; i < lv.size(); i++) {
        const double db = 10 * std::log10(power(random) + 1e-9) + ((int)(i % width) == kCarrier ? 25 : 0);
        lv[i] = (uint8_t)std::clamp(60 + db * 255 / kDbSpan, 1.0, 255.0);
    }
    return lv;
}

struct Seen { double noise = 0, carrier = 0; };
static Seen look(const plt::WfView& v, int carrierPx) {
    Seen s;
    size_t n = 0;
    for (int row = 0; row < v.ring - 1; row++) {
        for (int x = 0; x < v.cols; x++) {
            if (std::abs(x - carrierPx) < 3) continue;
            s.noise += v.px[(size_t)row * v.stride + x] & 255;
            n++;
        }
        if (carrierPx >= 0) s.carrier += (double)(v.px[(size_t)row * v.stride + carrierPx] & 255) / (v.ring - 1);
    }
    s.noise /= (double)n;
    return s;
}

int main() {
    uint32_t lut[256];
    for (uint32_t i = 0; i < 256; i++) lut[i] = i;
    const std::vector<uint8_t> lv = history(W, 1), zoomLv = history(W, 2);
    const std::vector<uint8_t> zoomOk(H, 1);
    plt::WfSrc main;
    main.lv = lv.data(); main.W = W; main.lo = 0; main.hi = 8;
    bool full;
    std::vector<int> dirty;
    double lowest = 1e9, highest = -1e9;
    const auto note = [&](double noise) { lowest = std::min(lowest, noise); highest = std::max(highest, noise); };
    for (const bool lowPass : {false, true}) {
        lowest = 1e9; highest = -1e9;
        for (const int cols : {3000, 2000, 1200, 800, 400})
            for (const int k : {1, 2, 4}) {
                plt::WfView exact, moving;
                exact.steadyNoise = moving.steadyNoise = true;
                exact.mode = moving.mode = lowPass ? plt::WfView::LowPass : 0;
                exact.updateExact(main, nullptr, H, 0, H - 1, H, lut, 1, 0, 8, cols, k, full, dirty);
                const Seen e = look(exact, (int)((kCarrier + 0.5) * cols / W));
                note(e.noise);
                if (!lowPass) check(e.carrier - e.noise > 60, "the carrier stays well above the noise", e.carrier - e.noise);
                moving.update(lv.data(), W, H, 0, H - 1, H, lut, 1, 0, W, cols, k, full, dirty);   // while the view is dragged
                note(look(moving, (int)((long long)kCarrier * cols / W)).noise);
            }
        plt::WfView zoomed;   // zoomed in: a column over several pixels
        zoomed.steadyNoise = true;
        zoomed.mode = lowPass ? plt::WfView::LowPass : 0;
        zoomed.updateExact(main, nullptr, H, 0, H - 1, H, lut, 1, 1, 1.5, 2000, 1, full, dirty);
        if (!lowPass) note(look(zoomed, -1).noise);
        check((highest - lowest) * kDbSpan / 255 < 1.0, lowPass ? "noise reduction on: dB the noise moves" : "dB the noise moves", (highest - lowest) * kDbSpan / 255);
    }
    {   // rows of the zoom history that arrive one by one: the shift is measured once there are enough, then nothing is rebuilt
        std::vector<uint8_t> ok(H, 0);
        plt::WfSrc det = main;
        det.lv = zoomLv.data(); det.ok = ok.data(); det.lo = 2; det.hi = 4; det.useLo = 2; det.useHi = 4;
        plt::WfView v;
        v.steadyNoise = true;
        int rebuilds = 0;
        for (int i = 0; i < 40; i++) {
            const int wr = H - 1 - i;
            ok[(size_t)wr] = 1;
            v.updateExact(main, &det, H, wr, H + i, H, lut, 1, 2.5, 3.5, 1000, 1, full, dirty);
            rebuilds += full;
        }
        check(v.shiftDet.groups == plt::WfView::kSampleGroups, "groups measured in the zoom history", v.shiftDet.groups);
        check(rebuilds <= 6, "rebuilds while the zoom history fills", rebuilds);
    }
    {   // an empty history stays black, and a pan keeps the shift
        plt::WfView v;
        v.steadyNoise = true;
        v.updateExact(main, nullptr, H, 0, H - 1, H, lut, 1, 1, 5, 900, 1, full, dirty);
        const int before = v.shiftMain.levels;
        v.updateExact(main, nullptr, H, 0, H - 1, H, lut, 1, 1.25, 5.25, 900, 1, full, dirty);
        check(v.shiftMain.levels == before, "a pan keeps the shift", v.shiftMain.levels - before);
        const std::vector<uint8_t> none((size_t)W * H, 0);
        plt::WfSrc empty = main;
        empty.lv = none.data();
        plt::WfView e;
        e.steadyNoise = true;
        e.updateExact(empty, nullptr, H, 0, H - 1, H, lut, 1, 0, 8, 900, 1, full, dirty);
        check(look(e, -1).noise == 0, "no data stays black", look(e, -1).noise);
    }
    printf(fails ? "%d failed\n" : "steady noise: all passed\n", fails);
    return fails != 0;
}
