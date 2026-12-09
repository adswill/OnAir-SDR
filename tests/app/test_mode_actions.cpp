// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The fine-frequency snap of Auto setup (app/ui/kit/mode_actions_logic.h).
#include "../../app/ui/kit/mode_actions_logic.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

namespace {
int failures = 0;
void check(bool ok, const char* what) {
    if (!ok) { std::printf("FAIL: %s\n", what); failures++; }
}
constexpr int kBins = 8192;
constexpr double kRate = 1e6;
constexpr double kBinHz = kRate / kBins;

std::vector<float> noise() {
    std::srand(7);
    std::vector<float> f(kBins);
    for (auto& v : f) v = -90.f + 2.f * (float)std::rand() / (float)RAND_MAX;
    return f;
}
int binOf(double hz) { return (int)std::lround(hz / kBinHz) + kBins / 2; }
void addSignal(std::vector<float>& f, double hz) {
    const int c = binOf(hz);
    f[c] = -40.f; f[c - 1] = -43.f; f[c + 1] = -43.f;
}
bool near(double got, double want, double tol) { return std::fabs(got - want) <= tol; }
}

int main() {
    using namespace modeactions;
    double hz = 0;
    {
        auto f = noise(); addSignal(f, 7000);
        check(refineOffsetHz(f, kRate, 0, 20e3, &hz) && near(hz, 7000, 250), "signal 7 kHz off");
    }
    {
        auto f = noise(); addSignal(f, -12000);
        check(refineOffsetHz(f, kRate, -10e3, 10e3, &hz) && near(hz, -12000, 250), "tuned -10 kHz, signal at -12 kHz");
    }
    check(!refineOffsetHz(noise(), kRate, 0, 20e3, &hz), "noise only");
    {
        auto f = noise(); addSignal(f, 40000);
        check(!refineOffsetHz(f, kRate, 0, 20e3, &hz), "signal outside the window");
    }
    {
        auto f = noise(); addSignal(f, 100);
        check(refineOffsetHz(f, kRate, 0, 5e3, &hz) && near(hz, 100, 250), "signal at 100 Hz");
    }
    check(!refineOffsetHz(std::vector<float>(8, -50.f), kRate, 0, 5e3, &hz), "tiny frame");
    {
        auto f = noise(); addSignal(f, 0);
        check(!refineOffsetHz(f, kRate, 0, 100, &hz), "window under three bins");
    }
    {   // flat digital signal, 149 bins wide, with one bin sticking out near the upper edge
        auto f = noise();
        const int c = binOf(3000);
        for (int i = c - 74; i <= c + 74; ++i) f[i] = -50.f;
        f[c + 70] = -46.f;
        check(refineOffsetHz(f, kRate, 0, 25e3, &hz) && near(hz, 3000, 400), "flat digital signal");
    }
    {   // two humps at +-16 bins with a dip between them
        auto f = noise();
        const int c = binOf(1000);
        for (int i = c - 18; i <= c + 18; ++i) f[i] = -60.f;
        for (int i = -18; i <= -14; ++i) f[c + i] = -52.f;
        for (int i = 14; i <= 18; ++i) f[c + i] = -51.f;
        check(refineOffsetHz(f, kRate, 0, 5e3, &hz) && near(hz, 1000, 300), "two-humped signal");
    }
    check(snapWindowHz(0.25) <= 25e3, "window of 250 kHz capped");
    check(snapWindowHz(8.0) == 0 && snapWindowHz(2.4) == 0, "wide captures get no window");
    check(snapWindowHz(0.012) >= 2e3, "narrow capture has a minimum window");
    check(snapWindowHz(0) == 0, "zero bandwidth");

    if (failures) return 1;
    std::printf("mode_actions ok\n");
    return 0;
}
