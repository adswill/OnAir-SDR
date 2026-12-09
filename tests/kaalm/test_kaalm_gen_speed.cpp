// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KAAL-M generation speed: seconds of broadcast produced per second of wall time, per profile, and the check that the default
// profile generates faster than real time. KAALM_SPEED_SECONDS sets the audio length (default 12 s).
#include "dect2/kaalm/generator.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>

using namespace dect2::kaalm;

static std::vector<float> tone(double seconds, int ch) {
    const size_t n = (size_t)(seconds * 48000);
    std::vector<float> x(n * ch);
    for (size_t i = 0; i < n; i++)
        for (int c = 0; c < ch; c++) x[i * ch + c] = (float)(0.3 * std::sin(0.031 * i * (1 + c)) * (0.6 + 0.4 * std::sin(0.0002 * i)));
    return x;
}

int main() {
    const double sec = std::getenv("KAALM_SPEED_SECONDS") ? std::atof(std::getenv("KAALM_SPEED_SECONDS")) : 12.0;
    int fail = 0;
    for (ProfileId id : allProfiles()) {
        if (!profileById(id).available) continue;   // width variants over the width cap are listed but cannot be generated
        Generator g;
        g.setProfile(id);
        for (int s = 0; s < g.profile().slots; s++) {
            SlotInput in;
            in.channels = id == ProfileId::Stereo1x72 ? 2 : 1;
            in.pcm = tone(sec, in.channels);
            g.setSlot(s, in);
        }
        const std::vector<float> x = g.render();
        printf("  %-20s %6.1f s of signal in %6.2f s: %5.1fx real time\n", g.profile().name, g.stats().audioSeconds, g.stats().wallSeconds,
               g.stats().realtimeFactor);
        if (x.empty() || !(g.stats().realtimeFactor > 1.0)) { printf("FAIL %s not faster than real time\n", g.profile().name); fail++; }
    }
    printf(fail ? "FAILED\n" : "ok\n");
    return fail ? 1 : 0;
}
