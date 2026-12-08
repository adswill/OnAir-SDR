// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// MUSE control signal and transmission curves.
#include "dect2/muse/muse_proto.h"
#include <cmath>
#include <random>
#include <vector>
#include "../common/test_util.h"
using namespace dect2::muse;

int main() {
    std::mt19937 rng(7);
    std::vector<float> frame(kFrameSamples, 128.0f);
    int bad = 0;
    for (int n = 0; n < 200; n++) {
        Control c;
        c.yPhase = rng() % 2; c.hVector = rng() % 16; c.vVector = rng() % 8; c.yFramePhase = rng() % 2; c.cFramePhase = rng() % 2;
        c.sensitivity = rng() % 2; c.edgeOff = rng() % 2; c.motion = rng() % 8; c.still = rng() % 2;
        const int field = n & 1;
        writeControl(frame.data(), field, c);
        if (n % 4 >= 2) {
            // one wrong bit in a group, and the same nibble's group of another copy destroyed
            auto sample = [&](int group, int i) -> float& {
                return frame[(kControlRow[field] + group / 5) * kCols + kControlCol + (group % 5) * 16 + i];
            };
            const int g = rng() % 8, bit = rng() % 8;
            for (int i = 0; i < 2; i++) sample(g, 2 * bit + i) = 255 - sample(g, 2 * bit + i);
            for (int b = 0; b < 8; b++) {
                const float v = rng() & 1 ? 239.0f : 16.0f;
                sample(g + 8, 2 * b) = sample(g + 8, 2 * b + 1) = v;
            }
        }
        const Control r = readControl(frame.data(), field);
        bad += r.yPhase != c.yPhase || r.hVector != c.hVector || r.vVector != c.vVector || r.yFramePhase != c.yFramePhase ||
               r.cFramePhase != c.cFramePhase || r.sensitivity != c.sensitivity || r.edgeOff != c.edgeOff || r.motion != c.motion || r.still != c.still;
    }
    CHECK(bad == 0, "%d of 200 control blocks wrong", bad);

    float worst = 0;
    for (float v = 16; v <= 239; v += 0.5f) {
        worst = std::max(worst, std::fabs(removeGammaY(applyGammaY(v)) - v));
        worst = std::max(worst, std::fabs(removeGammaC(applyGammaC(v)) - v));
        worst = std::max(worst, std::fabs(nlDeemphasis(nlEmphasis(v)) - v));
    }
    CHECK(worst < 0.1f, "curves are not inverses: %.3f levels", worst);
    return testSummary("muse ctrl");
}
