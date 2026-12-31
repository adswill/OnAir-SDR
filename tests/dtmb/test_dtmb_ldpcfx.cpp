// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The fixed point DTMB LDPC decoder (ARM, x86-64 with AVX2) against the float one on the same noisy words, across the waterfall of the three rates (issue #758):
// it must not lose more frames. It also decodes the same words with the LLRs scaled far down and far up. Without a fixed point path there is
// nothing to compare.
#include "dect2/dtmb/dtmb_ldpc.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
#include <vector>

using namespace dect2::dtmb;

int main() {
    if (!LdpcCode::Decoder::hasFixedPoint()) {
        printf("no fixed point decoder on this processor: nothing to compare\n");
        return 0;
    }
    constexpr int kMaxIter = 60;
    const double db[3][4] = {{1.7, 1.9, 2.1, 2.4}, {1.8, 2.0, 2.2, 2.6}, {2.8, 3.0, 3.2, 3.6}};
    const int words[4] = {500, 800, 1200, 1500};
    int failures = 0;
    long totalFloat = 0, totalFixed = 0;
    for (int r = 0; r < 3; r++) {
        const LdpcCode& code = ldpcCode((Rate)r);
        LdpcCode::Decoder ref(code), fx(code);
        ref.setFixedPoint(false);
        const size_t k = (size_t)code.infoBits();
        for (int p = 0; p < 4; p++) {
            std::mt19937 rng(9000u + (unsigned)(r * 10 + p));
            std::normal_distribution<float> nd(0.f, 1.f);
            const double es = (double)k / kLdpcSent * std::pow(10.0, db[r][p] / 10);
            const float sigma = (float)std::sqrt(1.0 / (2 * es));
            std::vector<uint8_t> info(k), sent(kLdpcSent), out(k);
            std::vector<float> llr(kLdpcSent), scaled(kLdpcSent);
            int lostFloat = 0, lostFixed = 0, wrong = 0, lostScaled[2] = {0, 0}, lostPlainForScaled = 0;
            long itFloat = 0, itFixed = 0;
            for (int w = 0; w < words[p]; w++) {
                for (auto& x : info) x = (uint8_t)(rng() & 1);
                code.encode(info.data(), sent.data());
                for (int i = 0; i < kLdpcSent; i++) llr[(size_t)i] = 2.f * ((sent[(size_t)i] ? -1.f : 1.f) + sigma * nd(rng)) / (sigma * sigma);
                auto lost = [&](LdpcCode::Decoder& d, const float* in, long* it) {
                    const auto res = d.decode(in, out.data(), kMaxIter);
                    const bool same = std::memcmp(out.data(), info.data(), k) == 0;
                    if (it) *it += res.iterations;
                    if (res.ok && !same) wrong++;
                    return (!res.ok || !same) ? 1 : 0;
                };
                lostFloat += lost(ref, llr.data(), &itFloat);
                const int plain = lost(fx, llr.data(), &itFixed);
                lostFixed += plain;
                if (w < 100) {
                    lostPlainForScaled += plain;
                    const float s[2] = {0.002f, 25.f};
                    for (int j = 0; j < 2; j++) {
                        for (int i = 0; i < kLdpcSent; i++) scaled[(size_t)i] = llr[(size_t)i] * s[j];
                        lostScaled[j] += lost(fx, scaled.data(), nullptr);
                    }
                }
            }
            printf("rate %s %.1f dB, %d words: lost float %d fixed %d; iterations %.1f / %.1f; first 100 lost %d, scaled down %d up %d\n", rateName((Rate)r), db[r][p], words[p],
                   lostFloat, lostFixed, (double)itFloat / words[p], (double)itFixed / words[p], lostPlainForScaled, lostScaled[0], lostScaled[1]);
            totalFloat += lostFloat;
            totalFixed += lostFixed;
            // allowance: two standard deviations of a count of this size
            const double margin = 2.0 * std::sqrt((double)lostFloat) + 2.0;
            if ((double)lostFixed > lostFloat + margin) { printf("FAIL: the fixed point decoder loses more frames\n"); failures++; }
            if (wrong) { printf("FAIL: %d wrong words accepted\n", wrong); failures++; }
            for (int j = 0; j < 2; j++)
                if (lostScaled[j] > lostPlainForScaled + 2.0 * std::sqrt((double)lostPlainForScaled) + 3.0) { printf("FAIL: the result depends on the LLR scale\n"); failures++; }
        }
    }
    printf("total lost: float %ld, fixed %ld\n", totalFloat, totalFixed);
    if ((double)totalFixed > (double)totalFloat * 1.03 + 5.0) { printf("FAIL: more frames lost in total\n"); failures++; }
    return failures ? 1 : 0;
}
