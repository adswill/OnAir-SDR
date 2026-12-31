// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Benchmark of the DTMB LDPC decoder on one thread (issue #758). The words are generated from fixed seeds before the clock starts: BPSK over AWGN
// at three levels per rate (near the threshold, above it, strong signal), decoded with the iteration cap of the receiver. "load" is the number of
// cores the decoder alone needs for a 64QAM signal with PN595 (3 words per 578.7 us frame). Where there is a fixed point path (ARM, AVX2), the float
// decoder and the fixed point one run on the same words.
#include "dect2/dtmb/dtmb_ldpc.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
#include <vector>

using namespace dect2::dtmb;

int main() {
    constexpr int kWords = 48, kMaxIter = 60;
    constexpr double kWordsPerSec = 3.0 * 7.56e6 / 4375.0;
    const double db[3][3] = {{2.2, 2.9, 4.5}, {2.3, 3.0, 4.6}, {3.3, 4.0, 5.6}};
    int failures = 0;
    for (int r = 0; r < 3; r++) {
        const LdpcCode& code = ldpcCode((Rate)r);
        LdpcCode::Decoder dec(code);
        const size_t k = (size_t)code.infoBits();
        for (int p = 0; p < 3; p++) {
            std::mt19937 rng(7580u + (unsigned)(r * 10 + p));
            std::normal_distribution<float> nd(0.f, 1.f);
            const double es = (double)k / kLdpcSent * std::pow(10.0, db[r][p] / 10);
            const float sigma = (float)std::sqrt(1.0 / (2 * es));
            std::vector<uint8_t> info(k * kWords), sent(kLdpcSent), out(k);
            std::vector<float> llr((size_t)kLdpcSent * kWords);
            for (int w = 0; w < kWords; w++) {
                for (size_t i = 0; i < k; i++) info[(size_t)w * k + i] = (uint8_t)(rng() & 1);
                code.encode(&info[(size_t)w * k], sent.data());
                for (int i = 0; i < kLdpcSent; i++) llr[(size_t)w * kLdpcSent + (size_t)i] = 2.f * ((sent[(size_t)i] ? -1.f : 1.f) + sigma * nd(rng)) / (sigma * sigma);
            }
            for (int fx = 0; fx <= (LdpcCode::Decoder::hasFixedPoint() ? 1 : 0); fx++) {
            dec.setFixedPoint(fx != 0);
            double best = 1e9;
            long iters = 0;
            int lost = 0;
            for (int pass = 0; pass < 7; pass++) {   // the fastest pass: the least disturbed by the rest of the machine
                iters = 0;
                lost = 0;
                const auto t0 = std::chrono::steady_clock::now();
                for (int w = 0; w < kWords; w++) {
                    const auto res = dec.decode(&llr[(size_t)w * kLdpcSent], out.data(), kMaxIter);
                    iters += res.iterations;
                    if (!res.ok || std::memcmp(out.data(), &info[(size_t)w * k], k) != 0) lost++;
                }
                const double dt = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
                if (dt < best) best = dt;
            }
            const double us = best / kWords * 1e6, it = (double)iters / kWords;
            printf("bench %s rate %s %.1f dB: %.0f us/word, %.1f iterations, %.2f us/iteration, %d/%d lost, load %.2f cores\n",
                   fx ? "fixed" : "float", rateName((Rate)r), db[r][p], us, it, us / it, lost, kWords, us * 1e-6 * kWordsPerSec);
            if (p == 2 && lost) { printf("FAIL: words lost on the strong signal\n"); failures++; }
            }
        }
    }
    return failures ? 1 : 0;
}
