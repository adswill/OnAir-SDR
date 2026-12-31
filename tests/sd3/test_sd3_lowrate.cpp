// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A mode switch keeps the sample rate of the radio, so a link may be fed far below its symbol rate. Nothing can be received there, but no
// index may leave its array: this test compiles the receiver itself with the index checks of the standard library, in every build, and a
// wrong index ends it. The checks have to come before the first standard header (CMakeLists.txt keeps the precompiled one away).
#if defined(_GLIBCXX_VECTOR) || defined(_LIBCPP_VECTOR)
#error "a standard header came before the index checks"
#endif
#undef _GLIBCXX_ASSERTIONS
#define _GLIBCXX_ASSERTIONS 1
#undef _LIBCPP_HARDENING_MODE
#define _LIBCPP_HARDENING_MODE _LIBCPP_HARDENING_MODE_EXTENSIVE
#include "../../core/src/sd3/sd3_rx.cpp"
#include "dect2/common/stable_random.h"
#include <algorithm>
#include <complex>
#include <cstdio>
#include <random>
#include <vector>
using namespace dect2;

int main() {
    // noise for one look of any link (131072 samples), nothing, and a carrier that wakes those that rest
    constexpr size_t kNoise = 140000, kCarrier = 145000, kTotal = 170000;
    std::mt19937 rng(1);
    dect2::normal_distribution<float> nd(0.f, 0.2f);
    std::vector<cf32> x(kTotal);
    for (size_t i = 0; i < kNoise; i++) x[i] = cf32(nd(rng), nd(rng));
    for (size_t i = kCarrier; i < kTotal; i++) x[i] = std::polar(0.5f, (float)(i % 1000) * 0.5f) + 0.1f * cf32(nd(rng), nd(rng));
    static const size_t kBlocks[] = {1, 7, 333, 4096, 8000, 2500};
    int runs = 0;
    for (int p = 0; p < kSd3NumProfiles; p++) for (int l = 0; l < sd3LinkCount(p); l++) {
        printf("  %s, %s:", sd3Profile(p).id, sd3LinkAt(p, l).name);
        for (double rate : {8e3, 48e3, 96e3, 250e3, 1e6, 2.4e6}) {
            printf(" %.0f", rate / 1000);
            fflush(stdout);                  // a failed check ends the program: the last line tells where
            Sd3Receiver rx(p);
            rx.setLink(l);
            rx.configure(rate);
            size_t at = 0;
            // awake for longer than the search for the carrier (32768 samples) is enough. The loops take a step a symbol, at 8 kHz hundreds a sample:
            // there the fastest links stop sooner
            const uint64_t enough = (uint64_t)std::min(40000.0, 2e6 * rate / sd3LinkAt(p, l).sym);
            for (int i = 0; at < x.size() && rx.demodulated() < enough; i++) {
                const size_t n = std::min(kBlocks[i % 6], x.size() - at);
                if (i == 8) rx.setSignalOffset(0.2 * rate);
                rx.feed(x.data() + at, n);
                at += n;
            }
            rx.flush();
            runs++;
        }
        printf(" kHz\n");
    }
    printf("sd3 lowrate: %d runs, every index inside its array\n", runs);
    return 0;
}
