// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// FSK200/500: figure groups with dial error, other audio centres, clock error, drift, reversed shift and noise; nothing from other signals.
#include "x40_gen_hf.h"
using namespace x40hf; using namespace dect2;

int main() {
    const auto g = groups(60, 11);
    const auto bits = f01Bits(lines(g));
    struct Case { Link l; double low = 1000; bool reversed = false; };
    std::vector<Case> cases(9);
    for (auto& c : cases) c.l.snr = 15;
    cases[1].l.dial = 31;
    cases[2].low = 400;
    cases[3].low = 2350;
    cases[4].l.ppm = 10000;
    cases[5].l.ppm = -5000; cases[5].l.drift = 0.5;
    cases[6].reversed = true;
    cases[7].l.fs = 48000;
    cases[8].l.fs = 250000; cases[8].l.offset = -60000;
    for (size_t i = 0; i < cases.size(); i++) {
        const Case& c = cases[i];
        const double mark = c.reversed ? c.low + 500 : c.low, space = c.reversed ? c.low : c.low + 500;
        auto t = x40gen::run(x40::F01, tones(keyed(bits, space, mark), 400, c.l), c.l.fs, c.l.offset);
        const int got = found(allText(t, "Text"), g);
        check(got >= 59, "F01", "groups", got);
        if (got < 59) printf("case %d\n", (int)i);
    }
    {
        Link l; l.snr = 10;
        auto t = x40gen::run(x40::F01, tones(keyed(bits, 1500, 1000), 400, l), l.fs, 0);
        const int got = found(allText(t, "Text"), g);
        check(got >= 54, "F01", "groups at 10 dB", got);
    }
    quiet(x40::F01, "F01");
    return result("x40 f01");
}
