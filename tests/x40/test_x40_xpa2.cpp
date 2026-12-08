// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// XPA2: dial and clock error, drift, lower sideband and noise; nothing from noise or a carrier.
#include "x40_gen_hf.h"
using namespace x40hf; using namespace dect2;

int main() {
    {
        const auto g = groups(24, 7);
    std::vector<Link> cases;
    { Link l; l.dial = 4.7; cases.push_back(l); }
    { Link l; l.fs = 48000; l.dial = 700; cases.push_back(l); }
    { Link l; l.ppm = 300; l.drift = -0.05; cases.push_back(l); }
    { Link l; l.lsb = true; cases.push_back(l); }
        { Link l; l.snr = -13; cases.push_back(l); }
        for (size_t i = 0; i < cases.size(); i++) {
            const Link& l = cases[i];
            const int before = fails;
            auto t = x40gen::run(x40::Xpa2, tones(numbers(g, true), 7.8125, l), l.fs, l.offset);
            const int got = found(allText(t, "Groups"), g);
            check(got >= 24-1, "XPA2", "groups", got);
            check(x40gen::countKind(t, "End") == 1, "XPA2", "end rows", x40gen::countKind(t, "End"));
            if (fails != before) printf("case %d\ngroups: %s\n", (int)i, allText(t, "Groups").c_str());
        }
    }
    quiet(x40::Xpa2, "XPA2");
    return result("x40 xpa2");
}
