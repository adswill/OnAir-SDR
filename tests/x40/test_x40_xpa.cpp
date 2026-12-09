// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// XPA: both speeds with dial error, clock error, drift, lower sideband and noise; nothing from noise or a carrier.
#include "x40_gen_hf.h"
using namespace x40hf; using namespace dect2;

int main() {
    {
        const auto g = groups(30, 7);
    std::vector<Link> cases;
    { Link l;  cases.push_back(l); }
    { Link l; l.dial = 37; cases.push_back(l); }
    { Link l; l.fs = 48000; l.dial = 950; cases.push_back(l); }
    { Link l; l.ppm = 400; l.drift = 0.2; cases.push_back(l); }
    { Link l; l.lsb = true; cases.push_back(l); }
    { Link l; l.fs = 250000; l.offset = -20000; cases.push_back(l); }
        { Link l; l.snr = -10; cases.push_back(l); }
        for (const Link& l : cases) {
            auto t = x40gen::run(x40::Xpa, tones(numbers(g, false), 10, l), l.fs, l.offset);
            const int got = found(allText(t, "Groups"), g);
            check(got >= 30-1, "XPA 10 Bd", "groups", got);
            check(x40gen::countKind(t, "End") == 1, "XPA 10 Bd", "end rows", x40gen::countKind(t, "End"));
        }
    }
    {
        const auto g = groups(30, 7);
    std::vector<Link> cases;
    { Link l;  cases.push_back(l); }
    { Link l; l.dial = 37; cases.push_back(l); }
    { Link l; l.fs = 48000; l.dial = 950; cases.push_back(l); }
    { Link l; l.ppm = 400; l.drift = 0.2; cases.push_back(l); }
    { Link l; l.lsb = true; cases.push_back(l); }
    { Link l; l.fs = 250000; l.offset = -20000; cases.push_back(l); }
        { Link l; l.snr = -7; cases.push_back(l); }
        for (const Link& l : cases) {
            auto t = x40gen::run(x40::Xpa, tones(numbers(g, false), 20, l), l.fs, l.offset);
            const int got = found(allText(t, "Groups"), g);
            check(got >= 30-1, "XPA 20 Bd", "groups", got);
            check(x40gen::countKind(t, "End") == 1, "XPA 20 Bd", "end rows", x40gen::countKind(t, "End"));
        }
    }
    quiet(x40::Xpa, "XPA");
    return result("x40 xpa");
}
