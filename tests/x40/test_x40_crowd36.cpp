// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// CROWD36: sync, letters and line ends with dial and clock error, drift and noise; nothing from noise or a carrier.
#include "x40_gen_hf.h"
using namespace x40hf; using namespace dect2;

int main() {
    // tone number of each letter
    const std::string letters = "QXWVEK BRJ.GTF.MYC.ZUL.DIH.SON.AP.";
    x40gen::Rng r(9);
    std::vector<std::string> g;
    std::vector<int> k;
    for (int i = 0; i < 20; i++) k.insert(k.end(), {24, 10});
    k.push_back(26);
    for (int i = 0; i < 40; i++) {
        std::string s;
        while (s.size() < 5) { const size_t t = r.r() % letters.size(); if (letters[t] != '.' && letters[t] != ' ') { s += letters[t]; k.push_back((int)t); } }
        g.push_back(s);
        k.push_back(i % 10 == 9 ? 18 : 6);
    }
    std::vector<double> hz;
    for (int v : k) hz.push_back(1410 + 40.0 * v);
    std::vector<Link> cases;
    { Link l;  cases.push_back(l); }
    { Link l; l.dial = 13.6; cases.push_back(l); }
    { Link l; l.fs = 48000; l.dial = -800; cases.push_back(l); }
    { Link l; l.ppm = -500; l.drift = 0.2; cases.push_back(l); }
    { Link l; l.fs = 250000; l.offset = 45000; cases.push_back(l); }
    { Link l; l.snr = -2; cases.push_back(l); }
    for (size_t i = 0; i < cases.size(); i++) {
        const Link& l = cases[i];
        const int before = fails;
        auto t = x40gen::run(x40::Crowd36, tones(hz, 40, l), l.fs, l.offset);
        const int got = found(allText(t, "Text"), g);
        check(got >= 39, "CROWD36", "groups", got);
        check(x40gen::countKind(t, "Sync") >= 1, "CROWD36", "sync rows", x40gen::countKind(t, "Sync"));
        if (fails != before) printf("case %d\nsync: %s\ntext: %s\n", (int)i, allText(t, "Sync").c_str(), allText(t, "Text").c_str());
    }
    quiet(x40::Crowd36, "CROWD36");
    return result("x40 crowd36");
}
