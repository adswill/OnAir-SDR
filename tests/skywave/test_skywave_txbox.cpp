// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The Skywave transmit box: for every mode the transmitter offers, the request it makes with nothing typed gives a signal generator.
#include "dect2/skywave/skywave_txbox.h"
#include <cstdio>
#include <vector>

using namespace dect2;

int main() {
    int bad = 0, n = 0;
    for (const auto& m : txModes()) {
        skywave::BoxInputs in;
        in.callsign = "N0CALL";
        in.grid = "KO24";
        const TxRequest r = skywave::boxRequest(m, in);
        std::string err;
        auto g = makeTxGenerator(m, r, txRequestRate(m, r, TxRateLimits{}), err);
        n++;
        if (!g) { printf("FAIL %s: %s\n", m.id, err.c_str()); bad++; continue; }
        std::vector<cf32> x(4096);
        g->generate(x.data(), x.size());
    }
    printf("%d modes, %d failed\n", n, bad);
    return bad || n == 0 ? 1 : 0;
}
