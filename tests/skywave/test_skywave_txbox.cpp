// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The Skywave transmit box: for every mode the transmitter offers, the request it makes with nothing typed gives a signal generator.
#include "dect2/skywave/skywave_txbox.h"
#include <cstdio>
#include <vector>

using namespace dect2;

int main() {
    int bad = 0, n = 0;
    for (const char* grid : {"KO24", "KO24rm"}) {   // a Skywave station has either
        for (const auto& m : txModes()) {
            skywave::BoxInputs in;
            in.callsign = "N0ABC";   // a standard callsign: the weak-signal modes take no other kind
            in.grid = grid;
            const TxRequest r = skywave::boxRequest(m, in);
            std::string err;
            auto g = makeTxGenerator(m, r, txRequestRate(m, r, TxRateLimits{}), err);
            n++;
            if (!g) { printf("FAIL %s (%s): %s\n", m.id, grid, err.c_str()); bad++; continue; }
            std::vector<cf32> x(4096);
            g->generate(x.data(), x.size());
        }
    }
    // what is typed is what is sent
    skywave::BoxInputs in;
    in.callsign = "N0ABC";
    in.grid = "KO24";
    const TxModeSpec* ft8 = txModeById("ft8");
    const auto sent = [&](const char* want) {
        const std::string got = ft8 ? txFtxMessage(skywave::boxRequest(*ft8, in)) : std::string();
        if (got != want) { printf("FAIL ft8 message \"%s\", wanted \"%s\"\n", got.c_str(), want); bad++; }
    };
    sent("CQ N0ABC KO24");
    in.dest = "SV1ABC"; sent("SV1ABC N0ABC -10");
    in.text = "TNX 73"; sent("TNX 73");
    printf("%d modes, %d failed\n", n, bad);
    return bad || n == 0 ? 1 : 0;
}
