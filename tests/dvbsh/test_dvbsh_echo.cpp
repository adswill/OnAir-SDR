// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DVB-SH under strong echoes and movement near the threshold: pilots interpolated by a straight line from the newest ones, and a window that
// stayed where the search had put it, lost these.
#include "dect2/dvbsh/dvbsh_gen.h"
#include "dect2/dvbsh/dvbsh_rx.h"
#include "../common/echo.h"
#include <cstdio>
using namespace dect2; using namespace dect2::dvbsh;

int main() {
    int fails = 0;
    struct Case { const char* name; int mode, guard, mod; std::vector<echo::Path> paths; double cn; };
    const Case cases[] = {
        {"8K 16-QAM, no echo", k8K, 2, k16Qam, {}, 4.5},
        {"8K 16-QAM, equal echo at 0.9 of the guard interval", k8K, 2, k16Qam, {{920, 0, 0}}, 6.5},
        {"8K 16-QAM, -3 dB path at -0.9", k8K, 2, k16Qam, {{-920, -3, 0}}, 6.5},
        {"2K QPSK, guard 1/4, equal echo at 0.9", k2K, 3, 0, {{460, 0, 0}}, 6},
        {"2K QPSK, guard 1/4, equal echo turning at 50 Hz", k2K, 3, 0, {{240, 0, 50}}, 6},
        {"1K QPSK, guard 1/32, equal echo at 0.9: once taken for 8K", k1K, 0, 0, {{29, 0, 0}}, 20},
    };
    for (const Case& c : cases) {
        Params p; p.mode = c.mode; p.guard = c.guard; p.mod = c.mod; p.patHp = p.patLp = 4; p.bwMhz = 8; p.ti = TiConfig{1, 48, 1, 0, 0};
        Generator gen(p); const double fs = gen.sampleRate(); std::vector<cf32> x, s;
        while ((double)x.size() < 1.6 * fs) { gen.nextSymbol(s); x.insert(x.end(), s.begin(), s.end()); }
        const std::vector<cf32> y = echo::apply(x, c.paths, fs, c.cn);
        Receiver rx; rx.configure(fs);
        for (size_t i = 0; i < y.size(); i += 50000) rx.feed(&y[i], std::min<size_t>(50000, y.size() - i));
        const RxStatus st = rx.status(); const bool ok = st.codewordsOk > 20 && st.codewordsBad == 0;
        std::printf("%s  %s: %ld code words good, %ld bad\n", ok ? "ok  " : "FAIL", c.name, (long)st.codewordsOk, (long)st.codewordsBad); fails += !ok;
    }
    std::printf(fails ? "dvbsh_echo: %d FAILED\n" : "dvbsh_echo: all passed\n", fails);
    return fails ? 1 : 0;
}
