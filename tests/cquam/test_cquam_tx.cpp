// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The AM stereo transmitter through the C-QUAM receiver: the envelope is the mono sum, a left-only sound stays on the left (the receiver
// reads L - R from the phase; the older quadrature reading leaks about 18 dB of it into the right, the 5 kHz channel filter about 28), mono and a missing pilot stay mono,
// and the transmitter works at the usual radio rates.
#include "dect2/cquam/cquam_gen.h"
#include "dect2/cquam/cquam_rx.h"
#include "dect2/cquam/cquam_tel.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

struct Result {
    CquamTelemetry t;
    std::vector<float> l, r;
};

static Result run(CquamTxConfig c, double rate, double secs) {
    c.carrierHz = -cquamTuning().tuneOffsetHz;
    auto g = makeCquamTxSynth(c, rate);
    Result res;
    if (!g) return res;
    CquamReceiver rx;
    rx.configure(rate);
    rx.setSignalOffset(-cquamTuning().tuneOffsetHz);
    rx.setSilent(true);
    const size_t keep = (size_t)(2 * kCquamAudioRate);
    rx.setAudioTap([&](const float* a, const float* b, size_t n) {
        res.l.insert(res.l.end(), a, a + n); res.r.insert(res.r.end(), b, b + n);
        if (res.l.size() > keep) { res.l.erase(res.l.begin(), res.l.end() - keep); res.r.erase(res.r.begin(), res.r.end() - keep); }
    });
    std::vector<cf32> x((size_t)(rate / 10));
    uint64_t seq = 0;
    for (double t = 0; t < secs; t += 0.1) {
        g->generate(x.data(), x.size());
        rx.feed(x.data(), x.size());
        CquamTelemetry tt;
        if (rx.telemetry(tt, seq)) { seq = tt.seq; res.t = tt; }
    }
    return res;
}

static double tone(const std::vector<float>& a, double hz) {
    double re = 0, im = 0;
    const size_t n = a.size();
    for (size_t i = 0; i < n; i++) { const double ph = 2 * 3.14159265358979 * hz * (double)i / kCquamAudioRate; re += a[i] * std::cos(ph); im += a[i] * std::sin(ph); }
    return n ? 2 * std::sqrt(re * re + im * im) / (double)n : 0;
}
static double db(double a, double b) { return 20 * std::log10((a + 1e-12) / (b + 1e-12)); }

int main() {
    // 1. the modulator: envelope 1 + L + R, phase atan2(L - R, 1 + L + R)
    {
        double worst = 0;
        for (int i = 0; i < 2000; i++) {
            const double sum = -0.95 + 2.2 * (i % 97) / 96.0, diff = -1 + 2.0 * (i % 89) / 88.0;
            const std::complex<double> z = cquamModulate(sum, diff);
            worst = std::max(worst, std::fabs(std::abs(z) - (1 + sum)));
            worst = std::max(worst, std::fabs(std::arg(z) - std::atan2(diff, 1 + sum)));
        }
        CHECK(worst < 1e-12, "envelope and phase of the modulator (worst %.2g)", worst);
        CHECK(std::abs(cquamModulate(-1.5, 0.3)) == 0, "over-modulation cuts the carrier at 0");
    }
    // 2. a left-only sound from the session (1 kHz at 0.9 of full scale) at 1 Msps
    double ph = 0;
    auto leftOnly = [&ph](float* st, int n) {
        for (int i = 0; i < n; i++) { st[2 * i] = (float)(0.9 * std::sin(ph)); st[2 * i + 1] = 0; ph += 2 * 3.14159265358979 * 1000 / 48000.0; }
    };
    {
        CquamTxConfig c; c.pull48k = leftOnly;
        const Result r = run(c, 1000000, 6);
        const double l1 = tone(r.l, 1000);
        double leak = 0;
        for (int k = 1; k <= 4; k++) leak += std::pow(tone(r.r, 1000.0 * k), 2);
        leak = std::sqrt(leak);
        printf("left only: state %d stereo %d pilot %.2f %%, left %.3f, right leak %.1f dB\n", r.t.state, r.t.stereo, r.t.pilotPct, l1, db(leak, l1));
        CHECK(r.t.state == 2 && r.t.stereo, "stereo found (state %d)", r.t.state);
        CHECK(r.t.pilotPct > 3.5f && r.t.pilotPct < 6.5f, "pilot %.2f %%", r.t.pilotPct);
        CHECK(std::fabs(l1 - 0.405) < 0.05, "left level %.3f (0.405 sent: 0.9 x 90 %% / 2)", l1);
        CHECK(db(leak, l1) < -25, "right channel leak %.1f dB under the left (the old quadrature reading: about -18; the 5 kHz channel filter trims some of the phase side-bands)", db(leak, l1));
    }
    // 3. the left / right test tones, 192 kHz and 2 Msps
    for (double rate : {192000.0, 2000000.0}) {
        CquamTxConfig c;
        const Result r = run(c, rate, 5);
        const double l440 = tone(r.l, 440), r660 = tone(r.r, 660), l660 = tone(r.l, 660), r440 = tone(r.r, 440);
        printf("test tones at %.0f Hz: state %d, left 440 %.3f, right 660 %.3f, separation %.1f / %.1f dB\n", rate, r.t.state, l440, r660, db(l440, l660), db(r660, r440));
        CHECK(r.t.state == 2 && r.t.stereo, "%.0f Hz: stereo (state %d)", rate, r.t.state);
        CHECK(std::fabs(l440 - 0.35) < 0.05 && std::fabs(r660 - 0.35) < 0.05, "%.0f Hz: levels %.3f %.3f (0.35 sent)", rate, l440, r660);
        CHECK(db(l440, l660) > 30 && db(r660, r440) > 30, "%.0f Hz: separation %.1f / %.1f dB", rate, db(l440, l660), db(r660, r440));
    }
    // 4. mono and no pilot: the receiver stays mono, both channels carry the sum
    {
        CquamTxConfig c; c.stereo = false;
        const Result r = run(c, 1000000, 5);
        printf("mono: state %d stereo %d, left 440 %.3f right 440 %.3f\n", r.t.state, r.t.stereo, tone(r.l, 440), tone(r.r, 440));
        CHECK(r.t.state == 1 && !r.t.stereo && !r.t.pilotSeen, "plain AM stays mono (state %d)", r.t.state);
        CHECK(tone(r.l, 440) > 0.1 && std::fabs(tone(r.l, 440) - tone(r.r, 440)) < 1e-3, "mono sound on both channels");
        CquamTxConfig p; p.pilotPct = 0;
        const Result r2 = run(p, 1000000, 5);
        CHECK(!r2.t.stereo && !r2.t.pilotSeen, "no pilot: no stereo");
    }
    // 5. silence from the session: only the carrier
    {
        CquamTxConfig c; c.pull48k = [](float* st, int n) { for (int i = 0; i < 2 * n; i++) st[i] = 0; };
        const Result r = run(c, 1000000, 4);
        CHECK(r.t.state >= 1 && tone(r.l, 1000) < 1e-3, "silence: carrier, no sound (state %d)", r.t.state);
    }
    return testSummary("cquam tx");
}
