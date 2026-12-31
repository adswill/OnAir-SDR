// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// MAC receiver: what a sample of noise and of a signal costs, against the plain one-sample-at-a-time FM demodulator timed on the same thread (so
// that a slow or busy machine changes both), and the vector loops against the plain formulas they stand for.
#include "../../core/src/atv/atv_dsp.h"
#include "../../core/src/mac/mac_kernels.h"
#include "dect2/mac/mac_gen.h"
#include "dect2/mac/mac_rx.h"
#include "dect2/mac/mac_tel.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <vector>
using namespace dect2;
#include "../common/cpu_time.h"
#include "../common/test_util.h"

static volatile float gSink;

// phase step, mixing by `turn` radians a sample, de-emphasis: one sample after the other
static void plainDemod(const std::vector<cf32>& x, double turn, float scale, mac::Iir1 f, std::vector<float>& out) {
    out.clear();
    atvdsp::Nco nco; nco.reset(); nco.setFreq(-turn / (2 * M_PI), 1);
    cf32 prev(1, 0);
    for (cf32 z : x) {
        if (!std::isfinite(z.real()) || !std::isfinite(z.imag())) z = cf32(0, 0);
        const std::complex<double> r = nco.phasor(); z *= cf32((float)r.real(), (float)r.imag()); nco.step();
        const cf32 d = z * std::conj(prev); prev = z;
        out.push_back(f.run(atvdsp::fastAtan2(d.imag(), d.real()) * scale) + 0.5f);
    }
}

static double rxSecs(const std::vector<cf32>& x, double rate, int& state) {
    MacReceiver rx; rx.setSilent(true); rx.configure(rate);
    const double t0 = threadCpuSecs();
    for (size_t i = 0; i < x.size(); i += 65536) rx.feed(&x[i], std::min<size_t>(65536, x.size() - i));
    const double s = threadCpuSecs() - t0;
    MacTelemetry t; rx.telemetry(t, 0); state = t.state;
    return s;
}

int main() {
    const double fs = 20e6;
    std::vector<cf32> noise(1 << 23), sig(1 << 23);
    {
        MacGenConfig c; c.snrDb = -40; MacGenerator g(c); g.generate(noise.data(), noise.size());
        MacGenConfig d; d.snrDb = 25; MacGenerator h(d); h.generate(sig.data(), sig.size());
    }
    const mac::Iir1 de = mac::deEmphasis(fs);
    std::vector<float> plain;
    // ---- the vector demodulator is the plain one, for blocks of any length, a mixed-out offset and samples that are not finite
    for (double turn : {0.0, 0.3, -0.3}) {
        std::vector<cf32> x(noise.begin(), noise.begin() + 40000);
        for (size_t i = 0; i < 20000; i++) x[i] = sig[i];
        x[30000] = cf32(std::numeric_limits<float>::quiet_NaN(), 0); x[31001] = cf32(0, std::numeric_limits<float>::infinity());
        if (turn == 0) for (size_t i = 32000; i < 32100; i++) x[i] = cf32(0, 0);
        plainDemod(x, turn, 0.24f, de, plain);
        macvec::Deemphasis s; s.set(de);
        float pr = 1, pi = 0; double power = 0, plainPower = 0, worst = 0;
        std::vector<float> v;
        size_t len = 1;
        for (size_t i = 0; i < x.size(); len = len * 7 % 2003 + 1) {
            const size_t m = std::min(len, x.size() - i), had = v.size();
            v.resize(had + ((m + 7) & ~(size_t)7));
            macvec::discriminate(&x[i], m, pr, pi, &v[had], power); v.resize(had + m);
            macvec::phaseToVolts(s, &v[had], m, (float)turn, 0.24f);
            i += m;
        }
        int off = 0;   // a step of half a turn may come out with either sign, and a zero sample has no phase to mix: a few samples of noise each
        for (size_t i = 0; i < x.size(); i++) {
            if (std::isfinite(x[i].real()) && std::isfinite(x[i].imag())) plainPower += std::norm(x[i]);
            const double e = std::fabs(v[i] - plain[i]);
            if (e > 0.01) off++; else worst = std::max(worst, e);
        }
        CHECK(worst < 0.01 && off <= 60, "turn %.1f: %d samples off, the others by %.2g V", turn, off, worst);
        CHECK(std::fabs(power / plainPower - 1) < 1e-4, "power %.6g for %.6g", power, plainPower);
    }
    // ---- the cost
    double ref = 1e9, onNoise = 1e9, onSignal = 1e9; int sn = 0, ss = 0;
    for (int r = 0; r < 3; r++) {
        double t0 = threadCpuSecs();
        plainDemod(noise, 0.1, 0.24f, de, plain); gSink = plain[plain.size() / 2];
        ref = std::min(ref, threadCpuSecs() - t0);
        onNoise = std::min(onNoise, rxSecs(noise, fs, sn));
        onSignal = std::min(onSignal, rxSecs(sig, fs, ss));
    }
    const double secs = (double)noise.size() / fs;
    printf("  plain demodulator %.3f, receiver on noise %.3f, with a signal %.3f of real time: %.2f and %.2f of the plain demodulator\n", ref / secs, onNoise / secs,
           onSignal / secs, onNoise / ref, onSignal / ref);
    CHECK(sn == 0 && ss == 2, "states %d and %d", sn, ss);
    CHECK(onNoise < 0.6 * ref, "noise costs %.2f of the plain demodulator", onNoise / ref);
    CHECK(onSignal < 1.2 * ref, "a signal costs %.2f of the plain demodulator", onSignal / ref);
    printf(fails ? "mac cost: %d FAILED\n" : "mac cost: all passed\n", fails);
    return fails ? 1 : 0;
}
