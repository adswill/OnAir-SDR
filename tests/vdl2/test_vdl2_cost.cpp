// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the VDL Mode 2 receiver costs: its eight European channels at 2 Msps against a plain oscillator running over the same samples (a yardstick
// that moves with the machine). With every channel mixed and filtered from the full rate it was about 40 of them, with the shared first
// decimation about 5. Then the quick test in front of the burst search: it may never turn away a place that the full test accepts.
#include "../../core/src/vdl2/vdl2_dsp.h"
#include "dect2/common/stable_random.h"
#include "dect2/vdl2/vdl2_proto.h"
#include "dect2/vdl2/vdl2_rx.h"
#include "../common/cpu_time.h"
#include "../common/test_util.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <random>
#include <vector>
using namespace dect2;

static void cost() {
    const double rate = 2e6;
    std::vector<cf32> x((size_t)(2 * rate));
    std::mt19937 rng(7);
    dect2::normal_distribution<float> nz(0.f, 0.02f);
    for (auto& v : x) v = cf32{nz(rng), nz(rng)};
    double rx = 1e9, ref = 1e9;
    volatile double keep = 0;
    for (int k = 0; k < 3; k++) {
        double t0 = threadCpuSecs();
        std::complex<double> rot(1, 0), step = std::polar(1.0, 0.1), sum(0, 0);
        for (int again = 0; again < 8; again++)
            for (const cf32& v : x) {
                sum += std::complex<double>(rot.real() * v.real() - rot.imag() * v.imag(), rot.real() * v.imag() + rot.imag() * v.real());
                rot = {rot.real() * step.real() - rot.imag() * step.imag(), rot.real() * step.imag() + rot.imag() * step.real()};
            }
        keep = keep + sum.real();
        ref = std::min(ref, (threadCpuSecs() - t0) / 8);
        Vdl2Receiver r;
        r.configure(rate);
        r.setCenterHz(136.85e6);
        t0 = threadCpuSecs();
        for (size_t i = 0; i < x.size(); i += 65536) r.feed(x.data() + i, std::min<size_t>(65536, x.size() - i));
        rx = std::min(rx, threadCpuSecs() - t0);
    }
    printf("eight channels: %.3f of a core, %.1f oscillators\n", rx / 2, rx / ref);
    CHECK(rx < 15 * ref, "the receiver costs %.1f oscillators", rx / ref);
}

static void quickTest() {
    const double T = 2e6 / 24 / kVdl2SymbolRate;
    vdl2dsp::SearchPlan p;
    std::complex<double> turn[15];
    for (int q = 0; q < 16; q++) p.off[q] = (int)std::lround(q * T);
    for (int q = 0; q < 15; q++) { turn[q] = std::polar(1.0, -(kVdl2PreamblePhase[q + 1] - kVdl2PreamblePhase[q]) * 0.78539816339744831); p.cr[q] = (float)turn[q].real(); p.ci[q] = (float)turn[q].imag(); }
    std::mt19937 rng(11);
    dect2::normal_distribution<float> nz(0.f, 1.f);
    int accepted = 0, lost = 0, passed = 0, places = 0;
    for (int round = 0; round < 20000; round++) {
        // the training sequence at every level around the threshold, with a carrier offset, over noise; now and then with an impulse
        const float gain = std::pow(10.f, (float)(rng() % 7) - 3.f), a = 0.2f * (float)(rng() % 24);
        const double cfo = ((double)(rng() % 2001) - 1000) * 1e-3;
        std::vector<float> re((size_t)(32 + p.off[15] + 8)), im(re.size());
        for (size_t i = 0; i < re.size(); i++) {
            const int q = std::max(0, std::min(15, (int)std::lround(((double)i - 12) / T)));
            const auto s = std::polar((double)a, kVdl2PreamblePhase[q] * 0.78539816339744831 + cfo * (double)i / T);
            re[i] = gain * ((float)s.real() + nz(rng)); im[i] = gain * ((float)s.imag() + nz(rng));
        }
        if (round % 10 == 0) re[rng() % re.size()] += 1000 * gain;
        const float floor = gain * gain * (0.3f + 0.1f * (float)(rng() % 20));
        const uint32_t m = vdl2dsp::searchMask32(re.data(), im.data(), p, 3.0f * floor, 0.56f);
        for (int t = 0; t < 32; t++) {
            std::complex<double> s[16], D = 0;
            double e = 0, eh = 0, et = 0;
            for (int q = 0; q < 16; q++) { s[q] = {re[(size_t)(t + p.off[q])], im[(size_t)(t + p.off[q])]}; e += std::norm(s[q]); }
            for (int q = 0; q < 4; q++) { eh += std::norm(s[q]); et += std::norm(s[15 - q]); }
            e /= 16;
            for (int q = 0; q < 15; q++) D += s[q + 1] * std::conj(s[q]) * turn[q];
            const bool full = e > 3.0 * floor && std::min(eh, et) > 4 * 0.3 * e && std::abs(D) / (e * 15) >= 0.56;
            const bool quick = (m >> t & 1) != 0;
            accepted += full; passed += quick; lost += full && !quick; places++;
        }
    }
    printf("quick test: %d places, %d accepted by the full test, %d by the quick one, %d lost\n", places, accepted, passed, lost);
    CHECK(accepted > 5000, "only %d places accepted: the test signal is wrong", accepted);
    CHECK(lost == 0, "%d places lost", lost);
    CHECK(passed < accepted + accepted / 50 + 10, "the quick test lets %d places through for %d", passed, accepted);
}

int main() {
    cost();
    quickTest();
    return testSummary("vdl2 cost");
}
