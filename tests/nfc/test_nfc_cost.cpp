// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the NFC receiver costs, on noise and on traffic, against a yardstick timed beside it: the sines and cosines of two mixers computed
// for every sample, which is what the receiver itself used to do, among the rest. It was 2.2 to 5.3 times the yardstick, by compiler, and is under 0.9 now. And the same frames come out when the carrier
// lies beside the centre and the offset is given, also in blocks of odd sizes.
#include "dect2/common/stable_random.h"
#include "dect2/nfc/nfc_engine.h"
#include "dect2/nfc/nfc_gen.h"
#include "../common/cpu_time.h"
#include "../common/test_util.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <random>
#include <string>
#include <vector>
using namespace dect2;
using cf = std::complex<float>;

static const double kFs = 4e6;
static volatile float sink = 0;

static double yardstick(const std::vector<cf>& x) {
    const double t0 = threadCpuSecs();
    double pa = 0, pv = 0;
    cf a, v;
    for (const cf& s : x) {
        a += (s * cf((float)std::cos(pa), (float)std::sin(pa)) - a) * 0.2f;
        v += (s * cf((float)std::cos(pv), (float)std::sin(pv)) - v) * 0.1f;
        pa -= 1.331; if (pa < -3.14159265) pa += 6.2831853;
        pv -= 0.6656; if (pv < -3.14159265) pv += 6.2831853;
    }
    sink = std::abs(a) + std::abs(v);
    return threadCpuSecs() - t0;
}

static std::string frames(const std::vector<cf>& x, double offset, size_t block, double* secs = nullptr) {
    NfcReceiver rx;
    rx.configure(kFs);
    rx.setSignalOffset(offset);
    const double t0 = threadCpuSecs();
    for (size_t i = 0; i < x.size(); i += block) rx.feed(x.data() + i, std::min(block, x.size() - i));
    if (secs) *secs = threadCpuSecs() - t0;
    NfcTelemetry t;
    rx.telemetry(t, 0);
    std::string out;
    for (const auto& e : t.log) out += (e.fromReader ? "R " : "T ") + e.hex + "\n";
    return out;
}

int main() {
    std::mt19937 rng(5);
    dect2::normal_distribution<float> nd(0.f, 1.f);
    const size_t n = 8000000;   // 2 s
    std::vector<cf> noise(n), traffic;
    for (cf& v : noise) { const float a = 0.05f * nd(rng), b = 0.05f * nd(rng); v = cf(a, b); }
    nfc::GenConfig g; g.fs = kFs;
    const std::vector<cf> one = nfc::renderSession(g);
    while (traffic.size() < n) traffic.insert(traffic.end(), one.begin(), one.end());
    for (size_t i = 0; i < traffic.size(); i++) traffic[i] += noise[i % n] * 0.1f;

    for (const auto* x : {&noise, &traffic}) {
        double best = 1e9, ref = 1e9;
        for (int r = 0; r < 3; r++) { double s = 0; frames(*x, 0, 16384, &s); best = std::min(best, s); ref = std::min(ref, yardstick(*x)); }
        const double ratio = best / ref;
        printf("%s: %.3f of a core, %.2f of the yardstick\n", x == &noise ? "noise" : "traffic", best / ((double)x->size() / kFs), ratio);
        CHECK(ratio < 1.5, "the receiver costs %.2f of the yardstick on %s", ratio, x == &noise ? "noise" : "traffic");
    }

    std::vector<cf> x(one.begin(), one.end());
    x.insert(x.end(), 4000, cf(0.3f, 0));
    const std::string want = frames(x, 0, 4096);
    CHECK(std::count(want.begin(), want.end(), '\n') == 8, "8 frames in a session, got:\n%s", want.c_str());
    for (double off : {-250e3, 7e3, 900e3}) {
        std::vector<cf> y = x;
        for (size_t i = 0; i < y.size(); i++) { const double p = std::remainder(2 * 3.14159265358979 * off / kFs * (double)i, 2 * 3.14159265358979); y[i] *= cf((float)std::cos(p), (float)std::sin(p)); }
        for (size_t block : {(size_t)1, (size_t)333, (size_t)65536}) CHECK(frames(y, off, block) == want, "carrier at %.0f Hz, blocks of %zu: other frames", off, block);
    }
    return testSummary("nfc_cost");
}
