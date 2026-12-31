// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The vector loops of the X-band demodulator (xband_kernels.h) against plain code, one value at a time: the mixer, and the matched filter
// with the clock and carrier loops for BPSK, QPSK and OQPSK at the filter lengths that have their own copy and at one that has not.
#include "dect2/xband/xband_kernels.h"
#include "dect2/common/mathconst.h"
#include "dect2/dsp/rrc.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdio>
#include <random>
#include <vector>
using namespace dect2;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

static double unit(double v) { return std::clamp(v, -1.0, 1.0); }

// trackSymbols() as its header describes it
static size_t plainTrack(xband::TrackState& t, const dsp::StrobeBank& bank, const cf32* x, size_t len, std::vector<float>& I, std::vector<float>& Q) {
    constexpr int M = xband::kTrackBlock;
    size_t n = 0;
    while (t.pos + (M + 1) * t.sps + bank.half + 1 < (double)len) {
        double es = 0, cs = 0, lock = 0, mags = 0, abss = 0, vars = 0;
        std::complex<double> last(t.lastRe, t.lastIm);
        double midIm = t.midIm;
        const auto strobe = [&](double halfSteps) {
            float re, im;
            bank.at(x, (int64_t)std::floor((t.pos + halfSteps * t.sps / 2) * dsp::StrobeBank::kPhases + 0.5), re, im);
            return std::complex<double>(re, im) * std::polar(1.0, -(t.phase + halfSteps * t.sps / 2 * t.freq));
        };
        for (int k = 0; k < M; k++) {
            const std::complex<double> mid = strobe(2 * k), at = strobe(2 * k + 1);
            double i, q, e;
            if (t.mod == kXbOqpsk) { i = last.real(); q = mid.imag(); e = (last.real() - at.real()) * mid.real() + (midIm - mid.imag()) * last.imag(); }
            else { i = at.real(); q = at.imag(); e = (last.real() - at.real()) * mid.real() + (t.mod == kXbQpsk ? (last.imag() - at.imag()) * mid.imag() : 0); }
            i /= t.agc; q /= t.agc;
            es += unit(e / std::max(1e-6, (double)t.agc * t.agc));
            const double si = std::signbit(i) ? -1 : 1, sq = std::signbit(q) ? -1 : 1;
            const double c = unit(t.mod == kXbBpsk ? si * q : si * q - sq * i);
            const double a = t.mod == kXbBpsk ? std::fabs(i) : (std::fabs(i) + std::fabs(q)) / 2;
            cs += c; lock += std::fabs(c); abss += a; vars += (a - t.meanAbs) * (a - t.meanAbs);
            mags += std::sqrt((i * i + q * q) * (t.mod == kXbBpsk ? 1 : 0.5));
            I.push_back((float)i); Q.push_back((float)q);
            last = at; midIm = mid.imag(); n++;
        }
        t.agc = (float)std::max(3e-5, t.agc + 0.002 * t.agc * (mags - M));
        t.carrierLock += (float)(0.002 * (M - lock - M * t.carrierLock));
        t.varAbs += (float)(0.003 * (vars - M * t.varAbs));
        t.meanAbs += (float)(0.003 * (abss - M * t.meanAbs));
        t.pos += M * t.sps + t.tA * es * t.spsNom / 2;
        t.phase = std::remainder(t.phase + M * t.sps * t.freq + t.cA * cs, 2 * math::kPi);
        t.sps = std::clamp(t.sps + t.tB * es * t.spsNom, t.spsNom * 0.992, t.spsNom * 1.008);
        t.freq += t.cB * cs / t.spsNom;
        t.lastRe = (float)last.real(); t.lastIm = (float)last.imag(); t.midIm = (float)midIm;
    }
    return n;
}

// Shaped symbols with a carrier offset, a clock that is off and some noise
static std::vector<cf32> signal(XbMod mod, double sps, int syms, double freq, double ppm, float amp) {
    std::mt19937 r(11);
    std::normal_distribution<float> noise(0, 0.12f * amp);
    const double real = sps * (1 + ppm * 1e-6);
    std::vector<double> a((size_t)syms), b((size_t)syms);
    for (int k = 0; k < syms; k++) { a[(size_t)k] = r() & 1 ? 1 : -1; b[(size_t)k] = mod == kXbBpsk ? 0 : r() & 1 ? 1 : -1; }
    std::vector<cf32> x((size_t)(syms * sps));
    for (size_t n = 0; n < x.size(); n++) {
        double re = 0, im = 0;
        const double at = (double)n / real;
        for (int k = std::max(0, (int)at - 6); k <= std::min(syms - 1, (int)at + 6); k++) {
            re += a[(size_t)k] * dsp::rrc(at - k, 0.35);
            im += b[(size_t)k] * dsp::rrc(at - k - (mod == kXbOqpsk ? 0.5 : 0), 0.35);
        }
        const std::complex<double> v = std::complex<double>(re, im) * std::polar((double)amp, 0.1 + freq * (double)n);
        x[n] = cf32((float)v.real() + noise(r), (float)v.imag() + noise(r));
    }
    return x;
}

static void loops(XbMod mod, double sps) {
    const std::vector<cf32> x = signal(mod, sps, 6000, 0.0015, 40, 0.3f);
    dsp::StrobeBank bank;
    bank.design((std::max(4, (int)std::ceil(4 * sps)) + 1) & ~1, [&](double t) { return dsp::rrc(t / sps, 0.35); });
    xband::TrackState t;
    t.mod = mod; t.spsNom = t.sps = sps; t.tA = 0.02; t.tB = 1e-4; t.cA = 0.02; t.cB = 1e-4;
    t.pos = bank.half + sps / 2; t.agc = 0.4f;
    const size_t room = (size_t)((double)x.size() / (sps * 0.99)) + 2 * xband::kTrackBlock;
    std::vector<float> I(room), Q(room), pi, pq;
    // Call by call from the same state, about 64 symbols each. A strobe on the edge between two steps of 1/128 sample may fall on either side
    // of it (once in tens of thousands of symbols), which moves that symbol by about 0.01 and the rest of the call a little: a few calls may differ.
    size_t n = 0, calls = 0, off = 0;
    double worst = 0;
    for (size_t len = 128; len <= x.size(); len += (size_t)(64 * sps)) {
        xband::TrackState p = t;
        pi.clear(); pq.clear();
        const size_t got = xband::trackSymbols(t, bank, x.data(), len, I.data() + n, Q.data() + n), want = plainTrack(p, bank, x.data(), len, pi, pq);
        CHECK(got == want, "%d at %.2f: %zu symbols, plain %zu", (int)mod, sps, got, want);
        double d = 0;
        for (size_t k = 0; k < std::min(got, want); k++) d = std::max({d, (double)std::fabs(I[n + k] - pi[k]), (double)std::fabs(Q[n + k] - pq[k])});
        const auto apart = [](double a, double b, double by) { return std::fabs(a - b) > by; };
        const bool loop = apart(t.pos, p.pos, 1e-6) || apart(t.sps, p.sps, 1e-8) || apart(std::remainder(t.phase - p.phase, 2 * math::kPi), 0, 1e-6) || apart(t.freq, p.freq, 1e-8);
        const bool level = apart(t.agc, p.agc, 1e-5) || apart(t.carrierLock, p.carrierLock, 1e-5) || apart(t.meanAbs, p.meanAbs, 1e-5) || apart(t.varAbs, p.varAbs, 1e-5);
        const bool strobe = apart(t.lastRe, p.lastRe, 1e-5) || apart(t.lastIm, p.lastIm, 1e-5) || apart(t.midIm, p.midIm, 1e-5);
        calls++; off += d > 1e-5 || loop || level || strobe;
        worst = std::max(worst, d);
        n += got;
    }
    printf("  mod %d, %.2f samples a symbol, %d taps: %zu symbols, %zu of %zu calls differ, by %.2g at most, lock %.2f, carrier %.5f, clock %.6f\n", (int)mod, sps, bank.len, n, off, calls, worst, t.carrierLock, t.freq, t.sps / sps);
    CHECK(n > 5800 && calls > 80, "%d at %.2f: %zu symbols", (int)mod, sps, n);
    CHECK(off <= 3 && worst < 0.05, "%d at %.2f: %zu calls differ, by %g", (int)mod, sps, off, worst);
    CHECK(t.carrierLock > 0.6f && std::fabs(t.freq - 0.0015) < 5e-4, "%d at %.2f: not locked", (int)mod, sps);
}

static void mixer() {
    std::mt19937 r(3);
    std::normal_distribution<float> nd(0, 1);
    std::vector<cf32> x(5000), y(5000);
    for (auto& v : x) v = cf32(nd(r), nd(r));
    dsp::BlockMixer m;
    m.set(-0.7331); m.ph = 0.4;
    size_t at = 0;
    for (size_t n : {(size_t)1, (size_t)63, (size_t)64, (size_t)65, (size_t)1000, (size_t)3807}) {   // the phase goes on over blocks of any length
        std::copy_n(x.begin() + (std::ptrdiff_t)at, n, y.begin() + (std::ptrdiff_t)at);
        xband::mixBlock(m, &y[at], n, &y[at]);   // in place
        at += n;
    }
    CHECK(at == x.size(), "mixer: %zu samples", at);
    double worst = 0;
    for (size_t k = 0; k < x.size(); k++) worst = std::max(worst, std::abs(std::complex<double>(x[k]) * std::polar(1.0, 0.4 - 0.7331 * (double)k) - std::complex<double>(y[k])));
    printf("  mixer: worst difference %.2g\n", worst);
    CHECK(worst < 3e-6, "mixer: a sample differs by %g", worst);
}

int main() {
    mixer();
    for (XbMod mod : {kXbBpsk, kXbQpsk, kXbOqpsk}) for (double sps : {1.36, 1.9, 3.3}) loops(mod, sps);
    printf(fails ? "FAILED %d\n" : "OK\n", fails);
    return fails != 0;
}
