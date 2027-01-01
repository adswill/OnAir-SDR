// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The carrier channeliser (carrierfind.h) and the rational resampler after the speed work:
//  - RationalResampler gives the same samples however the input is cut into blocks (its buffer keeps a consumed head between calls), to the
//    last bit with the portable kernels and within 1e-6 with Accelerate (vDSP_desamp's own rounding depends on the length of the call);
//  - Channelizer's table mixer (float table plus a double phasor per 1024 samples) against a plain std::complex<double> phasor mixer feeding
//    the same resampler: within 1e-6 at an rms of 0.2 (the float products), over 10^6 samples so phasor drift would show;
//  - CarrierFinder finds the same carriers when it is fed in odd block sizes.
#include "dect2/dsp/carrierfind.h"
#include "dect2/dsp/resampler.h"
#include <cmath>
#include <complex>
#include <cstdio>
#include <random>
#include <vector>

using namespace dect2;

namespace {
int fails = 0;
bool close(const std::vector<cf32>& a, const std::vector<cf32>& b) {
    if (a.size() != b.size()) return false;
#if defined(__APPLE__) && !defined(DECT2_PORTABLE)
    const float tol = 1e-6f;
#else
    const float tol = 0.f;
#endif
    for (size_t i = 0; i < a.size(); i++) if (std::abs(a[i] - b[i]) > tol) return false;
    return true;
}
void check(bool ok, const char* what) { printf("%s: %s\n", ok ? "ok  " : "FAIL", what); if (!ok) fails++; }

std::vector<cf32> tones(size_t n, double rate) {
    std::vector<cf32> v(n);
    std::mt19937 rng(5);
    std::normal_distribution<float> nd(0.f, 0.02f);
    const double f[3] = {-412500, 12500, 300000};
    for (size_t i = 0; i < n; i++) {
        std::complex<double> s = 0;
        for (double hz : f) s += std::polar(0.2, 2 * M_PI * hz * (double)i / rate);
        v[i] = cf32((float)s.real() + nd(rng), (float)s.imag() + nd(rng));
    }
    return v;
}
} // namespace

int main() {
    const double rate = 2.4e6;
    const auto x = tones(1000000, rate);
    {   // block-size independence of the resampler
        RationalResampler a, b; a.configure(rate, 48e3, nullptr, 12500); b.configure(rate, 48e3, nullptr, 12500);
        std::vector<cf32> oa, ob;
        a.process(x.data(), x.size(), oa);
        std::mt19937 rng(1);
        for (size_t i = 0; i < x.size();) { const size_t n = std::min<size_t>(x.size() - i, 1 + rng() % 9000); b.process(x.data() + i, n, ob); i += n; }
        check(close(oa, ob), "RationalResampler: same output for one block and for random blocks");
        RationalResampler c, d; c.configure(10e6, 64e6 / 7); d.configure(10e6, 64e6 / 7);
        std::vector<cf32> oc, od;
        c.process(x.data(), x.size(), oc);
        for (size_t i = 0; i < x.size(); i += 16384) d.process(x.data() + i, std::min<size_t>(16384, x.size() - i), od);
        check(close(oc, od), "RationalResampler 10 -> 9.142857 Msps: same output in 16384-sample blocks");
    }
    {   // table mixer against a double phasor
        const double shift = 300000 + 37.5;
        Channelizer ch; ch.configure(rate, 48e3, shift, 12500);
        Channelizer ref; ref.configure(rate, 48e3, 0, 12500);   // shift 0: its mixer does nothing, the same filters
        std::vector<cf32> o1, o2, mix(x.size());
        const std::complex<double> st = std::polar(1.0, -2 * M_PI * shift / rate);
        std::complex<double> p(1, 0);
        for (size_t i = 0; i < x.size(); i++) { mix[i] = cf32((float)(x[i].real() * p.real() - x[i].imag() * p.imag()), (float)(x[i].real() * p.imag() + x[i].imag() * p.real())); p *= st; }
        ref.process(mix.data(), mix.size(), o2);
        for (size_t i = 0; i < x.size(); i += 5000) ch.process(x.data() + i, std::min<size_t>(5000, x.size() - i), o1);
        double err = 0, pw = 0;
        const size_t n = std::min(o1.size(), o2.size());
        for (size_t i = 0; i < n; i++) { err = std::max(err, (double)std::abs(o1[i] - o2[i])); pw += std::norm(o2[i]); }
        const double rms = std::sqrt(pw / std::max<size_t>(1, n));
        printf("      table mixer: max error %.2e of rms %.3f over %zu outputs\n", err, rms, n);
        check(o1.size() == o2.size() && rms > 0.1 && err < 1e-6, "Channelizer table mixer matches a double phasor mixer");
    }
    // the channel filter: flat over the channel and closed to what folds into it, at every rate of a radio (it was as long as the filter of a small
    // decimation at all of them, so at 10 Msps a carrier 100 kHz away came through at -2 dB and the channel had 7 dB more noise)
    for (double fs : {2.4e6, 6e6, 10e6, 20e6, 61.44e6}) {
        auto gainDb = [&](double hz) {
            Channelizer ch; ch.configure(fs, 48e3, 0, 8000);
            std::vector<cf32> t((size_t)(fs * 0.02)), y;
            for (size_t i = 0; i < t.size(); i++) t[i] = cf32(std::polar(1.0, 2 * M_PI * std::fmod(hz * (double)i / fs, 1.0)));
            ch.process(t.data(), t.size(), y);
            double pw = 0; size_t n = 0;
            for (size_t i = y.size() / 2; i < y.size(); i++, n++) pw += std::norm(y[i]);
            return 10 * std::log10(pw / (double)std::max<size_t>(1, n) + 1e-20);
        };
        double worst = -200;
        for (double hz : {44e3, 48e3, 52e3, 75e3, 96e3, 100e3, 250e3}) worst = std::max(worst, gainDb(hz));
        const double edge = gainDb(4000);
        printf("      channel filter at %.2f Msps: %.2f dB at the channel edge, at most %.0f dB outside\n", fs / 1e6, edge, worst);
        check(edge > -0.5 && worst < -55, "Channelizer: a flat channel, and nothing from outside in it");
    }
    // A narrow channel out of a wide capture goes down in two steps: the same samples at the same times as the one steep filter gives, nothing folded in
    // from anywhere in the capture, whatever the block size
    for (double fs : {2.4e6, 2.048e6, 1e6, 10e6}) for (double out : {12e3, 48e3}) {
        const double occ = out == 12e3 ? 10e3 : 12.5e3;
        std::mt19937 rng(9);
        std::normal_distribution<float> nd(0.f, 0.1f);
        std::vector<cf32> v((size_t)(fs * 0.1)), a, b, c;
        for (size_t i = 0; i < v.size(); i++) {                             // three tones inside the channel
            std::complex<double> q = 0;
            for (double hz : {-0.45 * occ, 0.1 * occ, 0.4 * occ}) q += std::polar(0.2, 2 * M_PI * hz * (double)i / fs);
            v[i] = cf32(q);
        }
        Channelizer two; two.configure(fs, out, 0, occ); two.process(v.data(), v.size(), a);
        RationalResampler one; one.configure(fs, out, nullptr, occ); one.process(v.data(), v.size(), b);
        Channelizer odd; odd.configure(fs, out, 0, occ);
        for (size_t i = 0; i < v.size();) { const size_t n = std::min<size_t>(v.size() - i, 1 + rng() % 700); odd.process(v.data() + i, n, c); i += n; }
        double e = 0, pw = 0;
        const size_t m = std::min(a.size(), b.size());
        for (size_t i = m / 4; i < m * 3 / 4; i++) { e += std::norm(a[i] - b[i]); pw += std::norm(b[i]); }
        const double errDb = 10 * std::log10(e / pw + 1e-20);
        bool same = a.size() >= c.size() && a.size() - c.size() < 50;
        for (size_t i = 0; same && i < c.size(); i++) same = std::abs(a[i] - c[i]) < 1e-6f;
        double worst = -200, at = 0;
        for (int t = 0; t < 400; t++) {                                     // (every eighth of them on an edge of the first step's folds)
            double hz = (rng() % 2 ? 1 : -1) * (out - 0.5 * occ + (0.5 * fs - out) * (rng() % 100000) / 1e5);
            if (t % 8 == 0) hz = std::round(hz / out) * out + 0.5 * occ;
            if (std::abs(hz) < out - 0.5 * occ || std::abs(hz) > 0.5 * fs) continue;
            std::vector<cf32> y, x1((size_t)(fs * 0.012));
            for (size_t i = 0; i < x1.size(); i++) x1[i] = cf32(std::polar(1.0, 2 * M_PI * std::fmod(hz * (double)i / fs, 1.0)));
            Channelizer ch; ch.configure(fs, out, 0, occ); ch.process(x1.data(), x1.size(), y);
            double p = 0; size_t n = 0;
            for (size_t i = y.size() * 2 / 5; i < y.size() * 3 / 5; i++, n++) p += std::norm(y[i]);
            const double g = 10 * std::log10(p / (double)std::max<size_t>(1, n) + 1e-20);
            if (g > worst) { worst = g; at = hz; }
        }
        printf("      %.3f Msps to %.0f kHz: %.1f dB from the one-step filter, at most %.1f dB from outside (%.0f Hz)\n", fs / 1e6, out / 1e3, errDb, worst, at);
        check(errDb < -55 && m > 0 && same && worst < -60, "Channelizer: two steps give what one gave");
    }
    {   // the finder in odd block sizes
        CarrierCfg cfg; cfg.stepHz = 12500; cfg.debounceSec = 0.05;
        CarrierFinder a, b; a.configure(rate, cfg); b.configure(rate, cfg);
        a.feed(x.data(), x.size());
        for (size_t i = 0; i < x.size(); i += 777) b.feed(x.data() + i, std::min<size_t>(777, x.size() - i));
        bool same = a.carriers().size() == b.carriers().size() && a.carriers().size() == 3;
        for (size_t i = 0; same && i < a.carriers().size(); i++) same = a.carriers()[i].hz == b.carriers()[i].hz && a.carriers()[i].levelDb == b.carriers()[i].levelDb;
        printf("      finder: %zu carriers\n", a.carriers().size());
        check(same, "CarrierFinder: the three carriers, the same for one block and for 777-sample blocks");
    }
    printf(fails ? "channelizer mix: %d failure(s)\n" : "channelizer mix: all passed\n", fails);
    return fails ? 1 : 0;
}
