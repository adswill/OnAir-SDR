// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/time/als162_phase.h"
#include "dect2/dsp/fft_any.h"
#include "dect2/common/mathconst.h"
#include "dect2/time/time_proto.h"
#include <algorithm>
#include <cmath>

namespace dect2 {

namespace {
using cd = std::complex<double>;
using cf = std::complex<float>;
using dect2::math::kPi;
constexpr double kAcquireHz = 900;   // below the 1 kHz at which the neighbouring LF channels (+-9 kHz) fold in at 8 kHz
constexpr double kE = 15.85;         // the metric of a clean element: 100 samples of 1 - cos(phase), phase uniform over +-1 rad

// in place, radix 2
void fft(std::vector<cf>& x) { dect2::dsp::fftAny(x); }

// a sample against the carrier: 1 for the clean carrier, an impulse is held to 2
inline cd against(cf z, const cd& c, double norm) {
    double re = (z.real() * c.real() + z.imag() * c.imag()) * norm, im = (z.imag() * c.real() - z.real() * c.imag()) * norm;
    const double m = re * re + im * im;
    if (m > 4) { const double k = 2 / std::sqrt(m); re *= k; im *= k; }
    return cd(re, im);
}
} // namespace

void Als162Phase::reset() {
    ring_.assign(kRing, cf(0, 0)); prof_.assign(1000, cf(1, 0)); acq_.clear(); acqN_ = 0;
    n_ = 0; k_ = 0; sum_ = 0; sumN_ = 0; nco_ = 1; step_ = 1; prev_ = 0; slow_ = 0; last_ = 0; weak_ = 0; folded_ = 0; miss_ = 0; f_ = 0; df_ = 0; have_ = false;
}

void Als162Phase::acquire() {
    std::vector<cf> x(acq_);
    for (size_t i = 0; i < x.size(); i++) x[i] *= (float)(0.5 - 0.5 * std::cos(2 * kPi * (double)i / (double)x.size()));
    fft(x);
    const double bin = 8000.0 / kAcq;
    const int range = (int)(kAcquireHz / bin);
    auto p = [&](int k) { return (double)std::norm(x[(size_t)((k + kAcq) % kAcq)]); };
    int best = 0;
    for (int k = -range; k <= range; k++) if (p(k) > p(best)) best = k;
    double sum = 0;
    int cnt = 0;
    for (int k = -range; k <= range; k++) if (std::abs(k - best) > 4) { sum += p(k); cnt++; }
    if (!(p(best) > 30 * sum / cnt) || !(p(best) > 0)) return;   // no carrier line: try again with the next samples
    const double a = std::log(p(best - 1) + 1e-30), b = std::log(p(best) + 1e-30), c = std::log(p(best + 1) + 1e-30);
    const double den = a - 2 * b + c;
    const double f = (best + (den < 0 ? 0.5 * (a - c) / den : 0.0)) * bin;
    if (!have_ || std::fabs(f - f_) > 0.3) {   // another frequency: what was learnt does not fit it
        ring_.assign(kRing, cf(0, 0)); prof_.assign(1000, cf(1, 0)); folded_ = 0; prev_ = 0; df_ = 0;
        f_ = f; step_ = std::polar(1.0, -2 * kPi * f_ / 8000.0);
    }
    have_ = true; weak_ = 0;
}

bool Als162Phase::feed(cd z) {
    if (!have_ || weak_ >= 20) {
        if (acq_.empty()) acq_.assign(kAcq, cf(0, 0));
        acq_[acqN_] = cf((float)z.real(), (float)z.imag());
        if (++acqN_ == kAcq) { acqN_ = 0; weak_ = 0; acquire(); }
    }
    const cd v = z * nco_;
    nco_ *= step_;
    if ((++k_ & 4095) == 0) nco_ /= std::abs(nco_);
    slow_ += (v - slow_) * (1.0 / 1600);
    last_ = v;
    sum_ += v;
    if (++sumN_ < 8) return false;
    ring_[(size_t)(n_ & (kRing - 1))] = have_ ? cf((float)(sum_.real() / 8), (float)(sum_.imag() / 8)) : cf(0, 0);
    n_++;
    sum_ = 0; sumN_ = 0;
    return true;
}

// sample i against the carrier c found around i0. The carrier still turns by df_: a radio that warms up leaves a steady 0.25 Hz at 0.05 Hz/s, 0.8 rad
// at the ends of the second, as much as an element
cd Als162Phase::rel(int64_t i, int64_t i0, const cd& c, double norm) const {
    return against(at(i), c * std::polar(1.0, 2 * kPi * df_ * (double)(i - i0) / 1000.0), norm);
}

// the carrier over the 1 s around sample i0; coherence: its size against the rms of the samples (1 a clean carrier, 0.03 noise)
cd Als162Phase::carrier(int64_t i0, double* coherence) const {
    double pw = 0;
    int got = 0;
    for (int64_t i = i0 - 500; i < i0 + 500; i++) { const double m = std::norm(at(i)); pw += m; got += m > 0; }
    if (got < 200) { if (coherence) *coherence = 0; return 0; }   // lost samples come as zeros
    const double lim = 6 * pw / got;
    const cd w = std::polar(1.0, -2 * kPi * df_ / 1000.0);
    cd r = std::polar(1.0, 2 * kPi * df_ * 0.5), s = 0;
    double used = 0;
    int cnt = 0;
    for (int64_t i = i0 - 500; i < i0 + 500; i++) {
        const cf v = at(i);
        const double m = std::norm(v);
        if (m > 0 && m <= lim) {
            s += cd(v.real() * r.real() - v.imag() * r.imag(), v.real() * r.imag() + v.imag() * r.real());
            used += m; cnt++;
        }
        r = cd(r.real() * w.real() - r.imag() * w.imag(), r.real() * w.imag() + r.imag() * w.real());
    }
    if (cnt < 200) { if (coherence) *coherence = 0; return 0; }
    const cd c = s / (double)cnt;
    if (coherence) *coherence = std::abs(c) / std::sqrt(used / cnt);
    return c;
}

Als162Phase::Second Als162Phase::second() {
    Second out;
    const int64_t mid = n_ - 1000;
    double coh = 0;
    const cd c = have_ && mid >= 500 ? carrier(mid, &coh) : cd(0, 0);
    if (coh > 0.25) {
        if (std::abs(prev_) > 0) {   // the frequency still left: the turn of the carrier in a second
            const double e = std::arg(c * std::conj(prev_)) / (2 * kPi);
            df_ = e;
            f_ += 0.2 * e;
            step_ = std::polar(1.0, -2 * kPi * f_ / 8000.0);
        }
        prev_ = c; miss_ = 0;
        const double norm = 1 / std::norm(c);
        const float a = (float)std::max(0.15, 1.0 / ++folded_);
        for (int64_t i = mid - 500; i < mid + 500; i++) {
            if (std::norm(at(i)) == 0) continue;
            const cd v = rel(i, mid, c, norm);
            cf& p = prof_[(size_t)(i % 1000)];
            p += a * (cf((float)v.real(), (float)v.imag()) - p);
        }
        out.levelDb = (float)(20 * std::log10(std::abs(c) + 1e-12));
    } else {
        prev_ = 0; miss_++;
    }
    out.cfoHz = f_;

    // the element against the folded second; the 100 ms before it is quiet
    double er[100], ei[100];
    for (int k = 0; k < 100; k++) { const double e = als162Element((k - 50 + 0.5) / 1000.0); er[k] = std::cos(e) - 1; ei[k] = std::sin(e); }
    std::vector<double> quiet(2001, 0.0);
    for (int i = 0; i < 2000; i++) quiet[(size_t)i + 1] = quiet[(size_t)i] + std::fabs(prof_[(size_t)(i % 1000)].imag());
    std::vector<double> sc(1000), m(1000);
    int best = 0;
    for (int t = 0; t < 1000; t++) {
        double s = 0;
        for (int k = 0; k < 100; k++) { const cf p = prof_[(size_t)((t + 950 + k) % 1000)]; s += p.real() * er[k] + p.imag() * ei[k]; }
        m[(size_t)t] = s;
        sc[(size_t)t] = s - 0.2 * (quiet[(size_t)(t + 945)] - quiet[(size_t)(t + 850)]);
        if (sc[(size_t)t] > sc[(size_t)best]) best = t;
    }
    const double a = sc[(size_t)((best + 999) % 1000)], b = sc[(size_t)best], d = sc[(size_t)((best + 1) % 1000)];
    const double den = a - 2 * b + d;
    const double dl = den < 0 ? std::max(-0.5, std::min(0.5, 0.5 * (a - d) / den)) : 0.0;
    out.phase = std::fmod((best + dl) / 1000.0 + 10.0, 1.0);
    // lost samples (up to 2 s) do not lose the second mark: what was folded before still says where it is
    out.depth = coh > 0.25 || (miss_ <= 4 && folded_ >= 4) ? std::max(0.0, std::min(1.0, (m[(size_t)best] + kE) / (2 * kE))) : 0.0;
    if (out.depth < 0.4) weak_++; else weak_ = 0;
    return out;
}

double Als162Phase::metric(int64_t i0, double offsetMs, const cd& c) const {
    const double norm = 1 / std::norm(c);
    double s = 0;
    for (int k = -50; k < 50; k++) {
        const int64_t i = i0 + (int64_t)std::floor(offsetMs) + k;
        const double e = als162Element(((double)(i - i0) + 0.5 - offsetMs) / 1000.0);
        const cd v = rel(i, i0, c, norm);
        s += v.real() * (std::cos(e) - 1) + v.imag() * std::sin(e);
    }
    return s;
}

uint8_t Als162Phase::read(double S, float& snrDb, float& extraRad) const {
    using namespace timesig;
    const int64_t i0 = (int64_t)std::llround(S * 1000);
    const double off = S * 1000 - (double)i0;
    double coh = 0;
    const cd c = carrier(i0, &coh);
    extraRad = 0;
    if (coh <= 0.25) return SUnknown;
    const double norm = 1 / std::norm(c);
    double pw = 0, q = 0, x = 0;
    for (int64_t i = i0 - 50; i < i0 + 150; i++) pw += std::norm(at(i));
    for (int64_t i = i0 - 145; i < i0 - 55; i++) { const double v = rel(i, i0, c, norm).imag(); q += v * v; }
    for (int64_t i = i0 + 180; i < i0 + 840; i++) { const double v = rel(i, i0, c, norm).imag(); x += v * v; }
    q /= 90; x /= 660;
    snrDb = (float)std::min(60.0, -10 * std::log10(std::max(q, 1e-6)));
    extraRad = (float)std::sqrt(std::max(0.0, x - q));
    if (pw * norm / 200 < 0.3) return SUnknown;   // lost samples
    const double m0 = metric(i0, off, c);
    if (m0 < -0.25 * kE) return SNone;
    if (m0 < 0.25 * kE) return SUnknown;
    const double m1 = metric(i0, off + 100, c);
    return m1 > 0.15 * kE ? S1 : m1 < -0.15 * kE ? S0 : SUnknown;
}

double Als162Phase::edgeMs(double S) const {
    const int64_t i0 = (int64_t)std::llround(S * 1000);
    const double off = S * 1000 - (double)i0;
    const cd c = carrier(i0, nullptr);
    if (std::norm(c) == 0) return NAN;
    double m[11];
    int best = 0;
    for (int k = 0; k < 11; k++) { m[k] = metric(i0, off + (k - 5) * 2.0, c); if (m[k] > m[best]) best = k; }
    if (best == 0 || best == 10 || m[best] < 0.25 * kE) return NAN;
    const double den = m[best - 1] - 2 * m[best] + m[best + 1];
    return (best - 5 + (den < 0 ? 0.5 * (m[best - 1] - m[best + 1]) / den : 0.0)) * 2.0;
}

float Als162Phase::audio() const {
    const double n = std::norm(slow_);
    if (n <= 0) return 0;
    const double q = (last_.imag() * slow_.real() - last_.real() * slow_.imag()) / n;
    const double k = (double)(k_ % 10) / 10.0;   // 800 Hz at 8 kHz
    return std::fabs(q) > 0.45 ? (float)(0.4 * std::sin(2 * kPi * k)) : 0.f;
}

}  // namespace dect2
