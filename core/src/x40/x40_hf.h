// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Shared pieces of the HF utility decoders: the channel at about 8 ksps, an averaged spectrum, tone power, and an M-ary FSK tone receiver.
#pragma once
#include "x40_dsp.h"

namespace dect2::x40::hf {

// Any input rate from 8 ksps to the working rate, keeping about +-3.5 kHz
struct Front {
    Decimator dec;
    double rate = 8000;
    bool configure(double fs) {
        if (fs < 7999) return false;
        const int d = std::max(1, (int)(fs / 7999.0));
        if (!dec.configure(fs, d, 3500)) return false;
        rate = dec.outRate();
        return true;
    }
};

// Averaged power spectrum (Hann window of w samples, half overlap); read it by frequency, either side of zero
struct Spectrum {
    std::vector<double> p;
    double binHz = 1;
    void make(const cf32* x, size_t n, size_t w, double rate) {
        size_t nf = 256; while (nf < w) nf *= 2;
        p.assign(nf, 0.0); binHz = rate / (double)nf;
        std::vector<cf32> f;
        for (size_t s = 0; s + w <= n; s += w / 2) {
            f.assign(nf, cf32());
            for (size_t i = 0; i < w; i++) f[i] = x[s + i] * (float)(0.5 - 0.5 * std::cos(2 * kPi * (i + 0.5) / w));
            fftx(f);
            for (size_t k = 0; k < nf; k++) p[k] += std::norm(f[k]);
        }
    }
    double at(double hz) const {
        const long n = (long)p.size(), k = std::lround(hz / binHz);
        return p[(size_t)(((k % n) + n) % n)];
    }
    double floorLevel() const {
        std::vector<double> v = p;
        std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
        return v[v.size() / 2];
    }
};

// |sum of x e^(-j 2 pi f t)|^2 over len samples
inline double tonePower(const cf32* x, size_t len, double f, double rate) {
    const double a = -2 * kPi * f / rate;
    const float cs = (float)std::cos(a), sn = (float)std::sin(a);
    float pr = 1, pi = 0, sr = 0, si = 0;
    for (size_t i = 0; i < len; i++) {
        const float xr = x[i].real(), xi = x[i].imag();
        sr += xr * pr - xi * pi; si += xr * pi + xi * pr;
        const float t = pr * cs - pi * sn; pi = pr * sn + pi * cs; pr = t;
    }
    return (double)sr * sr + (double)si * si;
}

// tonePower of n frequencies over the same samples. The recurrence of one tone waits on itself; 16 side by side fill the vector units.
inline void tonePowers(const cf32* x, size_t len, const double* f, int n, double rate, double* out) {
    constexpr int W = 16;
    for (int b = 0; b < n; b += W) {
        const int m = std::min(W, n - b);
        float cs[W], sn[W], pr[W], pi[W], sr[W], si[W];
        for (int t = 0; t < W; t++) {
            const double a = -2 * kPi * f[b + std::min(t, m - 1)] / rate;
            cs[t] = (float)std::cos(a); sn[t] = (float)std::sin(a); pr[t] = 1; pi[t] = sr[t] = si[t] = 0;
        }
        for (size_t i = 0; i < len; i++) {
            const float xr = x[i].real(), xi = x[i].imag();
            for (int t = 0; t < W; t++) {
                sr[t] += xr * pr[t] - xi * pi[t]; si[t] += xr * pi[t] + xi * pr[t];
                const float u = pr[t] * cs[t] - pi[t] * sn[t]; pi[t] = pr[t] * sn[t] + pi[t] * cs[t]; pr[t] = u;
            }
        }
        for (int t = 0; t < m; t++) out[b + t] = (double)sr[t] * sr[t] + (double)si[t] * si[t];
    }
}

struct Sym {
    int tone;        // index in the receiver's comb
    float q;         // strongest tone over the median of all of them
    float snr;       // signal over noise in 3 kHz, linear
};

inline float snrDbOf(double linear) { return toDb((float)std::max(linear, 1e-3)); }

// M-ary FSK: k tones spaced "spacing" apart, the first somewhere in [f0Lo, f0Hi]. acquire() searches the buffered signal for the tone set and the
// symbol clock; next() then follows both, one symbol at a time.
class Tones {
public:
    void configure(double rate, double baud, double spacing, double f0Lo, double f0Hi, int k, double keepSec, int phases) {
        rate_ = rate; len_ = rate / baud; spacing_ = spacing; lo_ = f0Lo; hi_ = f0Hi; k_ = k; phases_ = phases;
        keep_ = (size_t)(keepSec * rate);
        reset();
    }
    void reset() { buf_.clear(); pos_ = 0; fresh_ = 0; }
    void push(cf32 a) { buf_.push_back(a); fresh_++; }
    // true about once a second while there is enough to search
    bool due() {
        if (fresh_ < (size_t)rate_) return false;
        fresh_ = 0;
        if (buf_.size() > keep_) buf_.erase(buf_.begin(), buf_.end() - (long)keep_);
        return buf_.size() >= 2 * (size_t)rate_;
    }
    std::vector<Sym> acquire() {
        const size_t n = buf_.size(), L = (size_t)std::lround(len_);
        Spectrum s; s.make(buf_.data(), n, std::min(n, 2 * L), rate_);
        const double fl = s.floorLevel();
        double best = -1;
        for (double f = lo_; f <= hi_; f += s.binHz) {
            double sc = 0;
            for (int i = 0; i < k_; i++) sc += std::max(0.0, s.at(f + i * spacing_) - 2 * fl);
            if (sc > best) { best = sc; f0_ = f; }
        }
        std::vector<Sym> out, cur;
        double bestQ = -1;
        for (int ph = 0; ph < phases_; ph++) {
            cur.clear();
            double sum = 0, p = ph * len_ / phases_;
            for (; (size_t)p + L <= n; p += len_) { cur.push_back(decide((size_t)p)); sum += std::min(cur.back().q, 200.f); }
            if (!cur.empty() && sum / (double)cur.size() > bestQ) { bestQ = sum / (double)cur.size(); out = cur; pos_ = p; }
        }
        if (!out.empty()) refine(out);
        return out;
    }
    // the next symbol after acquire(); false until enough samples are here
    bool next(Sym& out, bool follow) {
        const size_t L = (size_t)std::lround(len_), step = L / 8;
        if (pos_ < (double)step || (size_t)pos_ + L + step > buf_.size()) return false;
        const size_t a = (size_t)pos_;
        out = decide(a);
        if (follow) {
            const double f = f0_ + out.tone * spacing_, df = std::min(spacing_, rate_ / len_) / 4;
            const double e = tonePower(&buf_[a - step], L, f, rate_), c = tonePower(&buf_[a], L, f, rate_), l = tonePower(&buf_[a + step], L, f, rate_);
            const double m = tonePower(&buf_[a], L, f - df, rate_), h = tonePower(&buf_[a], L, f + df, rate_);
            if (c > 0) {
                pos_ += 0.03 * len_ * (l - e) / (e + c + l);
                f0_ += 0.15 * df * (h - m) / (h + c + m);
            }
        }
        pos_ += len_;
        if (pos_ > 4 * len_ + (double)keep_) { const size_t cut = (size_t)(pos_ - 2 * len_); buf_.erase(buf_.begin(), buf_.begin() + (long)cut); pos_ -= (double)cut; }
        return true;
    }
    // forget everything already read
    void drop() {
        const size_t cut = std::min(buf_.size(), (size_t)std::max(0.0, pos_));
        buf_.erase(buf_.begin(), buf_.begin() + (long)cut);
        pos_ = 0;
    }
    double f0() const { return f0_; }
    int tones() const { return k_; }
private:
    // The averaged spectrum places the comb only roughly (keying adds lines between the tones), and the capped quality above cannot tell
    // close clock phases apart. Pick both again by the energy the strongest tones collect, up to half a spacing either way.
    void refine(std::vector<Sym>& syms) {
        const size_t n = buf_.size(), L = (size_t)std::lround(len_);
        const double p0 = pos_ - (double)syms.size() * len_;
        double best = -1, bestDf = 0, bestP = p0;
        for (int j = 0; j < 2 * phases_; j++) {
            double start = p0 + j * len_ / (2 * phases_);
            while (start >= len_) start -= len_;
            if (start < 0) start = 0;
            double sum[9] = {}, f[27], e[27], p = start;
            for (size_t i = 0; i < syms.size() && (size_t)p + L <= n; i++, p += len_) {
                // three tones at each of the nine offsets, all over this one symbol
                for (int d = -4; d <= 4; d++)
                    for (int t = -1; t <= 1; t++) f[3 * (d + 4) + t + 1] = f0_ + d * spacing_ / 8 + (syms[i].tone + t) * spacing_;
                tonePowers(&buf_[(size_t)p], L, f, 27, rate_, e);
                for (int d = 0; d < 9; d++) sum[d] += std::max({0.0, e[3 * d], e[3 * d + 1], e[3 * d + 2]});
            }
            for (int d = -4; d <= 4; d++) if (sum[d + 4] > best) { best = sum[d + 4]; bestDf = d * spacing_ / 8; bestP = start; }
        }
        f0_ += bestDf;
        syms.clear();
        double p = bestP;
        for (; (size_t)p + L <= n; p += len_) syms.push_back(decide((size_t)p));
        pos_ = p;
    }
    Sym decide(size_t a) {
        const size_t L = (size_t)std::lround(len_);
        pw_.resize((size_t)k_); fq_.resize((size_t)k_);
        for (int i = 0; i < k_; i++) fq_[(size_t)i] = f0_ + i * spacing_;
        tonePowers(&buf_[a], L, fq_.data(), k_, rate_, pw_.data());
        const int w = (int)(std::max_element(pw_.begin(), pw_.end()) - pw_.begin());
        const double top = pw_[(size_t)w];
        std::nth_element(pw_.begin(), pw_.begin() + k_ / 2, pw_.end());
        const double med = std::max(pw_[(size_t)(k_ / 2)], top * 1e-5 + 1e-20);
        const double noise3k = med / 0.693 * 3000.0 * len_ / rate_;
        return {w, (float)(top / med), (float)std::max(0.0, (top - med) / noise3k)};
    }
    std::vector<cf32> buf_;
    std::vector<double> pw_, fq_;
    double rate_ = 8000, len_ = 800, spacing_ = 40, lo_ = 0, hi_ = 0, f0_ = 0, pos_ = 0;
    int k_ = 2, phases_ = 8;
    size_t keep_ = 0, fresh_ = 0;
};

} // namespace dect2::x40::hf
