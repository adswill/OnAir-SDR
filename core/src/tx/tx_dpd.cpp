// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Digital predistortion: predistorter, alignment, identification, controller (tx_dpd.h, docs/TX-DPD.md).
#include "dect2/tx/tx_dpd.h"
#include "dect2/dsp/fft_any.h"
#include "dect2/tx/tx_measure.h"
#include "dect2/common/thread_name.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <numeric>

namespace dect2 {
namespace dpd {

namespace {

using cf = std::complex<float>;
using cd = std::complex<double>;
constexpr double kPi = 3.14159265358979323846;

// complex products written out: std::complex's operator* checks for NaN and is slow
inline cf cmul(cf a, cf b) { return cf(a.real() * b.real() - a.imag() * b.imag(), a.real() * b.imag() + a.imag() * b.real()); }
inline cd cmulc(cd a, cd b) { return cd(a.real() * b.real() - a.imag() * b.imag(), a.real() * b.imag() + a.imag() * b.real()); }          // a * b
inline cd cmulj(cd a, cd b) { return cd(a.real() * b.real() + a.imag() * b.imag(), a.imag() * b.real() - a.real() * b.imag()); }          // a * conj(b)
inline double db10(double r) { return 10.0 * std::log10(std::max(r, 1e-30)); }
inline double db20(double r) { return 20.0 * std::log10(std::max(r, 1e-30)); }

size_t nextPow2(size_t n) { size_t p = 1; while (p < n) p <<= 1; return p; }

// ---- FFT (radix 2, double) ------------------------------------------------------------------------------------------------------------------
void fft(std::vector<cd>& a, bool inverse) {
    dsp::fftAny(a, inverse);
    if (inverse) for (auto& v : a) v /= (double)a.size();
}

// c[L] = sum_i a[i] * b[i+L], L = 0 .. nb-na (real sequences, na <= nb)
std::vector<double> xcorr(const std::vector<double>& a, const std::vector<double>& b) {
    const size_t S = nextPow2(a.size() + b.size());
    std::vector<cd> A(S), B(S);
    for (size_t i = 0; i < a.size(); i++) A[i] = a[i];
    for (size_t i = 0; i < b.size(); i++) B[i] = b[i];
    fft(A, false); fft(B, false);
    for (size_t i = 0; i < S; i++) A[i] = cmulj(B[i], A[i]);   // B * conj(A)
    fft(A, true);
    std::vector<double> c(b.size() - a.size() + 1);
    for (size_t L = 0; L < c.size(); L++) c[L] = A[L].real();
    return c;
}

// sub-sample peak position by a parabola through the three values around index i (returns the offset in (-0.5, 0.5))
double parabolic(double l, double c, double r) {
    const double den = l - 2.0 * c + r;
    if (std::fabs(den) < 1e-30) return 0;
    return std::max(-0.5, std::min(0.5, 0.5 * (l - r) / den));
}

double bessel0(double x) {
    double s = 1, t = 1;
    for (int k = 1; k < 40; k++) { t *= (x / (2.0 * k)) * (x / (2.0 * k)); s += t; if (t < 1e-14 * s) break; }
    return s;
}

// ---- windowed-sinc interpolation ----------------------------------------------------------------------------------------------------------
// Value of a band-limited sequence at a fractional position. cutoff is the share of the input's Nyquist band that is kept (1: all of it); a cutoff
// below 1 makes the same call a low-pass + sample-rate change (the positions then advance by more than one input sample per output).
class Interp {
public:
    explicit Interp(double cutoff) {
        const double c = std::max(0.02, std::min(1.0, cutoff));
        half_ = (int)std::ceil(8.0 / c);
        T_ = 2 * half_;
        tab_.assign((size_t)(kPh + 1) * (size_t)T_, 0.f);
        const double beta = 8.0, i0b = bessel0(beta);
        for (int p = 0; p <= kPh; p++) {
            const double f = (double)p / kPh;
            double sum = 0;
            float* row = &tab_[(size_t)p * (size_t)T_];
            for (int j = 0; j < T_; j++) {
                const double t = (double)(j - half_ + 1) - f;
                const double u = t / (double)half_;
                double h = 0;
                if (std::fabs(u) < 1.0) {
                    const double x = kPi * c * t;
                    const double s = std::fabs(x) < 1e-12 ? 1.0 : std::sin(x) / x;
                    h = c * s * bessel0(beta * std::sqrt(1.0 - u * u)) / i0b;
                }
                row[j] = (float)h;
                sum += h;
            }
            if (sum != 0) for (int j = 0; j < T_; j++) row[j] = (float)(row[j] / sum);   // exact gain 1 at DC for every fraction
        }
    }
    int half() const { return half_; }
    // p must satisfy half-1 <= floor(p) and floor(p) + half <= n-1
    cf at(const cf* x, double p) const {
        const double fl = std::floor(p);
        const long i0 = (long)fl;
        const double fp = (p - fl) * kPh;
        const int ph = std::min((int)fp, kPh - 1);
        const float a = (float)(fp - ph);
        const float* h0 = &tab_[(size_t)ph * (size_t)T_];
        const float* h1 = h0 + T_;
        const float* xf = reinterpret_cast<const float*>(x + (i0 - half_ + 1));
        float r0 = 0, i0r = 0, r1 = 0, i1 = 0;
        for (int j = 0; j < T_; j++) {
            const float xr = xf[2 * j], xi = xf[2 * j + 1];
            r0 += h0[j] * xr; i0r += h0[j] * xi;
            r1 += h1[j] * xr; i1 += h1[j] * xi;
        }
        return cf(r0 + a * (r1 - r0), i0r + a * (i1 - i0r));
    }
private:
    static constexpr int kPh = 256;
    int half_ = 8, T_ = 16;
    std::vector<float> tab_;
};

// out[k] = src at position a + b*k for k in [0, nOut); samples whose position the source cannot supply stay 0. [k0, k1) is the valid range.
void resampleLine(const cf* src, size_t n, double a, double b, size_t nOut, const Interp& it, std::vector<cf>& out, size_t& k0, size_t& k1) {
    out.assign(nOut, cf(0.f, 0.f));
    k0 = k1 = 0;
    if (n < (size_t)(2 * it.half() + 2) || nOut == 0 || b <= 0) return;
    const double lo = (double)(it.half() - 1), hi = (double)n - (double)it.half() - 1.0;
    double kmin = std::ceil((lo - a) / b), kmax = std::floor((hi - a) / b);
    kmin = std::max(0.0, kmin);
    kmax = std::min((double)nOut - 1.0, kmax);
    if (kmax < kmin) return;
    k0 = (size_t)kmin; k1 = (size_t)kmax + 1;
    for (size_t k = k0; k < k1; k++) out[k] = it.at(src, a + b * (double)k);
}

// mean |s|^2 in bins of 1/binRate seconds
std::vector<double> binPower(const cf* s, size_t n, double rate, double binRate) {
    const size_t nb = (size_t)((double)n * binRate / rate);
    std::vector<double> sum(nb, 0.0), cnt(nb, 0.0);
    const double k = binRate / rate;
    for (size_t i = 0; i < n; i++) {
        const size_t b = (size_t)((double)i * k);
        if (b >= nb) break;
        sum[b] += (double)s[i].real() * s[i].real() + (double)s[i].imag() * s[i].imag();
        cnt[b] += 1.0;
    }
    for (size_t b = 0; b < nb; b++) sum[b] = cnt[b] > 0 ? sum[b] / cnt[b] : 0.0;
    return sum;
}

// ---- carrier offset ----------------------------------------------------------------------------------------------------------------------------
// z = y * conj(u) carries the offset as a rotation of f/rate cycles per sample (and the amplifier's phase distortion, which averages out). The estimate
// starts with lag 1 (unambiguous up to half the rate, but noisy) and refines with longer lags, each stage correcting what the last one left.
double estimateCfo(const std::vector<cf>& y, const std::vector<cf>& u, size_t k0, size_t k1, double rate) {
    const size_t n = k1 - k0;
    std::vector<cf> z(n);
    for (size_t i = 0; i < n; i++) z[i] = cmul(y[k0 + i], std::conj(u[k0 + i]));
    double f = 0;
    for (size_t L : {(size_t)1, (size_t)16, (size_t)256, (size_t)4096}) {
        if (n < 8 * L) break;
        cd c(0, 0);
        for (size_t i = 0; i + L < n; i++) c += cmulj(cd(z[i + L]), cd(z[i]));
        const double ph = std::arg(c * std::polar(1.0, -2.0 * kPi * f * (double)L / rate));
        f += ph * rate / (2.0 * kPi * (double)L);
    }
    return f;
}

void rotate(const std::vector<cf>& y, double fHz, double rate, std::vector<cf>& out) {
    out.resize(y.size());
    const double w = -2.0 * kPi * fHz / rate;
    cd ph(1.0, 0.0);
    const cd step(std::cos(w), std::sin(w));
    for (size_t k = 0; k < y.size(); k++) {
        out[k] = cmul(y[k], cf((float)ph.real(), (float)ph.imag()));
        ph = cmulc(ph, step);
        if ((k & 1023) == 1023) ph /= std::abs(ph);
    }
}

// delay of y behind u in samples (y[k] = u[k - tau]) from the phase slope of their cross spectrum; weight = how coherent they were
bool crossSpecDelay(const cf* y, const cf* u, size_t len, size_t nfft, double& tau, double& weight) {
    if (len < 2 * nfft) return false;
    std::vector<double> win(nfft);
    for (size_t i = 0; i < nfft; i++) win[i] = 0.5 - 0.5 * std::cos(2.0 * kPi * ((double)i + 0.5) / (double)nfft);
    std::vector<cd> C(nfft, cd(0, 0)), A(nfft), B(nfft);
    for (size_t s = 0; s + nfft <= len; s += nfft / 2) {
        for (size_t i = 0; i < nfft; i++) { A[i] = cd(y[s + i]) * win[i]; B[i] = cd(u[s + i]) * win[i]; }
        fft(A, false); fft(B, false);
        for (size_t i = 0; i < nfft; i++) C[i] += cmulj(A[i], B[i]);
    }
    cd acc(0, 0);
    for (size_t i = 0; i + 1 < nfft; i++) {   // frequency order -N/2 .. N/2-1, so that the sum never straddles the wrap-around
        const cd a = C[(i + nfft / 2) % nfft], b = C[(i + 1 + nfft / 2) % nfft];
        acc += cmulj(b, a);
    }
    if (std::abs(acc) < 1e-30) return false;
    tau = -std::arg(acc) * (double)nfft / (2.0 * kPi);
    weight = std::abs(acc);
    return true;
}

// ---- linear algebra for the normal equations ----------------------------------------------------------------------------------------------
// Solves A x = b for Hermitian positive definite A (n x n, row-major) by Cholesky; false when A is not positive definite
bool cholSolve(std::vector<cd> A, const std::vector<cd>& b, std::vector<cd>& x, size_t n) {
    for (size_t j = 0; j < n; j++) {
        double d = A[j * n + j].real();
        for (size_t k = 0; k < j; k++) d -= std::norm(A[j * n + k]);
        if (!(d > 1e-300)) return false;
        const double ljj = std::sqrt(d);
        A[j * n + j] = ljj;
        for (size_t i = j + 1; i < n; i++) {
            cd s = A[i * n + j];
            for (size_t k = 0; k < j; k++) s -= cmulj(A[i * n + k], A[j * n + k]);
            A[i * n + j] = s / ljj;
        }
    }
    std::vector<cd> y(n);
    for (size_t i = 0; i < n; i++) {
        cd s = b[i];
        for (size_t k = 0; k < i; k++) s -= cmulc(A[i * n + k], y[k]);
        y[i] = s / A[i * n + i].real();
    }
    x.assign(n, cd(0, 0));
    for (size_t ii = n; ii-- > 0;) {
        cd s = y[ii];
        for (size_t k = ii + 1; k < n; k++) s -= cmulj(cd(x[k]), cd(A[k * n + ii]));   // L^H(ii,k) = conj(L(k,ii))
        x[ii] = s / A[ii * n + ii].real();
    }
    return true;
}

// the odd-order basis of one sample: s * |s|^(k-1)
// maxA2: the envelope power the nonlinear terms are held at (Predistorter: the trained peak), so that beyond it the gain is constant
inline void basisOf(cf s, const std::vector<int>& orders, cf* out, float maxA2 = INFINITY) {
    const float a2 = std::min(maxA2, s.real() * s.real() + s.imag() * s.imag());
    float p = 1.f;
    int j = 0;
    for (size_t ki = 0; ki < orders.size(); ki++) {
        const int jk = (orders[ki] - 1) / 2;
        while (j < jk) { p *= a2; j++; }
        out[ki] = cf(s.real() * p, s.imag() * p);
    }
}

std::vector<cf> identityCoeffs(const Model& m) {
    std::vector<cf> w(m.terms(), cf(0.f, 0.f));
    if (!w.empty()) w[0] = cf(1.f, 0.f);
    return w;
}

// windowed-sinc low-pass (Kaiser), cutoff in cycles per sample, odd length
std::vector<float> designLowpass(double cutoffCyc, size_t taps) {
    std::vector<float> h(taps);
    const double mid = (double)(taps - 1) / 2.0, beta = 8.0, i0b = bessel0(beta);
    double sum = 0;
    for (size_t i = 0; i < taps; i++) {
        const double t = (double)i - mid, u = t / (mid + 1.0);
        const double x = 2.0 * kPi * cutoffCyc * t;
        const double s = std::fabs(x) < 1e-12 ? 1.0 : std::sin(x) / x;
        const double v = 2.0 * cutoffCyc * s * bessel0(beta * std::sqrt(std::max(0.0, 1.0 - u * u))) / i0b;
        h[i] = (float)v;
        sum += v;
    }
    for (auto& v : h) v = (float)(v / sum);
    return h;
}

// Spectral shoulder: mean density just outside the signal's band against the mean density inside it (dB). Not valid when the observation does not
// reach far enough outside the band to say anything.
bool shoulderOf(const cf* x, size_t n, double rate, double bw, double& outDb) {
    if (bw <= 0 || n < 4096) return false;
    const double lo = 0.6 * bw, hi = std::min(1.5 * bw, 0.46 * rate);
    if (hi - lo < 0.06 * bw) return false;
    const int nfft = (int)std::max<size_t>(256, std::min<size_t>(8192, nextPow2((size_t)(10.0 * rate / bw))));
    const txm::Psd p = txm::welchPsd(x, n, rate, nfft, 48);
    if (p.empty()) return false;
    double pin = 0, pout = 0;
    size_t nin = 0, nout = 0;
    for (size_t b = 0; b < p.pw.size(); b++) {
        const double f = std::fabs(p.freqOf(b));
        if (f < 0.45 * bw) { pin += p.pw[b]; nin++; }
        else if (f >= lo && f <= hi) { pout += p.pw[b]; nout++; }
    }
    if (nin < 4 || nout < 4 || pin <= 0) return false;
    outDb = db10((pout / (double)nout) / (pin / (double)nin));
    return true;
}

struct Work {
    std::vector<cf> ual, xal, yc;
    size_t k0 = 0, k1 = 0;   // observation samples for which the reference could be resampled
    double a = 0, b = 0;
};

inline void demean(std::vector<double>& v) {
    const double m = std::accumulate(v.begin(), v.end(), 0.0) / (double)v.size();
    for (auto& x : v) x -= m;
}

// Where in the envelope er the (shorter) envelope eo fits best: the coarse delay, in bins
bool coarseMatch(std::vector<double> eo, std::vector<double> er, size_t& Lbest, std::string& why) {
    demean(eo); demean(er);
    double no = 0;
    for (double x : eo) no += x * x;
    no = std::sqrt(no);
    if (no < 1e-30) { why = "the observation has no envelope (silence, or the wrong frequency)"; return false; }
    std::vector<double> pre(er.size() + 1, 0.0);
    for (size_t i = 0; i < er.size(); i++) pre[i + 1] = pre[i] + er[i] * er[i];
    std::vector<double> cc = xcorr(eo, er);
    Lbest = 0;
    double best = -1e30;
    for (size_t L = 0; L < cc.size(); L++) {
        const double e = std::sqrt(std::max(pre[L + eo.size()] - pre[L], 1e-30));
        cc[L] /= no * e;
        if (cc[L] > best) { best = cc[L]; Lbest = L; }
    }
    double ss = 0;
    size_t sn = 0;
    for (size_t L = 0; L < cc.size(); L++) if (L + 3 < Lbest || L > Lbest + 3) { ss += cc[L] * cc[L]; sn++; }
    const double rms = sn ? std::sqrt(ss / (double)sn) : 0;
    if (!(best > std::max(0.15, 6.0 * rms))) {
        char b[200];
        snprintf(b, sizeof b, "no match between what was sent and what was observed (envelope correlation %.2f): the observation receiver may be on another frequency, have too little signal, or the delay is longer than the history", best);
        why = b;
        return false;
    }
    return true;
}

// Alignment of the observation with the reference history (see the header). Fills `w` with the aligned reference on the observation grid.
bool alignPass(const PassInput& in, const Config& cfg, Alignment& al, Work& w) {
    const double Ftx = in.txRateHz, Frx = in.obsRateHz;
    const size_t Ny = in.nObs;
    if (!(Ftx > 0 && Frx > 0) || !in.x || !in.v || !in.y) { al.why = "no data"; return false; }
    if (Ny < 8192) { al.why = "the observation capture is too short"; return false; }
    const double b0 = Ftx / Frx;
    if ((double)in.nRef < (double)Ny * b0 + 4096.0) { al.why = "the reference history is shorter than the capture"; return false; }
    const Interp itRef(b0 > 1.0 ? 0.95 / b0 : 1.0);

    // 1. coarse delay: normalised cross-correlation of the envelopes at about 40 kHz, over the whole history. It does not depend on carrier offset or phase.
    const double Fc = std::min(Frx / std::max(1.0, std::round(Frx / 40e3)), 0.25 * std::min(Ftx, Frx));
    std::vector<double> eo = binPower(in.y, Ny, Frx, Fc), er = binPower(in.v, in.nRef, Ftx, Fc);
    if (eo.size() < 64 || er.size() < eo.size() + 8) { al.why = "not enough data to find the delay"; return false; }
    size_t Lbest = 0;
    if (!coarseMatch(eo, er, Lbest, al.why)) return false;
    double a = (double)Lbest * Ftx / Fc;

    // 2. envelope correlation at the observation rate, around the coarse position
    {
        const size_t M = (size_t)std::ceil(1.5 * Frx / Fc) + 8;
        std::vector<cf> rseg;
        size_t k0, k1;
        resampleLine(in.v, in.nRef, a - (double)M * b0, b0, Ny + 2 * M, itRef, rseg, k0, k1);
        if (k0 != 0 || k1 != rseg.size()) { al.why = "the observation lies at the very start or end of the reference history"; return false; }
        std::vector<double> o(Ny), r(rseg.size());
        for (size_t k = 0; k < Ny; k++) o[k] = std::norm(in.y[k]);
        for (size_t k = 0; k < r.size(); k++) r[k] = std::norm(rseg[k]);
        demean(o); demean(r);
        const std::vector<double> c = xcorr(o, r);
        size_t L = 0;
        double bv = -1e300;
        for (size_t i = 0; i < c.size(); i++) if (c[i] > bv) { bv = c[i]; L = i; }
        const double d = (L > 0 && L + 1 < c.size()) ? parabolic(c[L - 1], c[L], c[L + 1]) : 0.0;
        a += b0 * ((double)L - (double)M + d);
    }

    // 3. refine: carrier offset, then the cross-spectrum phase for the sub-sample delay and the clock difference; twice
    double b = b0, f = 0;
    const std::vector<cf> yv(in.y, in.y + Ny);
    size_t nfft = 1024;
    if (cfg.signalBwHz > 0) nfft = std::max<size_t>(256, std::min<size_t>(8192, nextPow2((size_t)(16.0 * Frx / cfg.signalBwHz))));
    for (int iter = 0; iter < 3; iter++) {
        resampleLine(in.v, in.nRef, a, b, Ny, itRef, w.ual, w.k0, w.k1);
        const size_t kv0 = w.k0 + 4, kv1 = w.k1 > 4 ? w.k1 - 4 : 0;
        if (kv1 <= kv0 || kv1 - kv0 < 4096) { al.why = "the reference does not cover the capture"; return false; }
        f = estimateCfo(yv, w.ual, kv0, kv1, Frx);
        rotate(yv, f, Frx, w.yc);
        const size_t span = kv1 - kv0;
        size_t S = std::max<size_t>(1, std::min<size_t>(4, span / (8 * nfft)));
        if (cfg.sharedClock) S = 1;
        std::vector<double> kc, P, wt;
        for (size_t s = 0; s < S; s++) {
            const size_t s0 = kv0 + span * s / S, s1 = kv0 + span * (s + 1) / S;
            double tau, wgt;
            if (!crossSpecDelay(w.yc.data() + s0, w.ual.data() + s0, s1 - s0, nfft, tau, wgt)) continue;
            kc.push_back(0.5 * (double)(s0 + s1));
            P.push_back(a + b * (0.5 * (double)(s0 + s1) - tau));
            wt.push_back(wgt);
        }
        if (kc.empty()) { al.why = "the cross-spectrum gave no delay (signal too weak?)"; return false; }
        if (kc.size() >= 3) {
            double sw = 0, sk = 0, sp = 0, skk = 0, skp = 0;
            for (size_t i = 0; i < kc.size(); i++) { sw += wt[i]; sk += wt[i] * kc[i]; sp += wt[i] * P[i]; skk += wt[i] * kc[i] * kc[i]; skp += wt[i] * kc[i] * P[i]; }
            const double den = sw * skk - sk * sk;
            if (std::fabs(den) > 1e-12) {
                const double nb = (sw * skp - sk * sp) / den;
                if (std::fabs(nb / b0 - 1.0) > 5e-3) { al.why = "the two radios' sample clocks differ by an implausible amount"; return false; }
                b = nb;
                a = (sp - b * sk) / sw;
            }
        } else {
            double sw = 0, sa = 0;
            for (size_t i = 0; i < kc.size(); i++) { sw += wt[i]; sa += wt[i] * (P[i] - b * kc[i]); }
            a = sa / sw;
        }
    }
    // final alignment on the refined (a, b); the carrier offset once more, then the residual phase slope across the capture
    resampleLine(in.v, in.nRef, a, b, Ny, itRef, w.ual, w.k0, w.k1);
    const size_t kv0 = w.k0 + 4, kv1 = w.k1 > 4 ? w.k1 - 4 : 0;
    if (kv1 <= kv0 || kv1 - kv0 < 4096) { al.why = "the reference does not cover the capture"; return false; }
    f = estimateCfo(yv, w.ual, kv0, kv1, Frx);
    rotate(yv, f, Frx, w.yc);
    {
        const size_t S = 8, span = kv1 - kv0;
        std::vector<double> kcs, ph, wts;
        double prev = 0;
        for (size_t s = 0; s < S; s++) {
            const size_t s0 = kv0 + span * s / S, s1 = kv0 + span * (s + 1) / S;
            cd g(0, 0);
            for (size_t k = s0; k < s1; k++) g += cmulj(cd(w.yc[k]), cd(w.ual[k]));
            double p = std::arg(g);
            if (s > 0) { double d = p - prev; while (d > kPi) d -= 2 * kPi; while (d < -kPi) d += 2 * kPi; p = ph.back() + d; }
            prev = std::arg(g);
            ph.push_back(p); kcs.push_back(0.5 * (double)(s0 + s1)); wts.push_back(std::abs(g));
        }
        double sw = 0, sk = 0, sp = 0, skk = 0, skp = 0;
        for (size_t i = 0; i < S; i++) { sw += wts[i]; sk += wts[i] * kcs[i]; sp += wts[i] * ph[i]; skk += wts[i] * kcs[i] * kcs[i]; skp += wts[i] * kcs[i] * ph[i]; }
        const double den = sw * skk - sk * sk;
        if (std::fabs(den) > 1e-12) {
            const double slope = (sw * skp - sk * sp) / den;   // rad per sample
            f += slope * Frx / (2.0 * kPi);
            rotate(yv, f, Frx, w.yc);
        }
    }
    w.a = a; w.b = b;

    // 4. the complex gain of the chain, from the samples below the reference's RMS (the small-signal gain: compression is what the DPD removes)
    double rms2 = 0;
    for (size_t k = kv0; k < kv1; k++) rms2 += std::norm(w.ual[k]);
    rms2 /= (double)(kv1 - kv0);
    cd num(0, 0);
    double den = 0;
    for (size_t k = kv0; k < kv1; k++) {
        const double p = std::norm(w.ual[k]);
        if (p > rms2) continue;
        num += cmulj(cd(w.yc[k]), cd(w.ual[k]));
        den += p;
    }
    if (den <= 0 || std::abs(num) <= 0) { al.why = "no usable signal in the capture"; return false; }
    const cd G = num / den;
    // the wanted signal on the same grid, for the error figure
    {
        const Interp itX(b0 > 1.0 ? 0.95 / b0 : 1.0);
        size_t xk0, xk1;
        resampleLine(in.x, in.nRef, a, b, Ny, itX, w.xal, xk0, xk1);
    }
    // quality: correlation of the normalised observation with the reference, error and signal-to-distortion
    cd cxy(0, 0);
    double pyy = 0, puu = 0, perr = 0;
    for (size_t k = kv0; k < kv1; k++) {
        const cd yn = cd(w.yc[k]) / G;
        cxy += cmulj(yn, cd(w.ual[k]));
        pyy += std::norm(yn); puu += std::norm(w.ual[k]);
        perr += std::norm(yn - cd(w.ual[k]));
    }
    al.correlation = std::abs(cxy) / std::sqrt(std::max(pyy * puu, 1e-30));
    al.snrDb = db10(puu / std::max(perr, 1e-30));
    cd c2(0, 0);
    double px = 0;
    for (size_t k = kv0; k < kv1; k++) { c2 += cmulj(cd(w.yc[k]) / G, cd(w.xal[k])); px += std::norm(w.xal[k]); }
    const cd g2 = px > 0 ? c2 / px : cd(1, 0);
    double e2 = 0;
    for (size_t k = kv0; k < kv1; k++) e2 += std::norm(cd(w.yc[k]) / G - g2 * cd(w.xal[k]));
    al.errDb = db10(e2 / std::max(px * std::norm(g2), 1e-30));
    al.gain = cf((float)G.real(), (float)G.imag());
    al.posRef = a; al.refPerObs = b;
    al.driftPpm = (b / b0 - 1.0) * 1e6;
    al.cfoHz = f + cfg.obsOffsetHz;
    al.latencySamples = a / b0;   // position in the history, in observation samples
    if (al.correlation < cfg.minCorrelation) {
        char s[160];
        snprintf(s, sizeof s, "alignment too poor to train on (correlation %.2f, needs %.2f): too little signal at the observation receiver, or it is overloaded", al.correlation, cfg.minCorrelation);
        al.why = s;
        return false;
    }
    al.ok = true;
    return true;
}

} // namespace

// =============================================================================================================================================
const char* algoName(Algo a) { return a == Algo::Rls ? "RLS" : a == Algo::Lms ? "LMS" : "least squares"; }
const char* adaptName(Adapt a) { return a == Adapt::Continuous ? "continuous" : a == Adapt::Frozen ? "frozen" : "burst"; }

bool Model::valid(std::string* why) const {
    auto bad = [&](const char* s) { if (why) *why = s; return false; };
    if (orders.empty() || orders.front() != 1) return bad("the model needs order 1 first");
    for (size_t i = 0; i < orders.size(); i++) {
        if (orders[i] < 1 || (orders[i] & 1) == 0 || orders[i] > 11) return bad("the orders must be odd numbers from 1 to 11");
        if (i && orders[i] <= orders[i - 1]) return bad("the orders must rise");
    }
    if (memory < 1 || memory > 8) return bad("the memory is 1 to 8 taps");
    return true;
}

// ---- Predistorter ----------------------------------------------------------------------------------------------------------------------------
Predistorter::Predistorter() { configure(Model{}); }

void Predistorter::configure(const Model& m) {
    std::lock_guard<std::mutex> lk(mu_);
    model_ = m;
    set_ = std::make_shared<const Set>(Set{identityCoeffs(m), 1.f});
    dl_.assign(m.terms(), cf(0.f, 0.f));
    fresh_ = true;
}

void Predistorter::setCoefficients(const std::vector<cf>& w, float trainedPeak) {
    std::lock_guard<std::mutex> lk(mu_);
    if (w.size() != model_.terms()) return;
    set_ = std::make_shared<const Set>(Set{w, std::max(0.f, std::min(1.f, trainedPeak))});
}

float Predistorter::trainedPeak() const {
    std::lock_guard<std::mutex> lk(mu_);
    return set_->peak;
}

std::vector<cf> Predistorter::coefficients() const {
    std::lock_guard<std::mutex> lk(mu_);
    return set_->w;
}

bool Predistorter::isIdentity() const {
    std::lock_guard<std::mutex> lk(mu_);
    const auto& w = set_->w;
    for (size_t i = 0; i < w.size(); i++) if (w[i] != (i == 0 ? cf(1.f, 0.f) : cf(0.f, 0.f))) return false;
    return true;
}

void Predistorter::setBypass(bool on) { bypassWanted_ = on; }

void Predistorter::reset() {
    std::lock_guard<std::mutex> lk(mu_);
    std::fill(dl_.begin(), dl_.end(), cf(0.f, 0.f));
}

void Predistorter::process(const cf* in, cf* out, size_t n) {
    std::shared_ptr<const Set> set;
    {
        std::lock_guard<std::mutex> lk(mu_);
        set = set_;
    }
    const float maxA2 = set->peak * set->peak;
    const size_t K = model_.orders.size(), M = (size_t)model_.memory;
    const float target = bypassWanted_.load() ? 0.f : 1.f;
    constexpr float kStep = 1.f / 512.f;
    if (fresh_ && n) { mix_ = target; fresh_ = false; }   // the bypass may be chosen after configure(): fading in from nothing would round 512 samples
    cf bk[8];
    for (size_t i = 0; i < n; i++) {
        const cf s = in[i];
        basisOf(s, model_.orders, bk, maxA2);
        float accr = 0, acci = 0;
        for (size_t ki = 0; ki < K; ki++) {
            cf* line = &dl_[ki * M];
            for (size_t m = M - 1; m > 0; m--) line[m] = line[m - 1];
            line[0] = bk[ki];
            const cf* wk = &set->w[ki * M];
            for (size_t m = 0; m < M; m++) {
                accr += wk[m].real() * line[m].real() - wk[m].imag() * line[m].imag();
                acci += wk[m].real() * line[m].imag() + wk[m].imag() * line[m].real();
            }
        }
        if (const float p = accr * accr + acci * acci; p > 1.f) { const float g = 1.f / std::sqrt(p); accr *= g; acci *= g; }   // never above full scale
        if (mix_ < target) mix_ = std::min(target, mix_ + kStep);
        else if (mix_ > target) mix_ = std::max(target, mix_ - kStep);
        if (mix_ >= 1.f) out[i] = cf(accr, acci);
        else if (mix_ <= 0.f) out[i] = s;
        else out[i] = cf(mix_ * accr + (1.f - mix_) * s.real(), mix_ * acci + (1.f - mix_) * s.imag());
    }
}

// ---- Identifier ----------------------------------------------------------------------------------------------------------------------------
Identifier::Identifier(const Model& m, const Config& c) : m_(m), c_(c), N_(m.terms()) { reset(); }

void Identifier::reset() {
    R_.assign(N_ * N_, cd(0, 0));
    r_.assign(N_, cd(0, 0));
    haveStats_ = false;
    P_.clear();
    h_.assign(N_, cd(0, 0));
    if (N_) h_[0] = cd(1, 0);
    haveAdaptive_ = false;
    cur_ = identityCoeffs(m_);
}

bool Identifier::fit(const std::vector<cf>& yg, const std::vector<cf>& t, double lpCut, int decim, std::vector<cf>& wOut, double& fitDb, double& identityDb, std::string& why) {
    const size_t K = m_.orders.size(), M = (size_t)m_.memory, N = N_;
    const size_t len = std::min(yg.size(), t.size());
    if (len < 4096) { why = "too few samples to fit"; return false; }
    // basis of every sample, per order
    std::vector<std::vector<cf>> bk(K, std::vector<cf>(len));
    {
        cf tmp[8];
        for (size_t n = 0; n < len; n++) {
            basisOf(yg[n], m_.orders, tmp);
            for (size_t ki = 0; ki < K; ki++) bk[ki][n] = tmp[ki];
        }
    }
    std::vector<cf> tt(t.begin(), t.begin() + (long)len);
    size_t first = M - 1;
    size_t step = 1;
    size_t lastEnd = len;
    if (lpCut > 0) {
        // the observation sees only part of the transmit span: both sides of the fit are low-passed to what it saw, then thinned
        step = (size_t)std::max(1, decim);
        const size_t taps = 12 * step + 1, hl = taps / 2;
        const std::vector<float> h = designLowpass(0.5 * lpCut, taps);
        auto filt = [&](const std::vector<cf>& s) {
            std::vector<cf> o(len, cf(0.f, 0.f));
            for (size_t n = hl; n + hl < len; n++) {
                float rr = 0, ii = 0;
                const cf* p = &s[n - hl];
                for (size_t j = 0; j < taps; j++) { rr += h[j] * p[j].real(); ii += h[j] * p[j].imag(); }
                o[n] = cf(rr, ii);
            }
            return o;
        };
        for (size_t ki = 0; ki < K; ki++) bk[ki] = filt(bk[ki]);
        tt = filt(tt);
        first = M - 1 + hl;
        lastEnd = len - hl;
    }
    if (lastEnd <= first + 2048 * step) { why = "too few samples to fit"; return false; }
    const size_t rows = (lastEnd - first + step - 1) / step;
    // columns (order, delay): the shifted view of the order's basis at the kept sample positions
    std::vector<std::vector<cf>> col(N, std::vector<cf>(rows));
    std::vector<cf> tgt(rows);
    for (size_t j = 0; j < rows; j++) {
        const size_t n = first + j * step;
        tgt[j] = tt[n];
        for (size_t ki = 0; ki < K; ki++) for (size_t m = 0; m < M; m++) col[ki * M + m][j] = bk[ki][n - m];
    }
    bk.clear(); bk.shrink_to_fit();
    double tpow = 0, idErr = 0;
    for (size_t j = 0; j < rows; j++) { tpow += std::norm(tgt[j]); idErr += std::norm(tgt[j] - col[0][j]); }
    if (tpow <= 0) { why = "no signal"; return false; }
    identityDb = db10(idErr / tpow);

    std::vector<cd> w(N, cd(0, 0));
    if (c_.algo == Algo::LeastSquares) {
        std::vector<cd> R(N * N), r(N);
        for (size_t i = 0; i < N; i++) {
            for (size_t j = i; j < N; j++) {
                double sr = 0, si = 0;
                const cf* a = col[i].data();
                const cf* b = col[j].data();
                for (size_t n = 0; n < rows; n++) {   // conj(a) * b
                    sr += (double)a[n].real() * b[n].real() + (double)a[n].imag() * b[n].imag();
                    si += (double)a[n].real() * b[n].imag() - (double)a[n].imag() * b[n].real();
                }
                R[i * N + j] = cd(sr, si) / (double)rows;
                R[j * N + i] = std::conj(R[i * N + j]);
            }
            double sr = 0, si = 0;
            const cf* a = col[i].data();
            for (size_t n = 0; n < rows; n++) {
                sr += (double)a[n].real() * tgt[n].real() + (double)a[n].imag() * tgt[n].imag();
                si += (double)a[n].real() * tgt[n].imag() - (double)a[n].imag() * tgt[n].real();
            }
            r[i] = cd(sr, si) / (double)rows;
        }
        const double lam = std::max(0.0, std::min(0.999, c_.lambda));
        if (haveStats_ && lam > 0) {
            for (size_t i = 0; i < N * N; i++) R[i] += lam * R_[i];
            for (size_t i = 0; i < N; i++) r[i] += lam * r_[i];
        }
        R_ = R; r_ = r; haveStats_ = true;
        double tr = 0;
        for (size_t i = 0; i < N; i++) tr += R[i * N + i].real();
        bool ok = false;
        double ridge = std::max(1e-12, c_.ridge);
        for (int tries = 0; tries < 4 && !ok; tries++, ridge *= 100.0) {
            std::vector<cd> A = R;
            for (size_t i = 0; i < N; i++) A[i * N + i] += ridge * tr / (double)N;
            ok = cholSolve(A, r, w, N);
        }
        if (!ok) { why = "the normal equations are singular (is the signal too small or too narrow?)"; return false; }
    } else {
        const size_t stride = std::max<size_t>(1, rows / 30000);
        const size_t used = (rows + stride - 1) / stride;
        if (c_.algo == Algo::Rls) {
            const double lam = std::pow(std::max(0.5, std::min(1.0, c_.lambda)), 1.0 / (double)used);
            if (P_.empty()) { P_.assign(N * N, cd(0, 0)); for (size_t i = 0; i < N; i++) P_[i * N + i] = 1e3; }
            if (!haveAdaptive_) { h_.assign(N, cd(0, 0)); for (size_t i = 0; i < N; i++) h_[i] = std::conj(cd(cur_[i])); }
            std::vector<cd> u(N), Pu(N), k(N);
            for (size_t j = 0; j < rows; j += stride) {
                for (size_t i = 0; i < N; i++) u[i] = cd(col[i][j]);
                cd uPu(0, 0);
                for (size_t a = 0; a < N; a++) {
                    cd s(0, 0);
                    for (size_t b = 0; b < N; b++) s += cmulc(P_[a * N + b], u[b]);
                    Pu[a] = s;
                    uPu += cmulc(std::conj(u[a]), s);   // u^H P u
                }
                const double den = lam + uPu.real();
                for (size_t a = 0; a < N; a++) k[a] = Pu[a] / den;
                cd yh(0, 0);   // h^H u
                for (size_t a = 0; a < N; a++) yh += cmulc(std::conj(h_[a]), u[a]);
                const cd xi = cd(tgt[j]) - yh;
                for (size_t a = 0; a < N; a++) h_[a] += k[a] * std::conj(xi);
                for (size_t a = 0; a < N; a++)
                    for (size_t b = 0; b < N; b++) P_[a * N + b] = (P_[a * N + b] - cmulj(k[a], Pu[b])) / lam;
                if ((j / stride) % 512 == 511) {   // keep P Hermitian
                    for (size_t a = 0; a < N; a++) for (size_t b = a; b < N; b++) { const cd m = 0.5 * (P_[a * N + b] + std::conj(P_[b * N + a])); P_[a * N + b] = m; P_[b * N + a] = std::conj(m); }
                }
            }
            haveAdaptive_ = true;
        } else {
            if (!haveAdaptive_) { h_.assign(N, cd(0, 0)); for (size_t i = 0; i < N; i++) h_[i] = std::conj(cd(cur_[i])); haveAdaptive_ = true; }
            const double mu = std::max(0.0, std::min(2.0, c_.lmsStep));
            std::vector<cd> u(N);
            for (size_t j = 0; j < rows; j++) {
                double un = 1e-9;
                cd yh(0, 0);
                for (size_t i = 0; i < N; i++) { u[i] = cd(col[i][j]); un += std::norm(u[i]); yh += cmulc(std::conj(h_[i]), u[i]); }
                const cd xi = cd(tgt[j]) - yh;
                const cd g = std::conj(xi) * (mu / un);
                for (size_t i = 0; i < N; i++) h_[i] += u[i] * g;
            }
        }
        for (size_t i = 0; i < N; i++) w[i] = std::conj(h_[i]);
    }
    for (size_t i = 0; i < N; i++) if (!std::isfinite(w[i].real()) || !std::isfinite(w[i].imag())) { why = "the fit diverged"; haveAdaptive_ = false; P_.clear(); return false; }
    // error of the new coefficients on this data
    double e = 0;
    for (size_t j = 0; j < rows; j++) {
        cd p(0, 0);
        for (size_t i = 0; i < N; i++) p += cmulc(w[i], cd(col[i][j]));
        e += std::norm(cd(tgt[j]) - p);
    }
    fitDb = db10(e / tpow);
    wOut.resize(N);
    for (size_t i = 0; i < N; i++) wOut[i] = cf((float)w[i].real(), (float)w[i].imag());
    return true;
}

// ---- a training pass ---------------------------------------------------------------------------------------------------------------------------
PassResult runPass(const PassInput& in, const Config& cfg, Identifier& id) {
    PassResult r;
    Work wk;
    if (!alignPass(in, cfg, r.al, wk)) { r.why = r.al.why; return r; }
    const double Ftx = in.txRateHz, Frx = in.obsRateHz, b = wk.b, a = wk.a;
    const size_t Ny = in.nObs;
    const size_t kv0 = wk.k0 + 4, kv1 = wk.k1 - 4;
    const cd G(r.al.gain.real(), r.al.gain.imag());
    // y / G on the observation grid
    std::vector<cf> yn(Ny);
    {
        const double gi = 1.0 / std::norm(G);
        for (size_t k = 0; k < Ny; k++) { const cd q = cd(wk.yc[k]) * std::conj(G) * gi; yn[k] = cf((float)q.real(), (float)q.imag()); }
    }
    // spectral shoulder of the observation and of the wanted signal itself
    if (cfg.signalBwHz > 0) {
        double s1 = 0, s2 = 0;
        const bool v1 = shoulderOf(yn.data() + kv0, kv1 - kv0, Frx, cfg.signalBwHz, s1);
        const bool v2 = shoulderOf(wk.xal.data() + kv0, kv1 - kv0, Frx, cfg.signalBwHz, s2);
        r.shoulderValid = v1 && v2;
        r.shoulderDb = s1; r.shoulderCleanDb = s2;
    }
    // training set on the transmit grid: the observation at the positions of the reference samples, the PA input as the target
    const double stepObs = 1.0 / b;   // observation samples per reference sample
    const Interp itY(stepObs > 1.0 ? 0.95 / stepObs : 1.0);
    const double kmin = (double)kv0 + (double)itY.half() + 2.0, kmax = (double)kv1 - (double)itY.half() - 2.0;
    if (kmax <= kmin) { r.why = "the capture is too short for the fit"; return r; }
    double n0 = std::ceil(a + b * kmin), n1 = std::floor(a + b * kmax);
    n0 = std::max(n0, 0.0);
    n1 = std::min(n1, (double)in.nRef - 1.0);
    size_t cnt = n1 > n0 ? (size_t)(n1 - n0) : 0;
    if (cnt < 4096) { r.why = "the capture is too short for the fit"; return r; }
    size_t nStart = (size_t)n0;
    if (cnt > cfg.maxTrainSamples) { nStart += (cnt - cfg.maxTrainSamples) / 2; cnt = cfg.maxTrainSamples; }
    std::vector<cf> yg(cnt), tg(cnt);
    for (size_t j = 0; j < cnt; j++) {
        const size_t n = nStart + j;
        yg[j] = itY.at(yn.data(), ((double)n - a) / b);
        tg[j] = in.v[n];
    }
    float pk = 0;
    for (const cf& s : yg) pk = std::max(pk, std::norm(s));
    r.trainPeak = std::sqrt(pk);
    double lpCut = 0;
    int decim = 1;
    if (Frx < Ftx * 0.999) { lpCut = 0.9 * Frx / Ftx; decim = std::max(1, (int)std::floor(1.0 / (1.15 * lpCut))); }
    r.trainSamples = cnt;
    {   // the monitor window: the middle of the training set, at most 32768 samples
        const size_t m = std::min<size_t>(cnt, 32768), o = (cnt - m) / 2;
        r.monX.assign(in.x + nStart + o, in.x + nStart + o + m);
        r.monV.assign(in.v + nStart + o, in.v + nStart + o + m);
        r.monY.assign(yg.begin() + (long)o, yg.begin() + (long)(o + m));
    }
    std::string why;
    if (!id.fit(yg, tg, lpCut, decim, r.w, r.fitDb, r.fitIdentityDb, why)) { r.why = why; return r; }
    r.ok = true;
    return r;
}

// ---- helpers ------------------------------------------------------------------------------------------------------------------------------------
ModeAdvice adviceForMode(const std::string& id) {
    ModeAdvice a;
    if (id == "drm") { a.signalBwHz = 10e3; a.wantedCoverage = 5; a.memory = 3; a.orders = {1, 3, 5}; a.note = "DRM30: 4.5 to 20 kHz wide (10 kHz assumed); any RTL-SDR rate sees several times that."; }
    else if (id == "hdr") { a.signalBwHz = 400e3; a.wantedCoverage = 5; a.memory = 3; a.orders = {1, 3, 5}; a.note = "FM hybrid HD Radio: the digital sidebands reach +-200 kHz around the analog carrier (about 400 kHz). The AM variant is about 30 kHz wide."; }
    else if (id == "dab") { a.signalBwHz = 1.536e6; a.wantedCoverage = 3; a.memory = 2; a.orders = {1, 3}; a.note = "DAB ensemble 1.536 MHz: 3rd-order products reach 4.6 MHz, more than an RTL-SDR can see (2.4 MHz): the fit is narrow-window, so it improves the in-band error and the near shoulder but cannot see the far products. Order 5 is not worth fitting through that window."; }
    else { a.note = "set the signal bandwidth by hand"; }
    return a;
}

std::string coverageWarning(double bw, double obsRate, double wanted) {
    if (bw <= 0 || obsRate <= 0) return {};
    const double cov = obsRate / bw;
    if (cov >= wanted) return {};
    char b[300];
    snprintf(b, sizeof b, "the observation rate (%.3f Msps) is only %.1f x the signal bandwidth (%.0f kHz); about %.0f x is needed to see the intermodulation products. DPD runs narrow-window: it can improve the in-band error and the near shoulder, not the far products.", obsRate / 1e6, cov, bw / 1e3, wanted);
    return b;
}

// ---- Engine --------------------------------------------------------------------------------------------------------------------------------------
Engine::Engine() = default;
Engine::~Engine() { stop(); }

void Engine::note(const std::string& s) { std::lock_guard<std::mutex> lk(stMu_); st_.lastNote = s; }
void Engine::setState(const char* s) { std::lock_guard<std::mutex> lk(stMu_); st_.state = s; }

bool Engine::start(const Config& cfg, double txRateHz, double queueSec, std::unique_ptr<Observer> obs, std::string& err) {
    stop();
    std::string why;
    Config c0 = cfg;
    if (c0.model.memory <= 0) c0.model.memory = suggestMemory(c0.signalBwHz, txRateHz);   // 0 = chosen from the signal width
    if (!c0.model.valid(&why)) { err = "DPD: " + why; return false; }
    if (!obs) { err = "DPD: no observation receiver"; return false; }
    if (!(txRateHz > 0)) { err = "DPD: no transmit rate"; return false; }
    cfg_ = c0;
    txRate_ = txRateHz;
    pd_.configure(cfg_.model);
    pd_.setBypass(cfg_.bypass);
    id_ = std::make_unique<Identifier>(cfg_.model, cfg_);
    best_ = identityCoeffs(cfg_.model);
    bestPeak_ = 1.f;
    bestErr_ = 1e9;
    firstDone_ = false;
    // No sample rate is refused: where the history of the whole search range would not fit the memory, only a stretch around each (shorter) capture is kept
    constexpr size_t kMaxCapture = 1u << 20;   // samples; half of the observation ring
    const double span = (cfg_.historySec > 0 ? cfg_.historySec : queueSec + 0.6) + cfg_.captureSec;
    const size_t maxCap = std::max<size_t>(65536, cfg_.maxHistoryBytes / (2 * sizeof(cf)));
    {
        std::lock_guard<std::mutex> lk(histMu_);
        stretch_ = span * txRate_ > (double)maxCap;
        hist_.reset(stretch_ ? maxCap : (size_t)(span * txRate_));
        hist_.written = stretch_ ? maxCap : 0;   // (a full stretch: nothing is recorded until a pass asks)
        recent_.reset(stretch_ ? 32768 : 0);
        written_ = 0;
        envBin_ = 0; envAcc_ = 0;
        env_.clear();
        if (stretch_) {
            cfg_.captureSec = std::min(cfg_.captureSec, (double)std::min(kMaxCapture, maxCap / 4) / txRate_);
            envBin_ = (size_t)std::max(4.0, std::ceil(txRate_ / 40e3));
            env_.assign((size_t)(span * txRate_ / (double)envBin_) + 1, 0.f);
        }
    }
    ring_ = std::make_unique<IqRing>(1u << 21);
    obs_ = std::move(obs);
    if (!obs_->start(*ring_, err)) { err = "DPD observation: " + err; obs_.reset(); ring_.reset(); return false; }
    obsRate_ = obs_->sampleRate();
    if (!(obsRate_ > 0)) { err = "DPD observation: the receiver reports no sample rate"; obs_->stop(); obs_.reset(); ring_.reset(); return false; }
    cfg_.captureSec = std::min(cfg_.captureSec, (double)kMaxCapture / obsRate_);
    {
        std::lock_guard<std::mutex> lk(stMu_);
        st_ = Stats();
        st_.running = true;
        st_.bypass = cfg_.bypass;
        st_.adapt = cfg_.adapt;
        st_.algo = cfg_.algo;
        st_.state = "waiting";
        st_.obsRateHz = obsRate_;
        st_.txRateHz = txRate_;
        st_.obsCoverageX = cfg_.signalBwHz > 0 ? obsRate_ / cfg_.signalBwHz : 0;
        st_.warning = coverageWarning(cfg_.signalBwHz, obsRate_, 3.0);
    }
    { std::lock_guard<std::mutex> lk(stMu_); mon_ = Monitor(); }
    feedObs_ = obs_->wantsFeed() ? obs_.get() : nullptr;
    adapt_ = cfg_.adapt;
    lastActive_ = cfg_.adapt == Adapt::Frozen ? Adapt::Burst : cfg_.adapt;
    stop_ = false;
    trainReq_ = false;
    restart_ = false;
    settle_ = false;
    running_ = true;
    th_ = namedThread("onair-dpd", [this] { loop(); });
    return true;
}

void Engine::stop() {
    if (!running_.exchange(false) && !th_.joinable()) return;
    stop_ = true;
    wake();
    if (th_.joinable()) th_.join();
    feedObs_ = nullptr;
    // A driver can hang in its stop (a radio that was unplugged): the receiver and the ring it writes into are let go of on a thread of their own, which
    // is waited for one second and then left to finish by itself.
    struct Leaving { std::mutex mu; std::condition_variable cv; bool done = false; std::unique_ptr<Observer> obs; std::unique_ptr<IqRing> ring; };
    auto l = std::make_shared<Leaving>();
    {
        std::lock_guard<std::mutex> lk(stMu_);
        if (obs_) st_.obsOverflows = obs_->overflows();
        l->obs = std::move(obs_);
        l->ring = std::move(ring_);
        st_.running = false;
        st_.state = "stopped";
    }
    if (!l->obs) return;
    namedThread("onair-dpdstop", [l] {
        l->obs->stop();
        l->obs.reset();
        l->ring.reset();
        std::lock_guard<std::mutex> lk(l->mu);
        l->done = true;
        l->cv.notify_all();
    }).detach();
    std::unique_lock<std::mutex> lk(l->mu);
    if (!l->cv.wait_for(lk, std::chrono::seconds(1), [&] { return l->done; })) note("the observation receiver did not stop in time and is left to finish by itself");
}

// The training thread looks at the flags with cvMu_ held, so a flag set before this is never missed
void Engine::wake() {
    { std::lock_guard<std::mutex> lk(cvMu_); }
    cv_.notify_all();
}

void Engine::process(const cf* x, cf* v, size_t n) {
    pd_.process(x, v, n);
    if (!running_.load()) return;
    if (feedObs_) feedObs_->feed(v, n);
    std::lock_guard<std::mutex> lk(histMu_);
    if (!stretch_) hist_.write(x, v, n);
    else {
        hist_.write(x, v, std::min<size_t>(n, hist_.x.size() - (size_t)hist_.written));
        recent_.write(x, v, n);
        for (size_t i = 0; i < n;) {
            const size_t in = (size_t)((written_ + i) % envBin_), c = std::min(n - i, envBin_ - in);
            float p = 0;
            for (size_t k = i; k < i + c; k++) p += v[k].real() * v[k].real() + v[k].imag() * v[k].imag();
            envAcc_ += p;
            i += c;
            if (in + c == envBin_) { env_[(size_t)((written_ + i) / envBin_ - 1) % env_.size()] = (float)(envAcc_ / (double)envBin_); envAcc_ = 0; }
        }
    }
    written_ += n;
}

void Engine::Pairs::reset(size_t cap) {
    x.assign(cap, cf(0.f, 0.f)); x.shrink_to_fit();
    v.assign(cap, cf(0.f, 0.f)); v.shrink_to_fit();
    written = 0;
}
void Engine::Pairs::write(const cf* px, const cf* pv, size_t n) {
    const size_t cap = x.size();
    for (size_t done = 0; done < n;) {
        const size_t pos = (size_t)(written % cap), c = std::min(n - done, cap - pos);
        std::memcpy(&x[pos], px + done, c * sizeof(cf));
        std::memcpy(&v[pos], pv + done, c * sizeof(cf));
        done += c; written += c;
    }
}
size_t Engine::Pairs::last(size_t n, std::vector<cf>& ox, std::vector<cf>& ov) const {
    const size_t cap = x.size();
    n = (size_t)std::min<uint64_t>(n, std::min<uint64_t>(written, cap));
    ox.resize(n); ov.resize(n);
    for (size_t done = 0; done < n;) {
        const size_t pos = (size_t)((written - n + done) % cap), c = std::min(n - done, cap - pos);
        std::memcpy(&ox[done], &x[pos], c * sizeof(cf));
        std::memcpy(&ov[done], &v[pos], c * sizeof(cf));
        done += c;
    }
    return n;
}

size_t Engine::historyBytes() const {
    std::lock_guard<std::mutex> lk(histMu_);
    return (hist_.x.capacity() + hist_.v.capacity() + recent_.x.capacity() + recent_.v.capacity()) * sizeof(cf) + env_.capacity() * sizeof(float);
}

void Engine::setAdapt(Adapt a) {
    adapt_ = a;
    if (a != Adapt::Frozen) lastActive_ = a;
    { std::lock_guard<std::mutex> lk(stMu_); st_.adapt = a; }
    wake();
}
void Engine::setBypass(bool on) { pd_.setBypass(on); std::lock_guard<std::mutex> lk(stMu_); st_.bypass = on; }
void Engine::trainNow() { trainReq_ = true; wake(); }
void Engine::resetCoefficients() { loadCoefficients(identityCoeffs(cfg_.model)); }
void Engine::loadCoefficients(const std::vector<cf>& w, float trainedPeak) {
    if (w.size() != cfg_.model.terms()) return;
    std::lock_guard<std::mutex> lk(stMu_);   // with the flag: a pass that is ending either sees both or was before both
    pd_.setCoefficients(w, trainedPeak);
    restart_ = true;
}
void Engine::driveChanged() {
    {
        std::lock_guard<std::mutex> lk(stMu_);
        restart_ = true;
        settle_ = true;
        st_.bestErrDb = 0;
        st_.baseValid = false;
        mon_.baseValid = false;
        mon_.yBase.clear();
    }
    trainNow();
}
void Engine::takeRestart() {
    std::lock_guard<std::mutex> lk(stMu_);
    if (!restart_.exchange(false)) return;
    best_ = pd_.coefficients();
    bestPeak_ = pd_.trainedPeak();
    bestErr_ = 1e9;
    id_->reset();
    id_->setCurrent(best_);
}

Stats Engine::stats() const {
    std::lock_guard<std::mutex> lk(stMu_);
    Stats s = st_;
    s.bypass = pd_.bypass();
    s.active = running_.load() && !s.bypass && !pd_.isIdentity();
    if (obs_) s.obsOverflows = obs_->overflows();
    return s;
}

void Engine::loop() {
    using clk = std::chrono::steady_clock;
    auto next = clk::now() + std::chrono::milliseconds(1500);   // let the queue fill and the amplifier settle first
    while (!stop_) {
        {
            std::unique_lock<std::mutex> lk(cvMu_);
            cv_.wait_until(lk, next, [&] { return stop_.load() || trainReq_.load(); });
        }
        if (stop_) break;
        const bool forced = trainReq_.load();
        if (!forced) {
            if (adapt_.load() == Adapt::Frozen) { setState("frozen"); next = clk::now() + std::chrono::milliseconds(500); continue; }
            if (clk::now() < next) continue;
        }
        trainReq_ = false;
        forcedPass_ = forced;
        if (settle_.exchange(false)) {   // the drive just changed: samples from before it are still on their way through the receiver
            waitSettled();
            if (settle_) continue;       // it changed again (and asked for training again)
            if (stop_) break;
        }
        takeRestart();
        uint64_t have;
        { std::lock_guard<std::mutex> lk(histMu_); have = written_; }
        if (have < (uint64_t)((cfg_.captureSec + 0.3) * txRate_)) { next = clk::now() + std::chrono::milliseconds(300); continue; }
        doPass();
        const double wait = adapt_.load() == Adapt::Continuous ? cfg_.pauseSec : cfg_.burstIntervalSec;
        next = clk::now() + std::chrono::milliseconds((int64_t)(std::max(0.05, wait) * 1000.0));
        setState(adapt_.load() == Adapt::Frozen ? "frozen" : "idle");
    }
}

// After a change of the drive: until everything sent before it has come back from the receiver. Counted in samples of the transmission, which can run
// slower than the clock, over the measured delay (0.3 s at least), and by the clock as well: a queue can be filled in a burst. At most 5 s, for a transmission that stands still.
void Engine::waitSettled() {
    using clk = std::chrono::steady_clock;
    double sec = 0.3;
    { std::lock_guard<std::mutex> lk(stMu_); sec = std::max(sec, st_.latencyMs * 1e-3 + 0.1); }
    auto made = [&] { std::lock_guard<std::mutex> lk(histMu_); return written_; };
    const uint64_t target = made() + (uint64_t)(sec * txRate_);
    const auto t0 = clk::now(), least = t0 + std::chrono::milliseconds(300), deadline = t0 + std::chrono::seconds(5);
    while (!stop_ && !settle_ && (clk::now() < least || made() < target) && clk::now() < deadline) {
        std::unique_lock<std::mutex> lk(cvMu_);
        cv_.wait_for(lk, std::chrono::milliseconds(5), [&] { return stop_.load() || settle_.load(); });
    }
}

// One capture of the observation. False: rejected, or stopped or restarted. writtenAt: samples made when it began.
bool Engine::capture(std::vector<cf>& y, uint64_t& writtenAt) {
    using clk = std::chrono::steady_clock;
    ring_->clear();
    { std::lock_guard<std::mutex> lk(histMu_); writtenAt = written_; }
    const uint64_t d0 = ring_->dropped(), o0 = obs_->overflows();
    const size_t need = (size_t)(cfg_.captureSec * obsRate_);
    y.resize(need);
    size_t got = 0;
    const auto deadline = clk::now() + std::chrono::milliseconds((int64_t)((cfg_.captureSec + 2.0) * 1000.0));
    while (got < need && !stop_ && !restart_ && clk::now() < deadline) {
        ring_->waitData(1, std::chrono::microseconds(20000));
        got += ring_->read(y.data() + got, need - got);
    }
    if (stop_ || restart_) return false;   // (restart: the coefficients or the drive changed; what was captured no longer counts)
    if (got < need) {
        std::lock_guard<std::mutex> lk(stMu_);
        st_.rejected++;
        st_.lastNote = "the observation receiver delivered no samples (is it running and connected?)";
        return false;
    }
    if (ring_->dropped() != d0 || obs_->overflows() != o0) {   // lost between the ring and here, or in the radio's driver
        std::lock_guard<std::mutex> lk(stMu_);
        st_.rejected++; st_.droppedCaptures++;
        st_.lastNote = "the capture had a gap (the observation samples were not taken fast enough); skipped";
        return false;
    }
    return true;
}

// The reference would not fit the memory: a first capture against the envelope history tells the delay, then a stretch of the reference is recorded and
// the capture is taken when the middle of that stretch comes back from the receiver.
bool Engine::recordStretch(std::vector<cf>& y) {
    using clk = std::chrono::steady_clock;
    auto reject = [&](const std::string& why) { std::lock_guard<std::mutex> lk(stMu_); st_.rejected++; st_.lastNote = why; return false; };
    uint64_t at = 0;
    if (!capture(y, at)) return false;
    std::vector<double> er;
    uint64_t first;
    {
        std::lock_guard<std::mutex> lk(histMu_);
        const uint64_t bins = written_ / envBin_, k = std::min<uint64_t>(bins, env_.size());
        first = bins - k;
        for (uint64_t b = first; b < bins; b++) er.push_back(env_[(size_t)(b % env_.size())]);
    }
    const std::vector<double> eo = binPower(y.data(), y.size(), obsRate_, txRate_ / (double)envBin_);
    if (eo.size() < 64 || er.size() < eo.size() + 8) return reject("not enough data to find the delay");
    size_t L = 0;
    std::string why;
    if (!coarseMatch(eo, er, L, why)) return reject(why);
    const uint64_t pos = (first + L) * envBin_, delay = at > pos ? at - pos : 0;
    const size_t len = hist_.x.size(), cap = (size_t)(cfg_.captureSec * txRate_);
    // waits until the generator has made `target` samples; false when it stands still, or on stop and restart
    auto waitMade = [&](uint64_t target) {
        uint64_t last = 0;
        auto moved = clk::now();
        while (!stop_ && !restart_) {
            uint64_t w;
            { std::lock_guard<std::mutex> lk(histMu_); w = written_; }
            if (w >= target) return true;
            if (w != last) { last = w; moved = clk::now(); }
            else if (clk::now() - moved > std::chrono::seconds(2)) return reject("the transmission stands still: nothing to measure");
            std::unique_lock<std::mutex> lk(cvMu_);
            cv_.wait_for(lk, std::chrono::milliseconds(2), [&] { return stop_.load() || restart_.load(); });
        }
        return false;
    };
    {
        std::lock_guard<std::mutex> lk(histMu_);
        stretchAt_ = written_;
        hist_.written = 0;
    }
    if (!waitMade(stretchAt_ + delay + (len - cap) / 2) || !capture(y, at)) return false;
    { std::lock_guard<std::mutex> lk(histMu_); captureEnd_ = written_; }
    return waitMade(stretchAt_ + len);
}

void Engine::doPass() {
    using clk = std::chrono::steady_clock;
    setState("capturing");
    { std::lock_guard<std::mutex> lk(stMu_); st_.passes++; }
    // the observation, and the reference that holds what was observed
    std::vector<cf> y, cx, cv;
    const cf *hx = nullptr, *hv = nullptr;
    size_t len = 0;
    uint64_t refStart = 0, endIdx = 0;                     // endIdx: samples made when the capture ended
    if (stretch_) {
        if (!recordStretch(y)) return;
        std::lock_guard<std::mutex> lk(histMu_);           // (the stretch is full: the generator does not touch it any more)
        hx = hist_.x.data(); hv = hist_.v.data(); len = hist_.x.size();
        refStart = stretchAt_;
        endIdx = captureEnd_;
    } else {
        uint64_t at;
        if (!capture(y, at)) return;
        std::lock_guard<std::mutex> lk(histMu_);
        endIdx = written_;
        len = hist_.last(hist_.x.size(), cx, cv);
        hx = cx.data(); hv = cv.data();
        refStart = endIdx - len;
    }
    {   // what the signal is: nothing to predistort in silence or at a constant envelope, and the width when nobody told us
        const size_t m = std::min<size_t>(len, 65536);
        const TraceStats ts = traceStats(hx + (len - m), m, txRate_);
        if (!ts.valid || ts.rmsDb < -70) {
            std::lock_guard<std::mutex> lk(stMu_);
            st_.rejected++; st_.lastNote = "no signal is being sent: nothing to measure"; return;
        }
        if (ts.paprDb < 1.5) {
            std::lock_guard<std::mutex> lk(stMu_);
            st_.rejected++;
            st_.lastNote = "the envelope of this signal is almost constant (PAPR " + std::to_string((int)(ts.paprDb * 10) / 10.0).substr(0, 4) + " dB): an amplifier cannot distort it in a way the predistorter could see, and there is no envelope to align on. DPD is for signals such as OFDM or QAM.";
            return;
        }
        if (cfg_.signalBwHz <= 0 && ts.obwHz > 0) {
            cfg_.signalBwHz = ts.obwHz;
            std::lock_guard<std::mutex> lk(stMu_);
            st_.obsCoverageX = obsRate_ / cfg_.signalBwHz;
            st_.warning = coverageWarning(cfg_.signalBwHz, obsRate_, 3.0);
        }
    }
    setState("aligning");
    PassInput in;
    in.x = hx; in.v = hv; in.nRef = len; in.txRateHz = txRate_;
    in.y = y.data(); in.nObs = y.size(); in.obsRateHz = obsRate_;
    in.refStart = refStart;
    setState("fitting");
    const std::vector<cf> active = pd_.coefficients();
    const float activePeak = pd_.trainedPeak();
    const bool wasIdentity = pd_.isIdentity() || pd_.bypass();
    PassResult res = runPass(in, cfg_, *id_);
    std::lock_guard<std::mutex> lk(stMu_);
    if (restart_) { st_.lastNote = "the drive level or the coefficients changed during the training: it starts again"; return; }
    if (!res.al.ok) {
        st_.rejected++;
        st_.lastNote = res.why;
        return;
    }
    const Alignment& al = res.al;
    st_.latencyMs = 1e3 * ((double)(endIdx - refStart) - al.posRef - al.refPerObs * (double)in.nObs) / txRate_;   // from the sample being made to the same sample at the observation receiver
    st_.driftPpm = al.driftPpm; st_.cfoHz = al.cfoHz;
    st_.gainDb = db20(std::abs(std::complex<double>(al.gain.real(), al.gain.imag())));
    st_.correlation = al.correlation; st_.obsSnrDb = al.snrDb; st_.errDb = al.errDb;
    st_.shoulderValid = res.shoulderValid; st_.shoulderDb = res.shoulderDb; st_.shoulderCleanDb = res.shoulderCleanDb;
    if (!res.monX.empty()) {   // the monitor: this window, and as the "without DPD" reference when no predistortion was active during the capture
        const bool plain = wasIdentity;
        mon_.rateHz = txRate_;
        mon_.x = res.monX; mon_.v = res.monV; mon_.y = res.monY;
        mon_.merDb = merDb(res.monX.data(), res.monY.data(), res.monX.size());
        mon_.merEqDb = merEqDb(res.monX.data(), res.monY.data(), res.monX.size());
        mon_.valid = true; mon_.yIsBase = plain; mon_.pass = st_.passes;
        monAt_ = std::chrono::steady_clock::now();
        if (plain) { mon_.yBase = res.monY; mon_.merBaseDb = mon_.merDb; mon_.merEqBaseDb = mon_.merEqDb; mon_.baseValid = true; st_.baseErrDb = al.errDb; st_.baseValid = true; }
    }
    // frozen while this pass was running (and not asked for): the measurement is shown, nothing is changed
    if (adapt_.load() == Adapt::Frozen && !forcedPass_.load()) {
        st_.lastNote = "frozen: the coefficients were left as they are";
        return;
    }
    // the error measured now belongs to the coefficients that were active during the capture
    const bool bypassed = pd_.bypass();
    if (!bypassed) {
        if (bestErr_ >= 1e8 || al.errDb < bestErr_) { best_ = active; bestPeak_ = activePeak; bestErr_ = al.errDb; }
        else if (al.errDb > bestErr_ + cfg_.rollbackDb && !wasIdentity) {
            pd_.setCoefficients(best_, bestPeak_);
            id_->setCurrent(best_);
            id_->reset();
            id_->setCurrent(best_);
            bestErr_ = 1e9;   // the restored set is measured again at the next pass
            st_.rollbacks++;
            char b[200];
            snprintf(b, sizeof b, "the error rose to %.1f dB (best %.1f dB): the last coefficients were taken back", al.errDb, st_.bestErrDb);
            st_.lastNote = b;
            return;
        }
        st_.bestErrDb = bestErr_ < 1e8 ? bestErr_ : al.errDb;
    }
    st_.fitDb = res.fitDb; st_.fitIdentityDb = res.fitIdentityDb;
    if (!res.ok) { st_.rejected++; st_.lastNote = res.why; return; }
    if (res.fitDb > res.fitIdentityDb - 0.3) {
        st_.rejected++;
        st_.lastNote = "the amplifier is already linear at this drive level (the fit gains less than 0.3 dB); coefficients left as they are";
        return;
    }
    // sanity of the result: finite, bounded, and not an expansion beyond the limit over the amplitudes the signal uses
    std::vector<cf> wn = res.w;
    const double beta = std::max(0.0, std::min(1.0, cfg_.blend));
    if (beta < 1.0) for (size_t i = 0; i < wn.size(); i++) wn[i] = (float)(1.0 - beta) * active[i] + (float)beta * wn[i];
    // over every amplitude the fit has seen, up to the largest one: the predistorter holds its gain beyond that (Predistorter::setCoefficients)
    const double peak = std::min(1.0, (double)res.trainPeak);
    const size_t M = (size_t)cfg_.model.memory;
    double worst = 0;
    for (int s = 1; s <= 64; s++) {
        const double amp = peak * (double)s / 64.0;
        std::complex<double> g(0, 0);
        for (size_t ki = 0; ki < cfg_.model.orders.size(); ki++) {
            std::complex<double> sm(0, 0);
            for (size_t m = 0; m < M; m++) sm += std::complex<double>(wn[ki * M + m]);
            g += sm * std::pow(amp, cfg_.model.orders[ki] - 1);
        }
        worst = std::max(worst, std::fabs(db20(std::abs(g))));
    }
    if (!(worst <= cfg_.maxExpansionDb)) {
        st_.rejected++;
        char b[200];
        snprintf(b, sizeof b, "the new coefficients would change the gain by %.1f dB at some amplitude (limit %.1f dB); discarded", worst, cfg_.maxExpansionDb);
        st_.lastNote = b;
        return;
    }
    pd_.setCoefficients(wn, (float)peak);
    id_->setCurrent(wn);
    st_.accepted++;
    char b[200];
    snprintf(b, sizeof b, "coefficients updated (fit %.1f dB against %.1f dB without predistortion)", res.fitDb, res.fitIdentityDb);
    st_.lastNote = b;
    st_.warning = coverageWarning(cfg_.signalBwHz, obsRate_, 3.0);
    firstDone_ = true;
}

// ---- the monitor ----------------------------------------------------------------------------------------------------------------------------
bool Engine::monitor(Monitor& out) const {
    std::lock_guard<std::mutex> lk(stMu_);
    if (!mon_.valid) return false;
    out = mon_;
    out.ageSec = std::chrono::duration<double>(std::chrono::steady_clock::now() - monAt_).count();
    return true;
}

bool Engine::copyRecent(std::vector<cf>& x, std::vector<cf>& v, size_t n) const {
    std::lock_guard<std::mutex> lk(histMu_);
    const Pairs& h = stretch_ ? recent_ : hist_;
    return !h.x.empty() && h.last(n, x, v) > 0;
}

TraceStats traceStats(const cf* x, size_t n, double rateHz) {
    TraceStats t;
    if (!x || n < 16) return t;
    double sum = 0, pk = 0;
    for (size_t i = 0; i < n; i++) { const double p = (double)std::norm(x[i]); sum += p; pk = std::max(pk, p); }
    const double ms = sum / (double)n;
    if (ms <= 1e-30) return t;
    t.rmsDb = 10 * std::log10(ms); t.peakDb = 10 * std::log10(std::max(pk, 1e-30));
    t.paprDb = t.peakDb - t.rmsDb;
    std::vector<float> p(n);
    for (size_t i = 0; i < n; i++) p[i] = std::norm(x[i]);
    const size_t k = std::min(n - 1, (size_t)((double)n * 0.999));
    std::nth_element(p.begin(), p.begin() + (long)k, p.end());
    t.papr999Db = 10 * std::log10(std::max((double)p[k], 1e-30)) - t.rmsDb;
    if (rateHz > 0 && n >= 4096) {
        const size_t nn = std::min<size_t>(n, 65536);
        t.obwHz = txm::obwHz(txm::welchPsd(x + (n - nn), nn, rateHz, 2048, 32));
    }
    t.valid = true;
    return t;
}

double merDb(const cf* x, const cf* y, size_t n) {
    if (!x || !y || n < 16) return -200;
    std::complex<double> xy(0, 0);
    double xx = 0;
    for (size_t i = 0; i < n; i++) { xy += std::conj(std::complex<double>(x[i])) * std::complex<double>(y[i]); xx += (double)std::norm(x[i]); }
    if (xx <= 1e-30) return -200;
    const std::complex<double> g = xy / xx;
    double e = 0;
    for (size_t i = 0; i < n; i++) e += std::norm(std::complex<double>(y[i]) - g * std::complex<double>(x[i]));
    if (e <= 1e-30 * xx) return 200;
    return 10 * std::log10(xx * std::norm(g) / e);
}

double merEqDb(const cf* x, const cf* y, size_t n, int K) {
    if (!x || !y || K < 0 || n < (size_t)(8 * (2 * K + 1)) + 64) return -200;
    const int T = 2 * K + 1;
    const size_t lo = (size_t)K, hi = n - (size_t)K;
    using cd = std::complex<double>;
    std::vector<cd> R((size_t)T * T, cd(0, 0)), r((size_t)T, cd(0, 0));
    double yy = 0;
    for (size_t i = lo; i < hi; i++) {
        cd u[33];
        for (int k = 0; k < T; k++) u[k] = cd(x[i + (size_t)K - (size_t)k]);   // x(i + K - k): taps from -K to +K around i
        const cd yi(y[i]);
        yy += std::norm(yi);
        for (int a = 0; a < T; a++) {
            r[(size_t)a] += std::conj(u[a]) * yi;
            for (int b = 0; b <= a; b++) R[(size_t)a * T + (size_t)b] += std::conj(u[a]) * u[b];
        }
    }
    for (int a = 0; a < T; a++) for (int b = a + 1; b < T; b++) R[(size_t)a * T + (size_t)b] = std::conj(R[(size_t)b * T + (size_t)a]);
    double tr = 0;
    for (int a = 0; a < T; a++) tr += R[(size_t)a * T + (size_t)a].real();
    for (int a = 0; a < T; a++) R[(size_t)a * T + (size_t)a] += tr / T * 1e-9;   // ridge: a flat spectrum is not singular, a narrow one nearly is
    // Gaussian elimination with partial pivoting
    std::vector<cd> w = r;
    for (int c0 = 0; c0 < T; c0++) {
        int p = c0;
        for (int i = c0 + 1; i < T; i++) if (std::abs(R[(size_t)i * T + (size_t)c0]) > std::abs(R[(size_t)p * T + (size_t)c0])) p = i;
        if (std::abs(R[(size_t)p * T + (size_t)c0]) < 1e-300) return -200;
        if (p != c0) { for (int j = 0; j < T; j++) std::swap(R[(size_t)p * T + (size_t)j], R[(size_t)c0 * T + (size_t)j]); std::swap(w[(size_t)p], w[(size_t)c0]); }
        for (int i = c0 + 1; i < T; i++) {
            const cd f = R[(size_t)i * T + (size_t)c0] / R[(size_t)c0 * T + (size_t)c0];
            for (int j = c0; j < T; j++) R[(size_t)i * T + (size_t)j] -= f * R[(size_t)c0 * T + (size_t)j];
            w[(size_t)i] -= f * w[(size_t)c0];
        }
    }
    for (int i = T - 1; i >= 0; i--) {
        cd s = w[(size_t)i];
        for (int j = i + 1; j < T; j++) s -= R[(size_t)i * T + (size_t)j] * w[(size_t)j];
        w[(size_t)i] = s / R[(size_t)i * T + (size_t)i];
    }
    // y(i) ~ sum_k w_k x(i + K - k): the normal equations R w = r above solve for the weights directly
    double e = 0;
    for (size_t i = lo; i < hi; i++) {
        cd est(0, 0);
        for (int k = 0; k < T; k++) est += w[(size_t)k] * cd(x[i + (size_t)K - (size_t)k]);
        e += std::norm(cd(y[i]) - est);
    }
    if (yy <= 1e-30) return -200;
    if (e <= 1e-30 * yy) return 200;
    return 10 * std::log10(yy / e);
}

int suggestMemory(double bw, double rate) {
    if (bw <= 0 || rate <= 0) return 4;
    const double f = bw / rate;
    return f < 0.02 ? 3 : f < 0.15 ? 4 : f < 0.35 ? 6 : 8;
}

double guessBandwidth(double nominalRateHz) { return nominalRateHz > 0 ? 0.8 * nominalRateHz : 0; }

} // namespace dpd
} // namespace dect2
