// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DPD (core/src/tx/tx_dpd.cpp, docs/TX-DPD.md) against a simulated amplifier and a simulated second receiver: nothing is transmitted.
//
// The amplifier is a Rapp model (AM/AM compression, AM/PM) with a 3-tap memory, so it is NOT a memory polynomial: the fit has to generalise. The
// observation receiver is simulated with everything that makes two unsynchronised radios hard to align: a latency of 0.1 to 0.25 s, a fractional delay, a
// sample-clock difference in ppm, a carrier offset of a few kHz, an unknown complex gain, noise (or 8-bit quantisation like an RTL-SDR) and a sample rate
// that differs from the transmit rate. The tests check the estimated delay, drift, carrier offset and gain against the values put in, and then the only
// thing that counts: that the signal after the amplifier gets cleaner (error against the wanted signal, adjacent-channel power).
#include "dect2/tx/tx_dpd.h"
#include "dect2/tx/tx_measure.h"
#include "dect2/tx/tx_dpd_obs.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <complex>
#include <deque>
#include <cstdio>
#include <memory>
#include <random>
#include <thread>
#include <vector>
using namespace dect2;
using namespace dect2::dpd;
using cd = std::complex<double>;
using cf = std::complex<float>;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)
static const double kPi = 3.14159265358979323846;

// ---- test signal: band-limited Gaussian noise (what an OFDM signal looks like), streamed in overlapping chunks -------------------------------------
static void fftT(std::vector<cd>& a, bool inv) {
    const size_t n = a.size();
    for (size_t i = 1, j = 0; i < n; i++) { size_t bit = n >> 1; for (; j & bit; bit >>= 1) j ^= bit; j ^= bit; if (i < j) std::swap(a[i], a[j]); }
    for (size_t len = 2; len <= n; len <<= 1) {
        const double ang = 2 * kPi / (double)len * (inv ? 1 : -1);
        const cd wl(std::cos(ang), std::sin(ang));
        for (size_t i = 0; i < n; i += len) { cd w(1, 0); for (size_t j = 0; j < len / 2; j++) { const cd u = a[i + j], v = a[i + j + len / 2] * w; a[i + j] = u + v; a[i + j + len / 2] = u - v; w *= wl; } }
    }
    if (inv) for (auto& v : a) v /= (double)n;
}

class NoiseGen {
public:
    NoiseGen(double fs, double bw, uint32_t seed, double rms) : fs_(fs), bw_(bw), rng_(seed), rms_(rms) { prev_.assign(kHalf, cf(0.f, 0.f)); }
    void next(cf* out, size_t n) {
        for (size_t i = 0; i < n; i++) {
            if (pos_ == kHalf) refill();
            out[i] = cur_[pos_++];
        }
    }
private:
    static constexpr size_t kHalf = 1 << 16;
    void refill() {
        // a chunk of 2*kHalf samples, sin-windowed; the second half of the last chunk and the first half of this one add to constant power
        std::vector<cd> a(2 * kHalf, cd(0, 0));
        std::normal_distribution<double> g(0, 1);
        const double df = fs_ / (double)(2 * kHalf);
        size_t nb = 0;
        for (size_t k = 0; k < 2 * kHalf; k++) {
            const double f = (k < kHalf ? (double)k : (double)k - 2.0 * kHalf) * df;
            if (std::fabs(f) < bw_ / 2) { a[k] = cd(g(rng_), g(rng_)); nb++; }
        }
        fftT(a, true);
        double p = 0;
        for (auto& v : a) p += std::norm(v);
        const double sc = rms_ / std::sqrt(p / (double)a.size());
        cur_.assign(kHalf, cf(0.f, 0.f));
        for (size_t i = 0; i < 2 * kHalf; i++) {
            const double w = std::sin(kPi * ((double)i + 0.5) / (double)(2 * kHalf));
            const cf s((float)(a[i].real() * sc * w), (float)(a[i].imag() * sc * w));
            if (i < kHalf) cur_[i] = prev_[i] + s; else prev_[i - kHalf] = s;
        }
        if (first_) { first_ = false; }
        pos_ = 0;
    }
    double fs_, bw_;
    std::mt19937 rng_;
    double rms_;
    std::vector<cf> prev_, cur_;
    size_t pos_ = kHalf;
    bool first_ = true;
};

static inline cf limit09(cf s) { const float a = std::abs(s); return a > 0.9f ? s * (0.9f / a) : s; }   // what the transmitter's soft limiter does

// ---- the amplifier ---------------------------------------------------------------------------------------------------------------------------
struct Pa {
    double asat = 0.55, p = 2.0, pm = 0.6;   // Rapp compression, AM/PM at saturation (rad)
    cf h[3] = {cf(1.f, 0.f), cf(0.10f, 0.05f), cf(0.f, -0.03f)};
    cf z[3] = {};
    cf step(cf u) {
        const double r = std::abs(u);
        cf g(0.f, 0.f);
        if (r > 0) {
            const double a = r / std::pow(1.0 + std::pow(r / asat, 2 * p), 1.0 / (2 * p));
            const double q = (r / asat) * (r / asat);
            const double ph = pm * q / (1.0 + q);
            g = std::polar((float)a, (float)(std::arg(u) + ph));
        }
        z[2] = z[1]; z[1] = z[0]; z[0] = g;
        return h[0] * z[0] + h[1] * z[1] + h[2] * z[2];
    }
};

// ---- the second receiver: delay, clock difference, carrier offset, gain, noise, quantisation, another sample rate ---------------------------------
struct RadioCfg {
    double ftx = 2.048e6, frx = 2.4e6;
    double delaySec = 0.2;      // offset of the observation stream against the transmit stream, fractional part included (what the aligner must find)
    double latencySec = 0;      // real latency: the observation samples only arrive this long after they were radiated (USB and driver buffers)
    double driftPpm = 0;        // the receiver's clock: reference samples per observation sample = ftx/frx * (1 + drift)
    double cfoHz = 0;           // carrier offset (the receiver's LO against the transmitter's)
    cf gain{0.1f * 0.8f, 0.1f * 0.6f};
    double noiseRms = 1.1e-4;   // per sample (both components together)
    bool quant8 = false;        // 8-bit I/Q like an RTL-SDR: the full scale is set so that the signal peak is at 0.6 of it
    double quantFull = 0.1;
    uint32_t seed = 7;
};

class FakeRadio {
public:
    explicit FakeRadio(const RadioCfg& c) : c_(c), rng_(c.seed) {
        const double b = c.ftx / c.frx;
        cutoff_ = b > 1.0 ? 0.95 / b : 1.0;
        half_ = (int)std::ceil(12.0 / cutoff_);
        T_ = 2 * half_;
        tab_.assign((size_t)(kPh + 1) * T_, 0.f);
        for (int ph = 0; ph <= kPh; ph++) {
            const double f = (double)ph / kPh;
            double sum = 0;
            for (int j = 0; j < T_; j++) {
                const double t = (double)(j - half_ + 1) - f, u = t / half_;
                double h = 0;
                if (std::fabs(u) < 1) {
                    const double x = kPi * cutoff_ * t;
                    double i0 = 1, tt = 1; const double arg = 9.0 * std::sqrt(1 - u * u);
                    for (int k = 1; k < 40; k++) { tt *= (arg / (2.0 * k)) * (arg / (2.0 * k)); i0 += tt; }
                    double i0b = 1; tt = 1; for (int k = 1; k < 40; k++) { tt *= (9.0 / (2.0 * k)) * (9.0 / (2.0 * k)); i0b += tt; }
                    h = cutoff_ * (std::fabs(x) < 1e-12 ? 1.0 : std::sin(x) / x) * i0 / i0b;
                }
                tab_[(size_t)ph * T_ + j] = (float)h; sum += h;
            }
            for (int j = 0; j < T_; j++) tab_[(size_t)ph * T_ + j] = (float)(tab_[(size_t)ph * T_ + j] / sum);
        }
        // the delay: prepend whole samples, start the read position at the fractional remainder
        const double d = c.delaySec * c.ftx;
        dint_ = (size_t)std::ceil(d);
        pnext_ = (double)dint_ - d + (double)half_;   // read position in the buffer (buffer index 0 = first prepended zero), kept half_ samples in
        buf_.assign(dint_ + (size_t)half_ + 8, cf(0.f, 0.f));
        step_ = c.ftx / c.frx * (1.0 + c.driftPpm * 1e-6);
        fifo_.assign((size_t)(c.latencySec * c.frx), cf(0.f, 0.f));
    }
    // what the first observation sample read from the transmit stream: truth for the tests
    double truthPos(size_t k) const { return (double)k * step_ - c_.delaySec * c_.ftx - 8.0; }   // 8: the extra zeros the buffer starts with
    double truthStep() const { return step_; }
    template <class Sink> void push(const cf* v, size_t n, Sink sink) {
        for (size_t i = 0; i < n; i++) buf_.push_back(pa_.step(v[i]));
        std::vector<cf> out;
        while (pnext_ + half_ + 1 < (double)buf_.size()) {
            const double fl = std::floor(pnext_);
            const size_t i0 = (size_t)fl;
            const double fp = (pnext_ - fl) * kPh;
            const int ph = std::min((int)fp, kPh - 1);
            const float a = (float)(fp - ph);
            const float* h0 = &tab_[(size_t)ph * T_];
            const float* h1 = h0 + T_;
            float r0 = 0, q0 = 0, r1 = 0, q1 = 0;
            const cf* x = &buf_[i0 - half_ + 1];
            for (int j = 0; j < T_; j++) { r0 += h0[j] * x[j].real(); q0 += h0[j] * x[j].imag(); r1 += h1[j] * x[j].real(); q1 += h1[j] * x[j].imag(); }
            cf s(r0 + a * (r1 - r0), q0 + a * (q1 - q0));
            s = s * c_.gain;
            const double ph2 = 2 * kPi * c_.cfoHz * (double)k_ / c_.frx;
            s = s * cf((float)std::cos(ph2), (float)std::sin(ph2));
            if (c_.noiseRms > 0) { std::normal_distribution<float> g(0.f, (float)(c_.noiseRms / std::sqrt(2.0))); s += cf(g(rng_), g(rng_)); }
            if (c_.quant8) {
                const double fullScale = c_.quantFull / 0.6;
                auto q = [&](double v) { double t = std::round(v / fullScale * 127.0); t = std::max(-128.0, std::min(127.0, t)); return t / 127.0 * fullScale; };
                s = cf((float)q(s.real()), (float)q(s.imag()));
            }
            out.push_back(s);
            pnext_ += step_;
            k_++;
        }
        const size_t drop = (size_t)std::max(0.0, std::floor(pnext_) - half_ - 2);
        if (drop > 4096) { buf_.erase(buf_.begin(), buf_.begin() + (long)drop); pnext_ -= (double)drop; }
        for (auto& o : out) { fifo_.push_back(o); o = fifo_.front(); fifo_.pop_front(); }
        if (!out.empty()) sink(out.data(), out.size());
    }
    Pa& pa() { return pa_; }
private:
    static constexpr int kPh = 512;
    RadioCfg c_;
    std::mt19937 rng_;
    Pa pa_;
    double cutoff_ = 1;
    int half_ = 12, T_ = 24;
    std::vector<float> tab_;
    std::vector<cf> buf_;
    std::deque<cf> fifo_;
    size_t dint_ = 0;
    double pnext_ = 0, step_ = 1;
    uint64_t k_ = 0;
};

// ---- measures on the ideal amplifier (no receiver in the way) ---------------------------------------------------------------------------------
struct Quality { double errDb, acprDb; };
static Quality measure(const std::vector<cf>& xin, const std::vector<cf>& coef, const Model& m, double fs, double bw) {
    Predistorter pd;
    pd.configure(m);
    pd.setCoefficients(coef);
    std::vector<cf> v(xin.size()), y(xin.size());
    pd.process(xin.data(), v.data(), xin.size());
    for (auto& q : v) q = limit09(q);
    Pa pa;
    for (size_t i = 0; i < v.size(); i++) y[i] = pa.step(v[i]);
    // linearity error: the amplifier output against the wanted signal after the best complex gain and the best fractional delay (the amplifier's own
    // memory taps delay the signal a little; that is not distortion). y ~ g x + d x', x' the central difference.
    const size_t s0 = 4096;
    cd a11(0, 0), a12(0, 0), a22(0, 0), b1(0, 0), b2(0, 0);
    double py = 0;
    for (size_t i = s0; i + 1 < y.size(); i++) {
        const cd xv(xin[i]), dv = 0.5 * (cd(xin[i + 1]) - cd(xin[i - 1])), yv(y[i]);
        a11 += std::norm(xv); a12 += std::conj(xv) * dv; a22 += std::norm(dv);
        b1 += std::conj(xv) * yv; b2 += std::conj(dv) * yv;
        py += std::norm(yv);
    }
    const cd det = a11 * a22 - a12 * std::conj(a12);
    const cd g = (b1 * a22 - a12 * b2) / det, dd = (a11 * b2 - std::conj(a12) * b1) / det;
    double e = 0, pg = 0;
    for (size_t i = s0; i + 1 < y.size(); i++) {
        const cd xv(xin[i]), dv = 0.5 * (cd(xin[i + 1]) - cd(xin[i - 1]));
        e += std::norm(cd(y[i]) - g * xv - dd * dv);
        pg += std::norm(g * xv);
    }
    Quality q;
    q.errDb = 10 * std::log10(e / pg);
    const txm::Psd p = txm::welchPsd(y.data() + s0, y.size() - s0, fs, 2048, 64);
    const txm::Acpr a = txm::acpr(p, bw, 1.25 * bw, 0.0);   // channels [0.75, 1.75] x bw away: clear of the band edge's own leakage
    q.acprDb = 0.5 * (a.lowerDb + a.upperDb);
    return q;
}

static std::vector<cf> genSignal(double fs, double bw, size_t n, uint32_t seed, double rms) {
    NoiseGen g(fs, bw, seed, rms);
    std::vector<cf> x(n);
    g.next(x.data(), n);
    return x;
}

// ---- 1. the predistorter ------------------------------------------------------------------------------------------------------------------------
static void predistorterChecks() {
    Model m;
    Predistorter pd;
    pd.configure(m);
    const auto x = genSignal(2.048e6, 400e3, 50000, 3, 0.25);
    std::vector<cf> a(x.size()), b(x.size());
    pd.process(x.data(), a.data(), x.size());
    double d = 0;
    for (size_t i = 0; i < x.size(); i++) d = std::max(d, (double)std::abs(a[i] - x[i]));
    CHECK(d < 1e-6, "identity predistorter changes the signal by %g", d);
    CHECK(pd.isIdentity(), "fresh coefficients are the identity");
    // block-size independence with real coefficients
    std::vector<cf> w(m.terms(), cf(0.f, 0.f));
    w[0] = cf(0.95f, 0.02f); w[1] = cf(0.04f, -0.01f); w[m.memory] = cf(0.4f, 0.1f); w[m.memory + 1] = cf(-0.05f, 0.02f); w[2 * m.memory] = cf(-0.8f, 0.3f);
    pd.setCoefficients(w);
    CHECK(!pd.isIdentity(), "set coefficients are not the identity");
    pd.reset();
    pd.process(x.data(), a.data(), x.size());
    pd.reset();
    size_t pos = 0, sz = 1;
    while (pos < x.size()) { const size_t c = std::min(sz, x.size() - pos); pd.process(x.data() + pos, b.data() + pos, c); pos += c; sz = sz * 3 % 997 + 1; }
    d = 0;
    for (size_t i = 0; i < x.size(); i++) d = std::max(d, (double)std::abs(a[i] - b[i]));
    CHECK(d < 1e-6, "output depends on the block sizes (%g)", d);
    // bypass: crossfades into the unchanged signal, and back
    pd.reset();
    pd.setBypass(true);
    std::vector<cf> c(x.size());
    pd.process(x.data(), c.data(), x.size());
    d = 0;
    for (size_t i = 1024; i < x.size(); i++) d = std::max(d, (double)std::abs(c[i] - x[i]));
    CHECK(d < 1e-6, "bypass does not pass the signal through (%g)", d);
    CHECK(std::abs(c[0] - a[0]) < 0.1 * std::abs(a[0]) + 0.05, "bypass starts with a jump instead of a fade");
    pd.setBypass(false);
    pd.process(x.data(), c.data(), x.size());
    d = 0;
    for (size_t i = 1024; i < x.size(); i++) d = std::max(d, (double)std::abs(c[i] - a[i]));
    CHECK(d < 1e-5, "leaving bypass does not restore the predistortion (%g)", d);
    printf("  predistorter: identity, block-size independence, bypass cross-fade: ok\n");
}

// ---- 2. identification on a noiseless memory polynomial: the maths -------------------------------------------------------------------------------
static void identifyChecks() {
    Model m;
    m.orders = {1, 3, 5};
    m.memory = 3;
    std::vector<cf> wt(m.terms(), cf(0.f, 0.f));
    wt[0] = cf(1.f, 0.05f); wt[1] = cf(0.08f, -0.03f); wt[2] = cf(-0.02f, 0.01f);
    wt[3] = cf(0.5f, -0.2f); wt[4] = cf(0.1f, 0.05f); wt[6 + 0] = cf(-1.2f, 0.6f); wt[6 + 2] = cf(0.2f, 0.f);
    const auto yg = genSignal(2.048e6, 800e3, 120000, 11, 0.3);
    std::vector<cf> t(yg.size());
    {
        Predistorter pd;
        pd.configure(m);
        pd.setCoefficients(wt);
        pd.process(yg.data(), t.data(), yg.size());
    }
    for (Algo algo : {Algo::LeastSquares, Algo::Rls, Algo::Lms}) {
        Config c;
        c.algo = algo;
        c.lmsStep = 0.5;
        Identifier id(m, c);
        std::vector<cf> w;
        double fit = 0, idd = 0;
        std::string why;
        bool ok = true;
        const int passes = algo == Algo::Lms ? 12 : 1;
        for (int i = 0; i < passes && ok; i++) ok = id.fit(yg, t, 0, 1, w, fit, idd, why);
        CHECK(ok, "%s fit failed: %s", algoName(algo), why.c_str());
        double werr = 0, wn = 0;
        for (size_t i = 0; i < w.size() && ok; i++) { werr += std::norm(w[i] - wt[i]); wn += std::norm(wt[i]); }
        printf("  identify %-14s fit %.1f dB (no predistortion: %.1f dB), coefficient error %.1f dB\n", algoName(algo), fit, idd, 10 * std::log10(werr / wn + 1e-30));
        const double lim = algo == Algo::LeastSquares ? -60 : algo == Algo::Rls ? -35 : -15;
        CHECK(fit < lim, "%s: fit %.1f dB is not below %.0f dB", algoName(algo), fit, lim);
        if (algo == Algo::LeastSquares) CHECK(10 * std::log10(werr / wn + 1e-30) < -50, "LS did not recover the coefficients");
    }
    Model bad;
    bad.orders = {3, 5};
    CHECK(!bad.valid(), "a model without order 1 is accepted");
    bad.orders = {1, 4};
    CHECK(!bad.valid(), "an even order is accepted");
    bad.orders = {1, 3}; bad.memory = 9;
    CHECK(!bad.valid(), "memory 9 is accepted");
}

// ---- 3. one training pass through the whole alignment ------------------------------------------------------------------------------------------
struct Scen {
    const char* name;
    RadioCfg radio;
    double bw = 400e3;
    Model model;
    Algo algo = Algo::LeastSquares;
    bool sharedClock = false;
    double minGainErr = 8;      // required improvement of the error (dB)
    double minGainAcpr = 6;
    double driftTol = 1.5, cfoTol = 3, posTol = 0.15;
};

static void scenario(const Scen& s) {
    const double ftx = s.radio.ftx, frx = s.radio.frx;
    const size_t N = (size_t)((s.radio.delaySec + 0.45) * ftx);
    const std::vector<cf> x = genSignal(ftx, s.bw, N, 5, 0.15);
    FakeRadio radio(s.radio);
    std::vector<cf> obs;
    for (size_t p = 0; p < N; p += 65536) {
        const size_t n = std::min<size_t>(65536, N - p);
        radio.push(x.data() + p, n, [&](const cf* o, size_t m) { obs.insert(obs.end(), o, o + m); });
    }
    Config cfg;
    cfg.model = s.model;
    cfg.algo = s.algo;
    cfg.signalBwHz = s.bw;
    cfg.sharedClock = s.sharedClock;
    const size_t ncap = (size_t)(0.06 * frx);
    const size_t kc = (size_t)((s.radio.delaySec + 0.1) * frx);
    CHECK(kc + ncap < obs.size(), "%s: the simulated observation is too short", s.name);
    // the history the engine would have: everything up to a little after the capture ends
    const double aTrue = radio.truthPos(kc);
    const size_t he = std::min(N, (size_t)(aTrue + (double)ncap * radio.truthStep()) + (size_t)(0.03 * ftx));
    PassInput in;
    in.x = x.data(); in.v = x.data(); in.nRef = he; in.txRateHz = ftx;
    in.y = obs.data() + kc; in.nObs = ncap; in.obsRateHz = frx;
    Identifier id(cfg.model, cfg);
    const auto t0 = std::chrono::steady_clock::now();
    const PassResult r = runPass(in, cfg, id);
    const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    CHECK(r.ok, "%s: the pass failed: %s", s.name, r.why.c_str());
    if (!r.ok) return;
    const double posErr = r.al.posRef - aTrue;
    const double driftTrue = s.radio.driftPpm;
    const double cfoTrue = s.radio.cfoHz;
    cd gtrue = cd(s.radio.gain) ;   // the small-signal gain of the amplifier is 1 (Rapp, memory taps add a little): compared loosely
    const double gdb = 20 * std::log10(std::abs(cd(r.al.gain)));
    printf("  %-34s pos %+.3f samples, drift %+.2f ppm (true %+.1f), cfo %+.1f Hz (true %+.0f), gain %.1f dB (chain %.1f), corr %.3f, fit %.1f / %.1f dB, %.2f s\n",
           s.name, posErr, r.al.driftPpm, driftTrue, r.al.cfoHz, cfoTrue, gdb, 20 * std::log10(std::abs(gtrue)), r.al.correlation, r.fitDb, r.fitIdentityDb, secs);
    CHECK(std::fabs(posErr) < s.posTol, "%s: delay error %.3f reference samples", s.name, posErr);
    CHECK(std::fabs(r.al.driftPpm - driftTrue) < s.driftTol, "%s: drift %.2f ppm, true %.2f", s.name, r.al.driftPpm, driftTrue);
    CHECK(std::fabs(r.al.cfoHz - cfoTrue) < s.cfoTol, "%s: carrier offset %.2f Hz, true %.2f", s.name, r.al.cfoHz, cfoTrue);
    CHECK(std::fabs(gdb - 20 * std::log10(std::abs(gtrue))) < 1.5, "%s: gain %.2f dB, chain %.2f dB", s.name, gdb, 20 * std::log10(std::abs(gtrue)));
    CHECK(r.al.correlation > 0.95, "%s: correlation %.3f", s.name, r.al.correlation);
    CHECK(r.fitDb < r.fitIdentityDb - 3, "%s: the fit is not better than no predistortion (%.1f vs %.1f)", s.name, r.fitDb, r.fitIdentityDb);
    // the result on a fresh signal through the ideal amplifier
    const auto x2 = genSignal(ftx, s.bw, 400000, 99, 0.15);
    const std::vector<cf> idc = [&] { std::vector<cf> w(s.model.terms(), cf(0.f, 0.f)); w[0] = cf(1.f, 0.f); return w; }();
    const Quality q0 = measure(x2, idc, s.model, ftx, s.bw), q1 = measure(x2, r.w, s.model, ftx, s.bw);
    printf("  %-34s   error %.1f -> %.1f dB, adjacent channel %.1f -> %.1f dBc\n", "", q0.errDb, q1.errDb, q0.acprDb, q1.acprDb);
    CHECK(q0.errDb - q1.errDb > s.minGainErr, "%s: the error improved by only %.1f dB", s.name, q0.errDb - q1.errDb);
    CHECK(q0.acprDb - q1.acprDb > s.minGainAcpr, "%s: the adjacent-channel power improved by only %.1f dB", s.name, q0.acprDb - q1.acprDb);
    if (cfg.signalBwHz > 0 && r.shoulderValid) CHECK(r.shoulderDb > r.shoulderCleanDb - 3, "%s: the shoulder figure (%.1f) is below the clean signal's (%.1f)", s.name, r.shoulderDb, r.shoulderCleanDb);
}

// ---- 4. the engine: threads, a ring, a transmit stream, adaptation control -------------------------------------------------------------------
class FakeObserver : public Observer {
public:
    bool start(IqRing& ring, std::string&) override { ring_ = &ring; return true; }
    void stop() override { ring_ = nullptr; }
    double sampleRate() const override { return rate_; }
    std::string name() const override { return "simulated receiver"; }
    IqRing* ring() { return ring_.load(); }
    double rate_ = 2.4e6;
private:
    std::atomic<IqRing*> ring_{nullptr};
};

static void engineChecks() {
    RadioCfg rc;
    rc.ftx = 2.048e6; rc.frx = 2.4e6; rc.delaySec = 0.0123; rc.latencySec = 0.18; rc.driftPpm = 12; rc.cfoHz = 2300; rc.quant8 = false;
    const double bw = 400e3;
    FakeRadio radio(rc);
    auto fo = std::make_unique<FakeObserver>();
    FakeObserver* fop = fo.get();
    fop->rate_ = rc.frx;
    Config cfg;
    cfg.signalBwHz = bw;
    cfg.burstIntervalSec = 0.8;
    cfg.captureSec = 0.06;
    Engine eng;
    std::string err;
    CHECK(eng.start(cfg, rc.ftx, 0.25, std::move(fo), err), "engine start: %s", err.c_str());
    NoiseGen gen(rc.ftx, bw, 21, 0.15);
    const size_t blk = 16384;
    std::vector<cf> x(blk), v(blk);
    auto run = [&](double seconds) {
        const auto t0 = std::chrono::steady_clock::now();
        size_t made = 0;
        const size_t total = (size_t)(seconds * rc.ftx);
        while (made < total) {
            gen.next(x.data(), blk);
            eng.process(x.data(), v.data(), blk);
            for (size_t i = 0; i < blk; i++) v[i] = limit09(v[i]);
            radio.push(v.data(), blk, [&](const cf* o, size_t n) { if (IqRing* r = fop->ring()) r->write(o, n); });
            made += blk;
            const auto due = t0 + std::chrono::duration<double>((double)made / rc.ftx / 2.0);   // twice real time
            std::this_thread::sleep_until(due);
        }
    };
    run(6.0);
    Stats s = eng.stats();
    printf("  engine: %llu passes, %llu accepted, %llu rejected, %llu rollbacks; latency %.0f ms, drift %.1f ppm, cfo %.0f Hz, error %.1f dB (best %.1f)\n    note: %s\n",
           (unsigned long long)s.passes, (unsigned long long)s.accepted, (unsigned long long)s.rejected, (unsigned long long)s.rollbacks, s.latencyMs, s.driftPpm, s.cfoHz, s.errDb, s.bestErrDb, s.lastNote.c_str());
    CHECK(s.passes >= 3, "only %llu passes in 6 s", (unsigned long long)s.passes);
    CHECK(s.accepted >= 1, "no coefficient update was accepted (%s)", s.lastNote.c_str());
    CHECK(s.active, "the predistorter is not active");
    CHECK(std::fabs(s.driftPpm - rc.driftPpm) < 2.0, "drift %.2f ppm, true %.1f", s.driftPpm, rc.driftPpm);
    CHECK(std::fabs(s.cfoHz - rc.cfoHz) < 5.0, "carrier offset %.1f Hz, true %.0f", s.cfoHz, rc.cfoHz);
    CHECK(std::fabs(s.latencyMs - 1e3 * rc.latencySec) < 30.0, "latency %.1f ms, true %.0f", s.latencyMs, 1e3 * rc.latencySec);
    const auto x2 = genSignal(rc.ftx, bw, 400000, 77, 0.15);
    std::vector<cf> idc(cfg.model.terms(), cf(0.f, 0.f));
    idc[0] = cf(1.f, 0.f);
    const Quality q0 = measure(x2, idc, cfg.model, rc.ftx, bw), q1 = measure(x2, eng.coefficients(), cfg.model, rc.ftx, bw);
    printf("  engine result: error %.1f -> %.1f dB, adjacent channel %.1f -> %.1f dBc\n", q0.errDb, q1.errDb, q0.acprDb, q1.acprDb);
    CHECK(q0.errDb - q1.errDb > 8, "closed loop: the error improved by only %.1f dB", q0.errDb - q1.errDb);
    CHECK(q0.acprDb - q1.acprDb > 6, "closed loop: the adjacent-channel power improved by only %.1f dB", q0.acprDb - q1.acprDb);

    {   // the monitor: the first pass ran without predistortion (the "before"), the later ones with it
        Monitor m;
        CHECK(eng.monitor(m), "the monitor has no window after several passes");
        if (m.valid) {
            const TraceStats tx = traceStats(m.x.data(), m.x.size(), m.rateHz), tv = traceStats(m.v.data(), m.v.size(), m.rateHz), ty = traceStats(m.y.data(), m.y.size(), m.rateHz);
            printf("  monitor: MER %.1f dB now, %.1f dB without DPD; PAPR x %.1f, v %.1f, y %.1f dB; x rms %.1f dBFS, obw %.0f kHz\n", m.merDb, m.merBaseDb, tx.paprDb, tv.paprDb, ty.paprDb, tx.rmsDb, tx.obwHz / 1e3);
            CHECK(m.baseValid, "no measurement without predistortion was kept");
            CHECK(m.merDb > m.merBaseDb + 8, "MER %.1f dB with DPD against %.1f dB without", m.merDb, m.merBaseDb);
            CHECK(tx.valid && tv.valid && ty.valid && tx.paprDb > 3 && tx.paprDb < 20, "PAPR of the wanted signal %.1f dB", tx.paprDb);
            CHECK(tx.obwHz > 0.5 * bw && tx.obwHz < 2 * bw, "occupied bandwidth %.0f Hz for a %.0f Hz signal", tx.obwHz, bw);
            CHECK(m.x.size() == m.v.size() && m.x.size() == m.y.size() && m.x.size() >= 4096, "the monitor window sizes differ");
        }
        std::vector<cf> rx, rv;
        CHECK(eng.copyRecent(rx, rv, 8192) && rx.size() == 8192 && rv.size() == 8192, "copyRecent");
        const double mid = merDb(rx.data(), rx.data(), rx.size());
        CHECK(mid > 100, "MER of identical signals is %.1f dB", mid);
    }
    // freeze: no more passes (other than the one asked for), coefficients unchanged
    eng.freeze(true);
    run(1.2);   // a pass that was already running may finish; it must not change anything
    const auto wFrozen = eng.coefficients();
    const uint64_t p0 = eng.stats().passes;
    run(2.2);
    const uint64_t p1 = eng.stats().passes;
    CHECK(p1 == p0, "frozen: %llu passes ran", (unsigned long long)(p1 - p0));
    CHECK(eng.coefficients() == wFrozen, "frozen: the coefficients changed");
    // a training burst on request while frozen
    eng.trainNow();
    run(1.6);
    CHECK(eng.stats().passes > p1, "trainNow() did not train");
    // bypass: the output is the input
    eng.setBypass(true);
    run(0.1);
    gen.next(x.data(), blk);
    eng.process(x.data(), v.data(), blk);
    double d = 0;
    for (size_t i = 1024; i < blk; i++) d = std::max(d, (double)std::abs(v[i] - x[i]));
    CHECK(d < 1e-6, "bypass: output differs from input by %g", d);
    CHECK(!eng.stats().active, "bypass: still reported active");
    eng.setBypass(false);
    // coefficients can be reset and loaded
    eng.resetCoefficients();
    CHECK(eng.stats().active == false, "reset: still active");
    eng.loadCoefficients(wFrozen);
    CHECK(eng.coefficients() == wFrozen, "load: coefficients not restored");
    eng.stop();
    CHECK(!eng.running(), "engine still running after stop");
}

// ---- 5. a receiver that gives nothing must not hurt -------------------------------------------------------------------------------------------------
static void silentReceiver() {
    auto fo = std::make_unique<FakeObserver>();
    Config cfg;
    cfg.burstIntervalSec = 0.5;
    cfg.captureSec = 0.05;
    Engine eng;
    std::string err;
    CHECK(eng.start(cfg, 2.048e6, 0.2, std::move(fo), err), "start: %s", err.c_str());
    NoiseGen gen(2.048e6, 400e3, 5, 0.15);
    std::vector<cf> x(16384), v(16384);
    const auto t0 = std::chrono::steady_clock::now();
    size_t made = 0;
    while (made < (size_t)(9.0 * 2.048e6)) {
        gen.next(x.data(), x.size());
        eng.process(x.data(), v.data(), x.size());
        made += x.size();
        std::this_thread::sleep_until(t0 + std::chrono::duration<double>((double)made / 2.048e6 / 2.0));
    }
    const Stats s = eng.stats();
    double d = 0;
    for (size_t i = 0; i < x.size(); i++) d = std::max(d, (double)std::abs(v[i] - x[i]));
    CHECK(s.accepted == 0, "coefficients were accepted without any observation");
    CHECK(d < 1e-6, "the signal was changed without any observation (%g)", d);
    CHECK(s.lastNote.find("no samples") != std::string::npos || s.passes == 0, "the missing observation was not reported: '%s'", s.lastNote.c_str());
    printf("  no observation: nothing accepted, signal untouched, reported \"%s\"\n", s.lastNote.c_str());
    eng.stop();
}


// the built-in simulated amplifier (what the panel offers for trying it without hardware), driven the way the transmit session drives it
static void simulatedChecks() {
    ObsSetup os; os.kind = ObsSetup::Simulated; os.simSat = 0.5;
    TxTune tune; tune.centerHz = 100e6;
    std::string err;
    auto obs = makeObserverFactory(os)(tune, 2.048e6, nullptr, err);
    CHECK(obs != nullptr, "no simulated observer");
    if (!obs) return;
    Config cfg; cfg.signalBwHz = 400e3; cfg.burstIntervalSec = 0.8; cfg.captureSec = 0.06;
    Engine eng;
    CHECK(eng.start(cfg, 2.048e6, 0.25, std::move(obs), err), "sim engine start: %s", err.c_str());
    NoiseGen gen(2.048e6, 400e3, 5, 0.15);
    const size_t blk = 16384;
    std::vector<cf> x(blk), v(blk);
    const auto t0 = std::chrono::steady_clock::now();
    size_t made = 0;
    while (made < (size_t)(6.0 * 2.048e6)) {
        gen.next(x.data(), blk);
        eng.process(x.data(), v.data(), blk);
        made += blk;
        std::this_thread::sleep_until(t0 + std::chrono::duration<double>((double)made / 2.048e6 / 2.0));
    }
    Monitor m;
    const bool got = eng.monitor(m);
    CHECK(got && m.baseValid, "simulated amplifier: no monitor data (%s)", eng.stats().lastNote.c_str());
    if (got) {
        printf("  simulated amplifier: MER %.1f dB with DPD (%.1f without the linear response), %.1f dB without; %llu accepted\n", m.merDb, m.merEqDb, m.merBaseDb, (unsigned long long)eng.stats().accepted);
        CHECK(m.merDb > m.merBaseDb + 6, "simulated amplifier: MER %.1f against %.1f dB", m.merDb, m.merBaseDb);
    }
    eng.stop();
}

// the linear-equalised MER, the memory suggestion, and a signal with a constant envelope
static void generalChecks() {
    NoiseGen g(2.4e6, 1.5e6, 11, 0.2);
    std::vector<cf> x(32768), y(32768);
    g.next(x.data(), x.size());
    const cf h[3] = {{1.f, 0.f}, {0.15f, 0.08f}, {-0.05f, 0.03f}};
    for (size_t i = 0; i < x.size(); i++) { cf a(0, 0); for (int k = 0; k < 3; k++) if (i >= (size_t)k) a += h[k] * x[i - (size_t)k]; y[i] = a * cf(0.1f, 0.05f); }
    const double m = merDb(x.data(), y.data(), x.size()), me = merEqDb(x.data(), y.data(), x.size());
    printf("  a purely linear chain: MER %.1f dB, %.1f dB after the linear equaliser\n", m, me);
    CHECK(m < 30 && me > 80, "linear equaliser: %.1f / %.1f dB", m, me);
    // the nonlinear part stays: a cubic term is not removed by a linear filter
    for (size_t i = 0; i < x.size(); i++) y[i] += 0.3f * x[i] * std::norm(x[i]);
    const double mn = merEqDb(x.data(), y.data(), x.size());
    CHECK(mn < 45 && mn > 5, "the nonlinear error must remain after equalisation: %.1f dB", mn);
    CHECK(suggestMemory(10e3, 2.4e6) == 3 && suggestMemory(400e3, 4e6) == 4 && suggestMemory(1.536e6, 2.4e6) == 8 && suggestMemory(0, 2.4e6) == 4, "suggestMemory");
    CHECK(guessBandwidth(2.048e6) > 1.6e6 && guessBandwidth(0) == 0, "guessBandwidth");

    // a constant envelope: the pass is refused with an explanation
    ObsSetup os; os.kind = ObsSetup::Simulated;
    std::string err;
    TxTune tune; tune.centerHz = 100e6;
    auto obs = makeObserverFactory(os)(tune, 2.048e6, nullptr, err);
    Config cfg; cfg.burstIntervalSec = 0.5; cfg.model.memory = 0;   // 0: automatic
    Engine eng;
    CHECK(eng.start(cfg, 2.048e6, 0.25, std::move(obs), err), "const-envelope engine start: %s", err.c_str());
    std::vector<cf> xs(16384), vs(16384);
    double ph = 0; size_t made = 0;
    const auto t0 = std::chrono::steady_clock::now();
    while (made < (size_t)(3.5 * 2.048e6)) {
        for (auto& v : xs) { ph += 0.3; v = std::polar(0.3f, (float)ph); }
        eng.process(xs.data(), vs.data(), xs.size());
        made += xs.size();
        std::this_thread::sleep_until(t0 + std::chrono::duration<double>((double)made / 2.048e6 / 2.0));
    }
    const Stats st = eng.stats();
    printf("  constant envelope: %llu passes, %llu accepted, \"%s\"\n", (unsigned long long)st.passes, (unsigned long long)st.accepted, st.lastNote.substr(0, 70).c_str());
    CHECK(st.accepted == 0 && st.lastNote.find("constant") != std::string::npos, "a constant envelope must be refused with a reason");
    eng.stop();
}

int main() {
    printf("predistorter\n");
    predistorterChecks();
    printf("identification\n");
    identifyChecks();
    printf("alignment and fit through a simulated second receiver\n");
    {
        Scen s;
        s.name = "same rate, no offsets, clean";
        s.radio.ftx = 2.048e6; s.radio.frx = 2.048e6; s.radio.delaySec = 0.2;
        scenario(s);
    }
    {
        Scen s;
        s.name = "RTL-SDR 2.4 Msps, +3.1 kHz, +18 ppm";
        s.radio.ftx = 2.048e6; s.radio.frx = 2.4e6; s.radio.delaySec = 0.213456; s.radio.cfoHz = 3100; s.radio.driftPpm = 18;
        scenario(s);
    }
    {
        Scen s;
        s.name = "RTL-SDR, -40 ppm, +9 kHz, 8-bit";
        s.radio.ftx = 2.048e6; s.radio.frx = 2.4e6; s.radio.delaySec = 0.15; s.radio.cfoHz = 9000; s.radio.driftPpm = -40; s.radio.quant8 = true; s.radio.noiseRms = 0;
        s.minGainErr = 6; s.minGainAcpr = 4; s.driftTol = 3; s.cfoTol = 6;
        scenario(s);
    }
    {
        Scen s;
        s.name = "shared clock (HackRF Pro CLKOUT)";
        s.radio.ftx = 2.048e6; s.radio.frx = 2.4e6; s.radio.delaySec = 0.17; s.radio.cfoHz = 0; s.radio.driftPpm = 0;
        s.sharedClock = true;
        scenario(s);
    }
    {
        Scen s;
        s.name = "narrow window: TX 4 Msps, RX 2.4 Msps";
        s.radio.ftx = 4e6; s.radio.frx = 2.4e6; s.radio.delaySec = 0.14; s.radio.cfoHz = -1700; s.radio.driftPpm = 7;
        s.minGainErr = 5; s.minGainAcpr = 4; s.driftTol = 3; s.cfoTol = 6;
        scenario(s);
    }
    {
        Scen s;
        s.name = "DRM-sized signal (10 kHz) at 2.048 Msps";
        s.radio.ftx = 2.048e6; s.radio.frx = 2.4e6; s.radio.delaySec = 0.16; s.radio.cfoHz = 1200; s.radio.driftPpm = -9;
        s.bw = 10e3;
        s.model.memory = 2;
        s.minGainErr = 6; s.minGainAcpr = 0; s.driftTol = 15; s.cfoTol = 6; s.posTol = 1.0;   // a 10 kHz signal pins the timing only loosely, and does not need it tighter
        scenario(s);
    }
    {
        Scen s;
        s.name = "RLS instead of least squares";
        s.radio.ftx = 2.048e6; s.radio.frx = 2.4e6; s.radio.delaySec = 0.2; s.radio.cfoHz = 800; s.radio.driftPpm = 5;
        s.algo = Algo::Rls;
        s.minGainErr = 5; s.minGainAcpr = 3;
        scenario(s);
    }
    printf("engine (threads, ring, adaptation control)\n");
    engineChecks();
    printf("general\n");
    generalChecks();
    printf("simulated amplifier\n");
    simulatedChecks();
    printf("no observation\n");
    silentReceiver();
    printf("advice\n");
    CHECK(!coverageWarning(1.536e6, 2.4e6, 3).empty(), "DAB at 2.4 Msps should be warned about");
    CHECK(coverageWarning(10e3, 2.4e6, 5).empty(), "DRM at 2.4 Msps should not be warned about");
    CHECK(adviceForMode("dab").signalBwHz == 1.536e6 && adviceForMode("drm").signalBwHz == 10e3 && adviceForMode("hdr").signalBwHz == 400e3, "mode advice");
    printf(fails ? "\n%d FAILED\n" : "\nall DPD checks passed\n", fails);
    return fails ? 1 : 0;
}
