// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/sigreader/sigreader_measure.h"
#include "dect2/common/mathconst.h"
#include "dect2/dsp/fftutil.h"
#include "dect2/dsp/fir_dot.h"
#include "dect2/engine/sig_ident.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

namespace dect2::sigreader {
namespace {

constexpr double kPi = 3.14159265358979323846;

double quantile(std::vector<float> v, double q) {
    if (v.empty()) return 0;
    const size_t k = std::min(v.size() - 1, (size_t)(q * (double)(v.size() - 1)));
    std::nth_element(v.begin(), v.begin() + (long)k, v.end());
    return v[k];
}
size_t pow2At(size_t n) { size_t k = 1; while (k < n) k <<= 1; return k; }

// The signal at 0 Hz, filtered to its width, at rate fs; sample i belongs to the input's time (i * step + delay) seconds
struct Base {
    std::vector<cf32> y;
    double fs = 0, step = 0, delay = 0;
};

Base downconvert(const cf32* x, size_t n, double rate, double centreHz, double cut) {
    Base b;
    cut = std::min(cut, 0.45 * rate);
    const int D = std::max(1, (int)(rate / (8 * cut)));
    const int L = (int)std::min(16383.0, std::max(15.0, std::ceil(3.3 * rate / cut))) | 1;
    std::vector<float> h((size_t)L);
    double sum = 0;
    for (int k = 0; k < L; k++) {
        const double t = k - (L - 1) / 2.0, a = 2 * cut / rate;
        const double s = t == 0 ? a : std::sin(kPi * a * t) / (kPi * t);
        h[(size_t)k] = (float)(s * (0.54 - 0.46 * std::cos(2 * kPi * k / (L - 1))));
        sum += h[(size_t)k];
    }
    for (float& v : h) v = (float)(v / sum);
    const auto h2 = firDoubleTaps(h.data(), L);
    std::vector<cf32> m(n);
    const double w = -2 * kPi * centreHz / rate;
    const float sr = (float)std::cos(w), si = (float)std::sin(w);
    float rr = 1, ri = 0;
    for (size_t i = 0; i < n; i++) {
        m[i] = cf32(x[i].real() * rr - x[i].imag() * ri, x[i].real() * ri + x[i].imag() * rr);
        const float t = rr * sr - ri * si;
        ri = rr * si + ri * sr; rr = t;
        if ((i & 255) == 255) { const float g = 1.f / std::sqrt(rr * rr + ri * ri); rr *= g; ri *= g; }
    }
    if (n >= (size_t)L)
        for (size_t i = 0; i + (size_t)L <= n; i += (size_t)D) b.y.push_back(firDot(h2.data(), &m[i], L));
    b.fs = rate / D;
    b.step = D / rate;
    b.delay = (L - 1) / 2.0 / rate;
    return b;
}

// running mean over w samples, centred
std::vector<float> boxcar(const std::vector<float>& v, size_t w) {
    const size_t n = v.size();
    std::vector<double> pre(n + 1, 0.0);
    for (size_t i = 0; i < n; i++) pre[i + 1] = pre[i] + v[i];
    std::vector<float> out(n);
    for (size_t i = 0; i < n; i++) {
        const size_t a = i >= w / 2 ? i - w / 2 : 0, e = std::min(n, i + (w - w / 2));
        out[i] = (float)((pre[e] - pre[a]) / (double)(e - a));
    }
    return out;
}

// Where the signal is on: its runs [a, b), gaps shorter than `hole` closed. Empty gaps (one run over everything): a continuous signal.
struct Gate {
    std::vector<uint8_t> on;
    std::vector<std::pair<size_t, size_t>> runs;
};
Gate gate(const std::vector<float>& p, size_t smooth, size_t hole) {
    Gate g;
    const size_t n = p.size();
    g.on.assign(n, 1);
    g.runs = {{0, n}};
    const auto s = boxcar(p, std::max<size_t>(1, smooth));
    const double top = quantile(s, 0.97), bot = quantile(s, 0.03);
    if (!(bot < 0.25 * top)) return g;
    std::vector<float> hi, lo;
    for (float v : s) (v > 0.5 * (top + bot) ? hi : lo).push_back(v);
    const float thr = (float)(0.5 * (quantile(hi, 0.5) + quantile(lo, 0.5)));
    std::vector<std::pair<size_t, size_t>> runs;
    for (size_t i = 0; i < n;) {
        if (s[i] <= thr) { i++; continue; }
        size_t e = i;
        while (e < n && s[e] > thr) e++;
        if (!runs.empty() && i - runs.back().second < hole) runs.back().second = e;
        else runs.push_back({i, e});
        i = e;
    }
    runs.erase(std::remove_if(runs.begin(), runs.end(), [&](const std::pair<size_t, size_t>& r) { return r.second - r.first < smooth * 2; }), runs.end());
    if (runs.empty() || (runs.size() == 1 && runs[0].first < hole && n - runs[0].second < hole)) return g;
    g.runs = runs;
    std::fill(g.on.begin(), g.on.end(), 0);
    for (const auto& r : runs) std::fill(g.on.begin() + (long)r.first, g.on.begin() + (long)r.second, 1);
    return g;
}

// |sum z[i] e^-j 2 pi f i|^2, f in cycles per sample
double dtft(const std::vector<float>& z, double f) {
    const double sr = std::cos(-2 * kPi * f), si = std::sin(-2 * kPi * f);
    double rr = 1, ri = 0, ar = 0, ai = 0;
    for (float v : z) {
        ar += v * rr; ai += v * ri;
        const double t = rr * sr - ri * si;
        ri = rr * si + ri * sr; rr = t;
    }
    return ar * ar + ai * ai;
}

struct Line { double hz = 0, db = -100; };
// The strongest spectral line of z (taken only where on) between f0 and f1 Hz, its frequency refined far below a bin; db over the median there
Line findRate(std::vector<float> z, const std::vector<uint8_t>& on, double fs, double f0, double f1) {
    Line out;
    z.resize(std::min(z.size(), (size_t)1 << 18));
    double mean = 0; size_t cnt = 0;
    for (size_t i = 0; i < z.size(); i++) if (on[i]) { mean += z[i]; cnt++; }
    if (cnt < 64) return out;
    mean /= (double)cnt;
    for (size_t i = 0; i < z.size(); i++) z[i] = on[i] ? (float)(z[i] - mean) : 0.f;
    const size_t N = std::min((size_t)1 << 19, pow2At(z.size() * 2));
    std::vector<cf32> b(N, cf32(0, 0));
    for (size_t i = 0; i < std::min(N, z.size()); i++) b[i] = cf32(z[i], 0);
    Fft fft((int)N);
    fft.forward(b.data());
    const size_t k0 = std::max<size_t>(2, (size_t)(f0 / fs * (double)N)), k1 = std::min(N / 2 - 2, (size_t)std::ceil(f1 / fs * (double)N));
    if (k1 <= k0) return out;
    std::vector<float> P(k1 - k0 + 1);
    for (size_t k = k0; k <= k1; k++) P[k - k0] = std::norm(b[k]);
    const size_t best = (size_t)(std::max_element(P.begin(), P.end()) - P.begin()) + k0;
    // the floor is taken over a wide stretch, also when the search itself is narrow
    std::vector<float> around;
    for (size_t k = best / 2; k < std::min(N / 2, best * 2 + 64); k++) around.push_back(std::norm(b[k]));
    const double med = std::max(1e-30, quantile(around, 0.5));
    double lo = ((double)best - 1) / (double)N, hi = ((double)best + 1) / (double)N;
    for (int it = 0; it < 24; it++) {
        const double a = lo + (hi - lo) / 3, c = hi - (hi - lo) / 3;
        if (dtft(z, a) < dtft(z, c)) lo = a; else hi = c;
    }
    out.hz = 0.5 * (lo + hi) * fs;
    out.db = 10 * std::log10(std::max(1e-30, (double)std::norm(b[best])) / med);
    return out;
}

// The strongest line of v (complex, one value per symbol): |mean of v e^-j w k| at the best w over the count; hz in cycles per symbol
double coherence(const std::vector<cf32>& v, size_t count, double& cycles) {
    const size_t N = pow2At(std::max<size_t>(64, v.size() * 8));
    std::vector<cf32> b(N, cf32(0, 0));
    std::copy(v.begin(), v.end(), b.begin());
    Fft fft((int)N);
    fft.forward(b.data());
    size_t best = 0;
    for (size_t k = 1; k < N; k++) if (std::norm(b[k]) > std::norm(b[best])) best = k;
    cycles = (double)best / (double)N;
    if (cycles >= 0.5) cycles -= 1;
    return std::sqrt(std::norm(b[best])) / (double)std::max<size_t>(1, count);
}

double rrc(double t, double beta) {
    if (std::fabs(t) < 1e-9) return 1 - beta + 4 * beta / kPi;
    const double q = 1 - 16 * beta * beta * t * t;
    if (std::fabs(q) < 1e-9) return beta / std::sqrt(2.0) * ((1 + 2 / kPi) * std::sin(kPi / (4 * beta)) + (1 - 2 / kPi) * std::cos(kPi / (4 * beta)));
    return (std::sin(kPi * t * (1 - beta)) + 4 * beta * t * std::cos(kPi * t * (1 + beta))) / (kPi * t * q);
}

struct Psk { Family family = Family::Unknown; double coh = 0, offHz = 0; };
// Matched filter, the timing phase with the most energy, then how well the 2nd, 4th and 8th powers of the symbols' phases line up
Psk pskCheck(const Base& b, std::pair<size_t, size_t> run, double rs) {
    Psk r;
    const double sps = b.fs / rs;
    if (sps < 1.8 || (double)(run.second - run.first) < 48 * sps) return r;
    constexpr int R = 64, S = 5;
    std::vector<float> tab((size_t)(2 * S * R) + 2);
    for (size_t i = 0; i < tab.size(); i++) tab[i] = (float)rrc((double)i / R - S, 0.35);
    auto at = [&](double pos) {   // the filter's output at sample position pos
        const long a = std::max((long)run.first, (long)std::ceil(pos - S * sps)), e = std::min((long)run.second - 1, (long)std::floor(pos + S * sps));
        float re = 0, im = 0;
        for (long i = a; i <= e; i++) {
            const size_t j = (size_t)(((i - pos) / sps + S) * R + 0.5);
            re += tab[j] * b.y[(size_t)i].real(); im += tab[j] * b.y[(size_t)i].imag();
        }
        return cf32(re, im);
    };
    const size_t count = std::min<size_t>(4096, (size_t)((double)(run.second - run.first) / sps) - 2);
    const double from = (double)run.first + sps;
    double bestE = -1, phase = 0;
    for (int t = 0; t < 8; t++) {
        double e = 0;
        for (size_t k = 0; k < std::min<size_t>(count, 256); k++) e += std::norm(at(from + (k + t / 8.0) * sps));
        if (e > bestE) { bestE = e; phase = t / 8.0; }
    }
    std::vector<cf32> u(count);
    double m1 = 0, m2 = 0;
    for (size_t k = 0; k < count; k++) {
        const cf32 s = at(from + ((double)k + phase) * sps);
        const float a = math::mag(s);
        m1 += a; m2 += (double)a * a;
        u[k] = a > 0 ? s / a : cf32(0, 0);
    }
    m1 /= (double)count; m2 /= (double)count;
    if (std::sqrt(std::max(0.0, m2 - m1 * m1)) > 0.35 * m1) return r;   // amplitudes all over: not a phase-keyed signal
    std::vector<cf32> v = u;
    double c[4] = {}, f[4] = {};
    for (int j = 0; j < 4; j++) {   // powers 1, 2, 4, 8
        if (j) for (cf32& z : v) z = cf32(z.real() * z.real() - z.imag() * z.imag(), 2 * z.real() * z.imag());
        c[j] = coherence(v, count, f[j]);
    }
    int j = 0;
    if (c[0] > 0.6) return r;   // one phase for all: a carrier or AM
    if (c[1] > 0.6) { j = 1; r.family = Family::Bpsk; }
    else if (c[2] > 0.45) { j = 2; r.family = Family::Qpsk; }
    else if (c[3] > std::max(0.3, 5 / std::sqrt((double)count))) { j = 3; r.family = Family::Psk8; }
    else return r;
    r.coh = c[j];
    r.offHz = f[j] / (1 << j) * rs;
    return r;
}

struct Fsk { double q = 1, shiftHz = 0, midHz = 0; };   // q: scatter over the spacing of the levels
// The discriminator at the symbol instants must sit on k levels, each used, evenly spaced
Fsk fskCheck(const std::vector<float>& d, const Gate& g, double fs, double rs, int k) {
    Fsk out;
    const double sps = fs / rs;
    if (sps < 1.8) return out;
    const auto s = boxcar(d, std::max<size_t>(1, (size_t)(0.6 * sps)));
    for (int t = 0; t < 8; t++) {
        std::vector<float> v;
        for (const auto& r : g.runs)
            for (double p = (double)r.first + sps * (1 + t / 8.0); p < (double)r.second - sps && v.size() < 4096; p += sps) v.push_back(s[(size_t)(p + 0.5)]);
        if (v.size() < 48) return out;
        double c[4] = {}, err = 0;
        for (int j = 0; j < k; j++) c[j] = quantile(v, (j + 0.5) / k);
        size_t n[4] = {};
        for (int it = 0; it < 12; it++) {
            double sum[4] = {};
            std::fill(n, n + 4, (size_t)0);
            err = 0;
            for (float x : v) {
                int b = 0;
                for (int j = 1; j < k; j++) if (std::fabs(x - c[j]) < std::fabs(x - c[b])) b = j;
                sum[b] += x; n[b]++; err += (x - c[b]) * (x - c[b]);
            }
            for (int j = 0; j < k; j++) if (n[j]) c[j] = sum[j] / (double)n[j];
        }
        double gapMin = 1e30, gapMax = 0;
        bool used = true;
        for (int j = 0; j < k; j++) used = used && n[j] * (size_t)(3 * k) >= v.size();
        for (int j = 1; j < k; j++) { gapMin = std::min(gapMin, c[j] - c[j - 1]); gapMax = std::max(gapMax, c[j] - c[j - 1]); }
        if (!used || gapMin <= 0 || gapMax > 1.35 * gapMin) continue;
        const double shift = (c[k - 1] - c[0]) / (k - 1), q = std::sqrt(err / (double)v.size()) / shift;
        if (q < out.q) out = {q, shift, 0.5 * (c[k - 1] + c[0])};
    }
    return out;
}

std::string say(const char* fmt, double a, double b) {
    char s[128];
    std::snprintf(s, sizeof s, fmt, a, b);
    return s;
}

}  // namespace

const char* familyName(Family f) {
    static const char* const n[] = {"unknown", "2-FSK/GMSK", "4-FSK", "OOK", "BPSK", "QPSK", "8PSK"};
    return n[(int)f];
}

Measurement measureSignal(const cf32* x, size_t n, double rateHz, double centreHz, double widthHz) {
    Measurement m;
    m.why = "no signal above the noise";
    if (!x || n < 4096 || rateHz <= 0) { m.why = "too few samples"; return m; }
    n = std::min<size_t>(n, (size_t)4 << 20);
    sigid::Options o;
    o.verify = false;
    o.usePriors = false;
    const double reach = std::max(widthHz, 16 * rateHz / (double)n);
    o.loHz = std::max(-0.5 * rateHz, centreHz - reach);
    o.hiHz = std::min(0.5 * rateHz, centreHz + reach);
    const sigid::Features f = sigid::identify(x, n, rateHz, o).f;
    if (f.mod == sigid::ModNoise || f.obwHz <= 0) return m;
    m.carrierHz = f.centreHz;
    m.bandwidthHz = f.obwHz;
    m.snrDb = f.snrDb;
    m.why = "no keying found: an analog signal, a carrier, or a kind this does not read";
    const double coarse = f.symRate;
    const Base b = downconvert(x, n, rateHz, f.centreHz, std::max({(f.mod == sigid::ModFsk4 ? 0.52 : 0.65) * f.obwHz, 0.8 * coarse, 64 * rateHz / (double)n}));
    const size_t len = b.y.size();
    if (len < 256) return m;
    // a symbol in samples; before the rate is known, what the width suggests
    const double sps = b.fs / (coarse > 0 ? coarse : std::max(1.0, 0.7 * f.obwHz));
    std::vector<float> p(len), d(len, 0.f);
    for (size_t i = 0; i < len; i++) p[i] = std::norm(b.y[i]);
    for (size_t i = 1; i < len; i++) {
        const float re = b.y[i].real() * b.y[i - 1].real() + b.y[i].imag() * b.y[i - 1].imag();
        const float im = b.y[i].imag() * b.y[i - 1].real() - b.y[i].real() * b.y[i - 1].imag();
        d[i] = (float)(std::atan2(im, re) * b.fs / (2 * kPi));
    }
    const Gate g = gate(p, (size_t)(sps + 0.5), (size_t)(20 * sps));
    std::pair<size_t, size_t> longest = g.runs[0];
    for (const auto& r : g.runs) if (r.second - r.first > longest.second - longest.first) longest = r;
    // the bursts that begin and end inside the capture
    if (!(g.runs.size() == 1 && g.runs[0].first == 0 && g.runs[0].second == len)) {
        m.bursts = (int)g.runs.size();
        std::vector<float> lens, gaps;
        for (size_t i = 0; i < g.runs.size(); i++) {
            const auto& r = g.runs[i];
            if (r.first == 0 || r.second >= len) continue;
            const double start = (double)r.first * b.step + b.delay;
            if (lens.empty()) m.burstStartSec = start;
            lens.push_back((float)((double)(r.second - r.first) * b.step));
            if (i + 1 < g.runs.size()) gaps.push_back((float)((double)(g.runs[i + 1].first - r.first) * b.step));
        }
        m.burstLengthSec = quantile(lens, 0.5);
        const double md = quantile(gaps, 0.5);
        double sum = 0, periods = 0;
        for (float gap : gaps) {
            const double k = std::round(gap / md);
            if (k >= 1 && std::fabs(gap / md - k) < 0.1) { sum += gap; periods += k; }
        }
        if (periods >= 1) m.burstPeriodSec = sum / periods;
    }
    const size_t h = std::max<size_t>(1, (size_t)(sps / 8));
    auto change = [&](const std::vector<float>& v) {   // how fast v moves, squared: one bump per transition
        std::vector<float> z(len, 0.f);
        for (size_t i = h; i + h < len; i++) { const float q = v[i + h] - v[i - h]; z[i] = q * q; }
        return z;
    };
    auto rateOf = [&](const std::vector<float>& z) {
        if (coarse > 0) return findRate(z, g.on, b.fs, 0.97 * coarse, 1.03 * coarse);
        Line best = findRate(z, g.on, b.fs, 0.15 * f.obwHz, 1.6 * f.obwHz);
        for (int k = 3; k >= 2; k--) {   // a line at a multiple of the rate: take the rate when it stands out too
            const Line l = findRate(z, g.on, b.fs, 0.98 * best.hz / k, 1.02 * best.hz / k);
            if (l.db > best.db - 3) { best = l; break; }
        }
        return best;
    };
    const bool fsk = f.mod == sigid::ModFsk2 || f.mod == sigid::ModFsk4 || f.mod == sigid::ModGmsk;

    // on and off: two levels, one of them nothing, and the carrier's phase standing still while it is on
    if (f.mod != sigid::ModOfdm && f.mod != sigid::ModChirp) {
        const auto s = boxcar(p, std::max<size_t>(1, (size_t)(sps / 4)));
        const double top = quantile(s, 0.9);
        size_t off = 0, mid = 0;
        for (float v : s) { off += v < 0.2 * top; mid += v >= 0.2 * top && v < 0.55 * top; }
        const double offShare = (double)off / (double)len, midShare = (double)mid / (double)len;
        if (offShare > 0.25 && offShare < 0.75 && midShare < 0.2) {
            const size_t use = std::min(len, (size_t)1 << 18);
            std::vector<cf32> z(pow2At(use * 2), cf32(0, 0));
            double mag = 0;
            for (size_t i = 0; i < use; i++) if (s[i] > 0.55 * top) { z[i] = b.y[i]; mag += std::sqrt(p[i]); }
            Fft fft((int)z.size());
            fft.forward(z.data());
            size_t k = 0;
            for (size_t i = 1; i < z.size(); i++) if (std::norm(z[i]) > std::norm(z[k])) k = i;
            const double coh = mag > 0 ? std::sqrt(std::norm(z[k])) / mag : 0;
            if (coh > 0.7) {
                // an OOK's own gaps are no bursts: only the gate's long ones are
                const Line l = rateOf(change(s));
                if (l.db > 14) {
                    m.family = Family::Ook;
                    m.symbolRate = l.hz;
                    m.confidence = std::min(1.0, coh) * (1 - midShare);
                    double hz = (double)k / (double)z.size();
                    if (hz >= 0.5) hz -= 1;
                    m.carrierHz = f.centreHz + hz * b.fs;
                    m.why = say("keyed on and off, the carrier in phase (%.2f), off %.0f %% of the time", coh, 100 * offShare);
                    return m;
                }
            }
        }
    }
    // A shaped phase keying over and over (a repeating frame) has a lumpy spectrum that can pass for four frequencies. Its envelope moves with
    // the symbols and a frequency keying's does not: a strong line at the symbol rate and phases that line up settle it.
    if (fsk && f.envKurt > 1.08 && f.envKurt < 1.35) {
        const Line l = findRate(p, g.on, b.fs, 0.15 * f.obwHz, 1.6 * f.obwHz);
        if (l.db > 30) {
            const Psk c = pskCheck(b, longest, l.hz);
            if (c.family != Family::Unknown && c.coh > 0.75) {
                m.family = c.family;
                m.symbolRate = l.hz;
                m.carrierHz = f.centreHz + c.offHz;
                m.confidence = std::min(1.0, c.coh);
                m.why = say("the symbols fall on %.0f phases (%.2f in line)", c.family == Family::Bpsk ? 2 : c.family == Family::Qpsk ? 4 : 8, c.coh);
                return m;
            }
        }
    }
    if (fsk && f.envKurt < 1.35) {
        const auto sm = boxcar(d, std::max<size_t>(1, (size_t)(sps / 4)));
        const Line l = rateOf(change(sm));
        if (l.db > 12) {
            const int first = f.fskLevels == 4 ? 4 : 2;
            for (int k : {first, 6 - first}) {
                const Fsk c = fskCheck(d, g, b.fs, l.hz, k);
                // close levels scatter more; four of them with a clear symbol clock are still no chance
                if (!(c.q < (k == 4 && l.db > 18 ? 0.27 : 0.22))) continue;
                m.family = k == 4 ? Family::Fsk4 : Family::Fsk2;
                m.symbolRate = l.hz;
                m.shiftHz = c.shiftHz;
                m.carrierHz = f.centreHz + c.midHz;
                m.confidence = std::max(0.0, std::min(1.0, 1 - 2.5 * c.q));
                m.why = say("frequency on %.0f levels, scatter %.2f of their spacing", k, c.q);
                return m;
            }
        }
        return m;
    }
    if (f.mod == sigid::ModBpsk || f.mod == sigid::ModQpsk || f.mod == sigid::ModPi4Dqpsk || f.mod == sigid::ModPsk8 || f.mod == sigid::ModQam || f.mod == sigid::ModFm || f.mod == sigid::ModUnknown) {
        const Line l = rateOf(p);
        if (l.db > 14) {
            const Psk c = pskCheck(b, longest, l.hz);
            if (c.family != Family::Unknown) {
                m.family = c.family;
                m.symbolRate = l.hz;
                m.carrierHz = f.centreHz + c.offHz;
                m.confidence = std::min(1.0, c.coh);
                m.why = say("the symbols fall on %.0f phases (%.2f in line)", c.family == Family::Bpsk ? 2 : c.family == Family::Qpsk ? 4 : 8, c.coh);
            }
        }
    }
    return m;
}

}  // namespace dect2::sigreader
