// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/sigreader/sigreader_demod.h"
#include "dect2/common/mathconst.h"
#include "dect2/dsp/fast_phase.h"
#include "dect2/dsp/fftutil.h"
#include "dect2/dsp/fir_dot.h"
#include "dect2/dsp/rrc.h"
#include "dect2/dsp/spin.h"
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace dect2::sigreader {
namespace {

constexpr double kPi = math::kPi;

float quantile(std::vector<float> v, double q) {
    if (v.empty()) return 0;
    const size_t k = std::min(v.size() - 1, (size_t)(q * (double)(v.size() - 1)));
    std::nth_element(v.begin(), v.begin() + (long)k, v.end());
    return v[k];
}
size_t pow2At(size_t n) { size_t k = 1; while (k < n) k <<= 1; return k; }
cf32 mul(cf32 a, cf32 b) { return cf32(a.real() * b.real() - a.imag() * b.imag(), a.real() * b.imag() + a.imag() * b.real()); }
cf32 polar1(double a) { return cf32((float)std::cos(a), (float)std::sin(a)); }

// y[i] = sum of h[k] x[i D + k - L/2], x zero outside; h of odd length L, the same both ways
std::vector<cf32> fir(const cf32* x, size_t n, const std::vector<float>& h, int D) {
    const int L = (int)h.size(), half = L / 2;
    std::vector<cf32> pad(n + (size_t)L, cf32(0, 0)), y((n + (size_t)D - 1) / (size_t)D);
    std::copy(x, x + n, pad.begin() + half);
    const auto h2 = firDoubleTaps(h.data(), L);
    for (size_t i = 0; i < y.size(); i++) y[i] = firDot(h2.data(), &pad[i * (size_t)D], L);
    return y;
}

std::vector<float> lowpass(double cut) {   // cut in cycles per sample
    const int L = (int)std::min(16383.0, std::max(15.0, std::ceil(3.3 / cut))) | 1;
    std::vector<float> h((size_t)L);
    double sum = 0;
    for (int k = 0; k < L; k++) {
        const double t = k - L / 2, a = 2 * cut;
        const double s = t == 0 ? a : std::sin(kPi * a * t) / (kPi * t);
        h[(size_t)k] = (float)(s * (0.54 - 0.46 * std::cos(2 * kPi * k / (L - 1))));
        sum += h[(size_t)k];
    }
    for (float& v : h) v = (float)(v / sum);
    return h;
}

std::vector<float> boxcar(const std::vector<float>& v, size_t w) {   // centred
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

// four points around pos, a cubic through them
template <class T> T interp(const std::vector<T>& v, double pos) {
    const long i = (long)std::floor(pos);
    const float m = (float)(pos - (double)i);
    auto at = [&](long j) { return v[(size_t)std::max(0L, std::min((long)v.size() - 1, j))]; };
    const float c0 = -m * (m - 1) * (m - 2) / 6, c1 = (m + 1) * (m - 1) * (m - 2) / 2, c2 = -(m + 1) * m * (m - 2) / 2, c3 = (m + 1) * m * (m - 1) / 6;
    return at(i - 1) * c0 + at(i) * c1 + at(i + 1) * c2 + at(i + 2) * c3;
}

// Where the signal is on: runs [a, b) of the smoothed power, holes shorter than `hole` closed. One run over everything unless the power has two
// levels with little in between: a fade passes through all of them and is no gap.
std::vector<std::pair<size_t, size_t>> runsOf(const std::vector<float>& p, size_t smooth, size_t hole, size_t least) {
    const size_t n = p.size();
    const auto s = boxcar(p, std::max<size_t>(1, smooth));
    const double top = quantile(s, 0.95), bot = quantile(s, 0.02);
    if (!(bot < 0.4 * top)) return {{0, n}};
    // The quiet level is the middle of the quiet samples, not the lowest of them: noise smoothed over a few symbols spreads far above its
    // least values, and a long gap would pass for a fade.
    std::vector<float> low;
    for (float v : s) if (v < 0.25 * top) low.push_back(v);
    const double quiet = quantile(std::move(low), 0.5), edge = std::max({2.2 * bot, 2.0 * quiet, 0.06 * top});
    size_t between = 0;
    for (float v : s) between += v > edge && v < 0.5 * top;
    if ((double)between > 0.12 * (double)n) return {{0, n}};
    // above what noise alone reaches, or blips in a long gap chain up into a burst of their own
    const float thr = (float)std::min(0.3 * top, std::max(std::sqrt(std::max(bot, 1e-3 * top) * top), 3.0 * quiet));
    std::vector<std::pair<size_t, size_t>> runs, out;
    for (size_t i = 0; i < n;) {
        if (s[i] <= thr) { i++; continue; }
        size_t e = i;
        while (e < n && s[e] > thr) e++;
        if (e - i >= smooth / 2) {
            if (!runs.empty() && i - runs.back().second < hole) runs.back().second = e;
            else runs.push_back({i, e});
        }
        i = e;
    }
    for (const auto& r : runs) {
        double sum = 0;
        for (size_t i = r.first; i < r.second; i++) sum += s[i];
        // a signal stands well clear of the noise; blips barely above it are not one, however many chain up
        if (r.second - r.first >= least && sum > (double)(r.second - r.first) * std::min(4.0 * quiet, 0.4 * top)) out.push_back(r);
    }
    return out;
}

// The symbol clock. f has one bump a symbol (at the bump's place: (k + a) symbols from the start, a drifting by b every 64 symbols); a and b are
// fitted to all blocks of 64 symbols at once, so a gap or a fade does not lose the count.
constexpr int kBlock = 64;
struct Clock {
    double a = 0, b = 0, sps = 1;
    double at(long k) const { return ((double)k + a - 0.5 * b) * sps / (1 - b / kBlock); }
};
Clock clockOf(const std::vector<float>& f, double sps) {
    Clock c;
    c.sps = sps;
    const size_t blocks = std::max<size_t>(1, (size_t)((double)f.size() / (kBlock * sps)));
    std::vector<double> re(blocks, 0.0), im(blocks, 0.0);
    const double w = -2 * kPi / sps;
    for (size_t i = 0; i < blocks; i++) {
        const size_t a = (size_t)((double)i * kBlock * sps), e = i + 1 == blocks ? f.size() : (size_t)((double)(i + 1) * kBlock * sps);
        double mean = 0;
        for (size_t n = a; n < e; n++) mean += f[n];
        mean /= (double)std::max<size_t>(1, e - a);
        const double sr = std::cos(w), si = std::sin(w);
        double rr = std::cos(w * (double)a), ri = std::sin(w * (double)a);
        for (size_t n = a; n < e; n++) {
            re[i] += (f[n] - mean) * rr; im[i] += (f[n] - mean) * ri;
            const double t = rr * sr - ri * si;
            ri = rr * si + ri * sr; rr = t;
        }
    }
    auto sum = [&](double b, double& sr, double& si) {
        sr = si = 0;
        for (size_t i = 0; i < blocks; i++) {
            const double cr = std::cos(2 * kPi * b * (double)i), ci = std::sin(2 * kPi * b * (double)i);
            sr += re[i] * cr - im[i] * ci; si += re[i] * ci + im[i] * cr;
        }
        return sr * sr + si * si;
    };
    double sr = 0, si = 0;
    if (blocks > 1) {
        const double step = 0.25 / (double)blocks;
        double best = -1;
        for (double b = -0.25; b <= 0.25; b += step) { const double e = sum(b, sr, si); if (e > best) { best = e; c.b = b; } }
        const double l = sum(c.b - step, sr, si), h = sum(c.b + step, sr, si), d = l - 2 * best + h;
        if (d < 0) c.b += 0.5 * step * (l - h) / d;
    }
    sum(c.b, sr, si);
    c.a = -std::atan2(si, sr) / (2 * kPi);
    return c;
}
// the symbols' middles, `off` symbols after the bumps, inside [0, len)
std::vector<double> places(const Clock& c, size_t len, double off) {
    std::vector<double> out;
    for (long k = -3;; k++) {
        const double p = c.at(k) + off * c.sps;
        if (p > (double)len - 0.3 * c.sps) break;
        if (p >= 0.3 * c.sps) out.push_back(p);
    }
    return out;
}

// one bump at every change of v
std::vector<float> changes(const std::vector<float>& v, double sps) {
    const size_t h = std::max<size_t>(1, (size_t)(sps / 8));
    std::vector<float> z(v.size(), 0.f);
    for (size_t i = h; i + h < v.size(); i++) { const float q = v[i + h] - v[i - h]; z[i] = q * q; }
    return z;
}

// ---- symbols to bits ----

struct Map { const char* name; bool change; uint8_t label[8]; };   // label of point i; change: the point is the turn from the symbol before
const Map kBpskMaps[] = {{"absolute", false, {1, 0}}, {"differential", true, {0, 1}}};
const Map kQpskMaps[] = {{"Gray, I first", false, {3, 1, 0, 2}}, {"Gray, Q first", false, {3, 2, 0, 1}}, {"Gray, turned 90", false, {1, 0, 2, 3}},
    {"Gray, turned 90, Q first", false, {2, 0, 1, 3}}, {"differential Gray", true, {0, 1, 3, 2}}, {"differential Gray, other way", true, {0, 2, 3, 1}},
    {"differential binary", true, {0, 1, 2, 3}}, {"differential binary, other way", true, {0, 3, 2, 1}}};
const Map kPsk8Maps[] = {{"Gray", false, {0, 1, 3, 2, 6, 7, 5, 4}}, {"Gray, turned 45", false, {1, 3, 2, 6, 7, 5, 4, 0}},
    {"Gray, turned 90", false, {3, 2, 6, 7, 5, 4, 0, 1}}, {"Gray, turned 135", false, {2, 6, 7, 5, 4, 0, 1, 3}}, {"Gray, turned 180", false, {6, 7, 5, 4, 0, 1, 3, 2}},
    {"Gray, turned 225", false, {7, 5, 4, 0, 1, 3, 2, 6}}, {"Gray, turned 270", false, {5, 4, 0, 1, 3, 2, 6, 7}}, {"Gray, turned 315", false, {4, 0, 1, 3, 2, 6, 7, 5}},
    {"differential Gray", true, {0, 1, 3, 2, 6, 7, 5, 4}}, {"differential Gray, other way", true, {0, 4, 5, 7, 6, 2, 3, 1}}};
const Map kFsk2Maps[] = {{"direct", false, {0, 1}}};
const Map kOokMaps[] = {{"direct", false, {0, 1}}};
const Map kFsk4Maps[] = {{"binary", false, {0, 1, 2, 3}}, {"Gray", false, {0, 1, 3, 2}}, {"Gray, levels reversed", false, {2, 3, 1, 0}}};

// the ideal points, upright; the change from symbol to symbol has a point at 0 degrees
std::vector<cf32> points(Family f, bool change) {
    switch (f) {
    case Family::Fsk2: return {{-1, 0}, {1, 0}};
    case Family::Fsk4: return {{-3, 0}, {-1, 0}, {1, 0}, {3, 0}};
    case Family::Ook: return {{0, 0}, {1, 0}};
    default: {
        const int M = f == Family::Bpsk ? 2 : f == Family::Qpsk ? 4 : 8;
        std::vector<cf32> p((size_t)M);
        for (int i = 0; i < M; i++) p[(size_t)i] = polar1(2 * kPi * i / M + (M == 4 && !change ? kPi / 4 : 0));
        return p;
    }
    }
}
float dist2(cf32 a, cf32 b) { const float x = a.real() - b.real(), y = a.imag() - b.imag(); return x * x + y * y; }

void slice(Family f, Burst& b) {
    const std::vector<cf32> abs = points(f, false), turn = points(f, true);
    const int nb = abs.size() == 2 ? 1 : abs.size() == 4 ? 2 : 3;
    const Map* maps = kFsk2Maps;
    size_t count = 1;
    switch (f) {
    case Family::Bpsk: maps = kBpskMaps; count = std::size(kBpskMaps); break;
    case Family::Qpsk: maps = kQpskMaps; count = std::size(kQpskMaps); break;
    case Family::Psk8: maps = kPsk8Maps; count = std::size(kPsk8Maps); break;
    case Family::Fsk4: maps = kFsk4Maps; count = std::size(kFsk4Maps); break;
    case Family::Ook: maps = kOokMaps; break;
    default: break;
    }
    double err = 0, ref = 0;
    for (const cf32& z : b.symbols) {
        float best = 1e30f;
        for (const cf32& p : abs) best = std::min(best, dist2(z, p));
        err += best;
    }
    for (const cf32& p : abs) ref += std::norm(p) / (double)abs.size();
    b.evm = std::sqrt(err / (double)std::max<size_t>(1, b.symbols.size()) / ref);
    for (size_t k = 0; k < count; k++) {
        const Map& m = maps[k];
        const auto& pts = m.change ? turn : abs;
        const float d2 = dist2(pts[0], pts[1]);
        Stream s;
        s.name = m.name;
        for (size_t i = m.change ? 1 : 0; i < b.symbols.size(); i++) {
            cf32 z = b.symbols[i];
            if (m.change) {
                z = mul(z, std::conj(b.symbols[i - 1]));
                const float a = math::mag(z);
                if (a > 0) z /= a;
            }
            float d[8];
            for (size_t j = 0; j < pts.size(); j++) d[j] = dist2(z, pts[j]);
            for (int bit = 0; bit < nb; bit++) {
                float zero = 1e30f, one = 1e30f;
                for (size_t j = 0; j < pts.size(); j++) {
                    float& side = (m.label[j] >> (nb - 1 - bit)) & 1 ? one : zero;
                    side = std::min(side, d[j]);
                }
                const float soft = (zero - one) / d2;
                s.soft.push_back(soft);
                s.bits.push_back(soft > 0);
            }
        }
        b.streams.push_back(std::move(s));
    }
}

// ---- the families ----

struct Seg {
    std::vector<cf32> y;   // one burst, about mixed to 0 Hz
    double fs = 0, rs = 0; // sample and symbol rate
};
struct Out {
    std::vector<double> at;   // samples of the segment
    std::vector<cf32> sym;
    double offsetHz = 0, rateHz = 0, score = 1e30;
};

// the middle between the two half-power edges of the spectrum
double spectrumMiddle(const Seg& g) {
    const int N = (int)std::min<size_t>(1024, pow2At(g.y.size() / 2 + 1));
    if (N < 64) return 0;
    Fft fft(N);
    std::vector<cf32> b((size_t)N);
    std::vector<float> P((size_t)N, 0.f);
    for (size_t at = 0; at + (size_t)N <= g.y.size(); at += (size_t)N / 2) {
        for (int i = 0; i < N; i++) b[(size_t)i] = g.y[at + (size_t)i] * (float)(0.5 - 0.5 * std::cos(2 * kPi * (i + 0.5) / N));
        fft.forward(b.data());
        for (int i = 0; i < N; i++) P[(size_t)((i + N / 2) % N)] += std::norm(b[(size_t)i]);
    }
    const auto s = boxcar(P, std::max<size_t>(1, (size_t)(0.08 * g.rs / g.fs * N) | 1));
    const float half = 0.5f * quantile(s, 0.95);
    int lo = 0, hi = N - 1;
    while (lo < N - 1 && s[(size_t)lo] < half) lo++;
    while (hi > lo && s[(size_t)hi] < half) hi--;
    auto edge = [&](int i, int out) {   // between the bins on both sides of the level
        const int j = i + out;
        if (j < 0 || j >= N || s[(size_t)i] <= s[(size_t)j]) return (double)i;
        return i + out * (double)(s[(size_t)i] - half) / (double)(s[(size_t)i] - s[(size_t)j]);
    };
    return (0.5 * (edge(lo, -1) + edge(hi, 1)) - N / 2) / N * g.fs;
}

Out psk(const Seg& g, double offsetHz, int M) {
    Out o;
    const double sps = g.fs / g.rs;
    std::vector<cf32> x = g.y;
    dsp::spin(x.data(), x.data(), x.size(), 0, -2 * kPi * offsetHz / g.fs);
    const int half = (int)std::ceil(5 * sps);
    std::vector<float> h((size_t)(2 * half + 1));
    double e = 0;
    for (int k = -half; k <= half; k++) {
        const double v = dsp::rrc(k / sps, 0.35) * (0.54 + 0.46 * std::cos(kPi * k / (half + 1)));
        h[(size_t)(k + half)] = (float)v;
        e += v;
    }
    for (float& v : h) v = (float)(v / e);
    const auto y = fir(x.data(), x.size(), h, 1);
    std::vector<float> p(y.size());
    for (size_t i = 0; i < y.size(); i++) p[i] = std::norm(y[i]);
    const Clock c = clockOf(p, sps);
    o.at = places(c, y.size(), 0);
    const size_t n = o.at.size();
    if (n < 8) return o;
    o.sym.resize(n);
    for (size_t i = 0; i < n; i++) o.sym[i] = interp(y, o.at[i]);

    // what is left of the carrier: the line of the symbols raised to the power that wipes the data off
    std::vector<cf32> v(n);
    for (size_t i = 0; i < n; i++) {
        const float a = math::mag(o.sym[i]);
        cf32 u = a > 0 ? o.sym[i] / a : cf32(0, 0);
        for (int j = 1; j < M; j *= 2) u = mul(u, u);
        v[i] = u * a;
    }
    const size_t N = pow2At(std::max<size_t>(256, n * 4));
    std::vector<cf32> spec(N, cf32(0, 0));
    std::copy(v.begin(), v.end(), spec.begin());
    Fft fft((int)N);
    fft.forward(spec.data());
    size_t best = 0;
    for (size_t k = 1; k < N; k++) if (std::norm(spec[k]) > std::norm(spec[best])) best = k;
    const double l = math::mag(spec[(best + N - 1) % N]), m0 = math::mag(spec[best]), r = math::mag(spec[(best + 1) % N]), d = l - 2 * m0 + r;
    double turns = ((double)best + (d < 0 ? 0.5 * (l - r) / d : 0)) / (double)N;   // per symbol, of the raised signal
    if (turns >= 0.5) turns -= 1;
    for (size_t i = 0; i < n; i++) v[i] = mul(v[i], polar1(-2 * kPi * turns * (double)i));

    // the phase, over 48 symbols around each, followed without jumps between the M ambiguous places
    std::vector<float> re(n), im(n), pw(n);
    for (size_t i = 0; i < n; i++) { re[i] = v[i].real(); im[i] = v[i].imag(); pw[i] = std::norm(o.sym[i]); }
    re = boxcar(re, 49); im = boxcar(im, 49);
    const auto level = boxcar(pw, 49);
    const float floor = 0.05f * quantile(level, 0.9);
    const float weak = 0.12f * quantile(level, 0.5);
    const double ref = M == 4 ? kPi : 0;   // QPSK points sit at 45 degrees: their fourth power points backwards
    double last = 0, mis = 0;
    for (size_t i = 0; i < n; i++) {
        double th = (std::atan2(im[i], re[i]) - ref) / M;
        if (i) th += std::round((last - th) * M / (2 * kPi)) * 2 * kPi / M;
        if (i && level[i] < weak) th = last;   // nothing to follow in a dropout
        last = th;
        const float a = std::sqrt(std::max(level[i], floor));
        o.sym[i] = mul(o.sym[i], polar1(-th - 2 * kPi * turns * (double)i / M)) / (a > 0 ? a : 1.f);
    }
    for (size_t i = 0; i < n; i++) {   // how far the symbols sit from their M places
        cf32 u = o.sym[i];
        const float a = math::mag(u);
        if (a > 0) u /= a;
        for (int j = 1; j < M; j *= 2) u = mul(u, u);
        mis += 1 - (M == 4 ? -u.real() : u.real());
    }
    o.score = mis / (double)n;
    o.offsetHz = offsetHz + turns / M * g.rs;
    o.rateHz = g.rs * (1 - c.b / kBlock);
    return o;
}

// the frequency in Hz at each sample
std::vector<float> discriminate(const std::vector<cf32>& y, double fs, double limit) {
    const size_t n = y.size();
    std::vector<float> d(n + 1, 0.f);
    for (size_t i = 1; i < n; i++) {
        const cf32 z = mul(y[i], std::conj(y[i - 1]));
        d[i] = fastAtan2(z.imag(), z.real()) * (float)(fs / (2 * kPi));
    }
    d[0] = d.size() > 2 ? d[1] : 0;
    std::vector<float> out(n);
    const float l = (float)limit;
    for (size_t i = 0; i < n; i++) out[i] = std::max(-l, std::min(l, 0.5f * (d[i] + d[std::min(i + 1, n - 1)])));
    return out;
}

Out fsk(const Seg& g, int M, double shiftHz) {
    Out o;
    const double sps = g.fs / g.rs, dev = 0.5 * (M - 1) * shiftHz;
    // the middle of the two outer frequencies, then the signal again through a filter as narrow as it allows
    auto rough = boxcar(discriminate(g.y, g.fs, 0.45 * g.fs), std::max<size_t>(1, (size_t)(0.7 * sps)));
    const double mid = 0.5 * (quantile(rough, 0.04) + quantile(rough, 0.96));
    std::vector<cf32> x = g.y;
    dsp::spin(x.data(), x.data(), x.size(), 0, -2 * kPi * mid / g.fs);
    const double cut = std::max(0.75 * g.rs, dev + 0.4 * g.rs);
    const std::vector<cf32> wide = x;
    x = fir(x.data(), x.size(), lowpass(std::min(0.45, cut / g.fs)), 1);
    const auto f = boxcar(discriminate(x, g.fs, dev + g.rs), std::max<size_t>(1, (size_t)(0.7 * sps + 0.5)));
    const Clock c = clockOf(changes(f, sps), sps);
    o.at = places(c, f.size(), 0.5);
    const size_t n = o.at.size();
    if (n < 8) return o;
    std::vector<float> v(n);
    for (size_t i = 0; i < n; i++) v[i] = interp(f, o.at[i]);
    // the levels: started from the shift measured, settled on the symbols
    double lv[4] = {};
    const double centre = 0.5 * (quantile(v, 0.04) + quantile(v, 0.96));
    for (int j = 0; j < M; j++) lv[j] = centre + (j - 0.5 * (M - 1)) * shiftHz;
    for (int it = 0; it < 8; it++) {
        double sum[4] = {};
        size_t cnt[4] = {};
        for (float s : v) {
            int b = 0;
            for (int j = 1; j < M; j++) if (std::fabs(s - lv[j]) < std::fabs(s - lv[b])) b = j;
            sum[b] += s; cnt[b]++;
        }
        for (int j = 0; j < M; j++) if (cnt[j]) lv[j] = sum[j] / (double)cnt[j];
    }
    const double middle = 0.5 * (lv[0] + lv[M - 1]), step = std::max(1e-9, (lv[M - 1] - lv[0]) / (M - 1));
    o.sym.resize(n);
    for (size_t i = 0; i < n; i++) o.sym[i] = cf32((float)(2 * (v[i] - middle) / step), 0);
    // Tones most of a symbol rate apart or more can be told apart by adding each up over the symbol, which the noise disturbs least. The
    // value is put between the two strongest, by how close they come.
    if (step > 0.7 * g.rs)
        for (size_t i = 0; i < n; i++) {
            const long from = std::max(0L, (long)std::ceil(o.at[i] - 0.5 * sps)), to = std::min((long)wide.size(), (long)std::ceil(o.at[i] + 0.5 * sps));
            float mag[4] = {};
            for (int j = 0; j < M; j++) {
                const double w = -2 * kPi * (middle + (j - 0.5 * (M - 1)) * step) / g.fs;
                const cf32 turn = polar1(w);
                cf32 rot(1, 0), sum(0, 0);
                for (long k = from; k < to; k++) { sum += mul(wide[(size_t)k], rot); rot = mul(rot, turn); }
                mag[j] = math::mag(sum);
            }
            int a = 0, b = 1;
            if (mag[1] > mag[0]) std::swap(a, b);
            for (int j = 2; j < M; j++) {
                if (mag[j] > mag[a]) { b = a; a = j; }
                else if (mag[j] > mag[b]) b = j;
            }
            const float r = mag[a] > 0 ? mag[b] / mag[a] : 0;
            o.sym[i] = cf32((float)(2 * a - (M - 1)) + (b > a ? r * r : -r * r), 0);
        }
    o.offsetHz = mid + middle;
    o.rateHz = g.rs * (1 - c.b / kBlock);
    return o;
}

Out ook(const Seg& g) {
    Out o;
    const double sps = g.fs / g.rs;
    // the carrier's line, so that a symbol can be added up in phase
    const size_t use = std::min(g.y.size(), (size_t)1 << 17), N = pow2At(use * 4);
    std::vector<cf32> spec(N, cf32(0, 0));
    std::copy(g.y.begin(), g.y.begin() + (long)use, spec.begin());
    Fft fft((int)N);
    fft.forward(spec.data());
    size_t best = 0;
    for (size_t k = 1; k < N; k++) if (std::norm(spec[k]) > std::norm(spec[best])) best = k;
    double hz = (double)best / (double)N;
    if (hz >= 0.5) hz -= 1;
    std::vector<cf32> x = g.y;
    dsp::spin(x.data(), x.data(), x.size(), 0, -2 * kPi * hz);
    const int w = std::max(1, (int)(sps + 0.5)) | 1;
    x = fir(x.data(), x.size(), std::vector<float>((size_t)w, 1.f / (float)w), 1);
    std::vector<float> a(x.size());
    for (size_t i = 0; i < x.size(); i++) a[i] = math::mag(x[i]);
    const Clock c = clockOf(changes(a, sps), sps);
    o.at = places(c, a.size(), 0.5);
    const size_t n = o.at.size();
    if (n < 8) return o;
    std::vector<float> v(n);
    for (size_t i = 0; i < n; i++) v[i] = interp(a, o.at[i]);
    const float all = quantile(v, 0.9);
    o.sym.resize(n);
    float level = all;
    for (size_t i = 0; i < n; i++) {
        if (i % 8 == 0) {   // the level of "on" around here, so that a fade takes the threshold with it
            const size_t from = i >= 32 ? i - 32 : 0, to = std::min(n, i + 40);
            level = std::max(0.2f * all, quantile(std::vector<float>(v.begin() + (long)from, v.begin() + (long)to), 0.85));
        }
        o.sym[i] = cf32(level > 0 ? v[i] / level : 0, 0);
    }
    o.offsetHz = hz * g.fs;
    o.rateHz = g.rs * (1 - c.b / kBlock);
    return o;
}

}  // namespace

void sliceSymbols(Family f, Burst& b) { b.streams.clear(); slice(f, b); }

Demodulated demodulate(const cf32* x, size_t n, double rateHz, const Measurement& m) {
    Demodulated out;
    const double rs = m.symbolRate;
    if (!x || n < 64 || rateHz <= 0 || m.family == Family::Unknown || !(rs > 0) || rateHz < 2 * rs) return out;
    n = std::min<size_t>(n, (size_t)4 << 20);
    const bool isFsk = m.family == Family::Fsk2 || m.family == Family::Fsk4;
    const int levels = m.family == Family::Fsk4 ? 4 : 2;
    const double shift = m.shiftHz > 0 ? m.shiftHz : rs;
    // room for a carrier a quarter of the symbol rate off
    const double cut = std::min(0.45 * rateHz, isFsk ? 0.5 * (levels - 1) * shift + 1.2 * rs : 1.15 * rs);
    const int D = std::max(1, (int)(rateHz / std::max(8 * rs, 3 * cut)));
    std::vector<cf32> base(n);
    dsp::spin(x, base.data(), n, 0, -2 * kPi * m.carrierHz / rateHz);
    base = fir(base.data(), n, lowpass(cut / rateHz), D);
    const double fs = rateHz / D, sps = fs / rs;

    std::vector<float> p(base.size());
    for (size_t i = 0; i < base.size(); i++) p[i] = std::norm(base[i]);
    const bool keyed = m.family == Family::Ook;
    // on-off keying is silent half the time: only a long silence ends its burst
    const auto runs = runsOf(p, (size_t)(keyed ? sps : 2 * sps), (size_t)((keyed ? 24 : 16) * sps), (size_t)(8 * sps));

    for (const auto& r : runs) {
        Seg g;
        g.y.assign(base.begin() + (long)r.first, base.begin() + (long)r.second);
        g.fs = fs; g.rs = rs;
        Out o;
        if (isFsk) o = fsk(g, levels, shift);
        else if (keyed) o = ook(g);
        else {
            const int M = m.family == Family::Bpsk ? 2 : m.family == Family::Qpsk ? 4 : 8;
            const double mid = spectrumMiddle(g);
            // the symbols alone cannot tell offsets a symbol rate / M apart: the matched filter can
            o = psk(g, mid, M);
            if (M > 2)
                for (int side : {-1, 1}) {
                    Out t = psk(g, o.offsetHz + side * rs / M, M);
                    if (t.score < 0.8 * o.score) o = std::move(t);
                }
        }
        if (o.sym.size() < 8) continue;
        Burst b;
        b.symbols = std::move(o.sym);
        b.time.reserve(o.at.size());
        for (double at : o.at) b.time.push_back(((double)r.first + at) * D / rateHz);
        b.symbolRate = o.rateHz;
        b.carrierHz = m.carrierHz + o.offsetHz;
        slice(m.family, b);
        out.bursts.push_back(std::move(b));
    }
    return out;
}

}  // namespace dect2::sigreader
