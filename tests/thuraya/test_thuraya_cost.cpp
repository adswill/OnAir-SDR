// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Thuraya (GMR-1) monitor: the fast kernels (unique word and alert burst scores, the burst demodulator, the Viterbi decoders) against plain
// code written here, on bursts, noise, the ends of the recording and extreme levels; and the receiver's processor time.
//
// The processor time is a ratio, never seconds: the receiver against a yardstick (spectra and one resampler) over the same samples in the same run,
// in turns, the sum of all turns (Windows counts in steps of 15.6 ms).
#include "dect2/common/stable_random.h"
#include "dect2/dsp/dsp_compat.h"
#include "dect2/dsp/exact_resampler.h"
#include "dect2/thuraya/gmr1_l1.h"
#include "dect2/thuraya/gmr1_phy.h"
#include "dect2/thuraya/thuraya_gen.h"
#include "dect2/thuraya/thuraya_rx.h"
#include "dect2/thuraya/thuraya_tel.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <random>
#include <string>
#include <vector>
using namespace dect2;
using namespace dect2::gmr1;
#include "../common/cpu_time.h"
#include "../common/test_util.h"

using cd = std::complex<double>;
static constexpr double kPi = 3.14159265358979323846;
static constexpr int kTypes = (int)BurstType::Count;

// ---- plain code ----
static cd sampleAt(const std::vector<cf>& x, double pos) {
    if (pos < 0 || pos >= (double)x.size() - 1) return 0;
    const size_t i = (size_t)pos;
    const double f = pos - (double)i;
    return cd(x[i]) * (1 - f) + cd(x[i + 1]) * f;
}

// the unique word at one place: every run of neighbouring symbols correlated on its own, the sum over what a perfect match gives
static double plainUw(const std::vector<cf>& x, double start, BurstType t) {
    const BurstFormat& f = burstFormat(t);
    double num = 0, den = 0;
    for (size_t q = 0; q < f.uwSyms.size();) {
        cd run = 0;
        size_t e = q;
        do {
            const cd y = sampleAt(x, start + (double)f.uwSyms[e] * kSps);
            run += y * std::conj(cd(f.uwRef[e]));
            den += std::norm(y);
            e++;
        } while (e < f.uwSyms.size() && f.uwSyms[e] == f.uwSyms[e - 1] + 1);
        num += std::abs(run);
        q = e;
    }
    return den > 0 ? num / std::sqrt(den * (double)f.uwSyms.size()) : 0;
}

// the 16 alert sequences, read back from the bursts the transmit side makes: 18 values, each a sixth of a turn or a multiple
static const std::vector<std::vector<cd>>& alertValues() {
    static const auto all = [] {
        std::vector<std::vector<cd>> v;
        const auto& h = rrcTaps();
        const int half = (int)h.size() / 2;
        for (int s = 0; s < 16; s++) {
            const auto b = bachBurst(s);
            std::vector<cd> vals;
            for (int i = 0; i < 18; i++) {
                cd sum = 0;
                for (int k = 3 + 4 * i; k < 7 + 4 * i; k++)
                    for (int j = -half; j <= half; j++) {
                        const int n = k * kSps + j;
                        if (n >= 0 && n < (int)b.size()) sum += cd(b[(size_t)n]) * (double)h[(size_t)(j + half)];
                    }
                vals.push_back(std::polar(1.0, std::round(std::arg(sum) / (kPi / 3)) * kPi / 3));
            }
            v.push_back(vals);
        }
        return v;
    }();
    return all;
}

static double plainAlert(const std::vector<cf>& x, double start, double cfoHz, int seq) {
    cd m = 0;
    double e = 0;
    for (int i = 0; i < 18; i++) {
        cd sum = 0;
        for (int k = 3 + 4 * i; k < 7 + 4 * i; k++) sum += sampleAt(x, start + (double)k * kSps) * std::polar(1.0, -2 * kPi * cfoHz / kSymRate * k);
        m += sum * std::conj(alertValues()[(size_t)seq][(size_t)i]);
        e += std::norm(sum);
    }
    return e > 0 ? std::abs(m) / std::sqrt(18 * e) : 0;
}

// a weighted straight line through phases (unwrapped along the way): phase at symbol 0 and slope
struct PhasePoint { double k; cd v; };
static void phaseLine(const std::vector<PhasePoint>& p, double& at0, double& slope) {
    std::vector<double> ph;
    for (const auto& q : p) { const double a = std::arg(q.v); ph.push_back(ph.empty() ? a : ph.back() + std::remainder(a - ph.back(), 2 * kPi)); }
    double w = 0, k = 0, y = 0, ky = 0, kk = 0;
    for (size_t i = 0; i < p.size(); i++) { const double g = std::abs(p[i].v); w += g; k += g * p[i].k; y += g * ph[i]; }
    k /= w; y /= w;
    for (size_t i = 0; i < p.size(); i++) { const double g = std::abs(p[i].v); ky += g * (p[i].k - k) * (ph[i] - y); kk += g * (p[i].k - k) * (p[i].k - k); }
    slope = kk > 0 ? ky / kk : 0;
    at0 = y - slope * k;
}
static cd nearest(cd v, bool bpsk) {
    if (bpsk || std::fabs(v.real()) >= std::fabs(v.imag())) return v.real() >= 0 ? 1 : -1;
    return cd(0, v.imag() >= 0 ? 1 : -1);
}

struct PlainBurst { double cfoHz = 0, snrDb = 0; std::vector<double> soft; };
// the burst whose symbol 0 is at `start`, in the steps the header and the receiver describe, all in double precision
static PlainBurst plainDemod(const std::vector<cf>& x, double start, BurstType t, double hintHz) {
    const BurstFormat& f = burstFormat(t);
    const int nsym = 39 * f.slots + 1, len = (int)f.map.size();
    const auto pos = [&](int h) { return h >= 0 && h < len ? f.map[(size_t)h] : -1; };
    std::vector<int> uw((size_t)nsym, -1);
    for (size_t q = 0; q < f.uwSyms.size(); q++) uw[(size_t)f.uwSyms[q]] = (int)q;
    std::vector<cd> z;
    std::vector<bool> on;
    for (int k = 0; k < nsym; k++) {
        z.push_back(sampleAt(x, start + (double)k * kSps) * std::polar(1.0, -kPi / 4 * k));
        on.push_back(f.bpsk ? pos(k) != -1 : pos(2 * k - 1) != -1 || pos(2 * k) != -1);
    }
    double w = 0;
    const auto turnBack = [&](double p, double s) { for (int k = 0; k < nsym; k++) z[(size_t)k] *= std::polar(1.0, -p - s * k); w += s; };
    turnBack(0, 2 * kPi * hintHz / kSymRate);
    std::vector<PhasePoint> pts;
    double p0 = 0, slope = 0;
    for (int k = 0, n = 0; k < nsym; k++) {
        const int q = uw[(size_t)k];
        if (q < 0) { n = 0; continue; }
        if (n++ == 0) pts.push_back({0, 0});
        pts.back().k += (k - pts.back().k) / n;
        pts.back().v += z[(size_t)k] * std::conj(cd(f.uwRef0[(size_t)q]));
    }
    if (pts.size() > 1) { phaseLine(pts, p0, slope); turnBack(0, slope); }
    PlainBurst r;
    r.cfoHz = w * kSymRate / (2 * kPi);
    cd acc = 0;
    for (size_t q = 0; q < f.uwSyms.size(); q++) acc += z[(size_t)f.uwSyms[q]] * std::conj(cd(f.uwRef0[q]));
    for (auto& v : z) v *= std::conj(acc) / std::norm(acc) * (double)f.uwSyms.size();
    for (int turn = 0; turn < 2; turn++) {
        pts.clear();
        for (int k0 = 0; k0 < nsym; k0 += 24) {
            cd a = 0; double ks = 0, n = 0;
            for (int k = k0; k < std::min(nsym, k0 + 24); k++) {
                const int q = uw[(size_t)k];
                if (q < 0 && !on[(size_t)k]) continue;
                const cd d = q >= 0 ? 2.0 * cd(f.uwRef0[(size_t)q]) : nearest(z[(size_t)k], f.bpsk);
                a += z[(size_t)k] * std::conj(d); ks += k * std::abs(d); n += std::abs(d);
            }
            if (n > 0) pts.push_back({ks / n, a});
        }
        phaseLine(pts, p0, slope);
        turnBack(p0, slope);
    }
    double ph = 0, err = 0; int n = 0;
    for (int k = 0; k < nsym; k++) {
        cd& v = z[(size_t)k];
        v *= std::polar(1.0, ph);
        if (!on[(size_t)k]) continue;
        const cd d = nearest(v, f.bpsk);
        ph -= 0.02 * std::arg(v * std::conj(d));
        err += std::norm(v - d); n++;
    }
    err /= n;
    r.snrDb = -10 * std::log10(std::max(err, 1e-4));
    const double g = 2 / std::max(err / 2, 1e-3);
    r.soft.assign((size_t)f.ebits, 0);
    for (int k = 0; k < nsym; k++) {
        const cd v = z[(size_t)k], q = v * std::polar(1.0, -kPi / 4);
        if (f.bpsk) { if (pos(k) >= 0) r.soft[(size_t)pos(k)] = g * v.real(); continue; }
        if (pos(2 * k - 1) >= 0) r.soft[(size_t)pos(2 * k - 1)] = g * q.real() / std::sqrt(2.0);
        if (pos(2 * k) >= 0) r.soft[(size_t)pos(2 * k)] = -g * q.imag() / std::sqrt(2.0);
    }
    return r;
}

// ---- input ----
static std::vector<cf> noise(size_t n, double sigma, uint32_t seed) {
    std::mt19937 e(seed);
    dect2::normal_distribution<double> d(0, 1);
    std::vector<cf> v(n);
    for (cf& z : v) { const double a = d(e), b = d(e); z = cf((float)(sigma * a), (float)(sigma * b)); }
    return v;
}
static std::vector<cf> filtered(const std::vector<cf>& x) {
    const auto& h = rrcTaps();
    const int half = (int)h.size() / 2, n = (int)x.size();
    std::vector<cf> y(x.size());
    for (int i = 0; i < n; i++) for (int j = std::max(-half, -i); j <= std::min(half, n - 1 - i); j++) y[(size_t)i] += x[(size_t)(i + j)] * h[(size_t)(j + half)];
    return y;
}
static std::vector<cf> withBurst(const std::vector<cf>& burst, size_t at, double cfoHz, double level, double sigma, size_t n, uint32_t seed) {
    auto x = noise(n, level * sigma, seed);
    for (size_t i = 0; i < burst.size() && at + i < n; i++) x[at + i] += (cf)(cd(burst[i]) * std::polar(level, 2 * kPi * cfoHz / kChanRate * (double)i + seed));
    return filtered(x);
}
static std::vector<uint8_t> randomBits(size_t n, std::mt19937& e) {
    std::vector<uint8_t> b(n);
    for (auto& v : b) v = (uint8_t)(e() & 1);
    return b;
}

// ---- the checks ----
static void searchScores() {
    // the search plans hold four runs and 32 symbols (UwPlan in gmr1_phy.cpp): every burst has to fit
    for (int t = 0; t < kTypes; t++) {
        const auto& s = burstFormat((BurstType)t).uwSyms;
        int runs = 0;
        for (size_t q = 0; q < s.size(); q++) runs += q == 0 || s[q] != s[q - 1] + 1;
        CHECK(runs >= 1 && runs <= 4 && s.size() <= 32, "burst type %d: %d runs, %d unique word symbols", t, runs, (int)s.size());
    }
    std::mt19937 e(5);
    int wrongScore = 0, wrongPlace = 0, wrongAll = 0, wrongAlert = 0, wrongSeq = 0, n = 0;
    for (int c = 0; c < 60; c++) {
        const BurstType sent = (BurstType)(c % kTypes);
        const double level = c % 5 == 4 ? (c % 2 ? 1e-15 : 1e9) : 1;
        const size_t at = 100 + e() % 60;
        std::vector<cf> x = c % 4 == 3 ? noise(1700, level, (uint32_t)c)
                          : c % 4 == 2 ? withBurst(bachBurst(c / 4), at, 90, level, 0.7, 700, (uint32_t)c)
                          : withBurst(modulateBurst(sent, randomBits(700, e)), at, -60, level, 0.8, 1700, (uint32_t)c);
        if (c == 7) x.clear();
        if (c == 11) x.resize(1);
        if (c == 15) std::fill(x.begin(), x.end(), cf());
        // around the burst, over both ends of the samples, and wholly outside
        for (double start : {(double)at, (double)at + 0.37, (double)at - 2.81, -7.25, 0.0, (double)x.size() - 300, (double)x.size() - 180.5, (double)x.size() + 50, -5000.0}) {
            float all[kTypes];
            uwScores(x, start, all);
            for (int t = 0; t < kTypes; t++)
                for (int search : {0, 3, 4, 11}) {
                    double best = 0, value = 0; int bo = 0;
                    std::vector<double> s;
                    for (int off = -search; off <= search; off++) {
                        s.push_back(plainUw(x, start + off, (BurstType)t));
                        if (const double v = s.back() - 0.004 * std::abs(off); v > value) { value = v; best = s.back(); bo = off; }
                    }
                    int got = 99;
                    const float sc = uwScore(x, start, (BurstType)t, search, &got);
                    n++;
                    // (another place is right only when it is as good as the best one)
                    if (got != bo && (std::abs(got) > search || s[(size_t)(got + search)] - 0.004 * std::abs(got) < value - 1e-5)) wrongPlace++;
                    else if (got != bo) best = s[(size_t)(got + search)];
                    if (!(std::fabs(sc - best) < 1e-5)) wrongScore++;
                    if (search == 3 && !(std::fabs(all[t] - sc) < 1e-5)) wrongAll++;
                }
            for (int search : {0, 5, 9}) {
                double best = 0; std::vector<double> bySeq(16, 0);
                for (int q = 0; q < 16; q++) {
                    for (int off = -search; off <= search; off++) bySeq[(size_t)q] = std::max(bySeq[(size_t)q], plainAlert(x, start + off, 75, q));
                    best = std::max(best, bySeq[(size_t)q]);
                }
                int seq = -1;
                const float sc = bachScore(x, start, 75, search, &seq);
                if (!(std::fabs(sc - best) < 2e-5)) wrongAlert++;
                if (seq < 0 || seq > 15 || bySeq[(size_t)seq] < best - 2e-5) wrongSeq++;
            }
        }
    }
    CHECK(wrongScore == 0 && wrongPlace == 0 && wrongAll == 0, "unique word search, %d cases: %d scores, %d places, %d of the all types search differ from the plain code",
          n, wrongScore, wrongPlace, wrongAll);
    CHECK(wrongAlert == 0 && wrongSeq == 0, "alert burst search: %d scores and %d sequences differ from the plain code", wrongAlert, wrongSeq);
}

static void burstDemodulator() {
    std::mt19937 e(9);
    int n = 0, off = 0, bad = 0, wrongBits = 0;
    double worst = 0;
    for (int c = 0; c < 280; c++) {
        const BurstType t = (BurstType)(c % kTypes);
        const BurstFormat& f = burstFormat(t);
        const auto bits = randomBits((size_t)f.ebits, e);
        const double sigma = c % 3 == 0 ? 0.02 : c % 3 == 1 ? 0.35 : 0.7, level = c % 7 == 6 ? 1e9 : c % 7 == 5 ? 1e-12 : 1;
        const double hint = c % 2 ? (double)(e() % 6000) - 3000 : 0;
        std::vector<cf> x = withBurst(modulateBurst(t, bits), 120, hint + (double)(e() % 80) - 40, level, sigma, 120 + (size_t)f.slots * 156 + 100, (uint32_t)c);
        if (c >= 252) x = noise(x.size(), level, (uint32_t)c);   // no burst: still the same numbers
        const double start = 120 + (double)(e() % 100) / 100;
        const BurstResult r = demodBurst(x, start, t, 4, 0.f, hint, true);
        const PlainBurst p = plainDemod(x, start, t, hint);
        n++;
        if (!r.found || r.soft.size() != p.soft.size()) { bad++; continue; }
        double d2 = 0, s2 = 0;
        int errors = 0;
        for (size_t i = 0; i < p.soft.size(); i++) { d2 += (r.soft[i] - p.soft[i]) * (r.soft[i] - p.soft[i]); s2 += p.soft[i] * p.soft[i]; errors += (r.soft[i] < 0) != (bits[i] != 0); }
        const double rel = std::sqrt(d2 / s2);
        if (!(rel < 0.01)) off++; else worst = std::max(worst, rel);
        if (!(std::fabs(r.cfoHz - p.cfoHz) < 0.05 && std::fabs(r.snrDb - p.snrDb) < 0.1)) off++;
        if (c < 252 && c % 3 == 0 && errors) wrongBits++;
    }
    printf("burst demodulator: %d bursts, soft bits within %.2g of the plain code's, %d further off\n", n, worst, off);
    // (a point halfway between two decisions may fall either way: one in a hundred)
    CHECK(bad == 0 && off <= n / 100, "the burst demodulator: %d of %d bursts not found, %d differ from the plain code", bad, n, off);
    CHECK(wrongBits == 0, "%d clean bursts with bit errors", wrongBits);
    // cut off and empty input: no burst, or one with numbers in it
    for (int c = 0; c < 200; c++) {
        const auto x = withBurst(modulateBurst((BurstType)(c % kTypes), randomBits(700, e)), 40, 0, 1, 0.1, c < 14 ? (size_t)(c / 7) : 60 + e() % 900, (uint32_t)c);
        const BurstResult r = demodBurst(x, (double)(e() % 1200) - 300.5, (BurstType)(c % kTypes), 3, 0.f, 200);
        bool finite = std::isfinite(r.snrDb) && std::isfinite(r.cfoHz) && std::isfinite(r.uwCorr);
        for (float v : r.soft) finite &= std::isfinite(v);
        CHECK(finite, "a cut off burst of type %d gives values that are not numbers", c % kTypes);
    }
}

// how well a message's code word fits the soft bits
static double fit(const Bits& u, Code c, const Soft& s) {
    const Bits b = convEncode(u, c);
    double m = 0;
    for (size_t i = 0; i < b.size() && i < s.size(); i++) m += b[i] ? -(double)s[i] : (double)s[i];
    return m;
}

static void viterbi() {
    std::mt19937 e(3);
    dect2::normal_distribution<double> d(0, 1);
    int wrong = 0, wrongList = 0, wrongLong = 0;
    for (int c = 0; c < 240; c++) {
        const Code code = (Code)(c % 4);
        const size_t rate = (size_t)(c % 4) + 2;
        // short messages: every one of them tried
        const size_t k = 1 + e() % 8;
        const Bits sent = convEncode(randomBits(k, e), code);
        Soft s;
        for (size_t i = 0; i < (k + 4) * rate; i++) {
            double v = (sent[i] ? -1 : 1) + 1.2 * d(e);
            if (c % 6 == 1) v = d(e) * 1e20;
            if (c % 6 == 2) v *= 1e-20;
            if (c % 6 == 3) v = (double)((int)(e() % 3) - 1);       // many ties
            if (c % 6 == 4) v = e() % 3 ? 0 : v * 1000;             // punctured
            s.push_back((float)v);
        }
        if (c % 12 == 5) s.resize(s.size() * 2 / 3);                // cut short: the rest unknown
        if (c == 234) s.clear();
        double scale = 1e-30;
        for (float v : s) scale += std::fabs(v);
        std::vector<double> all;
        for (unsigned m = 0; m < 1u << k; m++) { Bits u(k); for (size_t i = 0; i < k; i++) u[i] = (uint8_t)(m >> i & 1); all.push_back(fit(u, code, s)); }
        std::sort(all.rbegin(), all.rend());
        const double tol = 1e-5 * scale;
        float metric = 0;
        const Bits u = convDecode(s, k, code, &metric);
        if (u.size() != k || std::fabs(fit(u, code, s) - all[0]) > tol || std::fabs(metric - all[0]) > tol) wrong++;
        for (int L : {1, 5, 16, 32}) {
            auto list = convDecodeList(s, k, code, L);
            bool ok = list.size() == std::min((size_t)L, all.size());
            for (size_t i = 0; ok && i < list.size(); i++) ok = std::fabs(fit(list[i], code, s) - all[i]) <= tol;
            std::sort(list.begin(), list.end());
            if (!ok || std::adjacent_find(list.begin(), list.end()) != list.end()) wrongList++;
        }
        // long ones: the best fit by a plain sweep over the 16 states
        if (c % 4 == 0) for (int kind = 0; kind < 2; kind++) {
            const Code c2 = (Code)(c / 4 % 4);
            const size_t r2 = (size_t)c2 + 2, k2 = 300;
            const Bits msg = randomBits(k2, e), b2 = convEncode(msg, c2);
            Soft s2; double sc2 = 0;
            for (uint8_t b : b2) { s2.push_back((float)(kind ? 1000 * d(e) : (b ? -1 : 1) + 0.9 * d(e))); sc2 += std::fabs(s2.back()); }
            std::vector<double> pm(16, -1e300); pm[0] = 0;
            for (size_t t = 0; t < k2 + 4; t++) {
                std::vector<double> nm(16, -1e300);
                for (int st = 0; st < 16; st++) for (int in = 0; in < (t < k2 ? 2 : 1); in++) {
                    // the output of this state and input: a message that puts the encoder there (oldest bit first), its fifth group of bits
                    static std::vector<Bits> group[4];
                    auto& g = group[(size_t)c2];
                    if (g.empty()) for (int v = 0; v < 32; v++) { const Bits o = convEncode({(uint8_t)(v >> 4 & 1), (uint8_t)(v >> 3 & 1), (uint8_t)(v >> 2 & 1), (uint8_t)(v >> 1 & 1), (uint8_t)(v & 1)}, c2);
                        g.push_back(Bits(o.begin() + (long)(4 * r2), o.begin() + (long)(5 * r2))); }
                    double m = pm[(size_t)st];
                    for (size_t i = 0; i < r2; i++) m += g[(size_t)(st << 1 | in)][i] ? -(double)s2[t * r2 + i] : (double)s2[t * r2 + i];
                    double& to = nm[(size_t)((st << 1 | in) & 15)];
                    to = std::max(to, m);
                }
                pm.swap(nm);
            }
            const auto list = convDecodeList(s2, k2, c2, 16);
            float m2 = 0;
            const Bits u2 = convDecode(s2, k2, c2, &m2);
            bool ok = std::fabs(m2 - pm[0]) < 1e-5 * sc2 && std::fabs(fit(u2, c2, s2) - pm[0]) < 1e-5 * sc2 && list.size() == 16;
            for (size_t i = 0; ok && i < list.size(); i++) {
                const double a = fit(list[i], c2, s2);
                ok = i == 0 ? std::fabs(a - pm[0]) < 1e-5 * sc2 : a <= fit(list[i - 1], c2, s2) + 1e-5 * sc2 && list[i] != list[i - 1];
            }
            if (!ok) wrongLong++;
        }
    }
    CHECK(wrong == 0, "%d messages are not the best fit", wrong);
    CHECK(wrongList == 0, "%d lists are not the best fits in order", wrongList);
    CHECK(wrongLong == 0, "%d long messages or lists are not the best fits", wrongLong);
}

// What any receiver of this band has to do before it can look at a carrier: spectra of 4096 samples, half overlapped, and one resampler
static double yardstick(const std::vector<cf32>& v, double rate) {
    ExactResampler rs;
    rs.configure(rate, 3e6, 8);
    std::vector<cf32> out;
    std::vector<float> re(4096), im(4096);
    rs.process(v.data(), 1024, out);   // builds its filter
    const double t = threadCpuSecs();
    for (size_t i = 0; i + 4096 <= v.size(); i += 2048) {
        out.clear();
        rs.process(v.data() + i, 2048, out);
        for (size_t j = 0; j < 4096; j++) { re[j] = v[i + j].real(); im[j] = v[i + j].imag(); }
        fftSplit(re.data(), im.data(), 12, false);
    }
    return threadCpuSecs() - t;
}

static void processorTime() {
    const double rate = 4e6, secs = 8;
    constexpr int kTurns = 6;
    constexpr size_t kBlock = 65536;
    for (int scenario : {0, 2}) {   // the full beam; noise alone
        SynthConfig c; c.snrDb = 12; c.modeOpt[0] = scenario;
        std::vector<cf32> v((size_t)(secs * rate));
        const auto syn = makeThurayaSynth(c, rate);
        for (size_t i = 0; i < v.size(); i += kBlock) syn->generate(v.data() + i, std::min(kBlock, v.size() - i));
        double busy = 0, one = 0;
        uint64_t blocks = 0;
        for (int turn = 0; turn < kTurns; turn++) {
            one += yardstick(v, rate);
            ThurayaReceiver rx;
            rx.configure(rate); rx.setDialFreqHz(kThurayaGenDialHz);
            const double t = threadCpuSecs();
            for (size_t i = 0; i < v.size(); i += kBlock) rx.feed(v.data() + i, std::min(kBlock, v.size() - i));
            busy += threadCpuSecs() - t;
            ThurayaTelemetry tel;
            rx.telemetry(tel, 0);
            blocks += tel.blocksOk;
        }
        const char* name = scenario ? "noise" : "a beam";
        printf("%s at 4 Msps: receiver %.4f, yardstick %.4f s of processor time per second: ratio %.2f\n", name, busy / secs / kTurns, one / secs / kTurns, busy / one);
        // a beam: 1.4 - 1.7 on an Apple processor with clang (3.7 - 4.4 before the change of 2026-12) and with GCC and the portable FFT (3.0), 1.1 as
        // x86-64 (1.5, which passes too). Noise: 0.6 - 0.7, 0.9 and 0.6 (1.7, 1.0 and 0.7)
        const double limit = scenario ? 1.3 : 2.4;
        CHECK(busy < limit * one, "the receiver takes %.2f times the yardstick's processor time on %s (limit %.1f)", busy / one, name, limit);
        CHECK(scenario ? blocks == 0 : blocks > (uint64_t)kTurns * 50, "%d blocks decoded on %s", (int)blocks, name);
    }
}

int main() {
    searchScores();
    burstDemodulator();
    viterbi();
    processorTime();
    return testSummary("thuraya_cost");
}
