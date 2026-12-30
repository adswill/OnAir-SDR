// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// PACTOR-II / -III / -IV physical layer (see pactorhf_dsp.h and docs/pactorhf.md).
#include "dect2/pactorhf/pactorhf_dsp.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstdlib>
#include "dect2/common/mathconst.h"
#include "dect2/dsp/scalar_math.h"
#include "dect2/dsp/simd.h"
#include "dect2/pactorhf/pactorhf_tel.h"

namespace dect2 { namespace pactorhf {

namespace {
using dect2::math::kPi;
using cd = std::complex<double>;

// x * exp(-j 2 pi fc t): the phase of a block's first sample times a table of its steps
void mixDown(const float* x, size_t n, double fc, std::vector<cd>& z) {
    z.resize(n);
    constexpr size_t B = 256;
    const double w = -2 * kPi * fc / kFs;
    double tc[B], ts[B];
    for (size_t k = 0; k < B; k++) { tc[k] = std::cos(w * (double)k); ts[k] = std::sin(w * (double)k); }
    double* o = reinterpret_cast<double*>(z.data());
    for (size_t i = 0; i < n; i += B) {
        const double c0 = std::cos(w * (double)i), s0 = std::sin(w * (double)i);
        const size_t m = std::min(B, n - i);
        for (size_t k = 0; k < m; k++) {
            const double v = x[i + k];
            o[2 * (i + k)] = (c0 * tc[k] - s0 * ts[k]) * v;
            o[2 * (i + k) + 1] = (c0 * ts[k] + s0 * tc[k]) * v;
        }
    }
}

// moving sum over w samples, centred (output i covers i-w/2 .. i-w/2+w-1)
void boxcar(const std::vector<cd>& z, int w, std::vector<cd>& out) {
    const size_t n = z.size();
    out.assign(n, cd(0, 0));
    cd acc(0, 0);
    for (size_t i = 0; i < n + (size_t)w; i++) {
        if (i < n) acc += z[i];
        if (i >= (size_t)w) acc -= z[i - (size_t)w];
        const size_t o = i - (size_t)w / 2;
        if (i + 0 >= (size_t)w - 1 && o < n) out[o] = acc;
    }
}

// z-score style strength of the clock line: |sum e exp(-j2 pi n b/fs)|^2 / sum (e - mean)^2
double lineStat(const std::vector<double>& e, double baud, cd* ph = nullptr, size_t from = 0, size_t to = 0) {
    if (to == 0 || to > e.size()) to = e.size();
    if (to <= from + 16) return 0;
    double mean = 0;
    for (size_t i = from; i < to; i++) mean += e[i];
    mean /= (double)(to - from);
    double var = 0;
    cd c(0, 0);
    const cd rot = std::polar(1.0, -2 * kPi * baud / kFs);
    cd p = std::polar(1.0, -2 * kPi * baud / kFs * (double)from);
    for (size_t i = from; i < to; i++) {
        const double v = e[i] - mean;
        var += v * v;
        c += v * p;
        p *= rot;
        if (((i - from) & 1023) == 1023) p /= std::abs(p);
    }
    if (ph) *ph = c;
    if (var <= 1e-30) return 0;
    return std::norm(c) / var;
}

double toDb(double r) { return 10 * std::log10(std::max(r, 1e-9)); }

int boxWidth(double baud) { return std::max(2, (int)std::lround(0.7 * kFs / baud)); }

void envelopeOf(const float* x, size_t n, double fc, double baud, std::vector<double>& e) {
    std::vector<cd> z, f;
    mixDown(x, n, fc, z);
    boxcar(z, boxWidth(baud), f);
    e.resize(n);
    for (size_t i = 0; i < n; i++) e[i] = std::norm(f[i]);
}


// radix-2 FFT, in place, n a power of two
void fftInPlace(std::vector<cd>& a) {
    const size_t n = a.size();
    for (size_t i = 1, j = 0; i < n; i++) {
        size_t bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) std::swap(a[i], a[j]);
    }
    for (size_t len = 2; len <= n; len <<= 1) {
        const cd wl = std::polar(1.0, -2 * kPi / (double)len);
        for (size_t i = 0; i < n; i += len) {
            cd w(1, 0);
            for (size_t k = 0; k < len / 2; k++) {
                const cd u = a[i + k], v = a[i + k + len / 2] * w;
                a[i + k] = u + v; a[i + k + len / 2] = u - v;
                w *= wl;
            }
        }
    }
}

constexpr int kLanes = 8;    // frequencies the searches take at once
constexpr int kTurn = 80;    // samples after which the 100 and the 1800 baud lines repeat at 8 kHz

struct LineTable {
    double c[kTurn], s[kTurn];
    explicit LineTable(double baud) {
        for (int i = 0; i < kTurn; i++) { const double a = -2 * kPi * baud * i / kFs; c[i] = std::cos(a); s[i] = std::sin(a); }
    }
};

struct LaneSums { double e[kLanes], ee[kLanes], c[kLanes], s[kLanes]; };

// mixDown(), boxcar() and the sums of lineStat() at kLanes frequencies in one pass; w: the boxcar's width (below 64). mixed: the mixed samples
// too, kLanes real and kLanes imaginary parts a sample (may be null)
DECT2_SIMD_BODY void envelopeLanesBody(const float* x, size_t n, const double* fc, size_t w, const LineTable& line, LaneSums& out, double* mixed) {
    constexpr int L = kLanes;
    double ringR[64][L] = {}, ringI[64][L] = {};
    double stepR[L], stepI[L], pr[L], pi[L], ar[L] = {}, ai[L] = {};
    double se[L] = {}, see[L] = {}, sc[L] = {}, ss[L] = {};
    for (int l = 0; l < L; l++) { const double a = -2 * kPi * fc[l] / kFs; stepR[l] = std::cos(a); stepI[l] = std::sin(a); pr[l] = 1; pi[l] = 0; }
    size_t m = (w - 1 - w / 2) % (size_t)kTurn;
    for (size_t i = 0; i < n + w / 2; i++) {
        const double v = i < n ? (double)x[i] : 0.0;
        double nr[L], ni[L];
        for (int l = 0; l < L; l++) { nr[l] = pr[l] * v; ni[l] = pi[l] * v; }
        const double* oldR = ringR[(i - w) & 63];   // zero before the first w samples
        const double* oldI = ringI[(i - w) & 63];
        for (int l = 0; l < L; l++) { ar[l] += nr[l] - oldR[l]; ai[l] += ni[l] - oldI[l]; }
        std::copy(nr, nr + L, ringR[i & 63]);
        std::copy(ni, ni + L, ringI[i & 63]);
        if (mixed && i < n) { std::copy(nr, nr + L, mixed + 2 * L * i); std::copy(ni, ni + L, mixed + 2 * L * i + L); }
        for (int l = 0; l < L; l++) { const double t = pr[l] * stepR[l] - pi[l] * stepI[l]; pi[l] = pr[l] * stepI[l] + pi[l] * stepR[l]; pr[l] = t; }
        if ((i & 1023) == 1023) for (int l = 0; l < L; l++) { const double g = 1.0 / std::sqrt(pr[l] * pr[l] + pi[l] * pi[l]); pr[l] *= g; pi[l] *= g; }
        if (i + 1 < w) continue;
        const double lc = line.c[m], ls = line.s[m];
        if (++m == (size_t)kTurn) m = 0;
        for (int l = 0; l < L; l++) {
            const double e = ar[l] * ar[l] + ai[l] * ai[l];
            se[l] += e; see[l] += e * e; sc[l] += e * lc; ss[l] += e * ls;
        }
    }
    for (int l = 0; l < L; l++) { out.e[l] = se[l]; out.ee[l] = see[l]; out.c[l] = sc[l]; out.s[l] = ss[l]; }
}
DECT2_AVX2_DISPATCH(void, envelopeLanes, (const float* x, size_t n, const double* fc, size_t w, const LineTable& line, LaneSums& out, double* mixed), (x, n, fc, w, line, out, mixed))

// the 100 baud line of the envelope at one frequency: lineStat() and its phase, and the mean of the envelope
struct Line { double stat = 0, mean = 0; cd c; };

// up to kLanes frequencies at once
void lines100(const float* x, size_t n, const double* fcs, size_t nf, Line* out, double* mixed = nullptr) {
    static const LineTable line(100);
    double fc[kLanes];
    for (size_t l = 0; l < (size_t)kLanes; l++) fc[l] = fcs[std::min(l, nf - 1)];
    LaneSums t;
    envelopeLanes(x, n, fc, (size_t)boxWidth(100), line, t, mixed);
    double pc = 0, ps = 0;   // the sum of the line itself, to take the mean out: whole turns add up to nothing
    for (size_t i = 0; i < n % (size_t)kTurn; i++) { pc += line.c[i]; ps += line.s[i]; }
    for (size_t l = 0; l < nf; l++) {
        Line& o = out[l];
        o.mean = t.e[l] / (double)std::max<size_t>(1, n);
        const double var = t.ee[l] - o.mean * t.e[l];
        o.c = cd(t.c[l] - o.mean * pc, t.s[l] - o.mean * ps);
        o.stat = var <= 1e-30 ? 0.0 : std::norm(o.c) / var;
    }
}

std::vector<Line> linesAt(const float* x, size_t n, const std::vector<double>& fcs) {
    std::vector<Line> out(fcs.size());
    for (size_t i = 0; i < fcs.size(); i += kLanes) lines100(x, n, &fcs[i], std::min<size_t>(kLanes, fcs.size() - i), &out[i]);
    return out;
}

struct Peak { double hz, db, pw = 0; };

std::vector<Peak> scanLines(const float* x, size_t n, double lo, double hi, double step) {
    std::vector<double> fcs;
    for (double fc = lo; fc <= hi + 1e-9; fc += step) fcs.push_back(fc);
    const std::vector<Line> li = linesAt(x, n, fcs);
    std::vector<Peak> all;
    for (size_t i = 0; i < fcs.size(); i++) all.push_back({fcs[i], toDb(li[i].stat), li[i].mean});
    return all;
}

std::vector<Peak> localMaxima(const std::vector<Peak>& a, double minDb, int halfWidth) {
    std::vector<Peak> out;
    for (size_t i = 0; i < a.size(); i++) {
        if (a[i].db < minDb) continue;
        bool top = true;
        for (int k = -halfWidth; k <= halfWidth && top; k++) {
            const long j = (long)i + k;
            if (k == 0 || j < 0 || j >= (long)a.size()) continue;
            if (a[(size_t)j].db > a[i].db || (a[(size_t)j].db == a[i].db && j < (long)i)) top = false;
        }
        if (top) out.push_back(a[i]);
    }
    return out;
}

// refine the carrier frequencies by the line strength (+-12 Hz in 3 Hz steps)
void refineLines(const float* x, size_t n, std::vector<Peak>& pk) {
    std::vector<double> fcs;
    for (const Peak& p : pk) for (int k = 0; k < 9; k++) fcs.push_back(p.hz - 12 + 3 * k);
    const std::vector<Line> li = linesAt(x, n, fcs);
    for (size_t i = 0; i < pk.size(); i++) {
        size_t b = 9 * i;
        for (size_t k = 9 * i; k < 9 * i + 9; k++) if (li[k].stat > li[b].stat) b = k;
        pk[i].hz = fcs[b];
    }
}

struct Timing { double t0 = 0, sps = 80; double ppm = 0; double snrDb = 0; };

// common symbol timing for a set of carriers: the phase of the 100 baud line of the summed envelopes, per block, fitted by a line
Timing findTiming(const std::vector<std::vector<double>>& envs, double baud) {
    Timing t;
    const double sps0 = kFs / baud;
    const size_t n = envs.empty() ? 0 : envs[0].size();
    const size_t blk = (size_t)(sps0 * 200);
    std::vector<double> tb, pb, wb;
    cd total(0, 0);
    for (size_t b0 = 0; b0 + blk <= n; b0 += blk) {
        cd c(0, 0);
        for (const auto& e : envs) {
            cd cc;
            lineStat(e, baud, &cc, b0, b0 + blk);
            c += cc;
        }
        total += c;
        // line phase: e ~ cos(2 pi baud (t - tau)) => c = |c| exp(-j 2 pi baud tau) up to the sample origin
        const double ph = std::arg(c);
        pb.push_back(ph);
        tb.push_back((double)b0 + blk / 2.0);
        wb.push_back(std::abs(c));
    }
    if (pb.empty()) {
        t.t0 = 0; return t;
    }
    // unwrap
    for (size_t i = 1; i < pb.size(); i++) {
        while (pb[i] - pb[i - 1] > kPi) pb[i] -= 2 * kPi;
        while (pb[i] - pb[i - 1] < -kPi) pb[i] += 2 * kPi;
    }
    // weighted line fit pb = a + b * t
    double sw = 0, st = 0, sp = 0, stt = 0, stp = 0;
    for (size_t i = 0; i < pb.size(); i++) {
        const double w = wb[i];
        sw += w; st += w * tb[i]; sp += w * pb[i]; stt += w * tb[i] * tb[i]; stp += w * tb[i] * pb[i];
    }
    double a = pb[0], b = 0;
    if (pb.size() >= 3) {
        const double den = sw * stt - st * st;
        if (std::abs(den) > 1e-12) { b = (sw * stp - st * sp) / den; a = (sp - b * st) / sw; }
    } else a = sp / sw;
    // phase(t) = a + b t = -2 pi baud tau(t)  where the envelope max sits at time tau (mod symbol); the max is a symbol centre
    // the position of symbol k: t_k = tau0 + k * sps ; the line phase advances by -2 pi per symbol at the nominal rate
    // a drift b/(-2 pi) samples (of symbol time) per sample => the true symbol period is sps0 * (1 + b*sps0/(2 pi) )...
    const double dPhiPerSample = b;                       // rad per sample of excess phase
    const double spsTrue = sps0 / (1.0 + dPhiPerSample * sps0 / (2 * kPi));   // sign fixed below by the tests
    t.sps = spsTrue;
    t.ppm = (sps0 / spsTrue - 1.0) * 1e6;
    t.t0 = -a * spsTrue / (2 * kPi);   // the envelope maximum is a symbol centre
    while (t.t0 < 48) t.t0 += spsTrue;
    while (t.t0 >= 48 + spsTrue) t.t0 -= spsTrue;
    t.snrDb = 0;
    return t;
}

// the weights of a symbol's samples -w/2 .. w/2 - 1: a raised-cosine taper, or all alike
std::vector<double> taper(int w, bool rect) {
    std::vector<double> t;
    for (int i = -(w / 2); i < w / 2; i++) t.push_back(rect ? 1.0 : 0.5 + 0.5 * std::cos(kPi * (i + 0.5) / (w / 2.0 + 0.5)));
    return t;
}

// integrate one symbol at time t (samples, fractional) with the weights of taper()
cd symbolAt(const std::vector<cd>& z, double t, const std::vector<double>& wt) {
    const long first = (long)std::floor(t) - (long)(wt.size() / 2);
    const double* v = reinterpret_cast<const double*>(z.data());
    const long lo = std::max(0L, -first), hi = std::min((long)wt.size(), (long)z.size() - first);
    double re = 0, im = 0, sw = 0;
    for (long i = lo; i < hi; i++) {
        const double g = wt[(size_t)i];
        re += v[2 * (first + i)] * g; im += v[2 * (first + i) + 1] * g; sw += g;
    }
    return sw > 0 ? cd(re / sw, im / sw) : cd(re, im);
}

} // namespace

int levelForCarriers(int n) {
    switch (n) { case 2: return 1; case 6: return 2; case 14: return 3; case 16: return 5; case 18: return 6; default: return 0; }
}

namespace {

// How well one carrier frequency fits a D-PSK signal: the 4th power of the differential phases (ambiguous by baud / 4 = 25 Hz, so the caller keeps
// the search within +- 12 Hz of a good guess) times the power squared. Timing is found on the segment itself. One score a frequency.
std::vector<double> scoreCarriers(const float* x, size_t n, const std::vector<double>& fs, size_t segN, bool rect = false) {
    segN = std::min(n, segN);
    const std::vector<double> wt = taper(rect ? 67 : 56, rect);
    double sw = 0;
    for (double g : wt) sw += g;
    const long half = (long)(wt.size() / 2);
    std::vector<double> out(fs.size(), 0.0), mixed(segN * 2 * kLanes);
    for (size_t b = 0; b < fs.size(); b += kLanes) {
        const size_t nf = std::min<size_t>(kLanes, fs.size() - b);
        Line li[kLanes];
        lines100(x, segN, &fs[b], nf, li, mixed.data());
        double t0[kLanes], pw[kLanes] = {}; size_t kk[kLanes] = {};
        cd prev[kLanes], acc[kLanes];
        for (size_t l = 0; l < nf; l++) { t0[l] = -std::arg(li[l].c) / (2 * kPi) * 80; while (t0[l] < 48) t0[l] += 80; }
        // symbol by symbol over the frequencies: their samples lie side by side
        for (size_t k = 0; (double)k * 80 < (double)segN; k++) for (size_t l = 0; l < nf; l++) {
            const double t = t0[l] + 80.0 * (double)k;
            if (t + 40 >= (double)segN) continue;
            const double* v = &mixed[(size_t)((long)std::floor(t) - half) * 2 * kLanes + l];
            double re = 0, im = 0;
            for (size_t i = 0; i < wt.size(); i++) { re += v[i * 2 * kLanes] * wt[i]; im += v[i * 2 * kLanes + kLanes] * wt[i]; }
            const cd sk(re / sw, im / sw);
            if (k) {
                const double dr = sk.real() * prev[l].real() + sk.imag() * prev[l].imag(), di = sk.imag() * prev[l].real() - sk.real() * prev[l].imag();
                const double g = 1.0 / (std::sqrt(dr * dr + di * di) + 1e-12), ur = dr * g, ui = di * g;
                const double qr = ur * ur - ui * ui, qi = 2 * ur * ui;   // squared twice: the 4th power
                acc[l] += cd(qr * qr - qi * qi, 2 * qr * qi);
                pw[l] += std::norm(sk); kk[l]++;
            }
            prev[l] = sk;
        }
        for (size_t l = 0; l < nf; l++) if (kk[l]) { const double pm = pw[l] / (double)kk[l]; out[b + l] = std::abs(acc[l]) / (double)kk[l] * pm * pm; }
    }
    return out;
}

// -------------------------------------------------------------------- the 100 baud multi-carrier demodulator
void demod100(const float* x, size_t n, const std::vector<double>& fcs, Analysis& a, bool rect) {
    const double baud = 100;
    const std::vector<double> wt = taper(rect ? 67 : boxWidth(baud), rect);
    std::vector<std::vector<double>> envs(fcs.size());
    for (size_t c = 0; c < fcs.size(); c++) envelopeOf(x, n, fcs[c], baud, envs[c]);
    Timing tm = findTiming(envs, baud);
    a.clockPpm = tm.ppm;
    a.baud = baud * (kFs / baud / tm.sps);
    const size_t K = (size_t)std::max(0.0, std::floor(((double)n - 40 - tm.t0) / tm.sps)) ;
    a.car.clear();
    std::vector<std::vector<cd>> zs(fcs.size());
    for (size_t c = 0; c < fcs.size(); c++) {
        double fc = fcs[c];
        Carrier car;
        std::vector<cd> sy(K), z;
        double finalR = 0;
        int order = 4;
        std::vector<double> d(K ? K - 1 : 0);
        for (int it = 0; it < 7; it++) {
            mixDown(x, n, fc, z);
            for (size_t k = 0; k < K; k++) sy[k] = symbolAt(z, tm.t0 + (double)k * tm.sps, wt);
            // the 2nd, 4th, 8th and 16th powers of the phase steps (power weighted off: all symbols count equally by phase only)
            double pr[4] = {}, pi[4] = {};
            for (size_t k = 1; k < K; k++) {
                const double ar = sy[k].real(), ai = sy[k].imag(), br = sy[k - 1].real(), bi = sy[k - 1].imag();
                double ur = ar * br + ai * bi, ui = ai * br - ar * bi;
                const double g = std::sqrt(ur * ur + ui * ui);
                if (g > 0) { ur /= g; ui /= g; } else { ur = 1; ui = 0; }
                for (int q = 0; q < 4; q++) { const double t = ur * ur - ui * ui; ui = 2 * ur * ui; ur = t; pr[q] += ur; pi[q] += ui; }
            }
            auto R = [&](int q, double* ang) { *ang = std::atan2(pi[q], pr[q]) / (double)(2 << q); return d.empty() ? 0.0 : std::hypot(pr[q], pi[q]) / (double)d.size(); };
            double a2, a4, a8, a16;
            const double r2 = R(0, &a2), r4 = R(1, &a4), r8 = R(2, &a8), r16 = R(3, &a16);
            // the carrier frequency comes from the 4th power (valid for 2 and 4 phase steps) while it is still off; the order is only decided
            // when that has converged (a constant phase step per symbol would otherwise look like 8 or 16 steps)
            const double hzErr4 = a4 * baud / (2 * kPi);
            if ((it < 3 || std::abs(hzErr4) > 2.0) && std::abs(hzErr4) >= 0.15) {
                order = 4; finalR = r4;
                fc += hzErr4;
                continue;
            }
            if (r2 > 0.7) order = 2; else if (r4 > 0.5) order = 4; else if (r8 > 0.5) order = 8; else if (r16 > 0.4) order = 16; else order = 4;
            const double ang = order == 2 ? a2 : order == 4 ? a4 : order == 8 ? a8 : a16;
            finalR = order == 2 ? r2 : order == 4 ? r4 : order == 8 ? r8 : r16;
            const double hzErr = ang * baud / (2 * kPi);
            if (std::abs(hzErr) < 0.15) break;
            fc += hzErr;
        }
        for (size_t k = 1; k < K; k++) d[k - 1] = std::arg(sy[k] * std::conj(sy[k - 1]));
        // final symbols
        const double step = 2 * kPi / order;
        double angRes = 0;
        {
            cd s(0, 0);
            for (double v : d) s += std::polar(1.0, order * v);
            angRes = std::arg(s) / order;
        }
        car.hz = fc; car.order = order; car.r = finalR;
        car.sym.assign(K, 0);
        {   // the constant part of the phase step (a frequency error) is followed block by block, so a drifting oscillator does not matter
            const size_t B = 96;
            std::vector<double> off((K + B) / B + 1, angRes);
            for (size_t b = 0; b * B < d.size(); b++) {
                cd acc(0, 0);
                const size_t lo = b * B > B ? b * B - B : 0, hi = std::min(d.size(), b * B + 2 * B);   // overlapping blocks
                for (size_t k = lo; k < hi; k++) acc += std::polar(1.0, order * (d[k] - angRes));
                off[b] = angRes + (std::abs(acc) > 0.15 * (double)(hi - lo) ? std::arg(acc) / order : 0.0);
            }
            for (size_t k = 1; k < K; k++) {
                const double v = dsp::wrapPi(d[k - 1] - off[(k - 1) / B]);
                long q = (long)std::lround(v / step);
                q %= order; if (q < 0) q += order;
                car.sym[k] = (uint8_t)q;
            }
        }
        car.lineDb = toDb(lineStat(envs[c], baud));
        a.car.push_back(std::move(car));
    }
    a.symbols = K;
    a.startSec = tm.t0 / kFs;
    a.lengthSec = (double)K * tm.sps / kFs;
}

// -------------------------------------------------------------------- frame structure from repeats
void findFrames(Analysis& a) {
    FrameInfo fi;
    if (a.car.empty()) { a.frame = fi; return; }
    const size_t K = a.car[0].sym.size();
    const int order = a.car[0].order ? a.car[0].order : 4;
    const size_t nUse = std::min<size_t>(a.car.size(), 4);
    std::vector<size_t> use;
    for (size_t i = 0; i < nUse; i++) use.push_back(i * (a.car.size() - 1) / std::max<size_t>(1, nUse - 1));
    if (use.size() > 1 && use[0] == use[1]) use.resize(1);
    const int win = 24;
    struct Cand { int lag; double score; double mean; };
    std::vector<Cand> cands;
    const size_t maxLag = std::min<size_t>(K / 5, 3000);
    std::vector<uint16_t> prof, cnt;
    for (size_t L = 40; L <= maxLag; L++) {
        prof.assign(L, 0); cnt.assign(L, 0);
        double tot = 0, totN = 0;
        for (size_t c : use) {
            const uint8_t* s = a.car[c].sym.data();
            for (size_t k = 1; k + L < K;) {   // one turn of the lag at a time
                const size_t at = k % L, m = std::min(L - at, K - L - k);
                uint16_t* pf = &prof[at]; uint16_t* pn = &cnt[at];
                for (size_t i = 0; i < m; i++) pf[i] = (uint16_t)(pf[i] + (s[k + i] == s[k + L + i]));
                for (size_t i = 0; i < m; i++) pn[i]++;
                k += m;
            }
        }
        for (size_t i = 0; i < L; i++) { tot += prof[i]; totN += cnt[i]; }
        if (totN < 4.0 * L * (double)use.size()) continue;
        // best cyclic window, as a z-score against chance (the number of comparisons differs with the lag)
        double bestZ = -1e9, bestMean = 0;
        std::vector<double> pe(L), pc(L);
        for (size_t i = 0; i < L; i++) { pe[i] = prof[i]; pc[i] = cnt[i]; }
        double se = 0, sc = 0;
        for (int i = 0; i < win; i++) { se += pe[(size_t)i % L]; sc += pc[(size_t)i % L]; }
        const double ch = 1.0 / order;
        auto zOf = [&](double e, double c) { return c > 0 ? (e - ch * c) / std::sqrt(c * ch * (1 - ch)) : -1e9; };
        bestZ = zOf(se, sc); bestMean = sc > 0 ? se / sc : 0;
        for (size_t i = 1; i < L; i++) {
            size_t in = i + win - 1;
            if (in >= L) in -= L;   // a lag is longer than the window
            se += pe[in] - pe[i - 1]; sc += pc[in] - pc[i - 1];
            const double z = zOf(se, sc);
            if (z > bestZ) { bestZ = z; bestMean = se / sc; }
        }
        cands.push_back({(int)L, bestZ, tot / totN});
        (void)bestMean;
    }
    double top = 0;
    for (auto& c : cands) top = std::max(top, c.score);
    const double chance = 1.0 / order;
    if (top < 9.0) { a.frame = fi; return; }   // a window of 24 symbols that agrees far beyond chance (z of 9 over ~1500 lags and ~1500 positions is below 1e-9 for noise)
    int lag = 0;
    for (auto& c : cands) if (c.score >= top * 0.97) { lag = c.lag; break; }   // smallest lag that is as good as the best
    fi.found = true; fi.period = lag; fi.periodSec = lag * (kFs / (a.baud > 0 ? a.baud : 100)) / kFs;
    double mean = 0;
    for (auto& c : cands) if (c.lag == lag) mean = c.mean;
    fi.match = mean;
    (void)chance;
    // constant region: positions with agreement above 0.8, the longest cyclic run
    {
        std::vector<double> prof2(lag, 0), cnt2(lag, 0);
        for (size_t c : use) {
            const auto& s = a.car[c].sym;
            for (size_t k = 1; k + (size_t)lag < K; k++) { prof2[k % (size_t)lag] += s[k] == s[k + (size_t)lag]; cnt2[k % (size_t)lag] += 1; }
        }
        std::vector<char> good((size_t)lag);
        for (int i = 0; i < lag; i++) good[(size_t)i] = cnt2[(size_t)i] > 0 && prof2[(size_t)i] / cnt2[(size_t)i] > 0.5 + 0.5 * (1.0 / order);   // well above chance, also on a noisy channel
        int bestLen = 0, bestPos = 0;
        for (int st = 0; st < lag; st++) {
            if (good[(size_t)st] && good[(size_t)((st + lag - 1) % lag)]) continue;   // start at a run beginning
            int len = 0;
            while (len < lag && good[(size_t)((st + len) % lag)]) len++;
            if (len > bestLen) { bestLen = len; bestPos = st; }
            if (len >= lag) break;
        }
        fi.syncPos = bestPos; fi.syncLen = bestLen;
        // majority symbols of carrier 0 over that region, as hex (2 bits per symbol)
        const auto& s = a.car[0].sym;
        std::string hex;
        uint32_t acc = 0; int nb = 0;
        for (int i = 0; i < std::min(bestLen, 64); i++) {
            int votes[16] = {0};
            for (size_t k = (size_t)((bestPos + i) % lag); k < K; k += (size_t)lag) if (k > 0) votes[s[k] & 15]++;
            int m = 0;
            for (int q = 1; q < 16; q++) if (votes[q] > votes[m]) m = q;
            acc = (acc << 2) | (uint32_t)(m & 3); nb += 2;
            if (nb == 8) { char b[4]; snprintf(b, sizeof b, "%02X", acc & 0xFF); hex += b; acc = 0; nb = 0; }
        }
        fi.syncHex = hex;
        int copies = 0;
        for (size_t k = 0; k + (size_t)lag <= K; k += (size_t)lag) copies++;
        fi.copies = copies + 1;
    }
    a.frame = fi;
}

// -------------------------------------------------------------------- analysis of the 100 baud signals
bool analyse100(const float* x, size_t n, int variant, Analysis& out) {
    // use the last 12 s for the search, everything for the demodulation
    const size_t scanN = std::min<size_t>(n, (size_t)(12 * kFs));
    const float* xs = x + (n - scanN);
    auto coarse = scanLines(xs, scanN, 300, 3300, 10);
    double maxDb = 0;
    for (auto& p : coarse) maxDb = std::max(maxDb, p.db);
    if (maxDb < 22) return false;   // noise alone reaches 14 .. 17 dB over ~600 candidate frequencies
    double maxPw = 0;
    for (auto& p : coarse) maxPw = std::max(maxPw, p.pw);
    for (auto& p : coarse) if (p.pw < 0.06 * maxPw) p.db = 0;   // a line without power behind it (leakage of the strong carriers, or noise)
    auto pk = localMaxima(coarse, std::max(10.0, maxDb - 12), 6);
    if (pk.size() < 2) return false;
    // refine all peaks
    refineLines(xs, scanN, pk);
    std::vector<Peak> sel;
    int kind = 0;   // 2 or 3
    double gridOff = 0;
    // PACTOR-III: the carriers sit on 480 + 120 n Hz (plus the tuning error of the radio). Score every grid point at every tuning error: a D-PSK carrier
    // on the grid shows a tight 4th power of its phase steps, the others do not.
    if (variant != 2) {
        const size_t segN = std::min<size_t>(n, (size_t)(6 * kFs));
        // the scores of the 20 grid points at each of the tuning errors, one error after the other
        auto grid = [&](const std::vector<double>& offs) {
            std::vector<double> fs;
            for (double o : offs) for (int g = -1; g <= 18; g++) fs.push_back(480 + 120.0 * g + o);
            return scoreCarriers(x, n, fs, segN, true);
        };
        auto sumOf = [](const std::vector<double>& sc, size_t oi) { double v = 0; for (size_t g = 0; g < 20; g++) v += sc[20 * oi + g]; return v; };
        std::vector<double> offs;
        for (double o = -60; o < 60; o += 8) offs.push_back(o);
        double bestSum = -1; size_t bestO = 0;
        {
            const std::vector<double> sc = grid(offs);
            for (size_t oi = 0; oi < offs.size(); oi++) { const double sum = sumOf(sc, oi); if (sum > bestSum) { bestSum = sum; bestO = oi; } }
        }
        // fine offset around the best one
        double bo = offs[bestO], bs = bestSum;
        {
            std::vector<double> fine;
            for (double o = offs[bestO] - 6; o <= offs[bestO] + 6.01; o += 2) fine.push_back(o);
            const std::vector<double> sc = grid(fine);
            for (size_t oi = 0; oi < fine.size(); oi++) { const double sum = sumOf(sc, oi); if (sum > bs) { bs = sum; bo = fine[oi]; } }
        }
        const std::vector<double> row = grid({bo});
        double mx = 0;
        for (double v : row) mx = std::max(mx, v);
        std::vector<Peak> g3;
        for (int g = -1; g <= 18; g++) if (row[(size_t)(g + 1)] >= 0.3 * mx && mx > 0) g3.push_back({480 + 120.0 * g + bo, 0, row[(size_t)(g + 1)]});
        if (g3.size() >= 3 || (variant == 3 && g3.size() >= 2)) { sel = g3; kind = 3; gridOff = bo; }
    }
    // pair at 170 .. 270 Hz
    double bestPair = -1; size_t pa = 0, pb = 0;
    for (size_t i = 0; i < pk.size(); i++) for (size_t j = i + 1; j < pk.size(); j++) {
        const double dlt = pk[j].hz - pk[i].hz;
        if (dlt >= 170 && dlt <= 270) {
            const double sc = std::min(pk[i].db, pk[j].db);
            if (sc > bestPair) { bestPair = sc; pa = i; pb = j; }
        }
    }
    if (kind == 3) {
        // taken from the grid scan
    } else if (variant == 2 || (variant == 0 && bestPair > 0)) {
        if (bestPair < 0) return false;
        sel = {pk[pa], pk[pb]};
        kind = 2;
    } else return false;
    // fill gaps of the grid (a carrier that is weak under fading): check each 120 Hz position between the first and the last
    if (kind == 3 && sel.size() >= 2) {
        std::sort(sel.begin(), sel.end(), [](const Peak& a, const Peak& b) { return a.hz < b.hz; });
        std::vector<Peak> filled;
        for (size_t i = 0; i < sel.size(); i++) {
            filled.push_back(sel[i]);
            if (i + 1 < sel.size()) {
                const int gaps = (int)std::lround((sel[i + 1].hz - sel[i].hz) / 120.0) - 1;
                for (int g = 1; g <= gaps; g++) filled.push_back({sel[i].hz + 120.0 * g, 0});
            }
        }
        sel = filled;
        // 2 carriers of PACTOR-III level 1 are not necessarily neighbours; nothing to fill then
    }
    std::vector<double> fcs;
    for (auto& p : sel) fcs.push_back(p.hz);
    std::sort(fcs.begin(), fcs.end());
    {   // start frequencies from the standard: PACTOR-II is a pair 200 Hz apart, PACTOR-III sits on the grid 480 + 120 n
        const size_t segN = std::min<size_t>(n, (size_t)(8 * kFs));
        if (kind == 2) {
            const double c0 = (fcs[0] + fcs[1]) / 2;
            double bs = -1, bc = c0;
            std::vector<double> fs;
            for (double c = c0 - 24; c <= c0 + 24.01; c += 2) { fs.push_back(c - 100); fs.push_back(c + 100); }
            const std::vector<double> sc = scoreCarriers(x, n, fs, segN);
            for (size_t i = 0; i + 1 < fs.size(); i += 2) if (sc[i] + sc[i + 1] > bs) { bs = sc[i] + sc[i + 1]; bc = fs[i] + 100; }
            fcs = {bc - 100, bc + 100};
        } else if (kind == 3 && fcs.size() >= 2) {
            std::vector<int> idx;
            for (double f : fcs) idx.push_back((int)std::lround((f - 480 - gridOff) / 120.0));
            double bs = -1, bo = gridOff;
            const size_t step = std::max<size_t>(1, idx.size() / 4);
            for (double o = gridOff - 6; o <= gridOff + 6.01; o += 2) {
                std::vector<double> fs;
                for (size_t i = 0; i < idx.size(); i += step) fs.push_back(480 + 120.0 * idx[i] + o);
                double sc = 0;
                for (double v : scoreCarriers(x, n, fs, segN, true)) sc += v;
                if (sc > bs) { bs = sc; bo = o; }
            }
            for (size_t i = 0; i < fcs.size(); i++) fcs[i] = 480 + 120.0 * idx[i] + bo;
        }
    }
    Analysis a;
    a.variant = kind;
    a.nCarriers = (int)fcs.size();
    a.centreHz = (fcs.front() + fcs.back()) / 2;
    a.spacingHz = fcs.size() > 1 ? (fcs.back() - fcs.front()) / (double)(fcs.size() - 1) : 0;
    if (kind == 3) a.level = levelForCarriers(a.nCarriers);
    a.bwHz = (fcs.back() - fcs.front()) + (kind == 2 ? 100 : 130);
    // demodulate the whole buffer
    demod100(x, n, fcs, a, kind == 3);
    for (auto& c : a.car) a.snrDb = std::max(a.snrDb, c.lineDb);
    if (kind == 3 && a.nCarriers == 14 && !a.car.empty()) a.level = a.car[0].order == 2 ? 3 : 4;   // the same carrier count: DBPSK is level 3, DQPSK level 4
    a.found = true;
    findFrames(a);
    out = std::move(a);
    return true;
}

// -------------------------------------------------------------------- PACTOR-IV (1800 baud single carrier)
void lowpassTaps(std::vector<double>& h, double cutHz, int ntap) {
    h.resize((size_t)ntap);
    const int m = ntap / 2;
    double s = 0;
    for (int i = 0; i < ntap; i++) {
        const double t = i - m;
        const double sinc = t == 0 ? 2 * cutHz / kFs : std::sin(2 * kPi * cutHz / kFs * t) / (kPi * t);
        const double wnd = 0.54 - 0.46 * std::cos(2 * kPi * i / (ntap - 1));
        h[(size_t)i] = sinc * wnd; s += h[(size_t)i];
    }
    for (double& v : h) v /= s;
}

void baseband1500(const float* x, size_t n, double fc, std::vector<cd>& z) {
    static const std::vector<double> h = [] { std::vector<double> t; lowpassTaps(t, 1350, 41); return t; }();
    std::vector<cd> m;
    mixDown(x, n, fc, m);
    z.assign(n, cd(0, 0));
    const int nt = (int)h.size();
    for (size_t i = (size_t)nt; i < n; i++) {
        cd a(0, 0);
        for (int k = 0; k < nt; k++) a += m[i - (size_t)k] * h[(size_t)k];
        z[i - (size_t)nt / 2] = a;
    }
}

// One turn (kTurn samples) of the squared output of baseband1500() at one centre frequency, summed as lineStat() does. The mixer's phase does not
// change the magnitude, so the low-pass turned to the centre frequency runs on the audio itself; its taps are symmetric, so the sums and the
// differences of the samples d before and after (even, odd: kHalf rows of kTurn) serve every frequency. gr, gi: the turned taps 0 .. kHalf
constexpr int kHalf = 20;
DECT2_SIMD_BODY void turn1800Body(const double* x, const double* even, const double* odd, const double* gr, const double* gi, const LineTable& line, double* sum) {
    double re[kTurn], im[kTurn], e[kTurn];
    for (int i = 0; i < kTurn; i++) { re[i] = gr[0] * x[i]; im[i] = 0; }
    for (int d = 0; d < kHalf; d += 4) {
        const double *a = even + d * kTurn, *b = odd + d * kTurn, *r = gr + d + 1, *q = gi + d + 1;
        for (int i = 0; i < kTurn; i++) re[i] += r[0] * a[i] + r[1] * a[i + kTurn] + r[2] * a[i + 2 * kTurn] + r[3] * a[i + 3 * kTurn];
        for (int i = 0; i < kTurn; i++) im[i] += q[0] * b[i] + q[1] * b[i + kTurn] + q[2] * b[i + 2 * kTurn] + q[3] * b[i + 3 * kTurn];
    }
    for (int i = 0; i < kTurn; i++) e[i] = re[i] * re[i] + im[i] * im[i];
    double s0[4] = {}, s1[4] = {}, s2[4] = {}, s3[4] = {};
    for (int i = 0; i < kTurn; i += 4) for (int l = 0; l < 4; l++) {
        const double v = e[i + l];
        s0[l] += v; s1[l] += v * v; s2[l] += v * line.c[i + l]; s3[l] += v * line.s[i + l];
    }
    for (int l = 0; l < 4; l++) { sum[0] += s0[l]; sum[1] += s1[l]; sum[2] += s2[l]; sum[3] += s3[l]; }
}
DECT2_AVX2_DISPATCH(void, turn1800, (const double* x, const double* even, const double* odd, const double* gr, const double* gi, const LineTable& line, double* sum), (x, even, odd, gr, gi, line, sum))

// The 1800 baud clock line at each centre frequency, over blocks of 2 s added as powers: a sender clock that is off by 50 ppm moves the symbols by
// a third of a symbol in 2 s (coherent over 10 s it would smear the line). from: at least kHalf samples in, and to as many before the end
std::vector<double> blockLines(const float* x, const std::vector<double>& fcs, size_t from, size_t to) {
    static const LineTable line(1800);
    std::vector<double> h;
    lowpassTaps(h, 1350, 2 * kHalf + 1);
    const size_t nf = fcs.size(), B = (size_t)(2 * kFs);   // 200 turns
    std::vector<double> gr(nf * (kHalf + 1)), gi(nf * (kHalf + 1));
    for (size_t f = 0; f < nf; f++) for (int d = 0; d <= kHalf; d++) {
        const double a = 2 * kPi * fcs[f] / kFs * d;
        gr[f * (kHalf + 1) + (size_t)d] = h[(size_t)(kHalf + d)] * std::cos(a); gi[f * (kHalf + 1) + (size_t)d] = h[(size_t)(kHalf + d)] * std::sin(a);
    }
    std::vector<double> num(nf, 0.0), den(nf, 0.0), sum(nf * 4);
    double mid[kTurn];
    std::vector<double> even(kHalf * kTurn), odd(kHalf * kTurn);
    for (size_t b0 = from; b0 + B <= to; b0 += B) {
        std::fill(sum.begin(), sum.end(), 0.0);
        for (size_t t = b0; t < b0 + B; t += kTurn) {
            const float* p = x + t;
            for (int i = 0; i < kTurn; i++) mid[i] = p[i];
            for (int d = 1; d <= kHalf; d++) for (int i = 0; i < kTurn; i++) {
                even[(size_t)((d - 1) * kTurn + i)] = (double)p[i + d] + (double)p[i - d];
                odd[(size_t)((d - 1) * kTurn + i)] = (double)p[i + d] - (double)p[i - d];
            }
            for (size_t f = 0; f < nf; f++) turn1800(mid, even.data(), odd.data(), &gr[f * (kHalf + 1)], &gi[f * (kHalf + 1)], line, &sum[f * 4]);
        }
        for (size_t f = 0; f < nf; f++) {
            const double* v = &sum[f * 4];
            const double var = v[1] - v[0] * v[0] / (double)B, line2 = v[2] * v[2] + v[3] * v[3];   // whole turns: the mean adds nothing to the line
            if (var > 1e-30 && line2 > 0) { num[f] += line2; den[f] += var; }
        }
    }
    for (size_t f = 0; f < nf; f++) num[f] = den[f] > 0 ? num[f] / den[f] : 0;
    return num;
}

bool analyse1800(const float* x, size_t n, Analysis& out) {
    const size_t N = std::min<size_t>(n, (size_t)(10 * kFs));
    const float* xs = x + (n - N);
    const double baud = 1800;
    double bestDb = -1e9, bestF = 1500;
    std::vector<cd> z;
    std::vector<double> e(N);
    {
        std::vector<double> fcs;
        for (double fc = 1220; fc <= 1780; fc += 20) fcs.push_back(fc);
        const std::vector<double> li = blockLines(xs, fcs, 64, N - 64);
        for (size_t f = 0; f < fcs.size(); f++) if (const double db = toDb(li[f]); db > bestDb) { bestDb = db; bestF = fcs[f]; }
    }
    if (bestDb < 9) return false;   // 2 s blocks added as powers: noise alone stays below about 5 dB
    // refine the centre: maximize the 4th/2nd order spectral purity later; the clock line is flat in fc, so use 1500 +- offset from the band edges
    // measure the power spectrum edges of the band around bestF
    baseband1500(xs, N, bestF, z);
    for (size_t i = 0; i < N; i++) e[i] = std::norm(z[i]);
    cd ph;
    lineStat(e, baud, &ph, 64, N - 64);
    const double tau = -std::arg(ph) / (2 * kPi) * (kFs / baud);   // envelope maximum
    const double sps = kFs / baud;
    // symbol samples by linear interpolation of the filtered baseband
    std::vector<cd> s;
    for (double t = tau + sps * 8; t + 2 < (double)N - 64; t += sps) {
        const long i = (long)std::floor(t);
        const double f = t - (double)i;
        s.push_back(z[(size_t)i] * (1 - f) + z[(size_t)i + 1] * f);
    }
    if (s.size() < 500) return false;
    double pw = 0;
    for (auto& v : s) pw += std::norm(v);
    pw /= (double)s.size();
    for (auto& v : s) v /= std::sqrt(pw);
    // power-law lines: the m-th power of a PSK signal has a spectral line at m times the carrier error; its height tells the order
    auto peakM = [&](int m, double* fOut) {
        size_t nf = 1;
        while (nf < s.size() * 2) nf <<= 1;
        std::vector<cd> v(nf, cd(0, 0));
        for (size_t k = 0; k < s.size(); k++) { cd q(1, 0); for (int i = 0; i < m; i++) q *= s[k]; v[k] = q; }
        fftInPlace(v);
        size_t bi = 0; double bv = 0;
        for (size_t i = 0; i < nf; i++) { const double a2 = std::norm(v[i]); if (a2 > bv) { bv = a2; bi = i; } }
        double fr = (double)bi / (double)nf;
        if (fr > 0.5) fr -= 1.0;
        if (fOut) *fOut = fr / m;     // cycles per symbol of the carrier error
        return std::sqrt(bv) / (double)s.size();
    };
    double f2 = 0, f4 = 0, f8 = 0;
    const double p2 = peakM(2, &f2), p4 = peakM(4, &f4), p8 = peakM(8, &f8);
    // constant modulus (PSK) or not (QAM): the spread of the symbol power
    double m2 = 0, m4 = 0;
    for (auto& q : s) { const double e2 = std::norm(q); m2 += e2; m4 += e2 * e2; }
    m2 /= (double)s.size(); m4 /= (double)s.size();
    const double cv = m4 / (m2 * m2) - 1.0;
    int con = 0;
    double fOff = 0;
    if (p2 > 0.5) { con = 2; fOff = f2; }
    else if (p4 > 0.7 && cv < 0.28) { con = 4; fOff = f4; }
    else if (p8 > 0.5 && p4 < 0.3 && cv < 0.28) { con = 8; fOff = f8; }
    else if (cv >= 0.28) { con = 16; fOff = f4; }   // QAM (16 or 32 points): not told apart here
    Analysis a;
    a.found = true; a.variant = 4; a.baud = baud; a.nCarriers = 1;
    for (size_t i = s.size() - std::min(s.size(), kPactorHfSymbolPts); i < s.size(); i++) a.points.emplace_back((float)s[i].real(), (float)s[i].imag());
    a.centreHz = bestF + fOff * baud;
    a.bwHz = 2400; a.lineDb = bestDb; a.snrDb = bestDb;
    a.constellation = con; a.symbols = s.size();
    a.lengthSec = (double)N / kFs;
    char b[160];
    snprintf(b, sizeof b, "1800 baud clock line %.1f dB; symbol power lines p2 %.2f p4 %.2f p8 %.2f, modulus spread %.2f", bestDb, p2, p4, p8, cv);
    a.note = b;
    out = std::move(a);
    return true;
}

} // namespace

Analysis analyse(const float* x, size_t n, int variant) {
    Analysis res;
    if (n < (size_t)(2 * kFs)) return res;
    if (variant == 4) { analyse1800(x, n, res); return res; }
    if (variant == 0) {   // the 1800 baud single carrier has a clock line that the 100 baud signals do not: try it first
        Analysis a4;
        if (analyse1800(x, n, a4) && a4.lineDb > 12) return a4;
    }
    Analysis a;
    if (analyse100(x, n, variant, a)) res = std::move(a);
    return res;
}

}} // namespace dect2::pactorhf
