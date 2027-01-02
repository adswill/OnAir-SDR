// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// FY-3 AHRPT and MPT receivers (see fy3_rx.h). The demodulator follows hrpt_rx.cpp (itself the Meteor LRPT one) with the changes for this signal:
// a symbol rate search, a matched filter that runs only at the two strobes of a symbol (dsp/strobe_bank.h) with loops that work on blocks of symbols, a soft-decision carrier detector with a narrowing loop, soft symbols scaled by a slow level, and the two-rail code.
// The channel coding and the instrument frame layouts follow the open FY-3 decoders (SatDump's fengyun3 plug-in, GPL-3.0-or-later); see THIRD_PARTY.md.
#include "dect2/common/bits.h"
#include "dect2/dsp/window_table.h"
#include "dect2/fy3/fy3_rx.h"
#include "dect2/fy3/fy3_proto.h"
#include "dect2/meteor/meteor_proto.h"
#include "dect2/dsp/dsp_compat.h"
#include "dect2/dsp/fast_sincos.h"
#include "dect2/dsp/simd.h"
#include "dect2/dsp/strobe_bank.h"
#include "dect2/dsp/viterbi27_block.h"
#include "dect2/common/mathconst.h"
#include "dect2/dsp/scalar_math.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <complex>
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <mutex>
#include <new>
#include <vector>

namespace dect2 {

namespace {

using dect2::math::kPi;
constexpr double kPubSec = 0.25;
constexpr int kChunk = 4096;            // input samples worked on at a time
constexpr int kAcqLog2 = 10, kAcqN = 1 << kAcqLog2, kAcqBlocks = 48;
constexpr int kRateLog2 = 14, kRateN = 1 << kRateLog2, kRateBlocks = 96;
constexpr int kWideLog2 = 13, kWideN = 1 << kWideLog2, kWideBlocks = 40;
constexpr int kSearchSyms = 40000;      // symbols the code search looks at
// No signal: the receiver rests. A look at a short block of the input every kLookEvery seconds decides whether anything else runs.
constexpr double kLookEvery = 0.06, kLookSyms = 5000;   // s; symbols of a look at the least
constexpr int kLooksAtOnce = 6;         // looks without a pause at the start and after a loss of sync: one alone may fall on an impulse
constexpr float kLookClip = 4;          // no sample of a look counts more than this times the median amplitude
constexpr float kBinClip = 16;          // and no bin of its spectrum more than this times the level around it: a signal is flat there and stays as it is, a steady carrier goes
constexpr double kLookLine = 20;        // a line this far over the bins around it is a signal
constexpr double kGiveUp = 4, kGiveUpKnown = 1;   // s awake without a frame: rest again (known: at the symbol rate and carrier of the last frames)
constexpr double kSearchHzLband = 75000; // coarse carrier search range (L-band Doppler is up to about +-40 kHz)

double rrcTap(double t, double a) {     // t in symbols
    if (std::fabs(t) < 1e-9) return 1 - a + 4 * a / kPi;
    if (std::fabs(std::fabs(t) - 1 / (4 * a)) < 1e-9)
        return a / std::sqrt(2.0) * ((1 + 2 / kPi) * std::sin(kPi / (4 * a)) + (1 - 2 / kPi) * std::cos(kPi / (4 * a)));
    return (std::sin(kPi * t * (1 - a)) + 4 * a * t * std::cos(kPi * t * (1 + a))) / (kPi * t * (1 - 16 * a * a * t * t));
}

// Buffers of the FFT begin on 64 bytes: Apple's FFT rounds in another order when they lie on 16 (what malloc gives now and then), and the same
// signal then gave another carrier in the last digits, and near the threshold other frames, from one run to the next.
template<class T> struct OnLine {
    using value_type = T;
    OnLine() = default;
    template<class U> OnLine(const OnLine<U>&) {}
    T* allocate(size_t n) { return static_cast<T*>(::operator new(n * sizeof(T), std::align_val_t(64))); }
    void deallocate(T* p, size_t) { ::operator delete(p, std::align_val_t(64)); }
    template<class U> bool operator==(const OnLine<U>&) const { return true; }
};
using FftBuf = std::vector<float, OnLine<float>>;

struct Fir {   // decimating FIR on a doubled ring, real and imaginary parts apart and the taps padded to 8 so the loop vectorizes
    std::vector<float> h, bre, bim;
    int n = 1, np = 8, pos = 0, d = 1, ph = 0;
    void init(const std::vector<float>& taps, int dec) {
        n = (int)taps.size(); np = (n + 7) / 8 * 8;
        h.assign((size_t)np, 0.f);
        for (int i = 0; i < n; i++) h[(size_t)i] = taps[(size_t)i];
        bre.assign(2 * (size_t)np, 0.f); bim.assign(2 * (size_t)np, 0.f);
        d = dec; pos = 0; ph = 0;
    }
    bool push(cf32 x, cf32& y) {
        bre[(size_t)pos] = bre[(size_t)(pos + np)] = x.real();
        bim[(size_t)pos] = bim[(size_t)(pos + np)] = x.imag();
        pos = pos + 1 == np ? 0 : pos + 1;
        if (++ph < d) return false;
        ph = 0;
        const float* br = &bre[(size_t)pos];
        const float* bi = &bim[(size_t)pos];
        Vec8f ar = {}, ai = {};
        for (int i = 0; i < np; i += 8) { Vec8f p, q, w; DECT2_VEC_LOAD(p, br + i); DECT2_VEC_LOAD(q, bi + i); DECT2_VEC_LOAD(w, &h[(size_t)i]); ar += p * w; ai += q * w; }
        float re = 0, im = 0;
        for (int k = 0; k < 8; k++) { re += ar[k]; im += ai[k]; }
        y = cf32(re, im);
        return true;
    }
};

// Interpolation by two for a signal sampled at less than 2.8 samples a symbol: every input sample is followed by the value half a sample later
// (a windowed sinc over 32 samples); the even outputs are the input itself, so the cost is one 32 tap filter a sample.
struct Interp2 {
    static constexpr int L = 16;
    float g[2 * L] = {};
    std::vector<float> bre, bim;
    int pos = 0;
    void init() {
        double sum = 0;
        for (int k = 0; k < 2 * L; k++) {
            const double d = (L - 0.5) - k, r = d / L;
            const double w = 0.42 + 0.5 * std::cos(kPi * r) + 0.08 * std::cos(2 * kPi * r);
            g[k] = (float)(std::sin(kPi * d) / (kPi * d) * w); sum += g[k];
        }
        for (int k = 0; k < 2 * L; k++) g[k] = (float)(g[k] / sum);
        bre.assign(4 * L, 0.f); bim.assign(4 * L, 0.f); pos = 0;
    }
    void push(cf32 x, cf32& y0, cf32& y1) {
        bre[(size_t)pos] = bre[(size_t)(pos + 2 * L)] = x.real();
        bim[(size_t)pos] = bim[(size_t)(pos + 2 * L)] = x.imag();
        pos = pos + 1 == 2 * L ? 0 : pos + 1;
        const float* br = &bre[(size_t)pos];
        const float* bi = &bim[(size_t)pos];
        Vec8f ar = {}, ai = {};
        for (int i = 0; i < 2 * L; i += 8) { Vec8f p, q, w; DECT2_VEC_LOAD(p, br + i); DECT2_VEC_LOAD(q, bi + i); DECT2_VEC_LOAD(w, g + i); ar += p * w; ai += q * w; }
        float re = 0, im = 0;
        for (int k = 0; k < 8; k++) { re += ar[k]; im += ai[k]; }
        y0 = cf32(br[L - 1], bi[L - 1]);
        y1 = cf32(re, im);
    }
};

inline float fastTanh(float x) {   // x (27 + x^2) / (27 + 9 x^2) is within 2% of tanh up to |x| = 3; there it is 1
    x = x > 3.f ? 3.f : x; x = x < -3.f ? -3.f : x;
    const float x2 = x * x;
    return x * (27.f + x2) / (27.f + 9.f * x2);
}

struct Cand { double rs, alpha; };
// AHRPT: FY-3A / B 1704.5 MHz 2.8 Msym/s, FY-3C 1701.4 MHz 2.6, FY-3G X-band 6, FY-3D 30, FY-3E / F / H 38.4. MPT: 18.7 Msym/s
const Cand kAhrptCands[] = {{2.6e6, 0.5}, {2.8e6, 0.5}, {6e6, 0.35}, {30e6, 0.35}, {38.4e6, 0.35}};
const Cand kMptCands[] = {{18.7e6, 0.5}};

// The matched filter for a signal that is wider than the sample rate (MPT at 20 Msps): the root raised cosine up to the edge of the band and
// nothing beyond it. Values every 1 / kPhases of a sample from the middle on, t = 0 .. half.
std::vector<float> bandLimitedRrc(double sps, double a, int half) {
    constexpr int kP = dsp::StrobeBank::kPhases, kF = 256;
    constexpr double e1 = 0.47, e2 = 0.53;
    const double f1 = (1 - a) / (2 * sps), f2 = (1 + a) / (2 * sps), top = std::min(f2, e2);
    std::vector<float> h((size_t)(half * kP + 1));
    std::vector<double> g((size_t)kF);
    for (int j = 0; j < kF; j++) {
        const double f = (j + 0.5) * top / kF;
        g[(size_t)j] = (f <= f1 ? 1.0 : std::cos(kPi / 2 * (f - f1) / (f2 - f1))) * (f <= e1 ? 1.0 : 0.5 + 0.5 * std::cos(kPi * (f - e1) / (e2 - e1)));
    }
    for (size_t i = 0; i < h.size(); i++) {
        const double t = (double)i / kP, w = 2 * kPi * t * top / kF, c2 = 2 * std::cos(w);
        double c = std::cos(w / 2), before = c, sum = 0;   // cos at -w/2 is the same
        for (int j = 0; j < kF; j++) { sum += g[(size_t)j] * c; const double nx = c2 * c - before; before = c; c = nx; }
        h[i] = (float)(sum * (0.54 + 0.46 * std::cos(kPi * t / half)));
    }
    return h;
}

// Where in the 64 bits of w (after the bits of before; the newest is bit 0) a sync word ends with at most 4 bits wrong, or all but 4: 64 places
// at once, the wrong bits counted in six bit planes.
uint64_t asmHits(uint64_t before, uint64_t w) {
    uint64_t n[6] = {};
    for (int j = 0; j < 32; j++) {
        uint64_t c = (j ? w >> j | before << (64 - j) : w) ^ ((meteor::kAsm >> j & 1) ? ~0ull : 0ull);
        for (int b = 0; b < 6 && (b == 0 || ((j + 1) >> b)); b++) { const uint64_t t = n[b] & c; n[b] ^= c; c = t; }
    }
    const uint64_t few = ~(n[5] | n[4] | n[3]) & ~(n[2] & (n[1] | n[0]));
    const uint64_t many = n[5] | (n[4] & n[3] & n[2]);
    return few | many;
}
// abcd... -> 0a0b0c0d...
inline uint64_t spreadBits(uint32_t v) {
    uint64_t x = v;
    x = (x | x << 16) & 0x0000FFFF0000FFFFull; x = (x | x << 8) & 0x00FF00FF00FF00FFull; x = (x | x << 4) & 0x0F0F0F0F0F0F0F0Full;
    x = (x | x << 2) & 0x3333333333333333ull; x = (x | x << 1) & 0x5555555555555555ull;
    return x;
}

constexpr uint32_t kAsm = meteor::kAsm;

// The settled receiver's block of symbols: 16 strobes on the symbols and 16 before them, all with the clock and the
// carrier as they are at the block's start. The even symbols come first in the arrays, then the odd ones.
constexpr int kSettled = 16, kPairs = kSettled / 2;
struct SettledIn {
    const float* taps; const float* x;   // the filter bank; the first sample under the filter at position 0
    int floats;                          // of one set of taps
    int64_t at, step;                    // the first symbol and the distance to the next: 1/128 of a sample, 32 more bits below
    float re, im, stepRe, stepIm;        // the carrier's turn at the first symbol, and from one to the next
    float gain, conf, soft;
    float lastRe, lastIm;                // the symbol before the first, as it came out of the filter
};
struct SettledOut { float i[kSettled], q[kSettled]; int si[kSettled], sq[kSettled]; float carrier, clock, mag, lock, p1, p2; };

template<class V> DECT2_SIMD_BODY void strobeOf(const SettledIn& s, int64_t at, float& re, float& im) {
    typedef float V4 __attribute__((vector_size(16)));
    constexpr int L = (int)(sizeof(V) / 4);
    const float* x = s.x + 2 * (at >> 39);
    const float* h = s.taps + (at >> 32 & (dsp::StrobeBank::kPhases - 1)) * s.floats;
    V a = {}, b = {}, u, v, g, w;
    int k = 0;
    for (; k + 2 * L <= s.floats; k += 2 * L) {
        std::memcpy(&u, x + k, sizeof u); std::memcpy(&v, x + k + L, sizeof v); std::memcpy(&g, h + k, sizeof g); std::memcpy(&w, h + k + L, sizeof w);
        a += u * g; b += v * w;
    }
    if (k < s.floats) { std::memcpy(&u, x + k, sizeof u); std::memcpy(&g, h + k, sizeof g); a += u * g; }
    a += b;
    V4 t[L / 4], z;
    std::memcpy(t, &a, sizeof a);
    z = t[0];
    for (int j = 1; j < L / 4; j++) z += t[j];
    re = z[0] + z[2]; im = z[1] + z[3];
}

template<class V> DECT2_SIMD_BODY void getV(V& v, const float* p) { std::memcpy(&v, p, sizeof v); }
template<class V, class I> DECT2_SIMD_BODY void limV(V& v, float top) {
    const V t = V{} + top;
    const I over = v > t, under = v < -t;
    v = (V)((over & (I)t) | (under & (I)-t) | (~(over | under) & (I)v));
}
template<class V, class I> DECT2_SIMD_BODY void absV(V& v) { v = (V)((I)v & 0x7FFFFFFF); }
template<class V, class I> DECT2_SIMD_BODY void tanhV(V& v) { limV<V, I>(v, 3.f); const V x2 = v * v; v = v * (27.f + x2) / (27.f + 9.f * x2); }
template<class V, class I> DECT2_SIMD_BODY void roundV(const V& v, int* o) {
    V a = v;
    limV<V, I>(a, 127.f);
    a += (V)(((I)a & (I)(V{} - 0.f)) | (I)(V{} + 0.5f));
    const I n = __builtin_convertvector(a, I);
    std::memcpy(o, &n, sizeof n);
}
template<class V> DECT2_SIMD_BODY float sumV(const V& v) { float t = 0; for (int k = 0; k < (int)(sizeof(V) / 4); k++) t += v[k]; return t; }

template<class V, class I> DECT2_SIMD_BODY void settledBody(const SettledIn& s, SettledOut& o) {
    constexpr int L = (int)(sizeof(V) / 4);
    float yr[kSettled], yi[kSettled], mr[kPairs], mi[kPairs], nr[kPairs], ni[kPairs];   // m: between an even symbol and the odd one after it; n: between it and the odd one before
    const int64_t half = int64_t(1) << 31, at = s.at + half, mid = at + s.step / 2;
    for (int j = 0; j < kPairs; j++) {
        const int64_t t = 2 * j * s.step;
        strobeOf<V>(s, at + t, yr[j], yi[j]); strobeOf<V>(s, at + t + s.step, yr[j + kPairs], yi[j + kPairs]);
        strobeOf<V>(s, mid + t, mr[j], mi[j]);
        strobeOf<V>(s, mid + t - s.step, nr[j], ni[j]);
    }
    // the turns of the first lanes, then on by L pairs a round
    float c[kSettled], d[kSettled];
    float tr = s.re, ti = s.im;
    const float sr2 = s.stepRe * s.stepRe - s.stepIm * s.stepIm, si2 = 2 * s.stepRe * s.stepIm;
    float jr = 1, ji = 0;
    for (int k = 0; k < L; k++) {
        c[k] = tr; d[k] = ti; c[k + L] = tr * s.stepRe - ti * s.stepIm; d[k + L] = tr * s.stepIm + ti * s.stepRe;
        const float t = tr * sr2 - ti * si2; ti = tr * si2 + ti * sr2; tr = t;
        const float u = jr * sr2 - ji * si2; ji = jr * si2 + ji * sr2; jr = u;
    }
    V eC = {}, eT = {}, mag = {}, lk = {}, p1 = {}, p2 = {};
    const V g = V{} + s.gain, g2 = V{} + s.gain * s.gain, conf = V{} + s.conf, soft = V{} + s.soft;
    for (int part = 0; part < 2; part++) {
        V wr, wi;
        getV(wr, c + part * L); getV(wi, d + part * L);
        for (int k = 0; k < kPairs; k += L) {
            const int n = part * kPairs + k;
            V a, b;
            getV(a, yr + n); getV(b, yi + n);
            const V i = a * wr - b * wi, q = a * wi + b * wr, t = wr * jr - wi * ji;
            std::memcpy(o.i + n, &i, sizeof i); std::memcpy(o.q + n, &q, sizeof q);
            wi = wr * ji + wi * jr; wr = t;
            const V x = i * g, y = q * g;
            V hx = conf * x, hy = conf * y, ax = i, ay = q;
            tanhV<V, I>(hx); tanhV<V, I>(hy);
            V e = hx * y - hy * x;
            limV<V, I>(e, 1.f);
            eC += e;
            absV<V, I>(ax); absV<V, I>(ay);
            mag += ax + ay;
            const V ii = x * x, qq = y * y, r2 = ii + qq + 1e-9f, f = ii - qq, m = r2 * 0.5f;
            lk += (4.f * ii * qq - f * f) / (r2 * r2);
            p1 += m; p2 += m * m;
            roundV<V, I>(i * soft, o.si + n); roundV<V, I>(q * soft, o.sq + n);
        }
    }
    // The clock's error does not depend on the carrier's phase: the strobes as they come out of the filter do. Every transition counts: the
    // errors of neighbours that come from the data cancel, and a clock that looks at every second one slips near the threshold.
    // That goes for the one across the edge of two blocks too: without it the clock was unsteady enough to cost frames near the threshold.
    float before[2 * kPairs];
    before[0] = s.lastRe; before[kPairs] = s.lastIm;
    std::memcpy(before + 1, yr + kPairs, (kPairs - 1) * sizeof(float)); std::memcpy(before + kPairs + 1, yi + kPairs, (kPairs - 1) * sizeof(float));
    for (int k = 0; k < kPairs; k += L) {
        V a, b, u, v, m, n;
        getV(a, yr + k); getV(b, yi + k); getV(u, yr + kPairs + k); getV(v, yi + kPairs + k); getV(m, mr + k); getV(n, mi + k);
        V e = ((a - u) * m + (b - v) * n) * g2;
        limV<V, I>(e, 1.f);
        eT += e;
        getV(u, before + k); getV(v, before + kPairs + k); getV(m, nr + k); getV(n, ni + k);
        e = ((u - a) * m + (v - b) * n) * g2;
        limV<V, I>(e, 1.f);
        eT += e;
    }
    o.carrier = sumV(eC); o.clock = sumV(eT); o.mag = 0.5f * sumV(mag); o.lock = sumV(lk); o.p1 = sumV(p1); o.p2 = sumV(p2);
}
// Eight lanes only where the processor has them: GCC takes vectors of eight apart lane by lane elsewhere
#if defined(DECT2_X86_DISPATCH)
DECT2_AVX2_TARGET void settledAvx2(const SettledIn& s, SettledOut& o) {
    typedef float V __attribute__((vector_size(32)));
    typedef int I __attribute__((vector_size(32)));
    settledBody<V, I>(s, o);
}
#endif
void settled(const SettledIn& s, SettledOut& o) {
#if defined(DECT2_X86_DISPATCH)
    if (cpuHasAvx2()) { settledAvx2(s, o); return; }
#endif
    typedef float V __attribute__((vector_size(16)));
    typedef int I __attribute__((vector_size(16)));
    settledBody<V, I>(s, o);
}

} // namespace

double fy3MinSampleRate(double rs, double alpha) { return rs * (1 + alpha) * 1.04; }
static double workRate(double rs) { return rs * 1.06; }   // below the full width of the signal the skirts are cut; the receiver still runs from here up

int fy3Candidates(int product, double rate, double* rs, double* alpha, int max) {
    const Cand* c = product ? kMptCands : kAhrptCands;
    const int n = product ? 1 : 5;
    int k = 0;
    for (int i = 0; i < n && k < max; i++)
        if (rate >= workRate(c[i].rs)) { rs[k] = c[i].rs; alpha[k] = c[i].alpha; k++; }
    return k;
}

const Fy3Preset* fy3Presets(int product, int& count) {
    static const Fy3Preset a[] = {
        {"1701.400 FY-3C AHRPT (2.6 Msym/s)", 1701.4, 2.6e6, 0.5, 0, "FY-3C"},
        {"1704.500 FY-3A / FY-3B AHRPT (2.8 Msym/s)", 1704.5, 2.8e6, 0.5, 0, "FY-3A, FY-3B"},
        {"7790 FY-3G (6 Msym/s, X-band, needs a down-converter)", 7790.0, 6e6, 0.35, 0, "FY-3G"},
        {"7820 FY-3D (30 Msym/s, X-band, needs a down-converter and 40 Msps)", 7820.0, 30e6, 0.35, 0, "FY-3D"},
        {"7790 FY-3F (38.4 Msym/s, X-band)", 7790.0, 38.4e6, 0.35, 0, "FY-3F"},
        {"7860 FY-3E / FY-3H (38.4 Msym/s, X-band)", 7860.0, 38.4e6, 0.35, 0, "FY-3E, FY-3H"}};
    static const Fy3Preset m[] = {
        {"7750 FY-3A / FY-3B MPT (18.7 Msym/s, X-band, needs a down-converter and 28 Msps)", 7750.0, 18.7e6, 0.5, 1, "FY-3A, FY-3B"},
        {"7780 FY-3C MPT (18.7 Msym/s, X-band)", 7780.0, 18.7e6, 0.5, 1, "FY-3C"}};
    count = product ? 2 : 6;
    return product ? m : a;
}

ModeTuning fy3AhrptTuning() {
    ModeTuning t;
    t.stdMode = 237; t.id = "fy3ahrpt"; t.name = "FY-3 AHRPT";
    t.minMhz = 1690; t.maxMhz = 1710; t.defMhz = 1701.4;
    t.sampleRate = 6e6; t.basebandHz = 0; t.bandwidthMhz = 4.5;
    t.minSampleRate = 4e6;
    t.tuneOffsetHz = 0;
    return t;
}
ModeTuning fy3MptTuning() {
    ModeTuning t;
    t.stdMode = 238; t.id = "fy3mpt"; t.name = "FY-3 MPT";
    t.minMhz = 7700; t.maxMhz = 7850; t.defMhz = 7750;
    t.sampleRate = 20e6; t.basebandHz = 0; t.bandwidthMhz = 28;
    t.minSampleRate = 20e6;
    t.tuneOffsetHz = 0;
    return t;
}

struct Fy3Receiver::Impl {
    const int prod;
    std::mutex mu;
    std::atomic<bool> resetReq{true}, clearReq{false};
    std::atomic<int> presetSet{0};
    double rateSet = 0, offsetSet = 0, rsSet = 0, alphaSet = 0;
    std::function<void(const std::string&)> log;

    // run settings
    double rate = 0, offset = 0;
    int presetRun = 0, autoIdx = 0;
    double rsUser = 0, alphaUser = 0;
    double rs = 2.6e6, alpha = 0.5, rsMeasured = 0;
    int stage = 0;                       // 0 measure the symbol rate, 1 carrier search, 2 tracking

    // front end
    dsp::BlockMixer mixer;
    double coarseHz = 0;
    double dcRe = 0, dcIm = 0;
    int dec = 1, up = 1;
    double fd = 0, sps = 4, rateEff = 0;
    Interp2 upf;
    Fir lpf;
    std::vector<cf32> mixed;
    dsp::StrobeBank bank;
    std::vector<cf32> buf;               // the samples the clock has not passed yet, with the filter's reach before them
    double tau = 0, spsEst = 4;          // where in buf the next symbol is, samples a symbol
    double pulled = 0;                   // how far recentre() has moved coarseHz from the carrier that was found, or that gave the last frames (radians a symbol)
    double theta = 0, omega = 0;
    double lalpha = 0, lbeta = 0, kp = 0, ki = 0;
    float amp = 0.1f, ampSlow = 0.1f;
    float prevI = 0, prevQ = 0;
    int64_t nSym = 0, symAbs = 0;
    int loopStage = 0;
    double dbgE = 0; int64_t dbgN = 0;
    const bool kDebug = getenv("FY3_DEBUG") != nullptr;
    const bool kDebug2 = getenv("FY3_DEBUG2") != nullptr;   // the angle error print (an atan2 a symbol: only when asked for)
    float lockAvg = 0, m2 = 0, m4 = 0, snrLin = 1;
    float iqRate = 2e-5f;
    float iqZr = 0, iqZi = 0, iqPf = 0, iqWr = 0, iqWi = 0, iqInv = 1;   // blind IQ correction: E[y^2] / E[|y|^2]
    // wide carrier search: where in the whole capture the signal sits (the capture may be much wider than the signal, and the signal anywhere in it)
    bool wideOn = false;
    FftBuf wRe, wIm;
    std::vector<float> wpsd;
    int wFill = 0, wBlocks = 0;
    // rate estimate and coarse carrier
    FftBuf acqRe, acqIm;
    std::vector<float> psd;
    int acqFill = 0, acqBlocks = 0;
    bool coarseDone = false;
    FftBuf rtRe, rtIm;
    std::vector<float> rpsd;
    int rtFill = 0, rtBlocks = 0;
    double rtMean = 0;

    // code search and the live chain
    std::vector<int8_t> sbI, sbQ;
    int64_t bufStartAbs = 0;
    int64_t holdSyms = 0;
    bool railLocked = false;
    int rail_a = 0, rail_t[2] = {0, 0}, hyp = 0;
    int phaseAbs = 0;
    static constexpr int kLive = 256;    // symbols that go to the decoders together
    int8_t live[2][kLive];
    int nLive = 0;
    bool liveStarted = false;            // the first symbol of a pair (AHRPT: of a group of the puncturing) has come
    dsp::BlockViterbi27 vit[2];
    std::vector<uint64_t> bitsLive[2];
    uint32_t sr = 0;
    bool inFrame = false, inv = false, frameLock = false;
    int frameBits = 0, misses = 0;
    uint8_t frame[meteor::kCodedBytes];
    int64_t sinceFrame = 0;
    double lastGoodSec = -1e9, lastAsmSec = -1e9, startSec = 0, railSec = -1e9;
    float railQ[2] = {};

    // instruments
    struct Stream {
        std::unique_ptr<fy3::FrameSync> sync;
        std::unique_ptr<fy3::MersiReader> mersi;
        int64_t lastCounter = -1;
        meteor::PacketDemux demux;
    };
    std::map<int, Stream> streams;       // by virtual channel
    struct ImgState {
        Fy3Image img;
        bool open = false;
        int keep = 0;
        bool haveT = false;
        double t0 = 0;
        int lastSeg = -1;
        bool haveLine = false;
        uint32_t lastMs = 0, lastDay = 0;
        int lastIdx = 0;
    };
    std::map<int, ImgState> imgs;        // by instrument
    uint64_t imgId = 0;
    bool imgDirty = false;
    std::map<int, Fy3InstStat> instStat;

    // telemetry
    Fy3Telemetry tel, pub;
    uint64_t seq = 0;
    int64_t nIn = 0;
    // rest: a look at a block of input now and then, the rest goes by
    bool resting = true;
    std::vector<cf32> hold;              // the input of the next look
    size_t lookLen = 0;
    int looksAtOnce = 0;
    int64_t idleLeft = 0;                // input samples to let go by until then
    uint64_t idleTotal = 0;              // input samples nothing has looked at (tests)
    FftBuf lookRe, lookIm, lineRe, lineIm;
    std::vector<float> lookPow;
    double wokeSec = 0;
    int searches = 0;                    // for the code, since then
    bool known = false;                  // rs, alpha and goodHz gave frames: the next wake starts from them
    double goodHz = 0;                   // the carrier at the last good frame, against offset: the loops wander on the noise after it
    double nextReport = 0, power = 0;
    int64_t nPower = 0;
    std::vector<std::pair<float, float>> constel;
    size_t constelPos = 0;

    explicit Impl(int p) : prod(p) {}

    double nowSec() const { return rate > 0 ? (double)nIn / rate : 0; }
    void say(const std::string& s) { if (log) log(std::string(prod ? "FY-3 MPT: " : "FY-3 AHRPT: ") + s); }

    // --- set-up ---------------------------------------------------------------------------------------------------------------------
    // The symbol rate and roll-off to run: a user rate, a preset, or the first candidate that fits (the measured one replaces it in stage 0).
    void pickRate() {
        if (rsUser > 0) {
            rs = rsUser;
            alpha = alphaUser > 0 ? alphaUser : (rs < 10e6 ? 0.5 : 0.35);
            int n; const Fy3Preset* p = fy3Presets(prod, n);
            for (int i = 0; i < n; i++) if (std::fabs(p[i].symbolRate - rs) < 0.01 * rs) { alpha = alphaUser > 0 ? alphaUser : p[i].rolloff; break; }
        } else if (presetRun > 0) {
            int n; const Fy3Preset* p = fy3Presets(prod, n);
            const Fy3Preset& q = p[std::clamp(presetRun - 1, 0, n - 1)];
            rs = q.symbolRate; alpha = alphaUser > 0 ? alphaUser : q.rolloff;
        } else {
            double r[8], a[8];
            const int n = fy3Candidates(prod, rate, r, a, 8);
            if (n > 0) { rs = r[autoIdx % n]; alpha = alphaUser > 0 ? alphaUser : a[autoIdx % n]; }
            else { const Cand& c = prod ? kMptCands[0] : kAhrptCands[0]; rs = c.rs; alpha = c.alpha; }
        }
    }

    bool rateFits() const { return rate >= workRate(rs) - 1; }

    // Is the symbol rate to be measured (automatic, more than one candidate that fits, a sample rate that holds the envelope line)?
    bool wantRateSearch(double* maxRs) const {
        if (rsUser > 0 || presetRun > 0) return false;
        double r[8], a[8];
        const int n = fy3Candidates(prod, rate, r, a, 8);
        int ok = 0; double mx = 0;
        for (int i = 0; i < n; i++) if (rate >= 1.1 * r[i]) { ok++; mx = std::max(mx, r[i] * (1 + a[i])); }
        if (ok < 2 && prod == 1) return false;   // MPT has one rate: nothing to choose
        if (ok < 1) return false;
        if (maxRs) *maxRs = mx;
        return true;
    }

    void designFilters(double rsDesign, double alphaDesign) {
        // below 2.8 samples a symbol the timing interpolator is too coarse: the signal is first interpolated to twice the rate
        up = rate < 2.8 * rsDesign ? 2 : 1;
        rateEff = rate * up;
        if (up == 2) upf.init();
        dec = std::max(1, (int)std::floor(rateEff / (4 * rsDesign)));
        fd = rateEff / dec;
        sps = fd / rsDesign;
        const double bw1 = rsDesign * (1 + alphaDesign) / 2;
        const double df = std::max(fd - 2 * bw1, 0.2 * fd);
        int n = 2 * (int)std::ceil(3.5 * rateEff / df / 2) + 1;
        n = std::clamp(n, 9, 401);
        std::vector<float> h((size_t)n);
        double sum = 0;
        const double fc = (fd / 2) / rateEff;
        for (int i = 0; i < n; i++) {
            const double t = i - (n - 1) / 2.0;
            const double w = 0.54 - 0.46 * std::cos(2 * kPi * i / (n - 1));
            const double s = std::fabs(t) < 1e-9 ? 2 * fc : std::sin(2 * kPi * fc * t) / (kPi * t);
            h[(size_t)i] = (float)(s * w); sum += s * w;
        }
        for (auto& v : h) v = (float)(v / sum);
        if (dec == 1) h.assign(1, 1.f);
        lpf.init(h, dec);
    }

    void initDemod() {
        if (rate <= 0) return;
        double mx = 0;
        const bool search = stage == 0 && wantRateSearch(&mx);
        if (stage == 0 && !search) stage = 1;
        if (search) {
            designFilters(mx / 1.25, 0.25);   // a filter that passes the widest candidate
            rtRe.assign(kRateN, 0); rtIm.assign(kRateN, 0); rpsd.assign(kRateN, 0);
            rtFill = 0; rtBlocks = 0; rtMean = 0;
        } else {
            designFilters(rs, alpha);
            // the clock and carrier loops take the samples as they come (no interpolation to twice the rate): the matched filter does it
            sps = (up == 2 ? rate : fd) / rs;
            if ((1 + alpha) / sps > 0.94) {
                constexpr int half = 12;
                const std::vector<float> h = bandLimitedRrc(sps, alpha, half);
                bank.design(half, [&](double t) { return (double)h[(size_t)std::lround(std::fabs(t) * dsp::StrobeBank::kPhases)]; });
            } else bank.design(((int)std::ceil(5 * sps) + 1) & ~1, [&](double t) { return rrcTap(t / sps, alpha); });
        }
        iqRate = 2e-5f * (float)up;
        startTracking();
        amp = 0; ampSlow = 0; prevI = prevQ = 0; nSym = 0; lockAvg = 0; m2 = m4 = 0; snrLin = 1;
        loopStage = 0;
        loopGains(0.02);
        coarseDone = false; acqFill = 0; acqBlocks = 0;
        acqRe.assign(kAcqN, 0); acqIm.assign(kAcqN, 0); psd.assign(kAcqN, 0);
        setMixer();
        resetChain();
        // when the capture is wider than the signal by more than the coarse search reaches, the signal is first looked for in the whole of it
        const double width = (rsDesignWide > 0 ? rsDesignWide : rs) * (1 + alpha);
        wideOn = rate > width + 0.5e6 && stage <= 1 && !wideDone;
        if (wideOn) { wRe.assign(kWideN, 0); wIm.assign(kWideN, 0); wpsd.assign(kWideN, 0); wFill = 0; wBlocks = 0; }
    }
    bool wideDone = false, wideUsed = false;
    double rsDesignWide = 0;

    void loopGains(double bn) {
        const double z = 0.707, th = bn / (z + 1 / (4 * z)), d = 1 + 2 * z * th + th * th;
        lalpha = 4 * z * th / d; lbeta = 4 * th * th / d;
        kp = (loopStage == 0 ? 0.02 : 0.006) * sps; ki = (loopStage == 0 ? 2e-5 : 2e-6) * sps;
    }
    void setMixer() { mixer.set(-2 * kPi * (offset + coarseHz) / rate); }
    void startTracking() {
        buf.assign((size_t)bank.half, cf32(0, 0));
        spsEst = sps; tau = bank.half + spsEst; theta = 0; omega = 0; pulled = 0;
    }

    void resetChain() {
        sbI.clear(); sbQ.clear(); sbI.reserve(kSearchSyms); sbQ.reserve(kSearchSyms);
        holdSyms = 0; railLocked = false; liveStarted = false; nLive = 0;
        for (int k = 0; k < 2; k++) { vit[k].reset(); bitsLive[k].clear(); }
        sr = 0; inFrame = false; frameLock = false; frameBits = 0; misses = 0; sinceFrame = 0;
        railQ[0] = railQ[1] = 0;
        tel.railLock = false; tel.railPhase[0] = tel.railPhase[1] = -1; tel.diffMode = -1;
    }

    void resetState() {
        { std::lock_guard<std::mutex> lk(mu); rate = rateSet; offset = offsetSet; rsUser = rsSet; alphaUser = alphaSet; }
        presetRun = presetSet.load();
        autoIdx = 0; rsMeasured = 0;
        stage = 0;
        pickRate();
        coarseHz = 0; wideDone = false; wideUsed = false; rsDesignWide = 0;
        mixer.ph = 0;
        dcRe = dcIm = 0; iqZr = iqZi = iqPf = iqWr = iqWi = 0; iqInv = 1;
        initDemod();
        known = false;
        rest();
        startSec = nowSec(); lastGoodSec = -1e9; lastAsmSec = -1e9;
        tel.satSetting = presetRun;
        tel.product = prod;
        if (rate > 0 && !rateFits()) say("the sample rate is too low for " + std::to_string(rs / 1e6) + " Msym/s: " + std::to_string(workRate(rs) / 1e6) + " Msps at the least, " + std::to_string(fy3MinSampleRate(rs, alpha) / 1e6) + " Msps for the whole signal");
    }

    // --- rest: is there a signal? ------------------------------------------------------------------------------------------------------
    // The rates to look for: the one in use when it is given or has given frames, else each candidate (2.6 and 2.8 Msym/s are one for a look)
    int lookRates(double* r, double* a) const {
        if (known || rsUser > 0 || presetRun > 0) { r[0] = rs; a[0] = alpha; return 1; }
        double cr[8], ca[8];
        const int n = fy3Candidates(prod, rate, cr, ca, 8);
        int m = 0;
        for (int i = 0; i < n; i++) if (m == 0 || cr[i] > 1.1 * r[m - 1]) { r[m] = cr[i]; a[m++] = ca[i]; }
        return m;
    }
    int lookLog2(double r) const {
        const double syms = rate < 1.5 * r ? 2 * kLookSyms : kLookSyms;   // a signal wider than the capture has a weaker line
        int k = 12;
        while (k < 18 && (double)(1 << k) < syms * rate / r) k++;
        return k;
    }
    void rest() {
        resting = true;
        double r[8], a[8];
        lookLen = 0;
        for (int i = lookRates(r, a); i-- > 0;) lookLen = std::max(lookLen, (size_t)1 << lookLog2(r[i]));
        hold.clear(); idleLeft = 0; looksAtOnce = kLooksAtOnce;
        coarseHz = known ? goodHz : 0; omega = 0; spsEst = sps; lockAvg = 0;
        constel.clear(); constelPos = 0;
        resetChain();
    }

    void wake() {
        resting = false; wokeSec = nowSec(); searches = 0;
        wideDone = known; wideUsed = false;
        if (!known) { stage = 0; coarseHz = 0; pickRate(); }
        initDemod();
        coarseDone = known;
    }

    // No sample counts more than a few times the median: an impulse must not hide a signal
    static void limit(float* re, float* im, int n) {
        float p[1024];
        const int step = n / 1024;
        for (int i = 0; i < 1024; i++) { const int j = i * step; p[i] = re[j] * re[j] + im[j] * im[j]; }
        std::nth_element(p, p + 512, p + 1024);
        const float most = kLookClip * kLookClip * p[512];
        for (int i = 0; i < n; i++) { const float e = re[i] * re[i] + im[i] * im[i]; if (e > most) { const float g = std::sqrt(most / e); re[i] *= g; im[i] *= g; } }
    }

    bool look() {
        double e = 0;
        for (cf32& c : hold) {
            if (!(std::fabs(c.real()) < kAbsurd && std::fabs(c.imag()) < kAbsurd)) c = cf32(0, 0);
            e += std::norm(c);
        }
        power += e; nPower += (int64_t)hold.size();
        double r[8], a[8];
        const int n = lookRates(r, a);
        for (int i = 0; i < n; i++) if (hasLine(r[i], a[i])) return true;
        return false;
    }

    // QPSK has a line at four times its carrier in the fourth power. The samples go through the matched filter first, in the spectrum: the power
    // law loses with the noise of the whole band otherwise.
    bool hasLine(double r, double al) {
        const int lg = lookLog2(r), N = 1 << lg;
        lookRe.resize((size_t)N); lookIm.resize((size_t)N); lookPow.resize((size_t)N);
        for (int i = 0; i < N; i++) { lookRe[(size_t)i] = hold[(size_t)i].real(); lookIm[(size_t)i] = hold[(size_t)i].imag(); }
        limit(lookRe.data(), lookIm.data(), N);
        double mr = 0, mi = 0;
        for (int i = 0; i < N; i++) { mr += lookRe[(size_t)i]; mi += lookIm[(size_t)i]; }
        const float dr = (float)(mr / N), di = (float)(mi / N);   // the DC spike of the radio
        const int edge = N / 8;
        for (int i = 0; i < N; i++) { lookRe[(size_t)i] -= dr; lookIm[(size_t)i] -= di; }
        for (int i = 0; i < edge; i++) {
            const float w = (float)(0.5 - 0.5 * std::cos(kPi * (i + 0.5) / edge));
            lookRe[(size_t)i] *= w; lookIm[(size_t)i] *= w; lookRe[(size_t)(N - 1 - i)] *= w; lookIm[(size_t)(N - 1 - i)] *= w;
        }
        fftSplit(lookRe.data(), lookIm.data(), lg, false);
        // the level in bands of 64 bins; band b is the one from (b - bands / 2) * 64 bins on
        constexpr int kBand = 64;
        const int bands = N / kBand;
        const double bin = rate / N, wide = bin * kBand, f1 = r * (1 - al) / 2, f2 = r * (1 + al) / 2;
        const auto at = [&](int k) { return (size_t)((k + N) & (N - 1)); };
        std::vector<double> level((size_t)bands), sum((size_t)bands);
        for (int i = 0; i < N; i++) lookPow[(size_t)i] = lookRe[(size_t)i] * lookRe[(size_t)i] + lookIm[(size_t)i] * lookIm[(size_t)i];
        for (int b = 0; b < bands; b++) for (int k = 0; k < kBand; k++) level[(size_t)b] += lookPow[at((b - bands / 2) * kBand + k)] / kBand;
        for (int b = 0; b < bands; b++) {
            const float top = kBinClip * (float)std::min(level[(size_t)((b + bands - 1) % bands)], level[(size_t)((b + 1) % bands)]);
            for (int k = 0; k < kBand; k++) {
                const size_t j = at((b - bands / 2) * kBand + k);
                if (lookPow[j] > top) { const float g = std::sqrt(top / lookPow[j]); lookRe[j] *= g; lookIm[j] *= g; lookPow[j] = top; }
                sum[(size_t)b] += lookPow[j];
            }
        }
        // where the signal is: its shape fitted to the levels
        const double reach = rate > 2 * f2 + 0.5e6 ? rate / 2 - f2 : std::min(std::max(kSearchHzLband, 0.04 * r), std::max(0.0, rate / 2 - f2));
        const int shifts = (int)(reach / wide), half = (int)(f2 / wide) + 1;
        double best = -1; int place = 0;
        for (int s = -shifts; s <= shifts; s++) {
            double t = 0;
            for (int b = -half; b <= half; b++) {
                const int c = b + s + bands / 2;
                if (c < 0 || c >= bands) continue;
                const double f = std::fabs((b + 0.5) * wide);
                t += sum[(size_t)c] * (f >= f2 ? 0 : f <= f1 ? 1 : 0.5 * (1 + std::cos(kPi * (f - f1) / (r * al))));
            }
            if (t > best) { best = t; place = s; }
        }
        // that part alone, at two samples a symbol or a little more, to the fourth power
        int lm = 10;
        while (lm < lg && (1 << lm) * bin < 2 * r) lm++;
        const int M = 1 << lm, k2 = std::min((int)(f2 / bin), M / 2 - 1);
        lineRe.assign((size_t)M, 0.f); lineIm.assign((size_t)M, 0.f);
        const float unit = (float)(1 / std::sqrt(std::max(1e-30, best)));
        for (int k = -k2; k <= k2; k++) {
            const int src = k + place * kBand;
            if (src < -N / 2 || src >= N / 2) continue;
            const double f = std::fabs(k * bin);
            const float g = unit * (float)(f <= f1 ? 1 : std::cos(kPi / 2 * (f - f1) / (r * al)));
            lineRe[(size_t)((k + M) & (M - 1))] = lookRe[at(src)] * g; lineIm[(size_t)((k + M) & (M - 1))] = lookIm[at(src)] * g;
        }
        fftSplit(lineRe.data(), lineIm.data(), lm, true);
        for (int i = 0; i < M; i++) {
            float x = lineRe[(size_t)i], y = lineIm[(size_t)i];
            for (int t = 0; t < 2; t++) { const float u = x * x - y * y; y = 2 * x * y; x = u; }
            lineRe[(size_t)i] = x; lineIm[(size_t)i] = y;
        }
        fftSplit(lineRe.data(), lineIm.data(), lm, false);
        int top = 0;
        for (int i = 0; i < M; i++) { lookPow[(size_t)i] = lineRe[(size_t)i] * lineRe[(size_t)i] + lineIm[(size_t)i] * lineIm[(size_t)i]; if (lookPow[(size_t)i] > lookPow[(size_t)top]) top = i; }
        double around = 0;
        for (int d = 4; d < 132; d++) around += lookPow[(size_t)((top + d) & (M - 1))] + lookPow[(size_t)((top - d + M) & (M - 1))];
        const double line = lookPow[(size_t)top] / std::max(1e-30, around / 256);
        if (kDebug) fprintf(stderr, "look: %.2f Msym/s at %+.0f kHz, line %.1f\n", r / 1e6, place * wide / 1e3, line);
        return line >= kLookLine;
    }

    void newImages() {
        imgs.clear();
        for (auto& s : streams) if (s.second.mersi) s.second.mersi->flush();
        for (auto& kv : instStat) kv.second.units = 0;
        tel.lines = 0;
        imgDirty = true;
    }

    // --- symbol rate: the line at the symbol rate in the spectrum of the signal power -----------------------------------------------
    void rateSample(cf32 y) {
        const float p = y.real() * y.real() + y.imag() * y.imag();
        rtRe[(size_t)rtFill] = p; rtIm[(size_t)rtFill] = 0;
        if (++rtFill < kRateN) return;
        rtFill = 0;
        // impulses: no power counts more than a few times the median, or theirs would hide the line of the signal
        std::copy(rtRe.begin(), rtRe.begin() + kRateN, rtIm.begin());
        std::nth_element(rtIm.begin(), rtIm.begin() + kRateN / 2, rtIm.begin() + kRateN);
        const float most = kLookClip * kLookClip * rtIm[kRateN / 2];
        for (int i = 0; i < kRateN; i++) rtRe[(size_t)i] = std::min(rtRe[(size_t)i], most);
        double mean = 0;
        for (int i = 0; i < kRateN; i++) mean += rtRe[(size_t)i];
        mean /= kRateN;
        const float* hann = dsp::hannTable(kRateN);
        for (int i = 0; i < kRateN; i++) {
            const float w = hann[i];
            rtRe[(size_t)i] = (float)((rtRe[(size_t)i] - mean) * w); rtIm[(size_t)i] = 0;
        }
        fftSplit(rtRe.data(), rtIm.data(), kRateLog2, false);
        for (int i = 0; i < kRateN / 2; i++) rpsd[(size_t)i] += rtRe[(size_t)i] * rtRe[(size_t)i] + rtIm[(size_t)i] * rtIm[(size_t)i];
        if (++rtBlocks < kRateBlocks) return;
        finishRate();
    }

    void finishRate() {
        double r[8], a[8];
        const int n = fy3Candidates(prod, rate, r, a, 8);
        const double bin = fd / kRateN;
        double bestRatio = 0, bestRs = 0, bestAlpha = alpha;
        int bestIdx = -1;
        for (int c = 0; c < n; c++) {
            if (rate < 1.1 * r[c] || r[c] * 1.05 >= fd / 2) continue;
            const int lo = std::max(2, (int)std::floor(r[c] * 0.97 / bin)), hi = std::min(kRateN / 2 - 2, (int)std::ceil(r[c] * 1.03 / bin));
            if (hi <= lo + 2) continue;
            int pk = lo; double pv = -1;
            for (int k = lo; k <= hi; k++) if (rpsd[(size_t)k] > pv) { pv = rpsd[(size_t)k]; pk = k; }
            // the floor around: the bins of 0.5 .. 1.5 symbol rates but the 5% around the peak
            double fl = 0; int cnt = 0;
            const int fl0 = std::max(2, (int)(r[c] * 0.5 / bin)), fl1 = std::min(kRateN / 2 - 1, (int)(r[c] * 1.4 / bin)), ex = std::max(3, (int)(r[c] * 0.05 / bin));
            for (int k = fl0; k <= fl1; k++) { if (std::abs(k - pk) <= ex) continue; fl += rpsd[(size_t)k]; cnt++; }
            if (cnt < 8) continue;
            fl /= cnt;
            const double ratio = pv / std::max(fl, 1e-30);
            double frac = 0;
            const double l = rpsd[(size_t)pk - 1], m = rpsd[(size_t)pk], u = rpsd[(size_t)pk + 1];
            const double den = l - 2 * m + u;
            if (den < 0) frac = std::clamp(0.5 * (l - u) / den, -0.5, 0.5);
            if (ratio > bestRatio) { bestRatio = ratio; bestRs = (pk + frac) * bin; bestAlpha = a[c]; bestIdx = c; }
        }
        if (bestIdx >= 0 && bestRatio > 2.5) {
            // within 0.3% of a candidate: that candidate (its exact rate); else what was measured (a rate of its own)
            const double snap = r[bestIdx];
            rsMeasured = std::fabs(bestRs - snap) < 0.003 * snap ? snap : bestRs;
            rs = rsMeasured; alpha = alphaUser > 0 ? alphaUser : bestAlpha;
            char b[160];
            snprintf(b, sizeof b, "symbol rate %.4f Msym/s (line %.0fx above the floor)", rs / 1e6, bestRatio);
            say(b);
        } else {
            autoIdx++;
            pickRate();
            rsMeasured = 0;
            say("no symbol rate line found; trying " + std::to_string(rs / 1e6) + " Msym/s");
        }
        stage = 1;
        initDemod();   // (the carrier the wide search found stays)
    }

    // --- coarse carrier: the raised-cosine shape fitted to the averaged power spectrum ---------------------------------------------------
    void coarseSample(cf32 y) {
        acqRe[(size_t)acqFill] = y.real(); acqIm[(size_t)acqFill] = y.imag();
        if (++acqFill < kAcqN) return;
        acqFill = 0;
        const float* hann = dsp::hannTable(kAcqN);
        for (int i = 0; i < kAcqN; i++) { acqRe[(size_t)i] *= hann[i]; acqIm[(size_t)i] *= hann[i]; }
        fftSplit(acqRe.data(), acqIm.data(), kAcqLog2, false);
        for (int i = 0; i < kAcqN; i++) psd[(size_t)i] += acqRe[(size_t)i] * acqRe[(size_t)i] + acqIm[(size_t)i] * acqIm[(size_t)i];
        if (++acqBlocks < kAcqBlocks) return;
        acqBlocks = 0;
        const double bin = fd / kAcqN;
        const double f1 = rs * (1 - alpha) / 2, f2 = rs * (1 + alpha) / 2;
        // after the wide search only a rough place is known (the spectrum is flat over most of the signal's width): look within a third of the symbol rate
        const double searchHz = wideUsed ? 0.35 * rs : std::max(kSearchHzLband, 0.04 * rs);
        const int maxShift = std::max(1, (int)std::min(searchHz / bin, (fd / 2 - f2) / bin));
        std::vector<double> c((size_t)(2 * maxShift + 1));
        for (int s = -maxShift; s <= maxShift; s++) {
            double acc = 0;
            for (int k = -kAcqN / 2; k < kAcqN / 2; k++) {
                const double f = std::fabs((k - s) * bin);
                if (f >= f2) continue;
                const double tpl = f <= f1 ? 1.0 : 0.5 * (1 + std::cos(kPi * (f - f1) / (rs * alpha)));
                acc += tpl * psd[(size_t)((k + kAcqN) % kAcqN)];
            }
            c[(size_t)(s + maxShift)] = acc;
        }
        int bi = 0;
        for (int i = 1; i < (int)c.size(); i++) if (c[(size_t)i] > c[(size_t)bi]) bi = i;
        double frac = 0;
        if (bi > 0 && bi + 1 < (int)c.size()) {
            const double a = c[(size_t)bi - 1], b = c[(size_t)bi], d = c[(size_t)bi + 1];
            const double den = a - 2 * b + d;
            if (den < 0) frac = 0.5 * (a - d) / den;
        }
        const double est = (bi - maxShift + frac) * bin;
        std::fill(psd.begin(), psd.end(), 0.f);
        coarseHz += est;
        setMixer();
        coarseDone = true;
        startTracking(); nSym = 0; loopStage = 0; loopGains(0.02);
    }

    // --- wide carrier search: the raised-cosine shape fitted to the power spectrum of the whole capture ----------------------------------------
    void wideSample(cf32 x) {
        wRe[(size_t)wFill] = x.real(); wIm[(size_t)wFill] = x.imag();
        if (++wFill < kWideN) return;
        wFill = 0;
        limit(wRe.data(), wIm.data(), kWideN);
        const float* hann = dsp::hannTable(kWideN);
        for (int i = 0; i < kWideN; i++) { wRe[(size_t)i] *= hann[i]; wIm[(size_t)i] *= hann[i]; }
        fftSplit(wRe.data(), wIm.data(), kWideLog2, false);
        for (int i = 0; i < kWideN; i++) wpsd[(size_t)i] += wRe[(size_t)i] * wRe[(size_t)i] + wIm[(size_t)i] * wIm[(size_t)i];
        if (++wBlocks < kWideBlocks) return;
        wideOn = false; wideDone = true;
        const double bin = rate / kWideN;
        // the template of the signal that is wanted: the symbol rate in use, or in the automatic mode the first candidate (2.6 and 2.8 Msym/s differ by 7%:
        // the centre is the same; the coarse search that follows has the measured rate)
        double tr = rs, ta = alpha;
        { double r[8], a[8]; const int n = fy3Candidates(prod, rate, r, a, 8); if (rsUser <= 0 && presetRun == 0 && n > 0) { tr = r[0]; ta = a[0]; } }
        const double f1 = tr * (1 - ta) / 2, f2 = tr * (1 + ta) / 2;
        const int maxShift = std::max(1, (int)std::min((rate / 2 - f2) / bin, (double)kWideN / 2 - 2));
        // a smoothed spectrum first: the sum over the template at each shift, by running over the bins it covers
        std::vector<double> c((size_t)(2 * maxShift + 1), 0.0);
        const int kf = (int)std::ceil(f2 / bin);
        std::vector<double> tpl((size_t)(2 * kf + 1));
        for (int k = -kf; k <= kf; k++) { const double f = std::fabs(k * bin); tpl[(size_t)(k + kf)] = f >= f2 ? 0.0 : f <= f1 ? 1.0 : 0.5 * (1 + std::cos(kPi * (f - f1) / (tr * ta))); }
        double mean = 0;
        for (int i = 0; i < kWideN; i++) mean += wpsd[(size_t)i];
        mean /= kWideN;
        for (int s = -maxShift; s <= maxShift; s++) {
            double acc = 0;
            for (int k = -kf; k <= kf; k++) acc += tpl[(size_t)(k + kf)] * wpsd[(size_t)(((k + s) % kWideN + kWideN) % kWideN)];
            c[(size_t)(s + maxShift)] = acc;
        }
        int bi = 0;
        double tsum = 0;
        for (double v : tpl) tsum += v;
        for (int i = 1; i < (int)c.size(); i++) if (c[(size_t)i] > c[(size_t)bi]) bi = i;
        double frac = 0;
        if (bi > 0 && bi + 1 < (int)c.size()) {
            const double a = c[(size_t)bi - 1], b = c[(size_t)bi], d = c[(size_t)bi + 1];
            const double den = a - 2 * b + d;
            if (den < 0) frac = 0.5 * (a - d) / den;
        }
        const double ratio = c[(size_t)bi] / std::max(1e-30, mean * tsum);
        const double est = (bi - maxShift + frac) * bin;
        std::fill(wpsd.begin(), wpsd.end(), 0.f);
        if (getenv("FY3_DEBUG")) fprintf(stderr, "wide: tr %.3g ta %.2f maxShift %d bin %.1f est %.1f kHz ratio %.2f offset %.1f\n", tr, ta, maxShift, bin, est / 1e3, ratio, offset);
        wideUsed = ratio > 1.15;
        if (ratio > 1.15) {
            coarseHz = est - offset;
            setMixer();
            char b[120];
            snprintf(b, sizeof b, "signal found %+.1f kHz from the centre of the capture", est / 1e3);
            say(b);
        }
    }

    // --- symbols ----------------------------------------------------------------------------------------------------------------------
    // Decimated samples that end at buf's end, from `from` on. Blind IQ imbalance correction: a circular signal has E[y^2] = 0; what is left of
    // it is the image.
    void correctIq(size_t from) {
        float* v = reinterpret_cast<float*>(buf.data());
        for (size_t i = from; i < buf.size(); i += 256) {
            const size_t m = std::min<size_t>(256, buf.size() - i);
            float* p = v + 2 * i;
            float a[4] = {}, b[4] = {}, c[4] = {};
            size_t k = 0;
            for (; k + 4 <= m; k += 4) for (size_t j = 0; j < 4; j++) {
                const float re = p[2 * (k + j)], im = p[2 * (k + j) + 1];
                a[j] += re * re; b[j] += im * im; c[j] += re * im;
            }
            for (; k < m; k++) { a[0] += p[2 * k] * p[2 * k]; b[0] += p[2 * k + 1] * p[2 * k + 1]; c[0] += p[2 * k] * p[2 * k + 1]; }
            const float rr = a[0] + a[1] + a[2] + a[3], ii = b[0] + b[1] + b[2] + b[3], ri = c[0] + c[1] + c[2] + c[3], mf = (float)m;
            iqZr += iqRate * (rr - ii - mf * iqZr);
            iqZi += iqRate * (2 * ri - mf * iqZi);
            iqPf += iqRate * (rr + ii - mf * iqPf);
            if (iqPf > 1e-20f) {
                float wr = iqZr / iqPf, wi = iqZi / iqPf;
                const float g = std::sqrt(wr * wr + wi * wi);
                if (g > 0.5f) { wr *= 0.5f / g; wi *= 0.5f / g; }
                iqWr = wr; iqWi = wi; iqInv = 1.f / (1.f - (wr * wr + wi * wi));
            }
            // y - w conj(y)
            const float rr1 = (1 - iqWr) * iqInv, ri1 = -iqWi * iqInv, ii1 = (1 + iqWr) * iqInv;
            for (size_t j = 0; j < m; j++) { const float re = p[2 * j], im = p[2 * j + 1]; p[2 * j] = re * rr1 + im * ri1; p[2 * j + 1] = re * ri1 + im * ii1; }
        }
    }

    // The search stages (symbol rate, coarse carrier) look at the decimated, or interpolated, samples one by one
    void searchSample(cf32 y) {
        if (stage == 0) rateSample(y);
        else if (!coarseDone) coarseSample(y);
    }

    // The matched filter sees the samples before the carrier loop: when the loop has moved (Doppler over a pass), its frequency goes into the
    // coarse offset, and the samples already mixed are turned to match, so that neither the phase nor the filter's band jumps.
    void recentre() {
        if (std::fabs(omega) < 0.001 * 2 * kPi) return;
        const double f = omega / spsEst, end = (double)buf.size();
        for (size_t k = 0; k < buf.size(); k++) buf[k] *= FastSinCos::get().polar(1.f, f * (end - (double)k));
        theta = std::remainder(theta + f * (end - tau), 2 * kPi);
        coarseHz += omega * rs / (2 * kPi);
        pulled = railLocked && nowSec() - lastGoodSec < 0.5 ? 0 : pulled + omega;   // frames come: the carrier is here, wherever the pass has taken it
        omega = 0;
        setMixer();
    }

    // The clock and carrier loops work on blocks of M symbols: the 2 M strobes with the clock and the carrier as they are at its start, then
    // the loops get the sum of the block's errors. Two symbols while the wide loops pull in; eight are short against the settled ones.
    void track() {
        recentre();
        const double reach = bank.half + 1;
        while (settledNow() && tau + (kSettled + 1) * spsEst + reach < (double)buf.size()) settledSymbols();
        while (!settledNow() && tau + 9 * spsEst + reach < (double)buf.size()) { if (loopStage == 0) symbols<2>(); else symbols<8>(); }
        const int64_t cutAt = std::clamp<int64_t>((int64_t)(tau - spsEst) - bank.half - 1, 0, (int64_t)buf.size());
        buf.erase(buf.begin(), buf.begin() + (std::ptrdiff_t)cutAt);
        tau -= (double)cutAt;
    }

    // With the code found and the loops at their narrowest the blocks are of 16 symbols
    bool settledNow() const { return railLocked && loopStage == 2 && !kDebug2; }
    void settledSymbols() {
        constexpr int M = kSettled;
        constexpr double kScale = dsp::StrobeBank::kPhases * 4294967296.0;
        const double T = spsEst;
        const cf32 base = FastSinCos::get().polar(1.f, -theta), turn((float)std::cos(omega), (float)-std::sin(omega));
        const cf32 last = cf32(prevI, prevQ) * std::conj(base) * turn;
        const SettledIn in{bank.h2.data(), reinterpret_cast<const float*>(buf.data()) - 2 * (bank.half - 1), 2 * bank.len, (int64_t)(tau * kScale), (int64_t)(T * kScale),
            base.real(), base.imag(), turn.real(), turn.imag(), 1 / amp, std::clamp(2.f * snrLin, 1.f, 8.f), 40.f / std::max(ampSlow, 1e-9f), last.real(), last.imag()};
        SettledOut o;
        settled(in, o);
        amp = std::max(amp + 0.002f * (o.mag - M * amp), 1e-9f);
        ampSlow += std::max(2e-5f, 1.f / (float)(nSym + 8 + M)) * (o.mag - M * ampSlow);
        theta = std::remainder(theta + M * omega + lalpha * o.carrier, 2 * kPi);
        omega = std::clamp(omega + lbeta * o.carrier, -0.25 - pulled, 0.25 - pulled);
        tau += M * T + kp * o.clock;
        spsEst = std::clamp(spsEst + ki * o.clock, sps * 0.99, sps * 1.01);
        prevI = o.i[M - 1]; prevQ = o.q[M - 1];
        lockAvg += 0.002f * (o.lock - M * lockAvg);
        m2 += 0.0005f * (o.p1 - M * m2);
        m4 += 0.0005f * (o.p2 - M * m4);
        const float s2 = 2 * m2 * m2 - m4;
        if (s2 > 1e-9f) { const float S = std::sqrt(s2), N = std::max(m2 - S, 1e-6f); snrLin = std::clamp(S / N, 0.05f, 1000.f); }
        for (int k = 0; k < M; k += 8) {
            const std::pair<float, float> p(o.i[k] * in.gain, o.q[k] * in.gain);
            if (constel.size() < 256) constel.push_back(p); else { constel[constelPos] = p; constelPos = (constelPos + 1) % 256; }
        }
        nSym += M; symAbs += M;
        int8_t i[M], q[M];
        for (int j = 0; j < kPairs; j++) { i[2 * j] = (int8_t)o.si[j]; i[2 * j + 1] = (int8_t)o.si[j + kPairs]; q[2 * j] = (int8_t)o.sq[j]; q[2 * j + 1] = (int8_t)o.sq[j + kPairs]; }
        liveSymbols(i, q, M);
    }

    template<int M> void symbols() {
        static constexpr float kStep[8] = {0, 1, 2, 3, 4, 5, 6, 7};
        const double T = spsEst;
        float I[M + 1], Q[M + 1], mr[M], mi[M];   // [0]: the last symbol of the block before
        I[0] = prevI; Q[0] = prevQ;
        for (int k = 0; k < M; k++) {
            const double at = tau + k * T;
            bank.at2(buf.data(), (int64_t)((at - 0.5 * T) * dsp::StrobeBank::kPhases + 0.5), (int64_t)(at * dsp::StrobeBank::kPhases + 0.5), &mr[k], &mi[k], &I[k + 1], &Q[k + 1]);
        }
        const cf32 base = FastSinCos::get().polar(1.f, -theta);
        const float br = base.real(), bi = base.imag(), dw = (float)-omega;
        const auto turn = [&](float* re, float* im, float first) {
            for (int k = 0; k < M; k++) {
                const float w = dw * (kStep[k] + first), w2 = w * w;   // at most 1.75 (the widest offset, the last of eight): the series is good to 1e-3 there, 1e-7 at the settled loop's
                const float c = 1 - w2 * (0.5f - w2 * (1.f / 24 - w2 * (1.f / 720))), s = w * (1 - w2 * (1.f / 6 - w2 * (1.f / 120 - w2 * (1.f / 5040))));
                const float tr = br * c - bi * s, ti = br * s + bi * c, r = re[k] * tr - im[k] * ti, i = re[k] * ti + im[k] * tr;
                re[k] = r; im[k] = i;
            }
        };
        turn(mr, mi, -0.5f); turn(I + 1, Q + 1, 0.f);
        const auto sum = [](const float* v) { float s = 0; for (int k = 0; k < M; k++) s += v[k]; return s; };
        const auto unit = [](float v) { v = v > 1.f ? 1.f : v; return v < -1.f ? -1.f : v; };
        float mag[M];
        for (int k = 0; k < M; k++) mag[k] = 0.5f * (std::fabs(I[k + 1]) + std::fabs(Q[k + 1]));
        const float mags = sum(mag);
        if (nSym == 0) { amp = std::max(mags / M, 1e-9f); ampSlow = amp; }
        amp = std::max(amp + 0.002f * (mags - M * amp), 1e-9f);
        // the slow level: fades are not normalised away, so the soft values of a weak stretch stay small
        ampSlow += std::max(2e-5f, 1.f / (float)(nSym + 8 + M)) * (mags - M * ampSlow);
        // soft-decision carrier detector: tanh of the rails at the confidence the current SNR allows (hard decisions when it is high)
        const float g = 1 / amp, g2 = g * g, conf = std::clamp(2.f * snrLin, 1.f, 8.f);
        float In[M], Qn[M], eC[M], eT[M], lk[M], p1[M], p2[M];
        for (int k = 0; k < M; k++) {
            const float i = I[k + 1] * g, q = Q[k + 1] * g;
            In[k] = i; Qn[k] = q;
            eC[k] = unit(fastTanh(conf * i) * q - fastTanh(conf * q) * i);
            eT[k] = unit(((I[k] - I[k + 1]) * mr[k] + (Q[k] - Q[k + 1]) * mi[k]) * g2);
            const float ii = i * i, qq = q * q, r2 = ii + qq + 1e-9f, d = ii - qq;
            lk[k] = (4 * ii * qq - d * d) / (r2 * r2);
            p1[k] = r2 * 0.5f; p2[k] = p1[k] * p1[k];
        }
        if (kDebug2) for (int k = 0; k < M; k++) { const double ang = std::remainder(std::atan2((double)Qn[k], (double)In[k]) - kPi / 4, kPi / 2); dbgE += ang * ang; dbgN++; }
        const double cs = sum(eC), ts = sum(eT);
        theta = std::remainder(theta + M * omega + lalpha * cs, 2 * kPi);
        omega = std::clamp(omega + lbeta * cs, -0.25 - pulled, 0.25 - pulled);   // the range around the carrier that was found, or that gave the last frames
        tau += M * T + kp * ts;
        spsEst = std::clamp(spsEst + ki * ts, sps * 0.99, sps * 1.01);
        prevI = I[M]; prevQ = Q[M];
        lockAvg += 0.002f * (sum(lk) - M * lockAvg);
        // Es/N0 from the second and fourth moments of the constant-envelope symbols: S^2 = 2 M2^2 - M4
        m2 += 0.0005f * (sum(p1) - M * m2);
        m4 += 0.0005f * (sum(p2) - M * m4);
        const float s2 = 2 * m2 * m2 - m4;
        if (s2 > 1e-9f && nSym > 2000) { const float S = std::sqrt(s2), N = std::max(m2 - S, 1e-6f); snrLin = std::clamp(S / N, 0.05f, 1000.f); }
        for (int k = 0; k < M; k++) if (((nSym + k + 1) & 3) == 0) {
            if (constel.size() < 256) constel.emplace_back(In[k], Qn[k]); else { constel[constelPos] = {In[k], Qn[k]}; constelPos = (constelPos + 1) % 256; }
        }
        nSym += M;
        // the carrier loop narrows as it settles: 0.02 to find it, 0.004, then 0.0012 (a LEO Doppler rate is under 100 Hz/s)
        if (loopStage == 0 && nSym >= (int64_t)(rs * 0.002)) { loopStage = 1; loopGains(0.004); }
        else if (loopStage == 1 && nSym >= (int64_t)(rs * 0.02)) { loopStage = 2; loopGains(0.0012); }
        const float sc = 40.f / std::max(ampSlow, 1e-9f);
        int si[M], sq[M];
        const auto soft = [](float v) { v = v > 127.f ? 127.f : v; v = v < -127.f ? -127.f : v; return (int)(v + (v < 0 ? -0.5f : 0.5f)); };
        for (int k = 0; k < M; k++) { si[k] = soft(I[k + 1] * sc); sq[k] = soft(Q[k + 1] * sc); }
        for (int k = 0; k < M; k++) { symAbs++; afterSoft((int8_t)si[k], (int8_t)sq[k]); }
    }

    // --- the two-rail code ---------------------------------------------------------------------------------------------------------------
    void afterSoft(int8_t i, int8_t q) {
        if (railLocked) { liveSymbols(&i, &q, 1); return; }
        if (holdSyms > 0) { holdSyms--; return; }
        if (sbI.empty()) bufStartAbs = symAbs - 1;
        sbI.push_back(i); sbQ.push_back(q);
        if ((int)sbI.size() >= kSearchSyms) {
            railSearch();
            sbI.clear(); sbQ.clear();
            if (!railLocked) holdSyms = (int64_t)(rs * (++searches < 6 ? 0.02 : 0.15));   // the first ones may come before the loops have settled
        }
    }

    // The pairing and polarity of each rail's code symbols from the path metrics, then the I / Q arrangement from the sync word in the decoded bits.
    void railSearch() {
        if (prod == 0) { railSearchPunctured(); return; }
        const int N = (int)sbI.size();
        // Pairings that differ by a half turn (both symbols negated) decode the same code with the data complemented: the differential decoder takes
        // that out, so of the 8 symmetries only 4 are different, and with the 2 alignments the search has 8 hypotheses a rail.
        static const int kT[4] = {0, 1, 4, 5};
        double sc[2][8];
        const std::vector<int8_t>* rail[2] = {&sbI, &sbQ};
        for (int r = 0; r < 2; r++)
            for (int a = 0; a < 2; a++) {
                double s = 0;
                for (int k = a; k + 1 < N; k += 2) s += std::abs((int)(*rail[r])[(size_t)k]) + std::abs((int)(*rail[r])[(size_t)k + 1]);
                const double nrm = std::max(1.0, s);
                for (int ti = 0; ti < 4; ti++) {
                    fy3::RailViterbi v;
                    for (int k = a; k + 1 < N; k += 2) {
                        int oa, ob;
                        fy3::pairXform(kT[ti], (*rail[r])[(size_t)k], (*rail[r])[(size_t)k + 1], oa, ob);
                        v.push(oa, ob);
                        if (v.out().size() > 8192) v.out().clear();
                    }
                    sc[r][a * 4 + ti] = v.score() / nrm;
                }
            }
        // best alignment: the one where both rails have a code
        double bestTot = -1e9; int ba = 0, bti[2] = {0, 0};
        for (int a = 0; a < 2; a++) {
            int t0 = 0, t1 = 0;
            for (int t = 1; t < 4; t++) { if (sc[0][a * 4 + t] > sc[0][a * 4 + t0]) t0 = t; if (sc[1][a * 4 + t] > sc[1][a * 4 + t1]) t1 = t; }
            const double tot = sc[0][a * 4 + t0] + sc[1][a * 4 + t1];
            if (tot > bestTot) { bestTot = tot; ba = a; bti[0] = t0; bti[1] = t1; }
        }
        int bt[2] = {kT[bti[0]], kT[bti[1]]};
        double q[2];
        bool found = true;
        for (int r = 0; r < 2; r++) {
            const int me = ba * 4 + bti[r];
            q[r] = sc[r][me];
            // the wrong pairings all decode noise and score alike (a random sequence follows 87% of its symbols); the right one must stand clear of that spread
            double mean = 0, var = 0, mx = -1e9;
            for (int i = 0; i < 8; i++) if (i != me) { mean += sc[r][i]; mx = std::max(mx, sc[r][i]); }
            mean /= 7;
            for (int i = 0; i < 8; i++) if (i != me) var += (sc[r][i] - mean) * (sc[r][i] - mean);
            const double sd = std::max(std::sqrt(var / 6), 0.0015);
            railQ[r] = (float)std::clamp((q[r] - mean) / 0.25, 0.0, 1.0);
            if (getenv("FY3_DEBUG")) fprintf(stderr, "rail %d: best a%d t%d q %.4f mean %.4f sd %.4f max %.4f\n", r, ba, bt[r], q[r], mean, sd, mx);
            if (!(q[r] - mx > 3 * sd && q[r] - mean > 8 * sd)) found = false;
        }
        if (!found) return;
        // decode the window with the pairing found and look for the sync word under the 8 arrangements of the two rails
        std::vector<uint8_t> bitsR[2];
        for (int r = 0; r < 2; r++) {
            fy3::RailViterbi v;
            for (int k = ba; k + 1 < N; k += 2) {
                int oa, ob;
                fy3::pairXform(bt[r], (*rail[r])[(size_t)k], (*rail[r])[(size_t)k + 1], oa, ob);
                v.push(oa, ob);
            }
            v.flush();
            bitsR[r] = v.out();
        }
        const int bestH = findArrangement(bitsR);
        if (bestH < 0) return;
        char b[200];
        snprintf(b, sizeof b, "code found (rails %d/%d, alignment %d, arrangement %d, metrics %.2f / %.2f)", bt[0], bt[1], ba, bestH, q[0], q[1]);
        goLive(ba, bt[0], bt[1], bestH, (int)((bufStartAbs + ba) & 1));
        say(b);
    }

    // AHRPT: each rail is the code punctured to 3/4. The code is the same upside down and the differential decoder takes care of how the
    // rails lie, so all there is to find is which of four symbols a group of the puncturing starts on.
    void decodeRail(const std::vector<int8_t>& rail, int p, fy3::RailViterbi& v, double& weight) const {
        hrpt::Depuncture34 d;
        weight = 0;
        for (size_t k = (size_t)p; k < rail.size(); k++) {
            int x, y;
            weight += std::abs((int)rail[k]);
            if (d.push(rail[k], x, y)) v.push(x, y);
        }
    }
    void railSearchPunctured() {
        const std::vector<int8_t>* rail[2] = {&sbI, &sbQ};
        double sc[2][4];
        for (int r = 0; r < 2; r++)
            for (int p = 0; p < 4; p++) {
                fy3::RailViterbi v;
                double weight;
                decodeRail(*rail[r], p, v, weight);
                sc[r][p] = v.score() / std::max(1.0, weight);
            }
        int best = 0;
        for (int p = 1; p < 4; p++) if (sc[0][p] + sc[1][p] > sc[0][best] + sc[1][best]) best = p;
        double others = 0;
        for (int p = 0; p < 4; p++) if (p != best) others += (sc[0][p] + sc[1][p]) / 3;
        const double lead = (sc[0][best] + sc[1][best] - others) / 2;
        railQ[0] = railQ[1] = (float)std::clamp(lead / 0.1, 0.0, 1.0);
        if (getenv("FY3_DEBUG")) fprintf(stderr, "punctured rails: phase %d leads by %.4f\n", best, lead);
        if (lead < 0.012) return;     // noise; the sync word below is the proof
        std::vector<uint8_t> bitsR[2];
        for (int r = 0; r < 2; r++) {
            fy3::RailViterbi v;
            double weight;
            decodeRail(*rail[r], best, v, weight);
            v.flush();
            bitsR[r] = v.out();
        }
        const int h = findArrangement(bitsR);
        if (h < 0) return;
        char b[160];
        snprintf(b, sizeof b, "code found (rate 3/4, puncturing phase %d, arrangement %d, lead %.3f)", best, h, lead);
        goLive(best, 0, 0, h, (int)((bufStartAbs + best) & 3));
        say(b);
    }

    // the sync word, twice a frame apart, in what the differential decoder makes of the two rails under each of its eight arrangements
    static int findArrangement(const std::vector<uint8_t> (&bitsR)[2]) {
        const size_t M = std::min(bitsR[0].size(), bitsR[1].size());
        int bestH = -1, bestPairs = 0;
        for (int h = 0; h < 8; h++) {
            fy3::DiffDecoder dd;
            std::vector<uint8_t> out;
            out.reserve(2 * M);
            for (size_t m = 0; m < M; m++) {
                int x = (h & 1) ? bitsR[1][m] : bitsR[0][m], y = (h & 1) ? bitsR[0][m] : bitsR[1][m];
                if (h & 2) y ^= 1;
                int hi, lo;
                dd.push(x, y, hi, lo);
                if (h & 4) std::swap(hi, lo);
                out.push_back((uint8_t)hi); out.push_back((uint8_t)lo);
            }
            std::vector<size_t> hits;
            uint32_t w = 0;
            for (size_t i = 0; i < out.size(); i++) {
                w = w << 1 | out[i];
                if (i < 31) continue;
                const int e = ::dect2::bits::popcount((uint32_t)(w ^ kAsm));
                if (e <= 4 || 32 - e <= 4) hits.push_back(i);
            }
            int pairs = 0;
            for (size_t x = 0; x < hits.size(); x++)
                for (size_t y = x + 1; y < hits.size(); y++) if (hits[y] - hits[x] == 8192) pairs++;
            if (pairs > bestPairs) { bestPairs = pairs; bestH = h; }
        }
        return bestH;
    }

    // locked: the live chain from here on
    void goLive(int ba, int t0, int t1, int bestH, int phase) {
        railLocked = true; rail_a = ba; rail_t[0] = t0; rail_t[1] = t1; hyp = bestH;
        phaseAbs = phase;
        liveStarted = false; nLive = 0;
        for (int k = 0; k < 2; k++) { vit[k].reset(); bitsLive[k].clear(); }
        lastX = lastY = 0; bitCnt = 0;
        for (int k = 0; k < 2; k++) { before[k] = 0; confirm[k] = 0; lastHit[k] = 0; }
        sr = 0; inFrame = false; frameLock = false; frameBits = 0; misses = 0; sinceFrame = 0;
        railSec = nowSec(); lastAsmSec = railSec;
        tel.railLock = true; tel.railPhase[0] = t0 + 8 * ba; tel.railPhase[1] = t1 + 8 * ba; tel.diffMode = bestH;
    }


    // the n newest symbols, the last one number symAbs - 1
    void liveSymbols(const int8_t* i, const int8_t* q, int n) {
        int k = 0;
        if (!liveStarted) {
            const int group = prod ? 2 : 4;
            k = (int)(((phaseAbs - (symAbs - n)) % group + group) % group);
            if (k >= n) return;
            liveStarted = true;
        }
        while (k < n) {
            const int m = std::min(n - k, kLive - nLive);
            std::memcpy(live[0] + nLive, i + k, (size_t)m); std::memcpy(live[1] + nLive, q + k, (size_t)m);
            nLive += m; k += m;
            if (nLive == kLive) { nLive = 0; decodeLive(); }
        }
    }

    void decodeLive() {
        // About 40 for a right decision. MPT: 15 to the decoder, which wants about 14. AHRPT: 22, because two of three steps have only one bit that
        // was sent, so the costs stay small and finer steps are worth more than the values cut at 31 (at 4.5 dB 2% more frames than with 15; 25 loses them again)
        const int scale = prod == 0 ? 18 : 12;
        for (int r = 0; r < 2; r++) {
            int8_t v[kLive], pairs[2 * kLive];
            for (int k = 0; k < kLive; k++) {
                const int x = (live[r][k] * scale + 16) >> 5;
                v[k] = (int8_t)(x > 31 ? 31 : x < -31 ? -31 : x);
            }
            size_t n = kLive / 2;
            if (prod == 0) {   // punctured to 3/4: four symbols are three steps, with a zero where a bit was not sent
                n = kLive / 4 * 3;
                for (int k = 0, o = 0; k < kLive; k += 4, o += 6) {
                    pairs[o] = v[k]; pairs[o + 1] = v[k + 1]; pairs[o + 2] = 0; pairs[o + 3] = v[k + 2]; pairs[o + 4] = v[k + 3]; pairs[o + 5] = 0;
                }
            } else {
                int a, b;
                fy3::pairXform(rail_t[r], 1, 2, a, b);   // which symbol each code bit is, and its sign
                const int ia = std::abs(a) - 1, ib = std::abs(b) - 1, sa = a < 0 ? -1 : 1, sb = b < 0 ? -1 : 1;
                for (int k = 0; k < kLive; k += 2) { pairs[k] = (int8_t)(sa * v[k + ia]); pairs[k + 1] = (int8_t)(sb * v[k + ib]); }
            }
            vit[r].push(pairs, n, bitsLive[r]);
        }
        liveBits();
    }

    // The eight arrangements of the rails (exchanged, one inverted, the pair the other way round) give only two different streams out of the
    // differential decoder: each of the three exchanges the two bits of a pair, so all that counts is whether their number is odd. Both streams
    // are watched for the sync word, so a slip of the carrier loop by a quarter turn costs the frames of a few milliseconds, not a new search.
    void liveBits() {
        for (size_t m = 0; m < 2 * bitsLive[0].size(); m++) {   // the two rails always have the same number of bits
            const int down = m & 1 ? 0 : 32;
            const uint32_t x = (uint32_t)(bitsLive[0][m / 2] >> down), y = (uint32_t)(bitsLive[1][m / 2] >> down);
            const uint32_t dx = x ^ (x >> 1 | lastX << 31), dy = y ^ (y >> 1 | lastY << 31), s = x ^ y;
            lastX = x & 1; lastY = y & 1;
            const uint64_t hi = spreadBits((s & dy) | (~s & dx)), lo = spreadBits((s & dx) | (~s & dy));
            const uint64_t w[2] = {hi << 1 | lo, lo << 1 | hi};
            frameWord(w[parity(hyp)], 64);
            for (int p = 0; p < 2; p++) {
                uint64_t hits = asmHits(before[p], w[p]);
                for (int b = 63; hits; b--) if (hits >> b & 1) { hits &= ~(1ull << b); syncSeen(p, w[p], b); }
                before[p] = w[p];
            }
            bitCnt += 64;
        }
        bitsLive[0].clear(); bitsLive[1].clear();
    }
    static int parity(int h) { return (h ^ h >> 1 ^ h >> 2) & 1; }

    uint32_t lastX = 0, lastY = 0;
    uint64_t before[2] = {};
    int64_t bitCnt = 0, lastHit[2] = {};
    int confirm[2] = {};
    // stream p has a sync word that ends `left` bits before the end of w
    void syncSeen(int p, uint64_t w, int left) {
        const int64_t at = bitCnt + 64 - left, since = at - lastHit[p];
        if (lastHit[p] > 0 && since > 8192 + 4) confirm[p] = 0;
        if (lastHit[p] > 0 && std::llabs(since - 8192) <= 1) confirm[p]++;
        lastHit[p] = at;
        // the stream in use has lost its frames and this one finds them: take it
        const double now = nowSec();
        if (confirm[p] < 2 || (frameLock && now - lastGoodSec <= 0.15)) return;
        if (p == parity(hyp)) { if (inFrame && frameBits == left) return; }   // the frames already start here
        else {
            char b[120];
            snprintf(b, sizeof b, "rails re-arranged (%d -> %d)", hyp, hyp ^ 1);
            say(b);
            hyp ^= 1;
            tel.diffMode = hyp;
        }
        const uint32_t word = left < 32 ? (uint32_t)((w >> left) | (left ? before[p] << (64 - left) : 0)) : (uint32_t)(w >> left | before[p] << (64 - left));
        inv = ::dect2::bits::popcount((uint32_t)(word ^ kAsm)) > 16;
        frameLock = true; misses = 0; sinceFrame = 0; confirm[0] = confirm[1] = 0;
        startFrame();
        frameWord(w, left);
    }

    // --- frames ----------------------------------------------------------------------------------------------------------------------
    void frameBit(uint8_t bit) {
        sr = sr << 1 | bit;
        sinceFrame++;
        const int e = ::dect2::bits::popcount((uint32_t)(sr ^ kAsm)), ei = ::dect2::bits::popcount((uint32_t)(~sr ^ kAsm));
        if (frameLock) {
            if (sinceFrame < 32) return;
            if (std::min(e, ei) <= 10) misses = 0; else misses++;
            if (misses > 4) { frameLock = false; say("frame sync lost"); }
            else { if (std::min(e, ei) <= 10) inv = ei < e; startFrame(); tel.asmHits++; lastAsmSec = nowSec(); return; }
        }
        if (e <= 3 || ei <= 3) { inv = ei < e; startFrame(); frameLock = true; misses = 0; tel.asmHits++; lastAsmSec = nowSec(); }
    }

    // the low n bits of w, the oldest first
    void frameWord(uint64_t w, int n) {
        while (n > 0) {
            if (!inFrame) { frameBit((uint8_t)(w >> --n & 1)); continue; }
            const int k = std::min(n, 8 - (frameBits & 7));
            n -= k;
            const uint32_t m = (1u << k) - 1, v = (uint32_t)(w >> n) & m;
            sr = sr << k | v;
            sinceFrame += k;
            uint8_t& by = frame[frameBits >> 3];
            by = (uint8_t)(by << k | (inv ? v ^ m : v));
            frameBits += k;
            if (frameBits == meteor::kCodedBytes * 8) { inFrame = false; gotFrame(); sinceFrame = 0; }
        }
    }

    void startFrame() { inFrame = true; frameBits = 0; std::memset(frame, 0, sizeof frame); }

    void gotFrame() {
        fy3::Cadu c;
        if (!fy3::decodeCadu(frame, c)) { tel.blocksBad++; return; }
        tel.blocksOk++; tel.rsCorrected += (uint64_t)c.rsErrors;
        lastGoodSec = nowSec();
        known = true; goodHz = coarseHz + omega * rs / (2 * kPi);
        onCadu(c);
    }

    // --- virtual channels and instruments ----------------------------------------------------------------------------------------------
    ImgState& image(int inst) {
        auto it = imgs.find(inst);
        if (it != imgs.end()) return it->second;
        ImgState& I = imgs[inst];
        I.img.id = ++imgId;
        I.img.inst = inst;
        I.img.width = fy3::instWidth(inst);
        const int nch = fy3::instChannels(inst);
        if (inst == fy3::Virr || inst == fy3::Mwri || inst == fy3::Mwri2) I.keep = nch;
        else { const fy3::MersiCfg& m = fy3::mersiCfg(inst); I.keep = std::min(nch, m.ch250 ? m.ch250 + 6 : 8); }
        I.img.channels = I.keep;
        return I;
    }

    void putRow(ImgState& I, int idx, uint32_t ms, std::vector<uint8_t>&& px) {
        if (idx < 0 || idx >= kFy3MaxRows) return;
        auto r = std::make_shared<Fy3Row>();
        r->idx = idx; r->ms = ms; r->px = std::move(px);
        if ((int)I.img.row.size() <= idx) I.img.row.resize((size_t)idx + 1);
        I.img.row[(size_t)idx] = r;
        I.img.rows = std::max(I.img.rows, idx + 1);
        imgDirty = true;
    }

    void placeVirr(const fy3::VirrLine& L) {
        ImgState& I = image(fy3::Virr);
        int idx = 0;
        if (I.haveLine) {
            double d = (double)L.ms - (double)I.lastMs;
            if (d < -43200000.0) d += 86400000.0;
            const long n = std::lround(d / fy3::kVirrLineMs);
            if (n < 0) return;
            idx = n > 20000 ? I.lastIdx + 1 : I.lastIdx + (int)n;
        }
        I.haveLine = true; I.lastMs = L.ms; I.lastIdx = idx;
        tel.lines++; tel.onboardMs = L.ms;
        instStat[fy3::Virr].units++;
        std::vector<uint8_t> px((size_t)fy3::kVirrChannels * fy3::kVirrWidth);
        for (size_t i = 0; i < px.size(); i++) px[i] = (uint8_t)(L.px[i] >> 2);
        putRow(I, idx, L.ms, std::move(px));
    }

    void placeMersi(int inst, const fy3::MersiSegment& s) {
        ImgState& I = image(inst);
        int seg;
        if (s.time > 0 && I.haveT) {
            seg = (int)std::lround((s.time - I.t0) / 1.5);
            if (seg <= I.lastSeg || seg > I.lastSeg + 400) seg = I.lastSeg + 1;
        } else {
            if (s.time > 0) { I.haveT = true; I.t0 = s.time; }
            seg = I.lastSeg + 1;
        }
        I.lastSeg = seg;
        const int w = I.img.width, nch = fy3::instChannels(inst);
        const uint32_t ms = s.time > 0 ? (uint32_t)(std::fmod(s.time, 86400.0) * 1000.0) : 0;
        if (s.time > 0) tel.onboardMs = ms;
        tel.lines += (uint64_t)s.lines;
        instStat[inst].units += (uint64_t)s.lines;
        for (int r = 0; r < 10; r++) {
            std::vector<uint8_t> px((size_t)I.keep * (size_t)w);
            for (int c = 0; c < I.keep; c++) std::memcpy(&px[(size_t)c * (size_t)w], &s.px[((size_t)r * (size_t)nch + (size_t)c) * (size_t)w], (size_t)w);
            putRow(I, seg * 10 + r, ms, std::move(px));
        }
    }

    void placeMwri(int inst, const fy3::MwriLine& L) {
        ImgState& I = image(inst);
        const fy3::MwriCfg& mc = fy3::mwriCfg(inst);
        int idx;
        if (L.time > 0 && I.haveT) {
            idx = (int)std::lround((L.time - I.t0) / mc.periodSec);
            if (idx <= I.lastSeg || idx > I.lastSeg + 400) idx = I.lastSeg + 1;
        } else {
            if (L.time > 0) { I.haveT = true; I.t0 = L.time; }
            idx = I.lastSeg + 1;
        }
        I.lastSeg = idx;
        const uint32_t ms = L.time > 0 ? (uint32_t)(std::fmod(L.time, 86400.0) * 1000.0) : 0;
        if (L.time > 0) tel.onboardMs = ms;
        tel.lines++; instStat[inst].units++;
        std::vector<uint8_t> px(L.px.size());
        for (size_t i = 0; i < px.size(); i++) px[i] = (uint8_t)(L.px[i] >> 8);
        putRow(I, idx, ms, std::move(px));
    }

    void onCadu(const fy3::Cadu& c) {
        tel.vcdus++; tel.scid = c.scid; tel.vcid = c.vcid; tel.vcduCounter = c.counter;
        tel.vcidFrames[c.vcid & 63]++;
        const int si = fy3::satIndexByScid(c.scid);
        if (si >= 0) tel.sat = si;
        if (c.vcid == 63) return;   // fill
        const int inst = fy3::instForVcid(c.scid, c.vcid, prod);
        Stream& S = streams[c.vcid];
        if (S.lastCounter >= 0) {
            const int64_t gap = ((int64_t)c.counter - S.lastCounter - 1) & 0xFFFFFF;
            if (gap > 0 && gap < 5000) {
                if (S.sync) S.sync->gap((size_t)gap * 882);
                if (S.mersi) S.mersi->gap((size_t)gap * 882);
            }
        }
        S.lastCounter = c.counter;
        if (inst) { Fy3InstStat& st = instStat[inst]; st.inst = inst; st.frames++; st.image = fy3::instIsImage(inst); }
        if (inst == fy3::Virr) {
            if (!S.sync) S.sync = std::make_unique<fy3::FrameSync>(fy3::kVirrSync, 60, fy3::kVirrFrameBytes * 8);
            S.sync->push(c.data, 882, [this](const std::vector<uint8_t>& f) {
                fy3::VirrLine L;
                if (fy3::decodeVirrFrame(f.data(), f.size(), L)) placeVirr(L);
            });
        } else if (inst == fy3::Mersi1 || inst == fy3::Mersi2 || inst == fy3::MersiLL || inst == fy3::Mersi3 || inst == fy3::MersiRM) {
            if (!S.mersi) {
                S.mersi = std::make_unique<fy3::MersiReader>(inst);
                S.mersi->onSegment = [this, inst](const fy3::MersiSegment& s) { placeMersi(inst, s); };
            }
            S.mersi->push(c.data, 882);
        } else if (inst == fy3::Mwri || inst == fy3::Mwri2) {
            const fy3::MwriCfg& mc = fy3::mwriCfg(inst);
            if (!S.sync) S.sync = std::make_unique<fy3::FrameSync>(mc.sync, mc.syncBits, mc.frameBytes * 8);
            S.sync->push(c.data, 882, [this, inst](const std::vector<uint8_t>& f) {
                fy3::MwriLine L;
                if (fy3::decodeMwriFrame(inst, f.data(), f.size(), L)) placeMwri(inst, L);
            });
        } else if (c.vcid == 12) {
            if (!S.demux.onPacket) S.demux.onPacket = [this](const meteor::Packet& p) {
                const int ins = p.apid == 16 ? fy3::Mwhs : (p.apid == 2 || p.apid == 7) ? fy3::Mwts : p.apid == 5 ? fy3::Erm : 0;
                if (!ins) return;
                Fy3InstStat& st = instStat[ins]; st.inst = ins; st.units++;
            };
            meteor::Vcdu v;
            v.version = 1; v.scid = c.scid; v.vcid = c.vcid; v.counter = c.counter; v.fhp = c.fhp; v.data = c.data;
            if (c.fhp == 0x7FF || c.fhp < 882) S.demux.push(v);
        }
    }

    // --- supervision: lost code, lost carrier, no signal ---------------------------------------------------------------------------------
    double lowLockSince = -1;
    void supervise() {
        const double now = nowSec();
        if (railLocked && now - std::max(lastGoodSec, railSec) > 0.6) {
            railLocked = false; frameLock = false; inFrame = false;
            sbI.clear(); sbQ.clear(); holdSyms = 0;
            tel.railLock = false; tel.diffMode = -1;
            if (known) { say("no frames: looking for the signal again"); rest(); return; }
            say("no frames: searching the code again");
        }
        // acquisition aid: when the carrier loop has been lost for a while after it had settled, open it up again
        if (stage >= 1 && coarseDone && loopStage == 2 && lockAvg < 0.08f && now - lastGoodSec > 0.75) {
            if (lowLockSince < 0) lowLockSince = now;
            else if (now - lowLockSince > 0.75) { loopStage = 0; nSym = 0; loopGains(0.02); lowLockSince = -1; }
        } else lowLockSince = -1;
        if (!railLocked && now - std::max(lastGoodSec, wokeSec) > (known ? kGiveUpKnown : kGiveUp)) {
            if (!known) autoIdx++;
            known = false;
            rest();
        }
    }

    std::string whyNot(double now) const {
        if (rate > 0 && !rateFits()) return "The sample rate is too low for this symbol rate: use " + std::to_string((int)std::ceil(fy3MinSampleRate(rs, alpha) / 1e6)) + " Msps or more.";
        if (!resting && stage == 0) return "Measuring the symbol rate.";
        if (!resting && !coarseDone) return "Looking for the carrier.";
        if (tel.state >= 3) return {};
        if (now - startSec < 2) return "Looking for the signal.";
        if (tel.carrierLock < 0.5f) return "No QPSK signal at this symbol rate yet. FY-3 passes are short (about 10 minutes): is the satellite above the horizon and the dish pointing at it? Check the LNA power and the product (AHRPT or MPT) and symbol rate.";
        if (!railLocked) return "The carrier is locked but the convolutional code is not found: the signal is too weak (needs about 3 dB Es/N0) or the symbol rate or roll-off is not right.";
        if (!frameLock) return "The code is locked but no frame sync word is found: wrong arrangement of the rails, or a very noisy signal.";
        if (tel.blocksBad > tel.blocksOk) return "Frames are found but Reed-Solomon fails: the signal is too weak. A bigger dish or a lower-noise LNA closer to the feed will help.";
        return "Frames decode only now and then: the signal is marginal.";
    }

    void report() {
        if (kDebug2 && dbgN) { fprintf(stderr, "angle error rms %.3f rad, omega %.5f, lalpha %.5f snrLin %.2f\n", std::sqrt(dbgE / (double)dbgN), omega, lalpha, snrLin); dbgE = 0; dbgN = 0; }
        if (!resting) supervise();
        const double now = nowSec();
        tel.seq = ++seq;
        tel.product = prod; tel.satSetting = presetRun;
        tel.symbolRate = rs; tel.inputRate = rate; tel.timeSec = now; tel.rateMeasured = rsMeasured;
        tel.cfoHz = coarseHz + omega * rs / (2 * kPi);
        tel.clockPpm = (sps / spsEst - 1) * 1e6;
        tel.carrierLock = std::clamp(lockAvg, 0.f, 1.f);
        tel.snrDb = !resting && stage >= 1 && coarseDone ? (float)(10 * std::log10(std::max(1e-3f, snrLin))) : 0.f;
        tel.levelDb = nPower ? (float)(10 * std::log10(std::max(1e-20, power / (double)nPower))) : -200.f;
        power = 0; nPower = 0;
        tel.frameLock = frameLock;
        tel.railLock = railLocked;
        tel.railMetric[0] = railQ[0]; tel.railMetric[1] = railQ[1];
        const bool good = now - lastGoodSec < 2;
        tel.state = good ? 3 : frameLock ? 2 : (coarseDone && tel.carrierLock > 0.5f) ? 1 : 0;
        tel.dataValid = good;
        tel.viterbiBer = tel.blocksOk ? (float)((double)tel.rsCorrected * 3.0 / ((double)tel.blocksOk * 8160.0)) : 0.f;   // bytes corrected, about 3 bit errors each, of 8160 bits
        tel.constellation = constel;
        tel.hint = whyNot(now);
        tel.inst.clear();
        for (auto& kv : instStat) tel.inst.push_back(kv.second);
        if (imgDirty) {
            tel.images.clear();
            for (auto& kv : imgs) tel.images.push_back(std::make_shared<const Fy3Image>(kv.second.img));
            tel.imageSeq++; imgDirty = false;
        }
        std::lock_guard<std::mutex> lk(mu);
        pub = tel;
    }

    // samples of the radio, any number
    void run(const cf32* x, size_t n) {
        while (n > 0) {
            size_t k;
            if (!resting) {
                const double toReport = std::max(1.0, std::ceil(nextReport - (double)nIn));
                k = std::min({n, (size_t)kChunk, (size_t)std::min(toReport, 1e9)});
                input(x, k);
            } else if (idleLeft > 0) {
                k = (size_t)std::min<int64_t>(idleLeft, (int64_t)n);
                idleLeft -= (int64_t)k; nIn += (int64_t)k; idleTotal += k;
            } else {
                k = std::min(n, lookLen - hold.size());
                hold.insert(hold.end(), x, x + k);
                if (hold.size() == lookLen) {   // they count as input from here on: a signal is demodulated from the start of the look
                    if (look()) {
                        std::vector<cf32> v;
                        v.swap(hold);
                        power = 0; nPower = 0;
                        wake();
                        run(v.data(), v.size());
                    } else {
                        nIn += (int64_t)lookLen;
                        hold.clear();
                        if (looksAtOnce > 0) looksAtOnce--;
                        else idleLeft = std::max((int64_t)0, (int64_t)(kLookEvery * rate) - (int64_t)lookLen);
                    }
                }
            }
            x += k; n -= k;
            if ((double)nIn >= nextReport) { nextReport += kPubSec * rate; report(); }
        }
    }

    // n <= kChunk samples of the radio
    static constexpr float kAbsurd = 1e8f;
    void input(const cf32* x, size_t n) {
        nIn += (int64_t)n;
        mixed.resize(n);
        float* o = reinterpret_cast<float*>(mixed.data());
        const float* v = reinterpret_cast<const float*>(x);
        for (size_t i = 0; i < n; i += 64) {
            const size_t m = std::min<size_t>(64, n - i);
            // DC spike of the radio: a slow mean taken off
            const float dr = (float)dcRe, di = (float)dcIm;
            float sr4[4] = {}, si4[4] = {}, e4[4] = {};
            const auto run = [&](const float* a) {
                size_t k = 0;
                for (; k + 4 <= m; k += 4) for (size_t j = 0; j < 4; j++) {
                    const float re = a[2 * (k + j)], im = a[2 * (k + j) + 1];
                    sr4[j] += re; si4[j] += im; e4[j] += re * re + im * im;
                    o[2 * (i + k + j)] = re - dr; o[2 * (i + k + j) + 1] = im - di;
                }
                for (; k < m; k++) { const float re = a[2 * k], im = a[2 * k + 1]; sr4[0] += re; si4[0] += im; e4[0] += re * re + im * im; o[2 * (i + k)] = re - dr; o[2 * (i + k) + 1] = im - di; }
            };
            run(v + 2 * i);
            if (!(e4[0] + e4[1] + e4[2] + e4[3] < kAbsurd * kAbsurd)) {   // a broken sample (not a number, or a size no radio gives, whose square would overflow in the loops) counts as nothing
                float a[128];
                for (size_t k = 0; k < m; k++) { const bool ok = std::fabs(v[2 * (i + k)]) < kAbsurd && std::fabs(v[2 * (i + k) + 1]) < kAbsurd; a[2 * k] = ok ? v[2 * (i + k)] : 0.f; a[2 * k + 1] = ok ? v[2 * (i + k) + 1] : 0.f; }
                for (int j = 0; j < 4; j++) sr4[j] = si4[j] = e4[j] = 0;
                run(a);
            }
            power += (double)(e4[0] + e4[1] + e4[2] + e4[3]);
            dcRe += 1.5e-5 * ((double)(sr4[0] + sr4[1] + sr4[2] + sr4[3]) - (double)m * dcRe);
            dcIm += 1.5e-5 * ((double)(si4[0] + si4[1] + si4[2] + si4[3]) - (double)m * dcIm);
        }
        nPower += (int64_t)n;
        if (wideOn) { for (size_t i = 0; i < n && wideOn; i++) wideSample(mixed[i]); return; }
        const bool tracking = stage >= 1 && coarseDone;
        if (tracking && dec == 1) {
            const size_t at = buf.size();
            buf.resize(at + n);
            mixer.mix(mixed.data(), n, buf.data() + at);
            correctIq(at);
            track();
            return;
        }
        mixer.mix(mixed.data(), n, mixed.data());
        cf32 y;
        if (tracking) {
            const size_t at = buf.size();
            for (size_t i = 0; i < n; i++) if (lpf.push(mixed[i], y)) buf.push_back(y);
            correctIq(at);
            track();
            return;
        }
        for (size_t i = 0; i < n; i++) {
            if (up == 2) {
                cf32 y0, y1;
                upf.push(mixed[i], y0, y1);
                if (lpf.push(y0, y)) searchSample(y);
                if (lpf.push(y1, y)) searchSample(y);
            } else if (lpf.push(mixed[i], y)) searchSample(y);
        }
    }
};

Fy3Receiver::Fy3Receiver(int product) : p_(std::make_unique<Impl>(product ? 1 : 0)) {}
Fy3Receiver::~Fy3Receiver() = default;
int Fy3Receiver::product() const { return p_->prod; }

void Fy3Receiver::configure(double r) { std::lock_guard<std::mutex> lk(p_->mu); p_->rateSet = r; p_->resetReq = true; }
void Fy3Receiver::setSignalOffset(double hz) { std::lock_guard<std::mutex> lk(p_->mu); if (hz != p_->offsetSet) { p_->offsetSet = hz; p_->resetReq = true; } }
void Fy3Receiver::setPreset(int v) {
    int n; fy3Presets(p_->prod, n);
    v = std::clamp(v, 0, n);
    if (p_->presetSet.exchange(v) != v) p_->resetReq = true;
}
int Fy3Receiver::preset() const { return p_->presetSet.load(); }
void Fy3Receiver::setSymbolRate(double hz) { std::lock_guard<std::mutex> lk(p_->mu); hz = std::max(0.0, hz); if (hz != p_->rsSet) { p_->rsSet = hz; p_->resetReq = true; } }
void Fy3Receiver::setRolloff(double a) { std::lock_guard<std::mutex> lk(p_->mu); a = std::clamp(a, 0.0, 1.0); if (a != p_->alphaSet) { p_->alphaSet = a; p_->resetReq = true; } }
bool Fy3Receiver::ready() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->rateSet >= (p_->prod ? fy3MptTuning() : fy3AhrptTuning()).minSampleRate - 1; }
void Fy3Receiver::reset() { p_->resetReq = true; }
void Fy3Receiver::clearImage() { p_->clearReq = true; }
void Fy3Receiver::clearResults() { clearImage(); }

void Fy3Receiver::feed(const cf32* x, size_t n) {
    Impl& m = *p_;
    if (m.resetReq.exchange(false)) m.resetState();
    if (m.clearReq.exchange(false)) m.newImages();
    if (m.rate <= 0 || !m.rateFits() || n == 0) {
        if (m.rate > 0) { m.nIn += (int64_t)n; if ((double)m.nIn >= m.nextReport) { m.nextReport += kPubSec * m.rate; m.report(); } }
        return;
    }
    m.run(x, n);
}

uint64_t Fy3Receiver::idleInputSamples() const { return p_->idleTotal; }

bool Fy3Receiver::telemetry(Fy3Telemetry& out, uint64_t lastSeq) {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (p_->pub.seq <= lastSeq) return false;
    out = p_->pub;
    return true;
}

void Fy3Receiver::setLogCallback(std::function<void(const std::string&)> cb) { std::lock_guard<std::mutex> lk(p_->mu); p_->log = std::move(cb); }

} // namespace dect2
