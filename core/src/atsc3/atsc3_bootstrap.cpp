// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/common/diag.h"
#include "dect2/common/mathconst.h"
#include "dect2/common/stage_prof.h"
#include "dect2/atsc3/atsc3_bootstrap.h"
#include "dect2/dsp/fftutil.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <mutex>

namespace dect2 {
namespace atsc3 {

namespace {

constexpr int kN = kBootstrapFft;
constexpr int kNzc = 1499;
constexpr int kNh = (kNzc - 1) / 2;      // 749
constexpr int kLenB = 504, kLenC = 520;
constexpr int kZcRoot = 137;             // major version 0
constexpr int kSeeds[8] = {0x019D, 0x00ED, 0x01E8, 0x00E8, 0x00FB, 0x0021, 0x0054, 0x00EC};
constexpr int kMaxSymbols = 8;

// The PN sequence of A/321 5.2.2, x^16 + x^15 + x^14 + x + 1 as a Fibonacci register: the output is bit 0, the register moves towards bit 0 and
// the sum of bits 0, 1, 14 and 15 enters at bit 15. This matches a hardware modulator; the Galois form of the polynomial gives another sequence.
std::vector<uint8_t> pnBits(int seed, int count) {
    std::vector<uint8_t> p(count);
    unsigned r = (unsigned)seed & 0xFFFF;
    for (int i = 0; i < count; i++) {
        p[i] = r & 1;
        const unsigned in = (r ^ (r >> 1) ^ (r >> 14) ^ (r >> 15)) & 1;
        r = (r >> 1) | (in << 15);
    }
    return p;
}

// Frequency-domain values of bootstrap symbol n (before the sign flip of the last symbol): Zadoff-Chu sequence times the PN sequence,
// mirrored around the DC carrier, mapped to the 2048 IFFT bins.
void freqSymbol(const std::vector<uint8_t>& pn, int n, std::vector<cf32>& X) {
    X.assign(kN, cf32(0, 0));
    for (int k = -kNh; k <= kNh; k++) {
        if (k == 0) continue;   // the DC carrier is null
        int idx = k + kNh;
        double ph = -M_PI * kZcRoot * (double)idx * (idx + 1) / kNzc;
        int pi = k < 0 ? (n + 1) * kNh + k : (n + 1) * kNh - k;
        float c = pn[pi] ? -1.f : 1.f;
        X[(k + kN) % kN] = cf32((float)std::cos(ph) * c, (float)std::sin(ph) * c);
    }
}

// Relative cyclic shift for 8 signalling bits b[0..7] (b[0] is the most significant), with the Gray code of A/321 5.3.2.
int relativeShift(const int* b, int nb) {
    int m = 0;
    for (int i = 0; i <= 10; i++) {
        int bit;
        if (i > 10 - nb) { int s = 0; for (int k = 0; k <= 10 - i; k++) s ^= b[k]; bit = s & 1; }
        else if (i == 10 - nb) bit = 1;
        else bit = 0;
        m |= bit << i;
    }
    return m;
}

void timeSymbol(Fft& fft, const std::vector<cf32>& X, int shift, bool negate, bool cab, cf32* out) {
    std::vector<cf32> a(kN);
    for (int i = 0; i < kN; i++) a[i] = negate ? -X[i] : X[i];
    fft.inverse(a.data());
    std::vector<cf32> A(kN);
    for (int t = 0; t < kN; t++) A[t] = a[(t + shift) % kN];
    auto rot = [](double turns) { return cf32((float)std::cos(2 * M_PI * turns), (float)std::sin(2 * M_PI * turns)); };
    const int L = kBootstrapSymbolLen;
    for (int i = 0; i < L; i++) {
        if (cab) {
            if (i < kLenC) out[i] = A[i + 1528];
            else if (i < kLenC + kN) out[i] = A[i - kLenC];
            else out[i] = A[i - 1024] * rot((double)i / kN);
        } else {
            if (i < kLenB) out[i] = A[i + 1528] * rot(-(double)(i - kLenC) / kN);
            else if (i < 1024) out[i] = A[i + 1024];
            else out[i] = A[i - 1024];
        }
    }
}

std::vector<int> fieldBits(const Bootstrap& b, int symbol) {
    std::vector<int> v(8, 0);
    auto put = [&](int from, int count, int value) { for (int i = 0; i < count; i++) v[from + i] = (value >> (count - 1 - i)) & 1; };
    if (symbol == 1) { put(0, 1, (b.eaWakeUp >> 1) & 1); put(1, 5, b.minTimeToNext); put(6, 2, b.systemBandwidth); }
    else if (symbol == 2) { put(0, 1, b.eaWakeUp & 1); put(1, 7, b.bsrCoefficient); }
    else if (symbol == 3) put(0, 8, b.preambleStructure);
    return v;
}

int bitsToInt(const int* b, int n) { int v = 0; for (int i = 0; i < n; i++) v = (v << 1) | b[i]; return v; }

} // namespace

double postBootstrapRate(const Bootstrap& b) { return (b.bsrCoefficient + 16) * 384000.0; }

int minTimeToNextMs(int x) {
    if (x < 8) return 50 * x + 50;
    if (x < 16) return 100 * (x - 8) + 500;
    if (x < 24) return 200 * (x - 16) + 1300;
    return 400 * (x - 24) + 2900;
}

double bandwidthHz(int bw) { return bw == 0 ? 6e6 : bw == 1 ? 7e6 : bw == 2 ? 8e6 : 0; }

std::vector<cf32> generateBootstrap(const Bootstrap& b) {
    int ns = std::max(1, std::min(kMaxSymbols, b.numSymbols));
    auto pn = pnBits(kSeeds[b.minorVersion & 7], (kMaxSymbols + 1) * kNh);
    Fft fft(kN);
    std::vector<cf32> out((size_t)ns * kBootstrapSymbolLen), X;
    // the inverse FFT is a plain sum over the carriers; scale to unit power per sample
    float scale = 1.f / std::sqrt((float)(kNzc - 1));
    int absShift = 0;
    for (int n = 0; n < ns; n++) {
        freqSymbol(pn, n, X);
        for (auto& v : X) v *= scale;
        if (n > 0) {
            int bits[8];
            auto f = fieldBits(b, n);
            for (int i = 0; i < 8; i++) bits[i] = f[i];
            int rel = n <= 3 ? relativeShift(bits, 8) : relativeShift(bits, 0);
            absShift = (absShift + rel) % kN;
        }
        timeSymbol(fft, X, absShift, n == ns - 1, n == 0, out.data() + (size_t)n * kBootstrapSymbolLen);
    }
    return out;
}

namespace {

// What the search correlates with: the conjugate spectrum of the first bootstrap symbol of one seed at one block size, and the symbol's energy.
struct SeedRef {
    std::once_flag once;
    std::vector<cf32> spectrum;
    double energy = 0;
};

constexpr int kBlockTrack = 4096, kBlockSmall = 32768, kBlockLarge = 65536;

// built on first use and kept: eight seeds, three block sizes
const SeedRef& seedRef(int seed, int block) {
    static SeedRef cache[8][3];
    SeedRef& r = cache[seed][block == kBlockLarge ? 1 : block == kBlockSmall ? 0 : 2];
    std::call_once(r.once, [&] {
        std::vector<cf32> X;
        freqSymbol(pnBits(kSeeds[seed], (kMaxSymbols + 1) * kNh), 0, X);
        const float scale = 1.f / std::sqrt((float)(kNzc - 1));
        for (auto& v : X) v *= scale;
        Fft small(kN), big(block);
        r.spectrum.assign((size_t)block, cf32(0, 0));
        timeSymbol(small, X, 0, false, true, r.spectrum.data());
        for (int i = 0; i < kBootstrapSymbolLen; i++) r.energy += std::norm(r.spectrum[(size_t)i]);
        big.forward(r.spectrum.data());
        for (auto& v : r.spectrum) v = std::conj(v);
    });
    return r;
}

} // namespace

Detection detectBootstrap(const cf32* x, size_t n, int seedOnly) {
    Detection d;
    const int L = kBootstrapSymbolLen;
    if (n < (size_t)4 * L) return d;
    Fft fft(kN);
    const int s0 = seedOnly >= 0 && seedOnly < 8 ? seedOnly : 0, s1 = seedOnly >= 0 && seedOnly < 8 ? seedOnly + 1 : 8;
    // correlation by overlap and save, with a smaller block for a short input; one of 4096 when the bootstrap can only begin at the first
    // 1025 places (a tracked one)
    const int F = n - (size_t)4 * L <= (size_t)(kBlockTrack - L) ? kBlockTrack : n <= (size_t)kBlockSmall ? kBlockSmall : kBlockLarge;
    Fft big(F);
    const SeedRef* refs[8] = {};
    for (int s = s0; s < s1; s++) refs[s] = &seedRef(s, F);
    std::vector<double> csum(n + 1, 0.0);
    for (size_t i = 0; i < n; i++) csum[i + 1] = csum[i] + std::norm(x[i]);

    long bestPos = -1; int bestSeed = 0; double bestM = 0;
    size_t lastStart = n - (size_t)4 * L;   // keep room for four symbols
    std::vector<cf32> blk(F), prod(F);
#if defined(__x86_64__) || defined(_M_X64)
    // x86: the products written out (the complex operator's NaN check keeps that loop scalar) and the metric compared squared (std::abs of a
    // complex is a hypotf() call in libm there): the same products, the same order of the metric
    constexpr bool kX86 = true;
#else
    constexpr bool kX86 = false;
#endif
    double bestM2 = 0;
    for (size_t p0 = 0; p0 <= lastStart; p0 += F - L) {
        size_t m = std::min<size_t>(F, n - p0);
        std::fill(blk.begin(), blk.end(), cf32(0, 0));
        for (size_t i = 0; i < m; i++) blk[i] = x[p0 + i];
        big.forward(blk.data());
        for (int s = s0; s < s1; s++) {
            const cf32* tf = refs[s]->spectrum.data();
            const double Et = refs[s]->energy;
            if (kX86) {
                const float* a = reinterpret_cast<const float*>(blk.data());
                const float* b = reinterpret_cast<const float*>(tf);
                float* o = reinterpret_cast<float*>(prod.data());
                for (int i = 0; i < F; i++) {
                    const float ar = a[2 * i], ai = a[2 * i + 1], br = b[2 * i], bi = b[2 * i + 1];
                    o[2 * i] = ar * br - ai * bi; o[2 * i + 1] = ar * bi + ai * br;
                }
            } else
                for (int i = 0; i < F; i++) prod[i] = blk[i] * tf[i];
            big.inverse(prod.data());   // sum over e^{+j}: with the forward transforms above this is F times the cross-correlation
            const double ff = (double)F * F;
            for (int i = 0; i + L <= (int)m && i < F - L + 1 && p0 + i <= lastStart; i++) {
                double ew = csum[p0 + i + L] - csum[p0 + i];
                if (ew <= 0) continue;
                if (kX86) {
                    const double pr = prod[i].real(), pi = prod[i].imag();
                    const double m2 = (pr * pr + pi * pi) / ff / (Et * ew);
                    if (m2 > bestM2) { bestM2 = m2; bestPos = (long)(p0 + i); bestSeed = s; }
                    continue;
                }
                double met = math::mag(prod[i]) / F / std::sqrt(Et * ew);
                if (met > bestM) { bestM = met; bestPos = (long)(p0 + i); bestSeed = s; }
            }
        }
    }
    if (kX86) bestM = std::sqrt(bestM2);
    d.metric = (float)bestM;
    if (bestM < 0.2 || bestPos < 0) return d;
    d.found = true;
    d.start = bestPos;
    d.info.minorVersion = bestSeed;

    // read the symbols: the cyclic shift of each is found by correlating its spectrum with the known one
    const auto pn = pnBits(kSeeds[bestSeed], (kMaxSymbols + 1) * kNh);
    std::vector<cf32> X, Y(kN), Z(kN);
    float sc = 1.f / std::sqrt((float)(kNzc - 1));
    cf32 prevPeak(1, 0);
    int prevShift = 0;
    int nsym = 0;
    int rel[kMaxSymbols] = {0};
    bool ok = true;
    for (int s = 0; s < kMaxSymbols; s++) {
        size_t base = (size_t)bestPos + (size_t)s * L;
        if (base + L > n) { ok = false; break; }
        size_t aStart = base + (s == 0 ? kLenC : 1024);
        for (int i = 0; i < kN; i++) Y[i] = x[aStart + i];
        fft.forward(Y.data());
        freqSymbol(pn, s, X);
        for (auto& v : X) v *= sc;
        for (int i = 0; i < kN; i++) Z[i] = Y[i] * std::conj(X[i]);
        fft.forward(Z.data());
        int pk = 0; float pv = 0;
        for (int t = 0; t < kN; t++) { float a = math::mag(Z[t]); if (a > pv) { pv = a; pk = t; } }
        cf32 peak = Z[pk];
        if (s > 0) {
            rel[s] = ((pk - prevShift) % kN + kN) % kN;
            if ((peak * std::conj(prevPeak)).real() < 0) { nsym = s + 1; break; }   // the phase inversion marks the last symbol
        }
        prevShift = pk;
        prevPeak = peak;
    }
    if (!ok || nsym < 4) {
        DIAG_DEBUG_EVERY(129921, 5.0, "An ATSC 3.0 bootstrap candidate was found but %s, so it is rejected and the search goes on.", !ok ? "the capture ends before its symbols do" : "it has fewer than 4 symbols");
        return d;
    }
    d.info.numSymbols = nsym;
    d.valid = true;
    int fields[4][8] = {};
    for (int s = 1; s <= 3; s++) {
        // M~ = 8q + 4 for eight signalling bits: round to the nearest such value and check how far off it was
        int q = (int)std::lround((rel[s] - 4) / 8.0) & 255;
        int diff = ((rel[s] - (q * 8 + 4)) % kN + kN + kN / 2) % kN - kN / 2;
        if (std::abs(diff) > 3) d.valid = false;
        int m[8];
        for (int i = 0; i < 8; i++) m[i] = (q >> (7 - i)) & 1;   // m[0] = m10 ... m[7] = m3
        fields[s][0] = m[0];
        for (int k = 1; k < 8; k++) fields[s][k] = m[k] ^ m[k - 1];
    }
    d.info.eaWakeUp = (fields[1][0] << 1) | fields[2][0];
    d.info.minTimeToNext = bitsToInt(&fields[1][1], 5);
    d.info.systemBandwidth = bitsToInt(&fields[1][6], 2);
    d.info.bsrCoefficient = bitsToInt(&fields[2][1], 7);
    d.info.preambleStructure = bitsToInt(fields[3], 8);
    if (d.info.bsrCoefficient > 80) d.valid = false;
    if (!d.valid) DIAG_DEBUG_EVERY(763177, 5.0, "An ATSC 3.0 bootstrap candidate has signalling fields that are out of range (sample rate coefficient %d, at most 80), so it is rejected and the search goes on.", d.info.bsrCoefficient);
    return d;
}

} // namespace atsc3
} // namespace dect2
