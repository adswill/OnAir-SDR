// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// ISDB-S: the coding of a frame, see isdbs_fec.h.
#include "isdbs_fec.h"
#include "dect2/common/bits.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstring>
#include <limits>
#if (defined(__ARM_NEON) && defined(__aarch64__)) && !defined(DECT2_NO_SIMD)
#include <arm_neon.h>
#define ISDBS_NEON 1
#elif defined(__SSE2__) && !defined(DECT2_NO_SIMD)
#include <immintrin.h>
#define ISDBS_SSE2 1
#endif

namespace dect2 {
namespace isdbs {

namespace {
constexpr float kInvSqrt2 = 0.70710678118f;
// puncturing (BO.1408 Table 2, the same patterns as DVB-S): per period of k steps, which of X and Y are sent; sent bits go out X first.
// The serial bits then fill the QPSK symbols I first (P1 = I, P0 = Q), or one BPSK symbol each.
struct Punct { int k; const char* x; const char* y; };
const Punct& punct(int mod) {
    static const Punct p12{1, "1", "1"}, p23{2, "10", "11"}, p34{3, "101", "110"}, p56{5, "10101", "11010"}, p78{7, "1000101", "1111010"};
    switch (mod) {
    case kQpsk23: return p23;
    case kQpsk34: return p34;
    case kQpsk56: return p56;
    case kQpsk78: return p78;
    default: return p12;
    }
}
}  // namespace

unsigned convOut(unsigned state, int in) {
    const unsigned w = ((unsigned)in << 6) | (state & 63);   // bit 6 the input, bit 5 the previous input .. bit 0 six inputs back
    return (unsigned)((bits::parity32(w & 0171) << 1) | bits::parity32(w & 0133));
}

unsigned w1State() {
    unsigned s = 0;
    for (int i = 0; i < 6; i++) s = convNext(s, (kW1 >> (15 - i)) & 1);
    return s;
}

void Layout::build(const Tmcc& t) {
    groups.clear();
    group.fill(-1);
    ordinal.fill(-1);
    ok = false;
    int slot = 0, step = kHeaderBits;
    for (int g = 0; g < kMaxGroups; g++) {
        if (!isMod(t.mode[g]) || t.count[g] <= 0) continue;
        Group G;
        G.mod = t.mode[g]; G.firstSlot = slot; G.count = t.count[g];
        if (slot + G.count > kSlots || G.count % slotUnit(G.mod)) return;
        G.step0 = step; G.steps = groupSteps(G.mod, G.count); G.sym0 = slot * kSlotSyms;
        const int u = slotUnit(G.mod), a = slotActive(G.mod);
        for (int q = 0; q < G.count; q++) {
            group[(size_t)(slot + q)] = (int)groups.size();
            const int pos = q % u;
            ordinal[(size_t)(slot + q)] = pos < a ? (q / u) * a + pos : -1;
        }
        groups.push_back(G);
        slot += G.count; step += G.steps;
    }
    totalSteps = step;
    ok = true;
}

// ============================================================================ energy dispersal
void prbs15(uint8_t* bits, size_t n) {
    // X1..X15 loaded with 1 0 0 1 0 1 0 1 0 0 0 0 0 0 0; the output X14 + X15 is fed back into X1
    uint8_t x[16] = {0, 1, 0, 0, 1, 0, 1, 0, 1, 0, 0, 0, 0, 0, 0, 0};
    for (size_t i = 0; i < n; i++) {
        const uint8_t o = x[14] ^ x[15];
        for (int k = 15; k > 1; k--) x[k] = x[k - 1];
        x[1] = o;
        bits[i] = o;
    }
}

namespace {
const std::vector<uint8_t>& mainPrbs() {
    // from the second byte of slot 1 of frame 1 to the end of the super-frame; it is read here as running on through the sync bytes it is
    // not added to (as in DVB-S): BO.1408 does not say
    static const std::vector<uint8_t> t = [] {
        const size_t nb = (size_t)kFramesPerSuper * kSlots * 204;
        std::vector<uint8_t> bits(nb * 8), by(nb);
        prbs15(bits.data(), bits.size());
        for (size_t i = 0; i < nb; i++) { unsigned v = 0; for (int k = 0; k < 8; k++) v = (v << 1) | bits[i * 8 + (size_t)k]; by[i] = (uint8_t)v; }
        return by;
    }();
    return t;
}
}  // namespace

const uint8_t* prbsRow(int f, int s) { return mainPrbs().data() + (f * kSlots + s) * 204; }

const std::vector<uint8_t>& tmccPrbs() {
    // started at the first TMCC bit after W1 of the first frame (BO.1408 6.4) and, as read here, clocked only over TMCC bits
    static const std::vector<uint8_t> t = [] { std::vector<uint8_t> v(kTmccCoded); prbs15(v.data(), v.size()); return v; }();
    return t;
}

void headerBits(const uint8_t* tmcc512, int f, uint8_t* out) {
    const auto& pr = tmccPrbs();
    const uint16_t end = f == 0 ? kW2 : kW3;
    for (int i = 0; i < 16; i++) out[i] = (kW1 >> (15 - i)) & 1;
    for (int i = 0; i < 64; i++) out[16 + i] = (uint8_t)((tmcc512[f * 64 + i] ^ pr[(size_t)(f * 64 + i)]) & 1);
    for (int i = 0; i < 16; i++) out[80 + i] = (end >> (15 - i)) & 1;
}

// ============================================================================ encoder
void FrameEncoder::encode(const Layout& L, const uint8_t* header, const std::vector<std::vector<uint8_t>>& groupBytes, cf32* frame, const float* burstIn) {
    // the outputs of every (input, state) worked out once: convOut counts bits, a library call per bit without the popcnt instruction
    static const auto kOut = [] { std::array<uint8_t, 128> t{}; for (unsigned w = 0; w < 128; w++) t[w] = (uint8_t)convOut(w & 63, (int)(w >> 6)); return t; }();
    auto convOut = [&](unsigned st, int in) { return (unsigned)kOut[((unsigned)in << 6) | (st & 63)]; };
    std::vector<cf32>& data = data_;   // kept: a frame's worth would otherwise be allocated (and its pages faulted in) every frame
    data.assign((size_t)kDataSyms + kHeaderSyms, cf32(0, 0));
    size_t ns = 0;
    auto bpskBit = [&](int c) { data[ns++] = cf32(c ? -1.f : 1.f, 0.f); };
    for (int i = 0; i < kHeaderBits; i++) {
        const unsigned o = convOut(state_, header[i]);
        state_ = convNext(state_, header[i]);
        bpskBit((int)(o >> 1)); bpskBit((int)(o & 1));   // P1 (X) then P0 (Y)
    }
    // the groups a byte at a time, the code state kept in a local (the bit order and the symbols as BO.1408 Figs. 12 and 14)
    static const auto kPsk = [] { std::array<cf32, 8> t{}; for (int l = 0; l < 8; l++) t[(size_t)l] = psk8Point(l); return t; }();
    unsigned st = state_;
    for (size_t g = 0; g < L.groups.size(); g++) {
        const Layout::Group& G = L.groups[g];
        const std::vector<uint8_t>& by = groupBytes[g];
        const size_t nbytes = by.size();
        ns = (size_t)kHeaderSyms + (size_t)G.sym0;
        const size_t symEnd = ns + (size_t)G.count * kSlotSyms;
        if (G.mod == kTc8psk23) {
            // a symbol per bit pair: the first bit uncoded (W), the second through the code (Y, X)
            const size_t nsym = ns < symEnd ? std::min(nbytes * 4, symEnd - ns) : 0;
            cf32* d = data.data() + ns;
            for (size_t q = 0; q < nsym; q++) {
                const unsigned v = by[q >> 2];
                const int sh = 6 - 2 * (int)(q & 3);
                const unsigned b1 = (v >> (sh + 1)) & 1, b0 = (v >> sh) & 1;
                const unsigned o = kOut[(b0 << 6) | st];
                st = ((st >> 1) | (b0 << 5)) & 63;
                d[q] = kPsk[(b1 << 2) | ((o & 1) << 1) | (o >> 1)];   // label (W, Y, X)
            }
            ns += nsym;
        } else {
            const Punct& P = punct(G.mod);
            bool sx[8], sy[8];
            for (int k = 0; k < P.k; k++) { sx[k] = P.x[k] == '1'; sy[k] = P.y[k] == '1'; }
            const bool bpsk = G.mod == kBpsk12;
            int ph = 0;
            bool held = false;     // QPSK: the I bit waiting for its Q bit
            unsigned hb = 0;
            auto emit = [&](unsigned c) {
                if (bpsk) { data[ns++] = cf32(c ? -1.f : 1.f, 0.f); return; }
                if (!held) { hb = c; held = true; return; }
                data[ns++] = cf32(hb ? -kInvSqrt2 : kInvSqrt2, c ? -kInvSqrt2 : kInvSqrt2);
                held = false;
            };
            for (size_t i = 0; i < nbytes; i++) {
                const unsigned v = by[i];
                for (int k = 7; k >= 0; k--) {
                    const unsigned b = (v >> k) & 1;
                    const unsigned o = kOut[(b << 6) | st];
                    st = ((st >> 1) | (b << 5)) & 63;
                    if (sx[ph]) emit(o >> 1);
                    if (sy[ph]) emit(o & 1);
                    if (++ph == P.k) ph = 0;
                }
            }
        }
    }
    state_ = st;
    // the frame: header, then 203 data symbols and 4 burst symbols at a time
    const float* burst = burstIn ? burstIn : burstSequence().data();
    for (int i = 0; i < kHeaderSyms; i++) frame[i] = data[(size_t)i];
    for (int j = 0; j < kBlocks; j++) {
        cf32* b = frame + kHeaderSyms + j * kBlockSyms;
        memcpy(b, &data[(size_t)(kHeaderSyms + j * kBlockData)], kBlockData * sizeof(cf32));
        for (int i = 0; i < kBurstSyms; i++) b[kBlockData + i] = cf32(burst[(size_t)(j * kBurstSyms + i)], 0.f);
    }
}

// ============================================================================ decoder
float viterbi(const Branch* b, int n, int startState, int endState, const int8_t* forced, uint8_t* bits, uint8_t* states) {
    const float kNeg = -1e30f;
    alignas(64) float pm[64], npm[64];
    for (int s = 0; s < 64; s++) pm[s] = startState < 0 || s == startState ? 0.f : kNeg;
    // The two branches into state j (input 0) come from 2j and 2j + 1; into j + 32 (input 1) from the same two. Both generators use the
    // input and the oldest bit, so flipping either flips both outputs: with a the output of 2j -> j, the branch 2j + 1 -> j sends a ^ 3,
    // 2j -> j + 32 sends a ^ 3 and 2j + 1 -> j + 32 sends a. The sums and comparisons are the same as one state at a time; laid out like this
    // the loop over the states vectorises.
    static const auto outA = [] { std::array<uint8_t, 32> t{}; for (int j = 0; j < 32; j++) t[(size_t)j] = (uint8_t)convOut((unsigned)(j << 1), 0); return t; }();
    thread_local std::vector<uint8_t> dec;   // the decision of each state at each step (1: from the odd predecessor)
    if (dec.size() < (size_t)n * 64) dec.resize((size_t)n * 64);
    double acc = 0;
    for (int t = 0; t < n; t++) {
        const float* m = b[t].m;
        alignas(64) float bA[32], bB[32];
        for (int j = 0; j < 32; j++) {   // selects rather than indexed loads: this loop vectorises too
            const int a = outA[(size_t)j];
            bA[j] = a == 0 ? m[0] : a == 1 ? m[1] : a == 2 ? m[2] : m[3];
            bB[j] = a == 0 ? m[3] : a == 1 ? m[2] : a == 2 ? m[1] : m[0];
        }
        uint8_t* d = &dec[(size_t)t * 64];
        for (int j = 0; j < 32; j++) {
            const float e = pm[2 * j], o = pm[2 * j + 1];
            const float c0 = e + bA[j], c1 = o + bB[j];
            const float c2 = e + bB[j], c3 = o + bA[j];
            d[j] = c1 > c0; npm[j] = c1 > c0 ? c1 : c0;
            d[j + 32] = c3 > c2; npm[j + 32] = c3 > c2 ? c3 : c2;
        }
        const int f = forced ? forced[t] : -1;
        if (f == 0) for (int s = 32; s < 64; s++) npm[s] = kNeg;
        else if (f == 1) for (int s = 0; s < 32; s++) npm[s] = kNeg;
        float h8[8];   // the largest metric, in eight lanes (the same value as one at a time)
        for (int k = 0; k < 8; k++) h8[k] = npm[k];
        for (int s = 8; s < 64; s += 8) for (int k = 0; k < 8; k++) h8[k] = std::max(h8[k], npm[s + k]);
        float hi = kNeg;
        for (int k = 0; k < 8; k++) hi = std::max(hi, h8[k]);
        for (int s = 0; s < 64; s++) pm[s] = npm[s] < -1e29f ? kNeg : npm[s] - hi;
        acc += hi;
    }
    int s = endState;
    if (s < 0) { s = 0; for (int q = 1; q < 64; q++) if (pm[q] > pm[s]) s = q; }
    const float metric = (float)(acc + pm[s]);
    if (states) states[n] = (uint8_t)s;
    for (int t = n - 1; t >= 0; t--) {
        bits[t] = (uint8_t)(s >> 5);
        s = ((s & 31) << 1) | (int)dec[(size_t)t * 64 + (size_t)s];
        if (states) states[t] = (uint8_t)s;
    }
    return metric;
}

void headerBranches(const cf32* frame, Branch* out, int nbits) {
    for (int i = 0; i < nbits; i++) {
        const float x = 2.f * frame[2 * i].real(), y = 2.f * frame[2 * i + 1].real();
        Branch& B = out[i];
        B.m[0] = x + y; B.m[1] = x - y; B.m[2] = -x + y; B.m[3] = -x - y;
    }
}

void groupBranches(const Layout& L, int g, const cf32* frame, Branch* out) {
    const Layout::Group& G = L.groups[(size_t)g];
    const int nSym = G.count * kSlotSyms;
    if (G.mod == kTc8psk23) {
        cf32 p0[4];
        for (int xy = 0; xy < 4; xy++) p0[xy] = std::conj(psk8Point(((xy & 1) << 1) | (xy >> 1)));   // W = 0, Y = xy & 1, X = xy >> 1
        for (int i = 0; i < nSym; i++) {
            const cf32 r = frame[dataPos(G.sym0 + i)];
            Branch& B = out[i];
            for (int xy = 0; xy < 4; xy++) B.m[xy] = 2.f * std::fabs((r * p0[xy]).real());   // the better of the two points W = 0, 1 (opposite)
        }
        return;
    }
    // soft values of the serial coded bits (> 0 means bit 0), in the order they were sent
    std::vector<float> ser;
    ser.reserve((size_t)nSym * 2);
    if (G.mod == kBpsk12) for (int i = 0; i < nSym; i++) ser.push_back(2.f * frame[dataPos(G.sym0 + i)].real());
    else for (int i = 0; i < nSym; i++) { const cf32 r = frame[dataPos(G.sym0 + i)]; ser.push_back(2.f * kInvSqrt2 * r.real()); ser.push_back(2.f * kInvSqrt2 * r.imag()); }
    const Punct& P = punct(G.mod);
    size_t k = 0;
    for (int t = 0; t < G.steps; t++) {
        const int ph = t % P.k;
        float x = 0, y = 0;
        if (P.x[ph] == '1' && k < ser.size()) x = ser[k++];
        if (P.y[ph] == '1' && k < ser.size()) y = ser[k++];
        Branch& B = out[t];
        B.m[0] = x + y; B.m[1] = x - y; B.m[2] = -x + y; B.m[3] = -x - y;
    }
}

void tc8Uncoded(const Layout& L, int g, const cf32* frame, const uint8_t* states, const uint8_t* bits, int from, int to, uint8_t* w) {
    const Layout::Group& G = L.groups[(size_t)g];
    for (int i = from; i < to; i++) {
        const unsigned o = convOut(states[i - from], bits[i - from]);
        const cf32 p = psk8Point((int)(((o & 1) << 1) | (o >> 1)));
        w[i - from] = (frame[dataPos(G.sym0 + i)] * std::conj(p)).real() < 0 ? 1 : 0;
    }
}

// ============================================================================ decoder in 16 bit integers
namespace {
constexpr float kAmp = 2048.f;               // a symbol of unit amplitude; the front end keeps them below 8
constexpr int kBitMax = kCostMax / 2;        // the cost of one wrong coded bit

DECT2_SIMD_BODY void quantBody(const cf32* in, int n, int16_t* re, int16_t* im) {
    const float* x = reinterpret_cast<const float*>(in);
    for (int i = 0; i < n; i++) {
        float a = x[2 * i] * kAmp, b = x[2 * i + 1] * kAmp;
        a = a < 16383.f ? a : 16383.f; b = b < 16383.f ? b : 16383.f;
        a = a > -16383.f ? a : -16383.f; b = b > -16383.f ? b : -16383.f;
        re[i] = (int16_t)(int32_t)a; im[i] = (int16_t)(int32_t)b;
    }
}
DECT2_AVX2_DISPATCH(void, quant, (const cf32* in, int n, int16_t* re, int16_t* im), (in, n, re, im))

inline int iabs(int v) { return v < 0 ? -v : v; }

// TC8PSK. The four pairs of opposite points lie on the lines at 0, 45, 90 and 135 degrees; `line` tells which one a coded pair is on and
// `flip` whether its point W = 0 is on the far side.
struct Axes { int line[4]; uint8_t flip[4]; };
const Axes& axes() {
    static const Axes a = [] {
        Axes t{};
        const float c = kInvSqrt2;
        const cf32 dir[4] = {cf32(1, 0), cf32(c, c), cf32(0, 1), cf32(-c, c)};
        for (int xy = 0; xy < 4; xy++) {
            const cf32 p = psk8Point(((xy & 1) << 1) | (xy >> 1));   // W = 0, Y = xy & 1, X = xy >> 1
            for (int l = 0; l < 4; l++) {
                const float v = (p * std::conj(dir[l])).real();
                if (std::fabs(v) > 0.99f) { t.line[xy] = l; t.flip[xy] = v < 0; }
            }
        }
        return t;
    }();
    return a;
}

DECT2_SIMD_BODY void tc8CostsBody(const int16_t* re, const int16_t* im, int n, const Axes& ax, Cost* out, uint8_t* sign) {
    int16_t mag[4][256], neg[4][256];
    for (int i = 0; i < n; i++) {
        const int a = re[i], b = im[i];
        const int u = ((a + b) * 11585) >> 14, v = ((b - a) * 11585) >> 14;
        const int m0 = iabs(a), m1 = iabs(u), m2 = iabs(b), m3 = iabs(v);
        mag[0][i] = (int16_t)m0; mag[1][i] = (int16_t)m1; mag[2][i] = (int16_t)m2; mag[3][i] = (int16_t)m3;
        neg[0][i] = (int16_t)(a < 0); neg[1][i] = (int16_t)(u < 0); neg[2][i] = (int16_t)(b < 0); neg[3][i] = (int16_t)(v < 0);
    }
    const int16_t* m[4]; const int16_t* g[4];
    for (int k = 0; k < 4; k++) { m[k] = mag[ax.line[k]]; g[k] = neg[ax.line[k]]; }
    const int f = ax.flip[0] | ax.flip[1] << 1 | ax.flip[2] << 2 | ax.flip[3] << 3;
    int16_t* o = out[0].c;
    for (int i = 0; i < n; i++) {
        const int16_t a = m[0][i], b = m[1][i], c = m[2][i], d = m[3][i];
        const int16_t p = a > b ? a : b, q = c > d ? c : d, top = p > q ? p : q;
        o[4 * i] = (int16_t)((int16_t)(top - a + 8) >> 4); o[4 * i + 1] = (int16_t)((int16_t)(top - b + 8) >> 4);
        o[4 * i + 2] = (int16_t)((int16_t)(top - c + 8) >> 4); o[4 * i + 3] = (int16_t)((int16_t)(top - d + 8) >> 4);
    }
    for (int i = 0; i < n; i++) sign[i] = (uint8_t)((g[0][i] | g[1][i] << 1 | g[2][i] << 2 | g[3][i] << 3) ^ f);
}
DECT2_AVX2_DISPATCH(void, tc8Costs, (const int16_t* re, const int16_t* im, int n, const Axes& ax, Cost* out, uint8_t* sign), (re, im, n, ax, out, sign))

// from the soft bits x and y of each step (> 0 means 0; what they cost when they are wrong)
DECT2_SIMD_BODY void bitCostsBody(const int16_t* x, const int16_t* y, int n, Cost* out) {
    int16_t* o = out[0].c;
    for (int i = 0; i < n; i++) {
        const int16_t a = x[i], b = y[i];
        const int16_t x0 = a < 0 ? (int16_t)-a : (int16_t)0, x1 = a > 0 ? a : (int16_t)0, y0 = b < 0 ? (int16_t)-b : (int16_t)0, y1 = b > 0 ? b : (int16_t)0;
        o[4 * i] = (int16_t)(x0 + y0); o[4 * i + 1] = (int16_t)(x0 + y1); o[4 * i + 2] = (int16_t)(x1 + y0); o[4 * i + 3] = (int16_t)(x1 + y1);
    }
}
DECT2_AVX2_DISPATCH(void, bitCosts, (const int16_t* x, const int16_t* y, int n, Cost* out), (x, y, n, out))

DECT2_SIMD_BODY void softBitsBody(const int16_t* v, int n, int mul, int16_t* out) {
    for (int i = 0; i < n; i++) {
        int q = (v[i] * mul) >> 14;
        q = q < kBitMax ? q : kBitMax;
        out[i] = (int16_t)(q > -kBitMax ? q : -kBitMax);
    }
}
DECT2_AVX2_DISPATCH(void, softBits, (const int16_t* v, int n, int mul, int16_t* out), (v, n, mul, out))
constexpr int kMulBpsk = 2048;               // 64 * 4 for a unit amplitude (kAmp), in 1 / 2^14
constexpr int kMulQpsk = 1448;               // 64 * 4 / sqrt(2)

// what a step's register (input, state before) sends
const std::array<uint8_t, 128>& outputs() {
    static const std::array<uint8_t, 128> t = [] { std::array<uint8_t, 128> v{}; for (unsigned w = 0; w < 128; w++) v[w] = (uint8_t)convOut(w & 63, (int)(w >> 6)); return v; }();
    return t;
}

// The path costs grow by at most kCostMax a step and lie at most 6 kCostMax apart: with the smallest taken off every eight steps they stay
// below 14 * 2046 + the rounding, inside 16 bits.
constexpr int kNorm = 8;
constexpr int kNorm8 = 8;                    // the same in the byte decoder (what is lost there is noticed)
constexpr int16_t kFar = 6 * kCostMax;       // a state that is not the start

// Add, compare, select for all steps; dec[t] bit s: state s after step t came from the odd one of its two predecessors.
// The branches into state j (input 0) come from 2j and 2j + 1, those into j + 32 (input 1) from the same two. Both generators use the input
// and the oldest bit, so flipping either flips both outputs: with a what 2j -> j sends, 2j + 1 -> j and 2j -> j + 32 send a ^ 3 and
// 2j + 1 -> j + 32 sends a. The outputs are linear in the state, so that the vector of j = 8 v .. 8 v + 7 is one of only four
// arrangements of the step's costs.
struct Arrange { uint8_t perm[8]; uint8_t block[4]; };   // a(j) = perm[j & 7] ^ block[j >> 3]
const Arrange& arrange() {
    static const Arrange a = [] {
        Arrange t{};
        for (int j = 0; j < 8; j++) t.perm[j] = (uint8_t)convOut((unsigned)(j << 1), 0);
        for (int v = 0; v < 4; v++) t.block[v] = (uint8_t)convOut((unsigned)(v << 4), 0);
        return t;
    }();
    return a;
}

#if defined(ISDBS_NEON)
void acs(const Cost* c, int n, int16_t* pm0, uint64_t* dec) {
    const Arrange& ar = arrange();
    uint8x16_t idx[4];
    for (int k = 0; k < 4; k++) {
        uint8_t b[16];
        for (int j = 0; j < 8; j++) { const int e = ar.perm[j] ^ k; b[2 * j] = (uint8_t)(2 * e); b[2 * j + 1] = (uint8_t)(2 * e + 1); }
        idx[k] = vld1q_u8(b);
    }
    static const uint8_t kBit[16] = {1, 2, 4, 8, 16, 32, 64, 128, 1, 2, 4, 8, 16, 32, 64, 128};
    const uint8x16_t bit = vld1q_u8(kBit);
    const int k0 = ar.block[0], k1 = ar.block[1], k2 = ar.block[2], k3 = ar.block[3];
    int16x8_t p0 = vld1q_s16(pm0), p1 = vld1q_s16(pm0 + 8), p2 = vld1q_s16(pm0 + 16), p3 = vld1q_s16(pm0 + 24);
    int16x8_t p4 = vld1q_s16(pm0 + 32), p5 = vld1q_s16(pm0 + 40), p6 = vld1q_s16(pm0 + 48), p7 = vld1q_s16(pm0 + 56);
    for (int t = 0; t < n; t++) {
        const uint8x16_t cv = vreinterpretq_u8_s16(vcombine_s16(vld1_s16(c[t].c), vdup_n_s16(0)));
        const int16x8_t b[4] = {vreinterpretq_s16_u8(vqtbl1q_u8(cv, idx[0])), vreinterpretq_s16_u8(vqtbl1q_u8(cv, idx[1])),
                                vreinterpretq_s16_u8(vqtbl1q_u8(cv, idx[2])), vreinterpretq_s16_u8(vqtbl1q_u8(cv, idx[3]))};
        int16x8_t lo[4], hi[4];
        uint8x16_t dl[2], dh[2];
        uint16x8_t gl[4], gh[4];
        const auto fly = [&](int v, int16x8_t a, int16x8_t z, int k) __attribute__((always_inline)) {
            const int16x8_t e = vuzp1q_s16(a, z), o = vuzp2q_s16(a, z);
            const int16x8_t c0 = vaddq_s16(e, b[k]), c1 = vaddq_s16(o, b[k ^ 3]), c2 = vaddq_s16(e, b[k ^ 3]), c3 = vaddq_s16(o, b[k]);
            lo[v] = vminq_s16(c0, c1); hi[v] = vminq_s16(c2, c3);
            gl[v] = vcgtq_s16(c0, c1); gh[v] = vcgtq_s16(c2, c3);
        };
        fly(0, p0, p1, k0); fly(1, p2, p3, k1); fly(2, p4, p5, k2); fly(3, p6, p7, k3);
        for (int k = 0; k < 2; k++) {
            dl[k] = vandq_u8(vuzp1q_u8(vreinterpretq_u8_u16(gl[2 * k]), vreinterpretq_u8_u16(gl[2 * k + 1])), bit);
            dh[k] = vandq_u8(vuzp1q_u8(vreinterpretq_u8_u16(gh[2 * k]), vreinterpretq_u8_u16(gh[2 * k + 1])), bit);
        }
        const uint8x16_t s = vpaddq_u8(vpaddq_u8(dl[0], dl[1]), vpaddq_u8(dh[0], dh[1]));
        dec[t] = vgetq_lane_u64(vreinterpretq_u64_u8(vpaddq_u8(s, s)), 0);
        p0 = lo[0]; p1 = lo[1]; p2 = lo[2]; p3 = lo[3]; p4 = hi[0]; p5 = hi[1]; p6 = hi[2]; p7 = hi[3];
        if ((t & (kNorm - 1)) == kNorm - 1) {
            const int16x8_t m = vminq_s16(vminq_s16(vminq_s16(p0, p1), vminq_s16(p2, p3)), vminq_s16(vminq_s16(p4, p5), vminq_s16(p6, p7)));
            const int16x8_t w = vdupq_n_s16(vminvq_s16(m));
            p0 = vsubq_s16(p0, w); p1 = vsubq_s16(p1, w); p2 = vsubq_s16(p2, w); p3 = vsubq_s16(p3, w);
            p4 = vsubq_s16(p4, w); p5 = vsubq_s16(p5, w); p6 = vsubq_s16(p6, w); p7 = vsubq_s16(p7, w);
        }
    }
    const int16x8_t p[8] = {p0, p1, p2, p3, p4, p5, p6, p7};
    for (int k = 0; k < 8; k++) vst1q_s16(pm0 + 8 * k, p[k]);
}
#else
#if defined(ISDBS_SSE2)
void acsBase(const Cost* c, int n, int16_t* pm0, uint64_t* dec) {
    const Arrange& ar = arrange();
    __m128i sel[4];                          // where perm[j] is 0, 1, 2, 3
    for (int k = 0; k < 4; k++) {
        int16_t m[8];
        for (int j = 0; j < 8; j++) m[j] = ar.perm[j] == k ? -1 : 0;
        sel[k] = _mm_loadu_si128(reinterpret_cast<const __m128i*>(m));
    }
    __m128i p[8];
    for (int k = 0; k < 8; k++) p[k] = _mm_loadu_si128(reinterpret_cast<const __m128i*>(pm0 + 8 * k));
    for (int t = 0; t < n; t++) {
        __m128i d[4], b[4], lo[4], hi[4], gl[4], gh[4];
        for (int k = 0; k < 4; k++) d[k] = _mm_set1_epi16(c[t].c[k]);
        for (int k = 0; k < 4; k++)
            b[k] = _mm_or_si128(_mm_or_si128(_mm_and_si128(sel[0], d[k]), _mm_and_si128(sel[1], d[1 ^ k])),
                                _mm_or_si128(_mm_and_si128(sel[2], d[2 ^ k]), _mm_and_si128(sel[3], d[3 ^ k])));
        for (int v = 0; v < 4; v++) {
            const __m128i x = p[2 * v], y = p[2 * v + 1], ba = b[ar.block[v]], bb = b[ar.block[v] ^ 3];
            const __m128i e = _mm_packs_epi32(_mm_srai_epi32(_mm_slli_epi32(x, 16), 16), _mm_srai_epi32(_mm_slli_epi32(y, 16), 16));
            const __m128i o = _mm_packs_epi32(_mm_srai_epi32(x, 16), _mm_srai_epi32(y, 16));
            const __m128i c0 = _mm_add_epi16(e, ba), c1 = _mm_add_epi16(o, bb), c2 = _mm_add_epi16(e, bb), c3 = _mm_add_epi16(o, ba);
            lo[v] = _mm_min_epi16(c0, c1); hi[v] = _mm_min_epi16(c2, c3);
            gl[v] = _mm_cmpgt_epi16(c0, c1); gh[v] = _mm_cmpgt_epi16(c2, c3);
        }
        const uint64_t a0 = (unsigned)_mm_movemask_epi8(_mm_packs_epi16(gl[0], gl[1])), a1 = (unsigned)_mm_movemask_epi8(_mm_packs_epi16(gl[2], gl[3]));
        const uint64_t a2 = (unsigned)_mm_movemask_epi8(_mm_packs_epi16(gh[0], gh[1])), a3 = (unsigned)_mm_movemask_epi8(_mm_packs_epi16(gh[2], gh[3]));
        dec[t] = a0 | a1 << 16 | a2 << 32 | a3 << 48;
        for (int v = 0; v < 4; v++) { p[v] = lo[v]; p[4 + v] = hi[v]; }
        if ((t & (kNorm - 1)) == kNorm - 1) {
            __m128i m = p[0];
            for (int k = 1; k < 8; k++) m = _mm_min_epi16(m, p[k]);
            m = _mm_min_epi16(m, _mm_shuffle_epi32(m, 0x4e));
            m = _mm_min_epi16(m, _mm_shuffle_epi32(m, 0xb1));
            m = _mm_min_epi16(m, _mm_srli_epi32(m, 16));
            m = _mm_set1_epi16((int16_t)_mm_extract_epi16(m, 0));
            for (int k = 0; k < 8; k++) p[k] = _mm_sub_epi16(p[k], m);
        }
    }
    for (int k = 0; k < 8; k++) _mm_storeu_si128(reinterpret_cast<__m128i*>(pm0 + 8 * k), p[k]);
}
#else
void acsBase(const Cost* c, int n, int16_t* pm, uint64_t* dec) {
    const Arrange& ar = arrange();
    int16_t nx[64];
    for (int t = 0; t < n; t++) {
        uint64_t d = 0;
        for (int j = 0; j < 32; j++) {
            const int a = ar.perm[j & 7] ^ ar.block[j >> 3];
            const int ca = c[t].c[a], cb = c[t].c[a ^ 3], e = pm[2 * j], o = pm[2 * j + 1];
            const int c0 = e + ca, c1 = o + cb, c2 = e + cb, c3 = o + ca;
            nx[j] = (int16_t)(c0 > c1 ? c1 : c0); nx[j + 32] = (int16_t)(c2 > c3 ? c3 : c2);
            d |= (uint64_t)(c0 > c1) << j | (uint64_t)(c2 > c3) << (j + 32);
        }
        dec[t] = d;
        const int w = (t & (kNorm - 1)) == kNorm - 1 ? *std::min_element(nx, nx + 64) : 0;
        for (int s = 0; s < 64; s++) pm[s] = (int16_t)(nx[s] - w);
    }
}
#endif
#if defined(DECT2_X86_DISPATCH) && defined(ISDBS_SSE2)
DECT2_AVX2_TARGET void acsAvx2(const Cost* c, int n, int16_t* pm0, uint64_t* dec) {
    const Arrange& ar = arrange();
    __m256i idx[2][4];                       // j = 0..15 and 16..31, for each arrangement (b = the step's costs in both halves)
    for (int h = 0; h < 2; h++) for (int k = 0; k < 4; k++) {
        uint8_t b[32];
        for (int j = 0; j < 16; j++) { const int e = ar.perm[j & 7] ^ ar.block[2 * h + (j >> 3)] ^ k; b[2 * j] = (uint8_t)(2 * e); b[2 * j + 1] = (uint8_t)(2 * e + 1); }
        idx[h][k] = _mm256_loadu_si256(reinterpret_cast<const __m256i*>(b));
    }
    const __m256i uz = _mm256_setr_epi8(0, 1, 4, 5, 8, 9, 12, 13, 2, 3, 6, 7, 10, 11, 14, 15, 0, 1, 4, 5, 8, 9, 12, 13, 2, 3, 6, 7, 10, 11, 14, 15);
    __m256i p[4];
    for (int k = 0; k < 4; k++) p[k] = _mm256_loadu_si256(reinterpret_cast<const __m256i*>(pm0 + 16 * k));
    for (int t = 0; t < n; t++) {
        long long cw;
        std::memcpy(&cw, c[t].c, 8);
        const __m256i cv = _mm256_set1_epi64x(cw);
        __m256i lo[2], hi[2], gl[2], gh[2];
        for (int v = 0; v < 2; v++) {
            const __m256i x = _mm256_permute4x64_epi64(_mm256_shuffle_epi8(p[2 * v], uz), 0xd8), y = _mm256_permute4x64_epi64(_mm256_shuffle_epi8(p[2 * v + 1], uz), 0xd8);
            const __m256i e = _mm256_permute2x128_si256(x, y, 0x20), o = _mm256_permute2x128_si256(x, y, 0x31);
            const __m256i ba = _mm256_shuffle_epi8(cv, idx[v][0]), bb = _mm256_shuffle_epi8(cv, idx[v][3]);
            const __m256i c0 = _mm256_add_epi16(e, ba), c1 = _mm256_add_epi16(o, bb), c2 = _mm256_add_epi16(e, bb), c3 = _mm256_add_epi16(o, ba);
            lo[v] = _mm256_min_epi16(c0, c1); hi[v] = _mm256_min_epi16(c2, c3);
            gl[v] = _mm256_cmpgt_epi16(c0, c1); gh[v] = _mm256_cmpgt_epi16(c2, c3);
        }
        const uint64_t a = (unsigned)_mm256_movemask_epi8(_mm256_permute4x64_epi64(_mm256_packs_epi16(gl[0], gl[1]), 0xd8));
        const uint64_t b = (unsigned)_mm256_movemask_epi8(_mm256_permute4x64_epi64(_mm256_packs_epi16(gh[0], gh[1]), 0xd8));
        dec[t] = a | b << 32;
        p[0] = lo[0]; p[1] = lo[1]; p[2] = hi[0]; p[3] = hi[1];
        if ((t & (kNorm - 1)) == kNorm - 1) {
            const __m256i w = _mm256_min_epi16(_mm256_min_epi16(p[0], p[1]), _mm256_min_epi16(p[2], p[3]));
            __m128i m = _mm_min_epi16(_mm256_castsi256_si128(w), _mm256_extracti128_si256(w, 1));
            m = _mm_min_epi16(m, _mm_shuffle_epi32(m, 0x4e));
            m = _mm_min_epi16(m, _mm_shuffle_epi32(m, 0xb1));
            m = _mm_min_epi16(m, _mm_srli_epi32(m, 16));
            const __m256i s = _mm256_broadcastw_epi16(m);
            for (int k = 0; k < 4; k++) p[k] = _mm256_sub_epi16(p[k], s);
        }
    }
    for (int k = 0; k < 4; k++) _mm256_storeu_si256(reinterpret_cast<__m256i*>(pm0 + 16 * k), p[k]);
}
#endif
void acs(const Cost* c, int n, int16_t* pm, uint64_t* dec) {
#if defined(DECT2_X86_DISPATCH) && defined(ISDBS_SSE2)
    if (cpuHasAvx2()) return acsAvx2(c, n, pm, dec);
#endif
    acsBase(c, n, pm, dec);
}
#endif
}  // namespace

void viterbi16All(const Cost* c, const uint8_t* sign, int n, int startState, int endState, uint8_t* out) {
    if (n <= 0) return;
    static thread_local std::vector<uint64_t> dec;
    if (dec.size() < (size_t)n) dec.resize((size_t)n);
    int16_t pm[64];
    for (int s = 0; s < 64; s++) pm[s] = startState < 0 || s == startState ? (int16_t)0 : kFar;
    acs(c, n, pm, dec.data());
    unsigned s = endState >= 0 ? (unsigned)endState : (unsigned)(std::min_element(pm, pm + 64) - pm);
    const uint8_t* o = outputs().data();
    const uint64_t* d = dec.data();
    for (int t = n - 1; t >= 0; t--) {
        const unsigned w = (s << 1) | (unsigned)((d[t] >> s) & 1);   // the register of step t: the input on top of the state before
        out[t] = (uint8_t)((((unsigned)sign[t] >> o[w]) & 1) << 1 | w >> 6);
        s = w & 63;
    }
}

// ---- the same in bytes: twice the states in a vector. Sums stop at 255, so a path's cost can only come out too low, never too high. When the
// path that is traced back really costs what the bytes say, nothing was lost along it and no other path is cheaper: it is the path of the 16 bit
// decoder (equal costs are decided the same way too). When it costs more, the 16 bit decoder does the stretch again.
namespace {
// adds, compares, selects; pm: the 64 path costs; returns what was taken off all of them on the way
#if defined(ISDBS_NEON)
int64_t acs8(const Cost* c, int n, uint8_t* pm, uint64_t* dec) {
    const Arrange& ar = arrange();
    uint8x16_t idx[2][2];                    // states 0..15 and 16..31: what the even predecessor sends, and the odd one
    for (int v = 0; v < 2; v++) for (int k = 0; k < 2; k++) {
        uint8_t b[16];
        for (int j = 0; j < 16; j++) b[j] = (uint8_t)(ar.perm[j & 7] ^ ar.block[2 * v + (j >> 3)] ^ (k ? 3 : 0));
        idx[v][k] = vld1q_u8(b);
    }
    static const uint8_t kBit[16] = {1, 2, 4, 8, 16, 32, 64, 128, 1, 2, 4, 8, 16, 32, 64, 128};
    const uint8x16_t bit = vld1q_u8(kBit);
    uint8x16_t p0 = vld1q_u8(pm), p1 = vld1q_u8(pm + 16), p2 = vld1q_u8(pm + 32), p3 = vld1q_u8(pm + 48);
    int64_t taken = 0;
    for (int t = 0; t < n; t++) {
        const uint8x16_t cv = vcombine_u8(vqmovun_s16(vcombine_s16(vld1_s16(c[t].c), vdup_n_s16(0))), vdup_n_u8(0));
        const uint8x16_t a0 = vqtbl1q_u8(cv, idx[0][0]), b0 = vqtbl1q_u8(cv, idx[0][1]), a1 = vqtbl1q_u8(cv, idx[1][0]), b1 = vqtbl1q_u8(cv, idx[1][1]);
        const uint8x16_t e0 = vuzp1q_u8(p0, p1), o0 = vuzp2q_u8(p0, p1), e1 = vuzp1q_u8(p2, p3), o1 = vuzp2q_u8(p2, p3);
        const uint8x16_t c0 = vqaddq_u8(e0, a0), c1 = vqaddq_u8(o0, b0), c2 = vqaddq_u8(e0, b0), c3 = vqaddq_u8(o0, a0);
        const uint8x16_t d0 = vqaddq_u8(e1, a1), d1 = vqaddq_u8(o1, b1), d2 = vqaddq_u8(e1, b1), d3 = vqaddq_u8(o1, a1);
        p0 = vminq_u8(c0, c1); p1 = vminq_u8(d0, d1); p2 = vminq_u8(c2, c3); p3 = vminq_u8(d2, d3);
        const uint8x16_t s = vpaddq_u8(vpaddq_u8(vandq_u8(vcgtq_u8(c0, c1), bit), vandq_u8(vcgtq_u8(d0, d1), bit)),
                                       vpaddq_u8(vandq_u8(vcgtq_u8(c2, c3), bit), vandq_u8(vcgtq_u8(d2, d3), bit)));
        dec[t] = vgetq_lane_u64(vreinterpretq_u64_u8(vpaddq_u8(s, s)), 0);
        if ((t & (kNorm8 - 1)) == kNorm8 - 1) {
            const uint8_t w = vminvq_u8(vminq_u8(vminq_u8(p0, p1), vminq_u8(p2, p3)));
            const uint8x16_t wv = vdupq_n_u8(w);
            p0 = vsubq_u8(p0, wv); p1 = vsubq_u8(p1, wv); p2 = vsubq_u8(p2, wv); p3 = vsubq_u8(p3, wv);
            taken += w;
        }
    }
    vst1q_u8(pm, p0); vst1q_u8(pm + 16, p1); vst1q_u8(pm + 32, p2); vst1q_u8(pm + 48, p3);
    return taken;
}
#else
#if defined(ISDBS_SSE2)
// The even predecessor of state j sends the exclusive or of what the bits of j bring: 1, 0, 3, 3 and 2 from the lowest up. So the
// costs of 16 states are four words of (cost a, cost a ^ 1) twice each, and all four vectors of a step are shuffles of one.
int64_t acs8(const Cost* c, int n, uint8_t* pm, uint64_t* dec) {
    const __m128i even = _mm_set1_epi16(0xff);
    __m128i p[4];
    for (int k = 0; k < 4; k++) p[k] = _mm_loadu_si128(reinterpret_cast<const __m128i*>(pm + 16 * k));
    int64_t taken = 0;
    for (int t = 0; t < n; t++) {
        __m128i q = _mm_loadl_epi64(reinterpret_cast<const __m128i*>(c + t));
        q = _mm_unpacklo_epi64(q, _mm_shufflelo_epi16(q, 0xb1));   // costs 0 1 2 3, 1 0 3 2
        q = _mm_packus_epi16(q, q);
        q = _mm_unpacklo_epi16(q, q);                               // 0 1 0 1, 2 3 2 3, 1 0 1 0, 3 2 3 2
        const __m128i ca[2] = {_mm_shuffle_epi32(q, 0x3c), _mm_shuffle_epi32(q, 0x69)};   // states 0..15 and 16..31: from the even predecessor
        const __m128i cb[2] = {_mm_shuffle_epi32(q, 0xc3), _mm_shuffle_epi32(q, 0x96)};   // from the odd one
        __m128i lo[2], hi[2];
        unsigned gl[2], gh[2];
        for (int v = 0; v < 2; v++) {
            const __m128i a = ca[v], b = cb[v];
            const __m128i x = p[2 * v], y = p[2 * v + 1];
            const __m128i e = _mm_packus_epi16(_mm_and_si128(x, even), _mm_and_si128(y, even)), o = _mm_packus_epi16(_mm_srli_epi16(x, 8), _mm_srli_epi16(y, 8));
            const __m128i c0 = _mm_adds_epu8(e, a), c1 = _mm_adds_epu8(o, b), c2 = _mm_adds_epu8(e, b), c3 = _mm_adds_epu8(o, a);
            lo[v] = _mm_min_epu8(c0, c1); hi[v] = _mm_min_epu8(c2, c3);
            gl[v] = (unsigned)_mm_movemask_epi8(_mm_cmpeq_epi8(lo[v], c0)); gh[v] = (unsigned)_mm_movemask_epi8(_mm_cmpeq_epi8(hi[v], c2));
        }
        dec[t] = ~((uint64_t)(gl[0] | gl[1] << 16) | (uint64_t)(gh[0] | gh[1] << 16) << 32);
        p[0] = lo[0]; p[1] = lo[1]; p[2] = hi[0]; p[3] = hi[1];
        if ((t & (kNorm8 - 1)) == kNorm8 - 1) {
            __m128i m = _mm_min_epu8(_mm_min_epu8(p[0], p[1]), _mm_min_epu8(p[2], p[3]));
            m = _mm_min_epu8(m, _mm_shuffle_epi32(m, 0x4e));
            m = _mm_min_epu8(m, _mm_shuffle_epi32(m, 0xb1));
            m = _mm_min_epu8(m, _mm_srli_epi32(m, 16));
            m = _mm_min_epu8(m, _mm_srli_epi16(m, 8));
            const int w = _mm_cvtsi128_si32(m) & 0xff;
            const __m128i wv = _mm_set1_epi8((char)w);
            for (int k = 0; k < 4; k++) p[k] = _mm_sub_epi8(p[k], wv);
            taken += w;
        }
    }
    for (int k = 0; k < 4; k++) _mm_storeu_si128(reinterpret_cast<__m128i*>(pm + 16 * k), p[k]);
    return taken;
}
#else
int64_t acs8(const Cost* c, int n, uint8_t* pm, uint64_t* dec) {
    const Arrange& ar = arrange();
    uint8_t nx[64];
    int64_t taken = 0;
    const auto sum = [](int a, int b) { return std::min(a + std::min(b, 255), 255); };
    for (int t = 0; t < n; t++) {
        uint64_t d = 0;
        for (int j = 0; j < 32; j++) {
            const int a = ar.perm[j & 7] ^ ar.block[j >> 3];
            const int ca = c[t].c[a], cb = c[t].c[a ^ 3], e = pm[2 * j], o = pm[2 * j + 1];
            const int c0 = sum(e, ca), c1 = sum(o, cb), c2 = sum(e, cb), c3 = sum(o, ca);
            nx[j] = (uint8_t)std::min(c0, c1); nx[j + 32] = (uint8_t)std::min(c2, c3);
            d |= (uint64_t)(c0 > c1) << j | (uint64_t)(c2 > c3) << (j + 32);
        }
        dec[t] = d;
        const int w = (t & (kNorm8 - 1)) == kNorm8 - 1 ? *std::min_element(nx, nx + 64) : 0;
        for (int s = 0; s < 64; s++) pm[s] = (uint8_t)(nx[s] - w);
        taken += w;
    }
    return taken;
}
#endif
#endif

#if defined(DECT2_X86_DISPATCH) && defined(ISDBS_SSE2)
// AVX2: 64 states in two registers of two lanes of 16 bytes. To bring a byte into the other lane takes 3 to 6 cycles, one inside its lane 1,
// and every step waits for the one before. So the states are not put back in order after a step: they stand in one of five orders, and four
// steps out of five stay inside the lanes. A place is (register R, lane L, byte b3 b2 b1 b0). Interleaving the two registers moves R to b0,
// b0 to b1, b1 to b2, b2 to b3, and tells the predecessors apart by b3; the new R is the input. So R b0 b1 b2 b3 hold the state's bits from
// the newest to the oldest, all but the one L was given; when that one is the oldest, the step exchanges whole lanes instead.
constexpr int kOrders = 5;
inline unsigned mirror4(unsigned b) { return (b & 1) << 3 | (b & 2) << 1 | (b & 4) >> 1 | b >> 3; }
struct Orders {
    uint8_t state[kOrders][64];              // before step k of five: the state at each place
    uint8_t row[kOrders][64];                // and where a state is for the way back: L << 5 | R b0 b1 b2 b3
    uint8_t send[kOrders][2][32];   // what the even predecessors of the new first register send in step k, and the odd ones
    uint8_t out[kOrders][128];               // what the path sends in step k: [L << 6 | R b0 b1 b2 b3 after it, then whether it came from the odd one]
};
const Orders& orders() {
    static const Orders o = [] {             // the steps done with the numbers of the states
        Orders t{};
        for (unsigned q = 0; q < 64; q++) t.state[0][q] = (uint8_t)((q & 48) | mirror4(q & 15));
        for (int k = 0; k < kOrders; k++) {
            for (unsigned q = 0; q < 64; q++) t.row[k][t.state[k][q]] = (uint8_t)((q & 16) << 1 | (q & 32) >> 1 | mirror4(q & 15));
            for (unsigned q = 0; q < 32; q++) {
                const unsigned from = k < kOrders - 1 ? (q & 1) << 5 | (q & 16) | (q & 15) >> 1 : (q & 16) << 1 | (q & 15);
                const unsigned even = t.state[k][from], lane = q >> 4;
                for (unsigned odd = 0; odd < 2; odd++) {
                    t.send[k][odd][q] = (uint8_t)convOut(even | odd, 0);
                    for (unsigned in = 0; in < 2; in++) t.out[k][lane << 6 | in << 5 | mirror4(q & 15) << 1 | odd] = (uint8_t)convOut(even | odd, (int)in);
                }
                if (k < kOrders - 1) { t.state[k + 1][q] = (uint8_t)(even >> 1); t.state[k + 1][q + 32] = (uint8_t)(even >> 1 | 32); }
            }
        }
        return t;
    }();
    return o;
}
struct Came { uint16_t of[4]; };             // [R * 2 + L] bit b0 b1 b2 b3: the state there came from its even predecessor

// (always inlined: MinGW does not align the stack for a 32 byte vector)
DECT2_AVX2_TARGET inline __attribute__((always_inline)) void lanesStep(const Cost& c, const uint8_t (*send)[32], __m256i e, __m256i o, __m256i& p0, __m256i& p1, Came& came) {
    const __m256i mirror = _mm256_setr_epi8(0, 8, 4, 12, 2, 10, 6, 14, 1, 9, 5, 13, 3, 11, 7, 15, 0, 8, 4, 12, 2, 10, 6, 14, 1, 9, 5, 13, 3, 11, 7, 15);
    long long cw;
    std::memcpy(&cw, c.c, 8);
    const __m256i cv = _mm256_set1_epi64x(cw), cb = _mm256_packus_epi16(cv, cv);
    const __m256i a = _mm256_shuffle_epi8(cb, _mm256_loadu_si256(reinterpret_cast<const __m256i*>(send[0])));
    const __m256i b = _mm256_shuffle_epi8(cb, _mm256_loadu_si256(reinterpret_cast<const __m256i*>(send[1])));
    const __m256i c0 = _mm256_adds_epu8(e, a), c1 = _mm256_adds_epu8(o, b), c2 = _mm256_adds_epu8(e, b), c3 = _mm256_adds_epu8(o, a);
    p0 = _mm256_min_epu8(c0, c1); p1 = _mm256_min_epu8(c2, c3);
    const int g0 = _mm256_movemask_epi8(_mm256_shuffle_epi8(_mm256_cmpeq_epi8(p0, c0), mirror));
    const int g1 = _mm256_movemask_epi8(_mm256_shuffle_epi8(_mm256_cmpeq_epi8(p1, c2), mirror));
    std::memcpy(&came.of[0], &g0, 4); std::memcpy(&came.of[2], &g1, 4);
}

DECT2_AVX2_TARGET int64_t acs8Avx2(const Cost* c, int n, uint8_t* pm, Came* came) {
    const Orders& ord = orders();
    uint8_t v[64];
    for (int q = 0; q < 64; q++) v[q] = pm[ord.state[0][q]];
    __m256i p0 = _mm256_loadu_si256(reinterpret_cast<const __m256i*>(v)), p1 = _mm256_loadu_si256(reinterpret_cast<const __m256i*>(v + 32));
    int64_t taken = 0;
    const auto inLanes = [&](int t, int k) __attribute__((always_inline, target("avx2,fma"))) {
        lanesStep(c[t], ord.send[k], _mm256_unpacklo_epi8(p0, p1), _mm256_unpackhi_epi8(p0, p1), p0, p1, came[t]);
    };
    int t = 0;
    for (; t + kOrders <= n; t += kOrders) {
        inLanes(t, 0);
        inLanes(t + 1, 1);
        inLanes(t + 2, 2);
        // The smallest is looked for here and taken off two steps later (it only grows): nothing waits for it. From a look to the end of the
        // next five steps it is seven steps.
        const __m256i h = _mm256_min_epu8(p0, p1);
        __m128i m = _mm_min_epu8(_mm256_castsi256_si128(h), _mm256_extracti128_si256(h, 1));
        m = _mm_minpos_epu16(_mm_min_epu8(m, _mm_srli_epi16(m, 8)));
        inLanes(t + 3, 3);
        lanesStep(c[t + 4], ord.send[4], _mm256_permute2x128_si256(p0, p1, 0x20), _mm256_permute2x128_si256(p0, p1, 0x31), p0, p1, came[t + 4]);
        const __m256i w = _mm256_broadcastb_epi8(m);
        p0 = _mm256_sub_epi8(p0, w); p1 = _mm256_sub_epi8(p1, w);
        taken += _mm_cvtsi128_si32(m) & 0xff;
    }
    for (int k = 0; t < n; t++, k++) inLanes(t, k);
    _mm256_storeu_si256(reinterpret_cast<__m256i*>(v), p0); _mm256_storeu_si256(reinterpret_cast<__m256i*>(v + 32), p1);
    for (int q = 0; q < 64; q++) pm[ord.state[n % kOrders][q]] = v[q];
    return taken;
}

// out: coded bits << 1 | input on the way in, uncoded bit << 1 | input on the way out
DECT2_AVX2_TARGET void uncodedBits(const uint8_t* sign, int n, uint8_t* out) {
    const __m256i bit = _mm256_set1_epi32(0x08040201), three = _mm256_set1_epi8(3), two = _mm256_set1_epi8(2), one = _mm256_set1_epi8(1), zero = _mm256_setzero_si256();
    int t = 0;
    for (; t + 32 <= n; t += 32) {
        const __m256i o = _mm256_loadu_si256(reinterpret_cast<const __m256i*>(out + t)), s = _mm256_loadu_si256(reinterpret_cast<const __m256i*>(sign + t));
        const __m256i is0 = _mm256_cmpeq_epi8(_mm256_and_si256(s, _mm256_shuffle_epi8(bit, _mm256_and_si256(_mm256_srli_epi16(o, 1), three))), zero);
        _mm256_storeu_si256(reinterpret_cast<__m256i*>(out + t), _mm256_or_si256(_mm256_and_si256(o, one), _mm256_andnot_si256(is0, two)));
    }
    for (; t < n; t++) out[t] = (uint8_t)((((unsigned)sign[t] >> (out[t] >> 1)) & 1) << 1 | (out[t] & 1));
}

bool viterbi8Avx2(const Cost* c, const uint8_t* sign, int n, int startState, int endState, uint8_t* out) {
    static thread_local std::vector<Came> came;
    if (came.size() < (size_t)n) came.resize((size_t)n);
    uint8_t pm[64];
    for (int s = 0; s < 64; s++) pm[s] = startState < 0 || s == startState ? 0 : 255;
    int64_t low = acs8Avx2(c, n, pm, came.data());
    const unsigned s = endState >= 0 ? (unsigned)endState : (unsigned)(std::min_element(pm, pm + 64) - pm);
    low += pm[s];
    int64_t cost = 0;
    const Orders& ord = orders();
    int k = n % kOrders;
    unsigned r = ord.row[k][s] & 31, lane = ord.row[k][s] >> 5;   // r: R b0 b1 b2 b3
    const Came* const way = came.data();     // (the vector checks every index in a build with checks: a sixth of the whole decoder)
    const auto evenBit = [&](int t) { return (((unsigned)way[t].of[lane] | (unsigned)way[t].of[2 + lane] << 16) >> r) & 1; };
    const auto put = [&](int t, unsigned w, unsigned xy) {   // w: r and the decision
        out[t] = (uint8_t)(xy << 1 | w >> 5);
        cost += c[t].c[xy];
    };
    for (int t = n - 1;;) {
        for (; k > 0; t--) {                 // inside the lanes: what comes back moves up by one place
            k--;
            const unsigned w = r << 1 | (evenBit(t) ^ 1);
            put(t, w, ord.out[k][lane << 6 | w]);
            r = w & 31;
        }
        if (t < 0) break;
        const unsigned odd = evenBit(t) ^ 1, w = r << 1 | odd;
        k = kOrders - 1;
        put(t--, w, ord.out[k][lane << 6 | w]);
        r = lane << 4 | (r & 15);
        lane = odd;
    }
    uncodedBits(sign, n, out);
    return cost == low && (startState < 0 || (int)((r & 16) << 1 | lane << 4 | (r & 15)) == startState);
}
#endif
}  // namespace

bool viterbi8(const Cost* c, const uint8_t* sign, int n, int startState, int endState, uint8_t* out) {
    if (n <= 0) return true;
#if defined(DECT2_X86_DISPATCH) && defined(ISDBS_SSE2)
    if (cpuHasAvx2()) return viterbi8Avx2(c, sign, n, startState, endState, out);
#endif
    static thread_local std::vector<uint64_t> dec;
    if (dec.size() < (size_t)n) dec.resize((size_t)n);
    uint8_t pm[64];
    for (int s = 0; s < 64; s++) pm[s] = startState < 0 || s == startState ? 0 : 255;
    int64_t low = acs8(c, n, pm, dec.data());
    unsigned s = endState >= 0 ? (unsigned)endState : (unsigned)(std::min_element(pm, pm + 64) - pm);
    low += pm[s];
    int64_t cost = 0;
    const uint8_t* o = outputs().data();
    const uint64_t* d = dec.data();
    for (int t = n - 1; t >= 0; t--) {
        const unsigned w = (s << 1) | (unsigned)((d[t] >> s) & 1), xy = o[w];
        out[t] = (uint8_t)((((unsigned)sign[t] >> xy) & 1) << 1 | w >> 6);
        cost += c[t].c[xy];
        s = w & 63;
    }
    return cost == low && (startState < 0 || (int)s == startState);
}

// Where both coded bits of every step were sent, the hard decisions x, y of a stretch without errors are a code word: G2 x + G1 y = 0 (as
// polynomials of the delay D), and A G1 + B G2 = 1 gives its input A x + B y. A path that agrees with every hard decision costs nothing, so
// no other is better. Both sums are shifts of whole words: 64 steps at once. The decoder runs only around the steps where the first is not 0.
namespace {
constexpr int kPad = 64;                     // steps of the decoder on each side of an error: its path has joined the free one by then
constexpr int kApart = 128;                  // a shorter stretch between two errors is not worth leaving the decoder for
constexpr int kTaste = 1024, kTooMany = 48;  // so many failed steps (4 or 5 for an error) in a sample from the middle: errors everywhere

// bit 4 t + k: output k of step t costs nothing (16 steps)
inline uint64_t freeOutputs(const Cost* c) {
#if defined(ISDBS_NEON)
    const int16_t* p = c[0].c;
    const uint8x16_t bit = vreinterpretq_u8_u64(vdupq_n_u64(0x8040201008040201ull));
    uint8x16_t m[4];
    for (int k = 0; k < 4; k++) m[k] = vandq_u8(vuzp1q_u8(vreinterpretq_u8_u16(vceqzq_s16(vld1q_s16(p + 16 * k))), vreinterpretq_u8_u16(vceqzq_s16(vld1q_s16(p + 16 * k + 8)))), bit);
    const uint8x16_t s = vpaddq_u8(vpaddq_u8(m[0], m[1]), vpaddq_u8(m[2], m[3]));
    return vgetq_lane_u64(vreinterpretq_u64_u8(vpaddq_u8(s, s)), 0);
#elif defined(ISDBS_SSE2)
    const __m128i* p = reinterpret_cast<const __m128i*>(c);
    const __m128i zero = _mm_setzero_si128();
    uint64_t r = 0;
    for (int k = 0; k < 4; k++) {
        const __m128i a = _mm_cmpeq_epi16(_mm_loadu_si128(p + 2 * k), zero), b = _mm_cmpeq_epi16(_mm_loadu_si128(p + 2 * k + 1), zero);
        r |= (uint64_t)(unsigned)_mm_movemask_epi8(_mm_packs_epi16(a, b)) << (16 * k);
    }
    return r;
#else
    uint64_t r = 0;
    for (int t = 0; t < 16; t++) for (int k = 0; k < 4; k++) r |= (uint64_t)(c[t].c[k] == 0) << (4 * t + k);
    return r;
#endif
}
inline uint64_t everyFourth(uint64_t v) {    // bits 0, 4, 8 ... 60 side by side
    v &= 0x1111111111111111ull;
    v = (v | v >> 3) & 0x0303030303030303ull;
    v = (v | v >> 6) & 0x000f000f000f000full;
    v = (v | v >> 12) & 0x000000ff000000ffull;
    return (v | v >> 24) & 0xffff;
}

// bits of the steps, the first at the bottom of word 1 (word 0: before them)
struct Free {
    std::vector<uint64_t> x, y, u, bad;
    void look(const Cost* c, int n) {
        const size_t words = (size_t)n / 64 + 1;
        for (auto* v : {&x, &y, &u, &bad}) v->assign(words + 2, 0);
        for (int t = 0; t < n; t += 16) {
            Cost end[16];
            const Cost* p = c + t;
            if (t + 16 > n) { for (int k = 0; k < 16; k++) end[k] = t + k < n ? p[k] : Cost{}; p = end; }
            const uint64_t z = freeOutputs(p);
            const size_t w = (size_t)t / 64 + 1;
            x[w] |= everyFourth(~(z | z >> 1)) << (t & 63);                 // neither 00 nor 01
            y[w] |= everyFourth(~z & (z >> 1 | ~(z >> 2))) << (t & 63);     // 01, or neither 00 nor 10
        }
        for (size_t w = 1; w <= words; w++) {
            const auto X = [&](int k) { return k ? x[w] << k | x[w - 1] >> (64 - k) : x[w]; };
            const auto Y = [&](int k) { return k ? y[w] << k | y[w - 1] >> (64 - k) : y[w]; };
            bad[w] = X(0) ^ X(2) ^ X(3) ^ X(5) ^ X(6) ^ Y(0) ^ Y(1) ^ Y(2) ^ Y(3) ^ Y(6);
            u[w] = X(0) ^ X(1) ^ X(2) ^ X(3) ^ X(4) ^ Y(2) ^ Y(4);
        }
        // what came before the first step is not known, and the end state is the decoder's business
        bad[1] |= 0x3f;
        bad[(size_t)(n - 1) / 64 + 1] |= 1ull << ((n - 1) & 63);
    }
    int nextBad(int t, int n) const {        // the first one from step t on, or n
        if (t >= n) return n;
        size_t w = (size_t)t / 64 + 1;
        uint64_t b = bad[w] & ~0ull << (t & 63);
        while (!b) { if ((int)(w * 64) >= n) return n; b = bad[++w]; }
        return std::min(n, (int)(w - 1) * 64 + std::countr_zero(b));
    }
    int state(int t) const {                 // before step t: the six inputs before it
        const int a = t - 6 + 64, k = a & 63;
        const size_t w = (size_t)a / 64;
        return (int)((u[w] >> k | (k ? u[w + 1] << (64 - k) : 0)) & 63);
    }
    void put(const uint8_t* sign, int from, int to, uint8_t* out) const {
        for (int t = from; t < to; t++) {
            const size_t w = (size_t)t / 64 + 1;
            if (!(t & 7) && t + 8 <= to) {   // eight steps, a byte each
                const auto bytes = [&](const std::vector<uint64_t>& v) {
                    const uint64_t b = (v[w] >> (t & 63) & 0xff) * 0x0101010101010101ull & 0x8040201008040201ull;
                    return ((b + 0x7f7f7f7f7f7f7f7full) | b) >> 7 & 0x0101010101010101ull;
                };
                const uint64_t mx = bytes(x) * 0xff, my = bytes(y) * 0xff;
                uint64_t s = 0;
                for (int k = 0; k < 8; k++) s |= (uint64_t)sign[t + k] << (8 * k);
                s = (s >> 1 & my) | (s & ~my);   // (the values are below 16: what a shift brings in from the next byte is masked at the end)
                s = (s >> 2 & mx) | (s & ~mx);
                s = (s & 0x0101010101010101ull) << 1 | bytes(u);
                for (int k = 0; k < 8; k++) out[t + k] = (uint8_t)(s >> (8 * k));
                t += 7;
                continue;
            }
            const auto bit = [&](const std::vector<uint64_t>& v) { return (unsigned)(v[w] >> (t & 63)) & 1; };
            out[t] = (uint8_t)(((unsigned)sign[t] >> (bit(x) << 1 | bit(y)) & 1) << 1 | bit(u));
        }
    }
};
}  // namespace

namespace {
// TC8PSK fits into bytes. A wrong bit of BPSK and QPSK costs up to twice as much, and over a long stretch of a weak signal some path always
// leaves the range: those go to the 16 bit decoder at once.
void decode(const Cost* c, const uint8_t* sign, int n, int startState, int endState, uint8_t* out) {
    bool bytes = true;
    if (n > 1024) {
        int sum = 0;
        for (int t = 0; t < 64; t++) { const int16_t* v = c[n / 2 - 32 + t].c; sum += std::max({v[0], v[1], v[2], v[3]}); }
        bytes = sum < 64 * 170;
    }
    if (!bytes || !viterbi8(c, sign, n, startState, endState, out)) viterbi16All(c, sign, n, startState, endState, out);
}
}  // namespace

void viterbi16(const Cost* c, const uint8_t* sign, int n, int startState, int endState, uint8_t* out) {
    if (n <= 0) return;
    static thread_local Free f;
    if (n > 4 * kTaste) {
        f.look(c + n / 2, kTaste);
        int failed = 0;
        for (uint64_t b : f.bad) failed += std::popcount(b);
        if (failed > kTooMany) return decode(c, sign, n, startState, endState, out);
    }
    f.look(c, n);
    for (int done = 0; done < n;) {
        const int first = f.nextBad(done, n);   // (step 0 and the last one always are)
        const int lo = done ? std::max(done, first - 6 - kPad) : 0;
        f.put(sign, done, lo, out);
        int hi = first + 1 + kPad;
        for (int q; hi < n && (q = f.nextBad(hi - kPad, n)) < hi + 6 + kPad + kApart;) hi = q + 1 + kPad;
        hi = std::min(hi, n);
        decode(c + lo, sign + lo, hi - lo, lo ? f.state(lo) : startState, hi < n ? f.state(hi) : endState, out + lo);
        done = hi;
    }
}

void headerCosts(const cf32* frame, int nbits, Cost* out, uint8_t* sign) {
    int16_t re[kHeaderSyms], im[kHeaderSyms], v[kHeaderSyms], x[kHeaderBits], y[kHeaderBits];
    quant(frame, 2 * nbits, re, im);
    softBits(re, 2 * nbits, kMulBpsk, v);
    for (int i = 0; i < nbits; i++) { x[i] = v[2 * i]; y[i] = v[2 * i + 1]; }
    bitCosts(x, y, nbits, out);
    std::memset(sign, 0, (size_t)nbits);
}

void groupCosts(const Layout& L, int g, const cf32* frame, int from, int to, Cost* out, uint8_t* sign) {
    const Layout::Group& G = L.groups[(size_t)g];
    int16_t re[kBlockData], im[kBlockData];
    if (G.mod == kTc8psk23) {
        const Axes& ax = axes();
        for (int i = from; i < to;) {        // up to the next burst at a time
            const int d = G.sym0 + i, n = std::min(to - i, kBlockData - d % kBlockData);
            quant(frame + dataPos(d), n, re, im);
            tc8Costs(re, im, n, ax, out + (i - from), sign + (i - from));
            i += n;
        }
        return;
    }
    std::memset(sign, 0, (size_t)(to - from));
    // the soft coded bits in the order they were sent: those of the steps `from`.. (from a whole period on)
    const Punct& P = punct(G.mod);
    int perPeriod = 0;
    for (int k = 0; k < P.k; k++) perPeriod += (P.x[k] == '1') + (P.y[k] == '1');
    const int bitsPerSym = G.mod == kBpsk12 ? 1 : 2, nSym = G.count * kSlotSyms;
    const int p0 = from / P.k, p1 = (to + P.k - 1) / P.k;
    const int s0 = p0 * perPeriod / bitsPerSym, s1 = std::min(nSym, (p1 * perPeriod + bitsPerSym - 1) / bitsPerSym);
    static thread_local std::vector<int16_t> ser, xs, ys;
    ser.assign((size_t)((s1 - s0) * bitsPerSym + 2 * perPeriod), 0);
    int16_t* o = ser.data();
    for (int i = s0; i < s1;) {
        const int d = G.sym0 + i, n = std::min(s1 - i, kBlockData - d % kBlockData);
        quant(frame + dataPos(d), n, re, im);
        if (bitsPerSym == 1) {
            softBits(re, n, kMulBpsk, o);
        } else {
            int16_t a[kBlockData], b[kBlockData];
            softBits(re, n, kMulQpsk, a);
            softBits(im, n, kMulQpsk, b);
            for (int k = 0; k < n; k++) { o[2 * k] = a[k]; o[2 * k + 1] = b[k]; }
        }
        o += n * bitsPerSym;
        i += n;
    }
    const int16_t* v = ser.data() + (p0 * perPeriod - s0 * bitsPerSym);
    const size_t steps = (size_t)((p1 - p0) * P.k);
    xs.resize(steps); ys.resize(steps);
    int at[2][8];                            // where in a period's bits the x and y of each step are, -1: not sent
    for (int k = 0, q = 0; k < P.k; k++) { at[0][k] = P.x[k] == '1' ? q++ : -1; at[1][k] = P.y[k] == '1' ? q++ : -1; }
    for (int k = 0; k < P.k; k++) for (int c = 0; c < 2; c++) {
        int16_t* to16 = (c ? ys.data() : xs.data()) + k;
        const int a = at[c][k];
        if (a < 0) for (int p = 0; p < p1 - p0; p++) to16[p * P.k] = 0;
        else for (int p = 0; p < p1 - p0; p++) to16[p * P.k] = v[p * perPeriod + a];
    }
    const int skip = from - p0 * P.k;
    bitCosts(xs.data() + skip, ys.data() + skip, to - from, out);
}

}  // namespace isdbs
}  // namespace dect2
