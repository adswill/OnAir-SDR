// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/wbhf/wbhf_codec.h"
#include "dect2/dsp/simd.h"
#include "dect2/dsp/viterbi27_float.h"
#include <algorithm>
#include <cstring>

namespace dect2::wbhf {
namespace {

typedef int32_t Vec8i __attribute__((vector_size(32)));
typedef uint8_t Vec8b __attribute__((vector_size(8)));

DECT2_SIMD_BODY void pick(Vec8f& r, const Vec8i& up, const Vec8f& a, const Vec8f& b) {   // up: a, else b
    Vec8i x, y;
    std::memcpy(&x, &a, sizeof x); std::memcpy(&y, &b, sizeof y);
    x = (x & up) | (y & ~up);
    std::memcpy(&r, &x, sizeof r);
}
DECT2_SIMD_BODY void lower(Vec8f& r, const Vec8f& a, const Vec8f& b) { const Vec8i c = a < b; pick(r, c, a, b); }
DECT2_SIMD_BODY void higher(Vec8f& r, const Vec8f& a, const Vec8f& b) { const Vec8i c = a > b; pick(r, c, a, b); }

// ---- Viterbi, K = 9. States and decisions as in k7Forward (viterbi27_float.h): the newest bit on top, a byte for each new state ----
struct K9Signs {
    alignas(32) float a[128], b[128];   // what T1 and T2 are when neither the newest nor the oldest bit is set
    K9Signs() {
        for (uint32_t j = 0; j < 128; j++) {
            a[j] = __builtin_parity(j << 1 & kCodeK9.t1) ? 1.f : -1.f;
            b[j] = __builtin_parity(j << 1 & kCodeK9.t2) ? 1.f : -1.f;
        }
    }
};

// Both polynomials have the newest and the oldest bit, so each of the two turns both signs over: one branch value serves four branches.
DECT2_SIMD_BODY void k9ForwardBody(const K9Signs& s, const float* soft, size_t steps, float* pm, uint8_t* dec) {
    alignas(32) float even[128], odd[128];
    for (size_t t = 0; t < steps; t++, soft += 2, dec += 256) {
        for (int g = 0; g < 128; g += 8) {
#if defined(__clang__) || __GNUC__ >= 12
            Vec8f a, b;
            DECT2_VEC_LOAD(a, pm + 2 * g); DECT2_VEC_LOAD(b, pm + 2 * g + 8);
            const Vec8f e = __builtin_shufflevector(a, b, 0, 2, 4, 6, 8, 10, 12, 14), o = __builtin_shufflevector(a, b, 1, 3, 5, 7, 9, 11, 13, 15);
            DECT2_VEC_STORE(even + g, e); DECT2_VEC_STORE(odd + g, o);
#else
            for (int l = 0; l < 8; l++) { even[g + l] = pm[2 * (g + l)]; odd[g + l] = pm[2 * (g + l) + 1]; }
#endif
        }
        Vec8f best = {};
        for (int g = 0; g < 128; g += 8) {
            Vec8f e, o, m, n, r;
            DECT2_VEC_LOAD(e, even + g); DECT2_VEC_LOAD(o, odd + g); DECT2_VEC_LOAD(m, s.a + g); DECT2_VEC_LOAD(n, s.b + g);
            m = m * soft[0] + n * soft[1];
            const Vec8f e0 = e + m, o0 = o - m, e1 = e - m, o1 = o + m;
            const Vec8i u0 = o0 > e0, u1 = o1 > e1;
            const Vec8b d0 = __builtin_convertvector(u0 & 1, Vec8b), d1 = __builtin_convertvector(u1 & 1, Vec8b);
            std::memcpy(dec + g, &d0, 8); std::memcpy(dec + 128 + g, &d1, 8);
            pick(r, u0, o0, e0); DECT2_VEC_STORE(pm + g, r);
            if (g == 0) best = r; else higher(best, best, r);
            pick(r, u1, o1, e1); DECT2_VEC_STORE(pm + 128 + g, r);
            higher(best, best, r);
        }
        float top = best[0];
        for (int l = 1; l < 8; l++) top = std::max(top, best[l]);
        for (int g = 0; g < 256; g += 8) { Vec8f v; DECT2_VEC_LOAD(v, pm + g); v -= top; DECT2_VEC_STORE(pm + g, v); }
    }
}
DECT2_AVX2_DISPATCH(void, k9Forward, (const K9Signs& s, const float* soft, size_t steps, float* pm, uint8_t* dec), (s, soft, steps, pm, dec))

// ---- Demapper: for each bit the nearest point with a 0 and the nearest with a 1 ----
// The points stand in the order of their bits, so the half with a 1 is the upper one; folding the two halves leaves the same problem for the next bit.
DECT2_SIMD_BODY void nearestBody(const float* re, const float* im, int bits, float yr, float yi, float* out) {
    float d[8];
    int m = 1 << bits;
    if (m >= 8) {
        Vec8f v[32];
        int nv = m / 8;
        for (int i = 0; i < nv; i++) {
            Vec8f a, b;
            DECT2_VEC_LOAD(a, re + 8 * i); DECT2_VEC_LOAD(b, im + 8 * i);
            a -= yr; b -= yi;
            v[i] = a * a + b * b;
        }
        for (; nv > 1; nv /= 2) {
            const int h = nv / 2;
            Vec8f zero = v[0], one = v[h];
            for (int i = 1; i < h; i++) { lower(zero, zero, v[i]); lower(one, one, v[h + i]); }
            for (int i = 0; i < h; i++) lower(v[i], v[i], v[h + i]);
            float z = zero[0], o = one[0];
            for (int l = 1; l < 8; l++) { z = std::min(z, zero[l]); o = std::min(o, one[l]); }
            *out++ = z - o;
        }
        DECT2_VEC_STORE(d, v[0]);
        m = 8;
    } else {
        for (int i = 0; i < m; i++) d[i] = (re[i] - yr) * (re[i] - yr) + (im[i] - yi) * (im[i] - yi);
    }
    for (; m > 1; m /= 2) {
        const int h = m / 2;
        float z = d[0], o = d[h];
        for (int i = 1; i < h; i++) { z = std::min(z, d[i]); o = std::min(o, d[h + i]); }
        for (int i = 0; i < h; i++) d[i] = std::min(d[i], d[h + i]);
        *out++ = z - o;
    }
}
DECT2_AVX2_DISPATCH(void, nearest, (const float* re, const float* im, int bits, float yr, float yi, float* out), (re, im, bits, yr, yi, out))

int pskNumber(Mod m, int v) { return m == Mod::Bpsk ? kBpskSymbol[(size_t)v] : m == Mod::Qpsk ? kQpskSymbol[(size_t)v] : kPsk8Symbol[(size_t)v]; }
bool isPsk(Mod m) { return m == Mod::Bpsk || m == Mod::Qpsk || m == Mod::Psk8; }

}   // namespace

bool BlockCodec::configure(const Mode& m) {
    const Waveform* wf = waveform(m.kHz, m.wid);
    const Interleaver* il = interleaver(m.kHz, m.wid, m.len);
    if (!wf || !il || (m.k != 7 && m.k != 9)) return false;
    mode_ = m; bw_ = bandwidth(m.kHz); wf_ = wf; il_ = il; pu_ = puncture(wf->rate);
    scr_.clear(); map_.clear(); re_.clear(); im_.clear(); walsh_.clear();
    if (wf->mod == Mod::Walsh) {
        unitBits_ = bw_->walshBits;
        unitSymbols_ = bw_->walshChips;
        units_ = il->bits / unitBits_;
        for (const bool alternate : {false, true})
            for (int v = 0; v < 1 << unitBits_; v++)
                for (uint8_t c : walshSymbol(unitBits_, v, alternate)) walsh_.push_back(c ? -1.f : 1.f);
        return true;
    }
    const int bits = bitsPerSymbol(wf->mod);
    unitSymbols_ = wf->u;
    unitBits_ = wf->u * bits;
    units_ = il->frames;
    DataScrambler s;
    for (int i = 0; i < wf->u; i++) scr_.push_back((uint8_t)s.next(isPsk(wf->mod) ? 3 : bits));
    const auto points = constellation(wf->mod);
    const float g = unitPowerScale(wf->mod);
    for (int v = 0; v < 1 << bits; v++) {
        map_.push_back(points[(size_t)(isPsk(wf->mod) ? pskNumber(wf->mod, v) : v)] * g);
        re_.push_back(map_.back().real());
        im_.push_back(map_.back().imag());
    }
    return true;
}

void BlockCodec::encodeBits(const uint8_t* bytes, std::vector<uint8_t>& coded) {
    const size_t n = (size_t)il_->inputBits, size = (size_t)il_->bits, inc = (size_t)il_->increment, mem = (size_t)mode_.k - 1;
    const ConvCode c = mode_.k == 7 ? kCodeK7 : kCodeK9;
    const std::string_view p1 = mode_.k == 7 ? pu_->t1K7 : pu_->t1K9, p2 = mode_.k == 7 ? pu_->t2K7 : pu_->t2K9;
    const auto bit = [bytes](size_t i) { return (uint32_t)(bytes[i >> 3] >> (7 - (i & 7)) & 1); };
    coded.resize(size);
    uint32_t reg = 0;   // the newest bit on top (x^6 or x^8)
    for (size_t i = 0; i < mem; i++) reg = reg >> 1 | bit(i) << mem;
    size_t place = 0, col = 0;
    for (size_t i = 0; i < n; i++) {
        reg = reg >> 1 | bit((i + mem) % n) << mem;   // full tail biting: the first K - 1 bits come again at the end
        const uint8_t t1 = (uint8_t)__builtin_parity(reg & c.t1), t2 = (uint8_t)__builtin_parity(reg & c.t2);
        for (int r = 0; r < pu_->repeat; r++) {
            if (p1[col] == '1') { coded[place] = t1; place += inc; if (place >= size) place -= size; }
            if (p2[col] == '1') { coded[place] = t2; place += inc; if (place >= size) place -= size; }
            if (++col == p1.size()) col = 0;
        }
    }
}

void BlockCodec::encode(const uint8_t* bytes, std::vector<cf32>& symbols) {
    encodeBits(bytes, coded_);
    const auto psk = constellation(Mod::Psk8);
    const bool walsh = wf_->mod == Mod::Walsh, rotate = isPsk(wf_->mod);
    const int bits = walsh ? unitBits_ : bitsPerSymbol(wf_->mod);
    const uint8_t* c = coded_.data();
    const auto group = [&] { int v = 0; for (int b = 0; b < bits; b++) v = v << 1 | *c++; return v; };   // the oldest bit is the most significant
    symbols.reserve(symbols.size() + (size_t)units_ * (size_t)unitSymbols_);
    for (int u = 0; u < units_; u++) {
        if (walsh) {
            const float* w = &walsh_[(size_t)(((u == units_ - 1 ? 1 << bits : 0) + group()) * unitSymbols_)];
            for (int i = 0; i < unitSymbols_; i++) symbols.push_back(psk[wid0Scrambling()[(size_t)(u * unitSymbols_ + i) & 2047]] * w[i]);
        } else {
            for (int i = 0; i < unitSymbols_; i++) {
                const int v = group(), s = scr_[(size_t)i];
                symbols.push_back(rotate ? psk[(size_t)((pskNumber(wf_->mod, v) + s) & 7)] : map_[(size_t)(v ^ s)]);
            }
        }
    }
}

void BlockCodec::demap(const cf32* y, int first, int n, float noise, float* soft) const {
    const auto psk = constellation(Mod::Psk8);
    const int bits = bitsPerSymbol(wf_->mod);
    const float g = 1 / std::max(noise, 1e-9f);
    const bool rotate = isPsk(wf_->mod);
    for (int i = 0; i < n; i++, soft += bits) {
        const int s = scr_[(size_t)(first + i)];
        const cf32 r = psk[(size_t)s & 7];
        const float a = y[i].real(), b = y[i].imag();
        const float yr = rotate ? a * r.real() + b * r.imag() : a, yi = rotate ? b * r.real() - a * r.imag() : b;
        nearest(re_.data(), im_.data(), bits, yr, yi, soft);
        for (int k = 0; k < bits; k++) soft[k] *= !rotate && (s >> (bits - 1 - k) & 1) ? -g : g;   // QAM: a set scrambling bit turns the bit over
    }
}

float BlockCodec::demapWalsh(const cf32* chips, int index, bool alternate, float noise, float* soft) const {
    const auto psk = constellation(Mod::Psk8);
    const auto& seq = wid0Scrambling();
    const int n = unitSymbols_, values = 1 << unitBits_;
    float x[64], corr[16] = {};
    for (int i = 0; i < n; i++) {
        const cf32 r = psk[seq[((size_t)index * (size_t)n + (size_t)i) & 2047]];
        x[i] = chips[i].real() * r.real() + chips[i].imag() * r.imag();
    }
    const float* w = &walsh_[(size_t)(alternate ? values * n : 0)];
    for (int v = 0; v < values; v++, w += n) for (int i = 0; i < n; i++) corr[v] += x[i] * w[i];
    const float g = 2 / std::max(noise, 1e-9f);
    for (int k = 0; k < unitBits_; k++) {
        float best[2] = {-1e30f, -1e30f};
        for (int v = 0; v < values; v++) { float& b = best[v >> (unitBits_ - 1 - k) & 1]; b = std::max(b, corr[v]); }
        soft[k] = (best[1] - best[0]) * g;
    }
    return *std::max_element(corr, corr + values);
}

// Tail biting: the trellis runs over the block with a stretch of its own end before it and of its start behind it, from all states alike. The way
// back is taken a piece at a time, each from `wrap` steps further on, so that the decisions of a long block need not be kept.
void BlockCodec::viterbi(size_t n) {
    const size_t mem = (size_t)mode_.k - 1, states = (size_t)1 << mem, half = states / 2;
    const size_t wrap = 32 * mem, piece = 2048, total = n + 2 * wrap;   // the code of rate 9/10 needs this many steps
    static const uint32_t kPoly7[2] = {kCodeK7.t1, kCodeK7.t2};
    static const dsp::K7Signs kSigns7(kPoly7, 2, 1.f);
    static const K9Signs kSigns9;
    alignas(32) float pm[256] = {};
    dec_.resize((piece + wrap) * states);
    in_.resize(n);
    size_t at = (n - wrap % n) % n, fed = 0, held = 0, base = 0;   // at: place in the block; base: the step of dec_[0]
    while (base < total) {
        while (fed < total && held < piece + wrap) {
            const size_t m = std::min({n - at, total - fed, piece + wrap - held});
            if (mode_.k == 7) dsp::k7Forward(kSigns7, &pair_[2 * at], m, pm, dec_.data() + held * states);
            else k9Forward(kSigns9, &pair_[2 * at], m, pm, dec_.data() + held * states);
            fed += m; held += m; at += m;
            if (at == n) at = 0;
        }
        const size_t done = fed == total ? held : piece;
        size_t s = (size_t)(std::max_element(pm, pm + states) - pm);
        for (size_t t = held; t-- > 0;) {
            const size_t step = base + t;
            if (t < done && step >= wrap && step < wrap + n) in_[(step - wrap + mem) % n] = (uint8_t)(s >> (mem - 1));   // pair i is taken when bit i + K - 1 goes in
            s = (s & (half - 1)) << 1 | dec_[t * states + s];
        }
        held -= done; base += done;
        std::memmove(dec_.data(), dec_.data() + done * states, held * states);
    }
}

BlockCodec::Quality BlockCodec::decode(const float* soft, std::vector<uint8_t>& bytes) {
    const size_t n = (size_t)il_->inputBits, size = (size_t)il_->bits, inc = (size_t)il_->increment;
    const std::string_view p1 = mode_.k == 7 ? pu_->t1K7 : pu_->t1K9, p2 = mode_.k == 7 ? pu_->t2K7 : pu_->t2K9;
    pair_.assign(2 * n, 0.f);
    size_t place = 0, col = 0;
    for (size_t i = 0; i < n; i++)
        for (int r = 0; r < pu_->repeat; r++) {
            if (p1[col] == '1') { pair_[2 * i] += soft[place]; place += inc; if (place >= size) place -= size; }
            if (p2[col] == '1') { pair_[2 * i + 1] += soft[place]; place += inc; if (place >= size) place -= size; }
            if (++col == p1.size()) col = 0;
        }
    viterbi(n);
    bytes.assign(n / 8, 0);
    for (size_t i = 0; i < n; i++) bytes[i >> 3] = (uint8_t)(bytes[i >> 3] << 1 | in_[i]);
    encodeBits(bytes.data(), coded_);
    Quality q;
    for (size_t i = 0; i < size; i++) { q.counted += soft[i] != 0.f; q.errors += soft[i] != 0.f && (soft[i] > 0.f) != (coded_[i] != 0); }
    return q;
}

int64_t EomFinder::push(const uint8_t* bytes, size_t n) {
    for (size_t i = 0; i < 8 * n; i++) {
        reg_ = reg_ << 1 | (bytes[i >> 3] >> (7 - (i & 7)) & 1u);
        if (++bits_ >= 32 && reg_ == kEom) return bits_ - 32;
    }
    return -1;
}

}   // namespace dect2::wbhf
