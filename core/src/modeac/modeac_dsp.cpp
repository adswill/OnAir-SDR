// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Mode A / C reply detector (see modeac_dsp.h).
#include "dect2/modeac/modeac_dsp.h"
#include "dect2/modeac/modeac_proto.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <bit>
#include <cmath>
#include <cstring>

namespace dect2 {

using namespace modeac;

namespace {
typedef float Vec4f __attribute__((vector_size(16)));
typedef int32_t Vec4i __attribute__((vector_size(16)));
inline Vec4f load4(const float* p) { Vec4f v; std::memcpy(&v, p, sizeof v); return v; }

// 64 samples: the offset dc is moved on by their mean and taken out (half way through the move, as if it had followed every sample); the power of
// each sample, the largest power of every 16. Returns the sum of the powers.
DECT2_SIMD_BODY float powerBlockBody(const float* x, float* dc, float* pw, float* top) {
    Vec4f s0 = {}, s1 = {};
    for (int j = 0; j < 128; j += 8) { s0 += load4(x + j); s1 += load4(x + j + 4); }
    s0 += s1;
    constexpr float k = 0.0155041f;                      // 1 - (1 - 1/4096)^64
    const float mr = k * ((s0[0] + s0[2]) * (1.f / 64.f) - dc[0]), mi = k * ((s0[1] + s0[3]) * (1.f / 64.f) - dc[1]);
    const float dr = dc[0] + 0.5f * mr, di = dc[1] + 0.5f * mi;
    dc[0] += mr; dc[1] += mi;
    const Vec4f vr = {dr, dr, dr, dr}, vi = {di, di, di, di};
    Vec4f sp = {};
    for (int g = 0; g < 4; g++) {
        Vec4f m = {};
        for (int j = 0; j < 16; j += 4) {
            const Vec4f u = load4(x), v = load4(x + 4);
            x += 8;
            const Vec4f re = __builtin_shufflevector(u, v, 0, 2, 4, 6), im = __builtin_shufflevector(u, v, 1, 3, 5, 7);
            const Vec4f a = re - vr, b = im - vi, p = a * a + b * b;
            sp += p;
            m = p > m ? p : m;
            std::memcpy(pw, &p, sizeof p);
            pw += 4;
        }
        top[g] = std::max(std::max(m[0], m[1]), std::max(m[2], m[3]));
    }
    return (sp[0] + sp[1]) + (sp[2] + sp[3]);
}
DECT2_AVX2_DISPATCH(float, powerBlock, (const float* x, float* dc, float* pw, float* top), (x, dc, pw, top))
}  // namespace

void ModeAcDemod::configure(double rate) {
    rate_ = rate;
    spus_ = rate * 1e-6;
    reset();
}

void ModeAcDemod::reset() {
    // the refinement and the test look up to 2 us before the search position: zeros before the first sample
    const int pad = ((int)(4.0 * spus_) / kChunk + 1) * kChunk;
    pw_.assign((size_t)pad, 0.f);
    top_.assign((size_t)pad / kGroup, 0.f);
    part_.clear();
    base_ = (int64_t)samples_ - pad;
    scanPos_ = pad;
    dcInit_ = false;
    blockN_ = 0; blockPos_ = 0; n0_ = 0; noiseReady_ = false;
}

double ModeAcDemod::noiseDbfs() const { return n0_ > 0 ? 10.0 * std::log10((double)n0_) : -120.0; }

void ModeAcDemod::updateNoise(float mean) {
    blocks_[blockPos_] = mean;
    blockPos_ = (blockPos_ + 1) % 24; blockN_ = std::min(blockN_ + 1, 24);
    if (blockN_ < 8) return;
    float v[24];
    std::copy(blocks_, blocks_ + blockN_, v);
    std::nth_element(v, v + blockN_ / 4, v + blockN_);   // the lower quartile: Mode S traffic and replies lift the others
    n0_ = std::max(v[blockN_ / 4], 1e-12f);
    noiseReady_ = true;
}

void ModeAcDemod::feed(const cf32* x, size_t n) {
    if (!ready() || n == 0) return;
    samples_ += n;
    if (!part_.empty()) {
        const size_t m = std::min(n, (size_t)kChunk - part_.size());
        part_.insert(part_.end(), x, x + m);
        x += m; n -= m;
        if (part_.size() < (size_t)kChunk) return;
        chunk(part_.data());
        part_.clear();
    }
    for (; n >= (size_t)kChunk; x += kChunk, n -= kChunk) chunk(x);
    part_.assign(x, x + n);
}

// The power of the samples with the radio's DC offset taken out (a time constant of 4096 samples, moved on every 64), the noise, the search.
void ModeAcDemod::chunk(const cf32* x) {
    const size_t at = pw_.size();
    pw_.resize(at + kChunk);
    top_.resize((at + kChunk) / kGroup);
    const float* xf = reinterpret_cast<const float*>(x);
    float fixed[128];
    double sum = 0;
    for (int i = 0; i < kChunk; i += 64) {
        const float* b = xf + 2 * i;
        float* pw = &pw_[at + (size_t)i];
        float* top = &top_[(at + (size_t)i) / kGroup];
        if (!dcInit_) {
            dcInit_ = true;
            const bool ok = std::isfinite(b[0]) && std::isfinite(b[1]);
            dc_[0] = ok ? b[0] : 0; dc_[1] = ok ? b[1] : 0;
        }
        const float dc0[2] = {dc_[0], dc_[1]};
        float s = powerBlock(b, dc_, pw, top);
        if (!std::isfinite(s)) {                      // broken samples count as zeros
            for (int k = 0; k < 64; k++) {
                const bool ok = std::fabs(b[2 * k]) < 1e15f && std::fabs(b[2 * k + 1]) < 1e15f;
                fixed[2 * k] = ok ? b[2 * k] : 0.f; fixed[2 * k + 1] = ok ? b[2 * k + 1] : 0.f;
            }
            dc_[0] = dc0[0]; dc_[1] = dc0[1];
            s = powerBlock(fixed, dc_, pw, top);
        }
        sum += s;
    }
    updateNoise((float)(sum / kChunk));
    scan();
    compact();
}

void ModeAcDemod::compact() {
    const int64_t drop = (int64_t)(scanPos_ - 4.0 * spus_) / kChunk * kChunk;   // the refinement looks a little before the search position
    if (drop < 16384) return;
    pw_.erase(pw_.begin(), pw_.begin() + drop);
    top_.erase(top_.begin(), top_.begin() + drop / kGroup);
    base_ += drop;
    scanPos_ -= (double)drop;
}

double ModeAcDemod::win(double x, double w) const {
    const double y = x + w;
    const int i = (int)x, j = (int)y;
    const float* p = pw_.data();
    double s = (y - j) * p[j] - (x - i) * p[i];
    for (int k = i; k < j; k++) s += p[k];
    return s / w;
}

// One bit for every sample from lookBase_ to end: whether it reaches thr. Only groups with such a sample are read.
void ModeAcDemod::markStrong(double from, double end, float thr) {
    lookBase_ = (int64_t)from / 64 * 64;
    maskAt_ = -1;
    const int64_t last = std::min((int64_t)end, (int64_t)pw_.size() - 1);
    strong_.assign((size_t)(std::max<int64_t>(last - lookBase_, 0) / 64 + 3), 0);
    const Vec4f t = {thr, thr, thr, thr};
    const Vec4i weight = {1, 2, 4, 8};
    for (int64_t g = lookBase_ / kGroup; g <= last / kGroup; g++) {
        if (top_[(size_t)g] < thr) continue;
        const float* p = pw_.data() + g * kGroup;
        uint64_t m = 0;
        for (int k = 0; k < kGroup; k += 4) {
            const Vec4i h = (Vec4i)(load4(p + k) >= t) & weight;
            m |= (uint64_t)((h[0] | h[1]) | (h[2] | h[3])) << k;
        }
        const int64_t at = g * kGroup - lookBase_;
        strong_[(size_t)(at >> 6)] |= m << (at & 63);
    }
}

// Bit i: a strong sample among those from at + i to at + i + reach
uint64_t ModeAcDemod::strongFrom(int64_t at, int reach) const {
    const auto get = [&](int64_t p) {
        const size_t w = (size_t)(p >> 6);
        const int o = (int)(p & 63);
        if (w + 1 >= strong_.size()) return (uint64_t)0;
        return o ? strong_[w] >> o | strong_[w + 1] << (64 - o) : strong_[w];
    };
    uint64_t m = 0;
    for (int64_t p = at; p < at + 64 + reach; p += 64) m |= get(p);
    if (!m) return 0;
    m = get(at);
    for (int k = 1; k <= reach; k++) m |= get(at + k);
    return m;
}

double ModeAcDemod::nextStart(double s, double end) {
    const double w = 0.5 * spus_, step = 0.125 * spus_, d2 = 20.3 * spus_;
    const int reach = (int)w + 1;
    while (s < end) {
        const int64_t i = (int64_t)s;
        if (maskAt_ < 0 || i >= maskAt_ + 64) {
            // the windows that start in the next 64 samples, and those 20.3 us later
            maskAt_ = i;
            mask64_ = strongFrom(i - lookBase_, reach);
            if (mask64_) mask64_ &= strongFrom(i - lookBase_ + (int64_t)d2, reach + 1);
        }
        const uint64_t m = mask64_ >> (i - maskAt_);
        if (m & 1) return s;
        // not past the end: the samples behind it are not marked yet
        const int64_t to = std::min(m ? i + std::countr_zero(m) : maskAt_ + 64, (int64_t)end + 1);
        s += std::max(1.0, std::ceil(((double)to - s) / step)) * step;
    }
    return s;
}

void ModeAcDemod::scan() {
    const double endLimit = (double)pw_.size() - (kLagUs + 30.0) * spus_;
    if (!noiseReady_) { scanPos_ = std::max(scanPos_, endLimit); return; }
    const double w = 0.5 * spus_, step = 0.125 * spus_, d2 = 20.3 * spus_;
    const double thr = kPulse_ * n0_;
    const float look = (float)(thr * 0.99999);          // the largest sample of a window that reaches thr is not below this
    if (scanPos_ < endLimit) markStrong(scanPos_, endLimit + d2 + w + 2.0, look);
    while (scanPos_ < endLimit) {
        const double s = nextStart(scanPos_, endLimit);
        scanPos_ = s;
        if (s >= endLimit) break;
        if (win(s, w) < thr || win(s + d2, w) < thr) { scanPos_ += step; continue; }
        candidates_++;
        // timing: the offset that makes the weaker of the two framing pulses strongest
        double best = -1, sBest = s;
        for (int k = -8; k <= 8; k++) {
            const double sx = s + k * 0.05 * spus_;
            const double sc = std::min(win(sx, w), win(sx + d2, w));
            if (sc > best) { best = sc; sBest = sx; }
        }
        Raw r;
        if (testAt(sBest, r)) {
            accepted_++;
            if (sink_) sink_(r);
            scanPos_ = sBest + 21.0 * spus_;
        } else {
            scanPos_ = sBest + 0.6 * spus_;
        }
    }
}

bool ModeAcDemod::testAt(double s0, Raw& out) {
    const double w = 0.5 * spus_;
    const double off = -0.025 * spus_;          // the window sits on the pulse, 0.025 us early on both sides
    double e[18] = {};
    for (int k = 0; k <= 16; k++) e[k] = win(s0 + off + k * kSlotUs * spus_, w);
    e[17] = win(s0 + off + 17 * kSlotUs * spus_, w);
    const double L = std::min(e[0], e[14]);
    if (L < kPulse_ * n0_ || std::max(e[0], e[14]) > 4.0 * L) { rejShape_++; return false; }   // framing pulses of one transmitter
    const double on = 0.4 * L;
    if (e[7] > on) { rejShape_++; return false; }                     // X is empty
    if (e[15] > on * 0.8 || e[16] > on * 0.8) { rejShape_++; return false; }     // nothing between F2 and SPI
    if (win(s0 + off - kSlotUs * spus_, w) > on) { rejShape_++; return false; }  // and nothing right before F1
    // little energy between the pulses
    double gmax = 0, gsum = 0;
    for (int k = 0; k < 14; k++) {
        const double g = win(s0 + (k * kSlotUs + 0.62) * spus_, 0.7 * spus_);
        gmax = std::max(gmax, g); gsum += g;
    }
    if (gmax > 0.45 * L || gsum / 14.0 > 0.18 * L) { rejShape_++; return false; }
    uint16_t bits = 0; double psum = 0; int pn = 0;
    for (int s = 1; s <= 13; s++) if (e[s] > on) { bits = setSlot(bits, s, true); psum += e[s]; pn++; }
    psum += e[0] + e[14]; pn += 2;
    const double t0 = ((double)base_ + s0) / rate_, t1 = t0 + (kReplyUs + 1.0) * 1e-6;
    if (mask_ && mask_(t0 - 1.5e-6, t1)) { masked_++; return false; }
    out.timeSec = t0;
    out.bits = bits;
    out.spi = e[17] > on;
    const double lvl = psum / pn;
    out.levelDbfs = (float)(10.0 * std::log10(std::max(lvl, 1e-12)));
    out.snrDb = (float)(10.0 * std::log10(std::max(lvl / n0_, 1e-6)));
    return true;
}

} // namespace dect2
