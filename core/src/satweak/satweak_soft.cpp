// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/satweak/satweak_soft.h"
#include "dect2/dsp/dsp_compat.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>

namespace dect2::satweak {

void SoftStream::trim(int64_t keepFrom) {
    const int64_t n = std::min<int64_t>(keepFrom - base_, (int64_t)v_.size());
    if (n < 1 << 18) return;
    v_.erase(v_.begin(), v_.begin() + n);
    base_ += n;
}

// ---------------------------------------------------------------- the known pattern
std::vector<float> differentialPattern(const std::vector<uint8_t>& bits, bool changeOnZero) {
    std::vector<float> p;
    p.reserve(bits.size());
    float level = 1.f;
    for (uint8_t b : bits) {
        if ((b != 0) != changeOnZero) level = -level;
        p.push_back(level);
    }
    return p;
}

void SoftSync::configure(const std::vector<float>& pattern, float sigmas) {
    pat_ = pattern;
    log2n_ = 0;
    while ((size_t)1 << log2n_ < pat_.size() * 3) log2n_++;
    n_ = 1 << log2n_;
    specRe_.assign((size_t)n_, 0.f);
    specIm_.assign((size_t)n_, 0.f);
    for (size_t i = 0; i < pat_.size(); i++) specRe_[i] = pat_[i];
    fftSplit(specRe_.data(), specIm_.data(), log2n_, false);
    thr_ = sigmas / std::sqrt((float)std::max<size_t>(1, pat_.size()));
    reset();
}

void SoftSync::scan(const SoftStream& s, std::vector<Hit>& out) {
    const int P = (int)pat_.size();
    if (!P) return;
    next_ = std::max(next_, s.begin());
    const int hop = n_ - P + 1;
    std::vector<float> re((size_t)n_), im((size_t)n_);
    std::vector<double> energy((size_t)n_ + 1);
    while (s.end() - next_ >= n_) {
        const float* x = s.at(next_);
        energy[0] = 0;
        for (int i = 0; i < n_; i++) {
            re[(size_t)i] = x[i];
            im[(size_t)i] = 0.f;
            energy[(size_t)i + 1] = energy[(size_t)i] + (double)x[i] * x[i];
        }
        fftSplit(re.data(), im.data(), log2n_, false);
        for (int i = 0; i < n_; i++) {   // X * conj(P)
            const float a = re[(size_t)i], b = im[(size_t)i], c = specRe_[(size_t)i], d = specIm_[(size_t)i];
            re[(size_t)i] = a * c + b * d;
            im[(size_t)i] = b * c - a * d;
        }
        fftSplit(re.data(), im.data(), log2n_, true);
        std::vector<std::pair<float, int>> peaks;
        for (int k = 0; k < hop; k++) {
            const double e = energy[(size_t)(k + P)] - energy[(size_t)k];
            if (e <= 1e-20) continue;
            const float score = (float)(std::fabs(re[(size_t)k]) / n_ / std::sqrt(e * P));
            if (score > thr_) peaks.push_back({score, k});
        }
        std::sort(peaks.begin(), peaks.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
        std::vector<Hit> found;
        // A real hit scores about the same every time. Parts of the data can match a good half of the pattern (GVAR scrambles its blocks
        // with the same shift register the pattern comes from), so a hit far below what real ones score is not taken.
        const float gate = peaks.empty() ? 0.f : 0.72f * std::max(ref_, peaks.front().first);
        for (const auto& pk : peaks) {
            if (pk.first < gate) break;
            const int64_t at = next_ + pk.second;
            bool near = last_ >= 0 && at - last_ < P;
            for (const Hit& h : found) near = near || std::llabs((long long)(h.at - at)) < P;
            if (near) continue;
            const double e = energy[(size_t)(pk.second + P)] - energy[(size_t)pk.second];
            Hit h;
            h.at = at;
            h.score = pk.first;
            h.amp = (float)(std::fabs(re[(size_t)pk.second]) / n_ / P);
            h.noise = (float)std::max(1e-9, e / P - (double)h.amp * h.amp);
            found.push_back(h);
            if (found.size() > 8) break;
        }
        if (found.empty()) ref_ *= 0.995f;     // a fading signal: the expectation comes down
        for (const Hit& h : found) ref_ = h.score > ref_ ? h.score : ref_ + 0.2f * (h.score - ref_);
        std::sort(found.begin(), found.end(), [](const Hit& a, const Hit& b) { return a.at < b.at; });
        for (const Hit& h : found) {
            out.push_back(h);
            last_ = h.at;
        }
        next_ += hop;
    }
}

// ---------------------------------------------------------------- the pixels
void initRow(SoftRow& r, int width, int bits) {
    r.bits = bits;
    r.width = width;
    r.h.assign((size_t)width * (size_t)(bits + 1), 0.f);
    r.flip.assign((size_t)width, 0);
}

void setPixel(SoftRow& r, int x, const float* sym, const uint8_t* mask, float scale, bool invertValue) {
    const int bits = r.bits;
    float* h = &r.h[(size_t)x * (size_t)(bits + 1)];
    for (int k = 0; k <= bits; k++) h[k] = std::max(-24.f, std::min(24.f, sym[k - 1] * scale));
    unsigned f = 0;
    for (int i = 0; i < bits; i++) f = f << 1 | (unsigned)(mask[i] & 1);
    r.flip[(size_t)x] = (uint8_t)(invertValue ? f ^ ((1u << bits) - 1) : f);
}

void fillRow(SoftRow& r, const float* sym, size_t nsym, const uint8_t* mask, size_t first, size_t stride, int width, int bits, float scale, bool invertValue) {
    initRow(r, width, bits);
    for (int x = 0; x < width; x++) {
        const size_t p = first + (size_t)x * stride;
        if (p + (size_t)bits > nsym) break;
        setPixel(r, x, sym + p, mask + p, scale, invertValue);
    }
}

static inline float fastExp(float x) {   // for x <= 0, a few per cent
    union { uint32_t i; float f; } u;
    u.i = (uint32_t)(12102203.f * std::max(x, -30.f) + 1064866805.f);
    return u.f;
}

// A pixel whose symbols are all this sure (half LLR) needs no help from its neighbours
constexpr float kSure = 4.f;
// The most bits a doubtful pixel is searched over: what lies below is noise there, and every bit doubles the work
constexpr int kSearchBits = 6;

void estimateRow(const SoftRow& r, const uint8_t* up, const uint8_t* down, const uint8_t* cur, uint8_t* out) {
    const int B = r.bits, E = std::min(B, kSearchBits), N = 1 << E, W = r.width;
    const int shift = 8 - E, half = shift > 0 ? 1 << (shift - 1) : 0;
    const int fullShift = 8 - B, fullHalf = fullShift > 0 ? 1 << (fullShift - 1) : 0;
    float m[1 << kSearchBits], ll[1 << kSearchBits], w[1 << kSearchBits], val[1 << kSearchBits], sign[1 << kSearchBits];
    for (int v = 0; v < N; v++) {
        val[v] = (float)((v << shift) + half);
        sign[v] = __builtin_parity((unsigned)v) ? 1.f : -1.f;
    }
    for (int x = 0; x < W; x++) {
        const float* h = &r.h[(size_t)x * (size_t)(B + 1)];
        float least = std::fabs(h[0]);
        for (int i = 1; i <= B; i++) least = std::min(least, std::fabs(h[i]));
        if (least > kSure) {
            unsigned u = 0;
            for (int i = 0; i < B; i++) u = u << 1 | (unsigned)((h[i] > 0) != (h[i + 1] > 0));
            out[x] = (uint8_t)(((u ^ r.flip[(size_t)x]) << fullShift) + (unsigned)fullHalf);
            continue;
        }
        // the correlation of every value's symbol pattern with what came: a tree over the bits. With u = value XOR flip the symbol
        // after bit i has the sign of the parity of u's top i + 1 bits; the unknown level before the word turns all signs at once.
        m[0] = -h[0];
        for (int i = 0, count = 1; i < E; i++, count <<= 1) {
            const float a = h[i + 1];
            for (int j = count - 1; j >= 0; j--) {
                const float v = m[j], s = sign[j] * a;
                m[2 * j] = v + s;
                m[2 * j + 1] = v - s;
            }
        }
        for (int u = 0; u < N; u++) {   // log cosh: both levels before the word
            const float a = std::fabs(m[u]);
            const float t = std::max(0.f, 1.f - 0.5f * a);
            ll[u] = a + 0.693f * t * t;
        }
        // what the neighbours say
        int nb[4], n = 0;
        if (up) nb[n++] = up[x];
        if (down) nb[n++] = down[x];
        if (cur && x > 0) nb[n++] = cur[x - 1];
        if (cur && x + 1 < W) nb[n++] = cur[x + 1];
        float mid = 0, inv = 0, cap = 0;
        if (n) {
            std::sort(nb, nb + n);
            mid = (n & 1) ? (float)nb[n / 2] : 0.5f * (float)(nb[n / 2 - 1] + nb[n / 2]);
            float spread = 0;
            for (int i = 0; i < n; i++) spread += std::fabs((float)nb[i] - mid);
            spread /= (float)n;
            // one neighbour says less than four
            const float s = std::max(n >= 3 ? 4.f : 12.f, 1.2f * spread);
            inv = 1.f / s;
            cap = std::log(1.f + 3000.f * inv);   // about one pixel in fifty is an edge or a speck and has any value
        }
        const unsigned flip = (unsigned)r.flip[(size_t)x] >> (B - E);
        for (int v = 0; v < N; v++) w[v] = ll[(unsigned)v ^ flip] - std::min(cap, std::fabs(val[v] - mid) * inv);
        float best = w[0];
        for (int v = 1; v < N; v++) best = std::max(best, w[v]);
        float sum = 0, acc = 0;
        for (int v = 0; v < N; v++) {
            const float e = fastExp(w[v] - best);
            sum += e;
            acc += e * val[v];
        }
        out[x] = (uint8_t)std::min(255.f, acc / sum + 0.5f);
    }
}

std::vector<SoftPlane::Out> SoftPlane::push(int y, SoftRow&& r) {
    std::vector<Out> out;
    const bool haveAbove = prevY_ == y - 1 && prevRow_.width == r.width;
    const uint8_t* up = haveAbove ? prevPix_.data() : nullptr;
    std::vector<uint8_t> a((size_t)r.width), b((size_t)r.width);
    estimateRow(r, up, nullptr, nullptr, a.data());
    if (haveAbove) {
        // the row above, now that it has a neighbour below; then this one again under what the row above became
        std::vector<uint8_t> p((size_t)r.width);
        const uint8_t* above2 = beforeY_ == prevY_ - 1 && beforePix_.size() == p.size() ? beforePix_.data() : nullptr;
        estimateRow(prevRow_, above2, a.data(), prevPix_.data(), p.data());
        estimateRow(r, p.data(), nullptr, a.data(), b.data());
        beforePix_ = p;
        beforeY_ = prevY_;
        out.push_back({prevY_, std::move(p)});
    } else {
        estimateRow(r, up, nullptr, a.data(), b.data());
        beforeY_ = -1000000;
    }
    prevRow_ = std::move(r);
    prevPix_ = b;
    prevY_ = y;
    out.push_back({y, std::move(b)});
    return out;
}

int Reducer::push(int y, const std::vector<uint8_t>& row, std::vector<uint8_t>& out) {
    const int k = y >= 0 ? y / fy_ : 0, in = y >= 0 ? y % fy_ : 0;
    Group* g = nullptr;
    for (auto& q : groups_) if (q.k == k) g = &q;
    if (!g) {
        groups_.push_back({k, std::vector<std::vector<uint8_t>>((size_t)fy_)});
        if (groups_.size() > 3) groups_.pop_front();
        g = &groups_.back();
    }
    g->rows[(size_t)in] = row;
    const size_t w = row.size() / (size_t)fx_;
    std::vector<uint32_t> acc(w, 0);
    int rows = 0;
    for (const auto& q : g->rows) {
        if (q.size() != row.size()) continue;
        rows++;
        for (size_t x = 0; x < w; x++)
            for (int d = 0; d < fx_; d++) acc[x] += q[x * (size_t)fx_ + (size_t)d];
    }
    out.resize(w);
    const uint32_t div = (uint32_t)(rows * fx_);
    for (size_t x = 0; x < w; x++) out[x] = (uint8_t)((acc[x] + div / 2) / div);
    return k;
}

// ---------------------------------------------------------------- the line counter
void CounterTracker::configure(int bits, int maxValue) {
    bits_ = bits;
    max_ = maxValue;
    reset();
}

void CounterTracker::reset() {
    score_.assign((size_t)max_, 0.f);
    margin_ = 0;
}

int CounterTracker::update(int64_t blockNo, const float* llr) {
    if (score_.size() != (size_t)max_) reset();
    const int base = (int)(((blockNo % max_) + max_) % max_);
    // a reading with no doubt in any bit is believed at once (a new picture starts the count again)
    int now = 0;
    float least = 1e30f;
    for (int i = 0; i < bits_; i++) {
        now = now << 1 | (llr[i] > 0);
        least = std::min(least, std::fabs(llr[i]));
    }
    if (least > 5.f && now < max_) reset();
    float best = -1e30f, second = -1e30f;
    int bestValue = 0;
    for (int o = 0; o < max_; o++) {
        const int v = (base + o) % max_;
        float s = score_[(size_t)o] * 0.85f;
        for (int i = 0; i < bits_; i++) s += (v >> (bits_ - 1 - i) & 1) ? llr[i] : -llr[i];
        score_[(size_t)o] = s;
        if (s > best) {
            second = best;
            best = s;
            bestValue = v;
        } else if (s > second) {
            second = s;
        }
    }
    margin_ = best - second;
    return bestValue;
}

} // namespace dect2::satweak
