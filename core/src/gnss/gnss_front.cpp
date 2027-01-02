// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Front end of one GNSS signal band (see gnss_front.h).
#include "dect2/gnss/gnss_front.h"
#include "dect2/common/diag.h"
#include "dect2/common/window.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include "dect2/dsp/dsp_compat.h"
#include "dect2/dsp/simd.h"

namespace dect2 {

namespace {
constexpr int kMixBlock = 256;
}

void GnssBand::init(double fsIn, double offsetHz, double fsOut, size_t keepSamples) {
    fsIn_ = fsIn; fsOut_ = fsOut; offset_ = offsetHz; ratio_ = fsIn / fsOut; keep_ = keepSamples;
    // Kaiser windowed sinc, cutoff at half the output rate (or 0.47 of the input rate when that is lower); the length follows the transition width
    int taps = (int)std::ceil(10.3 * std::max(1.0, ratio_));
    taps = std::min(128, std::max(16, (taps + 3) & ~3));
    taps_ = taps;
    const double fc = std::min(0.5 * fsOut, 0.47 * fsIn) / fsIn;      // cycles per input sample
    const double beta = 6.5, i0b = window::besselI0(beta);
    h_.assign((size_t)kPhases * taps_ * 2, 0.f);
    for (int q = 0; q < kPhases; q++) {
        const double frac = (double)q / kPhases;
        double sum = 0;
        std::vector<double> t(taps_);
        for (int k = 0; k < taps_; k++) {
            const double x = (k - (taps_ / 2 - 1)) - frac;                 // distance of tap k from the output position, input samples
            const double arg = 2 * fc * x;
            const double sinc = std::fabs(arg) < 1e-12 ? 1.0 : std::sin(M_PI * arg) / (M_PI * arg);
            const double r = x / (taps_ / 2.0);
            const double win = std::fabs(r) >= 1 ? 0.0 : window::besselI0(beta * std::sqrt(1 - r * r)) / i0b;
            t[k] = sinc * win;
            sum += t[k];
        }
        for (int k = 0; k < taps_; k++) { h_[((size_t)q * taps_ + k) * 2] = (float)(t[k] / sum); h_[((size_t)q * taps_ + k) * 2 + 1] = (float)(t[k] / sum); }
    }
    mix_.resize(kMixBlock);
    const double w = -2 * M_PI * offset_ / fsIn_;
    for (int i = 0; i < kMixBlock; i++) mix_[i] = cf32((float)std::cos(w * i), (float)std::sin(w * i));
    reset();
}

void GnssBand::reset() {
    hist_.assign((size_t)taps_, cf32(0.f, 0.f));
    inBase_ = -taps_;
    nextOut_ = 0; inTotal_ = 0; mixPhase_ = 0;
    buf_.clear();
    base_ = 0;
    raw_.clear(); rawBase_ = 0; exNextFrame_ = 0; exQuiet_ = 0;
    exTail_.assign((size_t)kExHop, cf32(0.f, 0.f));
    excisedBins = frames = 0;
    if (exWin_.empty()) {
        exWin_.resize(kExN);
        for (int i = 0; i < kExN; i++) exWin_[i] = (float)std::sin(M_PI * (i + 0.5) / kExN);     // sqrt of a Hann window
        exRe_.resize(kExN); exIm_.resize(kExN); exPow_.resize(kExN); exA_.resize(kExN); exB_.resize(kExN); exKill_.resize(kExN);
    }
}

void GnssBand::excise() {
    // Frames start every kExHop samples. Frame j is complete when raw_ holds its kExN samples; its first half completes the output of the previous half-frame.
    while (rawBase_ + (int64_t)raw_.size() >= exNextFrame_ + kExN) {
        const cf32* x = &raw_[(size_t)(exNextFrame_ - rawBase_)];
        for (int i = 0; i < kExN; i++) { exRe_[i] = x[i].real() * exWin_[i]; exIm_[i] = x[i].imag() * exWin_[i]; }
        bool cut = false;
        if (exEnable_ && (!exSparse_ || exQuiet_ < kExHold || exQuiet_ % 4 == 0)) {
            exA_ = exRe_; exB_ = exIm_;
            fftSplit(exRe_.data(), exIm_.data(), 11, false);
            double sum = 0;
            for (int i = 0; i < kExN; i++) { exPow_[i] = exRe_[i] * exRe_[i] + exIm_[i] * exIm_[i]; sum += exPow_[i]; }
            // bins far above the mean power (a continuous wave holds a few bins of a flat spectrum): the mean is little raised by the few lines that matter
            const float thr = (float)(14.0 * sum / kExN);
            std::fill(exKill_.begin(), exKill_.end(), 0);
            for (int i = 0; i < kExN; i++)
                if (exPow_[i] > thr) { cut = true; for (int d = -2; d <= 2; d++) exKill_[(i + d + kExN) % kExN] = 1; }
            if (cut) {
                for (int i = 0; i < kExN; i++) if (exKill_[i]) { exRe_[i] = 0; exIm_[i] = 0; excisedBins++; }
                fftSplit(exRe_.data(), exIm_.data(), 11, true);
                const float sc = 1.f / kExN;
                for (int i = 0; i < kExN; i++) { exRe_[i] *= sc; exIm_[i] *= sc; }
            } else { exRe_ = exA_; exIm_ = exB_; }
        }
        exQuiet_ = cut ? 0 : exQuiet_ + 1;
        // overlap-add: output the first half (this frame's first half plus the previous frame's second half)
        const size_t at = buf_.size();
        buf_.resize(at + (size_t)kExHop);
        for (int i = 0; i < kExHop; i++) {
            buf_[at + (size_t)i] = cf32(exTail_[i].real() + exRe_[i] * exWin_[i], exTail_[i].imag() + exIm_[i] * exWin_[i]);
            exTail_[i] = cf32(exRe_[kExHop + i] * exWin_[kExHop + i], exIm_[kExHop + i] * exWin_[kExHop + i]);
        }
        frames++;
        exNextFrame_ += kExHop;
        // forget raw samples that no later frame needs
        const int64_t drop = exNextFrame_ - rawBase_;
        if (drop > 4 * kExN) { raw_.erase(raw_.begin(), raw_.begin() + (long)drop); rawBase_ += drop; }
    }
}

namespace {
// o[k] = (x[k] * w[k]) * c
DECT2_SIMD_BODY void mixBlockBody(const float* x, const float* w, float cr, float ci, size_t n, float* o) {
    for (size_t k = 0; k < n; k++) {
        const float a = x[2 * k] * w[2 * k] - x[2 * k + 1] * w[2 * k + 1];
        const float b = x[2 * k] * w[2 * k + 1] + x[2 * k + 1] * w[2 * k];
        o[2 * k] = a * cr - b * ci;
        o[2 * k + 1] = a * ci + b * cr;
    }
}
DECT2_AVX2_DISPATCH(void, mixBlock, (const float* x, const float* w, float cr, float ci, size_t n, float* o), (x, w, cr, ci, n, o))

// taps are stored twice (for the real and imaginary parts), so the sum over interleaved samples is one plain dot product in eight lanes
// Output m has its centre at input position m * ratio; its taps start (taps/2 - 1) before it. Makes outputs while the filter window lies inside
// the input (hist holds inBase .. inEnd) and there is room; returns how many.
struct Resample { const float* h; const float* hist; int taps, phases; double ratio; int64_t first, inBase, inEnd; size_t room; float* out; };
DECT2_SIMD_BODY size_t resampleBody(const Resample& r) {
    const int n = 2 * r.taps;
    size_t done = 0;
    for (; done < r.room; done++) {
        const double pos = (double)(r.first + (int64_t)done) * r.ratio;
        const int64_t fl = ifloor(pos);
        int q = (int)iround((pos - (double)fl) * r.phases);
        int64_t i0 = fl - (r.taps / 2 - 1);
        if (q == r.phases) { q = 0; i0 += 1; }
        if (i0 + r.taps > r.inEnd) break;
        const float* h = r.h + (size_t)q * (size_t)n;
        const float* s = r.hist + 2 * (i0 - r.inBase);
        Vec8f sum = {}, odd = {}, a, b;      // two sums: one alone waits for its own last addition
        int k = 0;
        for (; k + 16 <= n; k += 16) {
            DECT2_VEC_LOAD(a, h + k); DECT2_VEC_LOAD(b, s + k); sum += a * b;
            DECT2_VEC_LOAD(a, h + k + 8); DECT2_VEC_LOAD(b, s + k + 8); odd += a * b;
        }
        for (; k < n; k += 8) { DECT2_VEC_LOAD(a, h + k); DECT2_VEC_LOAD(b, s + k); sum += a * b; }
        sum += odd;
        float acc[8];
        DECT2_VEC_STORE(acc, sum);
        r.out[2 * done] = acc[0] + acc[2] + acc[4] + acc[6];
        r.out[2 * done + 1] = acc[1] + acc[3] + acc[5] + acc[7];
    }
    return done;
}
DECT2_AVX2_DISPATCH(size_t, resample, (const Resample& r), (r))
} // namespace

void GnssBand::process(const cf32* x, size_t n) {
    if (!valid() && n != 0) DIAG_DEBUG_EVERY(561916, 10.0, "A GNSS band front end received %zu samples before it was set up with a sample rate, so they are dropped.", n);
    if (!valid() || n == 0) return;
    // mix into the tail of hist_
    const size_t old = hist_.size();
    hist_.resize(old + n);
    cf32* m = hist_.data() + old;
    const double w = -2 * M_PI * offset_ / fsIn_;
    if (offset_ == 0.0) {
        std::memcpy(m, x, n * sizeof(cf32));
    } else {
        size_t i = 0;
        while (i < n) {
            const size_t len = std::min<size_t>(kMixBlock, n - i);
            const double ph = mixPhase_ * 2 * M_PI;
            const float cr = (float)std::cos(ph), ci = (float)std::sin(ph);
            mixBlock(reinterpret_cast<const float*>(x + i), reinterpret_cast<const float*>(mix_.data()), cr, ci, len, reinterpret_cast<float*>(m + i));
            mixPhase_ += (w * (double)len) / (2 * M_PI);
            mixPhase_ -= std::floor(mixPhase_);
            i += len;
        }
    }
    inTotal_ += (int64_t)n;
    const int64_t inEnd = inBase_ + (int64_t)hist_.size();
    const size_t had = raw_.size(), room = (size_t)((double)hist_.size() / ratio_) + 2;
    raw_.resize(had + room);
    const size_t made = resample({h_.data(), reinterpret_cast<const float*>(hist_.data()), taps_, kPhases, ratio_, nextOut_, inBase_, inEnd, room, reinterpret_cast<float*>(raw_.data() + had)});
    raw_.resize(had + made);
    nextOut_ += (int64_t)made;
    excise();
    // keep only what the next outputs need
    const int64_t needFrom = (int64_t)std::floor((double)nextOut_ * ratio_) - (taps_ / 2 - 1) - 1;
    if (needFrom > inBase_) {
        const size_t drop = (size_t)std::min<int64_t>(needFrom - inBase_, (int64_t)hist_.size());
        hist_.erase(hist_.begin(), hist_.begin() + (long)drop);
        inBase_ += (int64_t)drop;
    }
}

void GnssBand::skip(size_t n) {
    if (!valid() || n == 0) return;
    mixPhase_ -= offset_ / fsIn_ * (double)n;
    mixPhase_ -= std::floor(mixPhase_);
    inTotal_ += (int64_t)n;
    hist_.clear();
    inBase_ = inTotal_;
    // the first output whose filter window lies wholly in the input still to come (output m starts at input floor(m * ratio) - (taps/2 - 1))
    const int64_t first = (int64_t)std::ceil((double)(inTotal_ + taps_ / 2) / ratio_);
    nextOut_ = std::max(nextOut_, first);
    raw_.clear(); rawBase_ = nextOut_; exNextFrame_ = nextOut_;
    std::fill(exTail_.begin(), exTail_.end(), cf32(0.f, 0.f));
    buf_.clear(); base_ = nextOut_;
}

void GnssBand::trimTo(int64_t idx) {
    const int64_t end = base_ + (int64_t)buf_.size();
    const int64_t floorIdx = end - (int64_t)keep_;
    int64_t cut = std::min(idx, floorIdx);
    if (cut <= base_ + (int64_t)keep_ / 2) return;       // trim in big steps
    cut = std::min(cut, end);
    buf_.erase(buf_.begin(), buf_.begin() + (long)(cut - base_));
    base_ = cut;
}

} // namespace dect2
