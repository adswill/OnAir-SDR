// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// See sd3_goessd.h. Nothing in this downlink corrects errors, so what keeps it usable at a weak signal is: the sync word recurs every
// 480 symbols and is added up over many frames; the word type of a frame is decided together with its neighbours; and each pixel is
// estimated from its symbols and the pixels around it (satweak_soft.h).
#include "dect2/sd3/sd3_goessd.h"
#include <algorithm>
#include <cmath>

namespace dect2::sd3 {

static const uint8_t kSequence[kSdFrameBits / 8] = {
    0xad, 0x43, 0xc4, 0x7e, 0x31, 0x6c, 0x28, 0xae, 0xde, 0x63, 0xd0, 0x93, 0x2f, 0x10, 0xf0, 0x07, 0xc2, 0x0e, 0x8c, 0xdf,
    0x6b, 0x12, 0xe1, 0x83, 0x27, 0x56, 0xe3, 0x92, 0xa3, 0xb3, 0xbb, 0xfd, 0x6e, 0x7b, 0x1a, 0xa7, 0x90, 0xb2, 0x37, 0x5e,
    0xa5, 0x81, 0x36, 0xd2, 0x06, 0xca, 0xcc, 0x7e, 0x73, 0x5c, 0xb4, 0x05, 0xd3, 0x8a, 0x69, 0x87, 0x04, 0x5f, 0x29, 0x22};

static inline uint8_t seqBit(int i) { return (uint8_t)(kSequence[i >> 3] >> (7 - (i & 7)) & 1); }

void sdFrameBits(const uint16_t* words, uint8_t* bits) {
    for (int i = 0; i < kSdFrameBits; i++) {
        const int w = i / 10, b = i % 10;
        const uint8_t data = i < kSdSyncBits ? 0 : (uint8_t)(words[w] >> (9 - b) & 1);
        bits[i] = (uint8_t)(data ^ seqBit(i));
    }
}

constexpr int kLag = 16;                         // frames kept ahead of the one being decided
constexpr int kMaxScan = 5600;                   // a scan longer than this is cut

GoesSdDecoder::GoesSdDecoder() {
    pn_.resize(kSdFrameBits);
    for (int i = 0; i < kSdFrameBits; i++) pn_[(size_t)i] = seqBit(i);
    pat_[0] = 1.f;
    for (int i = 0; i < kSdSyncBits; i++) pat_[i + 1] = seqBit(i) ? -pat_[i] : pat_[i];
    reset();
}

void GoesSdDecoder::reset() {
    st_.clear();
    acc_.assign(kSdFrameBits, 0.f);
    phase_ = -1;
    locked_ = false;
    next_ = 0;
    m2_ = m4_ = 0;
    seen_ = 0;
    info_.clear();
    infoBase_ = decided_ = 0;
    inRun_ = pending_ = quietSeen_ = partial_ = false;
    reverse_ = true;
    frames_ = scans_ = 0;
    resetPicture();
}

void GoesSdDecoder::resetPicture() {
    scan_ = 0;
    vis_.reset();
    visRed_.configure(4, 4);
    for (auto& q : ir_) q.reset();
    for (auto& q : irRed_) q.configure(2, 2);
}

void GoesSdDecoder::push(float x) {
    st_.push(x);
    const int64_t t = st_.end() - 1;
    const float w = std::max(0.0002f, 1.f / (float)std::min<int64_t>(++seen_, 5000));   // a plain average until there is enough
    m2_ += w * (x * x - m2_);
    m4_ += w * (x * x * x * x - m4_);
    if (t - st_.begin() >= kSdSyncBits) {
        const float* s = st_.at(t - kSdSyncBits);
        float c = 0;
        for (int i = 0; i <= kSdSyncBits; i++) c += s[i] * pat_[i];
        float& a = acc_[(size_t)(t % kSdFrameBits)];
        a += (c * c / (m2_ + 1e-20f) - a) / 48.f;
    }
    if (t % kSdFrameBits == kSdFrameBits - 1) search();
}

// once per frame: which of the 480 places the sync word keeps coming at
void GoesSdDecoder::search() {
    int best = 0;
    float sum = 0, sum2 = 0;
    for (int i = 0; i < kSdFrameBits; i++) {
        if (acc_[(size_t)i] > acc_[(size_t)best]) best = i;
        sum += acc_[(size_t)i];
        sum2 += acc_[(size_t)i] * acc_[(size_t)i];
    }
    const float top = acc_[(size_t)best], n = kSdFrameBits - 1;
    const float mean = (sum - top) / n, dev = std::sqrt(std::max(1e-12f, (sum2 - top * top) / n - mean * mean));
    // the frame begins 13 symbols before the sync word ends
    const int phase = (int)((best + kSdFrameBits - (kSdSyncBits - 1)) % kSdFrameBits);
    if (seen_ >= 12 * kSdFrameBits && top > mean + 6.f * dev) {   // a dozen frames before anything is believed
        if (!locked_ || (phase != phase_ && top > acc_[(size_t)((phase_ + kSdSyncBits - 1) % kSdFrameBits)] + 3.f * dev)) {
            flush();
            phase_ = phase;
            locked_ = true;
            next_ = std::max(st_.begin() + 1, st_.end() - 24 * kSdFrameBits);
            next_ += ((phase_ - next_ % kSdFrameBits) % kSdFrameBits + kSdFrameBits) % kSdFrameBits;
        }
    } else if (locked_ && acc_[(size_t)((phase_ + kSdSyncBits - 1) % kSdFrameBits)] < mean + 2.f * dev) {
        flush();
        locked_ = false;
    }
    while (locked_ && st_.end() - next_ >= kSdFrameBits) {
        frame(next_);
        next_ += kSdFrameBits;
    }
    int64_t keep = locked_ ? next_ - kLag * 2 * kSdFrameBits : st_.end() - 32 * kSdFrameBits;
    if ((inRun_ || pending_) && runStart_ - infoBase_ >= 0 && runStart_ - infoBase_ < (int64_t)info_.size()) keep = std::min(keep, info(runStart_).at);
    st_.trim(keep - 8);
}

void GoesSdDecoder::frame(int64_t at) {
    frames_++;
    const float a2 = std::sqrt(std::max(0.f, (3.f * m2_ * m2_ - m4_) * 0.5f));
    const float scale = std::sqrt(std::max(a2, 0.05f * m2_)) / std::max(1e-9f, m2_ - a2);
    Frame f{};
    f.at = at;
    static const int kType[4] = {kSdImager, kSdIdle, kSdFrameEnd, kSdScanEnd};
    for (int k = 0; k < 5; k++) {
        const int bit = 15 + k;
        const float l = satweak::diffBit(st_.at(at + bit), scale, pn_[(size_t)bit] != 0);
        for (int t = 0; t < 4; t++) f.s[t] += (kType[t] >> (4 - k) & 1) ? l : -l;
    }
    f.dir = satweak::diffBit(st_.at(at + 33), scale, pn_[33] != 0);
    info_.push_back(f);
    while (infoBase_ + (int64_t)info_.size() - decided_ > kLag) decide(decided_++);
    // frames no scan needs any more
    while ((int64_t)info_.size() > 2 * kLag && !inRun_ && !pending_ && infoBase_ < decided_ - 2 * kLag) {
        info_.pop_front();
        infoBase_++;
    }
}

// the best frame for a run of picture frames to begin (rising) or end at, near where the smoothed type changed
int64_t GoesSdDecoder::changePoint(int64_t around, bool rising) const {
    const int64_t lo = std::max(infoBase_, around - 12), hi = std::min(infoBase_ + (int64_t)info_.size(), around + 13);
    float acc = 0, best = -1e30f;
    int64_t at = around;
    if (rising) {
        for (int64_t i = hi - 1; i >= lo; i--) {
            const Frame& f = info(i);
            acc += f.s[0] - std::max(f.s[1], std::max(f.s[2], f.s[3]));
            if (acc > best) { best = acc; at = i; }
        }
    } else {
        for (int64_t i = lo; i < hi; i++) {
            const Frame& f = info(i);
            acc += f.s[0] - std::max(f.s[1], std::max(f.s[2], f.s[3]));
            if (acc > best) { best = acc; at = i + 1; }
        }
    }
    return at;
}

void GoesSdDecoder::decide(int64_t i) {
    float s[4] = {};
    for (int64_t j = std::max(infoBase_, i - 5); j <= i + 5 && j < infoBase_ + (int64_t)info_.size(); j++)
        for (int t = 0; t < 4; t++) s[t] += info(j).s[t];
    int type = 0;
    for (int t = 1; t < 4; t++) if (s[t] > s[type]) type = t;
    const Frame& f = info(i);

    if (type == 0) {
        endCount_ = 0;
        if (!inRun_) {
            if (pending_) emit();
            inRun_ = true;
            partial_ = !quietSeen_;
            runStart_ = changePoint(i, true);
        } else if (i - runStart_ >= kMaxScan) {
            inRun_ = false;
            pending_ = true;
            runEnd_ = i;
            dirBest_ = dir_ = 0;
        }
    } else {
        quietSeen_ = true;
        if (inRun_) {
            inRun_ = false;
            runEnd_ = changePoint(i, false);
            pending_ = runEnd_ - runStart_ > kSdLead + 16;
            dirBest_ = dir_ = 0;
        }
        if (type == 2 && ++endCount_ == 12 && scan_ > 10) {
            if (pending_) emit();
            resetPicture();
            if (onNewImage) onNewImage();
        }
    }
    // the scan's direction comes in the end-of-scan frame: the frame that looks most like one is taken
    const float margin = f.s[3] - std::max(f.s[0], std::max(f.s[1], f.s[2]));
    if (pending_ && margin > dirBest_) { dirBest_ = margin; dir_ = f.dir; }
    if (pending_ && i - runEnd_ > 200) emit();
}

void GoesSdDecoder::flush() {
    if (inRun_) {
        inRun_ = false;
        runEnd_ = infoBase_ + (int64_t)info_.size();
        pending_ = runEnd_ - runStart_ > kSdLead + 16;
        dirBest_ = dir_ = 0;
    }
    if (pending_) emit();
    info_.clear();
    infoBase_ = decided_ = 0;
    quietSeen_ = false;
}

void GoesSdDecoder::emit() {
    pending_ = false;
    // scans go east and west by turns; the end-of-scan frame says which this one was, and a doubtful one is outweighed by the turn
    reverse_ = dir_ + (reverse_ ? -3.f : 3.f) > 0;
    if (partial_) return;
    const int64_t first = std::max(infoBase_, runStart_ + kSdLead), last = std::min(infoBase_ + (int64_t)info_.size(), runEnd_ + kSdLead);
    if (last <= first) return;
    const float a2 = std::sqrt(std::max(0.f, (3.f * m2_ * m2_ - m4_) * 0.5f));
    const float scale = std::sqrt(std::max(a2, 0.05f * m2_)) / std::max(1e-9f, m2_ - a2);

    satweak::SoftRow vis[8], ir[4][2];
    for (auto& r : vis) satweak::initRow(r, kSdVisWidth, 6);
    for (auto& c : ir) for (auto& r : c) satweak::initRow(r, kSdIrWidth, 8);
    int lo = kSdIrWidth, hi = 0;
    for (int64_t j = first; j < last; j++) {
        const int64_t at = info(j).at;
        if (at - 1 < st_.begin() || at + kSdFrameBits > st_.end()) continue;
        const int i = (int)(j - (runStart_ + kSdLead));
        const int x = reverse_ ? kSdLastIr - i : i;
        if (x < 0 || x >= kSdIrWidth) continue;
        lo = std::min(lo, x);
        hi = std::max(hi, x + 1);
        const float* sym = st_.at(at);
        for (int b = 0; b < 4; b++) {
            const int px = x * 4 + (reverse_ ? 3 - b : b);
            for (int l = 0; l < 8; l++) {
                const int bit = (b * 12 + 9 - l) * 10;
                satweak::setPixel(vis[l], px, sym + bit, pn_.data() + bit, scale);
            }
            for (int l = 0; l < 2; l++) {
                const int bit = (b * 12 + 11 - l) * 10;
                satweak::setPixel(ir[b][l], x, sym + bit, pn_.data() + bit, scale, true);
            }
        }
    }
    if (hi <= lo) return;
    if (onScan && info(first).at >= st_.begin() + 1) {
        uint8_t head[16] = {};
        const float* sym = st_.at(info(first).at);
        for (int i = 0; i < 128; i++)
            if (((sym[i] < 0) != (sym[i - 1] < 0)) != (pn_[(size_t)i] != 0)) head[i >> 3] |= (uint8_t)(0x80 >> (i & 7));
        onScan(head, 16);
    }

    std::vector<uint8_t> small;
    auto out = [&](int channel, satweak::Reducer& red, std::vector<satweak::SoftPlane::Out>&& rows, int pixelsPerIr) {
        for (auto& o : rows) {
            std::fill(o.pix.begin(), o.pix.begin() + lo * pixelsPerIr, (uint8_t)0);   // where the scan did not go
            std::fill(o.pix.begin() + hi * pixelsPerIr, o.pix.end(), (uint8_t)0);
            const int row = red.push(o.y, o.pix, small);
            if (onLine) onLine(channel, row, small.data());
        }
    };
    for (int l = 0; l < 8; l++) out(0, visRed_, vis_.push(scan_ * 8 + l, std::move(vis[l])), 4);
    for (int c = 0; c < 4; c++)
        for (int l = 0; l < 2; l++) out(c + 1, irRed_[c], ir_[c].push(scan_ * 2 + l, std::move(ir[c][l])), 1);
    scan_++;
    scans_++;
}

} // namespace dect2::sd3
