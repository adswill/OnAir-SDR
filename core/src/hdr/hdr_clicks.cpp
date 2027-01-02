// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/hdr/hdr_clicks.h"
#include "dect2/common/mathconst.h"
#include <algorithm>
#include <cmath>

namespace dect2 { namespace hdr {

namespace {
constexpr float kEdgeLevel = 2.5f;     // times the mean magnitude: two equally strong stations beating reach 1.6, three 1.9
constexpr float kSlow = 1.f / 4096;    // the averages: 5.5 ms
constexpr float kTooMany = 0.12f;      // more than this is not clicks but another kind of signal: it stays as it is
constexpr float kTooOften = 0.004f;    // 3000 a second: the peaks of many stations in step, not clicks
constexpr int kEdge = 2;               // a click's own edges, below the limit
constexpr int kNear = 4;               // two hits closer than this are one click
constexpr int kEnds = 4;               // samples on each side that give the level and the frequency there
constexpr int kLongest = ClickRemover::kDelay - 2 * (kEnds + kEdge + kNear);
}

void ClickRemover::reset() {
    buf_.assign((size_t)kDelay, cf32(0, 0));
    hit_.assign((size_t)kDelay, 0);
    mean_ = share_ = often_ = 0;
    since_ = 0;
}

// The samples from .. to - 1: the level goes straight and the phase as a cubic that keeps the frequency on both sides
void ClickRemover::bridge(size_t from, size_t to) {
    if (from < (size_t)kEnds || to + (size_t)kEnds > buf_.size()) return;
    cf32 fa(0, 0), fb(0, 0);
    float la = 0, lb = 0;
    for (int i = 0; i < kEnds; i++) {
        la += math::mag(buf_[from - 1 - (size_t)i]) / kEnds;
        lb += math::mag(buf_[to + (size_t)i]) / kEnds;
        if (i + 1 < kEnds) {
            fa += buf_[from - 1 - (size_t)i] * std::conj(buf_[from - 2 - (size_t)i]);
            fb += buf_[to + 1 + (size_t)i] * std::conj(buf_[to + (size_t)i]);
        }
    }
    const float n = (float)(to - from + 1);
    const float wa = std::arg(fa) * n, wb = std::arg(fb) * n;      // turns over the whole gap at the frequency of each side
    const float p0 = std::arg(buf_[from - 1]);
    const float turn = 0.5f * (wa + wb) + std::remainder(std::arg(buf_[to]) - p0 - 0.5f * (wa + wb), 6.28318531f);
    for (size_t i = from; i < to; i++) {
        const float t = (float)(i - from + 1) / n, t2 = t * t, t3 = t2 * t;
        const float phase = p0 + (t3 - 2 * t2 + t) * wa + (3 * t2 - 2 * t3) * turn + (t3 - t2) * wb;
        buf_[i] = std::polar(la + (lb - la) * t, phase);
    }
    clicks_++;
}

void ClickRemover::process(std::vector<cf32>& x) {
    const size_t had = buf_.size(), n = x.size();
    buf_.insert(buf_.end(), x.begin(), x.end());
    hit_.resize(buf_.size(), 0);
    for (size_t i = had; i < buf_.size(); i++) {
        const float m = math::mag(buf_[i]);
        if (mean_ <= 0) mean_ = m;
        const bool out = m > limit_ * mean_;
        const bool fresh = since_ > kNear;
        hit_[i] = out ? 2 : m > kEdgeLevel * mean_ ? 1 : 0;
        share_ += ((out ? 1.f : 0.f) - share_) * kSlow;
        since_ = out ? 0 : std::min(since_ + 1, 1 << 20);
        often_ += ((out && fresh ? 1.f : 0.f) - often_) * kSlow;
        // a level that stays up is a new level
        if (!out || share_ > kTooMany) mean_ += (m - mean_) * kSlow;
    }
    // every click that has ended, and began after what was handed out
    if (share_ < kTooMany && often_ < kTooOften) {
        for (size_t i = (size_t)kEnds; i < buf_.size(); i++) {
            if (!hit_[i]) continue;
            size_t last = i;
            bool click = hit_[i] == 2;
            for (size_t k = i + 1; k < buf_.size() && k <= last + (size_t)kNear; k++) if (hit_[k]) { last = k; click |= hit_[k] == 2; }
            const size_t to = last + 1 + (size_t)kEdge;
            if (to + (size_t)kEnds + (size_t)kNear > buf_.size()) break;       // it may go on in the next piece
            if (click && to - i <= (size_t)kLongest) bridge(std::max(i - (size_t)kEdge, (size_t)kEnds), to);
            std::fill(hit_.begin() + (std::ptrdiff_t)i, hit_.begin() + (std::ptrdiff_t)to, (uint8_t)0);
            i = to - 1;
        }
    }
    std::copy(buf_.begin(), buf_.begin() + (std::ptrdiff_t)n, x.begin());
    buf_.erase(buf_.begin(), buf_.begin() + (std::ptrdiff_t)n);
    hit_.erase(hit_.begin(), hit_.begin() + (std::ptrdiff_t)n);
}

}}
