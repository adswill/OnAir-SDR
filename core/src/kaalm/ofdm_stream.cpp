// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/kaalm/ofdm_stream.h"
#include "dect2/kaalm/rxprof.h"
#include <algorithm>
#include <cmath>

namespace dect2::kaalm {

OfdmStream::OfdmStream(const OfdmConfig& c) : rx_(c) {}

void OfdmStream::reset() {
    buf_.clear(); base_ = 0; locked_ = false; nextStart_ = 0; cfo_ = 0; drift_ = 0; bad_ = 0; searchedAt_ = 0; tentative_ = false; out_.clear();
    st_ = OfdmStreamStatus();
}

void OfdmStream::retuned(double deltaHz, bool hard) {
    if (hard) { reset(); return; }
    cfo_ -= deltaHz;
    st_.cfoHz = cfo_;
}

void OfdmStream::feed(const float* x, size_t n) {
    buf_.insert(buf_.end(), x, x + n);
    process();
}

bool OfdmStream::pop(OfdmStreamFrame& o) {
    if (out_.empty()) return false;
    o = std::move(out_.front());
    out_.pop_front();
    return true;
}

OfdmFrame OfdmStream::refine(const OfdmStreamFrame& f, const OfdmAid& aid) const {
    return rx_.demodulateFrameAided(*f.z, f.zStart, f.cfoHz, aid);
}

void OfdmStream::trim(size_t keep) {
    if (buf_.size() <= keep) return;
    const size_t cut = buf_.size() - keep;
    buf_.erase(buf_.begin(), buf_.begin() + (long)cut);
    base_ += cut;
    searchedAt_ = searchedAt_ > cut ? searchedAt_ - cut : 0;
}

void OfdmStream::process() {
    const OfdmLayout& L = rx_.layout();
    const int F = L.frameSamples(), P = L.symbolLen();
    const long long margin = 2LL * P;   // context around a frame for the analytic signal edges and the timing slack
    for (;;) {
        if (!locked_) {
            // Sliding search: every F/12 samples try the newest frame's worth of data (the preamble and a few symbols after it are enough, the rest of
            // the frame may still be arriving), so the lock comes as soon as the first preamble has passed instead of after a 2.5 frame window.
            const size_t win = (size_t)(F + 3 * P), step = (size_t)std::max(2 * P, F / 12);
            if (buf_.size() < (size_t)(4 * P) || buf_.size() < searchedAt_ + step) break;
            trim(win);
            rxprof::RxStage stSync(rxprof::Sync);
            const std::vector<cf> z = analyticSignal(buf_.data(), buf_.size());
            st_.searches++;
            const OfdmAcq a = rx_.acquire(z);
            if (!a.found) { searchedAt_ = buf_.size(); break; }
            locked_ = true;
            tentative_ = true;
            nextStart_ = (double)(base_ + (uint64_t)a.frameStart);
            cfo_ = a.cfoHz;
            drift_ = 0;
            bad_ = 0;
            st_.relocks++;
        }
        const long long start = (long long)std::llround(nextStart_);
        const long long hi = start + F + margin;
        if ((long long)(base_ + buf_.size()) < hi) break;           // wait for the whole frame plus the tail
        const long long wlo = std::max<long long>(start - margin, (long long)base_);
        rxprof::RxStage stDemod(rxprof::Demod);
        auto zp = std::make_shared<const std::vector<cf>>(analyticSignal(buf_.data() + (wlo - (long long)base_), (size_t)(hi - wlo)));
        OfdmStreamFrame of;
        of.startSample = (uint64_t)start;
        of.cfoHz = cfo_;
        of.zStart = (int)(start - wlo);
        of.z = zp;
        of.frame = rx_.demodulateFrame(*zp, of.zStart, cfo_);
        const OfdmFrame& fr = of.frame;
        st_.frames++;
        st_.snrDb = fr.snrDb;
        of.good = std::isfinite(fr.snrDb) && fr.snrDb > minSnrDb;
        if (of.good) {
            // AFC and timing: the pilots saw a residual offset and a start error; the drift estimate integrates the timing error
            cfo_ += 0.7 * fr.residualCfoHz;
            const double terr = std::max(-24.0, std::min(24.0, fr.timingSamples));
            nextStart_ += F + 0.8 * terr + drift_;
            drift_ += 0.25 * terr;
            drift_ = std::max(-0.01 * F, std::min(0.01 * F, drift_));
            bad_ = 0;
        } else {
            nextStart_ += F + drift_;
            std::fill(of.frame.llr.begin(), of.frame.llr.end(), 0.f);   // an unlocked frame carries no information
            if (++bad_ >= maxBad || tentative_) { locked_ = false; searchedAt_ = tentative_ ? buf_.size() : 0; }   // a lock found in a partial window is dropped at once when its first frame fails
            st_.badFrames++;
        }
        tentative_ = false;
        st_.locked = locked_;
        st_.cfoHz = cfo_;
        st_.driftPpm = drift_ / (double)F * 1e6;
        out_.push_back(std::move(of));
        if (locked_) {
            const long long keepFrom = (long long)std::llround(nextStart_) - margin;
            if (keepFrom > (long long)base_) trim(buf_.size() - (size_t)std::min<long long>(keepFrom - (long long)base_, (long long)buf_.size()));
        }
    }
    if (!locked_) trim((size_t)(F + 3 * P) + (size_t)std::max(2 * P, F / 12));
}

}  // namespace dect2::kaalm
