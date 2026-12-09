// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/kaalm/ofdm_stream.h"
#include "dect2/kaalm/rxprof.h"
#include <algorithm>
#include <cmath>

namespace dect2::kaalm {

namespace {
constexpr float kGateRatio = 4.5f;
constexpr size_t kBlock = 8192;   // analytic signal block (overlap-save): the middle half of every block is kept, the quarter at each end is context
}  // namespace

OfdmStream::OfdmStream(const OfdmConfig& c) : rx_(c) {
    const OfdmLayout& L = rx_.layout();
    gateN_ = c.fftSize; gateCp_ = c.cpLen; gateP_ = L.symbolLen();
    const long win = (long)L.frameSamples() + 3L * gateP_;
    const long m0 = std::max(2L, (win - gateN_ - gateCp_) / gateP_);
    gateR_ = (size_t)(m0 * gateP_);
}

// The analytic signal of buf_ is produced once, block by block (a block overlaps the previous one by half; only its middle half is kept, so the wrap around
// of the FFT stays out of the kept samples). The search then reads these samples instead of transforming the whole window again at every step.
void OfdmStream::analyticAdvance() {
    if (zStale_) { z_.clear(); zPos_ = base_; zStale_ = false; gateStale_ = true; }
    const uint64_t end = base_ + buf_.size();
    const size_t M = kBlock / 4;
    for (;;) {
        const bool first = zPos_ == base_;
        const uint64_t bs = first ? base_ : zPos_ - M;
        if (bs + kBlock > end) break;
        const std::vector<cf> a = analyticSignal(buf_.data() + (bs - base_), kBlock);
        const size_t from = (size_t)(zPos_ - bs), to = kBlock - M;
        z_.insert(z_.end(), a.begin() + (long)from, a.begin() + (long)to);
        zPos_ += to - from;
    }
}

void OfdmStream::gateReset() {
    gateRing_.assign((size_t)gateCp_, cf(0, 0));
    gateRingE_.assign((size_t)gateCp_, 0.f);
    gateV_.assign(gateR_, cf(0, 0));
    gateVE_.assign(gateR_, 0.f);
    gateS_.assign((size_t)gateP_, std::complex<double>(0, 0));
    gateE_.assign((size_t)gateP_, 0.0);
    gateAcc_ = 0; gateAccE_ = 0;
    gateNext_ = base_;
    gateFirst_ = base_;
    gateStale_ = false;
}

// The cyclic prefix correlation, incrementally: r(i) = z(i) conj(z(i + N)); the sum of r over the cp samples from d is the window value v(d); the per timing phase
// sums S(d mod P) of v over the last whole number of symbol periods are what OfdmReceiver::acquire searches for its timing peak.
void OfdmStream::gateAdvance() {
    analyticAdvance();
    if (gateStale_) gateReset();
    const size_t N = (size_t)gateN_, cp = (size_t)gateCp_, P = (size_t)gateP_;
    while (gateNext_ + N < zPos_) {   // r(i) needs z(i + N)
        const uint64_t i = gateNext_++;
        const cf a = z_[(size_t)(i - base_)], b = z_[(size_t)(i + N - base_)];
        const cf r = a * std::conj(b);
        const float re = 0.5f * (std::norm(a) + std::norm(b));
        const size_t rs = (size_t)(i % cp);
        gateAcc_ += std::complex<double>(r) - std::complex<double>(gateRing_[rs]);
        gateAccE_ += (double)re - (double)gateRingE_[rs];
        gateRing_[rs] = r; gateRingE_[rs] = re;
        if (i + 1 >= gateFirst_ + cp) {   // a full window of cp products: v for the start d = i - cp + 1
            const uint64_t d = i + 1 - cp;
            const size_t slot = (size_t)(d % gateR_), ph = (size_t)(d % P);
            const cf v((float)gateAcc_.real(), (float)gateAcc_.imag());
            const float ve = (float)gateAccE_;
            gateS_[ph] += std::complex<double>(v) - std::complex<double>(gateV_[slot]);
            gateE_[ph] += (double)ve - (double)gateVE_[slot];
            gateV_[slot] = v; gateVE_[slot] = ve;
        }
    }
}

bool OfdmStream::gatePass() {
    const size_t P = (size_t)gateP_;
    std::vector<float> m(P);
    float best = 0;
    for (size_t i = 0; i < P; i++) {
        m[i] = (float)(std::abs(gateS_[i]) / (gateE_[i] + 1e-20));
        best = std::max(best, m[i]);
    }
    std::nth_element(m.begin(), m.begin() + (long)(P / 2), m.end());
    const float med = m[P / 2];
    st_.gateRatio = med > 1e-9f ? best / med : 0.f;
    return st_.gateRatio >= kGateRatio;
}

void OfdmStream::reset() {
    buf_.clear(); base_ = 0; zStale_ = true; gateStale_ = true; locked_ = false; nextStart_ = 0; cfo_ = 0; drift_ = 0; bad_ = 0; searchedAt_ = 0; tentative_ = false; out_.clear();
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
    if (!zStale_) keep = std::max(keep, kBlock + (size_t)gateN_ + 2 * (size_t)gateP_);   // the search still needs the samples the block analytic signal and the lag-N sums lag behind by
    if (buf_.size() <= keep) return;
    const size_t cut = buf_.size() - keep;
    buf_.erase(buf_.begin(), buf_.begin() + (long)cut);
    base_ += cut;
    if (!zStale_) {
        if (base_ >= zPos_) { z_.clear(); zPos_ = base_; gateStale_ = true; }
        else z_.erase(z_.begin(), z_.begin() + (long)std::min<size_t>(cut, z_.size()));
    }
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
            rxprof::RxStage stSync(rxprof::Sync);
            gateAdvance();
            if (buf_.size() < (size_t)(4 * P) || buf_.size() < searchedAt_ + step) break;
            trim(win);
            if (!gatePass()) { st_.gateSkips++; searchedAt_ = buf_.size(); break; }
            st_.searches++;
            const OfdmAcq a = rx_.acquire(z_);
            if (!a.found) { searchedAt_ = buf_.size(); break; }
            locked_ = true;
            zStale_ = true;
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
