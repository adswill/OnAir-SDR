// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KAAL-M continuous OFDM receiver front end: turns an endless audio stream into demodulated frames.
//
// Search gate: while unlocked, every new sample feeds an incremental cyclic prefix correlation (the analytic signal made once per block, a running lag-N product
// and per-phase sums over the last frame; a few operations per sample). The full search below only runs when that correlation shows a peak well above
// its own median, so a receiver that has nothing to find costs a few percent of what the windowed search cost.
// Search: the cyclic prefix correlation and the preamble (OfdmReceiver::acquire) on a sliding window of one frame plus three symbols, every F/12 samples; the lock needs only the preamble and a few symbols after it.
// Tracking: each frame start is predicted from the last one plus a sample clock drift estimate; the pilot phase slope of every frame
// corrects the timing, the pilot phase rotation corrects the carrier offset (AFC). Frames with a bad estimated SNR are counted;
// after `maxBad` in a row (a fade longer than the tracker coasts through) the receiver searches again. Carrier offsets up to
// +-cfg.maxCfoHz are acquired; the tracker follows drift beyond that.
#pragma once
#include "dect2/kaalm/ofdm.h"
#include <cstdint>
#include <deque>
#include <memory>
#include <vector>

namespace dect2::kaalm {

struct OfdmStreamFrame {
    uint64_t startSample = 0;          // absolute index of the frame's first sample in the fed stream
    double cfoHz = 0;                  // carrier offset used for this frame
    bool good = false;                 // estimated SNR above the lock threshold
    OfdmFrame frame;                   // soft bits etc. (all zero when not good)
    std::shared_ptr<const std::vector<cf>> z;   // analytic window the frame was cut from (for the aided second pass)
    int zStart = 0;                    // frame start inside z
};

struct OfdmStreamStatus {
    bool locked = false;
    double cfoHz = 0;
    float snrDb = 0;                   // last frame
    double driftPpm = 0;               // estimated sample clock offset (positive: the transmitter clock runs slow)
    uint64_t frames = 0, searches = 0, relocks = 0, badFrames = 0;
    uint64_t gateSkips = 0;            // search steps the cheap cyclic prefix gate rejected (no analytic signal, no acquire)
    float gateRatio = 0;               // last gate statistic: strongest cyclic prefix correlation peak over the median of all timing phases
};

class OfdmStream {
public:
    explicit OfdmStream(const OfdmConfig& c);
    const OfdmReceiver& receiver() const { return rx_; }
    const OfdmLayout& layout() const { return rx_.layout(); }
    void reset();
    // The radio's centre moved by deltaHz (the stream goes on): the signal moved by -deltaHz in the band. hard: forget the lock and the buffered samples (a new
    // station); otherwise keep the lock and move the carrier offset with it.
    void retuned(double deltaHz, bool hard);
    void feed(const float* x, size_t n);
    // The analytic signal itself (the band at the OFDM's own centre frequency, as analyticSignal() of the real signal would give): a stream takes one kind of input
    // for its whole life.
    void feedComplex(const cf* z, size_t n);
    bool pop(OfdmStreamFrame& out);                // next demodulated frame, in order
    // The aided second pass on a popped frame.
    OfdmFrame refine(const OfdmStreamFrame& f, const OfdmAid& aid) const;
    const OfdmStreamStatus& status() const { return st_; }
    float minSnrDb = -4.f;                         // a frame below this counts as bad
    int maxBad = 3;                                // consecutive bad frames before a new search
private:
    void process();
    size_t bufSize() const;
    std::vector<cf> analyticAt(size_t off, size_t n) const;   // the analytic signal of n samples of the history from off
    void trim(size_t keep);
    void analyticAdvance();                        // extend z_ over the new samples of buf_
    void gateReset();
    void gateAdvance();                            // feed the gate every sample of buf_ it has not seen
    bool gatePass();                               // does the correlation show a peak worth a full acquire?
    OfdmReceiver rx_;
    std::vector<float> buf_;                       // history (real input)
    std::vector<cf> cbuf_;                         // history (complex input, already analytic)
    bool cplx_ = false;
    uint64_t base_ = 0;                            // absolute index of buf_[0]
    bool locked_ = false, tentative_ = false;      // tentative: found in a partial window, not yet confirmed by a good frame
    double nextStart_ = 0;                         // absolute, fractional
    double cfo_ = 0, drift_ = 0;                   // drift in samples per frame
    int bad_ = 0;
    size_t searchedAt_ = 0;                        // buffer length when the last search failed
    OfdmStreamStatus st_;
    std::deque<OfdmStreamFrame> out_;
    // analytic signal of buf_ (absolute index of z_[0] is base_) and the gate state
    bool zStale_ = true, gateStale_ = true;
    std::vector<cf> z_;
    uint64_t zPos_ = 0;                            // next sample that has no analytic value yet
    uint64_t gateNext_ = 0, gateFirst_ = 0;        // next sample whose lag-N product is not in the sums yet; first sample of this run of sums
    int gateN_ = 0, gateCp_ = 0, gateP_ = 0;
    size_t gateR_ = 0;                             // length of the rolling window in samples (whole symbol periods)
    std::vector<cf> gateRing_;                     // last cp lag-N products
    std::vector<float> gateRingE_;
    std::vector<cf> gateV_;                        // cp-window sums per start sample, over the rolling window
    std::vector<float> gateVE_;
    std::vector<std::complex<double>> gateS_;      // per timing phase sums of gateV_
    std::vector<double> gateE_;
    std::complex<double> gateAcc_ = 0;
    double gateAccE_ = 0;

};

}  // namespace dect2::kaalm
