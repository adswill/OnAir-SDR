// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KAAL-M continuous OFDM receiver front end: turns an endless audio stream into demodulated frames.
//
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
    bool pop(OfdmStreamFrame& out);                // next demodulated frame, in order
    // The aided second pass on a popped frame.
    OfdmFrame refine(const OfdmStreamFrame& f, const OfdmAid& aid) const;
    const OfdmStreamStatus& status() const { return st_; }
    float minSnrDb = -4.f;                         // a frame below this counts as bad
    int maxBad = 3;                                // consecutive bad frames before a new search
private:
    void process();
    void trim(size_t keep);
    OfdmReceiver rx_;
    std::vector<float> buf_;                       // history
    uint64_t base_ = 0;                            // absolute index of buf_[0]
    bool locked_ = false, tentative_ = false;      // tentative: found in a partial window, not yet confirmed by a good frame
    double nextStart_ = 0;                         // absolute, fractional
    double cfo_ = 0, drift_ = 0;                   // drift in samples per frame
    int bad_ = 0;
    size_t searchedAt_ = 0;                        // buffer length when the last search failed
    OfdmStreamStatus st_;
    std::deque<OfdmStreamFrame> out_;
};

}  // namespace dect2::kaalm
