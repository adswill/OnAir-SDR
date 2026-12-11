// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// GOES-N series imager sensor data ("SD", 1676 MHz, BPSK 2.621 Msym/s, NRZ-M), the raw instrument stream that EWS-G2 (the former
// GOES-15) still sends. Frames of 480 bits, 48 words of 10 bits, all XORed with one fixed sequence; the first 14 bits of the data are
// zero, so the first 14 bits of the sequence are the sync word.
//
// The frame layout, the sequence, the word types and the picture geometry are taken from SatDump's plugin goes_support (goes/sd).
// Copyright (c) Aang23 and contributors, GPL-3.0. Written for OnAir; see THIRD_PARTY.md.
#pragma once
#include "dect2/satweak/satweak_soft.h"
#include <cstdint>
#include <deque>
#include <functional>
#include <vector>

namespace dect2::sd3 {

constexpr int kSdFrameBits = 480, kSdWords = 48, kSdSyncBits = 14;
constexpr int kSdVisWidth = 21072, kSdIrWidth = kSdVisWidth / 4;
constexpr int kSdLastIr = 5205;                 // where a westward scan begins, in infrared pixels
constexpr int kSdLead = 5;                      // data frames before the first picture pixel
enum SdType { kSdIdle = 0, kSdFrameEnd = 16, kSdScanEnd = 21, kSdImager = 26 };

// the 480 bits of a frame before the differential code: the words scrambled with the sequence (word 0 and the top of word 1 are zero)
void sdFrameBits(const uint16_t* words, uint8_t* bits);

class GoesSdDecoder {
public:
    GoesSdDecoder();
    // channel 0: visible, reduced 4 x 4 (kSdIrWidth pixels); 1 .. 4: infrared, reduced 2 x 2 (kSdIrWidth / 2)
    std::function<void(int channel, int row, const uint8_t* px)> onLine;
    std::function<void()> onNewImage;
    std::function<void(const uint8_t* frame, int bytes)> onScan;   // the first bytes of a frame of the finished scan, for the log
    void reset();
    void resetPicture();
    void push(float soft);                       // one BPSK symbol after carrier and timing
    void flush();                                // finish the scan in hand
    bool locked() const { return locked_; }
    uint64_t frames() const { return frames_; }
    uint64_t scans() const { return scans_; }

private:
    struct Frame { int64_t at; float s[4]; float dir; };
    void search();
    void frame(int64_t at);
    void decide(int64_t i);
    int64_t changePoint(int64_t around, bool rising) const;
    void emit();
    const Frame& info(int64_t i) const { return info_[(size_t)(i - infoBase_)]; }

    satweak::SoftStream st_;
    std::vector<uint8_t> pn_;                    // the sequence, one bit each
    float pat_[kSdSyncBits + 1] = {};
    std::vector<float> acc_;
    int phase_ = -1;
    bool locked_ = false;
    int64_t next_ = 0;
    float m2_ = 0, m4_ = 0;                      // of the symbols: their amplitude and noise
    int64_t seen_ = 0;                           // symbols since the reset

    std::deque<Frame> info_;
    int64_t infoBase_ = 0, decided_ = 0;
    bool inRun_ = false, pending_ = false, reverse_ = true;
    bool quietSeen_ = false, partial_ = false;     // a run already going when the lock came: where it began is unknown
    int64_t runStart_ = 0, runEnd_ = 0;
    float dirBest_ = 0, dir_ = 0;
    int endCount_ = 0;
    uint64_t frames_ = 0, scans_ = 0;
    int scan_ = 0;

    satweak::SoftPlane vis_, ir_[4];
    satweak::Reducer visRed_, irRed_[4];
};

} // namespace dect2::sd3
