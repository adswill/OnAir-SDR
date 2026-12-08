// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// e-CzasPL frame reader: finds the 96-bit frames in the demodulator's output and decodes them.
// Input is a stream of 500 values a second (ten a bit at 50 bit/s), in units of the keying: see Detector.
#pragma once
#include "eczas_proto.h"
#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <vector>

namespace dect2::eczas {

constexpr double kSymbolRateHz = 500.0;
constexpr int kSamplesPerBit = 10;
constexpr int kFrameBits = kFrameBytes * 8;

enum class Detector {
    Step,    // the phase change over the last bit period: +1 for a step from keying state 0 to 1, -1 for the reverse, 0 for no change
    State    // the keying state itself: +1 for state 1, -1 for state 0
};

struct EczasRxPacket {
    TimePacket time;
    uint8_t frame[kFrameBytes]{};
    double bit0Sample = 0;    // where bit 0 was sampled: index (from reset) of the input value, with a fraction
    float syncQuality = 0;    // amplitude of the sync pattern over its scatter: about 1 at the limit, larger = cleaner
};

// Counts since reset()
struct EczasRxStats {
    uint64_t syncs = 0;       // places that looked like the sync pattern
    uint64_t frames = 0;      // of those, frames read (every sync bit right)
    uint64_t crcOk = 0;       // time packets whose check byte passed
    uint64_t crcBad = 0;      // time packets whose check byte failed
    uint64_t otherType = 0;   // frames that are not the time packet (other slots of the minute frame)
    uint64_t falseSync = 0;   // looked like the sync pattern but a sync bit was wrong
};

class EczasFrameReader {
public:
    explicit EczasFrameReader(Detector d) : det_(d) {}
    void reset();
    void feed(float value);          // does not allocate unless a frame is found
    bool pop(EczasRxPacket& out);    // every frame read, oldest first: time.status is CrcOk, BadCrc or WrongType
    const EczasRxStats& stats() const { return stats_; }

private:
    static constexpr int kRing = 1024;                  // longer than a frame (960 values)
    struct Candidate {
        EczasRxPacket pkt;
        int rank = -1;       // -1 none, 0 sync bits wrong, 1 frame read, 2 time packet with a good check byte
        int64_t since = 0;   // the input index at which the first candidate of this group appeared
    };
    float at(int64_t index) const { return ring_[(size_t)(index & (kRing - 1))]; }
    float syncAmplitude(int64_t lastBit, float& offset) const;
    void consider(int64_t lastBit, float amplitude, float offset, double fraction);
    void finishGroup();

    Detector det_;
    std::array<float, kRing> ring_{};
    int64_t count_ = 0;
    float amp1_ = 0, amp2_ = 0, off1_ = 0;
    Candidate best_;
    std::deque<EczasRxPacket> queue_;
    EczasRxStats stats_;
};

// Decodes a whole recording of a receiver's audio (real samples, the carrier a tone near toneHz) in one pass. Unlike the streaming receiver it
// may look ahead: the carrier frequency comes from the whole file and the phase reference is centred on the sample it judges. Returns every frame
// read, oldest first; bit0Sample / kSymbolRateHz is the time of bit 0 in seconds from the start of the recording.
std::vector<EczasRxPacket> decodeRecording(const float* audio, size_t n, double rateHz, double toneHz = 1000);

} // namespace dect2::eczas
