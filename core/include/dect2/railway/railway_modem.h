// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KLW / TDCS demodulators: FFSK audio (1200 bit/s, 1200 Hz = 1, 1800 Hz = 0) on narrowband FM.
#pragma once
#include "railway_proto.h"
#include "dect2/common/ring.h"
#include "dect2/dsp/exact_resampler.h"
#include "dect2/dsp/fm_front.h"
#include <array>

namespace dect2::railway {

constexpr double kAudioRate = 48000.0;
constexpr double kBaud = 1200.0;

// FM-demodulated audio at 48 kHz -> frames. Any chunk size; the state carries over.
class AudioDecoder {
public:
    void feed(const float* audio, size_t n, std::vector<Message>& out);
    uint64_t syncWords() const { return finder_.syncWords; }
    uint64_t failures() const { return finder_.crcFailures; }
private:
    static constexpr int kSps = 40;            // samples per bit
    FrameFinder finder_;
    double hpIn_ = 0, hpOut_ = 0;              // high pass: a carrier offset leaves DC in the discriminator
    std::array<float, kSps> re_{}, im_{};      // audio mixed down from 1500 Hz, one bit long
    std::array<float, kSps> pastRe_{}, pastIm_{};   // filtered values one bit ago
    uint64_t count_ = 0;
    double clock_ = 0;                         // bit clock, in bits; a bit is sampled when it passes 1
    bool last_ = false;
};

// IQ at the radio rate -> frames. A wide channel filter and a bank of narrow ones (3 kHz apart) decode side by side.
class IqDemod {
public:
    bool configure(double inputRate);
    void setOffset(double hz) { offset_ = hz; }
    void reset();
    // Appends the frames of these samples, one per burst, with timeSec in stream time.
    void feed(const cf32* x, size_t n, std::vector<Message>& out);
    double timeSec() const { return rate_ > 0 ? double(samples_) / rate_ : 0; }
    double levelDb() const;
    double cfoHz() const { return cfo_; }
    uint64_t syncWords() const { return syncs_; }
    uint64_t failures() const { return failures_; }
private:
    struct Path {
        int shift = 0;                         // channel centre in steps of 3 kHz
        double width = 0;                      // low pass corner, Hz
        std::array<FmBiquad, 2> re, im;
        cf32 prev{0, 0};
        double mean = 0;                       // discriminator mean, Hz
        uint64_t seenSyncs = 0, seenFailures = 0;
        AudioDecoder decoder;
        std::vector<float> audio;
    };
    struct Seen { std::vector<uint8_t> raw; double timeSec = 0; };
    void block(const cf32* x, size_t n, std::vector<Message>& out);
    double rate_ = 0, offset_ = 0, phase_ = 0, power_ = 0, cfo_ = 0;
    uint64_t samples_ = 0, work_ = 0, syncs_ = 0, failures_ = 0;
    ExactResampler resampler_;
    std::vector<cf32> mixed_, down_;
    std::vector<Path> paths_;
    std::vector<Seen> seen_;
};

} // namespace dect2::railway
