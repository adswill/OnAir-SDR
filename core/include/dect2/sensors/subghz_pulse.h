// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Demodulators and package detectors: interleaved unsigned 8-bit I,Q to pulse and gap widths. Input comes in blocks of any size and
// all state carries across them.
#pragma once
#include "dect2/sensors/subghz.h"

namespace dect2::subghz {

// Power of each sample pair, (127 - I)^2 + (127 - Q)^2, 0 to 32768 (16384 = 0 dB). Returns the mean of the block in dB.
float envelopePower(const uint8_t* iq, size_t samples, int32_t* out);

// First order Butterworth low pass of the power, cutoff 0.05 of Nyquist.
class EnvelopeFilter {
public:
    void process(int32_t* data, size_t n);
    void reset() { state_ = 0; last_ = 0; }

private:
    int64_t state_ = 0;
    int32_t last_ = 0;
};

// Phase step between samples (32767 = +pi), followed by a first order Butterworth low pass.
class FmDemod {
public:
    FmDemod() { setCutoff(0.1f); }
    void setCutoff(float ofNyquist);
    void process(const uint8_t* iq, size_t samples, int16_t* out);
    void reset() { lastI_ = lastQ_ = 0; x_ = y_ = 0; }

private:
    float a_ = 0, b_ = 0, x_ = 0, y_ = 0;
    int lastI_ = 0, lastQ_ = 0;
};

enum class FskMode { Classic = 0, MinMax = 1, Auto = 2 };   // Auto behaves as MinMax

using PackageSink = std::function<void(const Package&)>;

// Splits the FM signal of one carrier burst into upper tone (pulse) and lower tone (gap) widths.
class FskSplitter {
public:
    void start(FskMode mode);
    void feed(int sample);
    void finish();                          // the carrier ended
    size_t pulses() const { return (widths_.size() + 1) / 2; }
    void fill(Package& p) const;            // widths and tone estimates

private:
    void feedClassic(int s);
    void feedMinMax(int s);
    void closeSegment();
    FskMode mode_ = FskMode::Classic;
    std::vector<int> widths_;               // finished segments, alternately pulse and gap
    int len_ = 0, seen_ = 0;
    int high_ = 0, low_ = 0, max_ = 0, min_ = 0;
    bool split_ = false;                    // both tones are known
};

// Finds transmissions in the filtered envelope and, inside the first carrier of each, FSK keying.
class PulseDetector {
public:
    // fixedDb below zero replaces the adaptive threshold; minDb is the floor of the carrier estimate, ratioDb the carrier to noise
    // ratio assumed while idle
    void setLevels(float fixedDb = 0, float minDb = -12.1442f, float ratioDb = 9);
    void setFskMode(FskMode mode) { mode_ = mode; }
    void process(const int32_t* envelope, const int16_t* fm, size_t n, uint32_t rate, const PackageSink& sink);
    void flush(const PackageSink& sink);    // end of stream: delivers an open package
    void reset();

private:
    enum class State { Idle, Pulse, GapStart, Gap };
    void emit(const PackageSink& sink);
    void emitFsk(const PackageSink& sink);
    void carrierSample(int env, int fm);

    State state_ = State::Idle;
    FskMode mode_ = FskMode::Classic;
    Package pkg_;
    FskSplitter fsk_;
    std::vector<int> held_;                 // FM samples of a dip that may still belong to the first carrier
    int fixed_ = 0, min_ = 1000, ratio_ = 8;
    int noise_ = 0, carrier_ = 0, idle_ = 0;
    int pulseLen_ = 0, gapLen_ = 0, maxPulse_ = 0;
    uint64_t pos_ = 0;
    uint32_t rate_ = 0;
};

// The whole front end: envelope, discriminator and detector.
class Frontend {
public:
    void setLevels(float fixedDb = 0, float minDb = -12.1442f, float ratioDb = 9) { detector_.setLevels(fixedDb, minDb, ratioDb); }
    void setFskMode(FskMode mode);
    float process(const uint8_t* iq, size_t samples, uint32_t rate, const PackageSink& sink);   // returns the block's mean power in dB
    void flush(const PackageSink& sink) { detector_.flush(sink); }
    void reset();

private:
    EnvelopeFilter filter_;
    FmDemod fm_;
    PulseDetector detector_;
    std::vector<int32_t> env_;
    std::vector<int16_t> freq_;
};

}  // namespace dect2::subghz
