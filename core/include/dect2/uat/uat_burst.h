// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// UAT (978 MHz) burst receiver: complex baseband to error-corrected downlink and uplink frames (RTCA DO-282).
// The input is resampled to 4 samples a bit. The 36-bit sync word is found on a half-bit phase discriminator; the bits are then
// decided by correlating 5-bit stretches of every possible CPFSK waveform without knowing the carrier phase, and the bytes by
// Reed-Solomon, with the least reliable bytes marked as erasures when plain decoding fails.
#pragma once
#include "dect2/common/ring.h"
#include "dect2/dsp/exact_resampler.h"
#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

namespace dect2 {

struct UatRawFrame {
    uint8_t data[552] = {};   // corrected data bytes, no parity
    int dataBytes = 0;        // 18, 34 or 432
    bool uplink = false;
    int rsErrors = 0;         // bytes corrected, erasures included
    float levelDbfs = -120;   // mean power of the burst
    double timeSec = 0;       // start of the burst on the input time line
};

class UatDemod {
public:
    static constexpr double kBitRate = 1041666.6666667, kWorkRate = 4 * kBitRate;

    UatDemod();
    void configure(double inputRateHz);
    bool ready() const { return ready_; }
    void reset();
    void feed(const cf32* x, size_t n);
    void setSink(std::function<void(UatRawFrame&)> f) { sink_ = std::move(f); }
    double timeSec() const { return rate_ > 0 ? (double)fed_ / rate_ : 0.0; }
    float noiseDbfs() const { return noiseDb_; }
    uint64_t candidates() const { return candidates_; }
    void setSoft(bool on) { soft_ = on; }
    // 0: no input filter and bit decisions from the plain discriminator. 1 (default), 2 (narrower): low-pass and 5-bit detection.
    void setPrefilter(int level);

private:
    void filterAndAppend();
    void scan();
    bool tryBurst(size_t at, bool uplink);
    void bitValues(size_t at, int nbits, double omega, double dc);
    bool decodeDownlink(UatRawFrame& f);
    bool decodeUplink(UatRawFrame& f);

    ExactResampler resampler_;
    std::function<void(UatRawFrame&)> sink_;
    double rate_ = 0;
    bool ready_ = false, soft_ = true;
    int prefilter_ = 1;
    uint64_t fed_ = 0, candidates_ = 0, erasureFixes_ = 0;
    float noiseDb_ = -120;
    double noisePow_ = 0, blockPow_ = 0;
    int blockCount_ = 0;

    std::vector<float> taps_;
    std::vector<cf32> resampled_, tail_;   // resampler output, and the filter's history
    std::vector<cf32> x_;                  // filtered work samples
    std::vector<float> disc_, bit_;        // phase step over half a bit around a sample; its sum over the bit starting there
    uint64_t base_ = 0;                    // work-sample number of x_[0]
    size_t pos_ = 0;                       // next position in x_ to search
    std::vector<float> num_, var_;         // correlation with the sync word and variance of the bit values under it, one for each position
    std::vector<float> value_;             // per data bit: sign is the bit, size the confidence
    std::vector<float> work_;
};

} // namespace dect2
