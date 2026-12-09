// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KV1: ultra-low-rate parametric speech coder for the KAAL-M profiles (own design).
//   8 kHz sampling, one super-frame = 40 ms = 320 samples, every super-frame is coded on its own (no prediction across
//   super-frames, so one bit error or one lost frame disturbs at most 40 ms plus the interpolation to the next one).
//   Parameters: 10th-order LPC as line spectral frequencies (split vector quantisation, trained codebooks, one set per
//   super-frame, two at 2 kbit/s), pitch (log scale, second value as a delta), voicing as a cutoff in 4 steps
//   (per half super-frame at 2 kbit/s), gain (log, second value as a delta).
//   Synthesis: harmonic excitation below the voicing cutoff, band-shaped noise above it, through the interpolated LPC
//   filter, with an adaptive formant post-filter. The decoder output lags the encoder input by 128 samples (16 ms).
//     R2000: 10 bytes / 40 ms (2.0 kbit/s)    R1200: 6 bytes / 40 ms (1.2 kbit/s)    R1000: 5 bytes / 40 ms (1.0 kbit/s)
#pragma once
#include <cstdint>
#include <memory>

namespace dect2::kaalm {

enum class Kv1Rate : uint8_t { R1000 = 0, R1200 = 1, R2000 = 2 };

constexpr int kKv1FrameSamples = 320;   // 40 ms at 8 kHz
constexpr int kKv1DelaySamples = 128;   // decoder output lags the encoder input by this much
int kv1FrameBytes(Kv1Rate r);           // 5, 6, 10

class Kv1Encoder {
public:
    explicit Kv1Encoder(Kv1Rate r);
    ~Kv1Encoder();
    Kv1Encoder(const Kv1Encoder&) = delete;
    Kv1Encoder& operator=(const Kv1Encoder&) = delete;
    void reset();
    // 320 samples in, kv1FrameBytes(rate) bytes out
    void encode(const int16_t* pcm, uint8_t* out);
private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

class Kv1Decoder {
public:
    explicit Kv1Decoder(Kv1Rate r);
    ~Kv1Decoder();
    Kv1Decoder(const Kv1Decoder&) = delete;
    Kv1Decoder& operator=(const Kv1Decoder&) = delete;
    void reset();
    void setPostfilter(bool on);
    // kv1FrameBytes(rate) bytes (or nullptr for a lost frame: repeat with decay) in, 320 samples out
    void decode(const uint8_t* in, int16_t* pcm);
private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

}  // namespace dect2::kaalm
