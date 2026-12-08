// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The AO-40 FEC telemetry format (James Miller G3RUH, "Oscar-40 FEC Telemetry"), used by FUNcube-1 / AO-73, Nayif-1 and others at
// 1200 baud BPSK. 256 data bytes go into two interleaved Reed-Solomon (160,128) words (the CCSDS field, conventional basis), the 320
// bytes are CCSDS randomised, convolutionally coded (K=7 r=1/2, six tail bits, 5132 symbols) and spread over 5200 symbols by a
// 65 x 80 interleaver, together with a 65 bit sync vector that so appears once every 80 symbols on the air.
// Soft symbols are float, positive = bit 1.
#pragma once
#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

namespace dect2 {
namespace cubesat {

constexpr int kAo40SyncBits = 65;
constexpr int kAo40Step = 80;
constexpr int kAo40Window = 5200;
constexpr int kAo40Coded = 5132;
constexpr int kAo40Frame = 256;

// soft5200 starts at the first sync symbol. frame: 256 bytes; rsErrors: bytes corrected in both words together; postViterbi: the 320
// bytes after the convolutional decoder, still randomised. false when a Reed-Solomon word cannot be corrected.
bool ao40DecodeWindow(const float* soft5200, std::vector<uint8_t>& frame, int& rsErrors, std::vector<uint8_t>* postViterbi = nullptr);
// 5200 values of +1 / -1; the input is zero padded or cut to 256 bytes
std::vector<float> ao40Encode(const std::vector<uint8_t>& frame);
// the soft decision decoder of the convolutional code: n symbols give n/2 bits (tail included), from state 0 to state 0
bool ao40Viterbi(const float* soft, size_t n, std::vector<uint8_t>& bits);

// finds frames in a symbol stream of either polarity
class Ao40Hunter {
public:
    std::function<void(const std::vector<uint8_t>& frame, int rsErrors)> onFrame;
    int maxSyncErrors = 8;
    void reset() { ring_.assign(kAo40Window, 0.f); head_ = 0; wait_ = kAo40Window; }
    void push(float soft);
    uint64_t syncs = 0, failed = 0, frames = 0;

private:
    std::vector<float> ring_ = std::vector<float>(kAo40Window, 0.f);
    size_t head_ = 0;                 // the oldest symbol, and where the next one goes
    int wait_ = kAo40Window;          // symbols still needed before the window is tested
};

} // namespace cubesat
} // namespace dect2
