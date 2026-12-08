// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// MUSE digital sound in the vertical blanking: ternary symbols, bit interleaver, 1 ms blocks, BCH rows,
// range words and near-instantaneous companded DPCM. Mode A (1): 4 channels at 32 kHz. Mode B (2): 2 channels at 48 kHz.
#pragma once
#include "dect2/muse/muse_proto.h"
#include <array>
#include <cstdint>
#include <vector>

namespace dect2::muse {

constexpr int kSoundBitsPerFrame = 45000, kSoundBlockBits = 1350;

// Transmitted (interleaved) bits, one per byte, of an endless loop: pcm holds one vector per channel with a whole number of
// blocks (32 samples per block in mode A, 48 in mode B). The loop is 1350 * blocks bits long; use a multiple of 100 blocks
// so that it also holds a whole number of frames.
std::vector<uint8_t> encodeSound(int mode, const std::vector<std::vector<int16_t>>& pcm);

// Writes kSoundBitsPerFrame bits into the sound rows of a frame (other samples are left alone)
void writeSound(const uint8_t* bits, float* frame);

class SoundDecoder {
public:
    SoundDecoder();
    void reset();   // after a gap in the signal; the error count stays
    // One frame after restoreLevels(). Decoded 16-bit samples are appended to out[channel].
    void frame(const float* levels, std::array<std::vector<int16_t>, 4>& out);
    int mode() const { return mode_; }
    uint64_t errors() const { return errors_; }

private:
    void bit(uint8_t b, std::array<std::vector<int16_t>, 4>& out);
    void block(const uint8_t* bits, bool lost, std::array<std::vector<int16_t>, 4>& out);

    std::vector<uint8_t> history_, stream_;
    uint64_t count_ = 0;
    bool synced_ = false;
    int misses_ = 0, mode_ = 0;
    std::array<int, 16> modes_{};
    int modePos_ = 0;
    int state_[4] = {};
    uint64_t errors_ = 0;
};

} // namespace dect2::muse
