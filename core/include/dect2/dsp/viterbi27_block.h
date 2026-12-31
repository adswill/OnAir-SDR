// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The K = 7 rate 1/2 Viterbi decoder of hrpt::Viterbi (polynomials 0x4F / 0x6D, soft values above zero are a 1) for the fast satellite links:
// it takes blocks of soft pairs and gives 64 decided bits in a word. The metrics are bytes, 16 or 32 states to a vector, so the soft values have
// five bits and a sign where hrpt::Viterbi takes seven. For the same soft values the bits are the same
// (tests/xband/test_xband_viterbi.cpp): the way back starts from the best state after the same steps.
#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>

namespace dect2::dsp {

class BlockViterbi27 {
public:
    static constexpr int kMax = 31;   // of a soft value; right decisions should be at about 14 on average
    BlockViterbi27() { reset(); }
    void reset();   // drops what waits
    // `pairs` pairs of soft bits, each within -kMax .. kMax; the decided bits are appended to out, 64 in a word, the oldest at the top. A bit
    // comes 96 to 159 steps after its pair, whatever the block length.
    void push(const int8_t* soft, size_t pairs, std::vector<uint64_t>& out);
    void flush(std::vector<uint8_t>& bits);   // the bits still waiting, one in a byte, the oldest first
private:
    static constexpr int kDepth = 96, kEmit = 64, kSteps = kDepth + kEmit, kRoom = kDepth + 16 * kEmit;
    void back();
    uint8_t m_[64];
    uint64_t dec_[kRoom];      // bit s: state s was reached from (s >> 1) + 32, not from s >> 1
    uint8_t path_[kRoom];      // the states of the last way back, for the first traced_ steps
    int at_ = 0, n_ = 0, traced_ = 0;   // the n_ steps in use begin at at_
};

} // namespace dect2::dsp
