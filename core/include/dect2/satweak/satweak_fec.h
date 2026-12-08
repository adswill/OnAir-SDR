// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Second chance for a CADU of the concatenated links (K = 7 convolutional code, Reed-Solomon (255,223) interleave 4) whose codewords did
// not all correct: the convolutional code is decoded again over the stored soft pairs with the sync words and the corrected codewords
// held as known bits, and the failed codewords are retried, also with their least reliable bytes as erasures.
#pragma once
#include <cstdint>
#include <vector>

namespace dect2::satweak {

class CaduRetry {
public:
    // perFrame: decoding passes earned by every frame (the bound on the extra work; only failed frames spend them)
    explicit CaduRetry(double perFrame) : perFrame_(perFrame), ring_(kPairs * 2, 0) {}
    void reset() { n_ = 0; }    // together with the Viterbi decoder
    void push(int a, int b) {   // every pair given to the Viterbi decoder, in order
        const size_t i = (size_t)(n_++ & (kPairs - 1)) * 2;
        ring_[i] = (int8_t)a; ring_[i + 1] = (int8_t)b;
    }
    // frame: the 1020 bytes behind the sync word as the receiver took them; endBit: decoder output bits up to and including the frame's
    // last one; inv: they were inverted; nrzm: differentially decoded. vcdu gets the 892 data bytes. Returns the bytes corrected, or -1.
    int decode(const uint8_t frame[1020], uint8_t vcdu[892], bool dual, int64_t endBit, bool inv, bool nrzm);
    int goodWords() const { return good_; }    // codewords of the last decode() that corrected (0 .. 4)
private:
    static constexpr int kPairs = 1 << 15;     // four frames
    void map(int64_t from, int steps, const std::vector<uint8_t>& known);
    double perFrame_, credit_ = 8;
    int good_ = 0;
    int64_t n_ = 0;
    std::vector<int8_t> ring_;
    std::vector<int16_t> alpha_;
    std::vector<int> llr_;
};

} // namespace dect2::satweak
