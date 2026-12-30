// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Cuts a byte stream into 188-byte transport packets. A place is taken for the start of a packet when three sync bytes in a row stand 188 bytes
// apart; after that every packet must begin with one, or the search starts again. Also the net bit rate of a DVB-T channel.
#pragma once
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

namespace dect2 {

class TsAligner {
public:
    void feed(const uint8_t* d, size_t n) {
        rest_.insert(rest_.end(), d, d + n);
        size_t at = 0;
        while (true) {
            if (!locked_) {
                while (at + 2 * 188 < rest_.size() && !(rest_[at] == 0x47 && rest_[at + 188] == 0x47 && rest_[at + 376] == 0x47)) at++;
                if (at + 2 * 188 >= rest_.size()) break;
                locked_ = true;
            }
            if (at + 188 > rest_.size()) break;
            if (rest_[at] != 0x47) { locked_ = false; resyncs_++; continue; }
            out_.insert(out_.end(), rest_.begin() + (ptrdiff_t)at, rest_.begin() + (ptrdiff_t)at + 188);
            at += 188;
        }
        rest_.erase(rest_.begin(), rest_.begin() + (ptrdiff_t)at);
    }
    const std::vector<uint8_t>& packets() const { return out_; }   // whole packets, in order
    void clearPackets() { out_.clear(); }
    void reset() { rest_.clear(); out_.clear(); locked_ = false; }
    uint64_t resyncs() const { return resyncs_; }
private:
    std::vector<uint8_t> rest_, out_;
    bool locked_ = false;
    uint64_t resyncs_ = 0;
};

// Net transport stream bits a second (EN 300 744): constellation 0..2 = QPSK, 16QAM, 64QAM; code rate 0..4 = 1/2, 2/3, 3/4, 5/6, 7/8;
// guard 0..3 = 1/32, 1/16, 1/8, 1/4. 0 for values that do not exist.
inline double tvBitRate(double bandwidthHz, int constellation, int codeRate, int guard) {
    static const double cr[5] = {1.0 / 2, 2.0 / 3, 3.0 / 4, 5.0 / 6, 7.0 / 8}, gi[4] = {1.0 / 32, 1.0 / 16, 1.0 / 8, 1.0 / 4};
    if (constellation < 0 || constellation > 2 || codeRate < 0 || codeRate > 4 || guard < 0 || guard > 3) return 0;
    return bandwidthHz / 8e6 * 6.75e6 * (2 + 2 * constellation) * cr[codeRate] * 188 / 204 / (1 + gi[guard]);
}

} // namespace dect2
