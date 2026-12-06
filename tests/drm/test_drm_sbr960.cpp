// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DRM SBR for 960 sample frames, first part: the SBR bits are read backwards from the end of the audio frame; its CRC-8; the sbr_header; the frequency band
// tables against values worked out by hand from the formulas of MPEG-4 Audio 4.6.18.3.2. (The envelope, HF generation and QMF parts are not written yet.)
#include "../../core/src/drm/drm_sbr.h"
#include "dect2/drm/drm_fec.h"
#include "../common/test_util.h"
#include <cstdint>
#include <vector>

using namespace dect2::drm;

namespace {
void put(std::vector<uint8_t>& v, uint32_t x, int n) { for (int i = n - 1; i >= 0; i--) v.push_back((x >> i) & 1u); }
// a frame of `len` bytes whose SBR bit stream (reading order) is `bits`: reading bit i is the frame's bit (len*8 - 1 - i)
std::vector<uint8_t> frameWith(const std::vector<uint8_t>& bits, int len) {
    std::vector<uint8_t> f((size_t)len, 0xA5);               // filler for the AAC part
    for (size_t i = 0; i < bits.size(); i++) {
        const size_t p = (size_t)len * 8 - 1 - i;
        if (bits[i]) f[p >> 3] |= (uint8_t)(0x80 >> (p & 7)); else f[p >> 3] &= (uint8_t)~(0x80 >> (p & 7));
    }
    return f;
}
}

int main() {
    static_assert(sbr::kQmfSlots == 30, "960 core samples are 30 QMF slots");
    // header: amp_res 0, start 4, stop 14, xover 0, reserved, extra_1 on (freq_scale 0, alter 1, noise_bands 2), extra_2 off
    std::vector<uint8_t> data;
    put(data, 0, 1); put(data, 4, 4); put(data, 14, 4); put(data, 0, 3); put(data, 0, 2); put(data, 1, 1); put(data, 0, 1);
    put(data, 0, 2); put(data, 1, 1); put(data, 2, 2);
    std::vector<uint8_t> bits;
    put(bits, crc8(data.data(), data.size()), 8);
    bits.insert(bits.end(), data.begin(), data.end());
    std::vector<uint8_t> frame = frameWith(bits, 40);

    sbr::ReverseBits in(frame.data(), 40);
    CHECK(in.get(8) == crc8(data.data(), data.size()), "the first byte read is the CRC");
    sbr::Header h;
    CHECK(sbr::parseHeader(in, h), "header parses");
    CHECK(h.startFreq == 4 && h.stopFreq == 14 && h.xoverBand == 0 && h.ampRes == 0, "header fields");
    CHECK(h.freqScale == 0 && h.alterScale == 1 && h.noiseBands == 2, "extra 1 fields");
    CHECK(h.limiterBands == 2 && h.limiterGains == 2 && h.interpolFreq == 1 && h.smoothingMode == 1, "extra 2 defaults");
    CHECK(in.pos() == 8 + data.size(), "read %zu bits", in.pos());
    CHECK(sbr::crcOk(frame.data(), 40, data.size()), "CRC ok");
    frame[39] ^= 0x10;                                      // a bit inside the data (reading bit 3)
    CHECK(!sbr::crcOk(frame.data(), 40, data.size()), "CRC detects a flipped bit");

    // 48 kHz SBR rate (24 kHz core): start_min 16, stop_min 32, offset row 4 for 48 kHz: start 4 -> +0... the table for 48 kHz is row 4 {-4,-2,-1,0,1,...}:
    // startMin = ((4000<<7) + 24000) / 48000 = 10, so k0 = 10 + offset[4] = 11. Worked by hand for the 24 kHz SBR rate (12 kHz core) instead:
    // startMin = ((3000<<7)+12000)/24000 = 16, offset row 2 {-5,-3,-2,-1,0,...} at 4 = 0 -> k0 16; stop 14 -> k2 = 32; dk 2: n_master = ((16+2)>>2)<<1 = 8
    sbr::Tables t;
    CHECK(sbr::makeTables(24000, h, t), "tables for 24 kHz");
    CHECK(t.k0 == 16 && t.k2 == 32, "k0 %d k2 %d", t.k0, t.k2);
    const std::vector<int> master = {16, 18, 20, 22, 24, 26, 28, 30, 32};
    CHECK(t.master == master, "f_master");
    CHECK(t.nHigh == 8 && t.high == master && t.kx == 16 && t.M == 16, "high table");
    const std::vector<int> low = {16, 20, 24, 28, 32};
    CHECK(t.nLow == 4 && t.low == low, "low table");
    const std::vector<int> noise = {16, 24, 32};
    CHECK(t.nNoise == 2 && t.noise == noise, "noise table (nq 2: 16, 24, 32)");
    // a crossover of 2 bands drops the lowest two bands of the high table
    sbr::Header h2 = h; h2.xoverBand = 2;
    CHECK(sbr::makeTables(24000, h2, t) && t.kx == 20 && t.M == 12 && t.nHigh == 6 && t.nLow == 3, "xover 2: kx %d M %d", t.kx, t.M);
    // freq_scale 2 (10 bands per octave pair): invariants only - increasing tables that end at k2, with the low table a subset of the high one
    sbr::Header h3 = h; h3.freqScale = 2;
    CHECK(sbr::makeTables(24000, h3, t), "tables with freq_scale 2");
    bool inc = true;
    for (size_t i = 1; i < t.master.size(); i++) inc = inc && t.master[i] > t.master[i - 1];
    CHECK(inc && t.master.front() == t.k0 && t.master.back() == t.k2, "master increasing from k0 to k2");
    CHECK(t.low.front() == t.high.front() && t.low.back() == t.high.back(), "low table spans the high one");
    // invalid: stop below start for an unsupported rate
    CHECK(!sbr::makeTables(11025, h, t), "unsupported rate refused");
    return testSummary("drm_sbr960");
}
