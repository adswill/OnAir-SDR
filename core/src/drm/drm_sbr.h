// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DRM SBR (ES 201 980 clause 5.4.2, MPEG-4 Audio 4.6.18) for the 960 sample AAC frame: the SBR part sits at the end of the audio frame and is read backwards.
// This file is the first part of the decoder: reading the part, its CRC-8, the sbr_header and the frequency band tables. Our own code, written from the
// standard's formulas. Private.
#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>

namespace dect2 { namespace drm { namespace sbr {

// Number of QMF time slots of one DRM frame: 960 core samples are 30 slots of 32 samples; the envelope time grid counts in pairs of slots (numTimeSlots, RATE 2)
constexpr int kNumTimeSlots = 15, kRate = 2, kQmfSlots = kNumTimeSlots * kRate;

// Reads the SBR bit stream of an audio frame: its first bit is the last bit of the frame, the next one the bit before it, and so on.
class ReverseBits {
public:
    ReverseBits(const uint8_t* frame, int lenBytes) : d_(frame), total_((size_t)(lenBytes > 0 ? lenBytes : 0) * 8) {}
    uint32_t get(int n);                         // MSb first in reading order; past the start of the frame it sets bad() and reads zeros
    size_t pos() const { return pos_; }
    size_t left() const { return pos_ < total_ ? total_ - pos_ : 0; }
    bool bad() const { return bad_; }
    int bit(size_t i) const;                     // reading-order bit i, 0 or 1
private:
    const uint8_t* d_; size_t total_, pos_ = 0; bool bad_ = false;
};

struct Header {
    int ampRes = 1;                              // bs_amp_res: 1 = 3 dB steps (1.5 dB when 0)
    int startFreq = 0, stopFreq = 0, xoverBand = 0;
    int freqScale = 2, alterScale = 1, noiseBands = 2;           // the defaults when header_extra_1 is 0
    int limiterBands = 2, limiterGains = 2, interpolFreq = 1, smoothingMode = 1;   // the defaults when header_extra_2 is 0
};
// Reads an sbr_header (after the bs_header_flag). false when the bits run out.
bool parseHeader(ReverseBits& in, Header& h);

struct Tables {
    int k0 = 0, k2 = 0;                          // first and last+1 QMF band of the SBR range
    int kx = 0, M = 0;                           // lowest SBR band after the crossover and the number of SBR bands
    int nHigh = 0, nLow = 0, nNoise = 0;
    std::vector<int> master, high, low, noise;   // f_master, f_TableHigh, f_TableLow, f_TableNoise
};
// The frequency tables for an SBR sampling rate (twice the core rate: 24000 or 48000 for DRM's 12 and 24 kHz cores). false: the header is not valid for it.
bool makeTables(int sbrRateHz, const Header& h, Tables& t);

// The CRC-8 of the SBR part: it is the first byte read, and covers the following `dataBits` bits (the sbr_extension_data bits).
bool crcOk(const uint8_t* frame, int lenBytes, size_t dataBits);

}}} // namespace dect2::drm::sbr
