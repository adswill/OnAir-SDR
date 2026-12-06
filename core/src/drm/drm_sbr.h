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

// ---- sbr_data (step 2): grid, delta coding flags, inverse filtering, envelope and noise floor, sinusoids, extension (PS payload) ----
constexpr int kMaxEnv = 5, kMaxBands = 64, kMaxNoise = 5;
enum FrameClass { FIXFIX = 0, FIXVAR = 1, VARFIX = 2, VARVAR = 3 };

// Huffman tables: the SBR tables are numbered 0 t_env_1.5dB, 1 f_env_1.5dB, 2 t_env_bal_1.5dB, 3 f_env_bal_1.5dB, 4 t_env_3dB, 5 f_env_3dB, 6 t_env_bal_3dB,
// 7 f_env_bal_3dB, 8 t_noise_3dB, 9 t_noise_bal_3dB (t = along time, f = along frequency). The raw tables (drm_sbrtab.cpp) are {symbol, code length} pairs.
extern const uint8_t kSbrHuffTab[][2];
extern const int kSbrHuffCount[10], kSbrHuffOffset[10];
extern const uint8_t kPsHuffTab[][2];
extern const int kPsHuffCount[10], kPsHuffOffset[10];
bool huffDecode(ReverseBits& in, int table, int& value);            // false: bits ran out or no code matches
bool huffCode(int table, int value, uint32_t& code, int& len);      // the code word of a value (right aligned), for encoders and tests

// One channel of an SBR frame. The values the next frame refers to (the last envelope, the last noise floor, the last grid border and inverse filter modes) stay
// in the struct, so the same Data object must be passed from frame to frame; times are in pairs of QMF slots (0..kNumTimeSlots, multiply by kRate for slots).
struct Channel {
    int frameClass = FIXFIX, numEnv = 0, numNoise = 0;
    int ampRes = 0;                              // 0: 1.5 dB steps, 1: 3 dB (forced 0 for a FIXFIX frame with one envelope)
    int pointer = 0;                             // bs_pointer
    int tEnv[kMaxEnv + 1] = {0};                 // envelope borders, tEnv[0..numEnv]
    int tNoise[3] = {0};                         // noise floor borders, tNoise[0..numNoise]
    int tEnvPrevEnd = 0;                         // last border of the previous frame
    int freqRes[kMaxEnv + 1] = {0};              // [0] = resolution of the previous frame's last envelope; [1..numEnv]: 0 low table, 1 high table
    int lA = -1, lAPrev = -1;                    // the envelope that starts a transient (-1 none); lAPrev: same for the previous frame (0 or -1)
    int dfEnv[kMaxEnv] = {0}, dfNoise[2] = {0};  // 1: delta along time
    int invf[kMaxNoise] = {0}, invfPrev[kMaxNoise] = {0};
    int env[kMaxEnv + 1][kMaxBands] = {{0}};     // quantised envelope [0] = previous frame's last, [1..numEnv]; nLow or nHigh values per freqRes
    int noise[3][kMaxNoise] = {{0}};             // [0] = previous frame's last, [1..numNoise]; nNoise values
    bool addHarmonicFlag = false;
    uint8_t addHarmonic[kMaxBands] = {0};        // sinusoid flag per high table band (nHigh)
};

constexpr int kMaxPsEnv = 5, kMaxPsPar = 34;
// The parametric stereo payload (sbr_extension id 2, ISO/IEC 14496-3 8.6.4). The values carry over from frame to frame: a frame without a PS header uses the modes of the
// last one and the delta coded values refer to its last envelope. Baseline only: the IPD/OPD extension is skipped.
struct PsData {
    bool present = false;                        // this frame carried a PS payload
    bool start = false;                          // a PS header was read, so the parameters are valid
    bool enableIid = false, enableIcc = false, enableExt = false;
    int iidMode = 0, iccMode = 0, nrIid = 10, nrIcc = 10, iidQuant = 0;
    int frameClass = 0, numEnv = 0, numEnvOld = 0;
    int border[kMaxPsEnv + 1] = {0};             // border[0] = -1; slot numbers of the envelope ends
    int8_t iid[kMaxPsEnv][kMaxPsPar] = {{0}};    // quantised index (-7..7, -15..15 with fine steps)
    int8_t icc[kMaxPsEnv][kMaxPsPar] = {{0}};    // 0..7
};

struct Data {
    bool pair = false, coupling = false;
    Channel ch[2];
    PsData ps;
    void reset() { *this = Data(); }
};

// Parses an sbr_data of a single channel element (pair false) or channel pair element after the header was read. d carries the state from the previous frame.
// false: the data is invalid or the bits ran out; d is reset then and the caller should wait for the next frame with a header.
bool parseData(ReverseBits& in, const Tables& t, const Header& h, bool pair, Data& d);

// Parses the PS payload of `bits` bits into ps (which carries state from frame to frame). Returns the number of bits used; on an error ps.start is cleared and all `bits` count.
// PS Huffman tables: 0 iid_df1, 1 iid_dt1, 2 iid_df0, 3 iid_dt0, 4 icc_df, 5 icc_dt (6..9 ipd/opd, not used).
bool psHuffDecode(ReverseBits& in, int table, int& value);
bool psHuffCode(int table, int value, uint32_t& code, int& len);
int psParse(ReverseBits& in, int bits, PsData& ps);

}}} // namespace dect2::drm::sbr
