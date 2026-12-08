// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// HD Radio channel coding: frame sizes, checks, scrambler, convolutional codes, the Reed-Solomon header code and the interleavers.
// Bits are one per byte (0 or 1). Soft values are positive for a 1, and 0 for a bit that was punctured or never received.
#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>

namespace dect2 { namespace hdr {

// OFDM shape: FFT size, cyclic prefix and symbol length in samples; kBlk symbols make a block
constexpr int kFftFm = 2048, kCpFm = 112, kSymFm = kFftFm + kCpFm;
constexpr int kFftAm = 256, kCpAm = 14, kSymAm = kFftAm + kCpAm;
constexpr int kBlk = 32;
// complex samples per second the physical layers work at
constexpr double kRateFm = 744187.5;
constexpr double kRateAm = 744187.5 / 16;
// transfer frame lengths in bits, without ("Len") and with ("Enc") the channel code
constexpr int kP1LenFm = 146176;
constexpr int kP1EncFm = kP1LenFm * 5 / 2;
constexpr int kPidsLen = 80;
constexpr int kPidsEncFm = kPidsLen * 5 / 2;
constexpr int kP1LenAm = 3750;
constexpr int kP3LenMa1 = 24000;
constexpr int kP3LenMa3 = 30000;
// FM primary main sidebands: bits in one block (32 symbols x 20 partitions x 36 bits)
constexpr int kPmBlock = 32 * 720;
// AM: columns of an interleaver matrix, and the bits the diversity delay holds back
constexpr int kAmCols = 25;
constexpr int kDiversityAm = 18000 * 3;

// CRC-8 of an audio packet; the byte that follows the packet
uint8_t crc8(const uint8_t* p, size_t n);
// PPP frame check sequence: fcs16 is the register without the final complement, so a frame with its two check bytes gives kFcsGood
uint16_t fcs16(const uint8_t* p, size_t n);
constexpr uint16_t kFcsGood = 0xF0B8;
void appendFcs(std::vector<uint8_t>& frame);
// check bits of an 80-bit station information PDU: crc12 reads bits 0..67, putCrc12 fills bits 68..79
uint16_t crc12(const uint8_t* bits);
void putCrc12(uint8_t* bits80);

// adds the scrambling sequence, restarted at each call: one call per transfer frame, and the same call removes it
void scramble(uint8_t* bits, size_t n);

// tail-biting code of constraint length k and mother rate 1/3
struct ConvCode { int k; unsigned gen[3]; };
extern const ConvCode kCodeFm;
extern const ConvCode kCodeE1;
extern const ConvCode kCodeE2;
// out gets 3 n bits, the three generators in turn for each input bit
void convEncode(const ConvCode& c, const uint8_t* bits, size_t n, uint8_t* out);

class Viterbi {
public:
    // soft holds 3 n values, out gets n bits
    void decode(const ConvCode& c, const float* soft, size_t n, uint8_t* out);
private:
    std::vector<float> m0_, m1_;
    std::vector<uint64_t> dec_;
};
// hard decisions of soft that differ from the re-encoded bits; counted gets how many were not punctured
int reencodeErrors(const ConvCode& c, const float* soft, const uint8_t* bits, size_t n, int* counted);

// puncture patterns over the 3 n coded bits, 1 = sent: FM rate 2/5, then the two AM patterns
extern const uint8_t kPunct25[6];
extern const uint8_t kPunctE1[15];
extern const uint8_t kPunctE2[6];

// audio PDU header, shortened (255,247) Reed-Solomon: bytes 0..7 are parity, 8..95 data. Encoding fills the parity; decoding
// corrects up to 4 bytes in place, or returns false and leaves the buffer as it was
void rsEncodeHeader(uint8_t* buf96);
bool rsDecodeHeader(uint8_t* buf96, int* corrected);

// where each coded bit goes: P1 over the 16 blocks of a frame, PIDS within every block
const std::vector<int>& fmP1Pos();
const std::vector<int>& fmPidsPos();

// extended sidebands of service modes MP2 and MP3 (logical channel P3): frame lengths and the rate 1/2 pattern
constexpr int kP3LenMp2 = 2304, kP3LenMp3 = 4608;
extern const uint8_t kPunctP3[6];
// push takes 2 frameLen soft values and, once its memory is full, gives the 3 frameLen values of one frame
class PxDeinterleaver {
public:
    void reset(int frameLen);
    bool push(const float* in, std::vector<float>& out);
    int frameLen() const { return len_; }
private:
    int len_ = 0, n_ = 0, i_ = 0;
    bool ready_ = false;
    std::vector<int> delay_;
    std::vector<float> mem_;
};
// the transmit side: add frames (2 frameLen kept bits) while wantsFrame(), then call() gives the next 2 frameLen bits
class PxInterleaver {
public:
    void reset(int frameLen);
    bool wantsFrame() const;
    void addFrame(const uint8_t* kept);
    void call(uint8_t* out);
private:
    int len_ = 0, n_ = 0;
    int64_t added_ = 0, sent_ = 0;
    std::vector<int> delay_;
    std::vector<uint8_t> ring_;
};

// a bit of an AM interleaver matrix: element = (block * 32 + row) * 25 + column, bit within that element's symbol
struct AmBit { int elem; int bit; };
// per coded bit of each part (backup and main, lower and upper; enhanced), the PIDS places, and the training rows of each column
struct AmMaps {
    std::vector<AmBit> bl, ml, bu, mu;
    std::vector<AmBit> el, eu;
    std::vector<int> pidsRowL, pidsBitL, pidsRowU, pidsBitU;
    std::vector<int> trainRow[kAmCols];
};
const AmMaps& amMaps();
// which of the kept bits of each group of coded bits go to each part, in order
extern const int kBlDelay[3], kMlDelay[3], kBuDelay[3], kMuDelay[3];
extern const int kElDelay[2], kEuDelay[4];
extern const int kPidsIlDelay[12], kPidsIuDelay[12];

}}
