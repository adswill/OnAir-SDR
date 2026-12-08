// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Further CubeSat framings: GOMspace U482C, CCSDS concatenated (convolutional + Reed-Solomon), SPUTNIX USP, NGHam and the Mobitex
// variants of the TU Berlin satellites. Encoders (for the test signals), decoders and a hunter that watches a soft bit stream for all
// of them at once. Bytes go on the air MSB first; a soft symbol above zero is a 1.
#pragma once
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace dect2 {
namespace cubesat {

// ---- the K=7 rate 1/2 convolutional code (CCSDS 131.0-B)
enum ConvKind { ConvCcsds = 0, ConvNasaDsn, ConvCcsdsUninv, ConvNasaDsnUninv, ConvU482c = ConvNasaDsnUninv };

// one bit per element in and out; state (the last six input bits) carries over when given
std::vector<uint8_t> convEncode(const std::vector<uint8_t>& bits, int kind, uint32_t* state = nullptr);
// n soft symbols to n/2 bits, from state 0
bool convViterbi(const float* soft, size_t n, int kind, bool terminated, std::vector<uint8_t>& bits);

// a continuous decoder with a 96 bit traceback; decoded bits collect in out() until the caller removes them
class ConvStream {
public:
    explicit ConvStream(int kind = ConvCcsds);
    ~ConvStream();
    ConvStream(const ConvStream&) = delete;
    ConvStream& operator=(const ConvStream&) = delete;
    void setKind(int kind);              // also resets
    void reset();
    void push(float a, float b);
    std::vector<uint8_t>& out() { return out_; }
    size_t pending() const;              // bits taken in but not yet in out()
    void peek(std::vector<uint8_t>& bits) const;   // the best guess of those bits, without consuming them

private:
    struct State;
    std::unique_ptr<State> s_;
    std::vector<uint8_t> out_;
};

// ---- Reed-Solomon of any parity count: field 0x187, first root 112, root step 11, conventional basis, shortened in front
void rsParityN(const uint8_t* data, size_t n, int nroots, uint8_t* parity);
int rsDecodeN(uint8_t* block, size_t n, int nroots);      // corrected byte count, or -1

uint16_t crc16X25(const uint8_t* d, size_t n);
uint16_t crc16Xmodem(const uint8_t* d, size_t n);

// ---- GOMspace U482C
constexpr uint32_t kSyncU482c = 0xC3AA6655u;
constexpr int kU482cConv = 0x100, kU482cScrambler = 0x200, kU482cRs = 0x400;
std::vector<uint8_t> u482cEncode(const std::vector<uint8_t>& packet, int flags);                 // from the sync word
bool u482cDecode(const uint8_t* afterSync, size_t n, std::vector<uint8_t>& packet, int& rsErr, int& flags);

// ---- CCSDS concatenated
struct ConcatParams {
    int frameSize = 223;                 // data bytes of the whole block, over all interleaved codewords
    int interleave = 1;
    bool dualBasis = true, differential = false, scrambler = true;
    int conv = ConvCcsds;
    int blockBytes() const { return frameSize + 32 * interleave; }
};
std::vector<uint8_t> ccsdsConcatEncode(const std::vector<uint8_t>& frame, const ConcatParams& p);   // symbols 0/1
// block: blockBytes() bytes after the Viterbi decoder and the NRZ-M decoding
bool ccsdsConcatDecode(const uint8_t* block, const ConcatParams& p, std::vector<uint8_t>& frame, int& rsErr);

// ---- USP (SPUTNIX)
extern const uint8_t kUspSync[8];
constexpr int kUspPlsBits = 64, kUspMaxSymbols = 4080;
std::vector<uint8_t> uspEncode(const std::vector<uint8_t>& ax25);   // symbols 0/1 from the sync word; at most 219 bytes
// soft starts at the PLS word
bool uspDecode(const float* soft, size_t n, std::vector<uint8_t>& ax25, int& rsErr, int* dataLen = nullptr);

// ---- NGHam
constexpr uint32_t kSyncNgham = 0x5DE62A7Eu;
std::vector<uint8_t> nghamEncode(const std::vector<uint8_t>& payload, int flags = 0, bool rs = true);   // bytes from the sync word
bool nghamDecode(const uint8_t* afterSync, size_t n, std::vector<uint8_t>& payload, int& rsErr, int* flags = nullptr);
int nghamCodewordBytes(int sizeIndex);   // 0 if out of range

// ---- Mobitex (BEESAT, TUBiX20)
enum MobitexVariant { MobitexDefault = 0, MobitexBeesat1, MobitexBeesat9 };
constexpr uint16_t kSyncMobitex = 0x5765, kSyncMobitexNx = 0x0EF0;
struct MobitexFrame {
    uint8_t control[2] = {0, 0};
    std::string callsign;
    std::vector<std::vector<uint8_t>> blocks;   // 18 bytes each
    std::vector<bool> blockOk;
    int bitErrors = 0;
    std::vector<uint8_t> reframed;
};
std::vector<uint8_t> mobitexEncode(const MobitexFrame& f, bool nx, int variant);   // from the sync word; sets the block count bits
bool mobitexDecode(const uint8_t* afterSync, size_t n, int variant, MobitexFrame& f, int callsignBits = 2);
size_t mobitexMaxBytes(int variant);

// ---- all of them on one soft bit stream
struct MoreFrame {
    int framing = 0;                     // cubesat_proto.h Framing
    std::string name;
    std::vector<uint8_t> data;
    int rsErrors = -1;
    std::string how;
    bool inverted = false;
    uint64_t bitPos = 0;                 // index of the sync word's last bit (concatenated: channel symbol)
    std::string callsign;
    int blocksOk = -1, blocksAll = -1;
};
struct MoreConfig {
    bool u482c = true, ngham = true, mobitex = true, usp = true, concat = true;
    ConcatParams concatParams;
    int mobitexVariant = MobitexDefault;
    int syncErrU482c = 4, syncErrNgham = 4, syncErrMobitex = 1, syncErrUsp = 13, syncErrConcat = 4;
};

class MoreHunter {
public:
    MoreHunter();
    ~MoreHunter();
    MoreHunter(const MoreHunter&) = delete;
    MoreHunter& operator=(const MoreHunter&) = delete;
    void configure(const MoreConfig& c);   // also resets
    const MoreConfig& config() const;
    void reset();
    void push(float soft);
    bool busy() const;                     // inside a frame whose length is known

    std::function<void(const MoreFrame&)> onFrame;
    uint64_t syncs = 0, failed = 0, frames = 0;

private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

} // namespace cubesat
} // namespace dect2
