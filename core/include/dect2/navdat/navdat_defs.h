// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// NAVDAT, the digital maritime broadcast that follows NAVTEX: ITU-R M.2010-3 (500 kHz, modes A and B) and M.2058-2 (HF, modes A, B and C).
// What the standard fixes: OFDM parameters, the place and value of every pilot and signalling cell, the coding of the three streams, packets and the
// message head. Shared by the receiver and the modulator. Everything the standard leaves open is in one place: struct Assumptions.
#pragma once
#include "dect2/common/ring.h"
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace dect2::navdat {

constexpr double kRate = 12000.0;      // every mode has a whole number of samples per symbol here
constexpr int kFrameLen = 4800;        // a frame lasts 400 ms in every mode
constexpr int kMisCells = 24, kTisCells = 76;

enum class Mode : uint8_t { A = 0, B, C };            // surface wave, surface + sky wave, sky wave (HF only)
enum class Width : uint8_t { k1 = 0, k3, k5, k10 };   // the two bits of the MIS

struct ModeParams {
    char name;
    int nu, ng, ns;                    // useful part and guard interval in samples, symbols per frame
    int pilotStep;                     // a symbol has a pilot on every pilotStep-th carrier
    int pilotRows;                     // ... and its pattern comes back after this many symbols
    int symLen() const { return nu + ng; }
    double spacingHz() const { return kRate / nu; }
};
const ModeParams& modeParams(Mode m);
int edgeCarrier(Mode m, Width w);      // the carriers are -K .. K without 0
int widthKhz(Width w);

// ---------------------------------------------------------------- what the standard does not say
// The recommendations contradict themselves or are silent here. The defaults are the most plausible reading: DRM's (ETSI ES 201 980, which NAVDAT is
// built on) wherever DRM has the same part. Every one is ASSUMED until a recording proves it. The receiver tries the ones marked (auto) by itself
// when the signal is good and the present choice does not pass the CRC (NavdatReceiver::setAutoAssume).
struct Assumptions {
    enum class Crc : uint8_t { OnesInverted, Ones, Zero };   // start value, and whether the result is sent inverted
    Crc crcSignal = Crc::OnesInverted;    // (auto) CRC-8 of MIS and TIS. DRM: all ones, sent inverted
    Crc crcData = Crc::OnesInverted;      // (auto) CRC-16 of packets and of the message head
    enum class Scramble : uint8_t { PerBlock, PerFrame, PerPacket, Off };
    Scramble scrambleData = Scramble::PerBlock;   // (auto) where the energy dispersal of the data stream starts again
    bool scrambleSignal = true;           // (auto) MIS and TIS pass the energy dispersal too ("the three streams are formatted: encoding, energy dispersal")
    bool tisFirst = false;                // (auto) the order of the two streams in the 100 signalling cells
    bool cellsByCarrier = false;          // (auto) cells are filled carrier by carrier instead of symbol by symbol
    bool tisHalvesMixed = false;          // (auto) 16-QAM TIS: its two code words take turns bit by bit instead of following each other
    bool blocksAcrossBits = false;        // (auto) 16-QAM and 64-QAM: every code block gets its own bit pair of each cell instead of its own part of the frame
    bool pilotsDescending = false;        // the printed pilot signs start at the highest carrier
    bool dataFillsStandardFrame = false;  // (auto) frames without MIS and TIS: data starts in the first cell after symbol 1, signalling places included (else the places of a head frame)
    bool syncInEveryFrame = false;        // symbol 1 of a frame without MIS and TIS: the synchronisation symbol again (else nothing is sent in it)
    float syncAmplitude = 1.0f;           // of the synchronisation cells (the modulator; the receiver does not need it)
    bool packetIdFromZero = true;         // the packet ID starts at 0 with each file (else it runs on)
    enum class Text : uint8_t { Auto, Utf8, Latin1 };
    Text text = Text::Auto;               // Auto: UTF-8 when it is valid, else Latin-1
    std::string describe() const;         // only what differs from the defaults; "" for none
    bool operator==(const Assumptions&) const = default;
};
// (Settled, no switch: M.2010-3 prints mode A's synchronisation symbols for mode B; M.2058-2 prints the right ones, the middle of mode A's. The code
// (2170,1628) is "not punctured" in the text, but its matrix gives 2220 bits: the last 50 parity bits go, as with the other codes. Table 28 gives
// 105 bytes in 16 frames for mode B, 1 kHz, 4-QAM 1/2: they fill 8. The polar codes are in natural order: only then are the unsent bits of the TIS
// known (they depend on frozen places only, so they are 0). A packet is always a whole number of code blocks.)

// ---------------------------------------------------------------- cells
struct Cell { int16_t sym, k; };       // symbol 1 .. ns as in the standard, carrier
struct Layout {
    Mode mode = Mode::A;
    Width width = Width::k10;
    int K = 0;
    std::vector<int8_t> sync;          // symbol 1 of a head frame, carriers -K .. K
    std::vector<Cell> mis, tis;        // 24 and 76
    std::vector<Cell> data;            // the data cells in the order of the bits; a code block set may use fewer
    std::vector<Cell> dataStd;         // the same for a frame without signalling
    int pilots = 0;                    // per frame, in symbols 2 .. ns
};
std::shared_ptr<const Layout> makeLayout(Mode m, Width w, const Assumptions& a);
bool isPilot(Mode m, int sym, int k);                                        // sym 2 .. ns
int pilotSign(Mode m, int K, int sym, int k, const Assumptions& a);          // +-1; its amplitude is sqrt 2
std::vector<int8_t> syncSequence(Mode m, Width w);

// ---------------------------------------------------------------- bits (one per byte, first bit first)
using Bits = std::vector<uint8_t>;
uint32_t crc8(const uint8_t* bits, size_t n, Assumptions::Crc c);
uint32_t crc16(const uint8_t* bits, size_t n, Assumptions::Crc c);

// Modulation information stream: how the rest is sent
struct Mis {
    Width width = Width::k10; Mode mode = Mode::A;
    bool tis16 = false;                // the TIS is 16-QAM
    int qam = 2;                       // bits per data cell: 2, 4, 6
    bool rate34 = false;               // code rate 3/4, else 1/2
    bool operator==(const Mis&) const = default;
};
Bits misBits(const Mis& m, const Assumptions& a);                            // 16 with the CRC
Bits misEncode(const Mis& m, const Assumptions& a);                          // 48 coded bits
// Transmitter information stream
struct Tis {
    int area = 1;                      // NAVAREA / METAREA
    int station = 0;                   // 11 bits
    int hour = 0, minute = 0;          // start of the broadcast, UTC
    int duration = 0;                  // minutes
    bool operator==(const Tis&) const = default;
};
Bits tisEncode(const Tis& t, bool qam16, const Assumptions& a);              // 152 or 304 coded bits
// Maximum likelihood over every value a MIS can have; llr: 48, positive favours 0. Returns how well the best one fits: 1 every bit agrees, near 0 noise.
float misDecode(const float* llr, const Assumptions& a, Mis& m);
bool tisDecode(const float* llr, bool qam16, const Assumptions& a, Tis& t);  // positive favours 0

// ---------------------------------------------------------------- LDPC
class LdpcCode {
public:
    LdpcCode(int n, int k);            // one of the 24 codes; ok() false for another
    bool ok() const { return L_ > 0; }
    int n() const { return n_; }
    int k() const { return k_; }
    int lifting() const { return L_; }
    int padded() const { return pad_; }        // zero bits added to the information and not sent
    int punctured() const { return punct_; }   // parity bits at the end that are not sent
    void encode(const uint8_t* info, uint8_t* word) const;                   // k bits -> n bits
    // Layered min-sum decoder; llr: n values in their true scale, positive favours 0. True when every check holds.
    bool decode(const float* llr, uint8_t* info, int maxIter = 40, int* iters = nullptr);
private:
    struct Edge { int col, shift, at; };       // at: where its messages start
    bool checks() const;
    int n_ = 0, k_ = 0, rows_ = 0, cols_ = 0, L_ = 0, pad_ = 0, punct_ = 0, maxDeg_ = 0;
    std::vector<std::vector<Edge>> row_;
    std::vector<float> v_, r_, q_, m1_, m2_;
    std::vector<int32_t> sgn_;
};
struct DataCoding { int n = 0, k = 0, blocks = 1, packetBlocks = 1, packetBytes = 0; };   // code, blocks per frame, blocks per packet, bytes of a packet
DataCoding dataCoding(const Mis& m);
// The bits of a frame are its code blocks one after the other (blocks * n; n is twice the number of data cells). Which of them is bit `bit` of data
// cell `cell` (qam bits per cell, in the order of drm::qamMap: real part first)
inline size_t codedBitIndex(int qam, size_t cells, size_t cell, int bit, const Assumptions& a) {
    if (!a.blocksAcrossBits) return cell * (size_t)qam + (size_t)bit;
    const int q = qam / 2;                                                   // block j has bit j of the real and of the imaginary part
    return (size_t)(bit % q) * 2 * cells + 2 * cell + (size_t)(bit / q);
}
// Where the scrambler of an information block starts: its place in the frame and in the packet, counted in blocks
inline size_t scrambleStart(const DataCoding& d, int inFrame, int inPacket, const Assumptions& a) {
    return a.scrambleData == Assumptions::Scramble::PerFrame ? (size_t)(inFrame * d.k) : a.scrambleData == Assumptions::Scramble::PerPacket ? (size_t)(inPacket * d.k) : 0;
}
void scrambleBits(uint8_t* bits, size_t n, size_t from);                     // the energy dispersal sequence from its bit `from` on

// ---------------------------------------------------------------- packets and the message head
struct PacketHeader { bool toggle = false, first = false, last = false, padded = false; int id = 0, reserved = 0; };
constexpr int kFileMax = 0xFFFFFF, kPacketsMax = 16383;                      // what the head's fields can hold
// A packet of `bytes` bytes as bits, CRC included. It takes bytes - 4 useful bytes, or up to bytes - 6 with the padding mark, which is set by n; empty for another n
Bits packPacket(const PacketHeader& h, const uint8_t* data, size_t n, int bytes, Assumptions::Crc c);
bool parsePacket(const uint8_t* bits, int bytes, Assumptions::Crc c, PacketHeader& h, std::vector<uint8_t>& useful);
bool isFiller(const uint8_t* bits, int bytes);                               // all 0xFF: sent when there is nothing to send

struct Area {                          // broadcast mode 11
    int zone = 0;
    struct Point { double lat = 0, lon = 0; } p[4];   // degrees, north and east positive
    int radiusNm = 0;                  // not 0: a circle around p[0]; sent in steps of 10, rounded up
    bool valid = true;                 // received: false when a coordinate is off the globe
};
struct MessageHead {
    int mode = 0;                      // 0 general, 1 one ship, 2 group of ships, 3 area
    int priority = 0;                  // 0 routine, 1 safety, 2 urgency, 3 distress
    int subject = 0;                   // 1 .. 63, subjectName()
    int number = 0;                    // 1 .. 999
    int count = 1;                     // which broadcast of the same message this is, 1 .. 15
    uint32_t length = 0;               // bytes of the message
    int packets = 0;
    int type = 0;                      // 0 text, 1 tar.gz, 2 zip
    std::string mmsi;                  // modes 1 and 2: 10 digits (a shorter one gets zeros at its end)
    Area area;                         // mode 3
    bool encrypted() const { return subject == 62; }   // the only sign of encryption the standard has
};
std::vector<uint8_t> packHead(const MessageHead& h, Assumptions::Crc c);     // 16 or 33 bytes
int headBytes(int mode);                                                     // 16, or 33 for an area
int parseHead(const uint8_t* p, size_t n, Assumptions::Crc c, MessageHead& h);   // its length in bytes, 0 when it is no head
const char* subjectName(int subject);
const char* broadcastModeName(int mode);
const char* priorityName(int priority);
std::string decodeText(const uint8_t* p, size_t n, Assumptions::Text t);     // UTF-8; control and invisible characters other than line breaks are removed
bool validUtf8(const uint8_t* p, size_t n, bool cut = false);                // cut: a piece of a text, which may start and end inside a character

} // namespace dect2::navdat
