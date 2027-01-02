// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Wideband HF data waveforms of MIL-STD-188-110D Appendix D (3 to 48 kHz, waveforms WID 0 - 13): the tables of the standard, no modem.
// WID 0 is Walsh coded; WID 1 - 13 send frames of U data symbols and a mini-probe of K known symbols. Every table names its table or clause.
//
// Cells the standard leaves uncertain, each marked UNCERTAIN where it stands:
//  1. Base sequence of 196 symbols, symbols 160 and 161 (Table D-XXXIV): the print breaks the constant amplitude of the sequence; TableOptions chooses.
//  2. Length of a preamble channel symbol at 30 - 48 kHz: Table D-XIII ends at 24 kHz; the values here are a guess (scaled with the bandwidth).
//  3. Table D-LXI (increments) is titled 40 kHz, a bandwidth that does not exist; it is taken as 42 kHz.
//  4. WID 0 at 30 - 48 kHz: the interleaver tables count frames of 2 bits although a channel symbol carries 4 bits in 64 chips.
#pragma once
#include "dect2/common/ring.h"
#include <array>
#include <cstdint>
#include <span>
#include <string_view>
#include <vector>

namespace dect2::wbhf {

enum class Mod : uint8_t { Walsh, Bpsk, Qpsk, Psk8, Qam16, Qam32, Qam64, Qam256 };
enum class Intl : uint8_t { UltraShort, Short, Medium, Long };   // the values are bits d5 d4 of the preamble (Table D-XVI)

struct Ratio {
    int num = 0, den = 1;
    bool operator==(const Ratio&) const = default;
};

// Where the print and the standard's own rule disagree: which reading to use. The default is the closed form.
struct TableOptions {
    bool probe196AsPrinted = false;   // symbols 160 / 161 of the 196-symbol base: false (-0.222521,-0.974928) (-1,0), true (-0.222521,+0.974928) (-1,+0.974928)
};

// ---- Bandwidths: Table D-I; WID 0 Walsh symbols D.5.1.2.3; preamble channel symbols Table D-XIII ----
struct Bandwidth {
    int kHz, symbolRate, subCarrierHz;   // the sub-carrier is at 300 + BW / 2 Hz
    int walshBits, walshChips;           // one WID 0 channel symbol: 2 bits in 32 chips to 24 kHz, 4 bits in 64 chips above
    int preambleChips;                   // one preamble channel symbol
    bool preambleGuessed;                // UNCERTAIN (2): preambleChips is not in the standard
};
std::span<const Bandwidth> bandwidths();
const Bandwidth* bandwidth(int kHz);   // nullptr: no such bandwidth

// ---- Waveforms: Tables D-II (modulation, data rate), D-XI (U), D-XII (K), D-XLIX (code rate) ----
struct Waveform {
    int kHz, wid;
    int u, k;       // data and probe symbols of a frame; 0 for WID 0
    Ratio rate;
    int dataRate;   // bit/s
    Mod mod;
};
std::span<const Waveform> waveforms();
const Waveform* waveform(int kHz, int wid);   // nullptr: not defined (WID 4 at 9 and 18 kHz, WID 13 above 3 kHz)
int bitsPerSymbol(Mod m);                     // 1 - 8; 0 for Walsh (Bandwidth::walshBits)

// ---- Interleavers: Tables D-XXXVII - D-XLVIII (frames, size, input bits) and D-LI - D-LXII (increment) ----
// Coded bit n goes to place (n * increment) mod bits; the places are sent from 0 up (D.5.3.3).
inline constexpr int kWid0FrameBits = 2;   // UNCERTAIN (4): a WID 0 "frame" is 2 bits (32 chips) in every bandwidth; a block has bits / walshBits channel symbols
struct Interleaver { int frames, bits, inputBits, increment; };
const Interleaver* interleaver(int kHz, int wid, Intl len);   // nullptr: not defined (WID 0 has no ultra short)

// ---- Mini-probes: Table D-XXI, base sequences Tables D-XXII - D-XXXVI ----
struct Probe { int length, base, shift; };   // the base repeated to length; the probe that marks the long interleaver boundary starts at base[shift]
std::span<const Probe> probes();
const Probe* probe(int length);              // nullptr: no such length
std::vector<cf32> probeBase(int baseLength, const TableOptions& o = {});                   // empty: no such base
std::vector<cf32> miniProbe(int length, bool boundary, const TableOptions& o = {});        // empty: no such length

// ---- Symbols: Tables D-III - D-VI (PSK), D-VII - D-X (QAM) ----
// The oldest bit is the most significant. A PSK symbol n is exp(j pi n / 4).
inline constexpr std::array<uint8_t, 2> kBpskSymbol = {0, 4};
inline constexpr std::array<uint8_t, 4> kQpskSymbol = {0, 2, 6, 4};
inline constexpr std::array<uint8_t, 8> kPsk8Symbol = {1, 0, 2, 3, 6, 7, 5, 4};
std::span<const cf32> constellation(Mod m);   // points by symbol number, as printed: 8 for every PSK, 16 / 32 / 64 / 256 for QAM; empty for Walsh
float unitPowerScale(Mod m);                  // times the printed points = mean power 1 (the printed QAM points have less)

// ---- Scrambling of data symbols: D.5.1.3, Figure D-6 (x^9 + x^4 + 1, period 511) ----
// The register starts at 1 in every data frame. Each symbol takes the rightmost bits, then the register shifts right that many times.
// PSK: 3 bits, (symbol + value) mod 8. QAM: as many bits as the symbol has, symbol XOR value.
struct DataScrambler {
    uint16_t reg = 1;
    int next(int bits) {
        const int v = reg & ((1 << bits) - 1);
        for (int i = 0; i < bits; i++) reg = (uint16_t)((reg >> 1) | (((reg ^ (reg >> 4)) & 1) << 8));
        return v;
    }
};

// ---- WID 0: scrambling D.5.1.4, Walsh sequences D.5.1.2.3 ----
// 2048 8PSK symbol numbers, added mod 8 to the Walsh chips; used in a circle and restarted at every interleaver block.
const std::array<uint8_t, 2048>& wid0Scrambling();
// The chips (0 or 4) of one channel symbol, unscrambled: 2 bits in 32 chips or 4 bits in 64; `last` marks the last symbol of an interleaver block.
std::vector<uint8_t> walshSymbol(int walshBits, int value, bool last);

// ---- Convolutional codes: D.5.3.2.1, D.5.3.2.2; bit n is the coefficient of x^n; the output of T1 goes first ----
struct ConvCode { int k; uint16_t t1, t2; };
inline constexpr ConvCode kCodeK7 = {7, 0133, 0171};
inline constexpr ConvCode kCodeK9 = {9, 0561, 0753};

// ---- Puncturing and repetition: Table D-L ----
// The T1 T2 pairs of the rate 1/2 code are repeated, then column c mod (pattern length) of the two rows says which of the pair is sent.
struct Puncture {
    Ratio rate;
    int repeat;
    std::string_view t1K7, t2K7, t1K9, t2K9;
};
std::span<const Puncture> punctures();
const Puncture* puncture(Ratio rate);   // nullptr: no such rate

// ---- Preamble: D.5.2.1 ----
// Scrambling of the sections, 8PSK symbol numbers (Tables D-XVIII, D-XIX, D-XX), added mod 8 to the Walsh chips of the channel symbol.
// UNCERTAIN (2): above 24 kHz a channel symbol is longer than these 256 entries and the standard does not say how they go on.
const std::array<uint8_t, 256>& fixedPn();
const std::array<uint8_t, 256>& countPn();
const std::array<uint8_t, 256>& widPn();
inline uint8_t tlcSymbol(int i) { return (uint8_t)((8 - fixedPn()[i & 255]) & 7); }   // D.5.2.1.2: the complex conjugate of the fixed sequence
inline constexpr int kPreambleWalsh[4][4] = {{0, 0, 0, 0}, {0, 4, 0, 4}, {0, 0, 4, 4}, {0, 4, 4, 0}};   // Table D-XIV, repeated to the symbol length
inline constexpr std::array<uint8_t, 9> kFixedDibits = {0, 0, 2, 1, 2, 1, 0, 2, 3};                     // D.5.2.1.3: the fixed section of a super-frame
inline constexpr uint8_t kFixedDibitSingle = 3;                                                          // the whole fixed section when M = 1 and it is short
std::array<uint8_t, 4> countDibits(int count);                 // D.5.2.1.3.1: c3 c2 c1 c0 for the downcount 0 - 31, with its parity
std::array<uint8_t, 5> widDibits(int wid, Intl len, int k);    // D.5.2.1.3.2, Tables D-XV - D-XVII: w4 w3 w2 w1 w0; k = 7 or 9

// ---- Performance targets: Table D-LXIV, long interleaver, SNR in the bandwidth of the waveform ----
struct SnrTarget {
    float awgnDb;
    float poorDb;      // ITU-R F.1487 mid-latitude disturbed; NaN: no requirement (WID 11 and 12)
    double poorBer;    // 1e-5 but for WID 10 at 24 kHz; AWGN is always 1e-5
};
SnrTarget snrTarget(int kHz, int wid);   // with the exceptions of single bandwidths; NaN: no such waveform

// ---- Static channels: Table D-LXV, paths of equal power, BER 1e-5 at 50 dB ----
struct StaticChannel { int kHz, wid, paths; float delayMs[4]; };
std::span<const StaticChannel> staticChannels();

}   // namespace dect2::wbhf
