// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// CMMB broadcasting channel, GY/T 220.1-2006: constants, channel parameters and what follows from them.
#pragma once
#include <cstdint>

namespace dect2::cmmb2 {

enum class Bandwidth { Mhz8, Mhz2 };
enum class Modulation { Bpsk, Qpsk, Qam16 };
enum class LdpcRate { Half, ThreeQuarters };
enum class RsCode { K240, K224, K192, K176 };          // RS(240,K), clause 5.1
enum class InterleaverMode { One, Two, Three };        // byte interleaver, table 2

constexpr int kSlotsPerFrame = 40;                     // a frame lasts 1 s, clause 4.3.1
constexpr int kSymbolsPerSlot = 53;
constexpr int kControlSlot = 0;                        // the control logical channel, clause 4.2
constexpr int kRsN = 240;
constexpr int kRsFieldPoly = 0x11D;                    // x^8 + x^4 + x^3 + x^2 + 1
constexpr int kLdpcN = 9216;
constexpr int kTxIdCount = 256;                        // 0..127 region (even slots), 128..255 transmitter (odd slots)
constexpr int kScramblerSeedCount = 8;

// Fixed parameters of the control logical channel (clause 4.2).
constexpr Modulation kControlModulation = Modulation::Bpsk;
constexpr LdpcRate kControlRate = LdpcRate::Half;
constexpr RsCode kControlRs = RsCode::K240;
constexpr int kControlScramblerSeed = 0;

// Everything that depends on the bandwidth. Lengths are in samples at sampleRate.
// A slot is: TxID segment, one segment with both sync signals, 53 OFDM symbols. Every segment is
// [guard][cyclic prefix][body][guard]; the last guard of a segment overlaps the first of the next (clause 4.3.4),
// so a segment advances by guard + prefix + body.
struct Numerology {
    int sampleRate;                       // fftSize x 2.44140625 kHz
    int fftSize, cpLen, guardLen;         // OFDM symbol
    int activeCarriers;                   // N_V
    int syncFft, syncPnLen;               // one sync signal and the PN bits it carries
    int txIdFft, txIdCpLen, txIdBits;
    int continualPilots, scatteredPerSymbol;
    int dataPerSymbol;                    // activeCarriers less the pilots
    int dataPerSlot, usedPerSlot;         // data carriers, and the first of them that carry symbols (the rest are 0)
    int bitInterleaverRows, bitInterleaverCols;   // table 4: written by rows, read by columns
    int slotSamples;

    constexpr int txIdStep() const { return guardLen + txIdCpLen + txIdFft; }
    constexpr int syncStep() const { return guardLen + 2 * syncFft; }
    constexpr int symbolStep() const { return guardLen + cpLen + fftSize; }
    // Offsets from the start of the slot to where each segment's first guard begins.
    constexpr int syncOffset() const { return txIdStep(); }
    constexpr int symbolOffset(int n) const { return txIdStep() + syncStep() + n * symbolStep(); }
};

constexpr Numerology kNumerology8 = {10000000, 4096, 512, 24, 3076, 2048, 1536, 256, 104, 191, 82, 384, 2610, 138330, 138240, 384, 360, 250000};
constexpr Numerology kNumerology2 = {2500000, 1024, 128, 6, 628, 512, 314, 64, 26, 37, 28, 78, 522, 27666, 27648, 192, 144, 62500};

constexpr const Numerology& numerology(Bandwidth b) { return b == Bandwidth::Mhz8 ? kNumerology8 : kNumerology2; }

constexpr int bitsPerSymbol(Modulation m) { return m == Modulation::Bpsk ? 1 : m == Modulation::Qpsk ? 2 : 4; }
constexpr int ldpcInfoBits(LdpcRate r) { return r == LdpcRate::Half ? 4608 : 6912; }
constexpr int ldpcParityBits(LdpcRate r) { return kLdpcN - ldpcInfoBits(r); }
constexpr int ldpcRowWeight(LdpcRate r) { return r == LdpcRate::Half ? 6 : 12; }
constexpr int rsDataBytes(RsCode c) { return c == RsCode::K240 ? 240 : c == RsCode::K224 ? 224 : c == RsCode::K192 ? 192 : 176; }

// Rows M_I of the byte interleaver (table 2). Its 240 columns are the bytes of the RS code words.
constexpr int byteInterleaverRows(Bandwidth b, LdpcRate r, InterleaverMode m) {
    return (b == Bandwidth::Mhz8 ? 72 : 36) * (r == LdpcRate::Half ? 2 : 3) / 2 * (1 << static_cast<int>(m));
}
// At 2 MHz the mode is fixed by the constellation: one for BPSK, two for QPSK, three for 16QAM (clause 5.1).
// At 8 MHz 16QAM cannot use mode one: that block would fill half a slot, and a block fills whole slots.
constexpr bool interleaverModeAllowed(Bandwidth b, Modulation m, InterleaverMode i) {
    return b == Bandwidth::Mhz2 ? static_cast<int>(i) == static_cast<int>(m) : !(m == Modulation::Qam16 && i == InterleaverMode::One);
}
constexpr int ldpcBlocksPerSlot(Bandwidth b, Modulation m) { return numerology(b).usedPerSlot * bitsPerSymbol(m) / kLdpcN; }
// Whole slots that one byte interleaver block fills.
constexpr int byteInterleaverSlots(Bandwidth b, Modulation m, LdpcRate r, InterleaverMode i) {
    return byteInterleaverRows(b, r, i) * kRsN * 8 / (ldpcBlocksPerSlot(b, m) * ldpcInfoBits(r));
}
// Useful bits that one slot carries after both codes, on average (annex E). Not a whole number at 2 MHz.
constexpr double slotPayloadBits(Bandwidth b, Modulation m, LdpcRate r, RsCode c) {
    return static_cast<double>(ldpcBlocksPerSlot(b, m) * ldpcInfoBits(r)) * rsDataBytes(c) / kRsN;
}

}  // namespace dect2::cmmb2
