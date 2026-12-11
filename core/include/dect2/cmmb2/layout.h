// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Where things go: pilots, data carriers, IFFT bins, transmission indication, scrambler, sync and identification
// sequences, constellations (GY/T 220.1-2006 clauses 4.3 and 5.4 to 5.7).
#pragma once
#include "dect2/cmmb2/params.h"
#include <complex>
#include <vector>

namespace dect2::cmmb2 {

using Cplx = std::complex<float>;

// Active carriers are numbered 0 .. N_V - 1, OFDM symbols 0 .. 52 within the slot.
std::vector<int> continualPilots(Bandwidth b);                     // table 5, ascending
std::vector<int> scatteredPilots(Bandwidth b, int symbol);         // clause 5.5.2, ascending
std::vector<int> dataCarriers(Bandwidth b, int symbol);            // the rest, ascending
constexpr float kScatteredPilotValue = 1.0f;                       // 1 + 0j, before scrambling

// The IFFT (or FFT) bin of an active carrier, equations 19 and 20. Bin 0 is never used.
int carrierBin(Bandwidth b, int carrier);
// The bin that carries bit k of the sync PN sequence (equations 7, 8) or of the TxID sequence (equations 3, 4).
// Both are sent as 1 - 2 x bit, on the real axis.
int syncBin(Bandwidth b, int k);
int txIdBin(Bandwidth b, int k);

// Transmission indication (table 7): 16 bits, bit k of the word is indication bit k.
struct TransmissionInfo {
    int slot = 0;                       // 0 .. 39; its most significant of six bits is indication bit 0
    bool interleaverStart = false;      // bit 6: a byte interleaver block starts in this slot
    bool configToggle = false;          // bit 7: inverted one frame ahead of a configuration change
    uint16_t reserved = 0;              // bits 8 .. 15, as received
};
uint16_t packTransmissionInfo(const TransmissionInfo& t);
TransmissionInfo unpackTransmissionInfo(uint16_t word);
// Table 6: the continual pilots that carry indication bit k (four at 8 MHz, one at 2 MHz). All other continual
// pilots carry bit 0. A continual pilot bit is sent as a BPSK point (mapSymbol).
std::vector<int> transmissionInfoCarriers(Bandwidth b, int k);

// Constellations of figures 11 to 13. Bit j of value is the j-th bit of the group in stream order (b0 first).
Cplx mapSymbol(Modulation m, unsigned value);

// The sync signal's PN sequence (figure 5), numerology(b).syncPnLen bits.
std::vector<uint8_t> syncPn(Bandwidth b);
// Transmitter identification sequence 0 .. 255, numerology(b).txIdBits bits.
std::vector<uint8_t> txIdSequence(Bandwidth b, int index);

// Table 8, bit 11 = the leftmost stage of figure 15. As printed, options 2 and 5 are equal, and so are 3 and 7.
uint16_t scramblerSeed(int option);
// The scrambling factors of one slot, 53 x N_V values: carrier i of symbol n is multiplied by [n * N_V + i].
std::vector<Cplx> scramblerSequence(Bandwidth b, int seedOption);

}  // namespace dect2::cmmb2
