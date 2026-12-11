// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The Layer 2 transfer frame (SY_IDD_1014s, section 5.2): one L2 PDU per Layer 1 frame of a logical channel, made of payload bytes with
// the header sequence (PCI) spread through them one bit at a time. The PCI says which kinds of content the PDU holds.
#pragma once
#include <cstdint>
#include <vector>

namespace dect2 { namespace hdr {

// The defined header sequences (table 5-3), h0 in bit 23. "Opp" means opportunistic data, "Fixed" fixed data.
constexpr uint32_t kPciAudio = 0x38D8D3, kPciAudioOpp = 0xCE3634, kPciAudioFixed = 0xE3634C,
                   kPciAudioFixedOpp = 0x8D8D33, kPciFixed = 0x3634CE;

// Where the header bits sit in a frame of a given length (table 5-4)
struct PciLayout {
    int first = 0;     // index of h0
    int step = 0;      // from one header bit to the next
    int count = 0;     // header bits carried: 24, 23 or 22
};
bool pciLayout(int frameBits, PciLayout& l);    // false when the frame is too short to hold a header
int pduBytes(int frameBits);                    // whole payload bytes in a frame, 0 when there is no header

// bits: one per element, frameBits of them, in the order Layer 1 carries them (before scrambling / after descrambling).
// Bytes go least significant bit first; payload bits that do not make a whole byte are zero at the end.
void packTransfer(const std::vector<uint8_t>& pdu, uint32_t pci, int frameBits, uint8_t* bits);
bool unpackTransfer(const uint8_t* bits, int frameBits, std::vector<uint8_t>& pdu, uint32_t& pci);   // pci: unused low bits are 0

// The defined sequence closest to a received one over its first `count` bits. Returns the bit errors, or -1 when none is close enough.
int matchPci(uint32_t received, int count, uint32_t& sequence);

}} // namespace dect2::hdr
