// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Reed-Solomon of UAT (RTCA DO-282): GF(256) with x^8 + x^7 + x^2 + x + 1 (0x187), generator roots alpha^120 upwards.
// Short ADS-B RS(30,18), long ADS-B RS(48,34), ground uplink RS(92,72) per block (six blocks, byte interleaved).
// Code words are data then parity; erasure positions are byte indices into the code word.
#pragma once
#include <cstdint>

// Builds the code tables (also done on first use).
void init_fec();

// Writes the parity of a data block: 18 bytes -> 12 (short), 34 -> 14 (long), 72 -> 20 (uplink block).
// Returns the number of parity bytes, 0 for any other data length.
int uat_fec_parity(const uint8_t* data, int dataBytes, uint8_t* parity);

// `to` holds UAT_LONG_FRAME_BYTES received bytes. Returns 2 (long frame) or 1 (short frame) with the frame corrected in place
// and *rs_errors = bytes corrected, or -1 with `to` unchanged. A short frame has payload type 0, a long one has not.
int correct_adsb_frame(uint8_t* to, int* rs_errors);
int correct_adsb_frame_eras(uint8_t* to, const int* erasLong, int nLong, const int* erasShort, int nShort, int* rs_errors);

// One de-interleaved uplink block of 92 bytes, corrected in place. Returns the bytes corrected (erasures included) or -1, block unchanged.
int correct_uplink_block_eras(uint8_t* block, const int* eras, int n);
