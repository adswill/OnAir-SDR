// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Automatic receiver settings for a tracked satellite, worked out from its transmitters in the table of cubesat_db.h (SatNOGS DB, CC-BY-SA 4.0,
// credit SatNOGS DB contributors): modulation and baud rate from the entry, the framing from its SatNOGS mode name and description. Where the
// entry names no framing, every framing the receiver has for that modulation and baud rate is tried, and only frames that pass their checksum
// or error correction count.
#pragma once
#include "cubesat_db.h"
#include "cubesat_proto.h"
#include <string>
#include <vector>

namespace dect2 {
namespace cubesat {

// The table entries of one satellite, in table order
std::vector<const TxEntry*> txFor(int norad);
// Whether CubesatReceiver can demodulate the entry: AFSK at 1200 or 4800 baud, FSK / GMSK at 600 .. 19200 baud, no framing without a decoder
bool receiverDecodes(const TxEntry& t);
// The framing the entry names (cubesat::Framing), -1 if it names none
int statedFraming(const TxEntry& t);
// What the receiver looks for: the stated framing, else all that fit the modulation and baud rate. Empty: the receiver cannot decode the entry
std::vector<int> txFramings(const TxEntry& t);
// FSK / GMSK entries that may carry AX.25 without the G3RUH scrambler (AX.25 named without G3RUH, or no framing named)
bool maybeUnscrambledAx25(const TxEntry& t);
// The Mobitex form (cubesat_more.h MobitexVariant): BEESAT-1 and BEESAT-9 have their own
int mobitexVariantFor(const TxEntry& t);
// The telemetry reading the frames get: "GOMX-1", "AX.25 header", "CSP header" or ""
std::string fieldDecoderFor(const TxEntry& t);
// The receivable transmitter of the satellite nearest dialHz (0: the first), nullptr if it has none
const TxEntry* chooseTx(int norad, double dialHz);
// "USP, GMSK 4800 baud, 437.625 MHz (field decoder: AX.25 header)"
std::string describeTx(const TxEntry& t);

} // namespace cubesat
} // namespace dect2
