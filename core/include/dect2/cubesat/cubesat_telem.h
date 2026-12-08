// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What a satellite frame says: the FUNcube family's realtime block, the GOMX-1 beacon A, or readable text in a beacon.
#pragma once
#include <cstdint>
#include <string>
#include <vector>

namespace dect2 {
namespace cubesat {

struct TelField {
    std::string group, name;
    double num = 0;
    bool numeric = false;
    std::string text;               // the value as shown, e.g. "8140 mV"
};
struct TelResult {
    std::string kind, satellite;
    std::vector<TelField> fields;
};

// framings that are not in cubesat_proto.h's Framing
constexpr int kFramingAo40 = 100, kFramingText = 101, kFramingCw = 102;

bool parseFuncube(const std::vector<uint8_t>& frame, TelResult& out);    // a 256 byte AO-40 FEC frame
bool parseGomx1(const std::vector<uint8_t>& csp, TelResult& out);        // a CSP packet, header included
// the longest readable run of the bytes, "" when there is nothing like a sentence in them
std::string beaconText(const std::vector<uint8_t>& info);
// picks the parser by framing and satellite; data: the whole frame, payload: without its protocol headers (may be empty)
bool parseTelemetry(int framing, const std::vector<uint8_t>& data, const std::vector<uint8_t>& payload, TelResult& out, int norad = 0);

} // namespace cubesat
} // namespace dect2
