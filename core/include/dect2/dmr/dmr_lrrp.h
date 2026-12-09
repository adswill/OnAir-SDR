// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Motorola LRRP (Location Request/Response Protocol): the GPS reports a DMR radio sends in unconfirmed-data IP packets.
// The payload is an IPv4 + UDP packet; the UDP payload is an LRRP (MBXML) document.
#pragma once
#include "dect2/dmr/dmr_tel.h"
#include <cstddef>
#include <cstdint>
#include <vector>

namespace dect2 {

// A complete IPv4 + UDP + LRRP packet holding a position (radius in metres, speed in m/s, heading in degrees)
std::vector<uint8_t> dmrLrrpEncode(double lat, double lon, double radiusM, bool hasSpeed, double speedMs, bool hasHeading, double headingDeg, uint16_t requestId = 1);
// A complete packet reporting that the radio has no position (result code 16)
std::vector<uint8_t> dmrLrrpEncodeNoFix(uint16_t requestId = 1);

// An IPv4/UDP/LRRP packet; fills a fix or a result code. False when it is not an LRRP report.
bool parseDmrLrrp(const uint8_t* data, size_t size, DmrLocation& out);
// The document behind a compressed IP/UDP header (data starts after the DPF/SAP and MFID octets); the document must end exactly at `size`.
bool parseDmrLrrpCompressed(const uint8_t* data, size_t size, DmrLocation& out);
// True when the IPv4 header is well formed and its checksum is right
bool dmrIpv4HeaderOk(const uint8_t* data, size_t size);

}  // namespace dect2
