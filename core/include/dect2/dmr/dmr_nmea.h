// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// NMEA 0183 position sentences ($--RMC / $--GGA) sent as plain text inside DMR short-data messages: some radios send GPS this way
// instead of Motorola LRRP. The caller sets src/dst/slot/time; these functions fill hasFix, lat, lon, speed and heading only.
#pragma once
#include "dect2/dmr/dmr_tel.h"
#include <cstddef>
#include <cstdint>

namespace dect2 {

// The first valid $xxRMC or $xxGGA sentence in the text
bool parseDmrNmea(const char* text, size_t size, DmrLocation& out);
// A "LOCN" text position (hemisphere letter, ddmm.mmmm, hemisphere letter, dddmm.mmmm) anywhere in the bytes
bool parseDmrLocn(const uint8_t* data, size_t size, DmrLocation& out);

}  // namespace dect2
