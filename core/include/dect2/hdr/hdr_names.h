// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// MIME type hashes of the data services and their names. The names of program, data service and alert
// category codes are declared with the telemetry (hdr_tel.h).
#pragma once
#include <cstdint>

namespace dect2 { namespace hdr {

constexpr uint32_t kMimePrimaryImage = 0xBE4B7536, kMimeStationLogo = 0xD9C72536, kMimeHdc = 0x4DC66C5A, kMimeText = 0xBB492AAC;
constexpr uint32_t kMimeJpeg = 0x1E653E9C, kMimePng = 0x4F328CA0, kMimeTtnTraffic = 0xFF8422D7, kMimeTtnWeather = 0xEF042E96;
const char* mimeName(uint32_t mime);    // "" for an unknown hash

}}
