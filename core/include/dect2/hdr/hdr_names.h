// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// MIME type hashes of the data services and their names. The names of program, data service and alert
// category codes are declared with the telemetry (hdr_tel.h).
#pragma once
#include <cstdint>

namespace dect2 { namespace hdr {

constexpr uint32_t kMimePrimaryImage = 0xBE4B7536, kMimeStationLogo = 0xD9C72536, kMimeHdc = 0x4DC66C5A, kMimeText = 0xBB492AAC;
constexpr uint32_t kMimeJpeg = 0x1E653E9C, kMimePng = 0x4F328CA0, kMimeTtnTraffic = 0xFF8422D7, kMimeTtnWeather = 0xEF042E96;
constexpr uint32_t kMimeNavteqTraffic = 0x2D42AC3E, kMimeHereTpeg = 0x82F03DFC, kMimeHereImages = 0xB7F03DFC, kMimeHdTmc = 0xEECB55B6;
constexpr uint32_t kMimeTtnTpeg1 = 0xB39EBEB2, kMimeTtnTpeg2 = 0x4EB03469, kMimeTtnTpeg3 = 0x52103469;
const char* mimeName(uint32_t mime);    // "" for an unknown hash

}}
