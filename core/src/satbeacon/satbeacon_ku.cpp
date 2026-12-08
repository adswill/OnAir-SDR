// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Ku-band beacon frequencies as given by public satellite listing pages (none checked against an operator or regulator filing, so none is marked confirmed).
#include "dect2/satbeacon/satbeacon_decode.h"
#include <iterator>

namespace dect2 {

namespace {
constexpr const char* kListing = "public satellite listing pages";
const SbKnownBeacon kBeacons[] = {
    { 110.0, "BSAT-4a", 11702.9, "LHCP", false, kListing },
    { 110.0, "BSAT-4a", 11704.3, "LHCP", false, kListing },
    { 110.0, "BSAT-3b", 11707.1, "",     false, kListing },
    { 110.0, "BSAT-3c", 11707.5, "",     false, kListing },
};
} // namespace

const SbKnownBeacon* sbKnownBeacons(size_t& n) {
    n = std::size(kBeacons);
    return kBeacons;
}

} // namespace dect2
