// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What a scan may change in a remembered channel (harvestScan). A scan that was stopped, or read a weak signal, knows less than the list does.
#pragma once
#include "../platform/platform.h"
#include <algorithm>
#include <string>

// the scanner's stand-in for a service whose name has not come: "service 101"
inline bool harvestPlaceholder(const std::string& name) {
    return name.size() > 8 && name.compare(0, 8, "service ") == 0 && name.find_first_not_of("0123456789", 8) == std::string::npos;
}

// Puts what the scan found into the remembered channel; true when that changed something worth saving. No name, or only a number, never
// replaces a known name, and with it the larger count of services stays; no services never replace a known count; a favourite keeps the name the user gave it.
inline bool harvestInto(plat::Channel& known, plat::Channel found) {
    if (found.name.empty() || harvestPlaceholder(found.name)) found.nServices = std::max(found.nServices, known.nServices);   // the list was not read to its end
    if (known.favourite) { found.name = known.name; found.favourite = true; }
    else if (found.name.empty() || (harvestPlaceholder(found.name) && !known.name.empty())) found.name = known.name;
    if (found.nServices == 0) found.nServices = known.nServices;   // a network's name can come without services
    if (found.name == known.name && found.nServices == known.nServices && found.mode == known.mode) return false;
    known = found;
    return true;
}
