// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The mode a preset is for. Its key is a protocol entry ("ft8"), a receiver ("hfdig", "adsb") or one of the TV, DAB and FM keys
// (presetsapp::modeKey). No app types here, so tests/presets can drive it.
#pragma once
#include <string>
#include "dect2/engine/retired_modes.h"

namespace presetsapp {

// the preset belongs to the mode on screen: its receiver key, or the protocol entry selected ("" without one)
inline bool presetFits(const std::string& presetMode, const std::string& modeKey, const std::string& subId) {
    const std::string m = dect2::liveModeId(presetMode);
    return m == modeKey || (!subId.empty() && m == subId);
}

// the family of the keys that are no receiver id; tvStd is the DVB standard (0 auto, 1 DVB-T2, 2 DVB-T), -1 for the others
inline bool plainModeKey(const std::string& key, int& family, int& tvStd) {
    static const struct { const char* key; int family, tvStd; } k[] = {
        {"mode0", 0, 0}, {"dvbt2", 0, 1}, {"dvbt", 0, 2}, {"atsc", 1, -1}, {"dab", 2, -1}, {"atsc3", 3, -1}, {"isdbt", 4, -1}, {"fm", 5, -1}};
    for (const auto& e : k) if (key == e.key) { family = e.family; tvStd = e.tvStd; return true; }
    return false;
}

}  // namespace presetsapp
