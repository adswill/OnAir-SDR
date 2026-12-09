// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal: the settings of the multi-station receiver (pure logic, no GUI), kept in the same "key=value" file as the other settings.
#pragma once
#include <map>
#include <string>

namespace kaalapp {

struct MultiSettings {
    bool multi = true;            // the multi-station decoder may be used at all
    bool multiAuto = true;        // "Find all stations": search the whole span for KAAL signals (off: one decoder, as before)
    int multiMax = 8;             // most stations decoded at once, 1 .. 8
    double multiRateMsps = 1.024; // radio sample rate while searching, 0.25 .. 2.4 Msps
    bool multiMonitorAll = false; // mix every locked station at reduced volume
    std::string lastCallsign;     // the last station listened to; selected again when it reappears
    bool useMulti() const { return multi && multiAuto; }
    void sanitize();
    void appendText(std::string& out) const;
    void parse(const std::map<std::string, std::string>& kv);
};

}  // namespace kaalapp
