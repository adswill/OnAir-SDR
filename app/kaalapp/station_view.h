// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal: one station as the Receive page and the overview show it (a box on the spectrum, a row of the list).
#pragma once
#include "auto_rx.h"
#include <string>
#include <vector>

namespace kaalapp {

struct StationView {
    int id = 0;
    double freqHz = 0, bwHz = 0;
    float snrDb = 0;
    int state = 0;             // 1 searching, 2 locked
    bool selected = false;
    std::string name, callsign, grid, text;   // name: "KAAL 144.800 MHz" until the callsign is known, or what setName gave
    std::string kind;          // what the station carries: "Music", "Voice and data" or "" while unknown (only with the auto receiver per station)
    int logoSerial = 0;        // changes when setLogo is called
    bool warm = false;         // decoding with its audio ready: selecting it is heard at once
    std::vector<AutoStationTab> channels;   // every channel (slot) of this station's signal: name, now playing, guide; filled for warm stations
    int slot = 0;              // the channel of this station that is playing
};

}  // namespace kaalapp
