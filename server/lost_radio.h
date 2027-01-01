// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// When the headless server has to start a silent radio again itself. A HackRF and the native radios are reopened by the engine
// (engine_watch.cpp); a SoapySDR, Hamlib or sound-card radio is not.
#pragma once
#include "dect2/engine/engine.h"

namespace onair_server {

struct LostRadioTimer {
    double since = -1;   // when the loss was first seen, -1: none
    // true once the radio has stayed lost for 10 s and only a restart can bring it back
    bool due(bool lost, dect2::DeviceInfo::Kind kind, double now) {
        if (!lost || kind == dect2::DeviceInfo::HackRF || kind == dect2::DeviceInfo::Native) { since = -1; return false; }
        if (since < 0) since = now;
        if (now - since < 10) return false;
        since = -1;
        return true;
    }
};

} // namespace onair_server
