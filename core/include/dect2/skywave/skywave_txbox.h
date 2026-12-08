// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
#pragma once
// The request the Skywave transmit box makes: every setting at its default, only what the user typed or picked filled in.
#include "dect2/tx/tx.h"
#include "dect2/tx/tx_params.h"
#include <string>

namespace dect2::skywave {

struct BoxInputs {
    std::string callsign, grid;          // the Skywave station's
    std::string text, dest, file;        // typed or picked; empty: the mode's demo content
    int audioSrc = 2;                    // 0 microphone, 1 file, 2 test tone
    double freqHz = 14100000;
};
// Which of the box's fields the mode has
struct BoxFields { bool text = false, dest = false, file = false, sound = false; };

BoxFields boxFields(const TxModeSpec& m);
TxRequest boxRequest(const TxModeSpec& m, const BoxInputs& in);

}  // namespace dect2::skywave
