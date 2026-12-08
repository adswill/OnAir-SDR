// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Unknown signal analyser: from the pulse and gap widths of a package that no decoder took it guesses the modulation,
// slices the bits with rtl_433's own slicers and writes a flex decoder definition for the result.
#pragma once
#include <string>
#include <vector>

extern "C" {
#include "pulse_data.h"
}

namespace r433tool {

struct Unknown {
    int pulses = 0;
    double durationMs = 0;
    std::string guess;               // modulation guess in words
    std::string flexSpec;            // a flex decoder definition for this signal
    std::string bits;                // the bit rows as 0/1 text, rows separated by newlines
    std::string hex;                 // the same rows in hex
    std::string widths;              // pulse and gap widths in microseconds
    std::vector<float> pulseUs, gapUs;
    double shortUs = 0, longUs = 0, gapLimitUs = 0, resetUs = 0;
    std::string modName;             // PWM, PPM, Manchester, PCM
};

void analyse(const pulse_data_t* p, bool fsk, Unknown& out);

} // namespace r433tool
