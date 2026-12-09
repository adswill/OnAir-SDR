// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The unknown signal analyser of the Sub-GHz sensors mode: from the pulse and gap widths of a package that no decoder took
// it guesses the modulation, slices the bits with the engine's slicer and writes a flex decoder definition for the result.
#pragma once
#include "dect2/sensors/sensors_tel.h"
#include "dect2/sensors/subghz.h"

namespace dect2 { namespace sensors {

void analyse(const subghz::Package& p, SensorUnknown& out);

} } // namespace dect2::sensors
