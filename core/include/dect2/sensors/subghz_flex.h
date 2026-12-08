// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// User defined decoders written as text: "n=doorbell,m=OOK_PWM,s=400,l=800,r=7000,match={24}0xa9878c,repeats>=3".
#pragma once
#include "dect2/sensors/subghz.h"

namespace dect2::subghz {

// Builds a decoder from a comma separated list of key=value items. Returns false and sets error (when given) on a bad spec; out is then
// untouched. Safe to call from any thread.
bool makeFlex(const std::string& spec, Device& out, std::string* error = nullptr);

}  // namespace dect2::subghz
