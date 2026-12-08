// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#pragma once
#include "dect2/sensors/subghz.h"

namespace dect2::subghz {

// The decode routine of a protocol number, empty when there is none.
DecodeFn builtinDecoder(unsigned num);

}  // namespace dect2::subghz
