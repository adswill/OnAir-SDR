// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Where device decoders are listed against their protocol numbers.
#include "decoders.h"

namespace dect2::subghz {

DecodeFn builtinDecoder(unsigned num) {
    switch (num) {
    default: return {};
    }
}

}  // namespace dect2::subghz
