// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 OnAir contributors

#pragma once
#include "dect2/rclink/rc_proto.h"

namespace dect2::rclink {

// Pre-release wire formats, distinct from the numbered OTA generations.
inline constexpr int kElrsR9 = -1;
inline constexpr int kElrsAddressed = 1;

// v0.21 uses a different UID derivation, sync word, header and CRC.
ElrsLink elrs021Link(const std::string& phrase);
Decoded elrs021Parse(const uint8_t* bytes, ElrsLink& link);

} // namespace dect2::rclink
