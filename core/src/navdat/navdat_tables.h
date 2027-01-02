// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The printed tables of NAVDAT (navdat_tables.cpp).
#pragma once
#include <cstdint>

namespace dect2::navdat {

constexpr int kLdpcCodes = 24;
// Base matrix of a code (n, k): rows x cols entries, -1 an all-zero block, p the L x L identity turned right by p. The information columns come first.
struct LdpcBase { int n, k, rows, cols, L; const int16_t* m; };
extern const LdpcBase kLdpcBases[kLdpcCodes];

extern const int8_t kSync229[229], kSync115[115], kSync69[69], kSync23[23];
extern const int8_t kPilotSigns[38];

} // namespace dect2::navdat
