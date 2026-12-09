// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Chinese UI font subsets for all desktop platforms (Noto Sans CJK SC, SIL OFL 1.1). Other languages keep the system
// fallbacks. Noto Sans Hebrew is merged as well, for the Hebrew text of pager messages.
#pragma once
#include "imgui.h"
#include <cstdint>
#include <vector>

namespace cjk {

enum Weight { Regular, Bold };

// With the interface language Chinese: keep the base Latin font from drawing CJK, Hangul and fullwidth forms.
void configureBase(ImFontConfig& config);
// Merges Hebrew into font, and for Chinese the bundled Chinese face of this weight.
void merge(ImGuiIO& io, ImFont* font, Weight weight = Regular);
// The bundled Regular face as OpenType bytes (the CP16 mode draws it at 16 dots); empty when it cannot be unpacked.
std::vector<uint8_t> regularFontData();

} // namespace cjk
