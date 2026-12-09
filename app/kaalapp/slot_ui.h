// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal: the slot box of the Transmit tab (service name, callsign, now playing, song list) and the transport row.
#pragma once
#include "app_state.h"

namespace kaalapp {

// The slots: A always, B only when the engine has it (kSlotBAvailable); otherwise B shows one disabled line. Call inside the disabled-while-sending block.
void drawSlotEditor(AppState& s);
// Current track, elapsed / total, next track, Previous and Skip. Call outside the disabled block: it works while sending.
void drawSlotTransport(AppState& s);

}  // namespace kaalapp
