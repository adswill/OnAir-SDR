// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal: the slot box of the Transmit tab (service name, callsign, now playing, song list) and the transport row.
#pragma once
#include "app_state.h"
#include "playlist_source.h"

namespace kaalapp {

// The song list of the voice and data mode (with Clear / Open list / Save list). Call inside the disabled-while-sending block.
void drawSlotEditor(AppState& s);
// Station name and callsign on one line; the songs (Add songs, Add folder, the list, Shuffle, Repeat); idx keys the per-box state (2 and 3 are the stations).
void drawStationFields(SlotConfig& c, int idx);
void drawSongs(SlotConfig& c, int idx, const PlaylistStatus* live, bool listFiles, float rows);
// A station of the Transmit tab: station name, callsign, songs (idx 0 or 1 is station A or B). live: the playing list's status, or null.
void drawStation(SlotConfig& c, int idx, const PlaylistStatus* live, float songRows);
// Current track, elapsed / total, next track, Previous and Skip. Call outside the disabled block: it works while sending.
void drawSlotTransport(AppState& s);

}  // namespace kaalapp
