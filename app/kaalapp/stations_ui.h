// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal: the "Stations" strip under the waterfall (one card per KAAL station the multi-station receiver found) and the decode boxes drawn on
// the spectrum. stations_logic.cpp holds the pure parts (card order, ellipsis, box hit-testing); stations_ui.cpp draws.
#pragma once
#include "multi_rx.h"
#include <functional>
#include <string>
#include <vector>

struct ImDrawList;
struct ImVec2;
namespace gfx { struct Backend; }

namespace stationsui {

constexpr float kCardW = 232.f, kCardH = 98.f, kGap = 8.f;

// ---- pure logic ----
// The order the cards are shown in: by frequency, lowest first (stable, so cards do not jump around when the SNR changes). Returns indices.
std::vector<int> cardOrder(const std::vector<kaalapp::StationView>& v);
// text shortened with "..." so that measure(result) <= maxWidth (measure returns the width of a string); UTF-8 safe. The text itself when it fits.
std::string ellipsize(const std::string& text, float maxWidth, const std::function<float(const std::string&)>& measure);
// The width of a station's decode box on the spectrum.
double boxWidthHz(double bwHz);
// The id of the station whose box contains hz (the nearest centre when boxes overlap), or -1.
int hitStation(const std::vector<kaalapp::StationView>& v, double hz);
// Cards per row for a strip availW wide (at least 1), and rows for n cards.
int gridColumns(float availW, float cardW, float gap);
// How many stations are warm (decoding with audio ready): the "N stations ready" chip.
int warmCount(const std::vector<kaalapp::StationView>& v);
int gridRows(int n, int cols);
// "144.800 MHz"
std::string freqText(double hz);

// ---- drawing ----
// The decode boxes over a spectrum/waterfall area (top-left p, size w x total, spanning lo .. lo + spanHz).
void drawBoxes(ImDrawList* dl, const ImVec2& p, float w, float total, double lo, double spanHz, const std::vector<kaalapp::StationView>& v);

struct StripOut {
    int listenId = -1;   // the speaker button (or the card) was clicked
    int tuneId = -1;     // "Tune" was clicked: centre the box on this station
};
// The cards. height: the strip's height (vertical scroll when more rows than fit). dec: for the logos (may be null).
StripOut drawStrip(const std::vector<kaalapp::StationView>& v, kaalapp::MultiKaalDecoder* dec, gfx::Backend* backend, float height);
// Height of the strip for n cards in a window availW wide: one row's worth at least, never more than maxH.
float stripHeight(int n, float availW, float maxH);

}  // namespace stationsui
