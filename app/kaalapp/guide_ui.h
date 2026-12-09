// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal: the song guide on screen. Receive: progress of the song that is playing and the list of the next ones. Transmit: the option to send it.
// English only.
#pragma once
#include "dect2/kaalm/guide.h"
#include <string>

namespace kaalapp {

std::string guideClock(double seconds);   // "3:07", "1:02:03" for an hour or more; negative counts as 0
// Progress bar with "elapsed / total  -remaining", "Track N of M" and the "Up next" list (8 songs at most, with their lengths). Draws nothing when
// the station sends no guide.
void drawGuide(const dect2::kaalm::GuideView& g);
// The "Send the song guide" checkbox with its one-line explanation; true when it was changed.
bool drawGuideOptions(bool& sendGuide);

}  // namespace kaalapp
