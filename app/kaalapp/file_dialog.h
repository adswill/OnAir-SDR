// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal: the native "open audio file" panel. The formats are those AudioIn (FFmpeg) reads: wav, flac, mp3, m4a, ogg, aiff.
#pragma once
#include <string>

namespace kaalapp {

// Opens the system file panel; returns the chosen path, or "" when cancelled or when this platform has no panel (the typed path field stays).
std::string pickAudioFile();

}  // namespace kaalapp
