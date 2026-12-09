// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal: the native "open picture" panel (png, jpg, jpeg, bmp, gif), next to pickAudioFile() in file_dialog.h.
#pragma once
#include <string>

namespace kaalapp {

// Returns the chosen path, or "" when cancelled or when this platform has no panel.
std::string pickImageFile();

}  // namespace kaalapp
