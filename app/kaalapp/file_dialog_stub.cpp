// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "file_dialog.h"

namespace kaalapp {

// no native panels on this platform: the typed path fields are used
std::string pickAudioFile() { return ""; }
std::vector<std::string> pickAudioFiles() { return {}; }
std::string pickFolder() { return ""; }
std::string pickPlaylistToOpen() { return ""; }
std::string pickPlaylistToSave() { return ""; }

}  // namespace kaalapp
