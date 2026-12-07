// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Incognito: everything OnAir writes goes to a throwaway folder that is deleted when the program ends (at the next start after a crash).
#pragma once
#include <string>

namespace dect2::incognito {

// Call first in main, before any thread or file. Makes the throwaway folder, copies the settings and saved lists into it and points the
// environment (HOME, TMPDIR, XDG_*, APPDATA, DECT2_DATA_DIR ...) there. False with a reason when it cannot: the caller must then stop,
// or the user's own files would be written.
bool begin(std::string& error);
bool active();
std::string root();              // UTF-8; empty when not active
std::string userCodecFolder();   // the codec folder as it was before begin(): codecs stay readable from the real folder
void end();                      // deletes the folder (also runs by itself when the program exits)
void removeStale();              // deletes the folders left behind by incognito runs that crashed; those still running are kept

// May a file the user keeps (recording, picture, export) be written? False in incognito.
inline bool maySave() { return !active(); }

}  // namespace dect2::incognito
