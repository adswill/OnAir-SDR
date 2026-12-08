// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The desktop app's hooks for the optional extension module (dect2/ext/extension.h). Without one every call is an empty inline function.
#pragma once
#include <string>

struct App;
namespace dect2::watchlist { class Watcher; }

namespace ext {

#ifdef ONAIR_HAS_EXT
void start(App& a);
void tick(App& a);
void shutdown();
bool hasTopBar();              // false also when the module has nothing to show this frame
void topBar();
const char* settingsTitle();   // null: no Settings entry
void settingsPanel();
void pictureSaved(const std::string& path, const std::string& source);
void exportWritten(const std::string& path, const std::string& kind);   // only shareable kinds reach the module
void watchWatchlist(dect2::watchlist::Watcher& w);
void updateNotice();           // draws the module's notice in the Updates popup
#else
inline void start(App&) {}
inline void tick(App&) {}
inline void shutdown() {}
inline bool hasTopBar() { return false; }
inline void topBar() {}
inline const char* settingsTitle() { return nullptr; }
inline void settingsPanel() {}
inline void pictureSaved(const std::string&, const std::string&) {}
inline void exportWritten(const std::string&, const std::string&) {}
inline void watchWatchlist(dect2::watchlist::Watcher&) {}
inline void updateNotice() {}
#endif

}  // namespace ext
