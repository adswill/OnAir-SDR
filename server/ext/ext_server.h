// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-server's hooks for the optional extension module (dect2/ext/extension.h). Without one every call is an empty inline function.
#pragma once
#include <string>

namespace serverext {

#ifdef ONAIR_HAS_EXT
int command(int argc, char** argv, const std::string& configDir, const std::string& version);   // -1: not the module's command
void start(const std::string& configDir, const std::string& version);
void stop();
#else
inline int command(int, char**, const std::string&, const std::string&) { return -1; }
inline void start(const std::string&, const std::string&) {}
inline void stop() {}
#endif

}  // namespace serverext
