// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#pragma once
#include <map>
#include <string>

// how often each hook of the test module was called, and the last label or kind it was given
std::map<std::string, int>& extSeen();
std::string& extLast();
