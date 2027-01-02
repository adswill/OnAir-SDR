// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The Direct3D 11 back end of Windows with Intel graphics (gfx_d3d11.cpp, #783)
#pragma once
#include "gfx.h"

namespace gfx {
bool d3d11Wanted();                          // asked once, before the window is made: this computer draws with Direct3D 11
Backend* createD3d11(GLFWwindow* window);    // for a window made without an OpenGL context; null when it cannot draw there
}
