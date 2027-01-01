// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Whether the main window is shown, minimised or focused, and its size, without asking the window system every time. On X11 each of GLFW's answers is a
// question to the X server and a wait for the reply, and a picture asked about ten of them: an eighth of the window thread. The answers are kept until
// GLFW reports a change (size, focus, minimised) or a quarter of a second has passed. Everywhere else, and for other windows, GLFW is asked directly.
#pragma once

struct GLFWwindow;

namespace winstate {
void watch(GLFWwindow* window);      // createMainWindow: the window whose answers are kept; before ImGui's backend installs its callbacks
void changed();                      // the next question goes to the window system again
int attrib(GLFWwindow* window, int what);   // GLFW_VISIBLE, GLFW_ICONIFIED, GLFW_FOCUSED (others are passed on)
void size(GLFWwindow* window, int* w, int* h);
void framebufferSize(GLFWwindow* window, int* w, int* h);
}   // namespace winstate
