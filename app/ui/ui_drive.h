// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The click-through test (docs/UI-DRIVE.md): the real app, driven with its own mouse and keyboard input. On only when the
// environment variable DECT2_UIDRIVE names a scenario (tools/ui_drive.sh sets it up with a throw-away profile); otherwise
// every call below does nothing.
#pragma once

struct App;
struct GLFWwindow;

namespace uidrive {

bool wanted();                            // DECT2_UIDRIVE is set
bool active();                            // the script runs
void start(App& a);                       // after start-up: choose the interface, start the script
void input();                             // between the GLFW back end's NewFrame and ImGui::NewFrame: the script's mouse and keys
void frameEnd(App& a, GLFWwindow* w);     // after ImGui::Render and the screen reader tree: run the script to its next wait
void tagMode(int modeIndex);              // right after a mode row or tile: the last item is the row of kModes[modeIndex]
int exitCode();                           // 0, or 5 when the script found something that does not work

}  // namespace uidrive
