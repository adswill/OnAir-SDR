// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The channel's HbbTV application in the interface: the button and the remote control in the TV player, the page over the picture, the keys.
// There is one page in the program; it belongs to the receiver on screen. Main thread.
#pragma once
#include "imgui.h"

struct App;

namespace hbbtv {

void keysFrame();                              // right after ImGui::NewFrame(): while a page is over the picture, the remote's keys go to it only
void receiverFrame(::App& a);                    // every frame, the receiver on screen, before its picture: closes the page when the channel changes
bool offered(::App& a);                          // the channel on screen carries an application, or one is open: there is something to draw in controls()
void controls(::App& a);                         // the button, or the remote control while the page is open
void pictureShown(::App& a, ImVec2 box);         // the TV picture was drawn in this box from the cursor on
void frameEnd();                               // before ImGui::Render(): puts the page over the picture, or hides it

}  // namespace hbbtv
