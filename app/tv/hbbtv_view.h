// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The channel's HbbTV application over its picture: the system's own web view (WebKit on macOS), transparent, so the picture shows through
// where the page has none. A page is loaded only when the user opens the application. It gets the objects a TV set offers (page_api in
// hbbtv_view.mm), no cookies are kept, and it reaches neither this computer nor its network (hbbtv_logic.h). It never gets the mouse or the
// keyboard: keys arrive through key() only. Where there is no web view, available() is false and the address opens in the web browser instead.
// All of it belongs to the main thread.
#pragma once
#include <string>

namespace hbbtv {

enum class Key { Red, Green, Yellow, Blue, Up, Down, Left, Right, Ok, Back, Digit0 };   // Digit0 + n

bool available();
void open(const std::string& url, const std::string& channel);   // public http and https addresses only (publicWebAddress); nothing in incognito
bool isOpen();
void place(float x, float y, float w, float h);   // where the picture is, in points from the top left of the main window; call it in every frame it is drawn
void endFrame();                                  // the page hides in a frame without place()
void key(Key k, int digit = 0);
void close();
std::string status();                             // "" while all is well, else why there is nothing to see

}  // namespace hbbtv
