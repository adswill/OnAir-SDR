// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal: everything the window shows and edits, in one place. The panels (ui.cpp, rx_panel.cpp) get it by reference.
#pragma once
#include "settings.h"
#include "tx_runner.h"
#include <string>

namespace gfx { struct Backend; }

namespace kaalapp {

struct AppState {
    Settings settings;          // saved to <configDir()>/settings.txt whenever it changes (ui.cpp)
    TxRunner tx;
    std::string message;        // the last thing worth telling the user (an error from Start)
    std::string rxNote;         // for the receive worker
    int startTab = -1;          // --tab N: open on tab N (0 Transmit, 1 SimTX link, 2 Receive, 3 Settings), for screenshots
    gfx::Backend* backend = nullptr;   // the window's graphics backend (picture thumbnails); null in tests
    bool expandAll = false;     // --expand: every collapsed section starts open (screenshots, the ID test)
    bool mute = false;          // --mute: the audio input is never opened (no microphone, no file sound)
    bool live = false;          // set by a panel while its picture changes by itself (a receiver is connected, a broadcast runs): main.cpp then draws at the display rate, else about 10 times a second
};

}  // namespace kaalapp
