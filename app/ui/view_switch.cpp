// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "view_switch.h"

View currentView() {
    bool& tx = txViewFlag();
    bool& ham = hamViewFlag();
    bool& scan = scanViewFlag();
    bool& sky = skyViewFlag();
    if (tx) { ham = scan = sky = false; return View::Tx; }
    if (ham) { scan = sky = false; return View::Ham; }
    if (scan) { sky = false; return View::Scan; }
    return sky ? View::Sky : View::Rx;
}

void setView(View v) {
    txViewFlag() = v == View::Tx;
    hamViewFlag() = v == View::Ham;
    scanViewFlag() = v == View::Scan;
    skyViewFlag() = v == View::Sky;
}
