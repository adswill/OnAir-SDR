// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Systems without a web view inside the window: the channel's application opens in the web browser
#include "hbbtv_view.h"
#include "hbbtv_logic.h"
#include "dect2/engine/updater.h"
#include "dect2/net/netgate.h"

namespace hbbtv {
bool available() { return false; }
void open(const std::string& url, const std::string&) { if (publicWebAddress(url) && dect2::netgate::programAllowed()) dect2::openUrl(url); }
bool isOpen() { return false; }
void place(float, float, float, float) {}
void endFrame() {}
void key(Key, int) {}
void close() {}
std::string status() { return {}; }

Viewer& systemViewer() {
    struct V : Viewer {
        void open(const std::string& url, const std::string& channel) override { hbbtv::open(url, channel); }
        bool isOpen() const override { return false; }
        void close() override {}
    };
    static V v;
    return v;
}
}  // namespace hbbtv
