// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A source check of code that needs the whole interface to run: what runs for every receiver in every frame keeps no function-level memory (two
// receivers would undo each other's settings) and pushes volume and mute; a screen asks the receiver of the station on show.
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include "../common/test_util.h"

static std::string source(const char* file) {
    std::ifstream f(std::string(DECT2_SOURCE_DIR "/app/") + file, std::ios::binary);
    std::stringstream ss; ss << f.rdbuf();
    return ss.str();
}
// one function, from its head to the brace in the first column
static std::string body(const std::string& src, const char* head) {
    const size_t a = src.find(head);
    if (a == std::string::npos) return "";
    const size_t e = src.find("\n}", a);
    return src.substr(a, e == std::string::npos ? e : e - a);
}
static bool has(const std::string& s, const char* what) { return s.find(what) != std::string::npos; }

int main() {
    const std::string wide = body(source("panels/modeui.cpp"), "void wideSync(App& a) {");
    CHECK(has(wide, "wideSyncStep(") && !has(wide, "static "), "wideSync keeps one memory for all receivers");
    const std::string fm = body(source("fm/fm_ui.cpp"), "void fmHistory(App& a) {");
    CHECK(has(fm, "a.fmSent") && !has(fm, "static "), "fmHistory keeps one memory for all receivers");
    const std::string tick = body(source("ui/draw_ui.cpp"), "static void tickReceiver(App& a) {");
    CHECK(has(tick, "wideSync(a);") && has(tick, "soundSync(a);"), "volume and mute are not pushed for every receiver");
    const std::string drm = source("drm/drm_ui.cpp");
    for (const char* f : {"drm().selectService(", "drm().hasJournaline(", "drm().journaline("})
        CHECK(!drm.empty() && !has(drm, f), "the DRM screen uses the single receiver, which is idle with Whole span on: %s", f);
    const std::string map = source("map/map_ui.cpp");
    CHECK(has(map, "markersFromAprs(S.packetWide)") && has(map, "markersFromDmr(S.dmrWide)"), "the map reads APRS or DMR from the single receiver only");
    return testSummary("receiver_wiring");
}
