// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#pragma once
#include "../app.h"
#include "skywave_view.h"
#include "dect2/skywave/skywave_client.h"
#include <string>
#include <vector>

namespace skyui {
namespace sw = dect2::skywave;

struct LogLine { std::string time, text; };
struct State {
    sw::Setup setup;
    sw::Snapshot snap;
    bool loaded = false, demo = false, online = false, editStation = false, asked = false, declined = false;
    std::string selected, error;   // selected: a station id or a player callsign
    char filter[40] = {}, call[16] = {}, grid[8] = {}, chat[160] = {}, cwText[120] = {};
    int kind = 0, sort = 0, wpm = 18, txTab = 0;
    std::vector<LogLine> log;
};
State& st();

// skywave_session.cpp
void load();
void save();
bool engineHere();
bool goOnAir(App& a);
void openInRx(App& a);               // the main receiver, on the Skywave radio
void setSite(const std::string& id);
const sw::Site* site();
void tune(App& a, double hz, const std::string& mode);
double dialHz(const App& a);
void addLog(const std::string& text);
void fillDemo(App& a);

// skywave_tx.cpp
bool transmitting();
void pttHold(App& a, bool down);      // microphone, upper sideband
void keyHold(App& a, bool down);      // straight key
void sendCw(App& a, const std::string& text);
void stopTx();
void txPump(App& a);

// skywave_panels.cpp
void stationsPanel(App& a);
void mapPanel(App& a, ImVec2 size);
void skyConditions();
void txPanelBox(App& a);
void chatAndLog();
}  // namespace skyui
