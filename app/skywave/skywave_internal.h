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
struct Split {   // satellite working: the dial is the downlink, transmit goes to the uplink
    std::string id, mode;   // empty id: off
    double downHz = 0, upHz = 0, widthHz = 0;   // lower edges; width 0 for a single channel
};
struct State {
    sw::Setup setup;
    sw::Snapshot snap;
    bool loaded = false, demo = false, online = false, editStation = false, asked = false, declined = false;
    std::string selected, error;   // selected: a station id or a player callsign
    char filter[40] = {}, call[16] = {}, grid[8] = {}, chat[160] = {}, cwText[120] = {};
    int kind = 0, sort = 0, wpm = 18, txTab = 0;
    std::vector<LogLine> log;
    Split split;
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
// dialOffsetHz is from the transponder's lower edge; ignored for a single channel
void workSatellite(App& a, const sw::Station& sat, double dialOffsetHz, const std::string& mode);
double txHz(const App& a);           // the uplink while split, else the dial
void splitCheck(const App& a);       // the dial left the downlink: split off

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
void satellitesPanel(App& a);
}  // namespace skyui
