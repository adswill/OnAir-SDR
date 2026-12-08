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
struct KeptContact { sw::Contact c; bool keep = true; };   // keep false: heard in incognito, never written
struct Split {   // satellite working: the dial is the downlink, transmit goes to the uplink
    std::string id, mode;   // empty id: off
    double downHz = 0, upHz = 0, widthHz = 0;   // lower edges; width 0 for a single channel
};
struct State {
    sw::Setup setup;
    sw::Snapshot snap;
    bool loaded = false, demo = false, online = false, editStation = false, asked = false;
    bool generated = false;    // the callsign was made up here
    bool pickStation = false;  // no remembered dial: tune the strongest broadcast station once the list is there
    bool retried = false;      // the one automatic restart of a dead link is used up
    int callTries = 0;         // new callsigns made because one was taken
    double callTriedAt = 0, deadSince = 0, noticeUntil = 0;
    uint64_t noticeSeq = 0;
    std::string notice;
    sw::Setup edit;            // the station form works on a copy
    std::string selected, error;   // selected: a station id or a player callsign
    char filter[40] = {}, call[16] = {}, grid[8] = {}, chat[160] = {}, cwText[120] = {};
    int kind = 0, sort = 0, wpm = 18, txTab = 0;
    std::vector<LogLine> log;
    std::vector<KeptContact> contacts;   // newest last, at most 200, kept across restarts
    Split split;
    double followHz = 0;       // the dial as the Doppler follower last set it; 0: not following
};
State& st();

// skywave_session.cpp
void load();
void save();
bool engineHere();
bool goOnAir(App& a);
void connectSky(App& a);             // one click: fill in what is missing, then on air
void reconnect(App& a);              // restart the helper and the radio
void restoreRadio(App& a);           // entering the tab: the receiver back on Skywave and its last dial
void follow(App& a);                 // every frame while online: notices, taken callsign, first station, remembered dial
bool validCall(const std::string& c);
void openInRx(App& a);               // the main receiver, on the Skywave radio
void setSite(const std::string& id);
const sw::Site* site();
void tune(App& a, double hz, const std::string& mode);
bool tuneCatalogue(App& a, const std::string& id);   // a catalogue station: its decoder and frequency; false: id is none
double dialHz(const App& a);
void addLog(const std::string& text);
void fillDemo(App& a);
// dialOffsetHz is from the transponder's lower edge; ignored for a single channel
void workSatellite(App& a, const sw::Station& sat, double dialOffsetHz, const std::string& mode);
double txHz(const App& a);           // the uplink while split, else the dial
void splitCheck(App& a);       // the dial left the downlink: split off

// skywave_tx.cpp
bool transmitting();
bool talking();                       // the microphone is on the air
bool sendingFile();
float txLevel();                      // the audio going out, 0 to 1
const std::string& txMessage();       // why the last transmission did not start or was ended
void pttHold(App& a, bool down);      // microphone, in the receiver's mode (USB, LSB, AM, FM)
void sendFile(App& a, const std::string& path);   // a WAV file, the same way
void keyHold(App& a, bool down);      // straight key
void sendCw(App& a, const std::string& text);
void stopTx();
void txPump(App& a);

// skywave_panels.cpp
void stationsPanel(App& a);
void mapPanel(App& a, ImVec2 size);
void skyConditions(bool tight);       // tight: a short window, fewer lines
void txPanelBox(App& a, bool tight);
void chatAndLog();
void satellitesPanel(App& a);
}  // namespace skyui
