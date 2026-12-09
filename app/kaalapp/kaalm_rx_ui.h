// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The "On air" panel of the Receive tab of onair-kaal: picture, station, now playing, quality, signal, volume, mute, record. English only.
#pragma once
#include "station_view.h"
#include <vector>

namespace gfx { struct Backend; }
namespace kaalapp {

class AutoReceiver;
struct AutoView;
namespace overview { struct Row; }

struct OnAirIO { float volume = 0.8f; bool muted = false, record = false; const std::vector<overview::Row>* rows = nullptr; };   // rows: the channel overview
struct OnAirOut { bool volumeChanged = false, mutedChanged = false, recordChanged = false; int pickStation = -1, pickStationId = -1; };   // a channel was clicked: its slot, and its station (multi receiver; -1: the single one)

void kaalmRxSetBackend(gfx::Backend* b);                 // for the picture texture
void kaalmRxDemoStop();                                  // ends the demo threads (called at exit)
AutoReceiver* kaalmRxDemo();                             // with ONAIR_KAALM_DEMO set: a receiver fed with a synthetic broadcast (screenshots), else null
std::vector<StationView> kaalmRxDemoStations();          // the demo as tuned stations: one signal, or two (four channels) with ONAIR_KAALM_DEMO=4; empty without the demo
void setPicture(const unsigned char* rgba, int w, int h);   // the picture area (null: the placeholder)
void drawSignalLine(const AutoView& v, bool on);        // one line under the spectrum: locked / searching, quality, "Needs about N dB, you have M dB"
void drawOnAir(const AutoView& v, OnAirIO& io, OnAirOut& out);   // the "On air" panel (or "Searching...")

}  // namespace kaalapp
