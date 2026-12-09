// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The "On air" panel of the Receive tab of onair-kaal: picture, station, now playing, quality, signal, volume, mute, record. English only.
#pragma once

namespace gfx { struct Backend; }
namespace kaalapp {

class AutoReceiver;
struct AutoView;

struct OnAirIO { float volume = 0.8f; bool muted = false, record = false; };
struct OnAirOut { bool volumeChanged = false, mutedChanged = false, recordChanged = false; int pickStation = -1; };

void kaalmRxSetBackend(gfx::Backend* b);                 // for the picture texture
AutoReceiver* kaalmRxDemo();                             // with ONAIR_KAALM_DEMO set: a receiver fed with a synthetic broadcast (screenshots), else null
void setPicture(const unsigned char* rgba, int w, int h);   // the picture area (null: the placeholder)
void drawOnAir(const AutoView& v, OnAirIO& io, OnAirOut& out);   // the "On air" panel (or "Searching...")

}  // namespace kaalapp
