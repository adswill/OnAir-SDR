// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The KAAL-M part of the Receive tab of onair-kaal: lock, profile, per-layer indicators, slot selector with the station texts, the picture, counters,
// volume, mute and the WAV recording. English only.
#pragma once

namespace gfx { struct Backend; }
namespace kaalapp {

struct AppState;
class KaalmRx;

void kaalmRxSetBackend(gfx::Backend* b);                 // for the picture texture
void kaalmRxAttach(KaalmRx* rx);                         // the controller the panel shows (null: none; it is owned by the radio input)
KaalmRx* kaalmRxDemo();                                  // with ONAIR_KAALM_DEMO set: a controller fed with a synthetic broadcast (screenshots), else null
double kaalmRxBoxBandwidthHz();                          // nominal channel of the shown profile (20000 / 10000 / 5000 Hz), 0 when none
void setPicture(const unsigned char* rgba, int w, int h);   // the picture area (null: the placeholder)
void drawKaalmRx(AppState& a);

}  // namespace kaalapp
