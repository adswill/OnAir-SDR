// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// SimTX mode (docs/SIMTX.md): the Real / SimTX switch beside RX / TX / Ham / Scan. SimTX receives from a SimTX game server instead of the
// radio, marks who transmits in the game on the spectrum, and sends Transmit into the SimTX app on this computer. Real puts the radio and
// the transmit destination back as they were.
#pragma once
#include "dect2/net/simtx_stations.h"
#include <vector>

struct App;

bool simtxOn();
void simtxSwitch(App& a);                         // draws the switch at the cursor (same line) and keeps SimTX mode going
std::vector<dect2::simtx::TxMark> simtxMarks();   // the game's transmitters (empty when SimTX is off)
void simtxLayer(App& a, bool labels);             // the marks on the spectrum / waterfall plot (inside BeginPlot)
