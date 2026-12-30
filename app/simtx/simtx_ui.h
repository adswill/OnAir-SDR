// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// SimTX mode (docs/SIMTX.md): Tools > Advanced > SimTX. SimTX receives from a SimTX game server instead of the
// radio, marks who transmits in the game on the spectrum, and sends Transmit into the SimTX app on this computer. Switching it off puts the radio and
// the transmit destination back as they were.
#pragma once
#include "dect2/net/simtx_stations.h"
#include <vector>

struct App;

void simtxSwitch(App& a, float rowH);             // every frame: the Real / SimTX switch at the cursor, who is on air while SimTX is on; keeps SimTX mode going
void simtxLayer(App& a, bool labels);             // the marks on the spectrum / waterfall plot (inside BeginPlot)
