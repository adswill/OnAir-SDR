// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The stations of a DAB ensemble over the remote-control API (GET /api/v1/x/dab of onair-server): the server writes what its receiver
// found and which sub-channel it plays, the desktop app as its client reads it back into a DabEnsemble, so its station list works
// without samples of its own. Only what the list and the choice of a station need crosses: the services with their components and
// labels, the sub-channels, the text of the playing station. Announcements, the FIC analysis, the guide and Journaline stay on the server.
#pragma once
#include "dect2/dab/dab_tel.h"
#include <string>

namespace dect2 {

// {"valid":..,"eid":..,"label":..,"utc":..,"selected":sub,"subs":[...],"services":[...]}; selected: -1 none
std::string dabStationsJson(const DabEnsemble& e, int selected);
// False: not such an object (out and selected are left as they were)
bool dabStationsParse(const std::string& json, DabEnsemble& out, int& selected);

}  // namespace dect2
