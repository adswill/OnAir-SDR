// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The incognito window (OnAir --incognito): the switch, the File menu entry and the badge.
#pragma once

void incognitoArgs(int& argc, char** argv);   // takes --incognito out of the arguments and shuts the network gate; call first in main
void incognitoMenuItem();                     // File > New incognito window
void incognitoBadge();                        // once per frame, inside the ImGui frame
