// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#pragma once
#include "../app.h"
#include <string>

// The parts of the "Report a problem" window (debug_report.cpp) that live in report_problem.cpp.
void reportTroubleshooter();                       // draws the yes/no questions
void reportTroubleshooterReset();                  // forgets the answers
std::string reportTroubleshooterAnswers();         // the answered ones, one per line
std::string reportCleanText(const std::string& text);   // folder paths shortened
bool reportMayHoldSecret(const std::string& line);      // a key, token, password or serial may be in it
std::string reportRadioAndMode(App& a);            // version, computer, source, mode and features
