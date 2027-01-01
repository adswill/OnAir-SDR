// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What a real station differs from the model by. The path models know the terrain, not the metal roof under the antenna, the cable's true loss
// or the noise of the house. Receiving stations whose place and power are known shows it: measured minus predicted SNR, in dB.
#pragma once
#include <string>
#include <vector>

namespace dect2::prop {

struct SiteReading {
    double fMHz = 0;
    double predictedDb = 0, measuredDb = 0;   // SNR in the same bandwidth; predicted without any correction
    double km = 0, bearing = 0;
    long long unixSec = 0;
    std::string label;
};
enum class ReadingFault { None = 0, TooWeak, TooStrong, BeyondModel };   // why a reading says nothing about the site
ReadingFault readingFault(double predictedDb, double measuredDb);

struct SiteFit {
    int used = 0;            // readings near this frequency
    double correctionDb = 0; // add to the predicted SNR
    double spreadDb = 0;     // how far off a prediction still is after it (one sigma); a guess of 8 dB before there are three readings
    bool any() const { return used > 0; }
};
// Readings count by how near their frequency is (half an octave away: about 60 %, more than two octaves: not at all). One odd reading does not
// pull the result (weighted median), and few readings correct only part of the way.
SiteFit fitSite(const std::vector<SiteReading>& v, double fMHz);

std::string readingsToText(const std::vector<SiteReading>& v);      // one line each, for the settings
std::vector<SiteReading> readingsFromText(const std::string& s);    // damaged lines are left out

} // namespace dect2::prop
