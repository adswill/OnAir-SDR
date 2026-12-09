// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A catalogue of the DVB transmission modes: every mode of DVB-T, DVB-T2, DVB-S, DVB-S2 and DVB-S2X with its occupied bandwidth, net
// bitrate and minimum C/N on an AWGN channel, and the question which of them carry a given bitrate over a given link.
// Sources: ETSI EN 300 744, EN 302 755 and TS 102 831, EN 300 421, EN 302 307-1 and -2.
#pragma once
#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace dect2::vgen {

enum class DvbSystem { T, T2, T2Narrow, S, S2, S2X, Count };
constexpr int kNumDvbSystems = (int)DvbSystem::Count;
constexpr int kMaxModeParams = 9;

const char* dvbSystemName(DvbSystem system);   // "" outside the list
bool isSatellite(DvbSystem system);

// One choosable parameter of a system and its values. The order of both is fixed: filters are saved as indexes.
struct ModeParam {
    const char* name;
    std::vector<std::string> values;
};
const std::vector<ModeParam>& modeParams(DvbSystem system);
constexpr int kT2CodeRateParam = 6;
constexpr int kT2ProfileParam = 8;

struct DvbMode {
    DvbSystem system = DvbSystem::T;
    std::array<int8_t, kMaxModeParams> value{};   // value[i] indexes modeParams(system)[i].values
    double bwMHz = 0;        // satellite: 1 + roll-off, the bandwidth at 1 Msym/s
    double rateMbps = 0;     // satellite: bits per symbol, the bitrate at 1 Msym/s
    double cnDb = 0;
    bool hasCn = true;       // false: the standards give no figure for this mode
    double capMbps = 0;      // above 0: the mode may not carry more than this
};
const std::vector<DvbMode>& dvbModes(DvbSystem system);
std::string modeName(const DvbMode& mode);

// One entry per parameter, -1 = any
using ModeFilter = std::array<int, kMaxModeParams>;
ModeFilter openFilter();
bool matches(const DvbMode& mode, const ModeFilter& filter);
std::string filterText(DvbSystem system, const ModeFilter& filter);
// Entries the text does not reach keep their value
void filterFromText(DvbSystem system, const std::string& text, ModeFilter& filter);

struct LinkInput {
    double kbps = 0;     // the bitrate to carry
    double bwMHz = 0;    // the spectrum available
    double cnDb = 0;     // the carrier-to-noise ratio of the link
};
struct ModeFit {
    bool ok = false;
    double bwMHz = 0;          // the bandwidth the mode takes for this bitrate
    double capacityMbps = 0;   // the most it carries in the link's bandwidth
    double symbolRate = 0;     // Msym/s, satellite only
    double marginDb = 0;       // link C/N less the mode's minimum
};
ModeFit fitMode(const DvbMode& mode, const LinkInput& link);

struct ModeChoice {
    const DvbMode* mode = nullptr;
    ModeFit fit;
};
// Less bandwidth first, then more C/N margin, then more capacity
bool betterChoice(const ModeChoice& a, const ModeChoice& b);
// The modes that match the filter and fit the link, best first
std::vector<ModeChoice> availableModes(DvbSystem system, const ModeFilter& filter, const LinkInput& link);

} // namespace dect2::vgen
