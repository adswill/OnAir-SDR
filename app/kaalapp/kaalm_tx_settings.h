// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal: the KAAL-M music transmit settings (pure logic, no GUI): profile, per-slot source file / station name / callsign, the station
// information, the output (SimTX or a WAV file) and the level. Kept in their own small "key=value" file (kaalm_tx.txt in configDir()),
// apart from settings.txt.
#pragma once
#include <cstddef>
#include <string>

namespace kaalapp {

constexpr size_t kKaalmBioCarried = 200;   // what the generator carries today (dect2::kaalm::StationMetadata::bio); the panel accepts more and says what is cut

struct KaalmSlotSettings {
    std::string file;       // WAV / MP3 / any file the audio reader opens
    std::string name;       // station name, 16
    std::string callsign;   // 12
};

struct KaalmTxSettings {
    int profile = 0;        // dect2::kaalm::ProfileId as a number: a width variant (rate, stations, strong / weak) or an old id 5..10
    int stations = 2;       // 1 .. 8; follows the variant id (sanitize); for an old narrow id it is the stepper value
    KaalmSlotSettings slot[2];
    bool slotB = false;     // legacy: read only to migrate an old profile number
    bool sendGuide = true;  // send the song guide (now playing clock, upcoming titles)
    bool titlesAsNowPlaying = true;   // the now-playing text follows the song of station A
    std::string nowPlaying; // 64
    std::string bio;        // up to 1000 typed, kKaalmBioCarried sent
    std::string country, language;   // 2 letters each
    bool toWav = false;     // false: SimTX (the link of the SimTX link tab), true: a WAV file
    std::string wavPath;
    int wavSeconds = 30;    // length of the WAV file, 1 .. 3600
    float level = 0.8f;     // 0.05 .. 1, times the signal (headroom against clipping)
    void sanitize();
    std::string text() const;
    static KaalmTxSettings parse(const std::string& text);   // unknown keys ignored, bad values keep the default
    std::string bioSent() const;                             // the bio as it will be sent (cut to kKaalmBioCarried bytes)
};

}  // namespace kaalapp
