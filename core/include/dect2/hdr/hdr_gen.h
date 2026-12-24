// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// HD Radio test signal. Nothing is transmitted: the samples only exist in memory or in a file.
//
// makeHdrSynth(): a hybrid station with its digital sidebands, carrying station information (SIS: call sign WONR, name "OnAir HD", long
// name, slogan, location, station message), two audio programs HD1 and HD2, program service data (title, artist, album, genre) for both,
// the station information guide, and one large object: a small PNG logo that HD1's program data names as its album art. The audio packets
// are filler bytes, unless HdrTestContent::pull48k gives sound and the user has installed an HDC encoder (hdr_hdc_enc.h).
//
// SynthConfig:
//   modeOpt[0]  waveform: 0 FM hybrid MP1 (analog FM with a 1 kHz tone, primary main sidebands; P1 and PIDS),
//               1 AM hybrid MA1 (analog AM with a 1 kHz tone; primary, secondary, tertiary sidebands; P1, P3 and PIDS),
//               2 FM extended hybrid MP3 (MP1 plus two extended partitions per sideband carrying P3, with a third program HD3),
//               3 AM all-digital MA3 (the carrier without audio; primary, secondary and tertiary sidebands all 64-QAM; P1, P3 and PIDS),
//               4 FM extended hybrid MP11 (MP3 plus two more extended partitions per sideband carrying P4, with a fourth program HD4)
//   modeOpt[1]  FM: the service mode indicator to send instead of the waveform's own (0: its own), a reserved one that falls back to it;
//               AM: 1 = reduced digital bandwidth (no secondary, tertiary and PIDS1; the MA1 analog tone is then at 4.9 kHz, where PIDS1 was)
//   snrDb       FM: the SNR of each digital subcarrier (the digital sidebands' power against the noise in their bandwidth);
//               AM: the same for the primary subcarriers (the secondary, tertiary and PIDS subcarriers are 7 to 14 dB weaker, as on the air)
//   cfoHz       carrier offset
//   modeVal[0]  the analog host's level in dB against nominal (0: digital sidebands 20 dB below FM, AM as above)
#pragma once
#include "dect2/engine/mode_synth.h"
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace dect2 {

std::unique_ptr<ModeSynth> makeHdrSynth(const SynthConfig& cfg, double sampleRate);

// What the signal carries; the defaults are the test signal's
struct HdrTestContent {
    std::string callSign = "WONR";
    std::string name = "OnAir HD";
    std::string longName = "ONAIR HD RADIO TEST STATION";
    std::string slogan = "Station data you can see, sound you cannot hear";
    std::string message = "This is a test signal made by OnAir. HD Radio sound uses the HDC codec, which OnAir does not decode.";
    std::string country = "US";
    int facilityId = 54321;
    double lat = 40.75, lon = -73.99;
    int altM = 96;
    struct Prog { int number; int type; std::string sigName, title, artist, album, genre; };
    std::vector<Prog> programs = {
        {0, 5, "OnAir HD", "Test Pattern", "The OnAir Band", "Signals Vol. 1", "Rock"},
        {1, 14, "OnAir HD2", "Second Program", "OnAir Quartet", "Data Only", "Jazz"},
    };
    Prog extended = {2, 9, "OnAir HD3", "Third Program", "OnAir Trio", "Extended Partitions", "Pop"};   // MP3 and MP11, on P3
    Prog extended2 = {3, 15, "OnAir HD4", "Fourth Program", "OnAir Ensemble", "Second Extension", "Classical"};   // MP11 only, on P4
    int artPort = 0x1000;          // HD1 album art (LOT, primary image)
    int artLot = 1;
    std::string artName = "onair_logo.png";
    int trafficPort = 0x1100;      // a station data service listed in the SIG (traffic, nothing sent on it)
    std::string trafficName = "OnAir Traffic";
    // The transmitter's sound, 48 kHz interleaved stereo. It goes out on the analog host (FM stereo with RDS, AM; MA3 has none) and, coded with
    // the user's HDC encoder, on every programme. AM then has HD1 on P1 (16 kbit/s) and HD2 on P3, as the stations do. Empty: the test signal.
    std::function<void(float* stereo, int frames)> pull48k;
    int soundSplit = 0;            // FM P1: 0 HD1 48 and HD2 32 kbit/s, 1 HD1 64 and HD2 16 kbit/s
    std::vector<uint8_t> logo;     // the picture sent as HD1's album art, PNG or JPEG; empty: the built-in one
    struct Picture { std::vector<uint8_t> bytes; std::string name; };   // PNG or JPEG; empty: not sent
    Picture pictures[3];           // of HD2, HD3 and HD4, on artPort + 1 .. 3 with the object numbers artLot + 1 .. 3
    Picture stationLogo;           // the logo service every programme names, on artPort + kLogoOffset with artLot + kLogoOffset
    static constexpr int kLogoOffset = 16;
};
const HdrTestContent& hdrTestContent();
std::unique_ptr<ModeSynth> makeHdrSynth(const SynthConfig& cfg, double sampleRate, const HdrTestContent& content);   // the transmitter: the user's own texts
const std::vector<uint8_t>& hdrTestLogoPng();    // the LOT image (a 64 x 64 palette PNG)

} // namespace dect2
