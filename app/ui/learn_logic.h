// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The first-run setup, pure part (no ImGui, no App): the antennas, the regions, a one-line note per radio and the antenna tips.
// Drawn by wizard.cpp; tested by tests/app/test_learn.cpp.
// Texts are N_() and go through tr() when shown. House style: plain words, no exclamation marks.
#pragma once
#include <algorithm>
#include <cctype>
#include <cmath>
#include <map>
#include <string>
#include <vector>

#ifndef N_
#define N_(s) s
#define LEARN_UNDEF_N_
#endif

namespace learn {

// ---- what an antenna is wanted for (setup_logic.h maps the ticked interests to these) ----
enum Goal { GoalListen, GoalAirband, GoalTv, GoalTrack, GoalHam, GoalSat, GoalScan, GoalExplore, GoalCount };

// ---- antennas ----
enum Antenna { AntWhip, AntDipole, AntDiscone, AntLoop, AntLong, AntNone, AntCount };
struct AntennaDef { const char* label; const char* blurb; };
inline const AntennaDef* antennas() {
    static const AntennaDef k[AntCount] = {
        {N_("The small antenna that came with the radio"), N_("A short telescopic or magnet whip. Fine for FM and strong local signals.")},
        {N_("A dipole (two rods in a V or a line)"), N_("Good when its length matches the band. Turn the rods for each band.")},
        {N_("A discone (a cone of rods, usually outdoors)"), N_("Wideband, about 25 MHz to 1.3 GHz. Good for airband and scanning.")},
        {N_("A loop antenna"), N_("Quiet on the long and short waves, good indoors for HF.")},
        {N_("A long wire"), N_("A wire many metres long. Good for short wave, needs an unun or tuner.")},
        {N_("No antenna, or I do not know"), N_("Without an antenna almost nothing is heard. The demo signal works without one.")},
    };
    return k;
}

// ---- regions: TV standard, FM band and de-emphasis, units ----
struct Region {
    const char* name;      // N_()
    int tvFamily, tvStd;   // the family of the digital TV there (0 DVB, 1 ATSC, 4 ISDB-T), and the DVB standard (1 T2, 2 T)
    double fmMhz;          // a sensible FM broadcast frequency
    const char* tvId;      // when not null: the TV mode by id instead (China)
    int fmDeemphUs;        // FM de-emphasis: 50 or 75 microseconds
    bool imperial;         // miles and feet in distances
    double fmLoMhz, fmHiMhz;   // the FM broadcast band
    const char* bandPlan;  // the band plan (data/bandplans/builtin.json id) for the TV channels, "" to keep the automatic one (from the language)
};
inline const Region* regions(int* n) {
    static const Region k[] = {
        {N_("Europe"), 0, 1, 100.0, nullptr, 50, false, 87.5, 108.0, ""},
        {N_("United Kingdom and Ireland"), 0, 1, 97.0, nullptr, 50, true, 87.5, 108.0, "gb"},
        {N_("North America"), 1, 0, 99.5, nullptr, 75, true, 88.0, 108.0, "us"},
        {N_("South and Central America"), 4, 0, 99.5, nullptr, 75, false, 88.0, 108.0, "br"},
        {N_("Middle East"), 0, 1, 93.9, nullptr, 50, false, 87.5, 108.0, "ae"},
        {N_("Africa"), 0, 1, 98.0, nullptr, 50, false, 87.5, 108.0, "za"},
        {N_("Australia and New Zealand"), 0, 2, 101.1, nullptr, 50, false, 87.5, 108.0, "au"},
        {N_("Japan"), 4, 0, 80.0, nullptr, 50, false, 76.0, 95.0, "jp"},
        {N_("South Korea"), 1, 0, 95.1, nullptr, 75, false, 88.0, 108.0, ""},
        {N_("China"), 0, 0, 100.0, "dtmb", 50, false, 87.5, 108.0, "cn"},
        {N_("India and South Asia"), 0, 1, 98.3, nullptr, 50, false, 87.5, 108.0, "in"},
        {N_("Elsewhere"), 0, 1, 100.0, nullptr, 50, false, 87.5, 108.0, ""},
    };
    if (n) *n = (int)(sizeof k / sizeof *k);
    return k;
}
inline int regionCount() { int n = 0; regions(&n); return n; }
inline int clampRegion(long i) { return (int)std::max(0L, std::min((long)regionCount() - 1, i)); }

// ---- radios: one plain line per kind, from the board or the name the driver reports ----
inline std::string lower(std::string s) { for (char& c : s) c = (char)std::tolower((unsigned char)c); return s; }
inline const char* radioBlurb(const std::string& board, const std::string& name) {
    const std::string b = lower(board + " " + name);
    struct R { const char* key; const char* text; };
    static const R k[] = {
        {"rtl_tcp", N_("rtl_tcp: an RTL-SDR shared by another computer over the network.")},
        {"rtltcp", N_("rtl_tcp: an RTL-SDR shared by another computer over the network.")},
        {"iqstream", N_("IQ stream: the samples another program sends over the network. Receive only; the sender tunes its receiver.")},
        {"airspyhf", N_("Airspy HF+: a very sensitive receiver for long, medium and short wave and FM, up to 260 MHz.")},
        {"g39ddc", N_("WiNRADiO G39DDCe: a wideband receiver with a digital down-converter. Windows only; needs the G39DDCAPI library from the WiNRADiO application, see the ? in Radio settings.")},
        {"g69ddc", N_("WiNRADiO G69DDCe: a wideband receiver (USB or network) with a digital down-converter. Windows only; needs the G69DDCAPI library from the WiNRADiO application, see the ? in Radio settings.")},
        {"g305", N_("WiNRADiO G305e: a receiver used through its IF output (about 48 kHz wide). Windows only; needs the WRG305API library from the WiNRADiO application, see the ? in Radio settings.")},
        {"fobos", N_("Fobos SDR: a wideband receiver, 100 kHz to 6 GHz. Needs the radio's own library, see the ? in Radio settings.")},
        {"perseus", N_("Perseus: an HF receiver, 10 kHz to 40 MHz. Needs the libperseus-sdr library, see the ? in Radio settings.")},
        {"rfnm", N_("RFNM: a wideband radio board with one or two daughter boards, on USB or the network.")},
        {"nrspst", N_("SDRplay nRSP-ST: a network radio, used through SDRconnect running on a computer.")},
        {"tci", N_("TCI: a radio of the ExpertSDR family (SunSDR and others) on the network. Receive only.")},
        {"sdrpp", N_("SDR++ server: a radio shared by another computer running SDR++.")},
        {"audio", N_("A sound card or a web radio used as the input.")},
        {"hackrf", N_("HackRF: covers 1 MHz to 6 GHz with a wide view, and can transmit. Less sensitive than an RTL-SDR.")},
        {"rtl", N_("RTL-SDR: the cheap and popular USB stick, about 24 MHz to 1.7 GHz. Good for FM, airband, ADS-B and AIS.")},
        {"hydrasdr", N_("HydraSDR RFOne: a sensitive receive-only radio with three antenna inputs.")},
        {"airspy", N_("Airspy: a sensitive receiver with low noise, good for weak signals.")},
        {"mirics", N_("SDRplay RSP1 or a Mirics MSi2500 stick on OnAir SDR's own driver, 10 kHz to 2 GHz, no SDRplay API needed. Untested on hardware: please report how it works.")},
        {"sdrplay", N_("SDRplay RSP: covers long wave to 2 GHz, very good on short wave. Needs the SDRplay API.")},
        {"rsp", N_("SDRplay RSP: covers long wave to 2 GHz, very good on short wave. Needs the SDRplay API.")},
        {"pluto", N_("PlutoSDR: receives and transmits, 70 MHz to 6 GHz (more after the usual tweak).")},
        {"icr8600", N_("Icom IC-R8600: the I/Q OUT port of the receiver, 10 kHz to 3 GHz. Needs Icom's firmware file, see the ? in Radio settings. Receive only.")},
        {"rx888", N_("RX888: a direct-sampling receiver, excellent for long, medium and short wave. Needs USB 3.")},
        {"lime", N_("LimeSDR: a wideband transceiver, 10 MHz to 3.5 GHz.")},
        {"blade", N_("bladeRF: a wideband transceiver for advanced use.")},
        {"usrp", N_("USRP: a laboratory-grade transceiver.")},
        {"hermes", N_("Hermes Lite 2: a short-wave transceiver on the network.")},
        {"netsdr", N_("RFspace NetSDR, SDR-IP or CloudIQ: a receiver on the network. Receive only.")},
        {"eb200", N_("R&S PR100 or EB200: a monitoring receiver on the network, used over its remote control port. Receive only; not yet tried on a real unit.")},
        {"hpsdr2", N_("ANAN or OpenHPSDR Protocol 2 radio (ANAN-7000DLE, 8000DLE, G2) on the network. Receive only.")},
        {"kiwi", N_("KiwiSDR: a short-wave receiver somewhere on the internet, shared by its owner.")},
        {"spyserver", N_("SpyServer: a radio shared by another computer over the network.")},
        {"simtx", N_("SimTX: the radio signals a SimTX game server simulates at your station's place in its world, over the internet. Receive only.")},
        {"openwebrx", N_("OpenWebRX: a receiver shared on a web page by its owner, used through its address.")},
        {"spectran", N_("Aaronia Spectran V6: a real-time spectrum analyser radio, up to 6 GHz or more with the wide models, with a very wide view. Receive only.")},
        {"rsa", N_("Tektronix RSA306: a real-time spectrum analyser on USB 3, 9 kHz to 6.2 GHz. Needs Tektronix's RSA API library. Receive only.")},
        {"signalhound", N_("Signal Hound BB60, SP145 or SM200: a real-time spectrum analyser on USB 3 (a VSG60A: a signal generator, to transmit). Needs Signal Hound's API library.")},
        {"g33ddc", N_("WiNRADiO G33DDC: a direct-sampling receiver on USB 3 for long, medium and short wave up to 50 MHz, through the maker's library (Windows only). Receive only.")},
        {"funcube", N_("FUNcube Dongle Pro+ or Pro: a small USB receiver whose I/Q comes in as a sound card, 192 or 96 kHz wide. Receive only; not yet tried on a real device.")},
        {"elad", N_("ELAD FDM-DUO: a short-wave transceiver whose USB I/Q port gives 192 kHz of spectrum. Receive only here; not yet tried on a real unit.")},
        {"hamlib", N_("A transceiver controlled over CAT, with its sound card for audio.")},
    };
    for (const R& r : k) if (b.find(r.key) != std::string::npos) return r.text;
    return N_("A software-defined radio. OnAir SDR talks to it through its driver.");
}

// the setup's saved step: resumes where it was closed, but never past the last step
inline int setupResumeStep(long saved, int steps) { return (int)std::max(0L, std::min((long)steps - 1, saved)); }

// ---- checkup ----
enum Level { Ok, Tip, Warn };
struct SetupSummaryIn {
    bool radio = false;          // a radio is selected (not the demo or a file)
    bool networkRadio = false;
    bool radioOpened = false;    // the receiver ran on it
    std::string startError;      // the last start error, empty when none
    int antenna = AntWhip;
    unsigned goals = 0;
    bool location = false;
    bool agcOn = false;
    double fmMhz = 100;
};
struct CheckItem { Level level; const char* text; };   // text is N_()
inline std::vector<CheckItem> checkup(const SetupSummaryIn& c) {
    std::vector<CheckItem> v;
    auto has = [&](Goal g) { return (c.goals >> g) & 1u; };
    if (!c.radio) v.push_back({Tip, N_("No radio is selected. The demo signal and recordings work; plug in a radio and press Look again in Setup to receive the real air.")});
    else if (!c.startError.empty()) v.push_back({Warn, N_("The radio did not start the last time. Help > Troubleshooting and the How to fix box next to the error explain the usual causes (driver, permission, USB cable).")});
    else if (c.radioOpened) v.push_back({Ok, N_("Your radio works: the receiver ran on it.")});
    else v.push_back({Tip, N_("Your radio is found. Start the receiver once to check that it opens.")});
    if (c.networkRadio) v.push_back({Tip, N_("A network radio is limited by its link: keep the sample rate low if the sound breaks up.")});
    switch (c.antenna) {
    case AntWhip:
        v.push_back({Ok, N_("The stock whip is fine for FM and strong local stations.")});
        if (has(GoalAirband)) v.push_back({Tip, N_("For airband, put the whip near a window, pull it out to about 60 cm, or try a discone or a vertical outdoors.")});
        if (has(GoalTrack)) v.push_back({Tip, N_("For ADS-B, a 1090 MHz antenna (6.9 cm vertical) high up and near a window sees planes much further away.")});
        if (has(GoalTv)) v.push_back({Tip, N_("For TV, a roof or loft TV antenna pointed at the transmitter works far better than the whip.")});
        if (has(GoalHam)) v.push_back({Warn, N_("The whip hears almost nothing on short wave. FT8 needs a long wire or a loop, and an upconverter for radios that start at 24 MHz.")});
        if (has(GoalSat)) v.push_back({Tip, N_("For weather satellites, a V-dipole (two 53 cm rods at 120 degrees, lying flat) works well outdoors.")});
        break;
    case AntDipole:
        v.push_back({Ok, N_("A dipole works well when its rods match the band: about 75 cm each for FM, 53 cm for satellites at 137 MHz.")});
        break;
    case AntDiscone:
        v.push_back({Ok, N_("A discone covers FM, airband, AIS and ADS-B. It is a good all-round choice.")});
        if (has(GoalHam)) v.push_back({Tip, N_("A discone is weak below 25 MHz: for FT8 add a long wire or a loop.")});
        break;
    case AntLoop:
        v.push_back({Ok, N_("A loop is good for long, medium and short wave.")});
        if (has(GoalTrack) || has(GoalTv) || has(GoalAirband)) v.push_back({Tip, N_("A short-wave loop is weak above 30 MHz: for VHF and UHF use a whip, a dipole or a discone.")});
        break;
    case AntLong:
        v.push_back({Ok, N_("A long wire is good for short wave and FT8.")});
        if (has(GoalTrack) || has(GoalTv) || has(GoalAirband)) v.push_back({Tip, N_("For VHF and UHF a long wire is a poor match: use a whip, a dipole or a discone.")});
        break;
    default:
        v.push_back({Warn, N_("Without an antenna only very strong signals come through. Even a short piece of wire in the antenna socket helps.")});
        break;
    }
    if (!c.agcOn) v.push_back({Tip, N_("Automatic gain is off. If signals look weak or the spectrum is full of copies, turn it on (the AGC switch in Gain).")});
    if (!c.location && (has(GoalTrack) || has(GoalSat))) v.push_back({Tip, N_("Add your location in Setup: the map centres on it and satellite passes need it. It stays on this computer.")});
    return v;
}

// preference keys
inline const char* prefSetupStep() { return "setupStep"; }
inline const char* prefAntenna() { return "setupAntenna"; }

}  // namespace learn

#ifdef LEARN_UNDEF_N_
#undef N_
#undef LEARN_UNDEF_N_
#endif
