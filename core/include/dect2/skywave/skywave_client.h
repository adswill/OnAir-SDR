// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
#pragma once
// The Skywave tab's link to its helper program (the HF sky simulator engine). docs/SKYWAVE-ENGINE.md describes the messages.
#include <complex>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace dect2::skywave {

struct Station {
    std::string id, name, kind, mode;   // kind: "broadcast", "time", "beacon", "utility", "bot", "player", "satellite", "repeater", "net"
    double freqHz = 0, lat = 0, lon = 0, powerW = 0, signalDbm = -200, snrDb = -100, distanceKm = 0, bearingDeg = 0;
    bool onAir = false;
    // satellites only; freqHz and uplinkHz are the lower edges of a linear transponder
    double uplinkHz = 0, elevationDeg = 0, upElevationDeg = 0, passStartUnix = 0, passEndUnix = 0;
    double dopplerHz = 0, maxElevationDeg = 0;   // the low orbit
    std::string grid;                            // players
    double rangeKm = 0;                          // repeaters: freqHz is the output, uplinkHz the input
    bool upInRange = false;                      // repeaters: this station reaches the input
    double nextUnix = 0;                         // nets: the next start, 0 while running
};
struct Contact {   // a completed contact with a computer-run station, for the log
    std::string call, mode, rstSent, rstRcvd, grid;
    double freqHz = 0;
    int64_t timeMs = 0;   // UTC, Unix milliseconds
};
struct SiteReach {
    std::string site;       // a Site::id
    double snrDb = -100;    // in 2.4 kHz; -100: no path
};
struct Reach {   // how well each receive site hears this station at hz
    double hz = 0;
    std::vector<SiteReach> list;
};
struct Player {
    std::string callsign, grid, mode;
    double freqHz = 0, snrDb = -100, lat = 0, lon = 0;
    bool onAir = false;
};
struct Band {
    std::string name;
    double lowHz = 0, highHz = 0;
    int state = 0;   // 0 closed, 1 marginal, 2 open
};
struct Sky {
    double sfi = 0, kIndex = 0, aIndex = 0, mufHz = 0;
    std::string xray;
    std::vector<Band> bands;
};
struct ChatLine {
    std::string room, from, text;
    int64_t timeMs = 0;
};
struct Site {   // a preset receiver; the user picks one, its place cannot be changed
    std::string id, name;
    double lat = 0, lon = 0;
    int rtlPort = 0;   // rtl_tcp port on this computer for SDR++ and other programs
};
struct TxStart {
    double freqHz = 0, bandwidthHz = 3000, sampleRate = 48000, powerW = 100;
    std::string modeId, params = "{}";   // params: JSON object with the mode's text settings
    bool wide = false;                   // too wide to send as samples: receivers regenerate it from modeId and params
    std::string text;                    // what is typed or keyed, for the computer-run stations; cut to 255 bytes
};
struct WideSignal {   // somebody else's wide transmission, to be regenerated here
    std::string id, from, modeId, params;
    double freqHz = 0, bandwidthHz = 0, signalDbm = -200;
};
struct Limits { double maxBandwidthHz, maxPowerW; };
inline Limits limitsFor(double freqHz) {
    if (freqHz < 30e6) return {500e3, 1500};
    if (freqHz < 300e6) return {5e6, 1000};
    if (freqHz < 3e9) return {10e6, 500};
    return {10e6, 50};
}
// The transmit meters, invented for show: they change nothing that is sent. Below 30 MHz the dipole, vertical and Yagi are taken to be cut
// for the amateur band in use (widest allocation of any region), so the SWR is only high outside the bands. A long wire is as good or bad
// everywhere, and above 30 MHz the station has the right antenna.
struct TxMeters { double forwardW, reflectedW, swr; };
inline TxMeters txMeters(const std::string& antenna, double freqHz, double powerW) {
    static const double bands[][2] = {{1.8e6, 2.0e6}, {3.5e6, 4.0e6}, {5.25e6, 5.45e6}, {7.0e6, 7.3e6}, {10.1e6, 10.15e6},
                                      {14.0e6, 14.35e6}, {18.068e6, 18.168e6}, {21.0e6, 21.45e6}, {24.89e6, 24.99e6}, {28.0e6, 29.7e6}};
    double swr = 1.3;
    if (freqHz < 30e6 && antenna == "longwire") swr = 2.2;
    else if (freqHz < 30e6) {
        double outside = 1e9, fromCentre = 1;   // how far from the nearest band (fraction of the frequency), and from its middle (0..1)
        for (const auto& band : bands) {
            const double gap = freqHz < band[0] ? band[0] - freqHz : freqHz > band[1] ? freqHz - band[1] : 0;
            if (gap / freqHz >= outside) continue;
            outside = gap / freqHz;
            const double mid = (band[0] + band[1]) / 2;
            fromCentre = gap > 0 ? 1 : (freqHz > mid ? freqHz - mid : mid - freqHz) / (band[1] - mid);
        }
        swr = 1.2 + 0.35 * fromCentre + outside * (antenna == "yagi3" ? 80 : antenna == "vertical" ? 40 : 50);
    }
    if (swr > 10) swr = 10;
    const double g = (swr - 1) / (swr + 1);
    return {powerW, powerW * g * g, swr};
}
constexpr double kMaxIqRate = 625000;   // above this a transmission is "wide"
enum class LinkState { Off, Starting, Connecting, Online, Offline, Failed };
struct Snapshot {
    LinkState link = LinkState::Off;
    std::string reason;       // why Offline or Failed, plain words; every status message replaces it
    std::string reasonCode;   // the same for programs, from the status message
    std::string notice;       // the last refusal or error; status messages leave it alone
    uint64_t noticeSeq = 0;   // goes up with every notice, also when the text repeats; never goes back
    std::string callsign;
    bool signedIn = false, canTransmit = false, onAir = false;
    bool externalTx = false;   // another program is keying the transmit input
    int iqPort = 0;            // that input on this computer; 0: none
    int playersOnline = 0;
    double smeterDbm = -130;
    Sky sky;
    std::vector<Station> stations;
    std::vector<Player> players;
    std::vector<ChatLine> chat;   // newest last, at most 200
    std::vector<Site> sites;
    std::string rxSite;
    std::vector<Contact> contacts;   // newest last, at most 200
    Reach reach;
    uint64_t revision = 0;        // goes up when anything above changes
};
struct Setup {
    std::string callsign, grid;
    double lat = 0, lon = 0;   // where this station transmits from
    std::string rxSite = "europe";
    std::string antenna = "dipole";
    double antennaHeightM = 10, antennaAzimuthDeg = 0;
    std::string noise = "residential";   // "city", "residential", "rural", "quiet"
    double powerW = 100;
};

class Client {
public:
    static Client& instance();
    static std::string enginePath();   // "" when this installation has no Skywave engine

    bool start(const Setup& setup, std::string& err);
    void stop();
    bool running() const;
    void configure(const Setup& setup);
    void tune(double centerHz, double rateHz);

    // Receive: waits up to timeoutMs, appends the samples to out, returns how many; centre and rate are those of the samples.
    size_t readIq(std::vector<std::complex<float>>& out, double& centerHz, double& rateHz, int timeoutMs);

    // Transmit. For narrow signals follow txStart with txIq at TxStart::sampleRate in real time; wide ones need no samples.
    void txStart(const TxStart& t);
    void txIq(const std::complex<float>* samples, size_t n);
    void txKey(bool down);   // CW key, after txStart with modeId "cw"
    void txStop();
    // True when the transmission started by the last txStart was refused or ended by the other side; why says it in plain words.
    // Whoever shows ON AIR must stop then. Cleared by the next txStart.
    bool txCut(std::string& why) const;
    std::vector<WideSignal> wideSignals() const;

    void sendChat(const std::string& room, const std::string& text);
    Snapshot snapshot() const;

    // Silence another player: no sound (the engine's part) and no chat in the snapshot. Kept for as long as the program runs.
    void mute(const std::string& callsign, bool on);
    std::vector<std::string> muted() const;   // sorted
};

}  // namespace dect2::skywave
