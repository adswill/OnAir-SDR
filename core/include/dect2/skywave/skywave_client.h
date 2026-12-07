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
    std::string id, name, kind, mode;   // kind: "broadcast", "time", "beacon", "utility", "bot", "player"
    double freqHz = 0, lat = 0, lon = 0, powerW = 0, signalDbm = -200, snrDb = -100, distanceKm = 0, bearingDeg = 0;
    bool onAir = false;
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
enum class LinkState { Off, Starting, Connecting, Online, Offline, Failed };
struct Snapshot {
    LinkState link = LinkState::Off;
    std::string reason;   // why Offline or Failed, plain words
    std::string callsign;
    bool signedIn = false, canTransmit = false, onAir = false;
    int playersOnline = 0;
    double smeterDbm = -130;
    Sky sky;
    std::vector<Station> stations;
    std::vector<Player> players;
    std::vector<ChatLine> chat;   // newest last, at most 200
    uint64_t revision = 0;        // goes up when anything above changes
};
struct Setup {
    std::string callsign, grid;
    double lat = 0, lon = 0;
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

    // Transmit. Audio is 8000 Hz mono; the others hear it as upper sideband on freqHz (300 to 2700 Hz passes).
    void txStart(double freqHz, const std::string& mode, double powerW);   // mode: "usb" or "cw"
    void txAudio(const int16_t* samples, size_t n);
    void txKey(bool down);
    void txStop();

    void sendChat(const std::string& room, const std::string& text);
    Snapshot snapshot() const;
};

}  // namespace dect2::skywave
