// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Who transmits in the SimTX world, for the marks on the spectrum: an anonymous control session to a SimTX game server that asks for the
// station list with live sessions every few seconds (ListStations), on its own thread. The app reads the latest list.
#pragma once
#include "dect2/net/simtx.h"
#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace dect2 { class TlsStream; }

namespace dect2::simtx {

struct TxMark {
    double frequencyHz = 0;
    float bandwidthHz = 0, powerW = 0;
    std::string callsign, modulation, station;
    double latDeg = 0, lonDeg = 0;
    bool hasPos = false;
};
// The transmitting sessions of a station list, sorted by frequency
std::vector<TxMark> txMarks(const std::vector<Station>& stations);

class StationPoller {
public:
    ~StationPoller() { stop(); }
    // plain: no TLS, for a development server on this computer only
    void start(const std::string& host, int port, int everySec = 10, bool plain = false);
    void stop();
    bool running() const { return th_.joinable(); }
    std::vector<TxMark> marks() const;
    std::string status() const;      // "12 transmitters", or why there is no list
    int64_t updatedMs() const { return updatedMs_.load(); }   // steady clock ms of the last list; 0: none yet
private:
    void loop(std::string host, int port, int everySec, bool plain);
    mutable std::mutex mu_;
    std::vector<TxMark> marks_;
    std::string status_;
    std::atomic<bool> run_{false};
    std::atomic<int64_t> updatedMs_{0};
    std::thread th_;
    std::shared_ptr<TlsStream> stream_;   // the open connection (under mu_), so stop() can end a waiting read
};

} // namespace dect2::simtx
