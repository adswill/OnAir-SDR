// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A SimTX account (https://wiki.simtx.net/index.php/SimTX_API, account service at auth.simtx.net): device login (the user approves a
// short code in the browser; OnAir never sees the password), the server directory, the user's stations with their antennas, and
// single-use game tickets for a station-bound receiver. Every call blocks on the network: run them off the UI thread. Thread-safe.
#pragma once
#include <functional>
#include <mutex>
#include <string>
#include <vector>

namespace dect2::simtx {

struct DeviceAuth {
    std::string deviceCode, userCode, uri, uriComplete;
    int intervalSec = 5, expiresInSec = 600;
};
struct ServerEntry {
    std::string id, name, host, description;
    int port = 0;
    bool stations = false;   // "stations.v1": station-bound sessions
};
struct AntennaEntry { std::string id, name, type; double heightM = 0; };
struct StationEntry {
    std::string id, name, callsign, kind;   // kind GROUND or SATELLITE
    double latDeg = 0, lonDeg = 0;
    std::vector<AntennaEntry> antennas;
};

// a UUID in text ("3f2504e0-4f89-...") as its 16 bytes; empty when it is not one
std::string uuidBytes(const std::string& text);

class Account {
public:
    std::string base = "https://auth.simtx.net";   // tests: http://127.0.0.1:port (plainLoopback)
    std::string clientName = "OnAir SDR";
    // where the refresh credential lives between runs (the OS keychain); without them it is kept for this run only
    std::function<std::string()> loadRefresh;
    std::function<void(const std::string&)> saveRefresh;   // "" deletes

    bool startLogin(DeviceAuth& out, std::string& err);
    // 1: signed in; 0: not yet (wait intervalSec, which the server may raise); -1: failed or denied (err says why)
    int pollLogin(DeviceAuth& a, std::string& err);
    bool signedIn();            // a stored refresh credential (no network)
    void signOut();
    bool servers(std::vector<ServerEntry>& out, std::string& err);
    bool stations(std::vector<StationEntry>& out, std::string& err);
    // role: "receiver", "control", "tx-audio", "tx-generated"; stationId / antennaId may be empty
    bool gameTicket(const std::string& serverId, const std::string& role, const std::string& stationId, const std::string& antennaId,
                    std::string& ticket, std::string& err);

private:
    bool access(std::string& token, std::string& err);   // a valid access credential, refreshed when needed
    bool call(const std::string& method, const std::string& path, const std::string& body, bool auth, int& status, std::string& reply, std::string& err);
    bool refreshLocked(std::string& err);
    std::mutex mu_;
    std::string access_, refresh_;
    long long accessUntilMs_ = 0;
    bool loaded_ = false;
};

} // namespace dect2::simtx
