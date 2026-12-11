// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// SimTX game protocol v25 (https://wiki.simtx.net/index.php/SimTX_API): the few messages OnAir uses. An anonymous receiver session
// (ClientHello role RECEIVER, ReceiverStart with an ad-hoc site, ReceiverRetune, IqBlocks) and an anonymous control session that lists
// the stations and their live sessions (ListStations / StationList). Written from the published schema; no SimTX code is used.
// Wire format: 8-byte preface, then frames of varint length + one ClientFrame / ServerFrame protobuf message.
#pragma once
#include <complex>
#include <cstdint>
#include <functional>
#include <string>
#include <string_view>
#include <vector>

namespace dect2::simtx {

constexpr int kProtocolVersion = 25;
constexpr int kProtocolRevision = 1;
constexpr const char* kDefaultHost = "argon.simtx.net";
constexpr int kDefaultPort = 5556;
constexpr size_t kMaxFrame = 16u << 20;
constexpr int kMinRate = 24000, kMaxRate = 2400000;   // narrowband receiver sessions
constexpr double kDefaultLat = 47.4979, kDefaultLon = 19.0402;   // an anonymous receiver with no place typed: the centre of Budapest (never the user's own location)

enum Role { RoleReceiver = 1, RoleControl = 4 };
enum SampleFormat { Int16 = 0, Int8 = 1 };
enum SessionState { StateUnknown = 0, Bound = 1, Rejected = 2, Ended = 3, Updated = 4 };

// ---- client messages (each returns one whole frame: length prefix included) ----
std::string preface();   // 53 49 4D 54 00 00 00 19
// ticket: a game ticket (stx_gt1_...) for a signed-in session; empty = anonymous
std::string helloFrame(Role role, const std::string& clientName, const std::string& clientVersion,
                       const std::vector<std::string>& features = {}, int protocolRevision = kProtocolRevision, const std::string& ticket = {});
struct ReceiverStart {
    std::string stationId, antennaId;   // 16-byte UUIDs: one of the account's stations (needs a ticket for it); empty: the ad-hoc site below
    std::string callsign;               // shown to other players; empty: none
    double latDeg = 0, lonDeg = 0, altM = 0;
    std::string antenna = "DIPOLE";
    float antennaHeightM = 10;
    double centerHz = 0;
    float bandwidthHz = 0;              // 0: the sample rate
    int sampleRate = 0;
    int chunkSamples = 0;               // 0: the server's choice
    SampleFormat format = Int16;
};
std::string receiverStartFrame(const ReceiverStart& s);
std::string retuneFrame(double centerHz, int64_t requestId);
std::string pingFrame(int64_t nonce, int64_t clientTimeMs);
std::string listStationsFrame(int64_t requestId, bool includeSessions);

// ---- server messages ----
struct LiveSession {
    bool tx = false, rx = false;
    std::string callsign, modulation;
    double frequencyHz = 0;
    float powerW = 0, bandwidthHz = 0;
    double latDeg = 0, lonDeg = 0;
    bool hasPos = false;
};
struct Station {
    std::string name, callsign, owner;
    int kind = 0;
    double latDeg = 0, lonDeg = 0;
    bool hasPos = false;
    std::vector<LiveSession> sessions;
};
struct ServerMsg {
    enum Kind { None, Hello, Pong, Error, Status, Descriptor, Iq, Stations, Other } kind = None;
    int status = 0;                     // Hello: HelloStatus (1 accepted); Status: SessionState; Error: the code
    int code = 0;                       // Status: ErrorCode
    std::string text;                   // Hello / Error message, Status reason
    double frequencyHz = 0;             // Status, Descriptor
    int sampleRate = 0, chunkSamples = 0, format = 0;   // Descriptor
    float scale = 0;                    // Iq
    std::string_view samples;           // Iq: big-endian int16 (or int8) I, Q pairs; points into the frame
    uint64_t sequence = 0;              // Iq: 1, 2, ... (0: not numbered)
    int64_t requestId = 0, nonce = 0;
    std::vector<Station> stations;      // Stations
};
// One ServerFrame body (without its length). false: malformed.
bool parseServerFrame(std::string_view body, ServerMsg& out);
// Complex samples from an IqBlock: x = q * scale / 32767 (int8: / 127)
size_t iqToComplex(std::string_view samples, float scale, int format, std::vector<std::complex<float>>& out);

// Splits a byte stream into frames: feed bytes, then take whole frames.
class Framer {
public:
    void feed(const void* d, size_t n);
    // 1: a frame in body; 0: need more bytes; -1: a bad or too large frame (close the connection)
    int next(std::string& body);
private:
    std::string buf_;
    size_t pos_ = 0;
};

// A signed-in session's game ticket (installed by the app when the user is signed in to SimTX): for the server at host:port, bound to the
// station and antenna (UUID text; antenna may be empty). false with err when there is no sign-in or no ticket.
using TicketProvider = std::function<bool(const std::string& host, int port, const std::string& stationId, const std::string& antennaId,
                                          std::string& ticket, std::string& err)>;
void setTicketProvider(TicketProvider p);
bool ticketFor(const std::string& host, int port, const std::string& stationId, const std::string& antennaId, std::string& ticket, std::string& err);

// Human words for a HelloStatus / ErrorCode, for the status line
std::string helloStatusText(int status);

} // namespace dect2::simtx
