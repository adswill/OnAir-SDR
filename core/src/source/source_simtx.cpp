// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// SimTX receiver: the IQ a SimTX game server simulates at a place in its world (dect2/net/simtx.h). An anonymous receiver session with an
// ad-hoc site (the station's callsign and position from Settings > Location), TLS to the game server (argon.simtx.net:5556 by default).
// A retune is one ReceiverRetune frame (about 120 ms); a new sample rate needs a new session, so the source is reopened for it.
#include "../net/tls_stream.h"
#include "dect2/common/diag.h"
#include "dect2/net/simtx.h"
#include "dect2/net/simtx_account.h"
#include "dect2/net/net_proto.h"
#include "native_common.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <mutex>

#ifndef ONAIR_VERSION
#define ONAIR_VERSION "dev"
#endif

namespace dect2 {
namespace native {

namespace {
constexpr int kConnectMs = 8000;
constexpr int kStallMs = 4000;   // no frame for this long: the session is taken as lost (the server sends a block every 40 ms at most)

// a rate the server takes (24 k to 2.4 Msps, whole samples per second)
int simtxRate(double want) { return (int)std::lround(std::clamp(want > 0 ? want : 240000.0, (double)simtx::kMinRate, (double)simtx::kMaxRate)); }
} // namespace

class SimTxSource : public NativeSource {
public:
    explicit SimTxSource(std::string addr) : addr_(std::move(addr)) {}
    ~SimTxSource() override { stop(); }

protected:
    bool openDevice(const TuneSettings& s, std::string& err) override {
        std::string host;
        int port = 0;
        if (!netp::splitHostPort(addr_, host, port)) { err = "SimTX: bad address " + addr_ + " (host:port)"; openFailure_ = OpenFailure::Final; return false; }
        const bool plain = radioOption(s, "plain", "0") == "1";   // a development server on this computer
        std::string e;
        std::unique_ptr<TlsStream> st = tlsStreamOpen(host, port, kConnectMs, plain, e);
        if (!st) {
            DIAG_ERROR(512739, "Connecting to the SimTX server %s failed (%s), so the source stays closed.", addr_.c_str(), e.c_str());
            err = "SimTX: " + e;
            openFailure_ = e.find("no TLS") != std::string::npos || e.find("only allowed") != std::string::npos ? OpenFailure::Final : OpenFailure::Retry;
            return false;
        }
        {
            std::lock_guard<std::mutex> lk(mu_);
            st_ = std::move(st);
            if (openCancelled()) { err = "SimTX: stopped"; return false; }
        }
        framer_ = simtx::Framer{};
        simtx::ReceiverStart rs;
        rs.callsign = radioOption(s, "call", "");
        rs.latDeg = radioNumber(s, "lat", 0);
        rs.lonDeg = radioNumber(s, "lon", 0);
        if (rs.latDeg == 0 && rs.lonDeg == 0) { rs.latDeg = simtx::kDefaultLat; rs.lonDeg = simtx::kDefaultLon; }   // never the user's own location
        rs.antenna = radioOption(s, "antenna", "DIPOLE");
        rs.antennaHeightM = (float)radioNumber(s, "height", 10);
        rs.centerHz = std::max(s.centerHz, 0.0);
        rs.sampleRate = simtxRate(s.sampleRate);
        rs.bandwidthHz = (float)rs.sampleRate;
        rs.format = simtx::Int16;
        // one of the user's own stations (signed in): a single-use ticket for it, minted just now (it lasts 60 s)
        std::string ticket;
        const std::string station = radioOption(s, "station", ""), antenna = radioOption(s, "antennaId", "");
        if (!station.empty()) {
            rs.stationId = simtx::uuidBytes(station);
            rs.antennaId = simtx::uuidBytes(antenna);
            std::string te;
            if (rs.stationId.empty()) { err = "SimTX: the chosen station id is not valid"; openFailure_ = OpenFailure::Final; return false; }
            if (!simtx::ticketFor(host, port, station, antenna, ticket, te)) { err = "SimTX: " + te; openFailure_ = OpenFailure::Final; return false; }
        }
        const std::string hello = simtx::preface() + simtx::helloFrame(simtx::RoleReceiver, "OnAir SDR", ONAIR_VERSION, {}, simtx::kProtocolRevision, ticket);
        if (!send(hello + simtx::receiverStartFrame(rs))) { err = "SimTX: the connection to " + addr_ + " dropped"; openFailure_ = OpenFailure::Retry; return false; }
        // the hello result, then the session status and the stream descriptor (the start may follow the hello at once)
        bool accepted = false, bound = false, described = false;
        std::string body;
        simtx::ServerMsg m;
        while (!(accepted && bound && described)) {
            if (!readFrame(body)) { err = "SimTX: " + addr_ + " closed the connection during the start"; openFailure_ = OpenFailure::Retry; return false; }
            if (!simtx::parseServerFrame(body, m)) { err = "SimTX: a frame from " + addr_ + " could not be read"; openFailure_ = OpenFailure::Final; return false; }
            if (m.kind == simtx::ServerMsg::Hello) {
                if (m.status != 1) {
                    err = "SimTX: " + simtx::helloStatusText(m.status) + (m.text.empty() ? "" : " (" + m.text + ")");
                    openFailure_ = m.status == 7 ? OpenFailure::Retry : OpenFailure::Final;
                    return false;
                }
                accepted = true;
            } else if (m.kind == simtx::ServerMsg::Status) {
                if (m.status == simtx::Rejected || m.status == simtx::Ended) {
                    err = "SimTX: the receiver was refused" + (m.text.empty() ? std::string() : ": " + m.text);
                    openFailure_ = OpenFailure::Final;
                    return false;
                }
                if (m.status == simtx::Bound) bound = true;
            } else if (m.kind == simtx::ServerMsg::Descriptor) {
                described = true;
                rate_ = m.sampleRate > 0 ? m.sampleRate : rs.sampleRate;
                format_ = m.format;
            } else if (m.kind == simtx::ServerMsg::Error) {
                err = "SimTX: " + (m.text.empty() ? std::string("error ") + std::to_string(m.status) : m.text);
                openFailure_ = OpenFailure::Final;
                return false;
            } else if (m.kind == simtx::ServerMsg::Iq) {
                pending_.assign(body);   // a block before the descriptor: kept for the stream
                bound = described = true;
                if (rate_ <= 0) rate_ = rs.sampleRate;
            }
        }
        sentHz_ = rs.centerHz;
        sentRate_ = rs.sampleRate;
        lastSeq_ = 0;
        requested_ = s.sampleRate;
        {
            std::lock_guard<std::mutex> lk(mu_);
            if (st_) st_->setReceiveTimeout(kStallMs);
        }
        fprintf(stderr, "SimTX: receiving from %s at %.6f MHz, %d samples/s\n", addr_.c_str(), rs.centerHz / 1e6, (int)rate_);
        fflush(stderr);
        return true;
    }
    bool configure(const TuneSettings& s, std::string& err, bool live) override {
        (void)live;
        const double hz = std::max(s.centerHz, 0.0);
        if (std::fabs(hz - sentHz_) < 0.5) return true;
        if (!send(simtx::retuneFrame(hz, ++reqId_))) { err = "SimTX: the connection to " + addr_ + " dropped"; return false; }
        sentHz_ = hz;
        return true;
    }
    bool restartForRate() const override { return true; }   // a new rate or bandwidth needs a new session
    void closeDevice() override {
        std::lock_guard<std::mutex> lk(mu_);
        if (st_) st_->shutdown();
        st_.reset();
    }
    void streamLoop() override {
        std::string body;
        simtx::ServerMsg m;
        if (!pending_.empty()) { body.swap(pending_); if (simtx::parseServerFrame(body, m)) handle(m); }
        while (run_) {
            if (!readFrame(body)) break;
            if (!simtx::parseServerFrame(body, m)) break;
            if (!handle(m)) break;
        }
        if (run_) {
            DIAG(612904, "The connection to the SimTX server %s was lost, so the source tries to reconnect.", addr_.c_str());
            fprintf(stderr, "SimTX: lost the connection to %s\n", addr_.c_str());
            fflush(stderr);
        }
    }
    void interrupt() override { std::lock_guard<std::mutex> lk(mu_); if (st_) st_->shutdown(); }
    void abortOpen() override { std::lock_guard<std::mutex> lk(mu_); if (st_) st_->shutdown(); }

private:
    // false: the session ended
    bool handle(const simtx::ServerMsg& m) {
        switch (m.kind) {
        case simtx::ServerMsg::Iq: {
            if (m.sequence > 0 && lastSeq_ > 0 && m.sequence > lastSeq_ + 1 && ring_) ring_->noteLost((m.sequence - lastSeq_ - 1) * (uint64_t)std::max<size_t>(lastN_, 1));
            if (m.sequence > 0) lastSeq_ = m.sequence;
            lastN_ = simtx::iqToComplex(m.samples, m.scale, format_, conv_);
            push(conv_.data(), lastN_);
            return true;
        }
        case simtx::ServerMsg::Descriptor:
            format_ = m.format;
            return true;
        case simtx::ServerMsg::Status:
            if (m.status == simtx::Ended || m.status == simtx::Rejected) {
                fprintf(stderr, "SimTX: the session ended%s%s\n", m.text.empty() ? "" : ": ", m.text.c_str());
                fflush(stderr);
                return false;
            }
            return true;
        case simtx::ServerMsg::Error:
            fprintf(stderr, "SimTX: error %d %s\n", m.status, m.text.c_str());
            fflush(stderr);
            return m.requestId != 0;   // 0: the connection as a whole, it closes
        default:
            return true;
        }
    }
    bool readFrame(std::string& body) {
        char b[65536];
        for (;;) {
            const int r = framer_.next(body);
            if (r > 0) return true;
            if (r < 0) return false;
            TlsStream* st;
            { std::lock_guard<std::mutex> lk(mu_); st = st_.get(); }
            if (!st) return false;
            const long k = st->read(b, sizeof b);
            if (k <= 0) return false;
            framer_.feed(b, (size_t)k);
        }
    }
    bool send(const std::string& d) {
        std::lock_guard<std::mutex> lk(mu_);
        return st_ && st_->writeAll(d.data(), d.size());
    }

    std::string addr_;
    std::mutex mu_;
    std::unique_ptr<TlsStream> st_;
    simtx::Framer framer_;
    std::string pending_;
    std::vector<cf32> conv_;
    int format_ = simtx::Int16;
    double sentHz_ = -1;
    int sentRate_ = 0;
    int64_t reqId_ = 0;
    uint64_t lastSeq_ = 0;
    size_t lastN_ = 0;
};

DeviceInfo simtxDevice(const std::string& host, int port) {
    DeviceInfo d;
    d.kind = DeviceInfo::Native;
    d.board = "simtx";
    const bool v6 = host.find(':') != std::string::npos;
    const std::string addr = (v6 ? "[" + host + "]" : host) + ":" + std::to_string(port);
    d.nativeArgs = addr;
    d.serial = addr;
    d.name = host == simtx::kDefaultHost ? std::string("SimTX (game world)") : "SimTX " + addr;
    d.minRateHz = simtx::kMinRate;
    d.maxRateHz = simtx::kMaxRate;
    d.gainMinDb = 0; d.gainMaxDb = 0;
    RadioSetting call; call.type = RadioSetting::Text; call.key = "call"; call.label = "Callsign"; call.restart = true;
    call.help = "Shown to other SimTX players for your receiver. Empty: none.";
    RadioSetting lat; lat.type = RadioSetting::Number; lat.key = "lat"; lat.label = "Latitude"; lat.minV = -90; lat.maxV = 90; lat.step = 0.01; lat.unit = "deg"; lat.def = "0"; lat.restart = true;
    lat.help = "Where your receiver stands in the SimTX world. 0 and 0: the centre of Budapest. Your own location is never sent.";
    RadioSetting lon = lat; lon.key = "lon"; lon.label = "Longitude"; lon.minV = -180; lon.maxV = 180;
    RadioSetting h; h.type = RadioSetting::Number; h.key = "height"; h.label = "Antenna height"; h.minV = 1; h.maxV = 300; h.step = 1; h.unit = "m"; h.def = "10"; h.restart = true;
    h.help = "The height of the simulated antenna above the ground.";
    d.settings = {call, lat, lon,
                  choiceSetting("antenna", "Antenna", "The simulated antenna of your receiver.", {"DIPOLE", "INVERTED_V", "VERTICAL", "MONOPOLE", "YAGI_3EL", "YAGI_5EL", "LOOP", "LONGWIRE", "BEVERAGE"},
                                {"Dipole", "Inverted V", "Vertical", "Monopole", "Yagi (3 elements)", "Yagi (5 elements)", "Loop", "Long wire", "Beverage"}, "DIPOLE", true),
                  h};
    return d;
}

std::unique_ptr<IqSource> makeSimTx(const DeviceInfo& d) { return std::make_unique<SimTxSource>(d.nativeArgs); }

} // namespace native

DeviceInfo simtxRadioDevice(const std::string& host, int port) { return native::simtxDevice(host, port); }

} // namespace dect2
