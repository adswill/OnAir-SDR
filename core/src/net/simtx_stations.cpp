// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// See dect2/net/simtx_stations.h.
#include "dect2/net/simtx_stations.h"
#include "tls_stream.h"
#include <algorithm>
#include <chrono>

#ifndef ONAIR_VERSION
#define ONAIR_VERSION "dev"
#endif

namespace dect2::simtx {

namespace {
int64_t nowMs() { return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
}

std::vector<TxMark> txMarks(const std::vector<Station>& stations) {
    std::vector<TxMark> out;
    for (const auto& st : stations)
        for (const auto& s : st.sessions) {
            if (!s.tx || !(s.frequencyHz > 0)) continue;
            TxMark m;
            m.frequencyHz = s.frequencyHz;
            m.bandwidthHz = s.bandwidthHz;
            m.powerW = s.powerW;
            m.callsign = !s.callsign.empty() ? s.callsign : st.callsign;
            m.modulation = s.modulation;
            m.station = st.name;
            if (s.hasPos) { m.latDeg = s.latDeg; m.lonDeg = s.lonDeg; m.hasPos = true; }
            else if (st.hasPos) { m.latDeg = st.latDeg; m.lonDeg = st.lonDeg; m.hasPos = true; }
            out.push_back(std::move(m));
        }
    std::sort(out.begin(), out.end(), [](const TxMark& a, const TxMark& b) { return a.frequencyHz < b.frequencyHz; });
    return out;
}

void StationPoller::start(const std::string& host, int port, int everySec, bool plain) {
    stop();
    run_ = true;
    { std::lock_guard<std::mutex> lk(mu_); status_ = "connecting to " + host; }
    th_ = std::thread(&StationPoller::loop, this, host, port, std::max(everySec, 3), plain);   // the server asks for a few seconds between polls at least
}

void StationPoller::stop() {
    run_ = false;
    { std::lock_guard<std::mutex> lk(mu_); if (stream_) stream_->shutdown(); }
    if (th_.joinable()) th_.join();
    std::lock_guard<std::mutex> lk(mu_);
    stream_.reset();
}

std::vector<TxMark> StationPoller::marks() const { std::lock_guard<std::mutex> lk(mu_); return marks_; }
std::string StationPoller::status() const { std::lock_guard<std::mutex> lk(mu_); return status_; }

void StationPoller::loop(std::string host, int port, int everySec, bool plain) {
    auto setStatus = [&](const std::string& s) { std::lock_guard<std::mutex> lk(mu_); status_ = s; };
    auto sleepFor = [&](int sec) { for (int i = 0; i < sec * 10 && run_; i++) std::this_thread::sleep_for(std::chrono::milliseconds(100)); };
    int64_t req = 0;
    int backoff = 5;
    while (run_) {
        std::string err;
        std::shared_ptr<TlsStream> st(tlsStreamOpen(host, port, 8000, plain, err).release());
        if (!st) { setStatus("no station list: " + err); sleepFor(backoff); backoff = std::min(backoff * 2, 120); continue; }
        { std::lock_guard<std::mutex> lk(mu_); stream_ = st; }
        st->setReceiveTimeout(15000);
        Framer fr;
        std::string body;
        ServerMsg m;
        char buf[65536];
        auto readFrame = [&]() -> bool {
            for (;;) {
                const int r = fr.next(body);
                if (r > 0) return true;
                if (r < 0) return false;
                const long k = st->read(buf, sizeof buf);
                if (k <= 0) return false;
                fr.feed(buf, (size_t)k);
            }
        };
        bool ok = st->writeAll(preface().data(), 8);
        const std::string hello = helloFrame(RoleControl, "OnAir SDR", ONAIR_VERSION);
        ok = ok && st->writeAll(hello.data(), hello.size());
        bool accepted = false;
        while (ok && run_ && !accepted) {
            ok = readFrame() && parseServerFrame(body, m);
            if (!ok) break;
            if (m.kind == ServerMsg::Hello) {
                if (m.status != 1) { setStatus("no station list: " + helloStatusText(m.status)); ok = false; if (m.status != 7) backoff = 120; }
                else accepted = true;
            }
        }
        if (accepted) backoff = 5;
        while (ok && run_) {
            const std::string q = listStationsFrame(++req, true);
            if (!st->writeAll(q.data(), q.size())) break;
            bool got = false;
            while (run_ && !got) {
                if (!readFrame() || !parseServerFrame(body, m)) { ok = false; break; }
                if (m.kind == ServerMsg::Stations && m.requestId == req) {
                    std::vector<TxMark> t = txMarks(m.stations);
                    const size_t n = t.size();
                    { std::lock_guard<std::mutex> lk(mu_); marks_.swap(t); status_ = std::to_string(n) + (n == 1 ? " transmitter" : " transmitters") + " in SimTX"; }
                    updatedMs_ = nowMs();
                    got = true;
                } else if (m.kind == ServerMsg::Error && m.requestId == req) {
                    setStatus("no station list: " + m.text);
                    got = true;
                }
            }
            if (ok) sleepFor(everySec);
        }
        { std::lock_guard<std::mutex> lk(mu_); stream_.reset(); }
        if (run_) sleepFor(backoff);
    }
}

} // namespace dect2::simtx
