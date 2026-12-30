// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// See sonde_extpred_net.h.
#include "dect2/sonde/sonde_extpred_net.h"
#include "../net/tls_stream.h"
#include "dect2/common/thread_name.h"
#include "dect2/common/version.h"
#include "dect2/common/timecompat.h"
#include "dect2/tv/iptv.h"
#include <algorithm>
#include <chrono>
#include <iterator>
#include <random>

namespace dect2 {
namespace sondepred {

namespace {
iptv::HttpOptions httpOpts(std::atomic<bool>* cancel) {
    iptv::HttpOptions o;
    o.cancel = cancel;
    o.userAgent = std::string("OnAir-") + ONAIR_VERSION;
    o.connectTimeoutMs = 15000; o.readTimeoutMs = 30000;
    return o;
}
}  // namespace

// ---- Tawhiri ----------------------------------------------------------------------------------------------------------------------
TawhiriClient::~TawhiriClient() { stop(); }

void TawhiriClient::stop() {
    cancel_ = true;
    if (!th_.joinable()) return;
    for (int i = 0; i < 40 && busy_.load(); i++) std::this_thread::sleep_for(std::chrono::milliseconds(50));
    if (busy_.load()) th_.detach(); else th_.join();   // the leaked client outlives a thread that is still ending
}

bool TawhiriClient::request(const std::string& serial, const std::string& base, double lat, double lon, double altM, double unixT, double ascentMs,
                            double burstM, double descentMs, double nowS) {
    if (busy_.load() || cancel_.load()) return false;
    const std::string key = base + '\n' + serial;
    const std::string url = tawhiriUrl(base, lat, lon, altM, unixT, ascentMs, burstM, descentMs);
    if (url.empty()) return false;   // a server that must not be used, or bad numbers
    {
        std::lock_guard<std::mutex> l(mu_);
        auto it = asked_.find(key);
        if (it != asked_.end() && nowS - it->second < minGapS) return false;
        asked_[key] = nowS;
        if (asked_.size() > 64) asked_.erase(asked_.begin());
    }
    if (th_.joinable()) th_.join();
    busy_ = true;
    th_ = namedThread("onair-tawhiri", [this, key, url] {
        std::string body, err, msg;
        iptv::HttpResult hr;
        iptv::HttpOptions o = httpOpts(&cancel_);
        o.keepErrorBody = true;
        std::vector<PathPoint> path;
        bool ok = false;
        if (url.compare(0, 8, "https://") == 0 && !iptv::httpsAvailable()) msg = "your Tawhiri server: this build has no HTTPS support";
        else if (!iptv::httpRequestAll(url, o, body, hr, 4u << 20)) msg = "your Tawhiri server: " + (hr.error.empty() ? std::string("no answer") : hr.error);
        else if (!parseTawhiri(body, path, err)) msg = "your Tawhiri server: " + err;
        else ok = true;
        std::lock_guard<std::mutex> l(mu_);
        if (ok) {
            ForecastWinds w = windsFromPath(path, "your Tawhiri server");
            w.fetchedUnix = systemNowSec();
            if (!w.empty()) { done_[key] = w; count_++; msg = "your Tawhiri server: path received"; }
            else msg = "your Tawhiri server: the path has no winds";
        }
        status_ = msg;
        busy_ = false;
    });
    return true;
}

bool TawhiriClient::get(const std::string& serial, const std::string& base, ForecastWinds& w, unsigned& stamp) const {
    std::lock_guard<std::mutex> l(mu_);
    auto it = done_.find(base + '\n' + serial);
    if (it == done_.end()) return false;
    w = it->second; stamp = count_;
    return true;
}
std::string TawhiriClient::status() const { std::lock_guard<std::mutex> l(mu_); return status_; }

// ---- the feed ---------------------------------------------------------------------------------------------------------------------
PredictionFeedRunner::PredictionFeedRunner() { th_ = namedThread("onair-predfeed", [this] { run(); finished_ = true; }); }
PredictionFeedRunner::~PredictionFeedRunner() { stop(); }

void PredictionFeedRunner::stop() {
    quit_ = true; cancel_ = true;
    { std::lock_guard<std::mutex> l(liveMu_); if (live_) live_->shutdown(); }   // a read that waits returns at once
    if (!th_.joinable()) return;
    for (int i = 0; i < 40 && !finished_.load(); i++) std::this_thread::sleep_for(std::chrono::milliseconds(50));
    if (finished_.load()) th_.join(); else th_.detach();   // the leaked runner outlives a thread that is still ending
}

void PredictionFeedRunner::enable(bool on) { on_ = on; }
void PredictionFeedRunner::heard(const std::string& serial) {
    std::lock_guard<std::mutex> l(mu_);
    heardAt_[serial] = steadyNowSec();
    if (heardAt_.size() > 64) heardAt_.erase(heardAt_.begin());
}
std::vector<PredictionFeed::Prediction> PredictionFeedRunner::snapshot(double maxAgeS) const {
    std::lock_guard<std::mutex> l(mu_);
    std::vector<PredictionFeed::Prediction> v;
    const double now = steadyNowSec();
    for (const auto& kv : latest_) if (now - kv.second.receivedS <= maxAgeS) v.push_back(kv.second);
    return v;
}
std::string PredictionFeedRunner::status() const { std::lock_guard<std::mutex> l(mu_); return status_; }

void PredictionFeedRunner::run() {
    std::random_device rd;
    PredictionFeed feed((uint64_t(rd()) << 32) ^ rd());
    std::unique_ptr<TlsStream> st;
    double connectedS = 0, lastReadS = 0;
    auto setStatus = [this](const std::string& s) { std::lock_guard<std::mutex> l(mu_); status_ = s; };
    // the stream goes away only through here: stop() must never see a pointer to a stream that is gone
    auto release = [&] {
        { std::lock_guard<std::mutex> l(liveMu_); live_ = nullptr; }
        if (st) st->shutdown();
        st.reset();
    };
    auto drop = [&](const std::string& why) {
        release();
        feed.lost(steadyNowSec());
        setStatus("network prediction feed: " + why);
    };
    while (!quit_.load()) {
        const double now = steadyNowSec();
        double lastHeard = 0;   // the newest sonde heard (0: none yet)
        {
            std::lock_guard<std::mutex> l(mu_);
            for (const auto& kv : heardAt_) lastHeard = std::max(lastHeard, kv.second);
        }
        const bool sondeNow = lastHeard > 0 && now - lastHeard < 15;
        if (!on_.load()) {
            if (st) { release(); feed.lost(now); }
            { std::lock_guard<std::mutex> l(mu_); latest_.clear(); status_.clear(); }
            std::this_thread::sleep_for(std::chrono::milliseconds(300));
            continue;
        }
        if (st && now - lastHeard >= kNoSondeS) { drop("no sonde received for 10 minutes"); continue; }
        if (!st) {
            if (!sondeNow) { setStatus("network prediction feed: waiting for a sonde"); std::this_thread::sleep_for(std::chrono::milliseconds(300)); continue; }
            if (!feed.mayConnect(now)) { std::this_thread::sleep_for(std::chrono::milliseconds(300)); continue; }
            // the WSS address from the discovery endpoint, then TLS to it
            std::string body, err;
            iptv::HttpResult hr;
            WssTarget t;
            if (!tlsStreamAvailable()) { feed.lost(now); setStatus("network prediction feed: this build has no TLS"); continue; }
            if (!iptv::httpRequestAll("https://api.v2.sondehub.org/sondes/websocket", httpOpts(&cancel_), body, hr, 64u << 10) || hr.status != 200 || !parseWssUrl(body, t)) {
                feed.lost(now); setStatus("network prediction feed: no address from the discovery service"); continue;
            }
            if (quit_.load()) break;
            st = tlsStreamOpen(t.host, t.port, 8000, false, err);
            if (!st) { feed.lost(now); setStatus("network prediction feed: " + err); continue; }
            { std::lock_guard<std::mutex> l(liveMu_); live_ = st.get(); }
            if (quit_.load()) { release(); break; }   // stop() came while the stream was being opened
            st->setReceiveTimeout(0);   // no receive timeout: the handshake's is cleared and every wait is waitReadable(), so a read is never cut short
            const std::string up = feed.upgradeRequest(t, now);
            if (up.empty() || !st->writeAll(up.data(), up.size())) { drop("could not connect"); continue; }
            connectedS = lastReadS = now;
            setStatus("network prediction feed: connecting");
            continue;
        }
        // sondes being received now go to the feed, then what it wants written
        std::vector<std::string> hs;
        {
            std::lock_guard<std::mutex> l(mu_);
            for (const auto& kv : heardAt_) if (now - kv.second < 15) hs.push_back(kv.first);
        }
        for (const auto& s : hs) feed.heard(s, now);
        const std::string tk = feed.tick(now);
        if (!tk.empty() && !st->writeAll(tk.data(), tk.size())) { drop("connection lost"); continue; }
        // wait for bytes up to 1 s; read() is called only when there are some (or the peer closed)
        if (!st->waitReadable(1000)) {
            const double t2 = steadyNowSec();
            if (feed.state() != PredictionFeed::State::Ready && t2 - connectedS > kHandshakeS) drop("no answer from the server");
            else if (t2 - lastReadS >= kSilenceS) drop("nothing received for 90 s");
            continue;
        }
        char buf[4096];
        const long n = st->read(buf, sizeof buf);
        const double t1 = steadyNowSec();
        if (n <= 0) { drop("connection closed"); continue; }
        lastReadS = t1;
        std::string out, err;
        if (!feed.receive(std::string(buf, (size_t)n), t1, out, err)) { drop(err.empty() ? "connection lost" : err); continue; }
        if (!out.empty() && !st->writeAll(out.data(), out.size())) { drop("connection lost"); continue; }
        if (feed.state() == PredictionFeed::State::Ready) setStatus("network prediction feed: connected");
        auto got = feed.take();
        {
            std::lock_guard<std::mutex> l(mu_);
            for (auto& p : got) latest_[p.serial] = std::move(p);
            // only serials still wanted are kept
            const std::vector<std::string> w = feed.wanted();
            for (auto it = latest_.begin(); it != latest_.end();) it = std::binary_search(w.begin(), w.end(), it->first) ? std::next(it) : latest_.erase(it);
        }
        if (feed.state() != PredictionFeed::State::Ready && t1 - connectedS > kHandshakeS) drop("no answer from the server");
    }
    release();
}

}  // namespace sondepred
}  // namespace dect2
