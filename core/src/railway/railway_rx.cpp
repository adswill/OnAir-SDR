// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KLW and TDCS receivers: the shared demodulator, one message history per protocol.
#include "dect2/railway/railway_rx.h"
#include "dect2/railway/railway_modem.h"
#include <algorithm>
#include <charconv>
#include <cmath>
#include <ctime>
#include <mutex>

namespace dect2 {
namespace {

constexpr size_t kHistory = 400;

ModeTuning tuning(int stdMode, const char* id, const char* name, double mhz) {
    ModeTuning t;
    t.stdMode = stdMode;
    t.id = id;
    t.name = name;
    t.minMhz = 400;
    t.maxMhz = 900;
    t.defMhz = mhz;
    t.sampleRate = 960000;
    t.minSampleRate = 192000;
    t.basebandHz = 150000;
    t.bandwidthMhz = 0.035;
    t.tuneOffsetHz = 50000;
    return t;
}

template <class T>
bool number(const std::string& s, T& v) {
    const auto r = std::from_chars(s.data(), s.data() + s.size(), v);
    return !s.empty() && r.ec == std::errc() && r.ptr == s.data() + s.size();
}

bool unhex(const std::string& s, std::vector<uint8_t>& out) {
    if (s.empty() || s.size() % 2 != 0 || s.size() > 514) return false;
    auto value = [](char c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : -1; };
    out.clear();
    for (size_t i = 0; i < s.size(); i += 2) {
        const int hi = value(s[i]), lo = value(s[i + 1]);
        if (hi < 0 || lo < 0) return false;
        out.push_back(uint8_t(hi * 16 + lo));
    }
    return true;
}

} // namespace

ModeTuning klwTuning() { return tuning(railway::kKlwStandard, "klw", "KLW", 866.2375); }
ModeTuning tdcsTuning() { return tuning(railway::kTdcsStandard, "tdcs", "TDCS", 457.550); }

struct RailwayReceiver::Impl {
    mutable std::mutex mu;
    railway::Protocol protocol = railway::Protocol::Klw;
    RailwayTelemetry tel;
    railway::IqDemod demod;
    std::vector<railway::Message> found;
    std::function<void(const std::string&)> log;
    double rate = 0, offset = 0, centre = 0, lastPublish = 0, lastMessage = -1e9;
    bool ready = false;

    void publish() {
        const double now = demod.timeSec();
        tel.timeSec = now;
        tel.levelDb = float(demod.levelDb());
        tel.cfoHz = demod.cfoHz();
        tel.blocks = demod.syncWords();
        tel.blocksBad = demod.failures();
        tel.state = now - lastMessage < 30.0 ? 2 : 1;
        tel.seq++;
        lastPublish = now;
    }
};

RailwayReceiver::RailwayReceiver(railway::Protocol protocol) : p_(std::make_unique<Impl>()) { p_->protocol = protocol; }
RailwayReceiver::~RailwayReceiver() = default;

void RailwayReceiver::configure(double rate) {
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->rate = rate;
    p_->ready = std::isfinite(rate) && rate >= 192000 && p_->demod.configure(rate);
    p_->demod.setOffset(p_->offset);
    p_->lastPublish = 0;
    p_->lastMessage = -1e9;
    p_->tel.inputRate = rate;
    p_->tel.state = p_->ready ? 1 : 0;
    p_->tel.seq++;
}

void RailwayReceiver::setSignalOffset(double hz) {
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->offset = hz;
    p_->demod.setOffset(hz);
}

void RailwayReceiver::setCenterHz(double hz) {
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->centre = hz;
    p_->tel.centerHz = hz;
}

bool RailwayReceiver::ready() const {
    std::lock_guard<std::mutex> lk(p_->mu);
    return p_->ready;
}

void RailwayReceiver::reset() {
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->demod.reset();
    p_->lastPublish = 0;
    p_->lastMessage = -1e9;
    const uint64_t seq = p_->tel.seq;
    p_->tel = RailwayTelemetry();
    p_->tel.seq = seq + 1;
    p_->tel.inputRate = p_->rate;
    p_->tel.centerHz = p_->centre;
    p_->tel.state = p_->ready ? 1 : 0;
}

void RailwayReceiver::clearMessages() {
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->tel.messages.clear();
    p_->tel.dataValid = false;
    p_->tel.state = p_->ready ? 1 : 0;
    p_->lastMessage = -1e9;
    p_->tel.seq++;
}

void RailwayReceiver::feed(const cf32* iq, size_t n) {
    if (!iq || !n) return;
    std::lock_guard<std::mutex> lk(p_->mu);
    if (!p_->ready) return;
    p_->found.clear();
    p_->demod.feed(iq, n, p_->found);
    bool added = false;
    for (railway::Message& m : p_->found) {
        if (m.protocol != p_->protocol) continue;
        m.wallTime = int64_t(std::time(nullptr));
        p_->lastMessage = m.timeSec;
        auto& list = p_->tel.messages;
        if (list.size() >= kHistory) list.pop_back();
        list.insert(list.begin(), std::move(m));
        p_->tel.blocksOk++;
        p_->tel.dataValid = true;
        p_->tel.state = 2;
        added = true;
        if (p_->log) p_->log(railwaySummary(p_->tel, p_->protocol == railway::Protocol::Klw ? "KLW" : "TDCS"));
    }
    if (added || p_->demod.timeSec() - p_->lastPublish >= 0.25) p_->publish();
}

bool RailwayReceiver::telemetry(RailwayTelemetry& out, uint64_t lastSeq) {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (p_->tel.seq <= lastSeq) return false;
    out = p_->tel;
    return true;
}

// Results file: "cir1", then one line per message: wall time, corrected bits, the frame in hex.
std::string RailwayReceiver::saveResults() const {
    std::lock_guard<std::mutex> lk(p_->mu);
    static const char digits[] = "0123456789abcdef";
    std::string s = "cir1\n";
    for (const auto& m : p_->tel.messages) {
        s += std::to_string((long long)m.wallTime) + '\t' + std::to_string(m.correctedBits) + '\t';
        for (uint8_t b : m.raw) {
            s += digits[b >> 4];
            s += digits[b & 15];
        }
        s += '\n';
    }
    return s;
}

bool RailwayReceiver::loadResults(const std::string& blob) {
    if (blob.compare(0, 5, "cir1\n") != 0) return false;
    std::lock_guard<std::mutex> lk(p_->mu);
    std::vector<railway::Message> messages;
    std::vector<uint8_t> frame;
    for (size_t i = 5; i < blob.size() && messages.size() < kHistory;) {
        const size_t end = std::min(blob.find('\n', i), blob.size());
        const std::string line = blob.substr(i, end - i);
        i = end + 1;
        const size_t a = line.find('\t');
        const size_t b = a == std::string::npos ? a : line.find('\t', a + 1);
        if (b == std::string::npos) return false;
        long long wall = 0;
        int corrected = 0;
        railway::Message m;
        if (!number(line.substr(0, a), wall) || !number(line.substr(a + 1, b - a - 1), corrected) || corrected < 0 || corrected > 258) return false;
        if (!unhex(line.substr(b + 1), frame) || !railway::parseFrame(frame, m) || m.protocol != p_->protocol) return false;
        m.wallTime = wall;
        m.correctedBits = corrected;
        messages.push_back(std::move(m));
    }
    p_->tel.messages = std::move(messages);
    p_->tel.dataValid = !p_->tel.messages.empty();
    p_->tel.seq++;
    return true;
}

void RailwayReceiver::setLogCallback(std::function<void(const std::string&)> cb) {
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->log = std::move(cb);
}

} // namespace dect2
