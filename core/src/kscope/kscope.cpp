// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/kscope/kscope.h"
#include "dect2/common/endian.h"
#include "dect2/common/timecompat.h"
#include "dect2/esp32/esp32_port.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

namespace dect2 {
namespace kscope {

namespace {
uint32_t tenHz(double hz) { return (uint32_t)std::llround(std::max(0.0, hz) / 10.0); }
}  // namespace

std::vector<uint8_t> frame(uint8_t type, const std::vector<uint8_t>& payload) {
    std::vector<uint8_t> f = {0xAB, 0xCD, type, (uint8_t)payload.size()};
    uint8_t sum = (uint8_t)(type + payload.size());
    for (uint8_t b : payload) { f.push_back(b); sum = (uint8_t)(sum + b); }
    f.push_back(sum);
    return f;
}
std::vector<uint8_t> helloFrame() { return frame(Hello, {}); }
std::vector<uint8_t> aliveFrame() { return frame(Alive, {}); }
std::vector<uint8_t> stopFrame() { return frame(Stop, {}); }

std::vector<uint8_t> rangeFrame(double firstHz, double stepHz, int count, Wait wait) {
    std::vector<uint8_t> p;
    endian::putLe32(p, tenHz(firstHz));
    // the step in 10 Hz; 833 is the radio's code for the exact 25/3 kHz raster
    const uint16_t step = std::fabs(stepHz - 25000.0 / 3) < 5 ? 833 : (uint16_t)std::max(1L, std::min(65535L, std::lround(stepHz / 10.0)));
    endian::putLe16(p, step);
    endian::putLe16(p, (uint16_t)std::max(1, std::min(65535, count)));
    p.push_back((uint8_t)wait);
    return frame(Range, p);
}

std::vector<uint8_t> listenFrame(double hz, bool am) {
    std::vector<uint8_t> p;
    endian::putLe32(p, tenHz(hz));
    p.push_back(am ? 1 : 0);
    return frame(Listen, p);
}

double channelHz(double firstHz, double stepHz, int k) {
    if (std::fabs(stepHz - 25000.0 / 3) < 5) return firstHz + 10.0 * std::floor((2500.0 * k + 1) / 3);
    return firstHz + 10.0 * std::lround(stepHz / 10.0) * k;
}

void Parser::feed(const uint8_t* p, size_t n) { buf_.insert(buf_.end(), p, p + n); }

bool Parser::next(uint8_t& type, std::vector<uint8_t>& payload) {
    size_t i = 0;
    bool got = false;
    while (i + 5 <= buf_.size()) {
        if (buf_[i] != 0xAB || buf_[i + 1] != 0xCD) { i++; dropped_++; continue; }
        const size_t len = buf_[i + 3];
        if (len > kMaxPayload) { i++; dropped_++; continue; }
        if (i + 5 + len > buf_.size()) break;   // not all here yet
        uint8_t sum = (uint8_t)(buf_[i + 2] + len);
        for (size_t k = 0; k < len; k++) sum = (uint8_t)(sum + buf_[i + 4 + k]);
        if (sum != buf_[i + 4 + len]) { i++; dropped_++; continue; }   // a false start inside other bytes
        type = buf_[i + 2];
        payload.assign(buf_.begin() + (long)(i + 4), buf_.begin() + (long)(i + 4 + len));
        i += 5 + len;
        got = true;
        break;
    }
    buf_.erase(buf_.begin(), buf_.begin() + (long)i);
    return got;
}

bool parsePoints(const std::vector<uint8_t>& p, PointsMsg& out) {
    if (p.size() < 4) return false;
    const int n = p[3];
    if ((int)p.size() < 4 + n) return false;
    out.list = (p[0] & 0x01) != 0;
    out.last = (p[0] & 0x40) != 0;
    out.first = p[1] | (p[2] << 8);
    out.dbm.resize((size_t)n);
    for (int k = 0; k < n; k++) out.dbm[(size_t)k] = p[(size_t)(4 + k)] ? (float)p[(size_t)(4 + k)] - 160.f : std::numeric_limits<float>::quiet_NaN();
    return true;
}

Scope::~Scope() { close(); }

bool Scope::open(const std::string& port, std::string& err) {
    auto sp = esp32::openSerial(port, kBaud, err);
    if (!sp) return false;
    return open(std::move(sp));
}

bool Scope::open(std::unique_ptr<esp32::SerialPort> port) {
    close();
    if (!port) return false;
    port_ = std::move(port);
    run_ = true;
    send(helloFrame());
    lastAlive_ = steadyNowSec();
    th_ = std::thread([this] { reader(); });
    return true;
}

void Scope::close() {
    if (run_.exchange(false) && port_) send(stopFrame());
    if (th_.joinable()) th_.join();
    if (port_) { port_->close(); port_.reset(); }
}

bool Scope::send(const std::vector<uint8_t>& f) { std::lock_guard<std::mutex> lk(wmu_); return port_ && port_->write(f.data(), f.size()); }   // the window and the keep-alive both write

bool Scope::setRange(double startHz, double stopHz, double stepHz, Wait wait) {
    if (!connected() || !(stepHz > 0) || !(stopHz > startHz)) return false;
    const int count = std::max(1, std::min(65535, (int)std::floor((stopHz - startHz) / stepHz) + 1));
    { std::lock_guard<std::mutex> lk(mu_); sw_ = Sweep{}; sw_.firstHz = startHz; sw_.stepHz = stepHz; sw_.dbm.assign((size_t)count, std::numeric_limits<float>::quiet_NaN()); }
    return send(rangeFrame(startHz, stepHz, count, wait));
}

bool Scope::listen(double hz, bool am) { return connected() && send(listenFrame(hz, am)); }
bool Scope::stop() { return connected() && send(stopFrame()); }

Sweep Scope::sweep() const { std::lock_guard<std::mutex> lk(mu_); return sw_; }
std::string Scope::portName() const { return port_ ? port_->name() : std::string(); }

void Scope::reader() {
    Parser ps;
    uint8_t buf[512];
    while (run_) {
        const int n = port_->read(buf, sizeof buf, 100);
        if (n < 0) { run_ = false; break; }   // the radio was unplugged
        if (n > 0) ps.feed(buf, (size_t)n);
        uint8_t type; std::vector<uint8_t> pl;
        while (ps.next(type, pl)) {
            PointsMsg m;
            if (type != Points || !parsePoints(pl, m) || m.list) continue;
            std::lock_guard<std::mutex> lk(mu_);
            for (size_t k = 0; k < m.dbm.size(); k++) { const size_t i = (size_t)m.first + k; if (i < sw_.dbm.size()) sw_.dbm[i] = m.dbm[k]; }
            if (m.last) sw_.sweeps++;
        }
        if (steadyNowSec() - lastAlive_ > 2.0) { send(aliveFrame()); lastAlive_ = steadyNowSec(); }   // the radio stops when it hears nothing for 5 s
    }
}

}  // namespace kscope
}  // namespace dect2
