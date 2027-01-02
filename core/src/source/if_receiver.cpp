// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The link to a receiver whose IF output feeds the radio (see if_receiver.h).
//
// Assumed about the Rohde & Schwarz PR100 (from the manuals' command list and eb200_proto.h, never tried on a real one): SCPI on TCP port
// 5555 (the address box takes another one), "FREQ:MODE CW" for one fixed frequency, "FREQ <Hz>" to tune, "FREQ?" answered by the frequency
// in Hz on one line (an answer with a unit is understood too), and an IF output at 21.4 MHz that is not mirrored (both can be changed).
#include "dect2/source/if_receiver.h"
#include "../net/tcp_client.h"
#include "dect2/common/thread_name.h"
#include "dect2/source/converter.h"
#include "dect2/source/rig_control.h"
#include "eb200_proto.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <mutex>

namespace dect2 {

using Clock = std::chrono::steady_clock;
using std::chrono::milliseconds;

// ---- R&S SCPI over TCP
namespace {

constexpr int kConnectMs = 3000, kReplyMs = 1500, kSendMs = 500, kSliceMs = 50;
constexpr double kSameHz = 1.0;   // receivers answer in whole Hz

class ScpiReceiver : public IfRxDevice {
public:
    ScpiReceiver(std::string host, int port) : host_(std::move(host)), port_(port) {}
    ~ScpiReceiver() override { close(); }
    bool open(std::string& err) override {
        close();
        if (host_.empty()) { err = "type the receiver's address first"; return false; }
        s_ = tcpConnect(host_, port_, kConnectMs, err);
        if (s_ == kBadSock) return false;
#ifdef _WIN32
        DWORD t = kSendMs;
        setsockopt(s_, SOL_SOCKET, SO_SNDTIMEO, (const char*)&t, sizeof t);
#else
        timeval t{0, kSendMs * 1000};
        setsockopt(s_, SOL_SOCKET, SO_SNDTIMEO, &t, sizeof t);
#endif
        return send("FREQ:MODE CW\n", err);   // out of a scan: one fixed frequency
    }
    void close() override {
        if (s_ != kBadSock) { sockShutdown(s_); sockClose(s_); }
        s_ = kBadSock;
        in_.clear();
    }
    bool setHz(double hz, std::string& err) override { return send(eb200::cmdFreq(hz), err); }
    bool getHz(double& hz, std::string& err) override {
        in_.clear();
        std::string line;
        if (!send("FREQ?\n", err) || !readLine(line, err)) return false;
        hz = parseScpiHz(line);
        if (hz > 0) return true;
        err = "the receiver's answer is not a frequency: " + line.substr(0, 40);
        return false;
    }
    void abort() override { abort_ = true; }
private:
    bool send(const std::string& s, std::string& err) {
        if (s_ != kBadSock && sockSendAll(s_, s.data(), s.size())) return true;
        err = "the receiver closed the connection";
        return false;
    }
    // in short waits, so a silent receiver never holds up abort() and no other thread has to touch the socket
    bool readLine(std::string& line, std::string& err) {
        const auto end = Clock::now() + milliseconds(kReplyMs);
        while (true) {
            const size_t nl = in_.find('\n');
            if (nl != std::string::npos) { line = in_.substr(0, nl); in_.erase(0, nl + 1); return true; }
            if (abort_) { err = "stopped"; return false; }
            if (Clock::now() >= end || in_.size() > 4096) { err = "the receiver does not answer (is remote control switched on in it?)"; return false; }
            if (!sockWaitReadable(s_, kSliceMs)) continue;
            char b[512];
            const long long n = sockRecv(s_, b, sizeof b);
            if (n <= 0) { err = "the receiver closed the connection"; return false; }
            in_.append(b, (size_t)n);
        }
    }
    std::string host_, in_;
    int port_;
    sock_t s_ = kBadSock;
    std::atomic<bool> abort_{false};
};

// ---- a receiver Hamlib knows. RigCat can do more (mode, split, PTT): none of that is used here.
class RigReceiver : public IfRxDevice {
public:
    RigReceiver(std::unique_ptr<RigCat> cat, int model, const std::string& path, int baud) : cat_(std::move(cat)) {
        conn_.model = model; conn_.path = path; conn_.baud = baud;   // pttType stays 0: no RTS / DTR line is claimed for keying
    }
    bool open(std::string& err) override {
        if (conn_.model <= 0 || conn_.path.empty()) { err = "choose the receiver first"; return false; }
        return hint(cat_->open(conn_, err), err);
    }
    void close() override { cat_->close(); }
    bool setHz(double hz, std::string& err) override { return hint(cat_->setFreq(hz, err), err); }
    bool getHz(double& hz, std::string& err) override { return hint(cat_->getFreq(hz, err), err); }
private:
    static bool hint(bool ok, std::string& err) { if (!ok) err = hamlibErrorHint(err.empty() ? "the receiver stopped answering" : err); return ok; }
    std::unique_ptr<RigCat> cat_;
    HamlibConn conn_;
};

} // namespace

std::unique_ptr<IfRxDevice> makeScpiReceiver(const std::string& host, int port) { return std::make_unique<ScpiReceiver>(host, port); }
std::unique_ptr<IfRxDevice> makeRigReceiver(std::unique_ptr<RigCat> cat, int model, const std::string& path, int baud) {
    return std::make_unique<RigReceiver>(std::move(cat), model, path, baud);
}

bool splitReceiverAddress(const std::string& addr, std::string& host, int& port) {
    port = kScpiPort;
    std::string tail;
    if (!addr.empty() && addr[0] == '[') {
        const size_t e = addr.find(']');
        if (e == std::string::npos) return false;
        host = addr.substr(1, e - 1);
        tail = addr.substr(e + 1);
    } else {
        const size_t c = addr.find(':');
        const bool v6 = c != std::string::npos && addr.find(':', c + 1) != std::string::npos;   // a bare IPv6 address has no port
        host = v6 ? addr : addr.substr(0, c);
        tail = v6 || c == std::string::npos ? std::string() : addr.substr(c);
    }
    if (host.empty() || host.find_first_of(" \t\r\n/") != std::string::npos) return false;
    if (tail.empty()) return true;
    if (tail[0] != ':' || tail.size() < 2 || tail.size() > 6 || tail.find_first_not_of("0123456789", 1) != std::string::npos) return false;
    port = atoi(tail.c_str() + 1);
    return port >= 1 && port <= 65535;
}

double parseScpiHz(const std::string& line) {
    char* e = nullptr;
    const double v = strtod(line.c_str(), &e);
    if (e == line.c_str() || !std::isfinite(v) || v <= 0) return 0;
    while (*e == ' ') e++;
    switch (*e) {
    case 'k': case 'K': return v * 1e3;
    case 'M': case 'm': return v * 1e6;
    case 'G': case 'g': return v * 1e9;
    default: return v;
    }
}

// ---- the link
struct IfRxLink::Shared {
    std::unique_ptr<IfRxDevice> dev;
    IfRxTiming t;
    mutable std::mutex mu;             // never held while the receiver is talked to
    std::condition_variable cv;
    bool stop = false, done = false;
    double asked = 0;                  // where the receiver should be (0: nobody said yet)
    bool dirty = false;                // asked has not been sent
    uint64_t gen = 0;                  // counts the tune() calls that are to be sent
    bool there = false;                // the receiver confirmed asked
    bool elsewhere = false;            // it was given its time and is somewhere else
    bool knobNew = false;
    double knob = 0;
    std::deque<double> handed;         // frequencies takeKnob() gave out and no tune() brought back yet
    IfRxState st;
};

IfRxLink::IfRxLink(std::unique_ptr<IfRxDevice> dev, const IfRxTiming& t) : s_(std::make_shared<Shared>()) {
    s_->dev = std::move(dev);
    s_->t = t;
    s_->st.phase = IfRxState::Connecting;
    th_ = namedThread("onair-ifrx", &IfRxLink::run, s_);
}

IfRxLink::~IfRxLink() {
    bool done;
    {
        std::unique_lock<std::mutex> lk(s_->mu);
        s_->stop = true;
        s_->dev->abort();
        s_->cv.notify_all();
        done = s_->cv.wait_for(lk, milliseconds(s_->t.stopMs), [&] { return s_->done; });
    }
    // a connection attempt or a Hamlib call to a silent receiver cannot be cut short: that thread owns all it uses and ends by itself
    if (done) th_.join(); else th_.detach();
}

void IfRxLink::tune(double hz) {
    if (!(hz > 0)) return;
    std::lock_guard<std::mutex> lk(s_->mu);
    Shared& s = *s_;
    if (std::fabs(hz - s.asked) < kSameHz / 2) return;
    for (size_t i = 0; i < s.handed.size(); i++)
        if (std::fabs(hz - s.handed[i]) < kSameHz / 2) {   // OnAir followed the knob: the receiver is there, or already further
            s.handed.erase(s.handed.begin(), s.handed.begin() + (long)i + 1);
            s.asked = hz;
            return;
        }
    s.asked = hz;
    s.dirty = true;
    s.gen++;
    s.there = s.elsewhere = s.knobNew = false;
    if (s.st.phase == IfRxState::Up) s.st.status.clear();   // "did not go there" was about the frequency before
    s.handed.clear();
    s.cv.notify_all();
}

bool IfRxLink::tuneAndWait(double hz, int ms, std::string& err) {
    tune(hz);
    std::unique_lock<std::mutex> lk(s_->mu);
    Shared& s = *s_;
    s.cv.wait_for(lk, milliseconds(ms), [&] { return s.there || s.elsewhere || s.stop; });
    if (s.there && std::fabs(hz - s.asked) < kSameHz) return true;
    err = "the receiver at the IF input: " + (s.st.status.empty() ? std::string("no answer in time") : s.st.status);
    return false;
}

bool IfRxLink::takeKnob(double& hz) {
    std::lock_guard<std::mutex> lk(s_->mu);
    if (!s_->knobNew) return false;
    s_->knobNew = false;
    hz = s_->knob;
    s_->handed.push_back(hz);
    if (s_->handed.size() > 32) s_->handed.pop_front();
    return true;
}

IfRxState IfRxLink::state() const { std::lock_guard<std::mutex> lk(s_->mu); return s_->st; }

void IfRxLink::run(std::shared_ptr<Shared> sp) {
    Shared& s = *sp;
    bool open = false;
    int retry = s.t.retryMs;
    Clock::time_point sentAt{};
    std::unique_lock<std::mutex> lk(s.mu);
    const auto lost = [&](const std::string& why) {   // with the lock; the receiver is tried again after a while
        s.st.phase = IfRxState::Down;
        s.st.status = why;
        s.there = false;
        s.cv.notify_all();
        lk.unlock();
        s.dev->close();
        lk.lock();
        open = false;
        s.cv.wait_for(lk, milliseconds(retry), [&] { return s.stop; });
        retry = std::min(retry * 2, s.t.maxRetryMs);
    };
    while (!s.stop) {
        std::string err;
        if (!open) {
            lk.unlock();
            const bool ok = s.dev->open(err);
            lk.lock();
            if (s.stop) break;
            if (!ok) { lost(err); continue; }
            open = true;   // "Up" only once it answers
        }
        const double want = s.asked;
        const uint64_t gen = s.gen;
        const bool send = s.dirty;
        s.dirty = false;
        lk.unlock();
        double hz = 0;
        const bool sent = !send || s.dev->setHz(want, err);
        if (send) sentAt = Clock::now();
        const bool ok = sent && s.dev->getHz(hz, err);
        lk.lock();
        if (s.stop) break;
        if (!ok) {
            if (send) s.dirty = true;   // it may not have got it: said again after the reconnect
            lost(err);
            continue;
        }
        retry = s.t.retryMs;
        if (s.st.phase != IfRxState::Up) s.st.status.clear();   // what was wrong with the link is over
        s.st.phase = IfRxState::Up;
        s.st.hz = hz;
        if (s.gen != gen) continue;   // tuned again meanwhile: this reading is about the frequency before
        int wait = s.t.pollMs;
        if (std::fabs(hz - s.asked) <= kSameHz) {
            s.there = true;
            s.knobNew = false;         // turned away and back before anybody looked
            s.cv.notify_all();
        } else if (s.asked > 0 && !s.there && Clock::now() - sentAt < milliseconds(s.t.graceMs)) {
            wait = std::min(wait, 50);
        } else {
            if (s.there || s.asked <= 0) s.st.status.clear();   // turned at its own knob
            else if (!s.elsewhere) {   // it never went where it was sent (out of its range, or its remote control is locked)
                char b[120];
                snprintf(b, sizeof b, "the receiver stays on %.6f MHz, it did not go to %.6f MHz", hz / 1e6, s.asked / 1e6);
                s.st.status = b;
            }
            s.elsewhere = true;
            s.knob = hz;
            s.knobNew = true;
            s.cv.notify_all();
        }
        s.cv.wait_for(lk, milliseconds(wait), [&] { return s.stop || s.dirty; });
    }
    lk.unlock();
    s.dev->close();
    lk.lock();
    s.done = true;
    s.cv.notify_all();
}

// ---- the settings
namespace {
std::string get(const std::map<std::string, std::string>& r, const char* k) { const auto it = r.find(k); return it != r.end() ? it->second : std::string(); }
}

bool ifReceiverSteered(const std::map<std::string, std::string>& r) {
    return get(r, convKeyPreset()) == ifReceiverPreset() && get(r, convKeyControl()) != "hand" && converterFromRadio(r).active;
}

std::string ifReceiverKey(const std::map<std::string, std::string>& r) {
    if (!ifReceiverSteered(r)) return {};
    return get(r, convKeyControl()) == "rig" ? "rig " + get(r, convKeyRig()) : "net " + get(r, convKeyAddress());
}

std::shared_ptr<IfRxLink> ifReceiverLink(const std::map<std::string, std::string>& r) {
    const std::string key = ifReceiverKey(r);
    if (key.empty()) return nullptr;
    static std::mutex mu;
    static std::map<std::string, std::weak_ptr<IfRxLink>> links;
    std::lock_guard<std::mutex> lk(mu);
    for (auto it = links.begin(); it != links.end();) it = it->second.expired() ? links.erase(it) : std::next(it);
    if (const auto it = links.find(key); it != links.end()) if (auto l = it->second.lock()) return l;
    std::unique_ptr<IfRxDevice> dev;
    if (get(r, convKeyControl()) == "rig") {
        int model = 0, baud = 0;
        std::string path;
        parseHamlibSerial(get(r, convKeyRig()), model, path, baud);   // an empty one: the link says what is missing
        dev = makeRigReceiver(makeHamlibCat(), model, path, baud);
    } else {
        std::string host;
        int port = kScpiPort;
        if (!splitReceiverAddress(get(r, convKeyAddress()), host, port)) host.clear();
        dev = makeScpiReceiver(host, port);
    }
    auto l = std::make_shared<IfRxLink>(std::move(dev));
    links[key] = l;
    return l;
}

bool ifReceiverAddressOk(const std::string& key, const std::string& v) {
    if (v.empty()) return true;
    std::string s;
    int a = 0, b = 0;
    return key == convKeyRig() ? parseHamlibSerial(v, a, s, b) : splitReceiverAddress(v, s, a);
}

} // namespace dect2
