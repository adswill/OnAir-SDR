// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/tx/tx_netsink.h"
#include "dect2/source/offset_tune.h"
#include "dect2/tx/tx.h"
#include "dect2/tx/tx_activity.h"
#include "dect2/tx/tx_iqstream.h"
#include "dect2/audio/audioout.h"
#include "../net/tcp_client.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <thread>
#include <vector>
#ifndef _WIN32
#include <netdb.h>
#endif

namespace dect2 {

namespace {

// Writes at the pace of the signal's own rate (nothing in a socket or a sound card ring does it for us), `lead` seconds ahead of the wall clock: the far end
// holds that much signal in the socket, so a sender that wakes late, a loaded machine or a stall of the link takes the lead down instead of opening a
// hole in the signal. `next` is the time at which everything written so far has been played by a far end that started with the first write.
struct Pacer {
    double rate = 1e6, lead = 0;
    std::chrono::steady_clock::time_point next;
    void start(double r, double leadSec) { rate = r > 0 ? r : 1e6; lead = leadSec > 0 ? leadSec : 0; next = std::chrono::steady_clock::now(); }
    double lastSleepMs = 0, lastOvershootMs = 0, lastBehindMs = 0, aheadMs = 0;   // KAAL_TX_DEBUG: what the last wait() did
    void wait(size_t n) {
        const auto now = std::chrono::steady_clock::now();
        lastBehindMs = std::chrono::duration<double, std::milli>(now - next).count();   // > 0: all that was written has been played already: the far end ran dry
        if (next < now) next = now;   // a hole already happened: no catching up on what the far end has lost
        next += std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>((double)n / rate));
        const auto due = next - std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(lead));
        lastSleepMs = std::chrono::duration<double, std::milli>(due - now).count();
        if (due > now) std::this_thread::sleep_until(due);
        const auto woke = std::chrono::steady_clock::now();
        lastOvershootMs = lastSleepMs > 0 ? std::chrono::duration<double, std::milli>(woke - due).count() : 0;   // how late the wake-up was
        aheadMs = std::chrono::duration<double, std::milli>(next - woke).count();   // signal the far end holds (not yet played)
    }
};

class NetTxSink : public TxSink {
public:
    explicit NetTxSink(const TxNetConfig& c) : cfg_(c) {}
    ~NetTxSink() override { close(); }
    bool open(const TxTune& t, std::string& err) override {
        rate_ = t.sampleRate > 0 ? t.sampleRate : 1e6;
        centre_ = txRadioHz(t);   // where the signal sits on the dial, as a radio would send it
        pace_.start(rate_, cfg_.toListener ? cfg_.leadSec : 0.0);
        seq_ = 0;
        if (cfg_.counters) { cfg_.counters->samples = 0; cfg_.counters->clients = 0; cfg_.counters->rateHz = rate_; }
        if (cfg_.port < 1 || cfg_.port > 65535) { err = "the port must be 1 to 65535"; return false; }
        if (cfg_.toListener) {
            const std::string host = cfg_.host.empty() ? "127.0.0.1" : cfg_.host;
            std::string e;
            sock_ = tcpConnect(host, cfg_.port, 3000, e);
            if (sock_ == kBadSock) {
                err = e + ". In SimTX choose the transmission source GNU Radio IQ with IQ port " + std::to_string(cfg_.port) + " and start it first, then send again";
                return false;
            }
            sockSetNonBlocking(sock_, true);
            if (cfg_.leadSec > 0) {   // the kernel's send ring holds the lead, so the sender thread never waits for the far end's read
                const int want = (int)std::min(8.0 * 1048576, std::max(1048576.0, cfg_.leadSec * rate_ * sizeof(cf32) + 262144.0));
                setsockopt(sock_, SOL_SOCKET, SO_SNDBUF, (const char*)&want, sizeof want);
            }
            const TxModeSpec* m = txModeById(cfg_.modeId);
            mix_.set(m ? -txModeTuneOffsetHz(*m) : 0.0, rate_);   // the generator's signal sits tuneOffsetHz below the middle of the IQ
            if (cfg_.counters) cfg_.counters->clients = 1;
            txActivityBegin(); active_ = true;
        } else if (cfg_.udp) {
            netInit();
            to_ = {};
            to_.sin_family = AF_INET;
            to_.sin_port = htons((uint16_t)cfg_.port);
            if (inet_pton(AF_INET, cfg_.host.empty() ? "127.0.0.1" : cfg_.host.c_str(), &to_.sin_addr) != 1) {
                addrinfo hints{}, *res = nullptr;
                hints.ai_family = AF_INET; hints.ai_socktype = SOCK_DGRAM;
                if (dect2::netgate::resolve(cfg_.host.c_str(), nullptr, &hints, &res) != 0 || !res) { err = "the address \"" + cfg_.host + "\" was not found"; return false; }
                to_.sin_addr = ((sockaddr_in*)res->ai_addr)->sin_addr;
                freeaddrinfo(res);
            }
            sock_ = socket(AF_INET, SOCK_DGRAM, 0);
            if (sock_ == kBadSock) { err = "no UDP socket"; return false; }
            int big = 4 << 20;
            setsockopt(sock_, SOL_SOCKET, SO_SNDBUF, (const char*)&big, sizeof big);
            const unsigned char ttl = 4;
            if ((ntohl(to_.sin_addr.s_addr) >> 28) == 14) setsockopt(sock_, IPPROTO_IP, IP_MULTICAST_TTL, (const char*)&ttl, sizeof ttl);
        } else {
            TxIqStreamConfig c;
            c.enabled = true; c.port = cfg_.port; c.bindAddr = cfg_.host.empty() ? "127.0.0.1" : cfg_.host; c.packets = true; c.metaPort = false;
            std::string e;
            tcp_ = std::make_unique<TxIqStream>();
            if (!tcp_->start(c, rate_, centre_, cfg_.modeId, e)) { err = e; tcp_.reset(); return false; }
        }
        return true;
    }
    bool write(const cf32* x, size_t n, std::string& err) override {
        if (cfg_.toListener) {
            if (sock_ == kBadSock) { err = "the connection is closed"; return false; }
            const auto tIn = std::chrono::steady_clock::now();
            iq_.assign(x, x + n);
            mix_.mix(iq_.data(), n);
            sendWaits_ = 0; sendWaitMs_ = 0;
            const bool sentOk = sendBare((const char*)iq_.data(), n * sizeof(cf32));
            if (dbg_) {   // where the time of one write() went: the socket (a full buffer: the far end is not reading) or the pacer's sleep
                const auto tSent = std::chrono::steady_clock::now();
                const double sockMs = std::chrono::duration<double, std::milli>(tSent - tIn).count();
                pace_.wait(n);
                const double wallMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - tIn).count();
                const double ownMs = 1000.0 * (double)n / rate_;
                if (wallMs > ownMs + 20 || sockMs > 20)
                    fprintf(stderr, "[kaal-tx] sink write of %zu samples: %.1f ms in total (own pace %.1f ms): socket send %.1f ms (%d waits for a full buffer, %.0f ms waiting), pacer asked %.1f ms (late by %.1f ms before it), woke %.1f ms late, far end holds %.0f ms\n",
                            n, wallMs, ownMs, sockMs, sendWaits_, sendWaitMs_, pace_.lastSleepMs, pace_.lastBehindMs > 0 ? pace_.lastBehindMs : 0.0, pace_.lastOvershootMs, pace_.aheadMs);
                paced_ = true;
            }
            if (!sentOk) {   // the host's float layout is little endian on every platform OnAir runs on
                if (cfg_.counters) cfg_.counters->clients = 0;
                char hz[32];
                snprintf(hz, sizeof hz, "%.0f", rate_);
                err = "the program at " + cfg_.host + ":" + std::to_string(cfg_.port) + " closed the connection or stopped taking samples. Check that SimTX's Bandwidth is " + hz + ", the sample rate being sent";
                return false;
            }
        } else if (cfg_.udp) {
            for (size_t off = 0; off < n; off += kTxNetPairsPerPacket) {
                pkt_.clear();
                txIqPacket(x + off, std::min(kTxNetPairsPerPacket, n - off), seq_++, rate_, centre_, pkt_);
                sockSendTo(sock_, pkt_.data(), pkt_.size(), to_);   // a datagram that is not taken is lost, like on the air: never an error
            }
        } else {
            tcp_->push(x, n);
            if (cfg_.counters) cfg_.counters->clients = tcp_->clients();
        }
        if (cfg_.counters) cfg_.counters->samples += n;
        if (paced_) paced_ = false; else pace_.wait(n);
        return true;
    }
    bool retune(const TxTune& t, std::string&) override { centre_ = txRadioHz(t); return true; }   // the next packets carry the new centre (UDP; TCP keeps the one it started with)
    void close() override {
        if (sock_ != kBadSock && cfg_.toListener) endStream();
        if (sock_ != kBadSock) { sockClose(sock_); sock_ = kBadSock; }
        tcp_.reset();
        if (active_) { txActivityEnd(); active_ = false; }
    }
    double sampleRate() const override { return rate_; }
    std::string name() const override { return cfg_.toListener ? "network (SimTX / GNU Radio)" : cfg_.udp ? "network (UDP)" : "network (TCP)"; }
    bool takesIq() const override { return true; }
    bool basebandOnly() const override { return true; }
    bool anyRate() const override { return cfg_.toListener; }
private:
    // The program on the other end keeps what it has already been given and may go on sending it (or hold its last block) after the stream ends, so the
    // last thing it holds must be silence: a short run of zeros that fits in the socket, then a clean end of the stream (never waits more than 100 ms)
    void endStream() {
        const size_t n = (size_t)std::max(4096.0, std::min(32768.0, rate_ * 0.25));
        const std::vector<cf32> zeros(n, cf32(0.f, 0.f));
        const char* p = (const char*)zeros.data();
        size_t left = n * sizeof(cf32);
        for (int waited = 0; left > 0 && waited < 100;) {
            const long long r = sockSend(sock_, p, left);
            if (r > 0) { p += r; left -= (size_t)r; continue; }
            sockWait(sock_, true, 10);
            waited += 10;
        }
        sockShutdown(sock_);
    }
    // all the bytes, or false: the program is gone, or took nothing for two seconds (never blocks Stop for longer)
    bool sendBare(const char* p, size_t n) {
        int waited = 0;
        while (n > 0) {
            if (cfg_.cancel && cfg_.cancel->load()) return false;
            if (sockPeekClosed(sock_) == 0) return false;
            const long long r = sockSend(sock_, p, n);
            if (r > 0) { p += r; n -= (size_t)r; waited = 0; continue; }
#ifdef _WIN32
            if (WSAGetLastError() != WSAEWOULDBLOCK) return false;
#else
            if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) return false;
#endif
            if (waited >= 2000) return false;
            const auto w0 = std::chrono::steady_clock::now();
            sockWait(sock_, true, 50);
            sendWaits_++;
            sendWaitMs_ += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - w0).count();
            waited += 50;
        }
        return true;
    }
    TxNetConfig cfg_;
    const bool dbg_ = getenv("KAAL_TX_DEBUG") && getenv("KAAL_TX_DEBUG")[0] == '1';
    bool paced_ = false, active_ = false;
    int sendWaits_ = 0;
    double sendWaitMs_ = 0;
    OffsetMixer mix_;
    std::vector<cf32> iq_;
    double rate_ = 1e6, centre_ = 0;
    Pacer pace_;
    sock_t sock_ = kBadSock;
    sockaddr_in to_{};
    std::unique_ptr<TxIqStream> tcp_;
    std::vector<uint8_t> pkt_;
    uint32_t seq_ = 0;
};

class AudioTxSink : public TxSink {
public:
    explicit AudioTxSink(const TxAudioConfig& c) : cfg_(c) {}
    ~AudioTxSink() override { close(); }
    bool open(const TxTune& t, std::string& err) override {
        rate_ = t.sampleRate > 0 ? t.sampleRate : 48000;
        out_ = std::make_unique<AudioOut>();
        out_->setDevice(cfg_.device);
        if (!out_->start((int)std::lround(rate_), 2)) { err = "the sound card could not be opened at " + std::to_string((int)std::lround(rate_)) + " Hz (try 48000 Hz or another device)"; out_.reset(); return false; }
        out_->setStartThreshold((int)(rate_ * 0.05));
        if (cfg_.counters) { cfg_.counters->samples = 0; cfg_.counters->rateHz = rate_; }
        return true;
    }
    bool write(const cf32* x, size_t n, std::string&) override {
        buf_.resize(n * 2);
        const float g = std::max(0.f, std::min(1.f, cfg_.level));
        for (size_t i = 0; i < n; i++) {
            const float l = std::max(-1.f, std::min(1.f, x[i].real() * g));
            const float r = cfg_.mono ? l : std::max(-1.f, std::min(1.f, x[i].imag() * g));
            buf_[2 * i] = l; buf_[2 * i + 1] = r;
        }
        size_t done = 0;
        while (done < n) {   // the ring takes what fits; the sound card's own clock is the pace
            const int room = (int)(rate_ * 0.4) - out_->bufferedFrames();
            if (room <= 0) { std::this_thread::sleep_for(std::chrono::milliseconds(4)); continue; }
            const int m = (int)std::min<size_t>(n - done, (size_t)room);
            out_->write(buf_.data() + 2 * done, m);
            done += (size_t)m;
        }
        if (cfg_.counters) cfg_.counters->samples += n;
        return true;
    }
    void close() override { if (out_) { out_->stop(); out_.reset(); } }
    double sampleRate() const override { return rate_; }
    std::string name() const override { return "sound card"; }
    bool basebandOnly() const override { return true; }
    bool takesIq() const override { return false; }   // the mode's tuning offset is a radio's: the cable carries the signal as made
private:
    TxAudioConfig cfg_;
    double rate_ = 48000;
    std::unique_ptr<AudioOut> out_;
    std::vector<float> buf_;
};

} // namespace

double txListenerRate(double chosenHz, double minHz) {
    if (chosenHz > 0) return chosenHz;
    for (double r : {48000.0, 96000.0, 192000.0, 250000.0, 500000.0, 1e6, 2e6, 5e6, 10e6})
        if (r >= minHz) return r;
    return minHz;
}

std::unique_ptr<TxSink> makeNetTxSink(const TxNetConfig& c) { return std::make_unique<NetTxSink>(c); }
std::unique_ptr<TxSink> makeAudioTxSink(const TxAudioConfig& c) { return std::make_unique<AudioTxSink>(c); }

} // namespace dect2
