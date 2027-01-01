// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "../../core/src/net/tcp_client.h"
#include "../../core/src/source/native_common.h"
#include "dect2/engine/engine.h"
#include "dect2/engine/mode_tuning.h"
#include "dect2/general/general_tel.h"
#include "dect2/net/netradio.h"
#include "dect2/net/share.h"
#include <atomic>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <thread>
#include <vector>
#ifndef _WIN32
#include <csignal>
#endif

using namespace dect2;

static int fails = 0;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

// A fake rtl_tcp server: greets with "RTL0" (R820T, 29 gains), streams I=200, Q=50 and records every command it gets
struct FakeServer {
    sock_t ls = kBadSock;
    int port = 0;
    std::thread th;
    std::atomic<bool> run{true}, dropNow{false}, pause{false};   // pause: keep the connection, send nothing (a stalled link)
    std::atomic<bool> noGreet{false};   // accept the next connections but never send the greeting
    std::atomic<int> connections{0};
    size_t chunkN = 4096;    // bytes per send ...
    int sleepMs = 2;         // ... and the pause after each
    std::mutex mu;
    std::vector<std::pair<int, uint32_t>> cmds;
    unsigned char hdr[12] = {'R', 'T', 'L', '0', 0, 0, 0, 5, 0, 0, 0, 29};   // the greeting (another radio's server: its own)

    bool start() {
        netInit();
        ls = socket(AF_INET, SOCK_STREAM, 0);
        if (ls == kBadSock) return false;
        int one = 1;
        setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, (const char*)&one, sizeof one);
        sockaddr_in a{};
        a.sin_family = AF_INET;
        a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        a.sin_port = 0;
        if (bind(ls, (sockaddr*)&a, sizeof a) != 0 || listen(ls, 2) != 0) return false;
        socklen_t len = sizeof a;
        getsockname(ls, (sockaddr*)&a, &len);
        port = ntohs(a.sin_port);
        th = std::thread([this] { loop(); });
        return true;
    }
    bool has(int cmd, uint32_t v) {
        std::lock_guard<std::mutex> lk(mu);
        for (auto& c : cmds) if (c.first == cmd && c.second == v) return true;
        return false;
    }
    bool waitFor(int cmd, uint32_t v, int ms = 3000) {
        for (int i = 0; i < ms / 10; i++) { if (has(cmd, v)) return true; std::this_thread::sleep_for(std::chrono::milliseconds(10)); }
        return false;
    }
    void loop() {
        while (run) {
            fd_set rd; FD_ZERO(&rd); FD_SET(ls, &rd);
            timeval tv{0, 100000};
            if (select((int)ls + 1, &rd, nullptr, nullptr, &tv) <= 0) continue;
            sock_t c = accept(ls, nullptr, nullptr);
            if (c == kBadSock) continue;
            connections++;
            if (noGreet) {   // a driver app still starting its radio: takes the connection, says nothing, until the client lets go
                while (run && noGreet) {
                    fd_set r1; FD_ZERO(&r1); FD_SET(c, &r1);
                    timeval t1{0, 50000};
                    unsigned char b[64];
                    if (select((int)c + 1, &r1, nullptr, nullptr, &t1) > 0 && sockRecv(c, b, sizeof b) <= 0) break;
                }
                sockClose(c);
                continue;
            }
            sockSendAll(c, hdr, sizeof hdr);
            std::vector<unsigned char> chunk(chunkN);
            for (size_t i = 0; i < chunk.size(); i += 2) { chunk[i] = 200; chunk[i + 1] = 50; }
            std::vector<unsigned char> pend;
            while (run && !dropNow) {
                // the commands that came in
                fd_set r2; FD_ZERO(&r2); FD_SET(c, &r2);
                timeval t0{0, 0};
                if (select((int)c + 1, &r2, nullptr, nullptr, &t0) > 0) {
                    unsigned char b[256];
                    const long long k = sockRecv(c, b, sizeof b);
                    if (k <= 0) break;
                    pend.insert(pend.end(), b, b + k);
                    while (pend.size() >= 5) {
                        const uint32_t v = (uint32_t)pend[1] << 24 | (uint32_t)pend[2] << 16 | (uint32_t)pend[3] << 8 | pend[4];
                        { std::lock_guard<std::mutex> lk(mu); cmds.push_back({pend[0], v}); }
                        pend.erase(pend.begin(), pend.begin() + 5);
                    }
                }
                if (!pause && !sockSendAll(c, chunk.data(), chunk.size())) break;
                if (sleepMs) std::this_thread::sleep_for(std::chrono::milliseconds(sleepMs));
            }
            sockShutdown(c);
            sockClose(c);
            dropNow = false;
        }
    }
    void stop() { run = false; if (th.joinable()) th.join(); if (ls != kBadSock) sockClose(ls); }
};

// The OnAir server's web port answers HTTP, never an rtl_tcp greeting: the probe must say so
static void testHttpPortHint() {
    netInit();
    sock_t ls = socket(AF_INET, SOCK_STREAM, 0);
    CHECK(ls != kBadSock);
    sockaddr_in a{};
    a.sin_family = AF_INET; a.sin_addr.s_addr = htonl(INADDR_LOOPBACK); a.sin_port = 0;
    int one = 1;
    setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, (const char*)&one, sizeof one);
    CHECK(bind(ls, (sockaddr*)&a, sizeof a) == 0 && listen(ls, 4) == 0);
    socklen_t len = sizeof a;
    getsockname(ls, (sockaddr*)&a, &len);
    const int port = ntohs(a.sin_port);
    std::atomic<bool> run{true};
    std::thread th([&] {
        while (run) {
            fd_set f; FD_ZERO(&f); FD_SET(ls, &f);
            timeval tv{0, 100000};
            if (select((int)ls + 1, &f, nullptr, nullptr, &tv) <= 0) continue;
            sock_t c = accept(ls, nullptr, nullptr);
            if (c == kBadSock) continue;
            sockRecvTimeout(c, 300);
            char b[64];
            if (sockRecv(c, b, sizeof b) > 0) { static const char r[] = "HTTP/1.1 200 OK\r\nContent-Length: 0\r\n\r\n"; sockSendAll(c, r, sizeof r - 1); }
            sockShutdown(c); sockClose(c);
        }
    });
    NetRadio nr; nr.type = NetRadio::RtlTcp; nr.host = "127.0.0.1"; nr.port = port;
    std::string err;
    CHECK(!probeNetRadio(nr, 400, err));
    CHECK(err.find("--share-rtltcp") != std::string::npos);
    CHECK(err.find("not the rtl_tcp share") != std::string::npos);
    run = false; th.join(); sockClose(ls);
}

static void testRtlTcp() {
    FakeServer srv;
    CHECK(srv.start());
    if (!srv.port) return;
    NetRadio nr; nr.type = NetRadio::RtlTcp; nr.host = "127.0.0.1"; nr.port = srv.port;
    std::string err;
    CHECK(probeNetRadio(nr, 2000, err));
    const auto devs = netRadioDevices({nr});
    CHECK(devs.size() == 1);
    if (devs.empty()) { srv.stop(); return; }
    const DeviceInfo& d = devs[0];
    CHECK(d.kind == DeviceInfo::Native && d.board == "rtltcp" && d.nativeArgs == "127.0.0.1:" + std::to_string(srv.port));
    CHECK(d.name == netRadioDeviceName(nr));
    // wait for the probe's connection to be over before the source connects
    for (int i = 0; i < 100 && srv.connections < 1; i++) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    const int before = srv.connections;

    auto src = makeSource(d);
    CHECK(src != nullptr);
    if (!src) { srv.stop(); return; }
    IqRing ring(1u << 20);
    TuneSettings s;
    s.sampleRate = 2.048e6;
    s.centerHz = 100e6;
    s.gainDb = 30;
    s.radio["ppm"] = "3";
    err.clear();
    CHECK(src->start(s, ring, err));
    CHECK(srv.waitFor(0x03, 1));            // manual gain
    CHECK(srv.waitFor(0x08, 0));            // AGC off
    CHECK(srv.waitFor(0x02, 2048000));      // rate
    CHECK(srv.waitFor(0x01, 100000000));    // frequency
    CHECK(srv.waitFor(0x05, 3));            // ppm
    CHECK(srv.waitFor(0x04, 297));          // 30 dB -> the R820T's 29.7 dB
    CHECK(std::fabs(src->sampleRate() - 2.048e6) < 1);

    // the samples arrive, as the server sent them
    std::vector<cf32> buf(4096);
    size_t got = 0;
    for (int i = 0; i < 300 && got < buf.size(); i++) { got += ring.read(buf.data() + got, buf.size() - got); std::this_thread::sleep_for(std::chrono::milliseconds(10)); }
    CHECK(got == buf.size());
    bool okVals = got > 0;
    for (size_t i = 0; i < got; i++) if (std::fabs(buf[i].real() - (200 - 127.4f) / 128.f) > 1e-5f || std::fabs(buf[i].imag() - (50 - 127.4f) / 128.f) > 1e-5f) okVals = false;
    CHECK(okVals);

    // live changes
    s.centerHz = 101.5e6; s.gainDb = 40;
    CHECK(src->retune(s, err));
    CHECK(srv.waitFor(0x01, 101500000));
    CHECK(srv.waitFor(0x04, 402));
    s.sampleRate = 1.024e6;
    CHECK(src->retune(s, err));
    CHECK(srv.waitFor(0x02, 1024000));

    // the server drops the connection: the source connects again, sends its settings again and counts the samples it missed
    const uint64_t dropped0 = ring.dropped();
    { std::lock_guard<std::mutex> lk(srv.mu); srv.cmds.clear(); }
    srv.dropNow = true;
    bool back = false;
    for (int i = 0; i < 500 && !back; i++) { back = srv.connections >= before + 2; std::this_thread::sleep_for(std::chrono::milliseconds(10)); }
    CHECK(back);
    CHECK(srv.waitFor(0x01, 101500000));
    CHECK(srv.waitFor(0x02, 1024000));
    CHECK(ring.dropped() > dropped0);
    ring.clear();
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    CHECK(ring.available() > 0);   // streaming again
    src->stop();
    srv.stop();

    // nothing listening there any more: a clear error, quickly
    err.clear();
    const auto t0 = std::chrono::steady_clock::now();
    CHECK(!probeNetRadio(nr, 2000, err));
    CHECK(!err.empty());
    CHECK(std::chrono::steady_clock::now() - t0 < std::chrono::seconds(3));
    fprintf(stderr, "unreachable: %s\n", err.c_str());
}

// The receiver on an rtl_tcp radio whose link stalls for a few seconds and comes back: the engine reports the loss, and clears it by
// itself when the samples are back (it used to stay "radio disconnected" until Stop and Start, for every radio but a HackRF).
static void testEngineRadioBack() {
    FakeServer srv;
    CHECK(srv.start());
    if (!srv.port) return;
    NetRadio nr; nr.type = NetRadio::RtlTcp; nr.host = "127.0.0.1"; nr.port = srv.port;
    const auto devs = netRadioDevices({nr});
    CHECK(devs.size() == 1 && devs[0].isNetwork());
    if (devs.empty()) { srv.stop(); return; }
    Engine rx;
    TuneSettings t; t.sampleRate = 1.024e6; t.centerHz = 100e6; t.gainDb = 30;
    FileOptions fo;
    CHECK(rx.start(devs[0], t, fo));
    auto waitUntil = [&](bool lost, int ms) {
        for (int i = 0; i < ms / 20; i++) { if (rx.radioLost() == lost) return true; std::this_thread::sleep_for(std::chrono::milliseconds(20)); }
        return false;
    };
    std::this_thread::sleep_for(std::chrono::milliseconds(800));
    CHECK(!rx.radioLost());
    srv.pause = true;
    CHECK(waitUntil(true, 5000));    // more than 2 s without samples
    srv.pause = false;
    CHECK(waitUntil(false, 3000));   // back without Stop and Start
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    CHECK(!rx.radioLost());          // and it stays back
    CHECK(rx.sampleLoss().network);
    rx.stop();
    srv.stop();
}

// #201: a driver app on this device that goes silent for longer than 3 s (the phone pauses it in the background) is waited for: the connection is kept,
// not closed (the driver logged "Broken pipe" and the stream never came back), and the samples carry on when it wakes up
static void testRtlTcpLocalStall() {
    FakeServer srv;
    CHECK(srv.start());
    if (!srv.port) return;
    NetRadio nr; nr.type = NetRadio::RtlTcp; nr.host = "127.0.0.1"; nr.port = srv.port;
    const auto devs = netRadioDevices({nr});
    CHECK(devs.size() == 1);
    if (devs.empty()) { srv.stop(); return; }
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    auto src = makeSource(devs[0]);
    CHECK(src != nullptr);
    if (!src) { srv.stop(); return; }
    IqRing ring(1u << 20);
    TuneSettings s; s.sampleRate = 2.048e6; s.centerHz = 100e6; s.gainDb = 30;
    std::string err;
    CHECK(src->start(s, ring, err));
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    const int before = srv.connections;
    srv.pause = true;
    std::this_thread::sleep_for(std::chrono::milliseconds(4500));   // longer than the 3 s of a network server
    CHECK(srv.connections == before);                               // still the same connection
    uint64_t w0 = 0, w1 = 0; int64_t ns = 0; size_t nn = 0;
    ring.lastWrite(w0, ns, nn);
    srv.pause = false;
    // the samples are back: polled up to 6 s (a fixed 500 ms was too short for a loaded runner that is also running other tests)
    for (int i = 0; i < 120; i++) { std::this_thread::sleep_for(std::chrono::milliseconds(50)); ring.lastWrite(w1, ns, nn); if (w1 > w0 + 100000) break; }
    CHECK(w1 > w0 + 100000);                                        // and the samples are back
    CHECK(srv.connections == before);
    src->stop();
    srv.stop();
}

// #201: the link stalls and the source reconnects to a server that accepts but does not greet yet (an Android driver app restarting its
// radio). The reconnect waits up to 10 s for the greeting; a retune (the UI thread) and Stop must not wait with it.
static void testRtlTcpReconnectNoBlock() {
    FakeServer srv;
    CHECK(srv.start());
    if (!srv.port) return;
    NetRadio nr; nr.type = NetRadio::RtlTcp; nr.host = "127.0.0.1"; nr.port = srv.port;
    const auto devs = netRadioDevices({nr});
    CHECK(devs.size() == 1);
    if (devs.empty()) { srv.stop(); return; }
    std::this_thread::sleep_for(std::chrono::milliseconds(200));   // the listing's own connection is over
    auto src = makeSource(devs[0]);
    CHECK(src != nullptr);
    if (!src) { srv.stop(); return; }
    IqRing ring(1u << 20);
    TuneSettings s; s.sampleRate = 2.048e6; s.centerHz = 100e6; s.gainDb = 30;
    std::string err;
    CHECK(src->start(s, ring, err));
    const int before = srv.connections;
    srv.noGreet = true;
    srv.dropNow = true;   // the link goes: the source connects again and gets no greeting (a silent local server is waited for since #201, so it is dropped here)
    bool waiting = false;
    for (int i = 0; i < 600 && !waiting; i++) { waiting = srv.connections >= before + 1; std::this_thread::sleep_for(std::chrono::milliseconds(10)); }
    CHECK(waiting);
    std::this_thread::sleep_for(std::chrono::milliseconds(300));   // the reconnect is now waiting for the greeting
    using clk = std::chrono::steady_clock;
    auto t0 = clk::now();
    s.centerHz = 102e6;
    CHECK(src->retune(s, err));
    const double retuneS = std::chrono::duration<double>(clk::now() - t0).count();
    CHECK(retuneS < 1.0);
    t0 = clk::now();
    src->stop();
    const double stopS = std::chrono::duration<double>(clk::now() - t0).count();
    CHECK(stopS < 2.0);
    fprintf(stderr, "rtl_tcp reconnect without greeting: retune %.2f s, stop %.2f s\n", retuneS, stopS);
    srv.stop();
}

// Sample rates 2, 3.2, 8 and 10 Msps: passed through for an rsp_tcp-style greeting and for a real RTL0 server with "any rate"; held for a plain
// RTL0 server below 3.2 Msps; the custom rate field; the throughput meter measures what arrives
static void testRtlTcpRates() {
    const double rates[] = {2e6, 3.2e6, 8e6, 10e6};
    for (int kind = 0; kind < 3; kind++) {   // 0: RSP0 greeting, 1: RTL0 + anyrate, 2: RTL0 + Server radio RTL-SDR
        for (double r : rates) {
            FakeServer srv;
            if (kind == 0) { const unsigned char h[12] = {'R', 'S', 'P', '0', 0, 0, 0, 0, 0, 0, 0, 0}; memcpy(srv.hdr, h, 12); }
            srv.chunkN = 65536; srv.sleepMs = 1;
            CHECK(srv.start());
            if (!srv.port) return;
            NetRadio nr; nr.type = NetRadio::RtlTcp; nr.host = "127.0.0.1"; nr.port = srv.port;
            auto devs = netRadioDevices({nr});
            CHECK(devs.size() == 1);
            if (devs.empty()) { srv.stop(); return; }
            TuneSettings s;
            if (kind == 1) s.radio["anyrate"] = "1";
            if (kind == 2) s.radio["server"] = "rtl";
            DeviceInfo d = devs[0];
            applyRadioOptionCaps(d, s);
            if (kind == 1) CHECK(d.maxRateHz == 40e6 && d.rateRanges.empty());
            auto src = makeSource(d);
            CHECK(src != nullptr);
            if (!src) { srv.stop(); return; }
            IqRing ring(1u << 22);
            s.sampleRate = r; s.centerHz = 433.92e6; s.gainDb = 20;
            std::string err;
            const bool ok = src->start(s, ring, err);
            if (kind == 2) {
                // a real RTL-SDR: 3.2 Msps is the most, and anything above 2.56 is held at 2.56
                CHECK(ok == (r <= 3.2e6));
                if (ok) CHECK(srv.waitFor(0x02, (uint32_t)std::min(r, 2.56e6)));
            } else {
                CHECK(ok);
                CHECK(srv.waitFor(0x02, (uint32_t)r));   // exactly as asked
            }
            if (ok && kind == 0 && r == 8e6) {
                RtlTcpThroughput tp;
                bool got = false;
                for (int i = 0; i < 300 && !got; i++) { std::this_thread::sleep_for(std::chrono::milliseconds(10)); got = rtlTcpThroughput(d.nativeArgs, tp); }
                for (int i = 0; i < 300 && !got; i++) { std::this_thread::sleep_for(std::chrono::milliseconds(10)); got = rtlTcpThroughput(d.nativeArgs, tp); }
                CHECK(got);
                if (got) {
                    CHECK(tp.askedHz == 8e6 && tp.mbitPerSec > 0 && tp.bytes > 0);
                    CHECK(std::fabs(tp.mbitPerSec - tp.achievedHz * 16.0 / 1e6) < 0.01 * tp.mbitPerSec + 0.01);   // 2 bytes per sample, 8 bits per byte
                }
            }
            if (ok && kind == 1 && r == 2e6) {   // the custom field wins over what the mode asks
                s.radio["customrate"] = "8";
                CHECK(src->retune(s, err));
                CHECK(srv.waitFor(0x02, 8000000));
            }
            src->stop();
            srv.stop();
        }
    }
}

// rtl_tcp servers of other radios: set by hand on a real RTL0 server, and found from an rsp_tcp-style greeting
static void testRtlTcpOther() {
    for (int found = 0; found < 2; found++) {
        FakeServer srv;
        if (found) { const unsigned char h[12] = {'R', 'S', 'P', '0', 0, 0, 0, 0, 0, 0, 0, 0}; memcpy(srv.hdr, h, 12); }
        CHECK(srv.start());
        if (!srv.port) return;
        NetRadio nr; nr.type = NetRadio::RtlTcp; nr.host = "127.0.0.1"; nr.port = srv.port;
        std::string err;
        CHECK(probeNetRadio(nr, 2000, err));   // any 4-character magic is a greeting
        auto devs = netRadioDevices({nr});
        CHECK(devs.size() == 1);
        if (devs.empty()) { srv.stop(); return; }
        DeviceInfo d = devs[0];
        TuneSettings s;
        if (!found) {
            CHECK(d.maxRateHz == 2.56e6 && !d.rateRanges.empty());   // an RTL-SDR until told otherwise
            s.radio["server"] = "other";
        }
        applyRadioOptionCaps(d, s);
        CHECK(d.maxRateHz == 20e6 && d.minRateHz == 0.25e6 && d.rateRanges.empty());
        TuneSettings plain;
        DeviceInfo d2 = devs[0];
        applyRadioOptionCaps(d2, plain);
        CHECK((d2.maxRateHz == 20e6) == (found == 1));   // found from the greeting: without the setting too
        for (int i = 0; i < 100 && srv.connections < 1; i++) std::this_thread::sleep_for(std::chrono::milliseconds(10));
        std::this_thread::sleep_for(std::chrono::milliseconds(200));

        auto src = makeSource(d);
        CHECK(src != nullptr);
        if (!src) { srv.stop(); return; }
        IqRing ring(1u << 20);
        s.sampleRate = 10e6;
        s.centerHz = 433.92e6;
        s.gainDb = 30;
        err.clear();
        CHECK(src->start(s, ring, err));
        CHECK(srv.waitFor(0x02, 10000000));   // the rate as asked, above an RTL-SDR's
        CHECK(srv.waitFor(0x04, 300));        // the gain as asked, not an R820T step
        s.sampleRate = 0.6e6;                 // in the RTL-SDR's rate gap
        CHECK(src->retune(s, err));
        CHECK(srv.waitFor(0x02, 600000));
        s.sampleRate = 25e6;
        CHECK(!src->retune(s, err) && !err.empty());
        src->stop();
        srv.stop();
    }
}

// A fake SpyServer: answers HELLO with DEVICE_INFO (an Airspy: 10 Msps, 9 decimation stages, 21 gains, 24 to 1800 MHz) and CLIENT_SYNC,
// records every setting and, once streaming is on, sends IQ messages in the format asked for (I = +0.5625 / 0.5, Q = -0.609 / -0.25)
struct FakeSpy {
    sock_t ls = kBadSock;
    int port = 0;
    std::thread th;
    std::atomic<bool> run{true}, dropNow{false}, canControl{true};
    bool hfPlus = false;
    std::atomic<double> stationHz{0};   // a carrier on this frequency in place of the constant: where it is in the capture follows the tuning
    bool longWave = false;   // #1036: a radio whose IQ centre goes no lower than 600 kHz (300 kHz from decimation 4 on); it says where it stopped
    std::atomic<int> skipEvery{0}, syncEvery{0};   // #435: leave out every n-th IQ message (its sequence number is used up); a CLIENT_SYNC after every n-th
    std::atomic<uint64_t> skipped{0};               // IQ messages left out
    std::atomic<int> connections{0};
    std::mutex mu;
    std::vector<std::pair<uint32_t, uint32_t>> sets;

    static void put(std::vector<unsigned char>& b, uint32_t v) { for (int i = 0; i < 4; i++) b.push_back((unsigned char)(v >> (8 * i))); }
    static std::vector<unsigned char> centreAt(uint32_t hz, uint32_t dec) {   // CLIENT_SYNC of the long-wave radio asked for hz
        const uint32_t lo = dec >= 4 ? 300000 : 600000, at = std::max(hz, lo);
        std::vector<unsigned char> b;
        for (uint32_t v : {1u, 8u, at, at, at, lo, 1700000000u, lo, 1700000000u}) put(b, v);
        return b;
    }
    static uint32_t get(const unsigned char* p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }
    static bool message(sock_t c, uint32_t type, uint32_t seq, const std::vector<unsigned char>& body) {
        std::vector<unsigned char> m;
        put(m, (2u << 24) | 1700u); put(m, type); put(m, type >= 100 ? 1 : 0); put(m, seq); put(m, (uint32_t)body.size());
        m.insert(m.end(), body.begin(), body.end());
        return sockSendAll(c, m.data(), m.size());
    }
    bool start() {
        netInit();
        ls = socket(AF_INET, SOCK_STREAM, 0);
        if (ls == kBadSock) return false;
        int one = 1;
        setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, (const char*)&one, sizeof one);
        sockaddr_in a{};
        a.sin_family = AF_INET;
        a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        if (bind(ls, (sockaddr*)&a, sizeof a) != 0 || listen(ls, 2) != 0) return false;
        socklen_t len = sizeof a;
        getsockname(ls, (sockaddr*)&a, &len);
        port = ntohs(a.sin_port);
        th = std::thread([this] { loop(); });
        return true;
    }
    bool has(uint32_t id, uint32_t v) {
        std::lock_guard<std::mutex> lk(mu);
        for (auto& c : sets) if (c.first == id && c.second == v) return true;
        return false;
    }
    bool hasId(uint32_t id) {
        std::lock_guard<std::mutex> lk(mu);
        for (auto& c : sets) if (c.first == id) return true;
        return false;
    }
    bool waitFor(uint32_t id, uint32_t v, int ms = 3000) {
        for (int i = 0; i < ms / 10; i++) { if (has(id, v)) return true; std::this_thread::sleep_for(std::chrono::milliseconds(10)); }
        return false;
    }
    void loop() {
        while (run) {
            fd_set rd; FD_ZERO(&rd); FD_SET(ls, &rd);
            timeval tv{0, 100000};
            if (select((int)ls + 1, &rd, nullptr, nullptr, &tv) <= 0) continue;
            sock_t c = accept(ls, nullptr, nullptr);
            if (c == kBadSock) continue;
            connections++;
            std::vector<unsigned char> pend;
            bool streaming = false;
            uint32_t fmt = 1, seq = 0, gainDb = 0, asked = 7000000, dec = 0;
            uint64_t iqCount = 0;
            double phase = 0;
            std::vector<unsigned char> syncBody;
            while (run && !dropNow) {
                fd_set r2; FD_ZERO(&r2); FD_SET(c, &r2);
                timeval t0{0, 0};
                if (select((int)c + 1, &r2, nullptr, nullptr, &t0) > 0) {
                    unsigned char b[256];
                    const long long k = sockRecv(c, b, sizeof b);
                    if (k <= 0) break;
                    pend.insert(pend.end(), b, b + k);
                    while (pend.size() >= 8 && pend.size() >= 8 + get(pend.data() + 4)) {
                        const uint32_t type = get(pend.data()), n = get(pend.data() + 4);
                        if (type == 0) {   // HELLO: the device and the sync
                            std::vector<unsigned char> di, cs;
                            if (hfPlus) {
                                for (uint32_t v : {2u, 1u, 768000u, 660000u, 8u, 0u, 8u, 0u, 260000000u, 16u, 1u, 0u}) put(di, v);
                            } else {
                                for (uint32_t v : {1u, 0x1234abcdu, 10000000u, 8000000u, 9u, 1u, 21u, 24000000u, 1800000000u, 12u, 0u, 0u}) put(di, v);
                            }
                            for (uint32_t v : {canControl ? 1u : 0u, 8u, 100000000u, 100000000u, 100000000u, 99000000u, 101000000u, 99000000u, 101000000u}) put(cs, v);
                            if (longWave) cs = centreAt(7000000, 0);
                            message(c, 0, seq++, di);
                            message(c, 1, seq++, cs);
                            syncBody = cs;
                        } else if (type == 2 && n >= 8) {
                            const uint32_t id = get(pend.data() + 8), v = get(pend.data() + 12);
                            { std::lock_guard<std::mutex> lk(mu); sets.push_back({id, v}); }
                            if (id == 1) streaming = v != 0;
                            if (longWave && (id == 101 || id == 102)) {
                                if (id == 101) asked = v; else dec = v;
                                syncBody = centreAt(asked, dec);
                                message(c, 1, seq++, syncBody);
                            }
                            if (id == 101) asked = v;
                            if (id == 102) dec = v;
                            if (id == 100) fmt = v;
                            if (id == 103) gainDb = v == UINT32_MAX ? 20 : v;
                        }
                        pend.erase(pend.begin(), pend.begin() + 8 + n);
                    }
                }
                if (streaming) {
                    std::vector<unsigned char> body;
                    const double st = stationHz.load();
                    for (int i = 0; st > 0 && i < 1024; i++) {
                        phase = std::remainder(phase + 2 * 3.14159265358979 * (st - asked) / (768000 >> dec), 2 * 3.14159265358979);
                        const double re = 0.5 * std::cos(phase), im = 0.5 * std::sin(phase);
                        for (double x : {re, im}) {
                            if (fmt == 2) { const int16_t v = (int16_t)std::lround(x * 32767); body.push_back((unsigned char)v); body.push_back((unsigned char)(v >> 8)); }
                            else body.push_back((unsigned char)std::lround(x * 127 + 128));
                        }
                    }
                    for (int i = 0; st <= 0 && i < 1024; i++) {
                        if (fmt == 2) { const int16_t re = 16384, im = -8192; body.push_back((unsigned char)re); body.push_back((unsigned char)(re >> 8)); body.push_back((unsigned char)im); body.push_back((unsigned char)((uint16_t)im >> 8)); }
                        else { body.push_back(200); body.push_back(50); }
                    }
                    iqCount++;
                    const int se = syncEvery.load(), ke = skipEvery.load();
                    if (se > 0 && iqCount % (uint64_t)se == 0 && !syncBody.empty()) message(c, 1, seq++, syncBody);   // shares the counter, not IQ
                    if (ke > 0 && iqCount % (uint64_t)ke == 0) { seq++; skipped++; }   // a server that could not send it in time: the number is gone
                    else if (!message(c, (fmt == 2 ? 101u : 100u) | (gainDb << 16), seq++, body)) break;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
            sockShutdown(c);
            sockClose(c);
            dropNow = false;
        }
    }
    void stop() { run = false; if (th.joinable()) th.join(); if (ls != kBadSock) sockClose(ls); }
};

static bool readIq(IqRing& ring, std::vector<cf32>& buf) {
    size_t got = 0;
    for (int i = 0; i < 300 && got < buf.size(); i++) { got += ring.read(buf.data() + got, buf.size() - got); std::this_thread::sleep_for(std::chrono::milliseconds(10)); }
    return got == buf.size();
}

// SpyServer messages from hand-written bytes (no socket)
static void testSpyServerBytes() {
    // HELLO: type 0, body = protocol version 2.0.1700 (0x020006a4 little endian) and "OnAir"
    const std::vector<unsigned char> hello = {0xa4, 0x06, 0x00, 0x02, 'O', 'n', 'A', 'i', 'r'};
    const std::vector<unsigned char> want = {0, 0, 0, 0, 9, 0, 0, 0, 0xa4, 0x06, 0x00, 0x02, 'O', 'n', 'A', 'i', 'r'};
    CHECK(native::spyServerEncodeCommand(0, hello) == want);
    // SET_SETTING (2): setting 101 (IQ frequency) = 100 MHz = 0x05f5e100
    const std::vector<unsigned char> setf = {101, 0, 0, 0, 0x00, 0xe1, 0xf5, 0x05};
    const std::vector<unsigned char> wantF = {2, 0, 0, 0, 8, 0, 0, 0, 101, 0, 0, 0, 0x00, 0xe1, 0xf5, 0x05};
    CHECK(native::spyServerEncodeCommand(2, setf) == wantF);
    CHECK(native::spyServerEncodeCommand(2, {}).size() == 8);
    // a server header: version, type 100 (uint8 IQ) with flags 0x0001, stream type, sequence, body size 65536
    const unsigned char h[20] = {0xa4, 0x06, 0, 2, 100, 0, 1, 0, 1, 0, 0, 0, 7, 0, 0, 0, 0, 0, 1, 0};
    uint32_t type = 0, flags = 0, size = 0;
    CHECK(native::spyServerDecodeHeader(h, type, flags, size));
    CHECK(type == 100 && flags == 1 && size == 65536);
    const unsigned char big[20] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x20, 0};   // 2 MB: refused
    CHECK(!native::spyServerDecodeHeader(big, type, flags, size));
    // DEVICE_INFO: Airspy HF+ (2), serial 7, max rate 768000, max bandwidth 600000, 6 decimation stages, 3 gain stages, max gain 3, ...
    const uint32_t words[12] = {2, 7, 768000, 600000, 6, 3, 3, 100000, 31000000, 16, 1, 0};
    unsigned char body[48];
    for (int i = 0; i < 12; i++) for (int k = 0; k < 4; k++) body[4 * i + k] = (unsigned char)(words[i] >> (8 * k));
    uint32_t dev = 0, rate = 0, dec = 0, gain = 0;
    CHECK(native::spyServerDecodeDeviceInfo(body, sizeof body, dev, rate, dec, gain));
    CHECK(dev == 2 && rate == 768000 && dec == 6 && gain == 3);
    CHECK(!native::spyServerDecodeDeviceInfo(body, 20, dev, rate, dec, gain));
}

// "Share my radio": the rtl_tcp server of OnAir against a raw socket and OnAir's own rtl_tcp client on localhost
static void testShare() {
    ShareServer& sh = ShareServer::get();
    ShareConfig c; c.on = true; c.port = 0; c.lan = false; c.allowControl = false;
    sh.configure(c);
    CHECK(sh.status().listening);
    const int port = sh.config().port;
    CHECK(port > 0);
    if (!sh.status().listening || port <= 0) { c.on = false; sh.configure(c); return; }

    // a raw client: the 12-byte greeting, then the samples exactly as offered
    netInit();
    std::string err;
    sock_t k = tcpConnect("127.0.0.1", port, 2000, err);
    CHECK(k != kBadSock);
    if (k == kBadSock) { c.on = false; sh.configure(c); return; }
    sockRecvTimeout(k, 2000);
    unsigned char hdr[12];
    CHECK(sockRecvAll(k, hdr, sizeof hdr));
    CHECK(memcmp(hdr, "RTL0", 4) == 0);
    for (int i = 0; i < 100 && sh.status().clients.empty(); i++) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    CHECK(sh.status().clients.size() == 1);
    std::vector<cf32> iq(5000);
    for (size_t i = 0; i < iq.size(); i++) iq[i] = cf32(((int)(i % 200) + 28 - 127.4f) / 128.f, ((int)(i % 150) + 40 - 127.4f) / 128.f);
    sh.offer(iq.data(), iq.size());
    std::vector<unsigned char> got(iq.size() * 2);
    CHECK(sockRecvAll(k, got.data(), got.size()));
    bool same = true;
    for (size_t i = 0; i < iq.size(); i++) if (got[2 * i] != (i % 200) + 28 || got[2 * i + 1] != (i % 150) + 40) same = false;
    CHECK(same);
    // commands are not carried out while "allow remote control" is off
    const unsigned char setF[5] = {0x01, 0x05, 0xf5, 0xe1, 0x00};
    CHECK(sockSendAll(k, setF, 5));
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    CHECK(sh.takeCommands().empty());
    sockClose(k);

    // OnAir's own client: its frequency and gain commands arrive once control is allowed; the samples come back as sent
    c.port = port;
    c.allowControl = true;
    sh.configure(c);   // only the control flag changed: the server keeps running
    CHECK(sh.config().port == port);
    NetRadio nr; nr.type = NetRadio::RtlTcp; nr.host = "127.0.0.1"; nr.port = port;
    const auto devs = netRadioDevices({nr});
    CHECK(devs.size() == 1);
    if (!devs.empty()) {
        auto src = makeSource(devs[0]);
        IqRing ring(1u << 20);
        TuneSettings s; s.sampleRate = 2.048e6; s.centerHz = 100e6; s.gainDb = 30;
        err.clear();
        CHECK(src->start(s, ring, err));
        bool freq = false, gain = false;
        for (int i = 0; i < 200 && !(freq && gain); i++) {
            for (const ShareCommand& m : sh.takeCommands()) { if (m.cmd == 0x01 && m.value == 100000000u) freq = true; if (m.cmd == 0x04) gain = true; }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        CHECK(freq && gain);
        for (int round = 0; round < 20; round++) { sh.offer(iq.data(), iq.size()); std::this_thread::sleep_for(std::chrono::milliseconds(5)); }
        std::vector<cf32> buf(4000);
        CHECK(readIq(ring, buf));
        bool okv = true;   // every pair is one of ours
        for (const cf32& v : buf) {
            const int ii = (int)std::lround(v.real() * 128.f + 127.4f), qq = (int)std::lround(v.imag() * 128.f + 127.4f);
            if (ii < 28 || ii >= 228 || qq < 40 || qq >= 190) okv = false;
        }
        CHECK(okv);
        src->stop();
    }
    c.on = false;
    sh.configure(c);
    CHECK(!sh.status().listening);
}

static void testSpyHfPlus() {
    FakeSpy srv;
    srv.hfPlus = true;
    CHECK(srv.start());
    if (!srv.port) return;
    const auto d = native::spyServerDevice("127.0.0.1", srv.port);
    auto src = makeSource(d);
    IqRing ring(1u << 18);
    TuneSettings s;
    s.centerHz = 95.8e6;
    s.sampleRate = 3000;
    s.gainDb = 21;
    std::string err;
    CHECK(src->start(s, ring, err));
    CHECK(srv.waitFor(102, 8) && srv.waitFor(2, 8));
    const auto known = native::spyServerDevice("127.0.0.1", srv.port);
    const auto status = spyServerStatus(known);
    CHECK(status.known && status.canControl && status.maxGainIndex == 8);
    CHECK(known.rateRanges.size() == 8 && known.minRateHz == 3000 && known.maxRateHz == 384000);
    CHECK(src->sampleRate() == 3000);
    src->stop();
    srv.stop();
}

// #1036: long wave on a SpyServer. The radio's IQ centre stops at 600 kHz; the fake server sends a carrier at its centre, which has to come out
// where it really is: 348 kHz above the 252 kHz asked for. At the next slower rate the radio goes lower, and the shift follows.
static void testSpyLongWave() {
    FakeSpy srv;
    srv.longWave = true;
    CHECK(srv.start());
    if (!srv.port) return;
    auto src = makeSource(native::spyServerDevice("127.0.0.1", srv.port));
    IqRing ring(1u << 20);
    TuneSettings s;
    s.sampleRate = 1.25e6; s.centerHz = 252e3; s.gainDb = 10;
    std::string err;
    CHECK(src->start(s, ring, err));
    // the frequency of the carrier in what the source gives, once it has settled
    const auto carrierAt = [&](double want) {
        double hz = 0;
        for (int round = 0; round < 100; round++) {
            std::vector<cf32> buf(4096);
            if (!readIq(ring, buf)) return -1.0;
            std::complex<double> a(0, 0);
            for (size_t i = 1; i < buf.size(); i++) a += std::complex<double>(buf[i]) * std::conj(std::complex<double>(buf[i - 1]));
            hz = std::arg(a) / (2 * M_PI) * src->sampleRate();
            if (std::fabs(hz - want) < 5) break;
        }
        return hz;
    };
    CHECK(std::fabs(carrierAt(348e3) - 348e3) < 5);
    CHECK(srv.waitFor(101, 600000));   // the nearest centre the radio can do
    CHECK(srv.waitFor(102, 3));
    s.sampleRate = 625e3;              // decimation 4: down to 300 kHz
    CHECK(src->retune(s, err));
    CHECK(std::fabs(carrierAt(48e3) - 48e3) < 5);
    s.centerHz = 1e6;                  // within the range: nothing is moved
    CHECK(src->retune(s, err));
    CHECK(std::fabs(carrierAt(0)) < 5);
    src->stop();
    srv.stop();
}

// #1036: FM and AM broadcast ask for different rates, and a radio slower than both gives the same one for both, so it stays open when the mode
// changes. The AM receiver has to look where the radio is now, not where the rate FM asked for would have put it: it was silent until a restart.
// And FM, DAB, ATSC and ISDB-T never looked whether another mode was asked for, so the AM receiver got no samples at all.
// The fake server has a station on the dial: its level tells whether the receiver runs and looks at the right place.
static void testSpyLiveModeChange() {
    FakeSpy srv;
    srv.hfPlus = true;
    srv.stationHz = 1e6;
    if (!srv.start()) { CHECK(false); return; }
    std::string err;
    CHECK(native::spyServerProbe("127.0.0.1", srv.port, 1000, err));
    const DeviceInfo d = native::spyServerDevice("127.0.0.1", srv.port);
    const double rate = d.maxRateHz;
    Engine e;
    e.setStandard(7);
    TuneSettings fm;
    fm.centerHz = 100e6; fm.sampleRate = 4e6; fm.bandwidthMhz = 0.25;
    if (!e.start(d, fm, FileOptions())) { CHECK(!"the engine starts on the fake server"); srv.stop(); return; }
    CHECK(std::fabs(e.radioRate() - rate) < 1);
    auto& g = e.general();
    g.setMuted(true); g.setDemod(GenAm); g.setWidthHz(9000); g.setSquelch(false, false, -100);
    TuneSettings am;
    am.centerHz = 1e6; am.sampleRate = rate; am.bandwidthMhz = 0.8 * rate / 1e6;
    g.setChannelOffsetHz(0);   // the dial itself
    const auto level = [&] {   // the best level of the next second
        GeneralTelemetry t;
        double best = -200;
        g.telemetry(t, 0);
        uint64_t seq = t.seq;   // a report left from before the change does not count
        int n = 0;
        for (int i = 0; i < 100; i++) {
            if (g.telemetry(t, seq)) { seq = t.seq; n++; best = std::max(best, (double)t.levelDb); }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        printf("  receiver: %d reports, rate %.0f Hz, looks %+.0f Hz from the centre, level %.1f dBFS\n", n, t.rate, t.chanOffsetHz, best);
        return best;
    };
    struct { int std; const char* name; } const from[] = {{7, "FM"}, {7, "FM, again"}, {4, "DAB"}, {3, "ATSC"}, {5, "ATSC 3.0"}, {6, "ISDB-T"}};
    for (const auto& w : from) {   // the second time the receiver exists already, left where it was
        e.setStandard(w.std);
        CHECK(e.retune(fm));
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        e.setStandard(57);
        std::this_thread::sleep_for(std::chrono::milliseconds(150));   // the analysis thread changes the mode before the retune arrives
        CHECK(e.retune(am));
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        const double lv = level();
        printf("  live change from %s to AM: the carrier at %.1f dBFS\n", w.name, lv);
        CHECK(lv > -30);
    }
    e.stop();
    srv.stop();
}

// The control: the same station with the receiver started in AM. Without it a fake server nobody can hear looks like the fault of the mode change
static void testSpyStartedInAm() {
    FakeSpy srv;
    srv.hfPlus = true;
    srv.stationHz = 1e6;
    if (!srv.start()) { CHECK(false); return; }
    std::string err;
    CHECK(native::spyServerProbe("127.0.0.1", srv.port, 1000, err));
    const DeviceInfo d = native::spyServerDevice("127.0.0.1", srv.port);
    Engine e;
    e.setStandard(57);
    auto& g = e.general();
    g.setMuted(true); g.setDemod(GenAm); g.setWidthHz(9000); g.setSquelch(false, false, -100);
    TuneSettings am;
    am.centerHz = 1e6; am.sampleRate = d.maxRateHz; am.bandwidthMhz = 0.8 * d.maxRateHz / 1e6;
    g.setChannelOffsetHz(0);   // the dial itself
    CHECK(e.start(d, am, FileOptions()));
    GeneralTelemetry t;
    double best = -200;
    uint64_t seq = 0;
    int n = 0;
    for (int i = 0; i < 200; i++) {
        if (g.telemetry(t, seq)) { seq = t.seq; n++; best = std::max(best, (double)t.levelDb); }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    printf("  started in AM: %d reports, rate %.0f Hz, looks %+.0f Hz from the centre, level %.1f dBFS\n", n, t.rate, t.chanOffsetHz, best);
    CHECK(best > -30);
    e.stop();
    srv.stop();
}

static void testSpyServer() {
    FakeSpy srv;
    CHECK(srv.start());
    if (!srv.port) return;
    NetRadio nr; nr.type = NetRadio::SpyServer; nr.host = "127.0.0.1"; nr.port = srv.port;
    std::string err;
    CHECK(!spyServerStatus(netRadioDevices({nr}).at(0)).known);
    CHECK(probeNetRadio(nr, 2000, err));
    const auto devs = netRadioDevices({nr});
    CHECK(devs.size() == 1);
    if (devs.empty()) { srv.stop(); return; }
    DeviceInfo d = devs[0];
    CHECK(spyServerStatus(d).known && spyServerStatus(d).canControl);
    CHECK(d.kind == DeviceInfo::Native && d.board == "spyserver" && d.nativeArgs == "127.0.0.1:" + std::to_string(srv.port));
    CHECK(d.name == netRadioDeviceName(nr));
    // the server's decimation steps as the rates, its tuning range, its gain steps
    CHECK(d.rateRanges.size() == 10 && d.rateRanges.front().first == 10e6 / 512 && d.rateRanges.back().first == 10e6);
    CHECK(d.maxRateHz == 10e6 && d.minFreqHz == 24e6 && d.maxFreqHz == 1800e6 && d.gainMaxDb == 21);
    for (int i = 0; i < 100 && srv.connections < 1; i++) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    const int before = srv.connections;

    auto src = makeSource(d);
    CHECK(src != nullptr);
    if (!src) { srv.stop(); return; }
    IqRing ring(1u << 20);
    TuneSettings s;
    s.sampleRate = 2.2e6;   // the 2.5 Msps step (decimation 2)
    s.centerHz = 100e6;
    s.gainDb = 10;
    err.clear();
    CHECK(src->start(s, ring, err));
    CHECK(srv.waitFor(0, 1));             // IQ only
    CHECK(srv.waitFor(100, 1));           // 8-bit, the default
    CHECK(srv.waitFor(103, UINT32_MAX));  // automatic digital gain
    CHECK(srv.waitFor(102, 2));           // decimation
    CHECK(srv.waitFor(101, 100000000));   // frequency
    CHECK(srv.waitFor(2, 10));            // gain index
    CHECK(srv.waitFor(1, 1));             // streaming on
    CHECK(std::fabs(src->sampleRate() - 2.5e6) < 1);
    std::vector<cf32> buf(4096);
    CHECK(readIq(ring, buf));
    bool okVals = true;
    // The server used 20 dB of digital gain, so the stream must be scaled back by 10.
    for (const auto& v : buf) if (std::abs(v - cf32(72, -78) / 1280.f) > 1e-5f) okVals = false;
    CHECK(okVals);

    // live changes: 16-bit, another frequency and rate
    s.radio["format"] = "16";
    s.centerHz = 433.92e6; s.sampleRate = 10e6; s.gainDb = 30;   // a gain above the server's steps: its top one
    CHECK(src->retune(s, err));
    CHECK(srv.waitFor(100, 2));
    CHECK(srv.waitFor(103, 0));   // do not carry the 8-bit gain into the 16-bit stream
    CHECK(srv.waitFor(101, 433920000));
    CHECK(srv.waitFor(102, 0));
    CHECK(srv.waitFor(2, 21));
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    ring.clear();
    CHECK(readIq(ring, buf));
    okVals = true;
    for (size_t i = buf.size() / 2; i < buf.size(); i++) if (std::fabs(buf[i].real() - 0.5f) > 1e-5f || std::fabs(buf[i].imag() + 0.25f) > 1e-5f) okVals = false;
    CHECK(okVals);
    // #435: messages the server dropped (a gap in the sequence numbers) come back as silence of their length and are counted as lost at the
    // source; CLIENT_SYNC messages in between share the counter and must not be taken for drops
    {
        auto countZeros = [&](size_t want, size_t& zeros, size_t& runsBad) {
            std::vector<cf32> big(want);
            ring.clear();
            const bool ok = readIq(ring, big);
            zeros = 0; runsBad = 0;
            size_t run = 0;
            for (size_t i = 0; i < big.size(); i++) {
                if (big[i] == cf32(0, 0)) run++;
                else { if (run && i != run && run % 1024 != 0) runsBad++; zeros += run; run = 0; }   // a run that touches the start may be cut by the read
            }
            return ok;
        };
        size_t zeros = 0, bad = 0;
        srv.syncEvery = 3;
        const uint64_t lost0 = ring.lostAtSource();
        CHECK(countZeros(64 * 1024, zeros, bad));
        CHECK(zeros == 0);                              // a sync between IQ messages is not a drop
        CHECK(ring.lostAtSource() == lost0);
        srv.skipEvery = 5;
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        const uint64_t sk0 = srv.skipped;
        CHECK(countZeros(96 * 1024, zeros, bad));
        CHECK(srv.skipped > sk0);
        CHECK(zeros >= 1024 && bad == 0);               // whole messages of silence, 1024 samples each
        CHECK(ring.lostAtSource() > lost0 && (ring.lostAtSource() - lost0) % 1024 == 0);
        printf("  SpyServer: %llu IQ messages left out by the server, %zu samples of silence in their place in the read window\n",
               (unsigned long long)(srv.skipped - sk0), zeros);
        srv.skipEvery = 0; srv.syncEvery = 0;
    }
    s.centerHz = 3e9;   // beyond the radio's specified range: sent as asked
    CHECK(src->retune(s, err));
    CHECK(srv.waitFor(101, 3000000000u));

    // the server drops the connection: the source connects again and sends its settings again
    { std::lock_guard<std::mutex> lk(srv.mu); srv.sets.clear(); }
    srv.dropNow = true;
    bool back = false;
    for (int i = 0; i < 500 && !back; i++) { back = srv.connections >= before + 2; std::this_thread::sleep_for(std::chrono::milliseconds(10)); }
    CHECK(back);
    CHECK(srv.waitFor(100, 2));
    CHECK(srv.waitFor(1, 1));
    CHECK(!srv.hasId(103));   // a fresh 16-bit connection keeps the server default
    s.radio["format"] = "8";
    CHECK(src->retune(s, err));
    CHECK(srv.waitFor(103, UINT32_MAX));
    src->stop();

    // read only: the frequency stays within the band the server's radio receives, the gain is left alone, and the app is told
    srv.canControl = false;
    { std::lock_guard<std::mutex> lk(srv.mu); srv.sets.clear(); }
    auto ro = makeSource(d);
    s.radio.clear();
    s.centerHz = 200e6; s.sampleRate = 1e6;
    err.clear();
    CHECK(ro->start(s, ring, err));
    const auto status = spyServerStatus(d);
    CHECK(status.known && !status.canControl && status.gainIndex == 8);
    CHECK(err.find("read only") != std::string::npos);
    CHECK(srv.waitFor(101, 200000000));   // as asked: the read-only server decides, the note says so
    CHECK(srv.waitFor(1, 1));
    CHECK(!srv.hasId(2));
    CHECK(srv.waitFor(103, UINT32_MAX));   // per-client IQ scaling is independent of hardware gain
    s.centerHz = 99.5e6;
    err.clear();
    CHECK(ro->retune(s, err) && err.empty());
    CHECK(srv.waitFor(101, 99500000));
    ro->stop();
    srv.stop();

    // an rtl_tcp server is not a SpyServer
    FakeServer rtl;
    CHECK(rtl.start());
    NetRadio wrong; wrong.type = NetRadio::SpyServer; wrong.host = "127.0.0.1"; wrong.port = rtl.port;
    err.clear();
    CHECK(!probeNetRadio(wrong, 1000, err) && !err.empty());
    rtl.stop();
}

static void testPluto() {
    NetRadio p; p.type = NetRadio::Pluto; p.host = "10.1.2.3";
    auto v = netRadioDevices({p});
    CHECK(v.size() == 1);
    if (v.size() == 1) {
        CHECK(v[0].kind == DeviceInfo::Native && v[0].board == "pluto");
        CHECK(v[0].nativeArgs == "ip:10.1.2.3");
        CHECK(v[0].steadyRateHz == 0);            // a real network: the converter's full rate is offered
        CHECK(v[0].maxRateHz > 60e6);
    }
    p.host = "ip:192.168.2.1";                    // typed by hand: a Pluto+ on Ethernet often has the USB-gadget address too (#54), so no USB limit
    v = netRadioDevices({p});
    CHECK(v.size() == 1 && v[0].nativeArgs == "ip:192.168.2.1" && v[0].steadyRateHz == 0);
    p.host = "pluto.lan"; p.port = 30432;
    v = netRadioDevices({p});
    CHECK(v.size() == 1 && v[0].nativeArgs == "ip:pluto.lan:30432");
    // registered radios are what listRadios() appends
    setNetworkRadios({p});
    CHECK(networkRadios().size() == 1 && networkRadios()[0] == p);
    setNetworkRadios({});
}

// A fake SoapyRemote server: a sound card first, then a Mirics stick (the case of issue #84)
static std::vector<std::map<std::string, std::string>> fakeEnumerate(const std::string&) {
    return {{{"driver", "remote"}, {"remote:driver", "audio"}, {"remote:label", "HDA Intel"}},
            {{"driver", "remote"}, {"remote:driver", "mirisdr"}, {"remote:label", "Mirics MSi2500"}, {"remote:serial", "1"}}};
}
static void testSoapyRemote() {
    NetRadio r; r.type = NetRadio::SoapyRemote; r.host = "tcp://192.168.0.13"; r.port = 55133;
    CHECK(soapyRemoteArgs(r) == "driver=remote,remote=tcp://192.168.0.13:55133,remote:timeout=5000000");
    r.remote = "mirisdr";
    CHECK(soapyRemoteArgs(r) == "driver=remote,remote=tcp://192.168.0.13:55133,remote:timeout=5000000,remote:driver=mirisdr");
    r.remote = "driver=sdrplay, serial=7";
    CHECK(soapyRemoteArgs(r) == "driver=remote,remote=tcp://192.168.0.13:55133,remote:timeout=5000000,remote:driver=sdrplay,remote:serial=7");
    const auto back = netRadiosFromString(netRadiosToString({r}));
    CHECK(back.size() == 1 && back[0].remote == "driver=sdrplay, serial=7" && back[0].port == 55133);
    NetRadio plain = r; plain.remote.clear();
    CHECK(!(plain == r));
    const auto kw = fakeEnumerate("");
    const auto off = soapyRemoteOffers(kw);
    CHECK(off.size() == 1 && off[0].driver == "mirisdr" && off[0].serial == "1" && off[0].label == "Mirics MSi2500");
    CHECK(soapyRemoteOffers(kw, true).size() == 2);
    setSoapyEnumerator(fakeEnumerate);
    const auto l = soapyRemoteList(plain);
    CHECK(l.size() == 1 && l[0].driver == "mirisdr");
    const std::string help = soapyRemoteFailureHelp(soapyRemoteArgs(plain));
    CHECK(help.find("mirisdr") != std::string::npos && help.find("audio") != std::string::npos && help.find("Remote driver") != std::string::npos);
    CHECK(soapyRemoteFailureHelp("driver=rtlsdr").empty());
#ifdef DECT2_HAVE_SOAPY
    const auto v = netRadioDevices({plain});
    CHECK(v.size() == 1 && v[0].soapyArgs == "driver=remote,remote=tcp://192.168.0.13:55133,remote:timeout=5000000,remote:driver=mirisdr,remote:serial=1");
    CHECK(v[0].name.find("mirisdr") != std::string::npos && v[0].name.find("192.168.0.13:55133") != std::string::npos);
    const auto v2 = netRadioDevices({r});
    CHECK(v2.size() == 1 && v2[0].soapyArgs == soapyRemoteArgs(r));
#endif
    setSoapyEnumerator(nullptr);
    // the client module missing: the help says where to get it (also from the probe, before any connection is tried)
    setSoapyRemoteModuleOverride(0);
    CHECK(!soapyRemoteModuleAvailable());
    CHECK(std::string(soapyRemoteModuleHelp()).find("SoapyRemote") != std::string::npos && std::string(soapyRemoteModuleHelp()).find("install") != std::string::npos);
    // the message is chosen for the platform: a damaged install on Windows/macOS, an apt package on Linux; the server side is always named
    for (int pf = 0; pf < 3; ++pf) CHECK(std::string(soapyRemoteModuleHelpFor(pf)).find("SoapySDRServer --bind") != std::string::npos);
    CHECK(std::string(soapyRemoteModuleHelpFor(0)).find("missing from this installation") != std::string::npos && std::string(soapyRemoteModuleHelpFor(0)).find("apt") == std::string::npos);
    CHECK(std::string(soapyRemoteModuleHelpFor(1)).find("missing from this installation") != std::string::npos);
    CHECK(std::string(soapyRemoteModuleHelpFor(2)).find("apt install soapysdr-module-remote") != std::string::npos);
    CHECK(std::string(soapyRemoteModuleHelpFor(-1)) == soapyRemoteModuleHelp());
    CHECK(soapyRemoteFailureHelp(soapyRemoteArgs(plain)) == soapyRemoteModuleHelp());
    std::string perr;
    CHECK(!probeNetRadio(plain, 300, perr) && perr == soapyRemoteModuleHelp());
    setSoapyRemoteModuleOverride(1);
    CHECK(soapyRemoteModuleAvailable());
    setSoapyRemoteModuleOverride(-1);
}

static void testPrefs() {
    NetRadio a; a.type = NetRadio::Pluto; a.host = "192.168.2.1";
    NetRadio b; b.type = NetRadio::RtlTcp; b.host = "raspberrypi.local"; b.port = 1234;
    NetRadio c; c.type = NetRadio::SoapyRemote; c.host = "10.0.0.7"; c.port = 55132;
    NetRadio e; e.type = NetRadio::SpyServer; e.host = "spy.lan"; e.port = 5555;
    NetRadio h; h.type = NetRadio::HermesLite2; h.host = "10.0.0.9"; h.port = 1024;
    NetRadio r; r.type = NetRadio::RedPitaya; r.host = "rp.lan"; r.port = 1024;
    const std::string s = netRadiosToString({a, b, c, e, h, r});
    const auto back = netRadiosFromString(s);
    CHECK(back.size() == 6);
    CHECK(back.size() == 6 && back[0].type == NetRadio::Pluto && back[0].host == a.host && back[1].type == NetRadio::RtlTcp && back[1].port == 1234);
    CHECK(back.size() == 6 && back[2].type == NetRadio::SoapyRemote && back[3].type == NetRadio::SpyServer && back[3].port == 5555);
    CHECK(back.size() == 6 && back[4].type == NetRadio::HermesLite2 && back[4].host == h.host && back[5].type == NetRadio::RedPitaya && back[5].host == r.host);
    CHECK(netRadioDefaultPort(NetRadio::HermesLite2) == 1024 && netRadioDefaultPort(NetRadio::RedPitaya) == 1024);
    CHECK(netRadiosFromString("junk;rtltcp,,1;bogus,h,1").empty());
    CHECK(netRadioDefaultPort(NetRadio::RtlTcp) == 1234 && netRadioDefaultPort(NetRadio::SoapyRemote) == 55132 && netRadioDefaultPort(NetRadio::Pluto) == 0);
#ifdef DECT2_HAVE_SOAPY
    setSoapyEnumerator([](const std::string&) { return std::vector<std::map<std::string, std::string>>(); });   // a server that lists nothing: the plain entry
    const auto v = netRadioDevices({c});
    CHECK(v.size() == 1 && v[0].kind == DeviceInfo::Soapy && v[0].soapyArgs == "driver=remote,remote=tcp://10.0.0.7:55132,remote:timeout=5000000");
    setSoapyEnumerator(nullptr);
#else
    CHECK(netRadioDevices({c}).empty());
#endif
}

int main() {
#ifndef _WIN32
    signal(SIGPIPE, SIG_IGN);   // the fake server writes to clients that went away
#endif
    testPrefs();
    testSoapyRemote();
    testPluto();
    testHttpPortHint();
    testRtlTcp();
    testEngineRadioBack();
    testRtlTcpReconnectNoBlock();
    testRtlTcpLocalStall();
    testRtlTcpOther();
    testRtlTcpRates();
    testSpyServer();
    testSpyHfPlus();
    testSpyLongWave();
    testSpyStartedInAm();
    testSpyLiveModeChange();
    testSpyServerBytes();
    testShare();
    if (fails) { fprintf(stderr, "%d failure(s)\n", fails); return 1; }
    printf("netradio: all passed\n");
    return 0;
}
