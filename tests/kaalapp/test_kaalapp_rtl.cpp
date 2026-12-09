// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The rtl_tcp input of the onair-kaal app (KaalRtlInput) against a fake rtl_tcp server: the RTL0 greeting (R820T, 29 gains), the five-byte commands
// the client sends (frequency, rate, gain, ppm, live changes), and 8-bit IQ of a KAAL v4 transmission (240 kHz, a 1500 Hz carrier offset) that the
// decoder behind it must lock to and read the beacon callsign from.
#include "../../core/src/net/tcp_client.h"
#include "dect2/kaal/kaal_rtl_input.h"
#include "dect2/kaal/kaal_txgen.h"
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <thread>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

namespace {

struct FakeServer {
    sock_t ls = kBadSock;
    int port = 0;
    std::thread th;
    std::atomic<bool> run{true};
    std::mutex mu;
    std::vector<std::pair<int, uint32_t>> cmds;
    std::vector<unsigned char> iq;   // the stream, sent round and round
    unsigned char hdr[12] = {'R', 'T', 'L', '0', 0, 0, 0, 5, 0, 0, 0, 29};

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
    bool hasCmd(int cmd) {
        std::lock_guard<std::mutex> lk(mu);
        for (auto& c : cmds) if (c.first == cmd) return true;
        return false;
    }
    bool waitFor(int cmd, uint32_t v, int ms = 4000) {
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
            sockSendAll(c, hdr, sizeof hdr);
            std::vector<unsigned char> pend;
            size_t pos = 0;
            const size_t chunk = 48000;   // 24000 samples every 20 ms: five times real time at 240 kHz
            while (run) {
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
                if (iq.empty()) break;
                if (pos + chunk > iq.size()) pos = 0;
                if (!sockSendAll(c, iq.data() + pos, chunk)) break;
                pos += chunk;
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            }
            sockShutdown(c);
            sockClose(c);
        }
    }
    void stop() { run = false; if (th.joinable()) th.join(); if (ls != kBadSock) sockClose(ls); }
};

}  // namespace

int main() {
    const double rate = 240000;
    TxRequest r;
    r.modeId = "kaal";
    r.callsign = "ly2abc";
    r.grid = "KO24pq";
    r.lat = 54.687; r.lon = 25.279;
    r.text = "KAAL app receive test";
    r.opt["kaal.frame"] = 4;
    r.opt["kaal.powerDbm"] = 30;
    r.pullAudio = [&](float* st, int n) { for (int i = 0; i < 2 * n; i++) st[i] = 0; return n; };
    std::string err;
    auto gen = makeKaalTxGenerator(r, rate, err);
    CHECK(gen != nullptr, "generator: %s", err.c_str());
    if (!gen) return testSummary("kaalapp_rtl");

    FakeServer srv;
    {   // 8 s of IQ, a 1500 Hz offset, scaled to under half of the 8-bit range
        const size_t n = (size_t)(rate * 8);
        std::vector<cf32> blk(24000), all;
        all.reserve(n + blk.size());
        double ph = 0;
        float peak = 0;
        while (all.size() < n) {
            gen->generate(blk.data(), blk.size());
            for (auto& v : blk) {
                v *= cf32((float)std::cos(ph), (float)std::sin(ph));
                ph += 2 * 3.141592653589793 * 1500.0 / rate;
                peak = std::max(peak, std::max(std::fabs(v.real()), std::fabs(v.imag())));
            }
            all.insert(all.end(), blk.begin(), blk.end());
        }
        const float k = peak > 0 ? 0.45f / peak : 1.f;
        srv.iq.resize(all.size() * 2);
        for (size_t i = 0; i < all.size(); i++) {
            srv.iq[2 * i] = (unsigned char)std::lround(127.5f + 127.5f * k * all[i].real());
            srv.iq[2 * i + 1] = (unsigned char)std::lround(127.5f + 127.5f * k * all[i].imag());
        }
    }
    CHECK(srv.start() && srv.port, "fake server");
    if (!srv.port) return testSummary("kaalapp_rtl");

    KaalRtlInput in;
    in.decoder().setSilent(true);
    KaalRtlConfig c;
    c.host = "127.0.0.1";
    c.port = srv.port;
    c.freqHz = 144.8e6;
    c.sampleRate = rate;
    c.gainDb = 29.7;
    c.ppm = 12;
    c.directSampling = 2;
    c.upconverterHz = 100e6;   // ignored while direct sampling is on
    c.freqHz = 7.1e6;
    CHECK(!in.connected(), "not connected before connect()");
    CHECK(in.connect(c, err), "connect: %s", err.c_str());
    CHECK(in.connected(), "connected");
    CHECK(srv.waitFor(0x01, 7100000), "HF frequency command (direct sampling, no upconverter offset)");
    CHECK(srv.waitFor(0x09, 2), "direct sampling command (Q branch)");
    CHECK(srv.waitFor(0x02, 240000), "sample rate command");
    CHECK(srv.waitFor(0x05, 12), "ppm command");
    for (int i = 0; i < 300 && !srv.hasCmd(0x04); i++) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    CHECK(srv.hasCmd(0x04), "gain command");

    CHECK(in.setDirectSampling(0, err), "direct sampling off: %s", err.c_str());
    CHECK(srv.waitFor(0x09, 0), "direct sampling off command");
    CHECK(srv.waitFor(0x01, 107100000), "upconverter: frequency + 100 MHz");
    CHECK(in.setUpconverter(125e6, err), "setUpconverter: %s", err.c_str());
    CHECK(srv.waitFor(0x01, 132100000), "live upconverter offset change");
    CHECK(in.setUpconverter(0, err), "offset 0: %s", err.c_str());
    CHECK(in.setFrequency(145.5e6, err), "setFrequency: %s", err.c_str());
    CHECK(srv.waitFor(0x01, 145500000), "live frequency command");
    CHECK(in.setPpm(-7, err), "setPpm: %s", err.c_str());
    CHECK(srv.waitFor(0x05, (uint32_t)-7), "live ppm command");
    CHECK(in.setFrequency(144.8e6, err), "setFrequency back: %s", err.c_str());

    KaalRtlStatus st;
    for (int i = 0; i < 300; i++) {
        st = in.status();
        if (st.rx.state == 2 && st.rx.beaconValid) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    printf("samples %llu, state %d, cfo %.1f Hz, snr %.1f dB, beacon %d '%s' '%s', frames %llu/%llu\n", (unsigned long long)st.samples, st.rx.state,
           st.rx.cfoHz, (double)st.rx.snrDb, (int)st.rx.beaconValid, st.rx.callsign.c_str(), st.rx.grid.c_str(), (unsigned long long)st.rx.framesOk,
           (unsigned long long)st.rx.framesBad);
    CHECK(st.state == KaalRtlStatus::Streaming, "streaming");
    CHECK(st.samples > 100000, "samples delivered %llu", (unsigned long long)st.samples);
    CHECK(st.rx.state == 2, "locked");
    CHECK(std::fabs(st.rx.cfoHz - 1500) < 60, "carrier offset %.1f", st.rx.cfoHz);
    CHECK(st.rx.beaconValid && st.rx.callsign == "LY2ABC", "beacon callsign '%s'", st.rx.callsign.c_str());

    std::vector<float> sp;
    uint64_t seq = 0;
    CHECK(in.spectrum(sp, seq) && sp.size() == 1024 && seq > 0, "spectrum of 1024 bins");

    in.disconnect();
    CHECK(!in.connected(), "disconnected");
    srv.stop();
    return testSummary("kaalapp_rtl");
}
