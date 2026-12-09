// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A fake rtl_tcp server for the onair-kaal tests: the RTL0 greeting (R820T, 29 gains), the five-byte commands of the client are recorded, and 8-bit IQ is
// streamed round and round (one buffer, or a second one it can be switched to at any time).
#pragma once
#include "../../core/src/net/tcp_client.h"
#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <thread>
#include <vector>

namespace kaaltest {
using namespace dect2;

struct FakeRtlServer {
    sock_t ls = kBadSock;
    int port = 0;
    std::thread th;
    std::atomic<bool> run{true};
    std::mutex mu;
    std::vector<std::pair<int, uint32_t>> cmds;
    std::vector<unsigned char> iq;    // the stream
    std::vector<unsigned char> alt;   // streamed instead of iq after useAlt() (when not empty)
    size_t chunk = 48000;             // bytes per send
    int pauseMs = 20;                 // between sends: 24000 samples per 20 ms by default
    std::atomic<bool> altOn{false};
    std::atomic<uint64_t> sentBytes{0};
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
    void useAlt() { altOn = true; }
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
            bool onAlt = false;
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
                if (altOn && !alt.empty() && !onAlt) { onAlt = true; pos = 0; }
                const std::vector<unsigned char>& src = onAlt ? alt : iq;
                if (pos + chunk > src.size()) pos = 0;
                if (!sockSendAll(c, src.data() + pos, chunk)) break;
                sentBytes += chunk;
                pos += chunk;
                std::this_thread::sleep_for(std::chrono::milliseconds(pauseMs));
            }
            sockShutdown(c);
            sockClose(c);
        }
    }
    void stop() { run = false; if (th.joinable()) th.join(); if (ls != kBadSock) sockClose(ls); }
};

}  // namespace kaaltest
