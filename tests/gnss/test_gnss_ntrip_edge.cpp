// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// NTRIP client edge cases (audit G3-17): a peer that sends "ICY 200 OK" or "ERROR" and never a line end must not make the client buffer bytes until
// the connect timeout; it is refused as not NTRIP at once. Same fake caster as test_gnss_ntrip.cpp.
#include "dect2/gnss/ntrip.h"
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
using SockT = SOCKET;
static const SockT kNone = INVALID_SOCKET;
static void closeSock(SockT s) { closesocket(s); }
#else
#include <arpa/inet.h>
#include <csignal>
#include <netinet/in.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
using SockT = int;
static const SockT kNone = -1;
static void closeSock(SockT s) { close(s); }
#endif

using namespace dect2;
using Clock = std::chrono::steady_clock;
static int fails = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

static void sleepMs(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
static double since(Clock::time_point t) { return std::chrono::duration<double>(Clock::now() - t).count(); }

// ------------------------------------------------------------------------------------------------------------------------------ fake caster
struct Caster {
    SockT ls = kNone;
    int port = 0;
    std::thread th;
    std::atomic<bool> quit{false};
    std::function<void(SockT, const std::string&)> handler;   // gets the connection and the request head
    std::mutex mu;
    std::vector<std::string> requests;

    bool start(std::function<void(SockT, const std::string&)> h) {
#ifdef _WIN32
        WSADATA w; WSAStartup(MAKEWORD(2, 2), &w);
#else
        signal(SIGPIPE, SIG_IGN);
#endif
        handler = std::move(h);
        ls = socket(AF_INET, SOCK_STREAM, 0);
        if (ls == kNone) return false;
        sockaddr_in a{}; a.sin_family = AF_INET; a.sin_port = 0; inet_pton(AF_INET, "127.0.0.1", &a.sin_addr);
        if (bind(ls, (sockaddr*)&a, sizeof a) != 0 || listen(ls, 4) != 0) return false;
        socklen_t n = sizeof a;
        getsockname(ls, (sockaddr*)&a, &n);
        port = ntohs(a.sin_port);
        th = std::thread([this] {
            while (!quit) {
                if (!readable(ls, 50)) continue;
                SockT c = accept(ls, nullptr, nullptr);
                if (c == kNone) continue;
                std::string head;
                const auto t0 = Clock::now();
                while (head.find("\r\n\r\n") == std::string::npos && since(t0) < 3.0) {
                    if (!readable(c, 50)) continue;
                    char b[1024];
                    const int k = (int)recv(c, b, sizeof b, 0);
                    if (k <= 0) break;
                    head.append(b, (size_t)k);
                }
                { std::lock_guard<std::mutex> lk(mu); requests.push_back(head); }
                handler(c, head);
                closeSock(c);
            }
        });
        return true;
    }
    ~Caster() { quit = true; if (th.joinable()) th.join(); if (ls != kNone) closeSock(ls); }

    static bool readable(SockT s, int ms) {
        fd_set rd; FD_ZERO(&rd); FD_SET(s, &rd);
        timeval tv{0, ms * 1000};
#ifdef _WIN32
        return select(0, &rd, nullptr, nullptr, &tv) > 0;
#else
        return select(s + 1, &rd, nullptr, nullptr, &tv) > 0;
#endif
    }
    static bool put(SockT s, const std::string& d) {
        size_t o = 0;
        while (o < d.size()) {
#ifdef MSG_NOSIGNAL
            const int k = (int)send(s, d.data() + o, d.size() - o, MSG_NOSIGNAL);
#else
            const int k = (int)send(s, d.data() + o, (int)(d.size() - o), 0);
#endif
            if (k <= 0) return false;
            o += (size_t)k;
        }
        return true;
    }
    std::string lastRequest() { std::lock_guard<std::mutex> lk(mu); return requests.empty() ? std::string() : requests.back(); }
};

static ntrip::Config cfgFor(const Caster& c) {
    ntrip::Config k;
    k.host = "127.0.0.1"; k.port = c.port; k.mountpoint = "TEST1"; k.user = "u"; k.password = "p";
    k.connectTimeoutMs = 3000; k.ggaIntervalS = 0;
    return k;
}

static void runNoCrlf(const char* lead) {
    Caster ca;
    CHECK(ca.start([&](SockT c, const std::string&) {
        Caster::put(c, lead);
        const std::string junk(1000, 'x');
        const auto t0 = Clock::now();
        for (int i = 0; i < 40 && !ca.quit && since(t0) < 4.0; i++) { if (!Caster::put(c, junk)) break; sleepMs(5); }   // 40 KB, no CRLF
        while (!ca.quit && since(t0) < 3.0) sleepMs(20);
    }));
    auto cfg = cfgFor(ca);
    cfg.connectTimeoutMs = 20000;            // the old code waited for this
    ntrip::Client cl;
    CHECK(cl.start(cfg));
    const auto t0 = Clock::now();
    while (cl.state() != ntrip::Client::State::Failed && since(t0) < 3.5) sleepMs(20);
    CHECK(cl.state() == ntrip::Client::State::Failed);
    CHECK(since(t0) < 3.5);
    cl.stop();
}

int main() {
    runNoCrlf("ICY 200 OK");
    runNoCrlf("ERROR - Bad");
    if (fails) { std::printf("%d failure(s)\n", fails); return 1; }
    std::printf("gnss_ntrip_edge ok\n");
    return 0;
}
