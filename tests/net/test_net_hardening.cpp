// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Network hardening (audit G9): the tuner's HLS route needs the key to start a pipeline and caps connections and header time, stop() waits for
// its connection threads, the socket wait works for descriptor numbers above FD_SETSIZE, and the HTTP/2 client gives a TLS handshake time to finish.
#include "dect2/engine/engine.h"
#include "dect2/net/nettuner.h"
#include "../../core/src/net/h2_client.h"
#include "../../core/src/net/tcp_client.h"
#include "../../core/src/net/tls_conn.h"
#include <atomic>
#include <chrono>
#include <cstring>
#include <thread>
#include <vector>
#ifndef _WIN32
#include <fcntl.h>
#include <sys/resource.h>
#endif
using namespace dect2;
#include "../common/test_util.h"

static void sleepMs(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
static double nowS() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

static sock_t listenLoopback(int& port) {
    sock_t l = socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in a{}; a.sin_family = AF_INET; a.sin_addr.s_addr = htonl(INADDR_LOOPBACK); a.sin_port = 0;
    if (bind(l, (sockaddr*)&a, sizeof a) != 0 || listen(l, 64) != 0) return kBadSock;
    socklen_t n = sizeof a; getsockname(l, (sockaddr*)&a, &n);
    port = ntohs(a.sin_port);
    return l;
}

static std::string httpGet(int port, const std::string& target) {
    std::string err;
    sock_t s = tcpConnect("127.0.0.1", port, 2000, err);
    if (s == kBadSock) return "";
    sockRecvTimeout(s, 30000);
    const std::string req = "GET " + target + " HTTP/1.1\r\nHost: x\r\n\r\n";
    sockSendAll(s, req.data(), req.size());
    std::string r; char b[1024]; long long k;
    while ((k = sockRecv(s, b, sizeof b)) > 0) r.append(b, (size_t)k);
    sockClose(s);
    return r;
}
static bool hasStatus(const std::string& r, int code) { return r.rfind("HTTP/1.1 " + std::to_string(code), 0) == 0; }

static void testTunerHls() {
    Engine eng;
    NetTuner t(eng);
    int port = 0;
    { sock_t l = listenLoopback(port); sockClose(l); }
    NetTunerConfig c; c.port = port; c.key = "sesame";
    CHECK(t.start(c), "tuner starts");
    // a segment fetch without the key must never start a pipeline, whatever the service id
    for (int sid = 100; sid < 130; sid++) {
        const std::string r = httpGet(port, "/hls/" + std::to_string(sid) + "/seg.ts");
        CHECK(hasStatus(r, 404), "segment of an unknown stream: %.20s", r.c_str());
    }
    CHECK(t.stats().hlsPipelines == 0, "no pipeline from segment requests (%d)", t.stats().hlsPipelines);
    CHECK(hasStatus(httpGet(port, "/hls/5/index.m3u8"), 401), "playlist without the key");
    // a keyed playlist for a service the receiver does not have starts nothing and answers at once
    const double t0 = nowS();
    const std::string r = httpGet(port, "/hls/777/index.m3u8?key=sesame");
    CHECK(hasStatus(r, 404) || hasStatus(r, 503), "keyed playlist of an unknown service: %.20s", r.c_str());
    CHECK(nowS() - t0 < 3.0, "answered at once (%.1f s)", nowS() - t0);
    CHECK(t.stats().hlsPipelines == 0, "no pipeline for an unknown service (%d)", t.stats().hlsPipelines);
    // the key must be the whole value of the key parameter: a query that only contains it is refused
    CHECK(hasStatus(httpGet(port, "/hls/5/index.m3u8?x=sesamejunk"), 401), "key hidden in another parameter");
    CHECK(hasStatus(httpGet(port, "/hls/5/index.m3u8?keyfoo=sesame"), 401), "longer parameter name");
    CHECK(hasStatus(httpGet(port, "/hls/5/index.m3u8?xkey=sesame"), 401), "prefixed parameter name");
    CHECK(hasStatus(httpGet(port, "/hls/5/index.m3u8?key=sesamejunk"), 401), "key with a tail");
    CHECK(hasStatus(httpGet(port, "/hls/5/index.m3u8?key=sesam"), 401), "key cut short");
    CHECK(!hasStatus(httpGet(port, "/hls/5/index.m3u8?a=1&key=sesame&b=2"), 401), "exact key among other parameters");
    t.stop();
}

static void testTunerFlood() {
    Engine eng;
    NetTuner t(eng);
    int port = 0;
    { sock_t l = listenLoopback(port); sockClose(l); }
    NetTunerConfig c; c.port = port;
    CHECK(t.start(c), "tuner starts");
    std::vector<sock_t> idle;
    std::string err;
    for (int i = 0; i < 48; i++) { sock_t s = tcpConnect("127.0.0.1", port, 2000, err); if (s != kBadSock) idle.push_back(s); }
    sleepMs(400);
    int closed = 0;
    for (sock_t s : idle) if (sockWait(s, false, 0) > 0) { if (sockPeekClosed(s) == 0) closed++; }
    CHECK(closed >= 10, "connections over the cap are closed at once (%d of %zu)", closed, idle.size());
    // the ones that were let in and say nothing are dropped after the header time
    const double t0 = nowS();
    int open = 0;
    while (nowS() - t0 < 8.0) {
        open = 0;
        for (sock_t s : idle) { if (sockWait(s, false, 0) > 0 && sockPeekClosed(s) == 0) continue; open++; }
        if (open == 0) break;
        sleepMs(200);
    }
    CHECK(open == 0, "silent connections are dropped after a few seconds (%d left)", open);
    // stop() with silent clients still connected returns promptly and joins the threads
    std::vector<sock_t> again;
    for (int i = 0; i < 5; i++) { sock_t s = tcpConnect("127.0.0.1", port, 2000, err); if (s != kBadSock) again.push_back(s); }
    sleepMs(100);
    const double t1 = nowS();
    t.stop();
    const double took = nowS() - t1;
    printf("  stop() with %zu silent connections: %.3f s\n", again.size(), took);
    CHECK(took < 2.0, "stop() wakes silent connections (%.1f s)", took);
    for (sock_t s : idle) sockClose(s);
    for (sock_t s : again) sockClose(s);
}

static void testHighDescriptor() {
#ifndef _WIN32
    rlimit rl{}; getrlimit(RLIMIT_NOFILE, &rl);
    if (rl.rlim_cur < 1400) { rl.rlim_cur = rl.rlim_max < 1400 ? rl.rlim_max : 1400; setrlimit(RLIMIT_NOFILE, &rl); }
    int port = 0;
    sock_t l = listenLoopback(port);
    CHECK(l != kBadSock, "listen");
    std::string err;
    sock_t c = tcpConnect("127.0.0.1", port, 2000, err);
    sockaddr_in pa{}; socklen_t pl = sizeof pa;
    sock_t a = accept(l, (sockaddr*)&pa, &pl);
    CHECK(c != kBadSock && a != kBadSock, "connected");
    const int hi = fcntl(c, F_DUPFD, FD_SETSIZE + 50);   // a descriptor number a busy process reaches: select() would overrun its fd_set
    if (hi < 0) { printf("skip: cannot raise a descriptor above FD_SETSIZE\n"); }
    else {
        CHECK(sockWait(hi, false, 20) == 0, "nothing to read yet");
        sockSend(a, "x", 1);
        CHECK(sockWait(hi, false, 2000) > 0, "readable once data arrives");
        CHECK(sockWait(hi, true, 2000) > 0, "writable");
        close(hi);
    }
    sockClose(c); sockClose(a); sockClose(l);
#endif
}

static void testH2Handshake() {
    if (!tls::available()) { printf("skip: no TLS in this build\n"); return; }
    int port = 0;
    sock_t l = listenLoopback(port);
    std::atomic<bool> done{false};
    // a server that thinks for half a second before it answers (a long way away): the client used to give up after 100 ms
    std::thread srv([&] {
        sockaddr_in pa{}; socklen_t pl = sizeof pa;
        sock_t a = accept(l, (sockaddr*)&pa, &pl);
        sleepMs(600);
        if (a != kBadSock) sockClose(a);
        done = true;
    });
    h2::Client cl;
    std::string err;
    const double t0 = nowS();
    const bool ok = cl.open("127.0.0.1", port, err);
    const double dt = nowS() - t0;
    CHECK(!ok, "no TLS server behind it");
    CHECK(dt >= 0.45, "the handshake waited for the slow server (%.2f s)", dt);
    srv.join();
    sockClose(l);
}

int main() {
    testTunerHls();
    testTunerFlood();
    testHighDescriptor();
    testH2Handshake();
    return testSummary("net_hardening");
}
