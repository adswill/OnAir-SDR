// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// "Share my radio" hardening, with real loopback / LAN-address sockets: at most 8 clients (the rest are closed at once), a client whose descriptor
// is above 1024 still works (poll, not select), and a LAN share is open by default; one set to ask for the token wants it from other computers: nothing is sent to a client
// without it or with a wrong one, a silent one is dropped, the loopback client needs none, and "no token" (the default) lets everyone in.
#include "../../core/src/net/tcp_client.h"
#include "dect2/net/share.h"
#include <atomic>
#include <chrono>
#include <cstring>
#include <thread>
#include <vector>
#ifndef _WIN32
#include <arpa/inet.h>
#include <fcntl.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <sys/resource.h>
#include <unistd.h>
#endif
using namespace dect2;
#include "../common/test_util.h"

static void sleepMs(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }

#ifndef _WIN32
static std::string lanAddress() {   // an IPv4 address of this computer that is not loopback ("" when none)
    ifaddrs* ifs = nullptr;
    std::string r;
    if (getifaddrs(&ifs) != 0) return r;
    for (ifaddrs* a = ifs; a && r.empty(); a = a->ifa_next) {
        if (!a->ifa_addr || a->ifa_addr->sa_family != AF_INET || !(a->ifa_flags & IFF_UP) || (a->ifa_flags & IFF_LOOPBACK)) continue;
        char b[64];
        inet_ntop(AF_INET, &((sockaddr_in*)a->ifa_addr)->sin_addr, b, sizeof b);
        if (strncmp(b, "169.254.", 8) != 0) r = b;
    }
    freeifaddrs(ifs);
    return r;
}
#else
static std::string lanAddress() { return ""; }
#endif

static sock_t dial(const std::string& host, int port) { std::string e; return tcpConnect(host, port, 2000, e); }
// bytes that arrive within ms (up to n); -1 when the server closed the connection
static long long gotWithin(sock_t s, unsigned char* b, size_t n, int ms) {
    sockRecvTimeout(s, ms);
    const long long k = sockRecv(s, b, n);
    if (k == 0) return -1;
    return k < 0 ? 0 : k;
}
static void sendToken(sock_t s, const std::string& token) {   // command 0xF0, four characters each, the last group padded with zeros
    for (size_t i = 0; i < token.size(); i += 4) {
        unsigned char c[5] = {0xF0, 0, 0, 0, 0};
        for (size_t j = 0; j < 4 && i + j < token.size(); j++) c[1 + j] = (unsigned char)token[i + j];
        sockSendAll(s, c, sizeof c);
    }
}

static void testClientCap(ShareServer& sh) {
    ShareConfig c; c.on = true; c.port = 0;
    sh.configure(c);
    const int port = sh.config().port;
    std::vector<sock_t> v;
    for (int i = 0; i < 12; i++) v.push_back(dial("127.0.0.1", port));
    sleepMs(400);
    CHECK(sh.status().clients.size() == 8, "at most 8 clients are kept (%d)", (int)sh.status().clients.size());
    int closed = 0;
    for (sock_t s : v) { unsigned char b[64]; long long k = gotWithin(s, b, sizeof b, 50); if (k == 12) k = gotWithin(s, b, sizeof b, 50); if (k < 0) closed++; }
    CHECK(closed == 4, "the 4 clients over the cap are closed at once (%d)", closed);
    for (sock_t s : v) sockClose(s);
    sleepMs(300);
    CHECK(sh.status().clients.empty(), "all gone");
}

static void testHighDescriptor(ShareServer& sh) {
#ifndef _WIN32
    rlimit rl{};
    if (getrlimit(RLIMIT_NOFILE, &rl) != 0) return;
    const rlim_t want = 1400;
    if (rl.rlim_cur < want) { rl.rlim_cur = rl.rlim_max < want ? rl.rlim_max : want; setrlimit(RLIMIT_NOFILE, &rl); getrlimit(RLIMIT_NOFILE, &rl); }
    if (rl.rlim_cur < 1200) { printf("skipped: descriptor limit %llu\n", (unsigned long long)rl.rlim_cur); return; }
    std::vector<int> fill;
    for (int i = 0; i < 1100; i++) { const int f = open("/dev/null", O_RDONLY); if (f < 0) break; fill.push_back(f); }
    const int port = sh.config().port;
    sock_t s = socket(AF_INET, SOCK_STREAM, 0);   // a plain blocking connect: tcpConnect waits with select(), which cannot take descriptors above 1024
    sockaddr_in a{}; a.sin_family = AF_INET; a.sin_port = htons((uint16_t)port); inet_pton(AF_INET, "127.0.0.1", &a.sin_addr);
    if (connect(s, (sockaddr*)&a, sizeof a) != 0) { close(s); s = kBadSock; }
    CHECK(s != kBadSock && (int)s > 1024, "the client socket is above descriptor 1024 (%d)", (int)s);
    unsigned char b[12];
    CHECK(gotWithin(s, b, sizeof b, 1500) == 12 && memcmp(b, "RTL0", 4) == 0, "a client at a high descriptor still gets the greeting");
    sockClose(s);
    for (int f : fill) close(f);
    sleepMs(200);
#else
    (void)sh;
#endif
}

static void testToken(ShareServer& sh) {
    const std::string ip = lanAddress();
    if (ip.empty()) { printf("skipped: no LAN address\n"); return; }
    ShareConfig c; c.on = true; c.port = 0; c.lan = true;
    unsigned char b[64];
    {   // as it comes: open, so SDR#, SDR++ and GQRX can connect
        sh.configure(c);
        CHECK(sh.config().lanNoToken && sh.config().token.empty(), "a LAN share is open by default");
        sock_t s = dial(ip, sh.config().port);
        CHECK(gotWithin(s, b, sizeof b, 1500) == 12, "by default every client is greeted");
        sockClose(s);
    }
    c.lanNoToken = false; c.port = sh.config().port;   // advanced: ask for the token
    sh.configure(c);
    ShareConfig cur = sh.config();
    CHECK(cur.token.size() == 32 && !cur.lanNoToken, "a share that asks for a token makes one (%d)", (int)cur.token.size());
    const int port = cur.port;
    {   // no token: nothing is sent
        sock_t s = dial(ip, port);
        CHECK(s != kBadSock, "connect over the LAN address");
        CHECK(gotWithin(s, b, sizeof b, 700) == 0, "no greeting and no samples before the token");
        std::vector<cf32> iq(4000, cf32(0.1f, 0.1f));
        sh.offer(iq.data(), iq.size());
        CHECK(gotWithin(s, b, sizeof b, 300) == 0, "no samples for a client without the token");
        sockClose(s);
    }
    {   // a wrong token: closed, never greeted
        sock_t s = dial(ip, port);
        std::string bad = cur.token; bad[5] = bad[5] == 'a' ? 'b' : 'a';
        sendToken(s, bad);
        const long long k = gotWithin(s, b, sizeof b, 1000);
        CHECK(k == -1, "a wrong token is refused (%lld)", k);
        sockClose(s);
    }
    {   // the right one
        sock_t s = dial(ip, port);
        sendToken(s, cur.token);
        CHECK(gotWithin(s, b, sizeof b, 1500) == 12 && memcmp(b, "RTL0", 4) == 0, "the right token gets the greeting");
        sockClose(s);
    }
    {   // this computer's own programs need no token
        sock_t s = dial("127.0.0.1", port);
        CHECK(gotWithin(s, b, sizeof b, 1500) == 12, "loopback client without a token is greeted");
        sockClose(s);
    }
    {   // a client that sends nothing is dropped
        sock_t s = dial(ip, port);
        const long long k = gotWithin(s, b, sizeof b, 7000);
        CHECK(k == -1, "a silent unauthenticated client is dropped (%lld)", k);
        sockClose(s);
    }
    {   // switched off again: no token at all
        c.port = port; c.lanNoToken = true;
        sh.configure(c);
        sock_t s = dial(ip, sh.config().port);
        CHECK(gotWithin(s, b, sizeof b, 1500) == 12, "with 'no token' every client is greeted");
        sockClose(s);
    }
}

// Every offered sample reaches a client that keeps up, in order, or is counted as dropped; nothing is lost because the server thread was busy.
// A client that starts reading late (a backlog of several MB) gets its bytes in order too. Less than the 8 MB limit is offered, so nothing is dropped.
static void testNothingLost(ShareServer& sh, int lateMs) {
    ShareConfig off; sh.configure(off);
    ShareConfig c; c.on = true; c.port = 0;
    sh.configure(c);
    sock_t s = dial("127.0.0.1", sh.config().port);
    unsigned char hello[12];
    size_t h = 0;
    while (h < sizeof hello) { const long long k = gotWithin(s, hello + h, sizeof hello - h, 2000); if (k <= 0) break; h += (size_t)k; }
    CHECK(h == sizeof hello, "greeted (%d)", (int)h);
    constexpr size_t kBlock = 8192, kBlocks = 370, kTotal = 2 * kBlock * kBlocks;   // about 6 MB
    size_t got = 0, wrong = 0;
    std::thread reader([&] {
        sleepMs(lateMs);
        std::vector<unsigned char> b(1 << 16);
        while (got < kTotal) {
            const long long k = gotWithin(s, b.data(), b.size(), 1500);
            if (k <= 0) break;   // nothing more for 1.5 s
            for (long long j = 0; j < k; j++, got++) wrong += b[(size_t)j] != (unsigned char)(got % 251);
        }
    });
    std::vector<cf32> iq(kBlock);
    for (size_t n = 0, i = 0; i < kBlocks; i++) {
        auto v = [&] { return ((float)(n++ % 251) - 127.4f) / 128.f; };   // shareToU8 gives n % 251 back
        for (cf32& x : iq) { const float re = v(); x = cf32(re, v()); }
        sh.offer(iq.data(), iq.size());
        if (i % 2) sleepMs(1);
    }
    reader.join();
    const uint64_t dropped = sh.status().droppedBytes;
    CHECK(got == kTotal && dropped == 0, "late %d ms: %llu received, %llu dropped of %llu bytes", lateMs, (unsigned long long)got, (unsigned long long)dropped, (unsigned long long)kTotal);
    CHECK(wrong == 0, "late %d ms: %llu bytes out of order", lateMs, (unsigned long long)wrong);
    sockClose(s);
}

// Two engines offer at the same time (the app's and the TX studio's decode check): every block arrives whole.
static void testTwoCallers(ShareServer& sh) {
    ShareConfig off; sh.configure(off);
    ShareConfig c; c.on = true; c.port = 0;
    sh.configure(c);
    sock_t s = dial("127.0.0.1", sh.config().port);
    unsigned char hello[12];
    size_t h = 0;
    while (h < sizeof hello) { const long long k = gotWithin(s, hello + h, sizeof hello - h, 2000); if (k <= 0) break; h += (size_t)k; }
    CHECK(h == sizeof hello, "greeted (%d)", (int)h);
    constexpr size_t kBlocks = 40, kSize[2] = {40000, 50000};   // 7.2 MB in all: nothing is dropped
    constexpr unsigned char kByte[2] = {10, 200};
    constexpr size_t kTotal = 2 * kBlocks * (kSize[0] + kSize[1]);
    size_t got = 0, count[2] = {0, 0};
    std::thread reader([&] {
        std::vector<unsigned char> b(1 << 16);
        while (got < kTotal) {
            const long long k = gotWithin(s, b.data(), b.size(), 1500);
            if (k <= 0) break;
            for (long long j = 0; j < k; j++, got++)
                for (int t = 0; t < 2; t++) count[t] += b[(size_t)j] == kByte[t];
        }
    });
    std::atomic<int> ready{0};
    auto caller = [&](int t) {
        const float v = ((float)kByte[t] - 127.4f) / 128.f;
        const std::vector<cf32> iq(kSize[t], cf32(v, v));
        for (ready++; ready.load() < 2;) std::this_thread::yield();
        for (size_t i = 0; i < kBlocks; i++) sh.offer(iq.data(), iq.size());
    };
    std::thread a(caller, 0), b2(caller, 1);
    a.join(); b2.join();
    reader.join();
    CHECK(got == kTotal && count[0] == 2 * kBlocks * kSize[0] && count[1] == 2 * kBlocks * kSize[1],
          "two callers: %llu of %llu bytes, %llu and %llu of each", (unsigned long long)got, (unsigned long long)kTotal, (unsigned long long)count[0], (unsigned long long)count[1]);
    sockClose(s);
}

int main() {
    netInit();
    ShareServer& sh = ShareServer::get();
    testClientCap(sh);
    testHighDescriptor(sh);
    testToken(sh);
    testNothingLost(sh, 0);
    testNothingLost(sh, 300);
    testTwoCallers(sh);
    ShareConfig off; sh.configure(off);
    return testSummary("share_server");
}
