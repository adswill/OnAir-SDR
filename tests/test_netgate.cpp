// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The incognito network gate: public addresses and names refused, this computer and private LANs allowed, off = no change.
#include "dect2/net/netgate.h"
#include "dect2/engine/updater.h"
#include <atomic>
#include "../core/src/net/tcp_client.h"
#include <cstdio>

using namespace dect2;
static int bad = 0;
#define CHECK(x) do { if (!(x)) { std::printf("FAIL line %d: %s\n", __LINE__, #x); ++bad; } } while (0)

static sockaddr_in at(const char* ip, int port) {
    sockaddr_in a{}; a.sin_family = AF_INET; a.sin_port = htons((uint16_t)port); inet_pton(AF_INET, ip, &a.sin_addr); return a;
}
static bool bound(int type, const char* ip) {
    const sock_t s = socket(AF_INET, type, 0);
    const sockaddr_in a = at(ip, 0);
    const bool ok = netgate::bind(s, (const sockaddr*)&a, sizeof a) == 0;
    sockClose(s);
    return ok;
}

int main() {
    netInit();
    // normal mode: nothing is refused
    CHECK(!netgate::active());
    CHECK(netgate::nameAllowed("pskreporter.info") && netgate::urlAllowed("https://on-air.dev/x") && netgate::uriAllowed("ip:8.8.8.8"));
    CHECK(bound(SOCK_STREAM, "0.0.0.0"));

    netgate::set(true);
    for (const char* ip : {"127.0.0.1", "10.1.2.3", "172.16.0.1", "172.31.255.1", "192.168.2.1", "169.254.1.1", "255.255.255.255"}) CHECK(netgate::hostAllowed(ip));
    for (const char* ip : {"8.8.8.8", "172.32.0.1", "172.15.0.1", "192.169.0.1", "100.64.0.1", "224.0.1.1", "2001:4860:4860::8888", "::ffff:8.8.8.8"}) CHECK(!netgate::hostAllowed(ip));
    CHECK(netgate::hostAllowed("::1") && netgate::hostAllowed("localhost") && netgate::hostAllowed("fd00::1"));
    CHECK(!netgate::nameAllowed("pskreporter.info") && !netgate::nameAllowed("192.168.1.1.example.com") && netgate::nameAllowed("pi.local"));
    CHECK(netgate::uriAllowed("usb:") && netgate::uriAllowed("ip:192.168.2.1") && netgate::uriAllowed("tcp://127.0.0.1:55132") && !netgate::uriAllowed("ip:8.8.8.8"));
    CHECK(netgate::urlAllowed("http://127.0.0.1:8080/a") && !netgate::urlAllowed("http://192.168.1.1/") && !netgate::urlAllowed("http://127.0.0.1@8.8.8.8/"));

    // the socket paths themselves
    std::string err;
    CHECK(tcpConnect("8.8.8.8", 53, 500, err) == kBadSock);
    CHECK(tcpConnect("example.com", 80, 500, err) == kBadSock && err.find("cannot find") != std::string::npos);
    const sock_t u = socket(AF_INET, SOCK_DGRAM, 0);
    CHECK(sockSendTo(u, "x", 1, at("8.8.8.8", 9)) < 0);
    CHECK(sockSendTo(u, "x", 1, at("127.0.0.1", 9)) == 1);
    sockClose(u);
    CHECK(!bound(SOCK_STREAM, "0.0.0.0") && bound(SOCK_STREAM, "127.0.0.1") && bound(SOCK_DGRAM, "0.0.0.0"));

    CHECK(netgate::argsAllowed("driver=remote,remote=tcp://192.168.1.5:55132") && netgate::argsAllowed("serial=ABC,type=b200") && netgate::argsAllowed("addr=192.168.10.2"));
    CHECK(!netgate::argsAllowed("driver=remote,remote=tcp://8.8.8.8:55132") && !netgate::argsAllowed("addr0=8.8.8.8") && !netgate::argsAllowed("type=x300, addr = 1.2.3.4"));
    CHECK(netgate::uriAllowed("ip:") && !netgate::uriAllowed("ip:radio.example.com"));

    // the roads that are not our own sockets: the curl runner (updates, store, badges) and other programs (browser, helpers)
    const std::atomic<bool> cancel{false};
    CHECK(curlRun({"-fsS", "https://example.com/"}, nullptr, cancel) == 7);
    CHECK(curlRun({"-fsS", "http://127.0.0.1:1/", "https://example.com/"}, nullptr, cancel) == 7);
    CHECK(curlRun({"--version"}, nullptr, cancel) == 7);
    const unsigned before = netgate::refusedPrograms();
    openUrl("https://on-air.dev/");
    CHECK(netgate::refusedPrograms() == before + 1);

    netgate::set(false);
    CHECK(netgate::programAllowed());
    CHECK(netgate::hostAllowed("8.8.8.8"));
    std::printf(bad ? "%d checks failed\n" : "netgate ok\n", bad);
    return bad ? 1 : 0;
}
