// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/net/netgate.h"
#include "netcompat.h"
#include <algorithm>
#include <atomic>
#include <cctype>
#include <cstring>
#ifndef _WIN32
#include <netdb.h>
#endif

namespace dect2::netgate {
namespace {
std::atomic<bool> gOn{false};
std::atomic<unsigned> gRefused{0};

bool v4Local(uint32_t a) {   // host byte order
    return (a >> 24) == 127 || (a >> 24) == 10 || (a >> 20) == 0xAC1 || (a >> 16) == 0xC0A8 || (a >> 16) == 0xA9FE ||
           (a >> 8) == 0xE00000 || (a >> 24) == 239 || a == 0xFFFFFFFFu || a == 0;   // link-local and site multicast, broadcast
}
bool loopback(const ::sockaddr* sa) {
    if (sa->sa_family == AF_INET) return (ntohl(((const sockaddr_in*)sa)->sin_addr.s_addr) >> 24) == 127;
    if (sa->sa_family == AF_INET6) return IN6_IS_ADDR_LOOPBACK(&((const sockaddr_in6*)sa)->sin6_addr);
    return false;
}
std::string lower(std::string s) { for (char& c : s) c = (char)std::tolower((unsigned char)c); return s; }
bool endsWith(const std::string& s, const char* e) { const size_t n = std::strlen(e); return s.size() > n && s.compare(s.size() - n, n, e) == 0; }

// "host", "host:port", "[v6]:port" -> host
std::string hostOf(std::string s) {
    if (const size_t at = s.rfind('@'); at != std::string::npos) s.erase(0, at + 1);
    if (!s.empty() && s[0] == '[') { const size_t e = s.find(']'); return e == std::string::npos ? "" : s.substr(1, e - 1); }
    const size_t c = s.find(':');
    return c != std::string::npos && s.find(':', c + 1) == std::string::npos ? s.substr(0, c) : s;
}
}

bool active() { return gOn.load(std::memory_order_relaxed); }
void set(bool on) { gOn = on; }
bool programAllowed() { if (!active()) return true; gRefused++; return false; }
unsigned refusedPrograms() { return gRefused; }

bool addrAllowed(const ::sockaddr* sa) {
    if (!active()) return true;
    if (!sa) return false;
    if (sa->sa_family == AF_INET) return v4Local(ntohl(((const sockaddr_in*)sa)->sin_addr.s_addr));
    if (sa->sa_family == AF_INET6) {
        const uint8_t* b = ((const sockaddr_in6*)sa)->sin6_addr.s6_addr;
        if (IN6_IS_ADDR_V4MAPPED(&((const sockaddr_in6*)sa)->sin6_addr))
            return v4Local((uint32_t)b[12] << 24 | (uint32_t)b[13] << 16 | (uint32_t)b[14] << 8 | b[15]);
        return loopback(sa) || (b[0] == 0xfe && (b[1] & 0xc0) == 0x80) || (b[0] & 0xfe) == 0xfc || (b[0] == 0xff && (b[1] & 0x0f) <= 5);
    }
#ifndef _WIN32
    if (sa->sa_family == AF_UNIX) return false;   // another program on this computer (Discord presence) could pass it on
#endif
    return false;
}

bool bindAllowed(sock_t s, const ::sockaddr* sa) {
    if (!active()) return true;
    int type = 0;
    socklen_t len = sizeof type;
    if (getsockopt(s, SOL_SOCKET, SO_TYPE, (char*)&type, &len) != 0) return false;
    return type == SOCK_DGRAM || (sa && loopback(sa));   // a UDP radio or stream input must bind; what it sends is gated
}

bool nameAllowed(const std::string& host) {
    if (!active()) return true;
    if (host.empty()) return true;   // a passive (listening) lookup
    unsigned char buf[16];
    const std::string h = lower(host);
    if (inet_pton(AF_INET, h.c_str(), buf) == 1 || inet_pton(AF_INET6, h.substr(0, h.find('%')).c_str(), buf) == 1) return true;
    if (h.find_first_not_of("0123456789.") == std::string::npos) return false;
    return h == "localhost" || h.find('.') == std::string::npos || endsWith(h, ".local") || endsWith(h, ".lan") || endsWith(h, ".home.arpa") || endsWith(h, ".localhost");
}

bool hostAllowed(const std::string& host) {
    if (!active()) return true;
    if (host.empty() || !nameAllowed(host)) return false;
    netInit();
    addrinfo hints{};
    addrinfo* res = nullptr;
    if (getaddrinfo(host.c_str(), nullptr, &hints, &res) != 0 || !res) return false;
    bool ok = true;
    for (const addrinfo* a = res; a; a = a->ai_next) ok = ok && addrAllowed(a->ai_addr);
    freeaddrinfo(res);
    return ok;
}

bool uriAllowed(const std::string& uri) {
    if (!active()) return true;
    const std::string u = lower(uri);
    if (u.rfind("usb:", 0) == 0 || u.rfind("local:", 0) == 0 || u.rfind("serial:", 0) == 0) return true;
    if (u == "ip:") return true;   // libiio looks for the radio on the local network
    size_t at = u.find("://");
    std::string rest = at != std::string::npos ? u.substr(at + 3) : u.rfind("ip:", 0) == 0 ? u.substr(3) : u;
    return hostAllowed(hostOf(rest.substr(0, rest.find('/'))));
}

bool argsAllowed(const std::string& args) {
    if (!active()) return true;
    for (size_t pos = 0; pos <= args.size();) {
        const size_t end = std::min(args.find(',', pos), args.size());
        const std::string item = lower(args.substr(pos, end - pos));
        pos = end + 1;
        const size_t eq = item.find('=');
        if (eq == std::string::npos) continue;
        std::string key = item.substr(0, eq), v = item.substr(eq + 1);
        while (!key.empty() && key.front() == ' ') key.erase(0, 1);
        while (!key.empty() && (key.back() == ' ' || std::isdigit((unsigned char)key.back()))) key.pop_back();   // addr0, addr1
        while (!v.empty() && v.front() == ' ') v.erase(0, 1);
        while (!v.empty() && v.back() == ' ') v.pop_back();
        for (const char* k : {"addr", "second_addr", "mgmt_addr", "resource", "remote", "uri", "host", "hostname", "ip", "server", "url"})
            if (key == k && !v.empty() && !uriAllowed(v)) return false;
    }
    return true;
}

bool urlAllowed(const std::string& url) {
    if (!active()) return true;
    const size_t at = url.find("://");
    if (at == std::string::npos) return false;
    const std::string h = hostOf(lower(url.substr(at + 3, url.find_first_of("/?#", at + 3) - (at + 3))));
    return h == "localhost" || h == "127.0.0.1" || h == "::1";
}
}
