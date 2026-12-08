// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Sockets for POSIX and Windows (Winsock) behind one small set of names.
#pragma once
// The browser (Emscripten) has no raw sockets and no listening servers: the network features do not start their threads there
#ifdef __EMSCRIPTEN__
namespace dect2 { inline constexpr bool kBrowserNoNet = true; }
#else
namespace dect2 { inline constexpr bool kBrowserNoNet = false; }
#endif
#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#include <iphlpapi.h>
#include <string>
namespace dect2 {
using sock_t = SOCKET;
constexpr sock_t kBadSock = INVALID_SOCKET;
inline void gateRefused() { WSASetLastError(WSAEACCES); }
namespace netgate {   // incognito mode (dect2/net/netgate.h): every connect, bind, name lookup and datagram goes through here
bool addrAllowed(const ::sockaddr*);
bool bindAllowed(sock_t, const ::sockaddr*);
bool nameAllowed(const std::string&);
inline int connect(sock_t s, const ::sockaddr* a, socklen_t n) { if (!addrAllowed(a)) { gateRefused(); return -1; } return ::connect(s, a, n); }
inline int bind(sock_t s, const ::sockaddr* a, socklen_t n) { if (!bindAllowed(s, a)) { gateRefused(); return -1; } return ::bind(s, a, n); }
inline long long sendTo(sock_t s, const void* d, size_t n, int flags, const ::sockaddr* to, socklen_t len) { if (!addrAllowed(to)) { gateRefused(); return -1; } return ::sendto(s, (const char*)d, (int)n, flags, to, len); }
inline int resolve(const char* host, const char* service, const addrinfo* hints, addrinfo** res) { if (!nameAllowed(host ? host : "")) { *res = nullptr; return EAI_FAIL; } return ::getaddrinfo(host, service, hints, res); }
}
inline void netInit() { static const bool once = [] { WSADATA w; return WSAStartup(MAKEWORD(2, 2), &w) == 0; }(); (void)once; }
inline int sockClose(sock_t s) { return closesocket(s); }
inline long long sockSend(sock_t s, const void* d, size_t n) { return send(s, (const char*)d, (int)n, 0); }
inline long long sockSendTo(sock_t s, const void* d, size_t n, const sockaddr_in& to) { return netgate::sendTo(s, d, n, 0, (const sockaddr*)&to, sizeof to); }
inline long long sockRecv(sock_t s, void* d, size_t n) { return recv(s, (char*)d, (int)n, 0); }
// Wait for a socket to become readable (or writable). >0 ready (an error or hang-up counts: the next call reports it), 0 timed out, <0 failed.
// poll() instead of select(): select() overruns its fixed fd_set when the descriptor number is FD_SETSIZE or more, which a busy process reaches.
inline int sockWait(sock_t s, bool write, int ms) {
#ifdef _WIN32
    WSAPOLLFD p{}; p.fd = s; p.events = write ? POLLWRNORM : POLLRDNORM;
    return WSAPoll(&p, 1, ms);
#else
    pollfd p{}; p.fd = s; p.events = write ? POLLOUT : POLLIN;
    int r;
    do { r = poll(&p, 1, ms); } while (r < 0 && errno == EINTR);
    return r;
#endif
}
// 1 byte if one is waiting, 0 if the peer closed the connection, -1 if nothing is there yet
inline long long sockPeekClosed(sock_t s) {
    if (sockWait(s, false, 0) <= 0) return -1;
    char c; return recv(s, &c, 1, MSG_PEEK);   // peek: a byte of the next message must stay in the stream
}
inline void sockShutdown(sock_t s) { shutdown(s, SD_BOTH); }
inline void sockShutdownRead(sock_t s) { shutdown(s, SD_RECEIVE); }
} // namespace dect2
#else
#include <arpa/inet.h>
#include <netdb.h>
#include <string>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <poll.h>
#include <unistd.h>
#include <cerrno>
#include <cstddef>
namespace dect2 {
using sock_t = int;
constexpr sock_t kBadSock = -1;
inline void netInit() {}
inline void gateRefused() { errno = EACCES; }
namespace netgate {   // incognito mode (dect2/net/netgate.h): every connect, bind, name lookup and datagram goes through here
bool addrAllowed(const ::sockaddr*);
bool bindAllowed(sock_t, const ::sockaddr*);
bool nameAllowed(const std::string&);
inline int connect(sock_t s, const ::sockaddr* a, socklen_t n) { if (!addrAllowed(a)) { gateRefused(); return -1; } return ::connect(s, a, n); }
inline int bind(sock_t s, const ::sockaddr* a, socklen_t n) { if (!bindAllowed(s, a)) { gateRefused(); return -1; } return ::bind(s, a, n); }
inline long long sendTo(sock_t s, const void* d, size_t n, int flags, const ::sockaddr* to, socklen_t len) { if (!addrAllowed(to)) { gateRefused(); return -1; } return ::sendto(s, (const char*)d, (int)n, flags, to, len); }
inline int resolve(const char* host, const char* service, const addrinfo* hints, addrinfo** res) { if (!nameAllowed(host ? host : "")) { *res = nullptr; return EAI_FAIL; } return ::getaddrinfo(host, service, hints, res); }
}
inline int sockClose(sock_t s) { return ::close(s); }
// A peer that closed its end must give EPIPE, not SIGPIPE: a test or library user that does not ignore the signal would be killed by it
#ifdef MSG_NOSIGNAL
constexpr int kSendFlags = MSG_NOSIGNAL;
#else
constexpr int kSendFlags = 0;
#endif
inline long long sockSend(sock_t s, const void* d, size_t n) { return send(s, d, n, kSendFlags); }
inline long long sockSendTo(sock_t s, const void* d, size_t n, const sockaddr_in& to) { return netgate::sendTo(s, d, n, kSendFlags, (const sockaddr*)&to, sizeof to); }
inline long long sockRecv(sock_t s, void* d, size_t n) { return recv(s, d, n, 0); }
// Wait for a socket to become readable (or writable). >0 ready (an error or hang-up counts: the next call reports it), 0 timed out, <0 failed.
// poll() instead of select(): select() overruns its fixed fd_set when the descriptor number is FD_SETSIZE or more, which a busy process reaches.
inline int sockWait(sock_t s, bool write, int ms) {
#ifdef _WIN32
    WSAPOLLFD p{}; p.fd = s; p.events = write ? POLLWRNORM : POLLRDNORM;
    return WSAPoll(&p, 1, ms);
#else
    pollfd p{}; p.fd = s; p.events = write ? POLLOUT : POLLIN;
    int r;
    do { r = poll(&p, 1, ms); } while (r < 0 && errno == EINTR);
    return r;
#endif
}
inline long long sockPeekClosed(sock_t s) { char c; return recv(s, &c, 1, MSG_DONTWAIT | MSG_PEEK); }   // peek: a byte of the next message must stay in the stream
inline void sockShutdown(sock_t s) { shutdown(s, SHUT_RDWR); }
inline void sockShutdownRead(sock_t s) { shutdown(s, SHUT_RD); }
} // namespace dect2
#endif
