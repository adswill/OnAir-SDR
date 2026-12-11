// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// See tls_stream.h. The TLS libraries are the system's own (OpenSSL through tls_conn.cpp, Apple's Secure Transport, Windows' Schannel);
// none of their code is copied.
#include "tls_stream.h"
#include "tcp_client.h"
#include "tls_conn.h"
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <vector>

#if defined(__APPLE__) && !defined(DECT2_TLS)
#define DECT2_TLS_APPLE 1
#include <Security/SecureTransport.h>
#include <Security/Security.h>
#pragma clang diagnostic ignored "-Wdeprecated-declarations"   // Secure Transport is deprecated but present on every macOS and iOS; it needs no extra library
#endif

#if defined(_WIN32) && !defined(DECT2_TLS)
#define DECT2_TLS_SCHANNEL 1
#define SECURITY_WIN32
#include <windows.h>
#include <security.h>
#include <schannel.h>
#include <sspi.h>
#endif

namespace dect2 {

bool TlsStream::readAll(void* d, size_t n) {
    char* p = (char*)d;
    while (n > 0) {
        const long k = read(p, n);
        if (k <= 0) return false;
        p += k; n -= (size_t)k;
    }
    return true;
}

namespace {

bool loopbackHost(const std::string& h) { return h == "localhost" || h == "::1" || h == "[::1]" || h.compare(0, 4, "127.") == 0; }

// the plain socket under every stream
class SockBase : public TlsStream {
public:
    explicit SockBase(sock_t s) : s_(s) {}
    ~SockBase() override { if (s_ != kBadSock) sockClose(s_); }
    void setReceiveTimeout(int ms) override { sockRecvTimeout(s_, ms); }
    void shutdown() override { if (s_ != kBadSock) sockShutdown(s_); }
protected:
    sock_t s_;
};

class PlainStream : public SockBase {
public:
    using SockBase::SockBase;
    long read(void* d, size_t n) override { return (long)sockRecv(s_, d, n); }
    bool writeAll(const void* d, size_t n) override { return sockSendAll(s_, d, n); }
};

#if defined(DECT2_TLS)
// OpenSSL (Linux builds that find it, and builds made with DECT2_WITH_TLS)
class OsslStream : public SockBase {
public:
    OsslStream(sock_t s, tls::Ctx* c, tls::Conn* k) : SockBase(s), ctx_(c), conn_(k) {}
    ~OsslStream() override { if (conn_) tls::close(conn_); if (ctx_) tls::freeCtx(ctx_); }
    long read(void* d, size_t n) override { return tls::read(conn_, d, n); }
    bool writeAll(const void* d, size_t n) override {
        const char* p = (const char*)d;
        while (n > 0) { const long k = tls::write(conn_, p, n); if (k <= 0) return false; p += k; n -= (size_t)k; }
        return true;
    }
private:
    tls::Ctx* ctx_;
    tls::Conn* conn_;
};
#endif

#if defined(DECT2_TLS_APPLE)
OSStatus stRead(SSLConnectionRef c, void* d, size_t* len) {
    const sock_t s = (sock_t)(intptr_t)c;
    size_t got = 0;
    while (got < *len) {
        const long long k = sockRecv(s, (char*)d + got, *len - got);
        if (k <= 0) { *len = got; return k == 0 ? errSSLClosedGraceful : errSSLClosedAbort; }
        got += (size_t)k;
    }
    return noErr;
}
OSStatus stWrite(SSLConnectionRef c, const void* d, size_t* len) {
    const sock_t s = (sock_t)(intptr_t)c;
    if (!sockSendAll(s, d, *len)) { *len = 0; return errSSLClosedAbort; }
    return noErr;
}
class AppleStream : public SockBase {
public:
    AppleStream(sock_t s, SSLContextRef c) : SockBase(s), c_(c) {}
    ~AppleStream() override { if (c_) { SSLClose(c_); CFRelease(c_); } }
    long read(void* d, size_t n) override {
        size_t got = 0;
        const OSStatus st = SSLRead(c_, d, n, &got);
        if (got > 0) return (long)got;
        return st == noErr ? 0 : -1;
    }
    bool writeAll(const void* d, size_t n) override {
        const char* p = (const char*)d;
        while (n > 0) {
            size_t put = 0;
            const OSStatus st = SSLWrite(c_, p, n, &put);
            if (st != noErr && put == 0) return false;
            p += put; n -= put;
        }
        return true;
    }
private:
    SSLContextRef c_;
};
#endif

#if defined(DECT2_TLS_SCHANNEL)
class SchStream : public SockBase {
public:
    explicit SchStream(sock_t s) : SockBase(s) {}
    ~SchStream() override {
        if (haveCtx_) DeleteSecurityContext(&ctx_);
        if (haveCred_) FreeCredentialsHandle(&cred_);
    }
    bool handshake(const std::string& host, std::string& err) {
        SCHANNEL_CRED sc{};
        sc.dwVersion = SCHANNEL_CRED_VERSION;
        sc.grbitEnabledProtocols = SP_PROT_TLS1_2_CLIENT;
        sc.dwFlags = SCH_CRED_AUTO_CRED_VALIDATION | SCH_CRED_NO_DEFAULT_CREDS | SCH_USE_STRONG_CRYPTO;   // the chain and the name are checked
        TimeStamp ts;
        if (AcquireCredentialsHandleA(nullptr, (LPSTR)UNISP_NAME_A, SECPKG_CRED_OUTBOUND, nullptr, &sc, nullptr, nullptr, &cred_, &ts) != SEC_E_OK) {
            err = "the system's TLS (Schannel) did not start"; return false;
        }
        haveCred_ = true;
        const DWORD want = ISC_REQ_SEQUENCE_DETECT | ISC_REQ_REPLAY_DETECT | ISC_REQ_CONFIDENTIALITY | ISC_REQ_ALLOCATE_MEMORY | ISC_REQ_STREAM;
        DWORD attrs = 0;
        bool first = true;
        in_.clear();
        for (int round = 0; round < 64; round++) {
            SecBuffer ib[2]; SecBufferDesc id{SECBUFFER_VERSION, 2, ib};
            ib[0].BufferType = SECBUFFER_TOKEN; ib[0].pvBuffer = in_.empty() ? nullptr : in_.data(); ib[0].cbBuffer = (unsigned long)in_.size();
            ib[1].BufferType = SECBUFFER_EMPTY; ib[1].pvBuffer = nullptr; ib[1].cbBuffer = 0;
            SecBuffer ob[1]; SecBufferDesc od{SECBUFFER_VERSION, 1, ob};
            ob[0].BufferType = SECBUFFER_TOKEN; ob[0].pvBuffer = nullptr; ob[0].cbBuffer = 0;
            const SECURITY_STATUS st = InitializeSecurityContextA(&cred_, first ? nullptr : &ctx_, first ? (SEC_CHAR*)host.c_str() : nullptr, want, 0, 0,
                                                                  first ? nullptr : &id, 0, first ? &ctx_ : nullptr, &od, &attrs, &ts);
            if (first) { haveCtx_ = true; first = false; }
            if (ob[0].cbBuffer > 0 && ob[0].pvBuffer) {
                const bool sent = sockSendAll(s_, ob[0].pvBuffer, ob[0].cbBuffer);
                FreeContextBuffer(ob[0].pvBuffer);
                if (!sent) { err = "the connection dropped during the TLS handshake"; return false; }
            }
            if (st == SEC_E_INCOMPLETE_MESSAGE) { if (!more()) { err = "the connection dropped during the TLS handshake"; return false; } continue; }
            if (ib[1].BufferType == SECBUFFER_EXTRA && ib[1].cbBuffer > 0) in_.erase(in_.begin(), in_.end() - (long)ib[1].cbBuffer);
            else if (st != SEC_I_INCOMPLETE_CREDENTIALS) in_.clear();
            if (st == SEC_E_OK) {
                if (QueryContextAttributesA(&ctx_, SECPKG_ATTR_STREAM_SIZES, &sizes_) != SEC_E_OK) { err = "TLS: no stream sizes"; return false; }
                return true;
            }
            if (st == SEC_I_CONTINUE_NEEDED) { if (in_.empty() && !more()) { err = "the connection dropped during the TLS handshake"; return false; } continue; }
            if (st == SEC_I_INCOMPLETE_CREDENTIALS) continue;
            char b[96]; snprintf(b, sizeof b, "the TLS handshake failed (Schannel 0x%08lx: the server's certificate may not be trusted)", (unsigned long)st);
            err = b;
            return false;
        }
        err = "the TLS handshake did not finish";
        return false;
    }
    long read(void* d, size_t n) override {
        while (plain_.empty()) {
            if (closed_) return 0;
            if (in_.empty() && !more()) return -1;
            SecBuffer b[4]; SecBufferDesc bd{SECBUFFER_VERSION, 4, b};
            b[0].BufferType = SECBUFFER_DATA; b[0].pvBuffer = in_.data(); b[0].cbBuffer = (unsigned long)in_.size();
            for (int i = 1; i < 4; i++) { b[i].BufferType = SECBUFFER_EMPTY; b[i].pvBuffer = nullptr; b[i].cbBuffer = 0; }
            const SECURITY_STATUS st = DecryptMessage(&ctx_, &bd, 0, nullptr);
            if (st == SEC_E_INCOMPLETE_MESSAGE) { if (!more()) return -1; continue; }
            if (st == SEC_I_CONTEXT_EXPIRED) { closed_ = true; return 0; }
            if (st != SEC_E_OK && st != SEC_I_RENEGOTIATE) return -1;
            std::vector<char> extra;
            for (int i = 1; i < 4; i++) {
                if (b[i].BufferType == SECBUFFER_DATA) plain_.insert(plain_.end(), (char*)b[i].pvBuffer, (char*)b[i].pvBuffer + b[i].cbBuffer);
                if (b[i].BufferType == SECBUFFER_EXTRA) extra.assign((char*)b[i].pvBuffer, (char*)b[i].pvBuffer + b[i].cbBuffer);
            }
            in_.swap(extra);
            if (st == SEC_I_RENEGOTIATE) return -1;   // not done by SimTX's servers; ends the stream rather than guessing
        }
        const size_t k = std::min(n, plain_.size());
        memcpy(d, plain_.data(), k);
        plain_.erase(plain_.begin(), plain_.begin() + (long)k);
        return (long)k;
    }
    bool writeAll(const void* d, size_t n) override {
        const char* p = (const char*)d;
        std::vector<char> buf;
        while (n > 0) {
            const size_t k = std::min(n, (size_t)sizes_.cbMaximumMessage);
            buf.resize(sizes_.cbHeader + k + sizes_.cbTrailer);
            memcpy(buf.data() + sizes_.cbHeader, p, k);
            SecBuffer b[4]; SecBufferDesc bd{SECBUFFER_VERSION, 4, b};
            b[0].BufferType = SECBUFFER_STREAM_HEADER; b[0].pvBuffer = buf.data(); b[0].cbBuffer = sizes_.cbHeader;
            b[1].BufferType = SECBUFFER_DATA; b[1].pvBuffer = buf.data() + sizes_.cbHeader; b[1].cbBuffer = (unsigned long)k;
            b[2].BufferType = SECBUFFER_STREAM_TRAILER; b[2].pvBuffer = buf.data() + sizes_.cbHeader + k; b[2].cbBuffer = sizes_.cbTrailer;
            b[3].BufferType = SECBUFFER_EMPTY; b[3].pvBuffer = nullptr; b[3].cbBuffer = 0;
            if (EncryptMessage(&ctx_, 0, &bd, 0) != SEC_E_OK) return false;
            if (!sockSendAll(s_, buf.data(), b[0].cbBuffer + b[1].cbBuffer + b[2].cbBuffer)) return false;
            p += k; n -= k;
        }
        return true;
    }
private:
    bool more() {
        char b[16384];
        const long long k = sockRecv(s_, b, sizeof b);
        if (k <= 0) return false;
        in_.insert(in_.end(), b, b + k);
        return true;
    }
    CredHandle cred_{};
    CtxtHandle ctx_{};
    bool haveCred_ = false, haveCtx_ = false, closed_ = false;
    SecPkgContext_StreamSizes sizes_{};
    std::vector<char> in_, plain_;
};
#endif

} // namespace

bool tlsStreamAvailable() {
#if defined(__EMSCRIPTEN__)
    return false;
#elif defined(DECT2_TLS) || defined(DECT2_TLS_APPLE) || defined(DECT2_TLS_SCHANNEL)
    return true;
#else
    return false;
#endif
}

std::unique_ptr<TlsStream> tlsStreamOpen(const std::string& host, int port, int timeoutMs, bool plain, std::string& err) {
    if (plain && !loopbackHost(host)) { err = "a connection without TLS is only allowed to this computer"; return nullptr; }
    if (!plain && !tlsStreamAvailable()) { err = "this build has no TLS"; return nullptr; }
    sock_t s = tcpConnect(host, port, timeoutMs, err);
    if (s == kBadSock) return nullptr;
    sockRecvTimeout(s, timeoutMs);   // the handshake gives up after this; the caller sets its own afterwards
    if (plain) return std::make_unique<PlainStream>(s);
#if defined(DECT2_TLS)
    tls::Ctx* ctx = tls::makeClientCtx(err);
    if (!ctx) { sockClose(s); return nullptr; }
    tls::Conn* c = tls::connect(ctx, s, host, err);
    if (!c) { tls::freeCtx(ctx); sockClose(s); return nullptr; }
    return std::make_unique<OsslStream>(s, ctx, c);
#elif defined(DECT2_TLS_APPLE)
    SSLContextRef c = SSLCreateContext(nullptr, kSSLClientSide, kSSLStreamType);
    if (!c) { err = "the system's TLS did not start"; sockClose(s); return nullptr; }
    auto st = std::make_unique<AppleStream>(s, c);   // owns the socket and the context from here
    SSLSetIOFuncs(c, stRead, stWrite);
    SSLSetConnection(c, (SSLConnectionRef)(intptr_t)s);
    SSLSetPeerDomainName(c, host.c_str(), host.size());
    SSLSetProtocolVersionMin(c, kTLSProtocol12);
    OSStatus r;
    do { r = SSLHandshake(c); } while (r == errSSLWouldBlock);
    if (r != noErr) {
        char b[120]; snprintf(b, sizeof b, "the TLS handshake with %s failed (error %d: the server's certificate may not be trusted)", host.c_str(), (int)r);
        err = b;
        return nullptr;
    }
    return st;
#elif defined(DECT2_TLS_SCHANNEL)
    auto st = std::make_unique<SchStream>(s);
    if (!st->handshake(host, err)) return nullptr;
    return st;
#else
    sockClose(s);
    err = "this build has no TLS";
    return nullptr;
#endif
}

} // namespace dect2
