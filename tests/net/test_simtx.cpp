// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// SimTX protocol v25 (dect2/net/simtx.h): the wiki's example bytes, the frame splitter, the IQ conversion, and a fake game server on this
// computer (no TLS: the loopback development path) for the receiver source and the station-list poller.
#include "../../core/src/net/tcp_client.h"
#include "../../core/src/source/native_common.h"
#include "dect2/engine/engine.h"
#include "dect2/net/simtx.h"
#include "dect2/net/simtx_stations.h"
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

using namespace dect2;

static int fails = 0;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

static std::string hex(const std::string& s) {
    std::string o;
    char b[4];
    for (unsigned char c : s) { snprintf(b, sizeof b, "%02X", c); o += b; }
    return o;
}
static std::string unhex(const char* h) {
    std::string o;
    for (const char* p = h; *p;) {
        if (*p == ' ') { p++; continue; }
        unsigned v = 0;
        sscanf(p, "%2x", &v);
        o += (char)v; p += 2;
    }
    return o;
}

// a protobuf writer for the server's side
struct PW {
    std::string b;
    void varint(uint64_t v) { while (v >= 0x80) { b += (char)(uint8_t)(v | 0x80); v >>= 7; } b += (char)(uint8_t)v; }
    PW& u(int f, uint64_t v) { varint((uint64_t)f << 3); varint(v); return *this; }
    PW& str(int f, const std::string& s) { varint((uint64_t)f << 3 | 2); varint(s.size()); b += s; return *this; }
    PW& msg(int f, const PW& m) { return str(f, m.b); }
    PW& dbl(int f, double d) { varint((uint64_t)f << 3 | 1); uint64_t x; memcpy(&x, &d, 8); for (int i = 0; i < 8; i++) b += (char)(uint8_t)(x >> (8 * i)); return *this; }
    PW& flt(int f, float d) { varint((uint64_t)f << 3 | 5); uint32_t x; memcpy(&x, &d, 4); for (int i = 0; i < 4; i++) b += (char)(uint8_t)(x >> (8 * i)); return *this; }
    PW& f64(int f, uint64_t x) { varint((uint64_t)f << 3 | 1); for (int i = 0; i < 8; i++) b += (char)(uint8_t)(x >> (8 * i)); return *this; }
};
static std::string serverFrame(int member, const PW& m) { PW f; f.msg(member, m); PW o; o.varint(f.b.size()); return o.b + f.b; }

static void exampleBytes() {
    CHECK(hex(simtx::preface()) == "53494D5400000019");
    // hello_anonymous_receiver from the wiki (no protocol_revision in that example)
    const std::string hello = simtx::helloFrame(simtx::RoleReceiver, "SimTX Golden", "25.0.0", {"pointing"}, 0);
    CHECK(hex(hello) == hex(unhex("24 0A 22 08 01 22 0C 53 69 6D 54 58 20 47 6F 6C 64 65 6E 2A 06 32 35 2E 30 2E 30 32 08 70 6F 69 6E 74 69 6E 67")));
    // ping and pong from the wiki
    CHECK(hex(simtx::pingFrame(99, 1793000000000LL)) == hex(unhex("0B 12 09 08 63 10 80 94 83 B9 97 34")));
    simtx::Framer fr;
    const std::string pong = unhex("12 12 10 08 63 10 80 94 83 B9 97 34 18 8C 94 83 B9 97 34");
    std::string body;
    for (char c : pong) { CHECK(fr.next(body) == 0); fr.feed(&c, 1); }   // byte by byte: whole only at the end
    CHECK(fr.next(body) == 1);
    simtx::ServerMsg m;
    CHECK(simtx::parseServerFrame(body, m));
    CHECK(m.kind == simtx::ServerMsg::Pong && m.nonce == 99);
    CHECK(fr.next(body) == 0);
    // an unknown member is skipped, a broken one refused, a giant length refused
    PW unk; unk.u(1, 5);
    CHECK(simtx::parseServerFrame(PW().msg(99, unk).b, m) && m.kind == simtx::ServerMsg::Other);
    CHECK(!simtx::parseServerFrame(unhex("0A 05 08"), m));
    simtx::Framer big;
    const std::string huge = unhex("FF FF FF FF 0F");
    big.feed(huge.data(), huge.size());
    CHECK(big.next(body) == -1);
    // IQ: big-endian int16, x = q * scale / 32767
    std::vector<std::complex<float>> iq;
    CHECK(simtx::iqToComplex(unhex("7F FF 80 01 40 00 C0 00"), 0.5f, simtx::Int16, iq) == 2);
    CHECK(std::fabs(iq[0].real() - 0.5f) < 1e-6f && std::fabs(iq[0].imag() + 0.5f) < 1e-6f);
    CHECK(std::fabs(iq[1].real() - 0.25f) < 1e-4f && std::fabs(iq[1].imag() + 0.25f) < 1e-4f);
    CHECK(simtx::iqToComplex(unhex("7F 81"), 1.f, simtx::Int8, iq) == 1 && std::fabs(iq[0].real() - 1.f) < 1e-6f && std::fabs(iq[0].imag() + 1.f) < 1e-6f);
    fprintf(stderr, "example bytes: ok\n");
}

// one TX and one RX session at a station, and an ad-hoc TX
static std::string stationListFrame(int64_t req) {
    PW gp; gp.dbl(1, 54.7).dbl(2, 25.3);
    PW core; core.u(3, 1).str(4, "Hill site").str(5, "LY1ABC").msg(8, gp);
    PW tx; tx.u(2, 1).str(4, "LY1ABC").dbl(5, 7074000).str(6, "FT8").flt(7, 50).flt(8, 2500);
    PW rx; rx.u(2, 2).str(4, "LY1ABC").dbl(5, 7100000);
    PW st; st.msg(1, core).msg(2, tx).msg(2, rx);
    PW ah; ah.u(2, 1).str(4, "N0CALL").dbl(5, 3573000).str(6, "USB");
    PW st2; st2.msg(1, PW().u(3, 2)).msg(2, ah);
    PW sl; sl.u(1, (uint64_t)req).u(2, 1793000000000ULL).msg(3, st).msg(3, st2);
    return serverFrame(30, sl);
}

// A fake game server: hands each connection to a handler
struct FakeSimTx {
    sock_t ls = kBadSock;
    int port = 0;
    std::thread th;
    std::atomic<bool> run{true};
    std::function<void(sock_t)> handler;
    bool start() {
        netInit();
        ls = socket(AF_INET, SOCK_STREAM, 0);
        if (ls == kBadSock) return false;
        int one = 1;
        setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, (const char*)&one, sizeof one);
        sockaddr_in a{};
        a.sin_family = AF_INET;
        a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        if (bind(ls, (sockaddr*)&a, sizeof a) != 0 || listen(ls, 4) != 0) return false;
        socklen_t len = sizeof a;
        getsockname(ls, (sockaddr*)&a, &len);
        port = ntohs(a.sin_port);
        th = std::thread([this] {
            while (run) {
                fd_set rd; FD_ZERO(&rd); FD_SET(ls, &rd);
                timeval tv{0, 100000};
                if (select((int)ls + 1, &rd, nullptr, nullptr, &tv) <= 0) continue;
                sock_t c = accept(ls, nullptr, nullptr);
                if (c == kBadSock) continue;
                sockRecvTimeout(c, 200);
                handler(c);
                sockClose(c);
            }
        });
        return true;
    }
    void stop() { run = false; if (th.joinable()) th.join(); sockClose(ls); }
};

// reads the next client frame within the deadline (false: closed or time out)
static bool clientFrame(sock_t c, simtx::Framer& fr, std::string& body, const std::atomic<bool>& run, int ms = 5000) {
    char b[4096];
    for (int waited = 0; run && waited < ms;) {
        if (fr.next(body) == 1) return true;
        const long long k = sockRecv(c, b, sizeof b);
        if (k == 0) return false;
        if (k < 0) { waited += 200; continue; }
        fr.feed(b, (size_t)k);
    }
    return false;
}

static void receiverSession() {
    FakeSimTx srv;
    std::mutex mu;
    std::string gotPreface, gotHello, gotStart, gotRetune;
    srv.handler = [&](sock_t c) {
        char pre[8];
        if (!sockRecvAll(c, pre, 8)) return;
        simtx::Framer fr;
        std::string body;
        if (!clientFrame(c, fr, body, srv.run)) return;
        { std::lock_guard<std::mutex> lk(mu); gotPreface.assign(pre, 8); gotHello = body; }
        if (!clientFrame(c, fr, body, srv.run)) return;
        { std::lock_guard<std::mutex> lk(mu); gotStart = body; }
        std::string out = serverFrame(1, PW().u(1, 1)) + serverFrame(10, PW().u(1, 1).dbl(6, 7.1e6)) + serverFrame(11, PW().u(1, 48000).dbl(2, 7.1e6).u(3, 1920));
        sockSendAll(c, out.data(), out.size());
        std::string iq;
        for (int i = 0; i < 1920; i++) iq += unhex("40 00 C0 00");   // 0.25, -0.25 at scale 0.5
        uint64_t seq = 0;
        while (srv.run) {
            const std::string blk = serverFrame(12, PW().flt(1, 0.5f).str(2, iq).f64(5, ++seq));
            if (!sockSendAll(c, blk.data(), blk.size())) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(40));
            char b[512];
            const long long k = sockRecv(c, b, sizeof b);   // the retune, when it comes (the 200 ms receive timeout paces the loop otherwise)
            if (k == 0) break;
            if (k > 0) {
                fr.feed(b, (size_t)k);
                while (fr.next(body) == 1) { std::lock_guard<std::mutex> lk(mu); gotRetune = body; }
            }
        }
    };
    CHECK(srv.start());
    DeviceInfo d = native::simtxDevice("127.0.0.1", srv.port);
    CHECK(d.board == "simtx" && d.nativeArgs == "127.0.0.1:" + std::to_string(srv.port));
    auto src = makeSource(d);
    CHECK(src != nullptr);
    if (!src) { srv.stop(); return; }
    IqRing ring(1u << 20);
    TuneSettings s;
    s.sampleRate = 48000;
    s.centerHz = 7.1e6;
    s.radio["plain"] = "1";
    s.radio["call"] = "LY0TEST";
    s.radio["lat"] = "54.7";
    s.radio["lon"] = "25.3";
    std::string err;
    CHECK(src->start(s, ring, err));
    if (!err.empty()) fprintf(stderr, "start: %s\n", err.c_str());
    CHECK(std::fabs(src->sampleRate() - 48000) < 1);
    {
        std::lock_guard<std::mutex> lk(mu);
        CHECK(hex(gotPreface) == "53494D5400000019");
        simtx::Framer f2;
        const std::string want = simtx::helloFrame(simtx::RoleReceiver, "OnAir SDR", ONAIR_VERSION);
        f2.feed(want.data(), want.size());
        std::string wb;
        CHECK(f2.next(wb) == 1 && wb == gotHello);
        simtx::ReceiverStart rs;
        rs.callsign = "LY0TEST"; rs.latDeg = 54.7; rs.lonDeg = 25.3; rs.centerHz = 7.1e6; rs.sampleRate = 48000; rs.bandwidthHz = 48000;
        const std::string ws = simtx::receiverStartFrame(rs);
        simtx::Framer f3;
        f3.feed(ws.data(), ws.size());
        CHECK(f3.next(wb) == 1 && wb == gotStart);
    }
    std::vector<cf32> buf(4000);
    size_t got = 0;
    for (int i = 0; i < 300 && got < buf.size(); i++) { got += ring.read(buf.data() + got, buf.size() - got); std::this_thread::sleep_for(std::chrono::milliseconds(10)); }
    CHECK(got == buf.size());
    bool vals = got > 0;
    for (size_t i = 0; i < got; i++) if (std::fabs(buf[i].real() - 0.25f) > 1e-3f || std::fabs(buf[i].imag() + 0.25f) > 1e-3f) vals = false;
    CHECK(vals);
    s.centerHz = 7.2e6;
    CHECK(src->retune(s, err));
    bool retuned = false;
    for (int i = 0; i < 300 && !retuned; i++) {
        { std::lock_guard<std::mutex> lk(mu); retuned = !gotRetune.empty(); }
        if (!retuned) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    CHECK(retuned);
    {
        std::lock_guard<std::mutex> lk(mu);
        const std::string wr = simtx::retuneFrame(7.2e6, 1);
        simtx::Framer f4;
        f4.feed(wr.data(), wr.size());
        std::string wb;
        CHECK(f4.next(wb) == 1 && wb == gotRetune);
    }
    src->stop();
    srv.stop();
    fprintf(stderr, "receiver session: %zu samples, retune %s\n", got, retuned ? "sent" : "missing");
}

static void refusedSession() {
    FakeSimTx srv;
    srv.handler = [&](sock_t c) {
        char pre[8];
        if (!sockRecvAll(c, pre, 8)) return;
        simtx::Framer fr;
        std::string body;
        if (!clientFrame(c, fr, body, srv.run)) return;
        const std::string out = serverFrame(1, PW().u(1, 6).str(2, "receivers are closed"));
        sockSendAll(c, out.data(), out.size());
    };
    CHECK(srv.start());
    auto src = makeSource(native::simtxDevice("127.0.0.1", srv.port));
    IqRing ring(1u << 16);
    TuneSettings s;
    s.sampleRate = 48000; s.centerHz = 7.1e6; s.radio["plain"] = "1";
    std::string err;
    CHECK(!src->start(s, ring, err));
    CHECK(err.find("not allowed") != std::string::npos && err.find("receivers are closed") != std::string::npos);
    fprintf(stderr, "refused: %s\n", err.c_str());
    src->stop();
    srv.stop();
    // no TLS to another computer
    auto far = makeSource(native::simtxDevice("192.0.2.1", 5556));
    s.radio["plain"] = "1";
    err.clear();
    CHECK(!far->start(s, ring, err));
    CHECK(err.find("only allowed") != std::string::npos);
    far->stop();
}

static void stationList() {
    FakeSimTx srv;
    std::atomic<int> role{0}, lists{0};
    srv.handler = [&](sock_t c) {
        char pre[8];
        if (!sockRecvAll(c, pre, 8)) return;
        simtx::Framer fr;
        std::string body;
        if (!clientFrame(c, fr, body, srv.run)) return;
        role = body.size() > 3 ? (unsigned char)body[3] : -1;   // 0A len 08 <role>
        const std::string ok = serverFrame(1, PW().u(1, 1));
        sockSendAll(c, ok.data(), ok.size());
        while (srv.run && clientFrame(c, fr, body, srv.run, 20000)) {
            if (body.size() < 2 || (unsigned char)body[0] != 0xF2 || (unsigned char)body[1] != 0x01) continue;   // list_stations = 30
            int64_t req = 0;
            const unsigned char* p = (const unsigned char*)body.data() + 3;   // F2 01 <len> 08 <request_id varint> ...
            if (*p == 0x08) { p++; for (int sh = 0; sh < 63; sh += 7) { req |= (int64_t)(*p & 0x7f) << sh; if (!(*p++ & 0x80)) break; } }
            lists++;
            const std::string out = stationListFrame(req);
            sockSendAll(c, out.data(), out.size());
        }
    };
    CHECK(srv.start());
    simtx::StationPoller poll;
    poll.start("127.0.0.1", srv.port, 3, true);
    for (int i = 0; i < 300 && poll.updatedMs() == 0; i++) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    const auto marks = poll.marks();
    CHECK(role == simtx::RoleControl);
    CHECK(marks.size() == 2);
    if (marks.size() == 2) {
        CHECK(marks[0].callsign == "N0CALL" && std::fabs(marks[0].frequencyHz - 3573000) < 1 && marks[0].modulation == "USB" && !marks[0].hasPos);
        CHECK(marks[1].callsign == "LY1ABC" && std::fabs(marks[1].frequencyHz - 7074000) < 1 && marks[1].modulation == "FT8" && marks[1].station == "Hill site");
        CHECK(std::fabs(marks[1].powerW - 50) < 1e-3f && std::fabs(marks[1].bandwidthHz - 2500) < 1e-3f && marks[1].hasPos && std::fabs(marks[1].latDeg - 54.7) < 1e-9);
    }
    CHECK(poll.status().find("2 transmitters") != std::string::npos);
    fprintf(stderr, "station list: %zu marks, %s\n", marks.size(), poll.status().c_str());
    poll.stop();
    srv.stop();
}

int main() {
    exampleBytes();
    receiverSession();
    refusedSession();
    stationList();
    if (fails) { fprintf(stderr, "%d checks failed\n", fails); return 1; }
    fprintf(stderr, "simtx: all checks passed\n");
    return 0;
}
