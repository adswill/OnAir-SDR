// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The receive side never makes the window wait for the network. A loopback rtl_tcp stand-in accepts the connection and then stalls (stage 1: no
// greeting; stage 2: greeting, then silence and no reads). The calls a window frame makes (link, connected, status, spectrum, config, the decoder's
// view) must stay under 16 ms while connectAsync, setFrequency (large moves: the decoder drops its lock), setGain and disconnectAsync are used; the
// failure of the connect and the finished connect show through link(). The stand-in listens on an ephemeral loopback port, never one of the
// ports the owner's own radio link uses (1234, 1240, 7355).
#include "../../core/src/net/tcp_client.h"
#include "auto_rx.h"
#include "dect2/kaal/kaal_rtl_input.h"
#include <atomic>
#include <chrono>
#include <cstdio>
#include <mutex>
#include <thread>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

namespace {

using Clock = std::chrono::steady_clock;
double msSince(Clock::time_point t) { return std::chrono::duration<double, std::milli>(Clock::now() - t).count(); }

// accepts every client; greets it when `greet`, then holds the connection open and says nothing more (and reads nothing) until closeClients()
struct StallServer {
    sock_t ls = kBadSock;
    int port = 0;
    bool greet = false;
    std::thread th;
    std::atomic<bool> run{true};
    std::mutex mu;
    std::vector<sock_t> held;
    std::atomic<int> accepted{0};
    unsigned char hdr[12] = {'R', 'T', 'L', '0', 0, 0, 0, 5, 0, 0, 0, 29};

    bool start() {
        netInit();
        for (int tries = 0; tries < 20; tries++) {
            ls = socket(AF_INET, SOCK_STREAM, 0);
            if (ls == kBadSock) return false;
            sockaddr_in a{};
            a.sin_family = AF_INET;
            a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
            a.sin_port = 0;
            if (bind(ls, (sockaddr*)&a, sizeof a) != 0 || listen(ls, 4) != 0) return false;
            socklen_t len = sizeof a;
            getsockname(ls, (sockaddr*)&a, &len);
            port = ntohs(a.sin_port);
            if (port != 1234 && port != 1240 && port != 7355) break;
            sockClose(ls);
            ls = kBadSock;
        }
        if (ls == kBadSock) return false;
        th = std::thread([this] {
            while (run) {
                fd_set rd; FD_ZERO(&rd); FD_SET(ls, &rd);
                timeval tv{0, 50000};
                if (select((int)ls + 1, &rd, nullptr, nullptr, &tv) <= 0) continue;
                sock_t c = accept(ls, nullptr, nullptr);
                if (c == kBadSock) continue;
                if (greet) sockSendAll(c, hdr, sizeof hdr);
                { std::lock_guard<std::mutex> lk(mu); held.push_back(c); }
                accepted++;
            }
        });
        return true;
    }
    void closeClients() {
        std::lock_guard<std::mutex> lk(mu);
        for (sock_t c : held) { sockShutdown(c); sockClose(c); }
        held.clear();
    }
    void stop() { run = false; if (th.joinable()) th.join(); closeClients(); if (ls != kBadSock) sockClose(ls); }
};

// what one window frame reads from the input
struct Frame {
    double worst = 0;
    int frames = 0;
    std::vector<float> spec;
    uint64_t seq = 0;
    void tick(KaalRtlInput& in, kaalapp::AutoReceiver* d) {
        const auto t0 = Clock::now();
        (void)in.link(); (void)in.connected(); (void)in.linkMessage();
        (void)in.status(); (void)in.spectrum(spec, seq); (void)in.config();
        if (d) (void)d->view();
        worst = std::max(worst, msSince(t0));
        frames++;
    }
};

KaalRtlConfig cfgFor(int port) {
    KaalRtlConfig c;
    c.host = "127.0.0.1"; c.port = port; c.freqHz = 144.8e6;
    return c;
}

}  // namespace

int main() {
    // stage 1: the server accepts and never greets. connectAsync() returns at once and the getters stay fast while the worker waits.
    {
        StallServer srv;
        CHECK(srv.start(), "stand-in server");
        KaalRtlInput in;
        auto d = std::make_unique<kaalapp::AutoReceiver>();
        kaalapp::AutoReceiver* dp = d.get();
        d->setAsync(true);
        in.setDecoder(std::move(d));
        Frame f;
        const auto t0 = Clock::now();
        in.connectAsync(cfgFor(srv.port));
        const double callMs = msSince(t0);
        CHECK(callMs < 16.0, "connectAsync returned after %.1f ms", callMs);
        CHECK(in.link() == KaalRtlInput::Link::Connecting, "link is Connecting while the server stays silent");
        while (msSince(t0) < 1500) {   // ~90 frames of a 60 Hz window
            f.tick(in, dp);
            CHECK(in.link() == KaalRtlInput::Link::Connecting, "still Connecting at %.0f ms", msSince(t0));
            std::this_thread::sleep_for(std::chrono::milliseconds(16));
        }
        CHECK(srv.accepted.load() >= 1, "the server was reached (accepted %d)", srv.accepted.load());
        CHECK(!in.connected(), "not connected while the greeting is missing");
        const auto c0 = Clock::now();
        in.connectAsync(cfgFor(srv.port));   // a second click while Connecting is ignored, and never waits
        CHECK(msSince(c0) < 16.0, "second connectAsync waited %.1f ms", msSince(c0));
        std::string e;
        const auto s0 = Clock::now();
        CHECK(!in.setFrequency(145e6, e), "setFrequency while not connected is refused");
        CHECK(msSince(s0) < 16.0, "setFrequency while Connecting waited %.1f ms", msSince(s0));
        printf("stage 1: connecting, %d frames, worst getters %.2f ms\n", f.frames, f.worst);
        CHECK(f.worst < 16.0, "UI getters took up to %.1f ms while Connecting", f.worst);
        srv.closeClients();   // the server drops the half-open connection: the worker reports it through link()
        const auto w0 = Clock::now();
        while (in.link() == KaalRtlInput::Link::Connecting && msSince(w0) < 40000) { f.tick(in, dp); std::this_thread::sleep_for(std::chrono::milliseconds(16)); }
        CHECK(in.link() == KaalRtlInput::Link::Failed, "link is Failed after the server dropped the connection (is %d)", (int)in.link());
        CHECK(!in.linkMessage().empty(), "Failed carries a message");
        CHECK(f.worst < 16.0, "UI getters took up to %.1f ms until Failed", f.worst);
        in.acknowledgeFailure();
        CHECK(in.link() == KaalRtlInput::Link::Idle, "acknowledged failure is Idle");
        srv.stop();
    }
    // stage 2: greeting, then silence. Connected shows through link(); retunes and disconnect never wait; the decoder is told on the worker
    {
        StallServer srv;
        srv.greet = true;
        CHECK(srv.start(), "stand-in server");
        KaalRtlInput in;
        auto d = std::make_unique<kaalapp::AutoReceiver>();
        kaalapp::AutoReceiver* dp = d.get();
        d->setAsync(true);
        in.setDecoder(std::move(d));
        Frame f;
        const auto t0 = Clock::now();
        in.connectAsync(cfgFor(srv.port));
        CHECK(msSince(t0) < 16.0, "connectAsync returned after %.1f ms", msSince(t0));
        while (in.link() == KaalRtlInput::Link::Connecting && msSince(t0) < 20000) { f.tick(in, dp); std::this_thread::sleep_for(std::chrono::milliseconds(16)); }
        CHECK(in.link() == KaalRtlInput::Link::Connected, "link is Connected (is %d, %s)", (int)in.link(), in.linkMessage().c_str());
        CHECK(in.connected(), "connected() agrees");
        std::string e;
        double worstCall = 0;
        for (int i = 0; i < 300; i++) {   // the user spins the frequency wheel and the gain slider while the server is silent
            const auto c0 = Clock::now();
            in.setFrequency(144.8e6 + (i % 2 ? 400e3 : -400e3) * (1 + i % 5), e);
            in.setGain(10 + i % 40, e);
            in.setPpm((double)(i % 7), e);
            worstCall = std::max(worstCall, msSince(c0));
            f.tick(in, dp);
            std::this_thread::sleep_for(std::chrono::milliseconds(8));
        }
        printf("stage 2: connected, silent server, %d frames, worst getters %.2f ms, worst tuning call %.2f ms\n", f.frames, f.worst, worstCall);
        CHECK(worstCall < 16.0, "a tuning call took %.1f ms", worstCall);
        CHECK(f.worst < 16.0, "UI getters took up to %.1f ms while connected to a silent server", f.worst);
        const auto x0 = Clock::now();
        in.disconnectAsync();
        CHECK(msSince(x0) < 16.0, "disconnectAsync waited %.1f ms", msSince(x0));
        CHECK(!in.connected(), "connected() is false at once");
        CHECK(in.link() == KaalRtlInput::Link::Disconnecting || in.link() == KaalRtlInput::Link::Idle, "link is Disconnecting or Idle");
        const auto w0 = Clock::now();
        while (in.link() != KaalRtlInput::Link::Idle && msSince(w0) < 20000) { f.tick(in, dp); std::this_thread::sleep_for(std::chrono::milliseconds(8)); }
        CHECK(in.link() == KaalRtlInput::Link::Idle, "link is Idle after the worker closed the socket");
        CHECK(f.worst < 16.0, "UI getters took up to %.1f ms until Idle", f.worst);
        in.connectAsync(cfgFor(srv.port));   // a new connect after a disconnect works
        const auto r0 = Clock::now();
        while (in.link() == KaalRtlInput::Link::Connecting && msSince(r0) < 20000) std::this_thread::sleep_for(std::chrono::milliseconds(16));
        CHECK(in.link() == KaalRtlInput::Link::Connected, "second connect: Connected");
        in.disconnectAsync();
        srv.stop();
    }
    // stage 3: quitting while Connecting to a server that accepted and stays silent takes about a second, not the 10 to 40 s of the greeting wait
    // and its retries; a click on Disconnect during the same wait ends it as Idle (no failure shown)
    {
        StallServer srv;
        CHECK(srv.start(), "stand-in server");
        {
            auto in = std::make_unique<KaalRtlInput>();
            in->connectAsync(cfgFor(srv.port));
            const auto w0 = Clock::now();
            while (srv.accepted.load() < 1 && msSince(w0) < 3000) std::this_thread::sleep_for(std::chrono::milliseconds(10));
            CHECK(srv.accepted.load() >= 1, "the stand-in was reached");
            CHECK(in->link() == KaalRtlInput::Link::Connecting, "Connecting while the greeting is missing");
            const auto d0 = Clock::now();
            in.reset();   // the exit path
            const double ms = msSince(d0);
            printf("stage 3: destructor of a Connecting input took %.0f ms\n", ms);
            CHECK(ms < 1000.0, "the destructor of a Connecting input took %.0f ms", ms);
        }
        {
            KaalRtlInput in;
            in.connectAsync(cfgFor(srv.port));
            std::this_thread::sleep_for(std::chrono::milliseconds(300));
            const auto c0 = Clock::now();
            in.disconnectAsync();
            CHECK(msSince(c0) < 16.0, "disconnectAsync while Connecting waited %.1f ms", msSince(c0));
            const auto w0 = Clock::now();
            while (in.link() == KaalRtlInput::Link::Connecting && msSince(w0) < 3000) std::this_thread::sleep_for(std::chrono::milliseconds(10));
            CHECK(in.link() == KaalRtlInput::Link::Idle, "a cancelled connect ends Idle (is %d)", (int)in.link());
            CHECK(msSince(w0) < 1000.0, "the cancel took %.0f ms", msSince(w0));
        }
        srv.stop();
    }
    return testSummary("kaalapp_rxfreeze");
}
