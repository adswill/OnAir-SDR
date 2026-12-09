// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The network output of the transmitter (tx_netsink.h) into the receiver's source "OnAir TX": over UDP and over TCP on localhost, the sink writes a
// known signal and the IQ stream source (source_iqstream.cpp) gives it back intact, with the sample rate and the centre frequency of the sender in
// its state. Also: the packet header, the two sources in the radio list with their default address, a mono / stereo sound-card sink that refuses
// nothing it should take (opened only where a device exists), and the sink's refusals (bad port, a name that is not found).
#include "../../core/src/net/netcompat.h"
#include "../../core/src/source/native_common.h"
#include "dect2/net/netradio.h"
#include "dect2/tx/tx.h"
#include "dect2/tx/tx_iqstream.h"
#include "dect2/tx/tx_netsink.h"
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#ifndef _WIN32
#include <csignal>
#endif
#include <mutex>
#include <string>
#include <thread>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

namespace {
constexpr double kRate = 250000, kCentre = 522e6;
constexpr size_t kPeriod = 8;   // the test signal repeats every 8 samples (it divides a packet), so any start finds its phase

cf32 pat(size_t i) { return cf32(0.1f * (float)(i % kPeriod) - 0.35f, 0.3f - 0.07f * (float)(i % kPeriod)); }

template <class F> bool eventually(F f, int ms = 6000) {
    for (int i = 0; i < ms / 10; i++) { if (f()) return true; std::this_thread::sleep_for(std::chrono::milliseconds(10)); }
    return f();
}

// reads n samples that arrive from now on
bool fresh(IqRing& ring, std::vector<cf32>& buf, size_t n) {
    buf.resize(1 << 16);
    while (ring.read(buf.data(), buf.size())) {}
    buf.resize(n);
    size_t got = 0;
    for (int i = 0; i < 800 && got < n; i++) { got += ring.read(buf.data() + got, n - got); if (got < n) std::this_thread::sleep_for(std::chrono::milliseconds(5)); }
    return got == n;
}

// the samples are the pattern, from whatever phase the first one has
bool isPattern(const std::vector<cf32>& b) {
    if (b.size() < 64) return false;
    size_t ph = kPeriod;
    for (size_t p = 0; p < kPeriod; p++) if (std::fabs(b[0].real() - pat(p).real()) < 1e-6f && std::fabs(b[0].imag() - pat(p).imag()) < 1e-6f) ph = p;
    if (ph == kPeriod) return false;
    for (size_t i = 0; i < b.size(); i++) if (std::fabs(b[i].real() - pat(ph + i).real()) > 1e-6f || std::fabs(b[i].imag() - pat(ph + i).imag()) > 1e-6f) return false;
    return true;
}

void roundTrip(bool udp, int port) {
    const std::string addr = std::string(udp ? "udp:" : "") + "127.0.0.1:" + std::to_string(port);
    TxNetConfig nc;
    nc.udp = udp; nc.host = "127.0.0.1"; nc.port = port; nc.modeId = "test";
    nc.counters = std::make_shared<TxSinkCounters>();
    auto sink = makeNetTxSink(nc);
    TxTune t;
    t.centerHz = kCentre; t.sampleRate = kRate;
    std::string err;
    CHECK(sink->open(t, err), "%s open: %s", udp ? "UDP" : "TCP", err.c_str());
    CHECK(sink->sampleRate() == kRate && sink->realtime(), "sink rate / realtime");
    std::atomic<bool> run{true};
    std::thread tx([&] {
        std::vector<cf32> blk(2000);
        size_t at = 0;
        std::string e;
        while (run) {
            for (size_t i = 0; i < blk.size(); i++) blk[i] = pat(at + i);
            at += blk.size();
            if (!sink->write(blk.data(), blk.size(), e)) break;
        }
    });
    DeviceInfo d = native::iqStreamDevice("127.0.0.1", port, udp, "");
    CHECK(d.nativeArgs == addr, "device args %s", d.nativeArgs.c_str());
    {
        auto src = makeNativeSource(d);
        IqRing ring(1u << 20);
        TuneSettings ts;
        ts.sampleRate = 0; ts.gainDb = 0;
        std::string e;
        const bool started = src->start(ts, ring, e);
        CHECK(started, "%s source start: %s", udp ? "UDP" : "TCP", e.c_str());
        if (started) {
            CHECK(std::fabs(src->sampleRate() - kRate) < 0.5, "source rate %.1f", src->sampleRate());
            std::vector<cf32> buf;
            CHECK(fresh(ring, buf, 4000) && isPattern(buf), "%s samples intact", udp ? "UDP" : "TCP");
            IqStreamState st;
            CHECK(iqStreamState(addr, st) && st.running && st.header, "state");
            CHECK(st.centreHz == kCentre && st.rateHz == kRate && st.bits == 32 && st.lostSamples == 0, "centre %.0f rate %.0f bits %d lost %llu", st.centreHz, st.rateHz, st.bits, (unsigned long long)st.lostSamples);
            if (!udp) CHECK(nc.counters->clients.load() == 1, "one TCP receiver is counted");
        }
        src->stop();
    }
    run = false;
    tx.join();
    CHECK(nc.counters->samples.load() > 4000, "the sink counted what it sent");
    sink->close();
}

// Stands in for SimTX's "GNU Radio IQ" source: it listens, takes one connection and keeps the bytes
struct Listener {
    sock_t ls = kBadSock;
    std::atomic<sock_t> peer{kBadSock};
    int port = 0;
    std::atomic<bool> run{true};
    std::mutex mu;
    std::vector<uint8_t> got;
    std::atomic<bool> eof{false};
    std::thread th;
    Listener() {
        netInit();
        ls = socket(AF_INET, SOCK_STREAM, 0);
        sockaddr_in a{};
        a.sin_family = AF_INET;
        inet_pton(AF_INET, "127.0.0.1", &a.sin_addr);
        socklen_t l = sizeof a;
        if (bind(ls, (sockaddr*)&a, sizeof a) == 0 && listen(ls, 1) == 0 && getsockname(ls, (sockaddr*)&a, &l) == 0) port = ntohs(a.sin_port);
        th = std::thread([this] {
            while (run) {
                if (peer == kBadSock) {
                    if (sockWait(ls, false, 20) > 0) peer = accept(ls, nullptr, nullptr);
                    continue;
                }
                if (sockWait(peer, false, 20) <= 0) continue;
                uint8_t b[65536];
                const long long r = sockRecv(peer, b, sizeof b);
                if (r <= 0) { eof = true; break; }
                std::lock_guard<std::mutex> lk(mu);
                if (got.size() < (4u << 20)) got.insert(got.end(), b, b + r);
            }
        });
    }
    std::vector<cf32> samples() {
        std::lock_guard<std::mutex> lk(mu);
        std::vector<cf32> v(got.size() / sizeof(cf32));
        if (!v.empty()) std::memcpy(v.data(), got.data(), v.size() * sizeof(cf32));
        return v;
    }
    void hangUp() {
        run = false;
        if (th.joinable()) th.join();
        if (peer != kBadSock) { sockClose(peer); peer = kBadSock; }
        if (ls != kBadSock) { sockClose(ls); ls = kBadSock; }
    }
    ~Listener() { hangUp(); }
};

void listenerRaw() {
    Listener srv;
    CHECK(srv.port > 0, "the stand-in listens");
    TxNetConfig nc;
    nc.toListener = true; nc.port = srv.port; nc.modeId = "test";
    nc.counters = std::make_shared<TxSinkCounters>();
    auto sink = makeNetTxSink(nc);
    TxTune t; t.centerHz = kCentre; t.sampleRate = kRate;
    std::string err;
    CHECK(sink->open(t, err), "connect to the listener: %s", err.c_str());
    std::vector<cf32> blk(2000);
    for (size_t i = 0; i < blk.size(); i++) blk[i] = pat(i);
    for (int k = 0; k < 5; k++) CHECK(sink->write(blk.data(), blk.size(), err), "write: %s", err.c_str());
    CHECK(eventually([&] { return srv.samples().size() >= 10000; }), "the samples arrive");
    const auto v = srv.samples();
    CHECK(v.size() == 10000 && isPattern(v) && v[0] == pat(0), "bare float32 IQ from the first byte, no header (%zu samples)", v.size());
    CHECK(nc.counters->clients.load() == 1 && nc.counters->samples.load() == 10000, "counters");
    // SimTX goes away: the session is told, it does not send into nothing
    srv.hangUp();
    bool failed = false;
    for (int k = 0; k < 200 && !failed; k++) failed = !sink->write(blk.data(), blk.size(), err);
    CHECK(failed && err.find("closed the connection") != std::string::npos, "a closed connection fails the write: %s", err.c_str());
    CHECK(err.find("Bandwidth is " + std::to_string((int)kRate)) != std::string::npos, "the message names the rate SimTX has to be set to: %s", err.c_str());
    sink->close();
}

// A mode whose generator sits below the middle of the IQ (AM stereo: 250 kHz) must arrive centred: SimTX puts the middle on its carrier
void listenerCentred() {
    const TxModeSpec* m = txModeById("cquam");
    CHECK(m && txModeTuneOffsetHz(*m) != 0, "AM stereo still has a tuning offset");
    if (!m) return;
    Listener srv;
    TxNetConfig nc;
    nc.toListener = true; nc.port = srv.port; nc.modeId = m->id;
    TxRequest q;
    q.modeId = m->id;
    q.tune.centerHz = 999e3;
    q.tune.sampleRate = 48000;
    TxSession s;
    std::string err;
    CHECK(s.start(makeNetTxSink(nc), q, {}, err), "start: %s", err.c_str());
    CHECK(eventually([&] { return srv.samples().size() >= 24000; }), "half a second arrives");
    s.stop();
    const auto v = srv.samples();
    if (v.size() < 24000) return;
    std::complex<double> mean = 0;
    double power = 0;
    for (size_t i = 4800; i < 24000; i++) { mean += std::complex<double>(v[i]); power += std::norm(v[i]); }
    mean /= 19200.0;
    power /= 19200.0;
    CHECK(power > 0 && std::norm(mean) > 0.3 * power, "the AM carrier sits at 0 Hz: carrier power %.4f of %.4f", std::norm(mean), power);
}
// SimTX runs at what its Bandwidth field says, which can be far below what a generator works at (2700 Hz). The signal is resampled down, still centred,
// and arrives at that pace from the start, not after seconds of buffering
void listenerSlow() {
    const TxModeSpec* m = txModeById("cquam");
    if (!m) return;
    Listener srv;
    TxNetConfig nc;
    nc.toListener = true; nc.port = srv.port; nc.modeId = m->id;
    TxRequest q;
    q.modeId = m->id;
    q.tune.centerHz = 999e3;
    q.tune.sampleRate = 2700;
    TxSession s;
    std::string err;
    CHECK(s.start(makeNetTxSink(nc), q, {}, err), "start at 2700 Hz: %s", err.c_str());
    const auto t0 = std::chrono::steady_clock::now();
    CHECK(eventually([&] { return srv.samples().size() >= 5400; }), "two seconds of signal arrive");
    const double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    CHECK(took > 1.2 && took < 4.0, "sent at 2700 samples a second: 5400 samples took %.2f s", took);
    const auto t1 = std::chrono::steady_clock::now();
    s.stop();
    CHECK(std::chrono::duration<double>(std::chrono::steady_clock::now() - t1).count() < 1.5, "Stop is quick at a low rate");
    const auto v = srv.samples();
    if (v.size() < 5400) return;
    std::complex<double> mean = 0;
    double power = 0;
    for (size_t i = 1350; i < 5400; i++) { mean += std::complex<double>(v[i]); power += std::norm(v[i]); }
    mean /= 4050.0;
    power /= 4050.0;
    CHECK(power > 0.001 && std::norm(mean) > 0.3 * power, "the AM carrier survives the resampling and sits at 0 Hz: %.4f of %.4f", std::norm(mean), power);
}

// A mode wider than the typed rate is sent anyway (no limit on the rate), with a warning in the log; a network receiver of OnAir keeps the minimum
void anyRateOnlyForSimtx() {
    const TxModeSpec* m = txModeById("meteor");
    CHECK(m != nullptr, "Meteor-M LRPT");
    if (!m) return;
    Listener srv;
    TxNetConfig nc;
    nc.toListener = true; nc.port = srv.port; nc.modeId = m->id;
    TxRequest q;
    q.modeId = m->id;
    q.tune.sampleRate = 2700;
    TxSession s;
    std::string err;
    CHECK(s.start(makeNetTxSink(nc), q, {}, err), "a wide mode at 2700 Hz still starts: %s", err.c_str());
    bool warned = false;
    for (const auto& l : s.log()) warned = warned || l.find("may not decode") != std::string::npos;
    CHECK(warned, "and the log says it may not decode");
    CHECK(eventually([&] { return srv.samples().size() >= 270; }), "samples arrive");
    s.stop();
    TxNetConfig udp;
    udp.udp = true; udp.port = 17361;
    CHECK(!s.start(makeNetTxSink(udp), q, {}, err) && err.find("needs at least") != std::string::npos, "UDP keeps the mode's minimum: %s", err.c_str());
}

// Stop, then another mode on the same listening program: the first stream ends cleanly and in silence, and the listener hears only the second afterwards
void switchModes() {
    int tried = 0, switched = 0;
    for (const TxModeSpec& m : txModes()) {
        if (!m.id) continue;
        TxRequest q;
        q.modeId = m.id;
        q.tune.centerHz = 999e3;
        q.tune.sampleRate = 48000;
        Listener a, b;
        TxNetConfig na, nb;
        na.toListener = true; na.port = a.port; na.modeId = "cquam";
        nb.toListener = true; nb.port = b.port; nb.modeId = m.id;
        TxRequest qa;
        qa.modeId = "cquam"; qa.tune.centerHz = 999e3; qa.tune.sampleRate = 48000;
        TxSession s;
        std::string err;
        if (!s.start(makeNetTxSink(na), qa, {}, err)) { CHECK(false, "start the first mode: %s", err.c_str()); return; }
        CHECK(eventually([&] { return a.samples().size() >= 2000; }), "[%s] the first signal arrives", m.id);
        const auto t0 = std::chrono::steady_clock::now();
        s.stop();
        CHECK(std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() < 1.5, "[%s] Stop is prompt", m.id);
        CHECK(eventually([&] { return a.eof.load(); }), "[%s] the first stream ends (the connection is closed)", m.id);
        const auto va = a.samples();
        double tail = 0;
        for (size_t i = va.size() > 2000 ? va.size() - 2000 : 0; i < va.size(); i++) tail += std::norm(va[i]);
        CHECK(va.size() > 2000 && tail == 0, "[%s] the first stream ends in silence (tail power %g)", m.id, tail);
        tried++;
        const auto tb = std::chrono::steady_clock::now();
        if (!s.start(makeNetTxSink(nb), q, {}, err)) continue;   // a mode that needs a file or a sound input is not startable here
        const bool got = eventually([&] { return b.samples().size() >= 480; });
        std::this_thread::sleep_for(std::chrono::milliseconds(500));   // the listener must not be handed more than real time plus a short lead
        const double el = std::chrono::duration<double>(std::chrono::steady_clock::now() - tb).count();
        const double lead = (double)b.samples().size() / 48000.0 - el;
        CHECK(lead < 0.5, "[%s] the stream is paced to real time: %.2f s ahead after %.2f s", m.id, lead, el);
        s.stop();
        if (!got) continue;
        switched++;
        CHECK(a.samples().size() == va.size(), "[%s] nothing of the first session arrives after Stop", m.id);
        const auto vb = b.samples();
        double pw = 0;
        for (const auto& x : vb) pw += std::norm(x);
        CHECK(vb.size() >= 480 && pw >= 0, "[%s] the second stream arrives on its own connection", m.id);
        CHECK(b.eof.load() || eventually([&] { return b.eof.load(); }), "[%s] and ends on Stop", m.id);
    }
    CHECK(tried > 10 && switched > 5, "the mode table was exercised (%d, %d)", tried, switched);
}
} // namespace

int main() {
#ifndef _WIN32
    signal(SIGPIPE, SIG_IGN);
#endif
    // the packet header: size, sequence, rate, bandwidth, the 48-bit centre frequency, the time, 32 bits per I and Q
    {
        std::vector<uint8_t> p;
        const cf32 x[3] = {{0.5f, -0.5f}, {1.f, 0.f}, {0.f, 1.f}};
        txIqPacket(x, 3, 41, 48000, 10368e6, p);
        native::IqStreamHeader h;
        CHECK(p.size() == 36 + 24 && native::iqStreamDecodeHeader(p.data(), h), "header decodes");
        CHECK(h.size == 60 && h.seq == 41 && h.rateHz == 48000 && h.centreHz == 10368e6 && h.bits == 32 && h.samples == 3, "header fields");
        float f[2];
        std::memcpy(f, p.data() + 36, 8);
        CHECK(f[0] == 0.5f && f[1] == -0.5f, "payload");
    }
    // the sources of the radio list: UDP and TCP on the default port, on this computer, no typing
    {
        const auto v = onAirTxDevices();
        CHECK(v.size() == 2 && v[0].name == "OnAir SDR TX (UDP)" && v[1].name == "OnAir SDR TX (TCP)", "two OnAir TX sources");
        CHECK(v.size() == 2 && v[0].nativeArgs == "udp:127.0.0.1:" + std::to_string(kTxNetPort) && v[1].nativeArgs == "127.0.0.1:" + std::to_string(kTxNetPort), "default address");
        CHECK(v.size() == 2 && v[0].board == "iqstream" && v[0].tunesAtDial() && v[1].tunesAtDial(), "tunes at the sender's dial");
    }
    native::iqStreamSetFirstPacketMsForTest(3000);
    roundTrip(true, 17355);
    roundTrip(false, 17357);
    listenerRaw();
    listenerCentred();
    listenerSlow();
    switchModes();
    anyRateOnlyForSimtx();
    CHECK(txListenerRate(0, 0) == 48000 && txListenerRate(0, 100000) == 192000 && txListenerRate(96000, 100000) == 96000, "listener rates");
    {   // nothing listens: the message says what to do in SimTX
        int port = 0;
        { Listener gone; port = gone.port; }
        TxNetConfig nc;
        nc.toListener = true; nc.port = port;
        auto s = makeNetTxSink(nc);
        TxTune t; t.sampleRate = kRate;
        std::string err;
        CHECK(!s->open(t, err) && err.find("SimTX") != std::string::npos, "no listener: %s", err.c_str());
    }
    // refusals
    {
        TxNetConfig nc;
        nc.port = 0;
        auto s = makeNetTxSink(nc);
        TxTune t; t.sampleRate = kRate;
        std::string err;
        CHECK(!s->open(t, err) && !err.empty(), "port 0 refused");
        nc.port = 17359; nc.host = "no.such.host.invalid";
        auto s2 = makeNetTxSink(nc);
        err.clear();
        CHECK(!s2->open(t, err) && !err.empty(), "unknown host refused");
        nc.udp = false; nc.host = "not an address";
        auto s3 = makeNetTxSink(nc);
        err.clear();
        CHECK(!s3->open(t, err) && !err.empty(), "bad bind address refused");
    }
    return testSummary("tx_netsink");
}
