// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// "IF output of another receiver" (if_receiver.h, the "ifrx" preset of converter.h): the mapping between the dial, the receiver and the IF, and
// the link that tunes the receiver, against a fake SCPI receiver on localhost and a fake Hamlib rig. No real receiver is opened.
#include "../../core/src/net/tcp_client.h"
#include "dect2/source/converter.h"
#include "dect2/source/if_receiver.h"
#include "dect2/source/radio_settings.h"
#include "dect2/source/rig_control.h"
#include "dect2/source/source.h"
#include "dect2/sweep/sweep.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

using namespace dect2;
using Clock = std::chrono::steady_clock;
static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)
static bool nearBy(double a, double b, double tol = 1e-3) { return std::fabs(a - b) <= tol; }
static void nap(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
static bool until(const std::function<bool()>& f, int ms = 5000) {
    for (const auto end = Clock::now() + std::chrono::milliseconds(ms); Clock::now() < end; nap(5)) if (f()) return true;
    return f();
}
static double msSince(Clock::time_point t) { return std::chrono::duration<double, std::milli>(Clock::now() - t).count(); }
static IfRxTiming quick() { IfRxTiming t; t.pollMs = 30; t.graceMs = 150; t.retryMs = 30; t.maxRetryMs = 60; return t; }

// ---- an SCPI receiver on localhost
struct FakeScpi {
    std::atomic<double> hz{100e6};
    std::atomic<double> maxHz{7.5e9};      // above it a frequency is refused, as a receiver does: it stays where it was
    std::atomic<bool> silent{false}, quit{false}, drop{false};
    std::atomic<int> connects{0};
    std::mutex mu;
    std::vector<std::string> lines;        // everything OnAir sent
    sock_t ls = kBadSock;
    int port = 0;
    std::thread th;
    FakeScpi() {
        netInit();
        ls = socket(AF_INET, SOCK_STREAM, 0);
        sockaddr_in a{};
        a.sin_family = AF_INET;
        a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        socklen_t n = sizeof a;
        CHECK(bind(ls, (sockaddr*)&a, sizeof a) == 0 && listen(ls, 4) == 0 && getsockname(ls, (sockaddr*)&a, &n) == 0);
        port = ntohs(a.sin_port);
        th = std::thread([this] { serve(); });
    }
    ~FakeScpi() { quit = true; th.join(); sockClose(ls); }
    void serve() {
        while (!quit) {
            if (!sockWaitReadable(ls, 20)) continue;
            sock_t c = accept(ls, nullptr, nullptr);
            if (c == kBadSock) continue;
            connects++;
            std::string in;
            while (!quit && !drop) {
                if (!sockWaitReadable(c, 10)) continue;
                char b[256];
                const long long n = sockRecv(c, b, sizeof b);
                if (n <= 0) break;
                in.append(b, (size_t)n);
                for (size_t nl; (nl = in.find('\n')) != std::string::npos; in.erase(0, nl + 1)) line(c, in.substr(0, nl));
            }
            drop = false;
            sockClose(c);
        }
    }
    void line(sock_t c, const std::string& l) {
        { std::lock_guard<std::mutex> lk(mu); lines.push_back(l); }
        if (l == "FREQ?") { if (!silent) { char b[64]; snprintf(b, sizeof b, "%.0f\n", hz.load()); sockSendAll(c, b, strlen(b)); } }
        else if (l.rfind("FREQ ", 0) == 0) { const double v = atof(l.c_str() + 5); if (v <= maxHz) hz = v; }
    }
    int sets() { std::lock_guard<std::mutex> lk(mu); return (int)std::count_if(lines.begin(), lines.end(), [](const std::string& l) { return l.rfind("FREQ ", 0) == 0; }); }
    bool only(std::initializer_list<const char*> heads) {
        std::lock_guard<std::mutex> lk(mu);
        for (const auto& l : lines) if (std::none_of(heads.begin(), heads.end(), [&](const char* h) { return l.rfind(h, 0) == 0; })) { printf("  sent: %s\n", l.c_str()); return false; }
        return true;
    }
};

// ---- a Hamlib rig. Everything but the frequency is counted: none of it may be called.
struct RigLog { std::atomic<double> hz{7e6}; std::atomic<int> sets{0}, forbidden{0}, opens{0}; std::atomic<bool> hang{false}, ended{false}; HamlibConn conn; };
struct FakeRig : RigCat {
    std::shared_ptr<RigLog> g;
    explicit FakeRig(std::shared_ptr<RigLog> l) : g(std::move(l)) {}
    ~FakeRig() override { g->ended = true; }
    bool open(const HamlibConn& c, std::string&) override { g->opens++; g->conn = c; while (g->hang) nap(5); return true; }
    void close() override {}
    bool setFreq(double f, std::string&) override { g->sets++; g->hz = f; return true; }
    bool getFreq(double& f, std::string&) override { f = g->hz; return true; }
    bool setMode(const std::string&, std::string&) override { g->forbidden++; return true; }
    bool setPtt(bool, std::string&) override { g->forbidden++; return true; }
    bool setSplit(bool, double, std::string&) override { g->forbidden++; return true; }
    bool getSplitFreq(double&, std::string&) override { g->forbidden++; return true; }
};

using Radio = std::map<std::string, std::string>;

static void testMapping() {
    Radio r{{convKeyPreset(), ifReceiverPreset()}};
    for (double dial : {145.5e6, 7.074e6, 3.2e9}) {   // 7 MHz lies below the IF: the "LO" is negative and that is fine
        const Converter c = converterFromRadio(r, dial);
        CHECK(c.active && !c.inverts());
        CHECK(nearBy(c.rfToIf(dial), 21.4e6));                       // the radio stays on the IF wherever the dial is
        CHECK(nearBy(c.rfToIf(dial + 250e3), 21.65e6));              // a mode's tune offset, and every signal beside the dial
        CHECK(nearBy(c.ifToRf(21.3e6), dial - 100e3));
        CHECK(c.reachable(dial));
    }
    r[convKeyInvert()] = "1";
    const Converter m = converterFromRadio(r, 145.5e6);
    CHECK(m.active && m.inverts() && nearBy(m.rfToIf(145.5e6), 21.4e6) && nearBy(m.rfToIf(145.6e6), 21.3e6) && nearBy(m.ifToRf(21.3e6), 145.6e6));
    r[convKeyIf()] = "10.7";
    CHECK(nearBy(converterFromRadio(r, 145.5e6).rfToIf(145.5e6), 10.7e6));
    // by hand: what the receiver shows is the reference, a dial beside it moves the radio on the IF
    Radio h{{convKeyPreset(), ifReceiverPreset()}, {convKeyControl(), "hand"}, {convKeyShown(), "100"}};
    CHECK(nearBy(converterFromRadio(h, 100e6).rfToIf(100e6), 21.4e6));
    CHECK(nearBy(converterFromRadio(h, 100.3e6).rfToIf(100.3e6), 21.7e6));
    h[convKeyInvert()] = "1";
    CHECK(nearBy(converterFromRadio(h, 100.3e6).rfToIf(100.3e6), 21.1e6));
    // which settings make OnAir tune a receiver
    CHECK(ifReceiverSteered(r) && !ifReceiverSteered(h) && !ifReceiverSteered({}) && !ifReceiverSteered({{convKeyPreset(), "hamitup"}}));
    CHECK(!ifReceiverLink(h) && ifReceiverKey({{convKeyPreset(), "hamitup"}, {convKeyAddress(), "1.2.3.4"}}).empty());
}

static void testText() {
    std::string h;
    int p = 0;
    CHECK(splitReceiverAddress("192.168.1.50", h, p) && h == "192.168.1.50" && p == 5555);
    CHECK(splitReceiverAddress("pr100.local:5025", h, p) && h == "pr100.local" && p == 5025);
    CHECK(splitReceiverAddress("[fe80::1]:5556", h, p) && h == "fe80::1" && p == 5556);
    CHECK(splitReceiverAddress("fe80::1", h, p) && h == "fe80::1" && p == 5555);
    for (const char* bad : {"", ":5555", "host:", "host:0", "host:70000", "host:12x", "a b", "http://host"}) CHECK(!splitReceiverAddress(bad, h, p));
    CHECK(parseScpiHz("145500000\r") == 145.5e6 && parseScpiHz("145.5 MHz") == 145.5e6 && nearBy(parseScpiHz("1.455E8"), 145.5e6));
    CHECK(parseScpiHz("") == 0 && parseScpiHz("ERR") == 0 && parseScpiHz("-5") == 0 && parseScpiHz("nan") == 0);
}

static void testSettings() {
    // every key is kept with the radio's settings, and a client of a server cannot point the server at another address
    for (const char* k : {convKeyIf(), convKeyControl(), convKeyAddress(), convKeyRig(), convKeyShown()}) CHECK(knownRadioKey({}, k));
    DeviceInfo d;
    RadioChange c;
    std::string err;
    CHECK(checkRadioSetting(d, convKeyPreset(), "ifrx", c, err) && checkRadioSetting(d, convKeyIf(), "10.7", c, err) && c.value == "10.7");
    CHECK(checkRadioSetting(d, convKeyControl(), "hand", c, err) && checkRadioSetting(d, convKeyShown(), "145.5", c, err));
    CHECK(!checkRadioSetting(d, convKeyIf(), "0", c, err) && !checkRadioSetting(d, convKeyIf(), "x", c, err) && !checkRadioSetting(d, convKeyControl(), "ptt", c, err));
    CHECK(!checkRadioSetting(d, convKeyAddress(), "10.0.0.1:22", c, err) && err.find("server") != std::string::npos && !checkRadioSetting(d, convKeyRig(), "3073:/dev/x", c, err));
    CHECK(ifReceiverAddressOk(convKeyAddress(), "10.0.0.1") && !ifReceiverAddressOk(convKeyAddress(), "a b") && ifReceiverAddressOk(convKeyRig(), "3079@19200:/dev/x"));
}

static void testScpi() {
    FakeScpi rx;
    IfRxLink l(makeScpiReceiver("127.0.0.1", rx.port), quick());
    l.tune(145.5e6);
    CHECK(until([&] { return rx.hz == 145.5e6 && l.state().phase == IfRxState::Up && l.state().hz == 145.5e6; }));
    CHECK(l.state().status.empty() && rx.sets() == 1);
    // the same dial again (a gain change retunes too) sends nothing
    for (int i = 0; i < 5; i++) l.tune(145.5e6);
    nap(100);
    double k = 0;
    CHECK(rx.sets() == 1 && !l.takeKnob(k));
    // turned at the receiver: handed out, followed, and not sent back
    rx.hz = 146e6;
    CHECK(until([&] { return l.takeKnob(k); }) && k == 146e6);
    l.tune(145.5e6);   // a gain change that still carries the old dial: not a wish to go back
    l.tune(k);
    nap(150);
    CHECK(rx.sets() == 1 && rx.hz == 146e6 && !l.takeKnob(k));
    // a knob that goes on turning while OnAir follows late: no frequency already passed is sent
    rx.hz = 147e6;
    double k1 = 0, k2 = 0;
    CHECK(until([&] { return l.takeKnob(k1); }));
    rx.hz = 148e6;
    CHECK(until([&] { return l.takeKnob(k2) && k2 == 148e6; }));
    l.tune(k1);
    nap(100);
    l.tune(k2);
    nap(100);
    CHECK(k1 == 147e6 && rx.hz == 148e6 && rx.sets() == 1);
    while (l.takeKnob(k)) l.tune(k);
    // then OnAir tunes again: last change wins, also back to where the knob had been
    l.tune(147e6);
    CHECK(until([&] { return rx.hz == 147e6; }) && rx.sets() == 2);
    // a frequency the receiver cannot do: it stays, OnAir is told where it is and why
    rx.maxHz = 200e6;
    l.tune(900e6);
    CHECK(until([&] { return l.takeKnob(k); }) && k == 147e6 && l.state().status.find("stays on 147.0") != std::string::npos);
    l.tune(k);
    nap(100);
    CHECK(!l.takeKnob(k));
    // the connection drops: taken up again, and a dial moved meanwhile is sent
    const int n = rx.connects;
    rx.drop = true;
    CHECK(until([&] { return rx.connects > n; }));
    l.tune(150e6);
    CHECK(until([&] { return rx.hz == 150e6 && l.state().phase == IfRxState::Up && l.state().status.empty(); }));
    // nothing but tuning was ever sent
    CHECK(rx.only({"FREQ:MODE CW", "FREQ ", "FREQ?"}));
}

static void testScanWait() {
    FakeScpi rx;
    IfRxLink l(makeScpiReceiver("127.0.0.1", rx.port), quick());
    std::string err;
    for (double f = 100e6; f < 101e6; f += 200e3) CHECK(l.tuneAndWait(f, 3000, err) && rx.hz == f);
    rx.maxHz = 200e6;
    CHECK(!l.tuneAndWait(300e6, 3000, err) && err.find("stays on") != std::string::npos);
}

// A band scan: every hop moves the receiver and waits for it, the radio stays on the IF, and a hop the receiver refuses is a failed hop
struct IfRadio : IqSource {
    int moves = 0;
    double at = 0;
    bool start(const TuneSettings&, IqRing&, std::string&) override { return true; }
    void stop() override {}
    double sampleRate() const override { return 2.4e6; }
    bool realtimeHardware() const override { return true; }
    bool retune(const TuneSettings& t, std::string&) override { moves++; at = t.centerHz; return true; }
};
static void testScan() {
    FakeScpi rx;
    DeviceInfo dev;
    TuneSettings base;
    base.centerHz = 100e6;
    base.radio = {{convKeyPreset(), ifReceiverPreset()}, {convKeyAddress(), "127.0.0.1:" + std::to_string(rx.port)}};
    sweep::IqSweepSource src(dev, base);
    auto radio = std::make_unique<IfRadio>();
    IfRadio* r = radio.get();
    src.useSourceForTest(std::move(radio));
    std::string err;
    for (double f = 100e6; f < 101e6; f += 250e3) CHECK(src.retuneFast(f, err) && rx.hz == f && nearBy(r->at, 21.4e6));
    CHECK(src.retune(433.92e6, err) && rx.hz == 433.92e6 && nearBy(r->at, 21.4e6));
    sweep::ScanHints h;
    h.lowHz = 100e6; h.highHz = 101e6; h.stepHz = 250e3;
    CHECK(!src.scanBegin(h));   // the radio's own fast scan would move the radio, not the receiver
    rx.maxHz = 500e6;
    const int before = r->moves;
    CHECK(!src.retune(600e6, err) && r->moves == before && err.find("stays on") != std::string::npos);
}

static void testSilent() {
    {   // takes the connection, never answers
        FakeScpi rx;
        rx.silent = true;
        auto l = std::make_unique<IfRxLink>(makeScpiReceiver("127.0.0.1", rx.port), quick());
        const auto t0 = Clock::now();
        l->tune(145.5e6);
        double k = 0;
        CHECK(!l->takeKnob(k) && msSince(t0) < 50);               // the caller never waits
        CHECK(until([&] { return l->state().phase == IfRxState::Down; }) && l->state().status.find("does not answer") != std::string::npos);
        CHECK(until([&] { return rx.connects > 1; }));            // it is waiting for an answer again
        const auto t1 = Clock::now();
        l.reset();
        CHECK(msSince(t1) < 400);
    }
    {   // nobody there, and no address at all
        IfRxLink l(makeScpiReceiver("127.0.0.1", 1), quick()), e(makeScpiReceiver("", 5555), quick());
        CHECK(until([&] { return l.state().phase == IfRxState::Down && e.state().phase == IfRxState::Down; }));
        CHECK(!l.state().status.empty() && e.state().status.find("address") != std::string::npos);
    }
    {   // a serial rig whose driver hangs: closing does not wait for it, and the thread ends once the driver comes back
        auto g = std::make_shared<RigLog>();
        g->hang = true;
        auto l = std::make_unique<IfRxLink>(makeRigReceiver(std::make_unique<FakeRig>(g), 3079, "/dev/none", 0), quick());
        CHECK(until([&] { return g->opens == 1; }));
        const auto t1 = Clock::now();
        l.reset();
        CHECK(msSince(t1) < 600 && !g->ended);
        g->hang = false;
        CHECK(until([&] { return g->ended.load(); }));
    }
}

static void testRig() {
    auto g = std::make_shared<RigLog>();
    {
        IfRxLink l(makeRigReceiver(std::make_unique<FakeRig>(g), 3079, "/dev/none", 19200), quick());
        l.tune(14.074e6);
        CHECK(until([&] { return g->hz == 14.074e6 && l.state().phase == IfRxState::Up; }));
        g->hz = 14.1e6;
        double k = 0;
        CHECK(until([&] { return l.takeKnob(k); }) && k == 14.1e6);
        l.tune(k);
        nap(100);
        CHECK(g->sets == 1);
    }
    CHECK(g->forbidden == 0 && g->ended && g->conn.model == 3079 && g->conn.baud == 19200 && g->conn.pttType == 0 && g->conn.pttPath.empty());
}

int main() {
    testMapping();
    testText();
    testSettings();
    testScpi();
    testScanWait();
    testScan();
    testSilent();
    testRig();
    if (fails) { printf("%d failure(s)\n", fails); return 1; }
    printf("if receiver: all checks passed\n");
    return 0;
}
