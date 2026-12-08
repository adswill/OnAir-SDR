// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// The Skywave engine link. This program is also the fake engine: the client starts it again with --connect, and the environment
// variable SKYWAVE_TEST_ROLE says how it behaves.
#include "../../core/src/net/netcompat.h"
#include "dect2/skywave/skywave_source.h"
#include "dect2/dvbs/dvbs_rx.h"
#include "dect2/tx/tx.h"
#include "dect2/tx/tx_params.h"
#include "dect2/skywave/skywave_client.h"
#include "dect2/skywave/skywave_tx.h"
#include "dect2/skywave/skywave_voice.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

using namespace dect2;
using namespace dect2::skywave;

namespace {

void setEnv(const char* k, const std::string& v) {
#ifdef _WIN32
    _putenv_s(k, v.c_str());
#else
    setenv(k, v.c_str(), 1);
#endif
}

bool frame(sock_t s, int kind, const void* d, size_t n) {
    std::string f(5, '\0');
    for (int i = 0; i < 4; i++) f[i] = (char)(n >> (8 * i));
    f[4] = (char)kind;
    f.append((const char*)d, n);
    return sockSend(s, f.data(), f.size()) == (long long)f.size();
}
bool json(sock_t s, const std::string& t) { return frame(s, 0, t.data(), t.size()); }

bool readFrame(sock_t s, int& kind, std::string& p) {
    auto all = [&](char* d, size_t n) {
        while (n) { const long long k = sockRecv(s, d, n); if (k <= 0) return false; d += k; n -= (size_t)k; }
        return true;
    };
    unsigned char h[5];
    if (!all((char*)h, 5)) return false;
    kind = h[4];
    p.assign((size_t)h[0] | ((size_t)h[1] << 8) | ((size_t)h[2] << 16) | ((size_t)h[3] << 24), '\0');
    return p.empty() || all(p.data(), p.size());
}

sock_t dial(int port) {
    netInit();
    const sock_t s = socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_port = htons((uint16_t)port);
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (connect(s, (const sockaddr*)&a, sizeof a) != 0) exit(2);
    return s;
}

int fakeEngine(const char* addr) {
    const int port = atoi(strchr(addr, ':') + 1);
    const std::string role = getenv("SKYWAVE_TEST_ROLE"), token = getenv("SKYWAVE_IPC_TOKEN");
    sock_t s = dial(port);
    if (role == "badtoken") {   // a stranger first: it must be dropped, and the real engine still taken
        json(s, "{\"type\":\"hello\",\"token\":\"wrong\",\"version\":1}");
        json(s, "{\"type\":\"status\",\"link\":\"online\",\"callsign\":\"INTRUDER\"}");
        char c;
        if (sockRecv(s, &c, 1) > 0) return 3;
        sockClose(s);
        s = dial(port);
    }
    json(s, "{\"type\":\"hello\",\"token\":\"" + token + "\",\"version\":1}");
    int kind;
    std::string p;
    // configure, then the tune asked for before the connection
    if (!readFrame(s, kind, p) || p.find("\"configure\"") == std::string::npos || p.find("N0CALL") == std::string::npos) return 4;
    if (!readFrame(s, kind, p) || p.find("\"tune\"") == std::string::npos) return 5;
    json(s, "{\"type\":\"status\",\"link\":\"online\",\"callsign\":\"N0CALL\",\"canTransmit\":true,\"playersOnline\":3,\"externalTx\":true,\"iqPort\":7355,\"extra\":1}");
    if (role == "oversize") {
        const unsigned char h[5] = {0x01, 0x00, 0x10, 0x00, 0};   // 1 MiB + 1
        sockSend(s, h, 5);
        char c;
        while (sockRecv(s, &c, 1) > 0) {}
        return 0;
    }
    if (role == "exit") return 0;
    if (role == "mute") {   // the mutes come again after the start; both players chat, then an unmute arrives
        if (!readFrame(s, kind, p) || p.find("\"mute\"") == std::string::npos || p.find("X1") == std::string::npos) return 6;
        json(s, "{\"type\":\"chat\",\"from\":\"X1\",\"text\":\"one\"}");
        json(s, "{\"type\":\"chat\",\"from\":\"Y1\",\"text\":\"two\"}");
        while (readFrame(s, kind, p))
            if (p.find("\"mute\"") != std::string::npos && p.find("false") != std::string::npos) json(s, "{\"type\":\"chat\",\"from\":\"Y1\",\"text\":\"unmuted\"}");
        return 0;
    }
    if (role == "wide" || role == "late") {   // a faint steady stream and somebody's DAB transmission 400 kHz above the dial
        json(s, "{\"type\":\"status\",\"link\":\"online\",\"smeterDbm\":-100}");
        const std::string begin = "{\"type\":\"wideBegin\",\"id\":1,\"from\":\"X1\",\"modeId\":\"dab\",\"params\":{},\"freqHz\":227400000,\"bandwidthHz\":1536000,\"signalDbm\":-60}";
        if (role == "wide") json(s, begin);
        int blocks = 0;
        std::vector<unsigned char> b(12 + 4096 * 4);
        const double centre = 227000000;
        const uint32_t rate = 768000;
        const int16_t v = 33;
        memcpy(b.data(), &centre, 8);
        memcpy(b.data() + 8, &rate, 4);
        for (int i = 0; i < 4096; i++) memcpy(b.data() + 12 + 4 * i, &v, 2);
        while (frame(s, 1, b.data(), b.size())) {
            if (role == "late" && ++blocks == 100) json(s, begin);   // half a second after the stream started
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        return 0;
    }
    if (role == "source") {   // the virtual radio: every tune is answered with a block of IQ at that centre
        do {
            const size_t at = p.find("\"centerHz\":");
            if (p.find("\"tune\"") == std::string::npos || at == std::string::npos) continue;
            const double centre = atof(p.c_str() + at + 11);
            std::vector<unsigned char> b(12 + 4096 * 4);
            const uint32_t rate = 768000;
            const int16_t v = centre > 10e6 ? 8192 : 16384;
            memcpy(b.data(), &centre, 8);
            memcpy(b.data() + 8, &rate, 4);
            for (int i = 0; i < 4096; i++) memcpy(b.data() + 12 + 4 * i, &v, 2);
            frame(s, 1, b.data(), b.size());
        } while (readFrame(s, kind, p));
        return 0;
    }
    if (role == "cut") {   // a refusal, then the status messages that follow it; each txStart is cut in turn
        json(s, "{\"type\":\"error\",\"text\":\"Chat needs a live connection.\"}");
        json(s, "{\"type\":\"status\",\"link\":\"online\",\"reason\":\"\",\"reasonCode\":\"listenOnly\",\"canTransmit\":true}");
        json(s, "{\"type\":\"log\",\"call\":\"B0T\",\"mode\":\"cw\",\"freqHz\":7030000,\"rstSent\":\"599\",\"rstRcvd\":579,\"grid\":\"KO24\",\"timeMs\":1700000000000}");
        json(s, "{\"type\":\"reach\",\"hz\":7030000,\"list\":[{\"site\":\"europe\",\"snrDb\":12.5}]}");
        json(s, "{\"type\":\"stations\",\"list\":[{\"id\":\"sat:leo\",\"dopplerHz\":-4200,\"maxElevationDeg\":61,\"grid\":\"JO01\",\"rangeKm\":80,\"upInRange\":true,\"nextUnix\":1700000000}]}");
        int starts = 0;
        while (readFrame(s, kind, p)) {
            if (p.find("\"txStart\"") == std::string::npos) continue;
            json(s, "{\"type\":\"status\",\"link\":\"online\",\"canTransmit\":true,\"onAir\":true}");
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            if (++starts == 1) json(s, "{\"type\":\"error\",\"text\":\"A transmission can last 10 minutes at most.\"}");
            json(s, "{\"type\":\"status\",\"link\":\"online\",\"canTransmit\":true,\"onAir\":false}");
        }
        return 0;
    }
    if (role == "tx") {   // reports each txStart as it came, and of each IQ frame the tone's turn per sample
        while (readFrame(s, kind, p)) {
            std::string seen;
            if (kind == 3) {
                std::vector<int16_t> v(p.size() / 2);
                memcpy(v.data(), p.data(), v.size() * 2);
                double re = 0, im = 0;
                for (size_t i = 2; i + 1 < v.size(); i += 2) {
                    re += (double)v[i] * v[i - 2] + (double)v[i + 1] * v[i - 1];
                    im += (double)v[i + 1] * v[i - 2] - (double)v[i] * v[i - 1];
                }
                seen = "iq " + std::to_string(std::atan2(im, re)) + " " + std::to_string(v.size() / 2);
            } else if (p.find("\"txStart\"") != std::string::npos) {
                for (char c : p) { if (c == '"' || c == '\\') seen += '\\'; seen += c; }
            } else if (p.find("\"quit\"") != std::string::npos) return 0;
            else continue;
            json(s, "{\"type\":\"chat\",\"from\":\"engine\",\"text\":\"" + seen + "\"}");
        }
        return 0;
    }
    json(s, "this is not JSON");
    json(s, "{\"type\":\"stations\",\"list\":[{\"id\":\"a\",\"name\":\"Time\",\"freqHz\":10000000,\"onAir\":true}]}");
    json(s, "{\"type\":\"sites\",\"list\":[{\"id\":\"europe\",\"name\":\"Europe\",\"rtlPort\":7372}]}");
    json(s, "{\"type\":\"status\",\"link\":\"online\",\"rxSite\":\"europe\"}");
    json(s, "{\"type\":\"wideBegin\",\"id\":7,\"from\":\"X1\",\"modeId\":\"dvbt\",\"params\":{\"text\":\"hi\"},\"freqHz\":2400100000,\"signalDbm\":-80}");
    json(s, "{\"type\":\"wideBegin\",\"id\":8,\"modeId\":\"dab\"}");
    json(s, "{\"type\":\"wideEnd\",\"id\":8}");
    json(s, "{\"type\":\"sky\",\"sfi\":120,\"bands\":[{\"name\":\"20m\",\"state\":2}]}");
    for (int i = 0; i < 250; i++) json(s, "{\"type\":\"chat\",\"room\":\"r\",\"from\":\"x\",\"text\":\"" + std::to_string(i) + "\",\"timeMs\":1}");
    unsigned char iq[12 + 8] = {};
    const double centre = 7100000;
    memcpy(iq, &centre, 8);   // (the test hosts are little endian)
    const uint32_t rate = 384000;
    memcpy(iq + 8, &rate, 4);
    const int16_t v[4] = {16384, -16384, 0, 32767};
    memcpy(iq + 12, v, 8);
    frame(s, 1, iq, sizeof iq);
    // what the client sends is echoed back as a chat line, so the test can see it
    while (readFrame(s, kind, p)) {
        if (kind == 3) json(s, "{\"type\":\"chat\",\"from\":\"audio\",\"text\":\"" + std::to_string(p.size()) + "\"}");
        else if (p.find("\"quit\"") != std::string::npos) return 0;
        else if (p.find("\"txStart\"") != std::string::npos && p.find("\"wide\":true") != std::string::npos && p.find("\"callsign\":\"N0CALL\"") != std::string::npos) json(s, "{\"type\":\"chat\",\"from\":\"engine\",\"text\":\"txStart\"}");
    }
    return 0;
}

int fails = 0;
#define CHECK(x) do { if (!(x)) { printf("FAIL line %d: %s\n", __LINE__, #x); fails++; } } while (0)

template <class F> bool waitFor(F f) {
    for (int i = 0; i < 1000; i++) {
        if (f()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return false;
}

}  // namespace

// a 1 kHz tone must land above the dial in USB, below it in LSB, and on both sides of a carrier in AM
static void checkVoice() {
    const auto level = [](VoiceMode mode, double hz) {
        VoiceMod m;
        m.mode = mode;
        std::complex<double> sum;
        for (int n = 0; n < 8064; n++) {
            const std::complex<float> v = m.push(0.5f * (float)std::sin(2 * 3.14159265358979 * 1000 * n / 8000));
            if (n >= 64) sum += std::complex<double>(v) * std::polar(1.0, -2 * 3.14159265358979 * hz * n / 8000);
        }
        return std::abs(sum) / 8000;
    };
    CHECK(level(VoiceMode::Usb, 1000) > 0.4 && level(VoiceMode::Usb, -1000) < 0.02);
    CHECK(level(VoiceMode::Lsb, -1000) > 0.4 && level(VoiceMode::Lsb, 1000) < 0.02);
    CHECK(level(VoiceMode::Am, 0) > 0.4 && level(VoiceMode::Am, 1000) > 0.1 && level(VoiceMode::Am, -1000) > 0.1);
}

// every mode's settings, as each row of its panel can set them, arrive as they were sent; hostile ones are held in range
static void checkParams() {
    for (const TxModeSpec& m : txModes()) {
        const auto& rows = txParams(m, TxParamCtx{});
        for (int pick = 0; pick < 3; pick++) {
            TxRequest r;
            r.modeId = m.id; r.callsign = "N0CALL"; r.grid = "KO24"; r.text = "hi \"there\""; r.dest = "CQ"; r.path = "WIDE1-1";
            r.name = "One"; r.provider = "Two"; r.network = "Three"; r.services = {"a", "b"}; r.serviceId = 42; r.bandwidthMhz = 7;
            for (const TxParamDef& d : rows) {
                if (d.type == TxPType::Text || d.type == TxPType::File) continue;
                const int n = (int)d.choices.size();
                const double v = d.type == TxPType::Choice ? (n ? (pick * (n - 1)) / 2 : 0) : d.type == TxPType::Bool ? pick % 2
                               : pick == 0 ? d.lo : pick == 1 ? d.def : d.hi;
                txParamApply(d, v, {}, r);
            }
            const std::string sent = paramsJson(r);
            const std::string got = paramsJson(wideRequest(m.id, "X1", sent));
            if (got != sent) { printf("FAIL params of %s\n sent %s\n got  %s\n", m.id, sent.c_str(), got.c_str()); fails++; break; }
        }
    }
    std::string bad = "{\"text\":\"" + std::string(5000, 'x') + "\",\"service0\":7,\"opt0\":1e300,\"r.kind\":-1e300,\"serviceId\":1e99,\"junk\":1}";
    const TxRequest r = wideRequest("dvbt", "X1", bad);
    CHECK(r.text.size() == 255 && r.services.empty() && r.serviceId == 65535 && r.kind == 0 && r.synth.modeOpt[0] == 0 && r.opt.empty());
}

// Satellite TV: what the transmit side sends, rebuilt as another player's radio does it, locks with the settings the receiver is given
static void checkSatTv() {
    const TxModeSpec* m = txModeById("dvbs");
    CHECK(m);
    if (!m) return;
    TxRequest r;
    r.modeId = "dvbs";
    for (const TxParamDef& d : txParams(*m, TxParamCtx{})) {
        if (d.key == std::string("dvbs.std")) txParamApply(d, 0, {}, r);
        if (d.key == std::string("dvbs.symrate")) txParamApply(d, 2e6, {}, r);
    }
    const double down = 10495e6;
    const std::vector<WideSignal> on = {{"1", "X1", "dvbs", paramsJson(r), down, 2.7e6, -60}};
    CHECK(satTvSymbolRate(on, down) == 2e6 && satTvSymbolRate(on, down + 3e6) == kSatTvSymbolRate && satTvSymbolRate({}, down) == kSatTvSymbolRate);
    for (const TxParamDef& d : txParams(*m, TxParamCtx{}))
        if (d.key == std::string("dvbs.symrate")) txParamApply(d, kSatTvSymbolRate, {}, r);
    const double rate = 10.24e6;
    std::string err;
    const auto gen = makeTxGenerator(*m, wideRequest("dvbs", "X1", paramsJson(r)), rate, err);
    CHECK(gen);
    if (!gen) return;
    DvbsReceiver rx;
    rx.setBlocking(true);
    rx.configure(rate);
    rx.setSymbolRate(kSatTvSymbolRate);
    std::vector<cf32> buf(65536);
    const double step = 2 * 3.14159265358979 * txModeTuneOffsetHz(*m) / rate;
    double phase = 0;
    for (size_t done = 0; done < (size_t)(1.5 * rate); done += buf.size()) {
        gen->generate(buf.data(), buf.size());
        for (cf32& v : buf) { v *= cf32((float)std::cos(phase), (float)std::sin(phase)); phase = std::remainder(phase + step, 2 * 3.14159265358979); }
        rx.feed(buf.data(), buf.size());
    }
    DvbsTelemetry t;
    CHECK(rx.telemetry(t, 0) && t.standard == 2 && t.tsLock);
}

// the meters: matched on every amateur band, high between the bands, and the reflected power follows the SWR
static void checkMeters() {
    for (const char* a : {"dipole", "vertical", "yagi3"}) {
        for (double hz : {1.85e6, 3.65e6, 5.355e6, 7.1e6, 10.12e6, 14.2e6, 18.1e6, 21.2e6, 24.94e6, 28.5e6}) {
            const TxMeters on = txMeters(a, hz, 100);
            CHECK(on.swr < 1.6 && on.reflectedW < 6 && on.forwardW == 100);
        }
        const TxMeters off = txMeters(a, 6.1e6, 100);
        CHECK(off.swr > 5 && off.reflectedW > 40 && off.reflectedW < 100);
    }
    CHECK(txMeters("longwire", 3.6e6, 100).swr < 3 && txMeters("dipole", 2400.25e6, 5).swr < 2);
}

int main(int argc, char** argv) {
    if (argc == 3 && std::string(argv[1]) == "--connect") return fakeEngine(argv[2]);
    checkVoice();
    checkSatTv();
    checkMeters();
    Client& c = Client::instance();
    std::string err;
    Setup setup;
    setup.callsign = "N0CALL";

    setEnv("ONAIR_SKYWAVE_ENGINE", "no/such/engine");
    CHECK(Client::enginePath().empty());
    CHECK(!c.start(setup, err) && !err.empty());

    setEnv("ONAIR_SKYWAVE_ENGINE", argv[0]);
    setEnv("SKYWAVE_TEST_ROLE", "mute");
    c.mute("X1", true);
    c.tune(7100000, 384000);
    CHECK(c.start(setup, err));
    CHECK(waitFor([&] { const auto chat = c.snapshot().chat; return !chat.empty() && chat.back().text == "two"; }));
    CHECK(c.snapshot().chat.size() == 1 && c.muted() == std::vector<std::string>{"X1"});
    c.mute("X1", false);
    CHECK(waitFor([&] { const auto chat = c.snapshot().chat; return !chat.empty() && chat.back().text == "unmuted"; }));
    CHECK(c.snapshot().chat.size() == 3 && c.muted().empty());
    c.stop();

    for (const char* role : {"badtoken", "normal"}) {
        setEnv("SKYWAVE_TEST_ROLE", role);
        c.tune(7100000, 384000);
        CHECK(c.start(setup, err));
        std::vector<std::complex<float>> x;
        double centre = 0, rate = 0;
        CHECK(waitFor([&] { return c.readIq(x, centre, rate, 10) > 0; }));
        CHECK(x.size() == 2 && centre == 7100000 && rate == 384000);
        CHECK(x.size() == 2 && std::fabs(x[0].real() - 0.5f) < 1e-4f && std::fabs(x[0].imag() + 0.5f) < 1e-4f);
        Snapshot s = c.snapshot();
        CHECK(s.link == LinkState::Online && s.callsign == "N0CALL" && s.canTransmit && s.playersOnline == 3);
        CHECK(s.externalTx && s.iqPort == 7355);
        CHECK(s.stations.size() == 1 && s.stations[0].onAir && s.sky.sfi == 120 && s.sky.bands.size() == 1);
        CHECK(s.chat.size() == 200 && s.chat.back().text == "249");
        CHECK(s.rxSite == "europe" && s.sites.size() == 1 && s.sites[0].rtlPort == 7372);
        const std::vector<WideSignal> w = c.wideSignals();
        CHECK(w.size() == 1 && w[0].id == "7" && w[0].modeId == "dvbt" && w[0].params == "{\"text\":\"hi\"}" && w[0].signalDbm == -80);
        TxStart t;
        t.freqHz = 7100000; t.modeId = "ssb"; t.wide = true; t.params = "{\"callsign\":\"N0CALL\"}";
        c.txStart(t);
        CHECK(waitFor([&] { return c.snapshot().chat.back().text == "txStart"; }));
        const std::complex<float> iq[40] = {};
        c.txIq(iq, 40);
        CHECK(waitFor([&] { return c.snapshot().chat.back().text == "160"; }));
        c.stop();
        CHECK(!c.running() && c.snapshot().link == LinkState::Off);
    }
    {   // the transmit destination
        setEnv("SKYWAVE_TEST_ROLE", "tx");
        c.tune(7100000, 384000);
        CHECK(c.start(setup, err));
        CHECK(waitFor([&] { return c.snapshot().link == LinkState::Online && c.snapshot().chat.size() >= 1; }) || c.snapshot().link == LinkState::Online);
        const auto said = [&](const char* what) {
            for (const ChatLine& l : c.snapshot().chat) if (l.text.find(what) != std::string::npos) return l.text;
            return std::string();
        };
        // a narrow mode: the generator puts the tone below the radio's centre, Skywave gets it centred on the dial
        TxRequest r;
        r.modeId = "cw";
        r.text = "CQ DE N0CALL" + std::string(242, 'x') + "\xc3\xa9tail";   // the 255th byte falls inside a character
        const TxModeSpec* m = txModeById("cw");
        CHECK(m != nullptr);
        TxTune t;
        t.centerHz = 7030000;
        t.offsetHz = txModeTuneOffsetHz(*m);   // as the session does
        t.sampleRate = 480000;
        auto sink = skywave::makeSkywaveTxSink(r, 5000);
        CHECK(sink->open(t, err) && sink->basebandOnly() && sink->sampleRate() == 480000);
        CHECK(waitFor([&] { return !said("txStart").empty(); }));
        const std::string start = said("txStart");
        CHECK(start.find("\"freqHz\":7030000") != std::string::npos && start.find("\"sampleRate\":48000") != std::string::npos);
        CHECK(start.find("\"powerW\":1500") != std::string::npos && start.find("\"wide\":false") != std::string::npos);
        CHECK(start.find("\"text\":\"CQ DE N0CALL" + std::string(242, 'x') + "\"") != std::string::npos);   // 254 bytes: the character does not fit
        std::vector<cf32> x(19200, cf32(0.f, 0.f));
        const size_t before = c.snapshot().chat.size();
        CHECK(sink->write(x.data(), x.size(), err));   // silence: nothing goes out
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        CHECK(c.snapshot().chat.size() == before);
        const double toneHz = 700 - txModeTuneOffsetHz(*m);
        for (size_t i = 0; i < x.size(); i++) x[i] = 0.5f * std::polar(1.f, (float)std::remainder(6.283185307179586 * toneHz * (double)i / 480000, 6.283185307179586));
        CHECK(sink->write(x.data(), x.size(), err));
        CHECK(waitFor([&] { return !said("iq ").empty(); }));
        double turn = 0;
        int n = 0;
        CHECK(sscanf(said("iq ").c_str(), "iq %lf %d", &turn, &n) == 2);
        CHECK(std::fabs(turn * 48000 / 6.283185307179586 - 700) < 10 && n > 1700 && n < 1950);
        sink->close();
        // wide: only the settings travel
        r.modeId = "dvbs";
        r.callsign = "N0CALL";
        t = TxTune{};
        t.centerHz = 2400100000.0;
        t.sampleRate = 2e6;
        sink = skywave::makeSkywaveTxSink(r, 100);
        CHECK(sink->open(t, err));
        CHECK(waitFor([&] { return !said("\"wide\":true").empty(); }));
        CHECK(said("\"wide\":true").find("\"callsign\":\"N0CALL\"") != std::string::npos);
        sink->close();
        // over the band's width: refused, in plain words
        t.centerHz = 14100000;
        err.clear();
        sink = skywave::makeSkywaveTxSink(r, 100);
        CHECK(!sink->open(t, err) && err.find("wide") != std::string::npos);
        c.stop();
        CHECK(!skywave::makeSkywaveTxSink(r, 100)->open(t, err));
    }
    {   // refusals stay readable, and a cut transmission is reported to whoever is sending
        setEnv("SKYWAVE_TEST_ROLE", "cut");
        c.tune(7100000, 384000);
        const uint64_t seq0 = c.snapshot().noticeSeq;
        CHECK(c.start(setup, err));
        CHECK(waitFor([&] { return !c.snapshot().stations.empty(); }));
        Snapshot s = c.snapshot();
        CHECK(s.notice == "Chat needs a live connection." && s.noticeSeq == seq0 + 1);   // a status message came after the error
        CHECK(s.reason.empty() && s.reasonCode == "listenOnly");
        CHECK(s.contacts.size() == 1 && s.contacts[0].call == "B0T" && s.contacts[0].rstSent == "599" && s.contacts[0].rstRcvd == "579" &&
              s.contacts[0].grid == "KO24" && s.contacts[0].freqHz == 7030000 && s.contacts[0].timeMs == 1700000000000);
        CHECK(s.reach.hz == 7030000 && s.reach.list.size() == 1 && s.reach.list[0].site == "europe" && s.reach.list[0].snrDb == 12.5);
        CHECK(s.stations.size() == 1 && s.stations[0].dopplerHz == -4200 && s.stations[0].maxElevationDeg == 61 && s.stations[0].grid == "JO01");
        CHECK(s.stations[0].rangeKm == 80 && s.stations[0].upInRange && s.stations[0].nextUnix == 1700000000);
        TxRequest r;
        r.modeId = "cw";
        TxTune t;
        t.centerHz = 7030000;
        t.offsetHz = txModeTuneOffsetHz(*txModeById("cw"));
        t.sampleRate = 48000;
        std::vector<cf32> x(480, cf32(0.f, 0.f));
        for (const char* why : {"A transmission can last 10 minutes at most.", "Skywave stopped the transmission."}) {
            auto sink = skywave::makeSkywaveTxSink(r, 100);
            err.clear();
            CHECK(sink->open(t, err));
            CHECK(waitFor([&] { return !sink->write(x.data(), x.size(), err); }));
            CHECK(err == why && c.snapshot().notice == why && !c.snapshot().onAir);
        }
        CHECK(c.snapshot().noticeSeq == seq0 + 3);
        TxStart again;
        c.txStart(again);
        c.txStop();
        CHECK(!c.txCut(err));
        c.stop();
        CHECK(c.snapshot().notice.empty() && c.snapshot().noticeSeq == seq0 + 3);
    }
    for (const char* role : {"oversize", "exit"}) {
        setEnv("SKYWAVE_TEST_ROLE", role);
        c.tune(7100000, 384000);
        CHECK(c.start(setup, err));
        CHECK(waitFor([&] { return c.snapshot().link == LinkState::Failed; }));
        CHECK(!c.snapshot().reason.empty() && !c.running());
        c.stop();
    }
    // the virtual radio: starts the engine with the stored set-up, tunes it, delivers its samples
    setEnv("SKYWAVE_TEST_ROLE", "source");
    setStoredSetup(setup);
    {
        const DeviceInfo d = sourceDevice();
        CHECK(d.board == "skywave" && d.noAutoGain() && d.tunesAtDial() && d.isSimulated());
        const std::unique_ptr<IqSource> src = makeSkywaveSource();
        IqRing ring(1u << 16);
        TuneSettings t;
        t.centerHz = 7100000; t.gainDb = 0; t.sampleRate = 768000;
        cf32 x[1];
        CHECK(src->start(t, ring, err) && c.running() && src->sampleRate() == 768000);
        CHECK(waitFor([&] { return ring.available() >= 4096; }));
        CHECK(ring.read(x, 1) == 1 && std::fabs(x[0].real() - 0.5f) < 0.01f);
        t.centerHz = 14100000;
        CHECK(src->retune(t, err));
        CHECK(waitFor([&] { while (ring.read(x, 1) == 1) if (std::fabs(x[0].real() - 0.25f) < 0.01f) return true; return false; }));
        src->stop();
        CHECK(c.running());
        c.stop();
    }
    // a wide transmission is made here, at its place in a raised sample rate
    setEnv("SKYWAVE_TEST_ROLE", "wide");
    {
        const std::unique_ptr<IqSource> src = makeSkywaveSource();
        IqRing ring(1u << 20);
        TuneSettings t;
        t.centerHz = 227000000; t.gainDb = 0; t.sampleRate = 3072000;
        CHECK(src->start(t, ring, err) && src->sampleRate() == 3072000);
        std::vector<cf32> x(1u << 16);
        double in = 0, off = 0;
        CHECK(waitFor([&] {
            if (ring.read(x.data(), x.size()) < x.size()) return false;
            std::vector<float> db;
            txSpectrumDb(x.data(), x.size(), 1024, db);   // bins of 3 kHz, DC at bin 0
            in = off = 0;
            for (int k = 0; k < 200; k++) {
                in += std::pow(10.0, db[(size_t)(133 + k - 100)] / 10);          // around +400 kHz
                off += std::pow(10.0, db[(size_t)(1024 - 400 + k - 100)] / 10);   // around -1.2 MHz
            }
            return in > 100 * off;
        }));
        src->stop();
        c.stop();
    }
    // a wide transmission that starts while the radio already runs raises the rate and is delivered
    setEnv("SKYWAVE_TEST_ROLE", "late");
    {
        const std::unique_ptr<IqSource> src = makeSkywaveSource();
        IqRing ring(1u << 20);
        TuneSettings t;
        t.centerHz = 227000000; t.gainDb = 0; t.sampleRate = 768000;
        CHECK(src->start(t, ring, err) && src->sampleRate() == 768000);
        std::vector<cf32> x(1u << 16);
        CHECK(waitFor([&] {
            if (ring.read(x.data(), x.size()) < x.size() || src->sampleRate() < 2e6) return false;
            std::vector<float> db;
            txSpectrumDb(x.data(), x.size(), 1024, db);
            const double binHz = src->sampleRate() / 1024;
            double in = 0, off = 0;
            for (int k = -50; k < 50; k++) {
                in += std::pow(10.0, db[(size_t)(400000 / binHz + k)] / 10);
                off += std::pow(10.0, db[(size_t)(1024 - 900000 / binHz + k)] / 10);
            }
            return in > 100 * off;
        }));
        WideSignal w;
        w.modeId = "dab"; w.freqHz = 227400000; w.bandwidthHz = 1536000;
        CHECK(wideRateNeeded(w, 227000000) == 2336000 && wideRateNeeded(w, 100e6) == 0);
        src->stop();
        c.stop();
    }
    checkParams();
    printf(fails ? "%d checks failed\n" : "skywave link: all checks passed\n", fails);
    return fails ? 1 : 0;
}
