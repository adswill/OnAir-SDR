// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// openHPSDR protocol 1 (Hermes Lite 2, Red Pitaya) against a fake radio on localhost: discovery, registers, several receivers on one
// stream, a receiver-count change with stale packets, the shared sample rate, loss counting, a stall and recovery.
#include "../../core/src/net/netcompat.h"
#include "../../core/src/source/native_common.h"
#include <map>

using namespace dect2;

static int fails = 0;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)
static void nap(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
// waits until cond() holds, up to limitMs: the outcome is what is checked, never how long a loaded machine took to get there
template <class F> static bool waitFor(F cond, int limitMs = 30000) {
    for (int t = 0; t < limitMs && !cond(); t += 20) nap(20);
    return cond();
}

// Receiver k (from 0) sends first word (k+1)/128, second word (k+1)/64: the driver's I is the second one.
struct FakeRadio {
    sock_t s = kBadSock;
    int port = 0, boardId = 6;
    std::atomic<bool> run{true}, mute{false};
    std::atomic<int> starts{0}, stops{0}, ep2{0}, skip{0}, sent{0}, resumeDelay{0};   // resumeDelay: ms of silence after mute ends
    std::mutex mu;
    std::map<int, uint32_t> regs;
    std::thread th;

    explicit FakeRadio(int board) : boardId(board) {
        netInit();
        s = socket(AF_INET, SOCK_DGRAM, 0);
        sockaddr_in a{};
        a.sin_family = AF_INET;
        a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        ::bind(s, (const sockaddr*)&a, sizeof a);
        socklen_t n = sizeof a;
        getsockname(s, (sockaddr*)&a, &n);
        port = ntohs(a.sin_port);
        th = std::thread([this] { loop(); });
    }
    ~FakeRadio() { run = false; th.join(); sockClose(s); }
    uint32_t reg(int r) { std::lock_guard<std::mutex> lk(mu); return regs.count(r) ? regs[r] : 0xFFFFFFFFu; }

    void loop() {
        sockaddr_in peer{};
        bool streaming = false;
        uint32_t seq = 0;
        int layout = 1, stale = 0;
        bool wasMuted = false;
        while (run) {
            uint8_t b[2048];
            for (int got = 0; got < 32 && sockWait(s, false, got ? 0 : 1) > 0; got++) {
                sockaddr_in from{};
                socklen_t fl = sizeof from;
                const auto n = recvfrom(s, (char*)b, sizeof b, 0, (sockaddr*)&from, &fl);
                if (n == 63 && b[2] == 0x02) {
                    uint8_t r[60] = {0xEF, 0xFE, 0x02, 1, 2, 3, 4, 5, 6, 73, (uint8_t)boardId};
                    r[0x13] = 4;
                    sockSendTo(s, r, sizeof r, from);
                } else if (n == 64 && b[2] == 0x04) {
                    streaming = b[3] == 1;
                    peer = from;
                    (streaming ? starts : stops)++;
                } else if (n == 1032 && b[2] == 0x01 && b[3] == 0x02) {
                    ep2++;
                    std::lock_guard<std::mutex> lk(mu);
                    for (int f = 0; f < 2; f++) {
                        const uint8_t* c = b + 8 + 512 * f + 3;
                        CHECK((c[0] & 1) == 0);   // never MOX
                        regs[c[0] >> 1] = (uint32_t)c[1] << 24 | (uint32_t)c[2] << 16 | (uint32_t)c[3] << 8 | c[4];
                    }
                }
            }
            if (mute) { wasMuted = true; continue; }
            if (wasMuted) { wasMuted = false; if (resumeDelay) nap(resumeDelay); }   // a stalled or starved radio
            if (!streaming) continue;
            int want = layout;
            { std::lock_guard<std::mutex> lk(mu); if (regs.count(0)) want = (int)((regs[0] >> 3) & 15) + 1; }
            if (want != layout && ++stale > 4) { layout = want; stale = 0; }
            seq += (uint32_t)skip.exchange(0);
            uint8_t p[1032] = {0xEF, 0xFE, 0x01, 0x06};
            p[4] = seq >> 24; p[5] = seq >> 16; p[6] = seq >> 8; p[7] = (uint8_t)seq;
            seq++;
            for (int f = 0; f < 2; f++) {
                uint8_t* fr = p + 8 + 512 * f;
                fr[0] = fr[1] = fr[2] = 0x7F;
                for (int k = 0; k < 504 / (6 * layout + 2); k++)
                    for (int rx = 0; rx < layout; rx++) {
                        uint8_t* v = fr + 8 + k * (6 * layout + 2) + 6 * rx;
                        v[0] = (uint8_t)(rx + 1);
                        v[3] = (uint8_t)(2 * (rx + 1));
                    }
            }
            sockSendTo(s, p, sizeof p, peer);
            sent++;
        }
    }
};

// the newest samples are all receiver rx's
static bool drainIs(IqRing& ring, int rx) {
    std::vector<cf32> v(1u << 18);
    ring.read(v.data(), v.size());
    nap(100);
    const size_t n = ring.read(v.data(), v.size());
    for (size_t i = 0; i < n; i++)
        if (std::fabs(v[i].real() - 2.0f * (rx + 1) / 128) > 1e-4f || std::fabs(v[i].imag() - (rx + 1) / 128.0f) > 1e-4f) return false;
    return n > 0;
}

int main() {
    FakeRadio radio(6);
    std::string err;
    CHECK(native::hermesLite2Probe("127.0.0.1", radio.port, 500, err));
    CHECK(!native::redPitayaProbe("127.0.0.1", radio.port, 200, err));   // wrong board id
    CHECK(err.find("127.0.0.1") != std::string::npos);
    const auto devs = native::hermesLite2Devices("127.0.0.1", radio.port);
    CHECK(devs.size() == 4);
    if (devs.size() < 2) return 1;
    const std::string addr = "127.0.0.1:" + std::to_string(radio.port);
    CHECK(devs[0].nativeArgs == addr && devs[1].nativeArgs == addr + "/rx2");
    CHECK(devs[0].name == "Hermes Lite 2 RX1 " + addr + " (network)");
    CHECK(native::hermesLite2Device("10.0.0.1", 1024).name == "Hermes Lite 2 RX1 10.0.0.1 (network)");

    TuneSettings a;
    a.centerHz = 7100000;
    a.sampleRate = 100000;
    a.gainDb = 20;
    IqRing r1(1u << 18), r2(1u << 18);
    auto s1 = native::makeHermesLite2(devs[0]);
    CHECK(s1->start(a, r1, err));
    CHECK(s1->sampleRate() == 192000);
    nap(200);
    CHECK(radio.reg(0x00) == (2u << 24 | 0x08u << 16 | 0x04u));
    CHECK(radio.reg(0x01) == 7100000 && radio.reg(0x02) == 7100000);
    CHECK(radio.reg(0x0a) == (0x40u | 32u));
    CHECK(radio.ep2 > radio.sent / 2);
    CHECK(drainIs(r1, 0));

    TuneSettings b = a;
    b.centerHz = 21200000;
    b.sampleRate = 48000;
    auto s2 = native::makeHermesLite2(devs[1]);
    CHECK(s2->start(b, r2, err));
    CHECK(err.find("share the sample rate") != std::string::npos);
    CHECK(s2->sampleRate() == 192000);
    nap(200);
    CHECK(((radio.reg(0x00) >> 3) & 15) == 1);
    CHECK(((radio.reg(0x00) >> 16) & 255) == 0x20);   // filter for the highest receiver
    CHECK(radio.reg(0x03) == 21200000 && radio.reg(0x01) == 7100000);
    CHECK(drainIs(r1, 0));
    CHECK(drainIs(r2, 1));

    {   // opening a receiver twice
        IqRing r(1u << 16);
        auto again = native::makeHermesLite2(devs[1]);
        CHECK(!again->start(a, r, err));
        CHECK(err.find("is open already") != std::string::npos);
    }

    const uint64_t before = r1.lostAtSource();
    radio.skip = 10;
    nap(200);
    CHECK(r1.lostAtSource() - before == 10u * 2u * (504 / 14));

    // silence: start is sent again, after 3 s the link is replaced and the outage is counted. Repeated with the radio staying
    // silent for a varying time after the mute ends, as on a starved machine: the outage is counted when the link is back.
    const int stops0 = radio.stops;
    for (int round = 0; round < 3; round++) {
        const int starts = radio.starts;
        const uint64_t lost = r1.lostAtSource();
        radio.resumeDelay = round * 150;   // stays inside the 1.5 s a reopening link waits for samples
        radio.mute = true;
        CHECK(waitFor([&] { return radio.starts > starts + 3; }));
        nap(1600);   // quiet for over 3 s by now, whatever the load: the link has been given up on
        radio.mute = false;
        CHECK(waitFor([&] { return r1.lostAtSource() > lost + 192000u * 2; }));
        CHECK(drainIs(r1, 0));
        CHECK(drainIs(r2, 1));
        CHECK(radio.stops == stops0);   // a lost link sends no stop
    }
    radio.resumeDelay = 0;
    const int stops = stops0;

    s2->stop();
    nap(200);
    CHECK(((radio.reg(0x00) >> 3) & 15) == 0);
    CHECK(drainIs(r1, 0));
    CHECK(radio.stops == stops);
    s1->stop();
    CHECK(waitFor([&] { return radio.stops == stops + 1; }));

    FakeRadio pitaya(1);
    CHECK(native::redPitayaProbe("127.0.0.1", pitaya.port, 500, err));
    auto p = native::makeRedPitaya(native::redPitayaDevice("127.0.0.1", pitaya.port));
    IqRing rp(1u << 18);
    a.gainDb = 0;
    CHECK(p->start(a, rp, err));
    nap(200);
    CHECK(pitaya.reg(0x0a) == 0xFFFFFFFFu);
    CHECK(((pitaya.reg(0x00) >> 16) & 255) == 0);
    CHECK(drainIs(rp, 0));
    p->stop();

    if (fails) { fprintf(stderr, "%d failure(s)\n", fails); return 1; }
    printf("hpsdr1: all passed\n");
    return 0;
}
