// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// ATCS and PTC receivers on the demo signals of rail_gen.h (the product has no transmitter for them): noise, frequency and clock errors, polarity, several
// stations, noise alone, block sizes, packets that are cut off. The signals follow the same description as the receiver, no recording is used.
#include "dect2/rail/rail_gen.h"
#include "dect2/rail/rail_rx.h"
#include "dect2/common/crc.h"
#include "../common/test_util.h"
#include <algorithm>
#include <cmath>
#include <ctime>
#include <random>
using namespace dect2;
using namespace dect2::rail;
using namespace dect2::rail::gen;

static void add(std::vector<cf32>& x, const std::vector<cf32>& s, size_t at) { for (size_t i = 0; i < s.size() && at + i < x.size(); i++) x[at + i] += s[i]; }
static std::vector<cf32> noise(size_t n, double power, unsigned seed) {
    std::mt19937 g(seed); std::normal_distribution<float> d(0, float(std::sqrt(power / 2)));
    std::vector<cf32> x(n); for (auto& v : x) v = {d(g), d(g)};
    return x;
}

static RailTelemetry run(System sys, double rate, double centre, std::vector<cf32> x, size_t chunk = 5000) {
    RailReceiver rx(sys); rx.setCenterHz(centre); rx.configure(rate);
    x.resize(x.size() + size_t(rate * 0.03));
    for (size_t i = 0; i < x.size(); i += chunk) rx.feed(&x[i], std::min(chunk, x.size() - i));
    RailTelemetry t; rx.telemetry(t, 0); return t;
}

int main() {
    const double R = 240000, A = 935.93e6, P = 220.15e6;   // ATCS channel 2 at +7.5 kHz, 3 at +57.5; PTC channel 102 at -12.5, 103 at +12.5
    CHECK(crc::crc16X25((const uint8_t*)"123456789", 9) == 0x906E && crc::lsbBytes<0xA001>((const uint8_t*)"123456789", 9, 0) == 0xBB3D, "crc");
    const std::string way = "78020120340102", office = "2802010001";
    const Bytes ind{3, 5, 0x81, 0x02, 0x13}, ga = atcsDatagram(office, way, kAtcsIndication, ind), gc = atcsDatagram(way, office, kAtcsControl, {7, 1, 8, 0x55});
    const Bytes status = ptcWayside(802012345678ULL, 0x42, {0xAA, 0x5A});
    const auto okA = [&](const RailTelemetry& t, const Bytes& g) { return std::any_of(t.atcs.begin(), t.atcs.end(), [&](auto& p) { return p.datagram == g; }); };
    const auto okP = [&](const RailTelemetry& t, int type) { return std::any_of(t.ptc.begin(), t.ptc.end(), [&](auto& p) { return p.crcOk && p.type == type; }); };
    for (double dev : {1200.0, 2000.0, 3000.0}) for (double err : {-2000.0, 0.0, 2000.0}) {   // the sign of the deviation: the polarity
        const double d = err > 0 ? -dev : dev;
        auto x = noise(size_t(R * 0.25), 2.5, 1); add(x, fsk(atcsBits(ga), R, 7500 + err, d, err / 40), 9000);   // 10 dB in 6 kHz, 50 ppm
        const auto t = run(System::Atcs, R, A, x);
        CHECK(t.atcs.size() == 1 && okA(t, ga), "atcs dev %.0f err %.0f: %zu", dev, err, t.atcs.size());
        if (t.atcs.size() != 1) continue;
        const auto& p = t.atcs[0];
        CHECK(std::fabs(p.cfoHz - err) < 300 && p.inverted == (d < 0) && p.channel == 2 && p.direction == 1, "atcs cfo %.0f inv %d", p.cfoHz, p.inverted);
        CHECK(p.from.text == "7.802.012.034.01.02" && p.to.text == "2.802.01.0001" && p.labelText() == "9.2.11 indication" && p.code.bitCount == 21, "atcs fields %s", p.from.text.c_str());
        CHECK(t.atcsWaysides.size() == 1 && t.atcsWaysides[0].indications == 1 && t.atcsWaysides[0].address.line == 12, "atcs wayside");
    }
    for (int baud : {8000, 16000}) for (double err : {-2000.0, 0.0, 2000.0}) for (bool inv : {false, true}) {
        auto x = noise(size_t(R * 0.25), R / baud / 20, 2); add(x, psk(ptcBits(0x31, status, inv), R, -12500 + err, baud, err / 40), 9000);   // Es/N0 13 dB
        const auto t = run(System::Ptc, R, P, x);
        CHECK(t.ptc.size() == 1 && okP(t, 0x31), "ptc %d err %.0f inv %d: %zu", baud, err, inv, t.ptc.size());
        if (t.ptc.size() != 1) continue;
        const auto& p = t.ptc[0];
        CHECK(std::fabs(p.cfoHz - err) < 60 && p.inverted == inv && p.channel == 102 && p.symbolRate == baud && p.layout == 0, "ptc cfo %.0f ch %d", p.cfoHz, p.channel);
        CHECK(p.wayside == "7.802.012.345678" && p.sequence == 0x42 && p.status.size() == 2 && p.trailer.size() == 4, "ptc fields %s", p.wayside.c_str());
    }
    {   // two stations at once, and every way of cutting the input
        auto x = noise(size_t(R * 0.4), 1, 3); add(x, fsk(atcsBits(ga), R, 7500, 2000), 8000); add(x, fsk(atcsBits(gc), R, 57500, 2000), 9000);
        Bytes i2 = ind; i2[2] ^= 1; add(x, fsk(atcsBits(atcsDatagram(office, way, kAtcsIndication, i2)), R, 7500, 2000), 60000);
        auto y = noise(size_t(R * 0.25), 1, 4); add(y, psk(ptcBits(0x31, status, false), R, -12500, 16000), 8000); add(y, psk(ptcBits(0x05, Bytes(22, 9), false), R, 12500, 8000), 9000);
        RailTelemetry a, p;
        for (size_t chunk : {65536, 1, 7, 1000}) {
            const auto t = run(System::Atcs, R, A, x, chunk), u = run(System::Ptc, R, P, y, chunk);
            CHECK(okA(t, ga) && okA(t, gc) && t.atcs.size() == 3, "atcs two stations, chunk %zu: %zu", chunk, t.atcs.size());
            CHECK(okP(u, 0x31) && okP(u, 5) && u.ptc.size() == 2 && u.ptcRadios.size() == 1, "ptc two stations, chunk %zu: %zu", chunk, u.ptc.size());
            CHECK(t.atcsWaysides.size() == 1 && t.atcsWaysides[0].changed == std::vector<int>{0} && t.atcsWaysides[0].controls == 1, "changed bits");
            if (chunk == 65536) { a = t; p = u; }
            bool same = a.atcs.size() == t.atcs.size() && p.ptc.size() == u.ptc.size();
            for (size_t i = 0; same && i < a.atcs.size(); i++) same = a.atcs[i].datagram == t.atcs[i].datagram && a.atcs[i].cfoHz == t.atcs[i].cfoHz && a.atcs[i].timeSec == t.atcs[i].timeSec;
            for (size_t i = 0; same && i < p.ptc.size(); i++) same = p.ptc[i].payload == u.ptc[i].payload && p.ptc[i].cfoHz == u.ptc[i].cfoHz && p.ptc[i].timeSec == u.ptc[i].timeSec;
            CHECK(same, "chunk %zu changes the result", chunk);
        }
    }
    for (int cut = 1; cut < 8; cut++) {   // the transmission stops too early, the next one is whole
        auto f = fsk(atcsBits(ga), R, 7500, 2000), g = f; f.resize(f.size() * size_t(cut) / 8);
        auto x = noise(size_t(R * 0.3), 0.5, 5); add(x, f, 5000); add(x, g, 40000);
        CHECK(run(System::Atcs, R, A, x).atcs.size() == 1, "atcs cut %d", cut);
        auto h = psk(ptcBits(0x31, status, false), R, -12500, 8000), k = h; h.resize(h.size() * size_t(cut) / 8);
        auto y = noise(size_t(R * 0.3), 0.5, 6); add(y, h, 5000); add(y, k, 40000);
        const auto t = run(System::Ptc, R, P, y);
        CHECK(std::count_if(t.ptc.begin(), t.ptc.end(), [](auto& q) { return q.crcOk; }) == 1, "ptc cut %d", cut);
    }
    for (size_t n = 0; n < ga.size(); n++) { AtcsPacket p; atcsParse(Bytes(ga.begin(), ga.begin() + long(n)), p); PtcPacket q; for (int ty : {2, 5, 0x31, 0x70}) { q.type = ty; ptcParse(Bytes(n, 0xFF), q); } }
    for (System s : {System::Atcs, System::Ptc}) {   // noise alone at a usual rate
        const double rate = 2.4e6, centre = s == System::Atcs ? 936.4375e6 : 220.9e6;
        RailReceiver rx(s); rx.setCenterHz(centre); rx.configure(rate);
        const auto x = noise(size_t(rate), 0.01, 7);
        const clock_t c = clock();
        for (int k = 0; k < 10; k++) rx.feed(x.data() + k * 1000, x.size() - size_t(k) * 1000);
        RailTelemetry t; rx.telemetry(t, 0);
        printf("%s noise, %zu channels: %.4f CPU s per signal s\n", s == System::Atcs ? "ATCS" : "PTC", t.channels.size(), double(clock() - c) / CLOCKS_PER_SEC / 10);
        CHECK(t.atcs.empty() && t.ptc.empty() && t.channels.size() >= 6, "packets out of noise: %zu %zu", t.atcs.size(), t.ptc.size());
    }
    for (System sys : {System::Atcs, System::Ptc}) for (double rate : {2.4e6, 1.024e6, 250e3, 96e3}) {   // the demo signal at the rates of several radios
        const bool atcs = sys == System::Atcs;
        const ModeTuning m = railTuning(sys);
        SynthConfig sc; sc.cfoHz = 300;
        const auto demo = makeRailSynth(sys, sc, rate);
        RailReceiver rx(sys);
        rx.setSignalOffset(-tuneOffsetAt(m, rate)); rx.setCenterHz(m.defMhz * 1e6 + tuneOffsetAt(m, rate)); rx.configure(rate);
        std::vector<cf32> x(size_t(rate / 10));
        float peak = 0;
        const auto play = [&](int tenths) { for (int i = 0; i < tenths; i++) { demo->generate(x.data(), x.size()); for (auto& v : x) peak = std::max(peak, std::abs(v)); rx.feed(x.data(), x.size()); } };
        play(80);
        RailTelemetry t; rx.telemetry(t, 0);
        const size_t packets = atcs ? t.atcs.size() : t.ptc.size(), units = atcs ? t.atcsWaysides.size() : t.ptcWaysides.size();
        printf("demo %s at %.0f: %zu packets, %zu units\n", m.id, rate, packets, units);
        CHECK(peak < 0.9f && t.state == 2 && t.dataValid && t.blocksBad == 0 && std::fabs(t.cfoHz - 300) < 300, "demo %s at %.0f: peak %.2f state %d bad %llu", m.id, rate, peak, t.state, (unsigned long long)t.blocksBad);
        if (rate > 2e6) CHECK(packets == (atcs ? 16u : 14u) && units == (atcs ? 3u : 2u) && (atcs || t.ptcRadios.size() == 1), "demo %s: %zu packets, %zu units", m.id, packets, units);
        else CHECK(packets >= 2 && units >= 1, "demo %s at %.0f: %zu packets, %zu units", m.id, rate, packets, units);
        // a retune keeps the lists, and the times and numbers go on; saving and loading gives the same lists
        const double last = atcs ? t.atcs[0].timeSec : t.ptc[0].timeSec;
        rx.reset(); rx.setCenterHz(m.defMhz * 1e6 + tuneOffsetAt(m, rate) + 200);
        rx.telemetry(t, 0);
        CHECK((atcs ? t.atcs.size() : t.ptc.size()) == packets && !t.dataValid, "the lists are gone after a retune");
        RailReceiver other(sys);
        CHECK(other.loadResults(rx.saveResults()), "load");
        RailTelemetry o; other.telemetry(o, 0);
        CHECK(o.atcs.size() == t.atcs.size() && o.ptc.size() == t.ptc.size() && o.ptcWaysides.size() == t.ptcWaysides.size() && (atcs ? o.atcs[0].datagram == t.atcs[0].datagram : o.ptc[0].payload == t.ptc[0].payload), "saved lists");
        play(40);
        rx.telemetry(t, 0);
        CHECK((atcs ? t.atcs.size() : t.ptc.size()) > packets && (atcs ? t.atcs[0].timeSec : t.ptc[0].timeSec) > last && (atcs ? t.atcs[0].id > t.atcs[1].id : t.ptc[0].id > t.ptc[1].id), "%s at %.0f: %zu packets after a retune, had %zu, times %.3f and %.3f", m.id, rate, atcs ? t.atcs.size() : t.ptc.size(), packets, last, atcs ? t.atcs[0].timeSec : t.ptc[0].timeSec);
        rx.clearResults(); rx.telemetry(t, 0);
        CHECK(t.atcs.empty() && t.ptc.empty() && rx.saveResults().empty(), "Clear");
    }
    for (int snr = 6; snr <= 14; snr++) {   // ATCS: SNR in 12.5 kHz; PTC: Es/N0
        int a = 0, h = 0, f = 0; const double q = std::pow(10, -snr / 10.0);
        for (unsigned k = 0; k < 20; k++) {
            auto x = noise(size_t(R * 0.2), q * R / 12500, 100 + k); add(x, fsk(atcsBits(ga), R, 7500, 2000), 8000); a += okA(run(System::Atcs, R, A, x), ga);
            for (int baud : {8000, 16000}) { auto y = noise(size_t(R * 0.2), q * R / baud, 200 + k); add(y, psk(ptcBits(0x31, status, false), R, -12500, baud), 8000); (baud == 8000 ? h : f) += okP(run(System::Ptc, R, P, y), 0x31); }
        }
        printf("%2d dB: ATCS %2d/20  PTC half %2d/20 full %2d/20\n", snr, a, h, f);
        if (snr == 13) CHECK(a >= 19 && h >= 19 && f >= 19, "sensitivity");
    }
    return testSummary("rail");
}
