// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// ATCS and PTC receivers on signals made here (the product has no transmitter for them): noise, frequency and clock errors, polarity, several
// stations, noise alone, block sizes, packets that are cut off. The signals follow the same description as the receiver, no recording is used.
#include "dect2/rail/rail_rx.h"
#include "dect2/common/crc.h"
#include "dect2/dsp/rrc.h"
#include "../common/test_util.h"
#include <algorithm>
#include <cmath>
#include <ctime>
#include <random>
using namespace dect2;
using namespace dect2::rail;
using Bytes = std::vector<uint8_t>;
static const double kTau = 6.283185307179586;

static unsigned gfMul(unsigned a, unsigned b, int bits, unsigned poly) {
    unsigned r = 0;
    for (; b; b >>= 1) { if (b & 1) r ^= a; a <<= 1; if (a >> bits) a ^= poly; }
    return r;
}
// four check symbols by long division; gen: the generator without its leading 1
static Bytes check4(const Bytes& d, const unsigned (&gen)[4], int bits, unsigned poly) {
    Bytes r(4, 0);
    for (uint8_t v : d) { const unsigned f = v ^ r[0]; for (int i = 0; i < 4; i++) r[i] = uint8_t((i < 3 ? r[i + 1] : 0) ^ gfMul(f, gen[i], bits, poly)); }
    return r;
}
static void add(std::vector<cf32>& x, const std::vector<cf32>& s, size_t at) { for (size_t i = 0; i < s.size() && at + i < x.size(); i++) x[at + i] += s[i]; }
static std::vector<cf32> noise(size_t n, double power, unsigned seed) {
    std::mt19937 g(seed); std::normal_distribution<float> d(0, float(std::sqrt(power / 2)));
    std::vector<cf32> x(n); for (auto& v : x) v = {d(g), d(g)};
    return x;
}

static Bytes atcsDatagram(const std::string& to, const std::string& from, int label, const Bytes& data) {
    Bytes g{0xA9, 1, 2, 4, 0, uint8_t(from.size() << 4 | to.size())};
    std::string d = to + from; if (d.size() & 1) d += ':';
    for (size_t i = 0; i < d.size(); i += 2) { auto n = [](char c) { return c == '0' ? 10 : c == ':' ? 0 : c - '0'; }; g.push_back(uint8_t(n(d[i]) << 4 | n(d[i + 1]))); }
    for (int v : {0, 14, 2, 2, label >> 8, label & 255, 1}) g.push_back(uint8_t(v));
    g.insert(g.end(), data.begin(), data.end());
    return g;
}
static Bytes atcsBits(const Bytes& g) {
    const size_t bits = (g.size() + 7) * 8, blocks = (bits + 59) / 60;
    Bytes o{5, uint8_t(blocks * 60 - bits), uint8_t(blocks)};
    const auto seal = [&](size_t from) { const unsigned c = crc::crc16X25(&o[from], o.size() - from); o.push_back(uint8_t(c)); o.push_back(uint8_t(c >> 8)); };
    seal(0); o.insert(o.end(), g.begin(), g.end()); seal(5);
    o.resize(o.size() + 8, 0);
    static const int off[16] = {0x1C, 0x12, 0x13, 0x0E, 0x1F, 0x06, 0x16, 0x1C, 0x16, 0x1C, 0x16, 0x1C, 0x01, 0x06, 0x1C, 0x0C};
    Bytes air; for (int i = 0; i < 40; i++) air.push_back(!(i & 1));
    for (int i = 39; i >= 0; i--) air.push_back(0x07092A446FULL >> i & 1);
    for (size_t b = 0; b < blocks; b++) {
        Bytes c(12, 0);
        for (size_t i = 0; i < 60; i++) { const size_t k = b * 60 + i; c[i / 5] = uint8_t(c[i / 5] | (o[k / 8] >> k % 8 & 1) << i % 5); }
        const Bytes r = check4(c, {0x0A, 0x1D, 0x0A, 0x01}, 5, 0x25);
        c.insert(c.end(), r.begin(), r.end());
        for (int i = 0, n = 0; i < 85; i++) { if (i % 16 == 15) { air.push_back(1); continue; } air.push_back((c[n / 5] ^ off[15 - n / 5]) >> n % 5 & 1); n++; }
    }
    return air;
}
static std::vector<cf32> fsk(const Bytes& bits, double rate, double hz, double dev, double ppm = 0) {
    const double spb = rate / (4800 * (1 + ppm * 1e-6)); double ph = 0;
    std::vector<cf32> x(size_t(double(bits.size()) * spb));
    for (size_t i = 0; i < x.size(); i++) { ph += kTau * (hz + (bits[std::min(bits.size() - 1, size_t(double(i) / spb))] ? -dev : dev)) / rate; x[i] = std::polar(1.f, float(std::remainder(ph, kTau))); }
    return x;
}

static Bytes ptcBits(int type, Bytes d, bool inverted) {
    const unsigned c = crc::lsbBytes<0xA001>(d.data(), d.size(), 0); d.push_back(uint8_t(c)); d.push_back(uint8_t(c >> 8));
    uint32_t h = uint32_t(d.size()) << 15 | 1u << 11 | uint32_t(type) << 3, r = h;
    for (int b = 23; b >= 3; b--) if (r >> b & 1) r ^= 0xBu << (b - 3);
    h |= r;
    Bytes bits; for (int i = 63; i >= 0; i--) bits.push_back(0xF337EEB637660672ULL >> i & 1);
    unsigned s = h & 63;
    for (int i = 23; i >= 0; i--) { s = (s << 1 | (h >> i & 1)) & 127; bits.push_back(__builtin_parity(s & 0x6D)); bits.push_back(__builtin_parity(s & 0x4F)); }
    std::vector<Bytes> blocks;
    for (size_t b = 0; b <= d.size() / 12; b++) {
        Bytes k(d.begin() + long(12 * b), d.begin() + long(std::min(d.size(), 12 * b + 12)));
        const Bytes p = check4(k, {15, 54, 120, 64}, 8, 0x11D); k.insert(k.end(), p.begin(), p.end()); blocks.push_back(k);
    }
    for (size_t i = 0; i < 16; i++) for (auto& b : blocks) if (i < b.size()) for (int k = 7; k >= 0; k--) bits.push_back(b[i] >> k & 1);
    if (inverted) for (size_t i = 0; i < bits.size(); i += 2) bits[i] ^= 1;
    return bits;
}
static std::vector<cf32> psk(const Bytes& bits, double rate, double hz, int baud, double ppm = 0) {
    const double sps = rate / (baud * (1 + ppm * 1e-6)), lead = 5 * sps;
    std::vector<cf32> x(size_t(double(bits.size() / 2) * sps + 2 * lead));
    double ph = 0;
    for (size_t k = 0; k < bits.size() / 2; k++) {
        ph += (bits[2 * k + 1] ? 3 : 1) * (bits[2 * k] ? -1 : 1) * kTau / 8;
        const cf32 a = std::polar(1.f, float(ph)); const double c = lead + double(k) * sps;
        for (size_t i = size_t(c - 5 * sps + 1); double(i) < c + 5 * sps && i < x.size(); i++) x[i] += a * float(dsp::rrc((double(i) - c) / sps, 0.5));
    }
    for (size_t i = 0; i < x.size(); i++) x[i] *= std::polar(1.f, float(std::remainder(kTau * hz * double(i) / rate, kTau)));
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
    Bytes status{0xBA, 0xC0, 0, 0, 1, 0x86, 0x23, 0x42, 0xAA, 0x5A, 1, 2, 3, 4};
    { uint64_t u = 802012345678ULL; for (int i = 4; i >= 0; i--, u >>= 8) status[size_t(i)] = uint8_t(u); }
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
