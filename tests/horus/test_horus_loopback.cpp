// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Project Horus loopback: the generator into the receiver with noise, a frequency offset and a symbol-rate error, for Horus Binary
// v2 and v1 and RTTY at 50 / 100 / 300 baud; prints the share of packets decoded against the SNR (in 3 kHz) and checks the floor
// at the SNRs where the modes must work. "--sweep" prints a finer table. Sound-card rate (48 kHz) so the test stays quick.
#include "dect2/horus/horus_gen.h"
#include "dect2/horus/horus_rx.h"
#include "dect2/horus/horus_v3.h"
#include "../common/test_util.h"
#include "../../core/src/horus/horus_modem.h"
#include <cmath>
#include <cstring>
#include <random>
#include <set>
#include <string>
using namespace dect2;
using namespace dect2::horus;

namespace {
// seconds per packet as the generator counts them for the simulated flight
double sppFor(int what) {
    if (what <= 1) return (8 + frameBytes(what == 1 ? kV1Bytes : kV2Bytes)) * 4.0 / 100 + 1.0;
    const int baud = what == 3 ? 300 : what == 4 ? 50 : 100, bits = what == 3 ? 8 : 7;
    return 75.0 * (bits + 3) / baud + 0.8;
}
// how many packets of a kind end inside T seconds (the generator's timing)
int expected(int what, double T) {
    if (what <= 1) {
        const double per = (8 + frameBytes(what == 1 ? kV1Bytes : kV2Bytes)) * 4.0 / 100 + 1.0;
        const double air = per - 1.0;
        return T < air ? 0 : (int)std::floor((T - air) / per) + 1;
    }
    const int baud = what == 3 ? 300 : what == 4 ? 50 : 100, bits = what == 3 ? 8 : 7;
    const double spp = 75.0 * (bits + 3) / baud + 0.8;
    double t = 0; int k = 0;
    for (;; k++) {
        const std::string s = buildSentence(simPacket(0, k, spp)) + "\n";
        const double end = t + 0.5 + s.size() * (bits + 3) / (double)baud;
        if (end > T) break;
        t = end + 0.3;
    }
    return k;
}

struct Run { int got = 0, want = 0, wrong = 0; float snr = 0; };

Run run(int what, double snrDb, double cfo, double ppm, bool mirror, double seconds, unsigned seed, double rate = 48000) {
    SynthConfig sc;
    sc.snrDb = snrDb; sc.cfoHz = cfo; sc.modeOpt[0] = what; sc.modeOpt[2] = mirror ? 1 : 0; sc.modeOpt[3] = (int)seed; sc.modeVal[0] = ppm;
    auto g = makeHorusSynth(sc, rate);
    HorusReceiver rx;
    rx.configure(rate);
    rx.setSignalOffset(synthDialHz(rate));
    rx.setWideSearch(false);
    std::vector<cf32> buf(4800);
    const size_t total = (size_t)(seconds * rate);
    for (size_t done = 0; done < total; done += buf.size()) { g->generate(buf.data(), buf.size()); rx.feed(buf.data(), buf.size()); }
    HorusTelemetry t;
    rx.telemetry(t, 0);
    Run r;
    std::set<uint32_t> seqs;
    float snrSum = 0;
    const int kind = what <= 1 ? (what == 1 ? 1 : 2) : 0;
    for (const auto& p : t.packets) {
        const Packet ref = simPacket(kind, (int)p.seq - 100, sppFor(what));
        const bool ok = p.kind == kind && p.seq >= 100 && std::fabs(p.lat - ref.lat) < 0.01 && std::fabs(p.lon - ref.lon) < 0.01 && p.callsign == ref.callsign;
        if (!ok) { r.wrong++; continue; }
        if (seqs.insert(p.seq).second) snrSum += p.snrDb;
    }
    r.got = (int)seqs.size(); r.want = expected(what, seconds);
    r.snr = r.got ? snrSum / r.got : 0;
    return r;
}
const char* name(int w) { static const char* n[] = {"Binary v2", "Binary v1", "RTTY 100 7N2", "RTTY 300 8N2", "RTTY 50 7N2"}; return n[w]; }
} // namespace

int main(int argc, char** argv) {
    const bool sweep = argc > 1 && !std::strcmp(argv[1], "--sweep");
    {
        const double peaks[] = {-300, 0, 300, 600, 918.75};
        const float levels[] = {19.5f, 20, 20, 20, 20};
        double tones[4] = {};
        CHECK(selectFourTones(peaks, levels, 5, tones) && tones[0] == 0 && tones[3] == 918.75,
              "a weaker, more evenly spaced spur cannot displace the strongest four");
    }
    // Two heavily corrected v2 frames must be delivered in order without waiting for more symbols.
    {
        Deframer def;
        Tables tables;
        std::vector<Packet> out;
        for (int seq : {0, 1}) {
            const auto packet = simPacket(2, seq, 4.0);
            auto bits = airBits(buildBinary(packet, 2));
            // Flip one or two data bits per full Golay word before interleaving (27 total).
            for (int i = 0; i < 27; i++) {
                const unsigned dataBit = (i % 21) * 12 + i / 21;
                const unsigned wireBit = ((dataBit ^ 7u) * 389) % (63 * 8);
                bits[80 + (wireBit ^ 7u)] ^= 1u;
            }
            for (size_t i = 0; i < bits.size(); i += 2) {
                const int sym = 2 * bits[i] + bits[i + 1];
                float energy[4] = {};
                energy[sym] = 1;
                def.push(sym, energy, tables, 100, out);
            }
            CHECK(out.size() == (size_t)seq + 1 && out.back().seq == packet.seq && out.back().corrected == 27,
                  "immediate weak v2 packet %d", seq);
        }
    }
    // Sparse but valid v2 telemetry can resemble the padding in a longer frame.
    for (int errors : {9, 27}) {
        std::vector<uint8_t> payload(32);
        if (errors == 9) payload[29] = 2;
        const auto crc = crc16(payload.data(), 30);
        payload[30] = uint8_t(crc);
        payload[31] = uint8_t(crc >> 8);
        auto bits = airBits(payload);
        auto flip = [&](unsigned i) { bits[80 + ((i * 389 % 504) ^ 7u)] ^= 1u; };
        if (errors == 9) {
            for (unsigned i : {0, 2, 233, 241, 242, 476, 485, 488, 493}) flip(i);
        } else {
            for (unsigned i : {0, 2, 5, 8, 10, 16, 24, 27, 29, 32, 33, 35, 49, 52, 54, 65, 66, 68, 74, 76, 77,
                               242, 472, 483, 488, 493, 494}) flip(i);
        }
        Deframer def;
        Tables tables;
        std::vector<Packet> out;
        for (size_t i = 0; i < bits.size(); i += 2) {
            const int sym = 2 * bits[i] + bits[i + 1];
            float energy[4] = {};
            energy[sym] = 1;
            def.push(sym, energy, tables, 100, out);
        }
        CHECK(out.size() == 1 && out[0].raw == payload && out[0].corrected == errors, "recover sparse weak v2 with %d errors", errors);
    }
    // Distribute 48 or 49 errors across the 32 complete words of a v3-48 frame.
    for (int errors : {48, 49}) {
        Packet p = simPacket(3, 123, 4.0);
        p.callsign = "VK3FUR";
        const auto payload = buildV3(p, 48);
        auto bits = airBits(payload);
        const int body = frameBytes(48) - 2;
        for (int i = 0; i < errors; ++i) {
            const int data = (i % 32) * 12 + i / 32;
            const int wire = ((data ^ 7) * interleaverStep(body)) % (body * 8);
            bits[80 + (wire ^ 7)] ^= 1u;
        }
        Deframer def;
        Tables tables;
        std::vector<Packet> out;
        for (size_t i = 0; i < bits.size(); i += 2) {
            const int sym = 2 * bits[i] + bits[i + 1];
            float energy[4] = {};
            energy[sym] = 1;
            def.push(sym, energy, tables, 100, out);
        }
        CHECK(out.size() == 1 && out[0].seq == p.seq && out[0].corrected == errors, "recover v3-48 with %d errors", errors);
    }
    // A right CRC with old bytes in the padding, or with filler for the time and position: a real frame, also a damaged one.
    for (int kind : {3, 2}) for (int errors : {0, 20}) {
        Packet p = simPacket(kind, 321, 4.0);
        p.callsign = "VK3FUR";
        auto payload = kind == 3 ? buildV3(p, 48) : buildBinary(p, 2);
        if (kind == 3) {
            for (size_t i = 40; i < payload.size(); i++) payload[i] = (uint8_t)(0x5A + i);
            const auto crc = crc16(payload.data() + 2, payload.size() - 2);
            payload[0] = uint8_t(crc); payload[1] = uint8_t(crc >> 8);
        } else {
            for (size_t i = 4; i < 7; i++) payload[i] = 0xFF;
            const auto crc = crc16(payload.data(), 30);
            payload[30] = uint8_t(crc); payload[31] = uint8_t(crc >> 8);
        }
        auto bits = airBits(payload);
        const int n = (int)payload.size(), body = frameBytes(n) - 2;
        for (int i = 0; i < errors; i++) {
            const int wire = (((i * 12) ^ 7) * interleaverStep(body)) % (body * 8);
            bits[80 + (size_t)(wire ^ 7)] ^= 1u;
        }
        Deframer def;
        Tables tables;
        std::vector<Packet> out;
        for (size_t i = 0; i < bits.size() + 2000; i += 2) {
            const int sym = i < bits.size() ? 2 * bits[i] + bits[i + 1] : 0;
            float energy[4] = {};
            energy[sym] = 1;
            def.push(sym, energy, tables, 100, out);
        }
        CHECK(out.size() == 1 && out[0].kind == kind && out[0].seq == (p.seq & 0xFFFFu) && out[0].corrected == errors,
              "v%d with odd contents and %d errors: %zu packets", kind, errors, out.size());
    }
    // decode share against SNR, with 1.2 kHz frequency error and 1000 ppm clock error
    const std::vector<double> snrs = sweep ? std::vector<double>{-7, -6, -5, -4, -3, -2, -1, 0, 1, 2, 3, 4, 6, 10, 20} : std::vector<double>{-6, -3, 0, 3, 6, 10, 20};
    printf("decoded packets (%%) against SNR in 3 kHz, offset +1.2 kHz, clock +1000 ppm\n%-14s", "");
    for (double s : snrs) printf("%7.0f", s);
    printf("\n");
    for (int w = 0; w < 5; w++) {
        printf("%-14s", name(w));
        for (double s : snrs) {
            if (!sweep && s < 0 && w >= 2) { printf("%7s", "-"); continue; }
            const double secs = sweep ? 200 : w == 4 ? 60 : 40;
            const Run r = run(w, s, 1200, 1000, false, secs, 3 + (unsigned)w);
            printf("%6.0f%%", r.want ? 100.0 * r.got / r.want : 0.0);
            if (sweep && r.got) printf("(%+.0f)", r.snr);
            fflush(stdout);
            CHECK(r.wrong == 0, "%s at %.0f dB: %d packets with wrong content passed the CRC", name(w), s, r.wrong);
            // where each mode must work (measured on this generator; the margins leave room for the noise draw)
            // (measured: binary about 50 % at -7 dB and 92 % at -6 dB; RTTY 50 % at about -4.5 / -1.5 / +3.5 dB for 50 / 100 / 300 baud)
            if (w <= 1 && s >= -3) CHECK(r.got >= r.want - 1, "%s at %.0f dB: %d of %d", name(w), s, r.got, r.want);
            if ((w == 2 || w == 4) && s >= 3) CHECK(r.got >= r.want - 1, "%s at %.0f dB: %d of %d", name(w), s, r.got, r.want);
            if (w == 3 && s >= 10) CHECK(r.got >= r.want - 1, "%s at %.0f dB: %d of %d", name(w), s, r.got, r.want);
            if (w <= 1 && s == 20) CHECK(std::fabs(r.snr - 20) < 6, "%s SNR estimate %.1f dB at 20 dB", name(w), r.snr);
        }
        printf("\n");
    }
    // impairments: a mirrored spectrum (LSB), a far offset, a large clock error, another tone spacing
    {
        const Run m = run(0, 10, -800, 0, true, 30, 21);
        CHECK(m.got >= m.want - 1 && m.want >= 6, "v2 mirrored: %d of %d", m.got, m.want);
        const Run o = run(0, 10, 3000, 0, false, 30, 22);
        CHECK(o.got >= o.want - 1, "v2 at +3 kHz: %d of %d", o.got, o.want);
        const Run c = run(1, 10, 0, -3000, false, 30, 23);
        CHECK(c.got >= c.want - 1, "v1 at -3000 ppm: %d of %d", c.got, c.want);
        const Run r = run(3, 15, 500, 2000, true, 30, 24);
        CHECK(r.got >= r.want - 1, "RTTY 300 mirrored, +2000 ppm: %d of %d", r.got, r.want);
    }
    // Single frames with a pause, each on another frequency (a cooling transmitter, a dial that was moved), alone and after a second of
    // wide FSK on the same channel, as a balloon that also sends CATS: the first frame on a new frequency must decode too (#835)
    for (int cats = 0; cats < 2; cats++) {
        constexpr double kRate = 48000;
        std::mt19937 rng(7);
        std::normal_distribution<float> noise(0, (float)(0.1 * std::sqrt(kRate / (2 * 3000 * 10.0))));   // 10 dB in 3 kHz
        HorusReceiver rx; rx.configure(kRate); rx.setSignalOffset(0);
        std::vector<cf32> buf;
        double ph = 0;
        auto put = [&](double hz, double secs, float amp) {
            for (int64_t i = std::llround(secs * kRate); i > 0; i--) {
                ph = std::remainder(ph + 2 * 3.14159265358979 * hz / kRate, 2 * 3.14159265358979);
                const float re = amp * (float)std::cos(ph) + noise(rng);
                buf.push_back(cf32(re, amp * (float)std::sin(ph) + noise(rng)));
                if (buf.size() == 4800) { rx.feed(buf.data(), buf.size()); buf.clear(); }
            }
        };
        const double centre[5] = {1500, 1710, 1440, 2100, 1300};
        for (int k = 0; k < 5; k++) {
            put(0, 5, 0);
            if (cats) { for (int i = 0; i < 9600; i++) put(centre[k] + ((rng() & 1) ? 2400 : -2400), 1 / 9600.0, 0.1f); put(0, 1, 0); }
            const auto bits = airBits(buildBinary(simPacket(2, k, 10), 2, nullptr));
            for (size_t i = 0; i + 1 < bits.size(); i += 2) put(centre[k] + (bits[i] * 2 + bits[i + 1] - 1.5) * 270, 0.01, 0.1f);
        }
        put(0, 2, 0);
        HorusTelemetry t; rx.telemetry(t, 0);
        CHECK(t.packets.size() == 5, "single frames on moving frequencies%s: %zu of 5", cats ? " after wide FSK" : "", t.packets.size());
        for (const auto& q : t.packets) CHECK(std::fabs(q.offsetHz - centre[q.seq % 5]) < 40, "frame %u at %.0f Hz", q.seq, q.offsetHz);
    }
    // #835: non-0x1B preamble (16-bit UW '$$' detection) + strong adjacent CW spur inside +-4 kHz channel
    {
        const double rate = 48000.0, spacing = 270.0;
        const int baud = 100;
        const double symLen = rate / baud;
        constexpr double kPi = 3.14159265358979323846;
        Packet p = simPacket(2, 7, 4.0);
        const auto pl = buildBinary(p, 2);
        const auto frame = encodeFrame(pl.data(), (int)pl.size());
        std::vector<uint8_t> air;
        air.reserve(8 + frame.size());
        for (int i = 0; i < 8; i++) air.push_back(0x55);   // non-0x1B preamble: only 16-bit UW 0x2424 precedes the frame
        air.insert(air.end(), frame.begin(), frame.end());
        std::vector<int> syms;
        for (uint8_t b : air) for (int k = 6; k >= 0; k -= 2) syms.push_back(int((unsigned(b) >> unsigned(k)) & 3u));
        for (int i = 0; i < baud; i++) syms.push_back(-1);

        HorusReceiver rx;
        rx.configure(rate);
        rx.setSignalOffset(0.0);
        rx.setWideSearch(false);
        double ph = 0, spPh = 0;
        std::vector<cf32> buf(4800);
        size_t pos = 0;
        for (int rep = 0; rep < 3; rep++) {
            for (int sym : syms) {
                const int ns = (int)std::lround(symLen);
                const double f = sym >= 0 ? (sym - 1.5) * spacing : 0.0;
                for (int i = 0; i < ns; i++) {
                    cf32 s(0.f, 0.f);
                    if (sym >= 0) {
                        ph = std::remainder(ph + 2 * kPi * f / rate, 2 * kPi);
                        s += cf32((float)(0.25 * std::cos(ph)), (float)(0.25 * std::sin(ph)));
                    }
                    // Strong unrelated CW spur at +3000 Hz (stronger than each 4FSK tone) inside the +-4 kHz channel
                    spPh = std::remainder(spPh + 2 * kPi * 3000.0 / rate, 2 * kPi);
                    s += cf32((float)(0.35 * std::cos(spPh)), (float)(0.35 * std::sin(spPh)));
                    buf[pos++] = s;
                    if (pos == buf.size()) { rx.feed(buf.data(), pos); pos = 0; }
                }
            }
        }
        if (pos > 0) rx.feed(buf.data(), pos);
        HorusTelemetry tel;
        rx.telemetry(tel, 0);
        bool allGood = !tel.packets.empty();
        for (const auto& pk : tel.packets) if (pk.seq != p.seq || pk.kind != 2) allGood = false;
        CHECK(allGood, "non-0x1B preamble + strong +3 kHz spur: decoded %zu packets", tel.packets.size());
    }
    // #835: wide tone spacing (1200 Hz) must not be rejected by tone comb search, and a clean v3-128 frame must not emit spurious v1/v2 collisions
    {
        SynthConfig sc; sc.snrDb = 20; sc.modeOpt[0] = 0; sc.modeOpt[1] = 1200; sc.modeOpt[3] = 3;
        auto g = makeHorusSynth(sc, 48000);
        HorusReceiver rx; rx.configure(48000); rx.setSignalOffset(synthDialHz(48000)); rx.setWideSearch(false);
        std::vector<cf32> buf(4800);
        for (size_t done = 0; done < (size_t)(25 * 48000); done += buf.size()) { g->generate(buf.data(), buf.size()); rx.feed(buf.data(), buf.size()); }
        HorusTelemetry tel; rx.telemetry(tel, 0);
        CHECK(tel.packets.size() >= 4, "wide 1200 Hz 4FSK spacing decoded %zu packets", tel.packets.size());
    }
    {
        // Regressions for spurious v1/v2/v3-64 CRC collisions & preemption inside clean v3-128 frames (#835)
        const double rate = 48000.0, spacing = 270.0;
        constexpr double kPi = 3.14159265358979323846;
        for (int idx : {68, 8887, 71774}) {
            Packet p = simPacket(3, idx, 4.0);
            p.callsign = "VK3FUR";
            const auto pl = buildV3(p, 128);
            const auto bits = airBits(pl);
            HorusReceiver rx; rx.configure(rate); rx.setSignalOffset(0.0); rx.setWideSearch(false);
            double ph = 0;
            std::vector<cf32> buf(4800); size_t pos = 0;
            for (int rep = 0; rep < 2; rep++) {
                for (size_t i = 0; i + 1 < bits.size(); i += 2) {
                    const int sym = bits[i] * 2 + bits[i + 1];
                    const double f = (sym - 1.5) * spacing;
                    for (int k = 0; k < 480; k++) {
                        ph = std::remainder(ph + 2 * kPi * f / rate, 2 * kPi);
                        buf[pos++] = cf32((float)(0.25 * std::cos(ph)), (float)(0.25 * std::sin(ph)));
                        if (pos == buf.size()) { rx.feed(buf.data(), pos); pos = 0; }
                    }
                }
                for (int k = 0; k < 48000; k++) { buf[pos++] = cf32(0, 0); if (pos == buf.size()) { rx.feed(buf.data(), pos); pos = 0; } }
            }
            if (pos > 0) rx.feed(buf.data(), pos);
            HorusTelemetry tel; rx.telemetry(tel, 0);
            CHECK(tel.packets.size() == 1 && tel.packets[0].kind == 3 && tel.packets[0].seq == (p.seq & 0xFFFFu) && tel.packets[0].callsign == p.callsign,
                  "clean v3-128 idx=%d emits exactly 1 v3 packet (got %zu)", idx, tel.packets.size());
        }
        // Damaged v3-128 frame (4 uncorrectable flips in the tail) must NOT emit a spurious 64B packet (#835)
        {
            Packet p = simPacket(3, 8887, 4.0);
            p.callsign = "VK3FUR";
            const auto pl = buildV3(p, 128);
            auto bits = airBits(pl);
            for (int off : {1413, 1690, 1216, 1317}) bits[80 + (size_t)off] ^= 1u;
            HorusReceiver rx; rx.configure(rate); rx.setSignalOffset(0.0); rx.setWideSearch(false);
            double ph = 0;
            std::vector<cf32> buf(4800); size_t pos = 0;
            for (int rep = 0; rep < 2; rep++) {
                for (size_t i = 0; i + 1 < bits.size(); i += 2) {
                    const int sym = bits[i] * 2 + bits[i + 1];
                    const double f = (sym - 1.5) * spacing;
                    for (int k = 0; k < 480; k++) {
                        ph = std::remainder(ph + 2 * kPi * f / rate, 2 * kPi);
                        buf[pos++] = cf32((float)(0.25 * std::cos(ph)), (float)(0.25 * std::sin(ph)));
                        if (pos == buf.size()) { rx.feed(buf.data(), pos); pos = 0; }
                    }
                }
                for (int k = 0; k < 48000; k++) { buf[pos++] = cf32(0, 0); if (pos == buf.size()) { rx.feed(buf.data(), pos); pos = 0; } }
            }
            if (pos > 0) rx.feed(buf.data(), pos);
            HorusTelemetry tel; rx.telemetry(tel, 0);
            CHECK(tel.packets.empty(), "damaged v3-128 idx=8887 emits 0 spurious packets (got %zu)", tel.packets.size());
        }
    }
    // noise only: nothing decodes
    {
        SynthConfig sc; sc.snrDb = -40; sc.modeOpt[3] = 5;
        auto g = makeHorusSynth(sc, 48000);
        HorusReceiver rx; rx.configure(48000); rx.setSignalOffset(0);
        std::vector<cf32> buf(4800);
        for (int i = 0; i < 300; i++) { g->generate(buf.data(), buf.size()); rx.feed(buf.data(), buf.size()); }
        HorusTelemetry t; rx.telemetry(t, 0);
        CHECK(t.packets.empty(), "noise: %zu packets", t.packets.size());
    }
    return testSummary("test_horus_loopback");
}
