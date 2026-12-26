// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Chinese GTH radiosondes (HT03G-1U / GTH3 / GTH6), simulated frames only (no recording was available): the frame round trip with every field, the
// decoder on a symbol stream with bit errors in the preamble, inverted polarity and garbage before it, rejection of a damaged CRC, an all-zero frame
// and a CF-06-AH marker, and the whole receiver on the simulated signal.
#include "dect2/sonde/sonde_testkit.h"
#include "dect2/sonde/sonde_bits.h"
#include <cmath>
#include <ctime>
using namespace dect2;
using namespace dect2::sondetest;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)

static SondeTruth truth() {
    SondeTruth t;
    t.lat = 28.5801; t.lon = 115.8946; t.altM = 2995.6; t.hSpeed = 11.3; t.headingDeg = 206.9; t.vSpeed = 4.7;
    t.unixTime = (double)(time(nullptr) - 30); t.tempC = -12.34; t.humidity = 45.5; t.pressureHpa = 712.3;
    return t;
}

// CF-06-AH generator (test only), written from the layout the decoder reads: marker AA AA at bytes 10-11, base 100 serial digits at 12-15, GPS
// time of week (ms) at 16-19, int32 position and altitude, int16 velocities at 32-37 (up sent reversed), counter at 50, first CRC-16 over 12-51
// stored big endian at 52-53, then 6 Reed-Solomon bytes at 54-59. The CRC and the parity are separate loops here, so the test does not reuse the
// decoder's functions.
static uint16_t crc16Ref(const uint8_t* d, int n) {
    uint16_t r = 0;
    for (int i = 0; i < n; i++) {
        r ^= (uint16_t)(d[i] << 8);
        for (int b = 0; b < 8; b++) r = (r & 0x8000) ? (uint16_t)((r << 1) ^ 0x1021) : (uint16_t)(r << 1);
    }
    return r;
}

// RS(255,249) over GF(256) / 0x11D with the roots alpha^1 .. alpha^6 (zilog80's RS_CF06): the remainder of data(x) x^6 by the generator
static uint8_t gfMul(uint8_t a, uint8_t b) {
    uint8_t r = 0;
    while (b) { if (b & 1) r ^= a; a = (uint8_t)((a << 1) ^ ((a & 0x80) ? 0x1D : 0)); b >>= 1; }
    return r;
}
static void cf06Parity(std::vector<uint8_t>& f) {
    uint8_t g[7] = {1, 0, 0, 0, 0, 0, 0}, root = 1;   // highest degree first
    for (int i = 0; i < 6; i++) { root = gfMul(root, 2); for (int j = i + 1; j > 0; j--) g[j] ^= gfMul(g[j - 1], root); }
    uint8_t r[6] = {0, 0, 0, 0, 0, 0};
    for (int i = 0; i < 42; i++) {
        const uint8_t lead = (uint8_t)(f[12 + i] ^ r[0]);
        for (int j = 0; j < 6; j++) r[j] = (uint8_t)((j < 5 ? r[j + 1] : 0) ^ gfMul(lead, g[j + 1]));
    }
    for (int j = 0; j < 6; j++) f[54 + j] = r[j];
}

static std::vector<uint8_t> cf06Frame(const SondeTruth& t, int frame, uint32_t sn) {
    std::vector<uint8_t> f(109, 0);
    for (int i = 0; i < 5; i++) f[i] = 0xAA;
    f[5] = 0x2D; f[6] = 0xD4; f[7] = 0x63;
    uint8_t* p = f.data() + 5;
    p[5] = 0xAA; p[6] = 0xAA;
    uint32_t s = sn;
    for (int j = 3; j >= 0; j--) { p[7 + j] = (uint8_t)(s % 100); s /= 100; }
    auto put = [&](int at, int n, int64_t v) { for (int i = 0; i < n; i++) p[at + i] = (uint8_t)((uint64_t)v >> (8 * i)); };
    const int64_t us = (int64_t)std::floor(t.unixTime);
    put(11, 4, ((us - 315964800 + 18) % 604800) * 1000);   // GPS time of week: GPS runs 18 s ahead of UTC
    put(15, 4, (int64_t)std::lround(t.lon * 1e7));
    put(19, 4, (int64_t)std::lround(t.lat * 1e7));
    put(23, 4, (int64_t)std::lround(t.altM * 1e3));
    const double hd = t.headingDeg * M_PI / 180.0;
    put(27, 2, (int64_t)std::lround(t.hSpeed * std::sin(hd) * 100));   // east
    put(29, 2, (int64_t)std::lround(t.hSpeed * std::cos(hd) * 100));   // north
    put(31, 2, (int64_t)std::lround(-t.vSpeed * 100));                  // up, reversed
    p[45] = (uint8_t)frame;
    const uint16_t c = crc16Ref(p + 7, 40);
    p[47] = (uint8_t)(c >> 8); p[48] = (uint8_t)(c & 0xFF);
    cf06Parity(f);
    return f;
}

int main() {
    const SondeTruth t = truth();
    const std::vector<uint8_t> f = gthFrameBytes(t, 2214, 0x26401483u);
    SondeFix o;
    CHECK(f.size() == 109 && gthParseFrame(f.data(), f.size(), o), "the round trip fails");
    CHECK(o.serial == "GTH-26401483" && o.frame == 2214, "serial %s frame %d", o.serial.c_str(), o.frame);
    CHECK(std::fabs(o.lat - t.lat) < 1e-4 && std::fabs(o.lon - t.lon) < 1e-4 && std::fabs(o.altM - t.altM) < 0.11, "position %.5f %.5f %.1f", o.lat, o.lon, o.altM);
    CHECK(std::fabs(o.hSpeed - t.hSpeed) < 0.02 && std::fabs(o.headingDeg - t.headingDeg) < 0.3 && std::fabs(o.vSpeed - t.vSpeed) < 0.02, "velocity %.2f %.1f %.2f", o.hSpeed, o.headingDeg, o.vSpeed);
    CHECK(o.hasTime && std::fabs(o.unixTime - t.unixTime) < 0.11, "time %.2f against %.2f", o.unixTime, t.unixTime);
    CHECK(o.hasTemp && std::fabs(o.tempC - t.tempC) < 0.01 && o.hasHumidity && std::fabs(o.humidity - t.humidity) < 0.01 && o.hasPressure && std::fabs(o.pressureHpa - t.pressureHpa) < 0.01, "PTU %.2f %.2f %.2f", o.tempC, o.humidity, o.pressureHpa);
    {   // a damaged byte, an all-zero frame and the CF-06-AH marker are refused
        auto g = f; g[40] ^= 0x10; SondeFix x;
        CHECK(!gthParseFrame(g.data(), g.size(), x), "a damaged frame was accepted");
        auto z = gthFrameBytes(truth(), 0, 0); SondeFix y;
        CHECK(!gthParseFrame(z.data(), z.size(), y), "a frame with serial 0 and counter 0 was accepted");
    }
    {   // CF-06-AH: the generator's frame decodes, up to 3 wrong bytes are repaired, 4 and a wrong first CRC are refused
        const std::vector<uint8_t> c = cf06Frame(t, 77, 12345678u);
        SondeFix v;
        CHECK(gthParseFrame(c.data(), c.size(), v), "the CF-06-AH frame was refused");
        CHECK(v.serial == "CF06-12345678" && v.frame == 77 && v.subtype == "CF-06AH", "CF-06-AH serial %s frame %d", v.serial.c_str(), v.frame);
        CHECK(std::fabs(v.lat - t.lat) < 1e-6 && std::fabs(v.lon - t.lon) < 1e-6 && std::fabs(v.altM - t.altM) < 0.002, "CF-06-AH position %.6f %.6f %.3f", v.lat, v.lon, v.altM);
        CHECK(std::fabs(v.hSpeed - t.hSpeed) < 0.02 && std::fabs(v.headingDeg - t.headingDeg) < 0.3 && std::fabs(v.vSpeed - t.vSpeed) < 0.02, "CF-06-AH velocity");
        CHECK(v.hasTime && std::fabs(v.unixTime - t.unixTime) < 0.01 && !v.hasTemp, "CF-06-AH time or PTU");
        // data bytes, a CRC byte and a parity byte wrong, up to the 3 the code repairs
        for (const auto& at : {std::vector<int>{20}, std::vector<int>{12, 33, 52}, std::vector<int>{16, 27, 59}}) {
            auto g = c; for (int i : at) g[(size_t)i] ^= 0x5A;
            SondeFix x;
            CHECK(gthParseFrame(g.data(), g.size(), x) && x.serial == "CF06-12345678" && std::fabs(x.lat - t.lat) < 1e-6 && std::fabs(x.altM - t.altM) < 0.002,
                  "CF-06-AH with %zu wrong bytes (first %d) was not repaired", at.size(), at[0]);
        }
        auto g = c; for (int i : {13, 20, 31, 44}) g[(size_t)i] ^= 0x5A;
        SondeFix x;
        CHECK(!gthParseFrame(g.data(), g.size(), x), "a CF-06-AH frame with 4 wrong bytes was accepted");
        auto k = c; k[47 + 5] ^= 0x01; cf06Parity(k); SondeFix y;   // a valid code word whose CRC is wrong
        CHECK(!gthParseFrame(k.data(), k.size(), y), "a CF-06-AH frame with a wrong CRC was accepted");
    }
    {   // CF-06-AH on the stream decoder: the same preamble and sync, 109 bytes, one frame out
        auto d = makeGthDecoder();
        const std::vector<uint8_t> c = cf06Frame(t, 78, 12345678u);
        std::vector<uint8_t> s;
        for (uint8_t b : c) for (int i = 0; i < 8; i++) s.push_back((b >> i) & 1);
        for (int i = 0; i < 8; i++) s.push_back((uint8_t)(i & 1));
        std::vector<SondeFix> out;
        d->push(s.data(), s.size(), 0.0, out);
        CHECK(out.size() == 1u && out[0].serial == "CF06-12345678" && out[0].frame == 78, "CF-06-AH stream: %zu frames", out.size());
    }
    // the decoder on a stream: garbage, two frames, the second inverted and with 2 wrong preamble bits
    for (int inv = 0; inv < 2; inv++) {
        auto d = makeGthDecoder();
        std::vector<uint8_t> s;
        for (int i = 0; i < 300; i++) s.push_back((uint8_t)((i * 7 + i / 3) & 1));
        std::vector<uint8_t> a = gthSymbols(t, 100, 0x26407413u), b = gthSymbols(t, 101, 0x26407413u);
        b[3] ^= 1; b[30] ^= 1;
        for (auto& v : b) v ^= (uint8_t)inv;
        s.insert(s.end(), a.begin(), a.end());
        for (int i = 0; i < 100; i++) s.push_back((uint8_t)(i & 1));
        s.insert(s.end(), b.begin(), b.end());
        std::vector<SondeFix> out;
        d->push(s.data(), s.size(), 0.0, out);
        CHECK(out.size() == 2u, "inv %d: %zu frames", inv, out.size());
        CHECK(!out.empty() && out[0].frame == 100 && out[0].serial == "GTH-26407413", "inv %d: first frame wrong", inv);
    }
    // the whole receiver
    for (double cfo : {0.0, 12000.0}) {
        SynthConfig c; c.mode = 15; c.snrDb = 30; c.modeOpt[0] = 1024; c.modeOpt[1] = 1; c.cfoHz = cfo;
        Result r = run(c, 8e6, 16);
        const SondeInfo* s = find(r.tel, "GTH-26407413");
        CHECK(s != nullptr, "cfo %.0f: nothing decoded", cfo);
        if (!s) continue;
        CHECK(s->framesOk >= 2 && s->framesBad == 0, "cfo %.0f: ok %llu bad %llu", cfo, (unsigned long long)s->framesOk, (unsigned long long)s->framesBad);
        CHECK(s->type == "GTH" && s->kind == SondeGth, "type %s", s->type.c_str());
        CHECK(s->hasPos && std::fabs(s->lat - 25.28) < 1.5, "position");
    }
    // regression (#214): real GTH6 transmissions have long zero-filled unused fields and unmodulated idle-carrier gaps between 1 Hz frames.
    // The 12-symbol extreme-midpoint slicer collapses toward the 0-bit rail during long zero runs, failing every frame; discriminator-mean slicing decodes all frames.
    {
        auto gthCrcRef = [](const uint8_t* d, int n) {
            uint32_t rem = 0;
            for (int i = 0; i < n; i++) {
                rem ^= d[i];
                for (int j = 0; j < 8; j++) rem = (rem & 1) ? (rem >> 1) ^ 0x8408u : (rem >> 1);
            }
            return (uint16_t)(rem & 0xFFFFu);
        };
        const double fs = 256000.0, baud = 2400.0, devHz = 2500.0, offHz = -1200.0;
        SondeReceiver rx;
        rx.setSynchronous(true);
        rx.setCenterMhz(403.0);
        rx.configure(fs);
        std::vector<cf32> iq;
        double ph = 0;
        unsigned rng = 0x12345678u;
        auto noise = [&](float amp) {
            rng = rng * 1664525u + 1013904223u;
            const float a = ((rng >> 8) & 0xFFFF) / 65536.f - 0.5f;
            rng = rng * 1664525u + 1013904223u;
            const float b = ((rng >> 8) & 0xFFFF) / 65536.f - 0.5f;
            return cf32(a * amp, b * amp);
        };
        auto emit = [&](double freqHz, size_t n, float sigAmp, float noiseAmp) {
            const double w = 2.0 * M_PI * freqHz / fs;
            for (size_t i = 0; i < n; i++) {
                iq.push_back(cf32((float)std::cos(ph) * sigAmp, (float)std::sin(ph) * sigAmp) + noise(noiseAmp));
                ph += w;
                if (ph > M_PI) ph -= 2.0 * M_PI;
                else if (ph < -M_PI) ph += 2.0 * M_PI;
            }
        };
        // Fixed deterministic timestamp so payload/CRC are identical on every run
        SondeTruth tr = t;
        tr.unixTime = 1766491383.0;
        // 4 bursts at 1 Hz: real GTH6 frames contain long same-bit runs (7F FF FF EE = 22 ones right after sync, and 00 00 00 00 = 33+ zeros) plus ~0.63 s unmodulated idle carrier at +550 Hz
        for (int fr = 4509; fr <= 4512; fr++) {
            std::vector<uint8_t> frame = gthFrameBytes(tr, fr, 0x26645783u);
            // Match the real GTH6 zero runs (bytes 50..54 and 90..94 zeroed, ~40 consecutive zero bits) at realistic ~11 dB SNR
            for (int i : {50, 51, 52, 53, 54, 66, 67, 70, 71, 90, 91, 92, 93, 94}) frame[(size_t)(5 + i)] = 0x00;
            const uint16_t c = gthCrcRef(frame.data() + 8, 97);
            frame[105] = (uint8_t)(c & 0xFF);
            frame[106] = (uint8_t)(c >> 8);
            std::vector<uint8_t> sy;
            for (uint8_t b : frame) for (int k = 0; k < 8; k++) sy.push_back((b >> k) & 1);
            for (int k = 0; k < 8; k++) sy.push_back((uint8_t)(k & 1));
            double acc = 0;
            for (uint8_t bit : sy) {
                const double next = acc + fs / baud;
                const size_t cnt = (size_t)std::llround(next) - (size_t)std::llround(acc);
                acc = next;
                emit(offHz + (bit ? devHz : -devHz), cnt, 1.0f, 0.70f);
            }
            emit(offHz + 550.0, (size_t)(0.63 * fs), 1.0f, 0.70f);
        }
        for (size_t i = 0; i < iq.size(); i += 32768)
            rx.feed(iq.data() + i, std::min<size_t>(32768, iq.size() - i));
        SondeTelemetry tel;
        rx.telemetry(tel, 0);
        const SondeInfo* s = find(tel, "GTH-26645783");
        CHECK(s != nullptr && s->framesOk >= 3 && s->frame == 4512,
              "real-layout GTH6: found=%d ok=%llu lastFrame=%d",
              s != nullptr ? 1 : 0, s ? (unsigned long long)s->framesOk : 0ull, s ? s->frame : -1);
    }
    // end-to-end CF-06-AH IQ through SondeReceiver with carrier-off gaps and CFO (verifies DC-reset acquisition, #214)
    {
        const double fs = 256000.0, baud = 2400.0, devHz = 2400.0, offHz = 1500.0;
        SondeReceiver rx;
        rx.setSynchronous(true);
        rx.setCenterMhz(403.0);
        rx.configure(fs);
        std::vector<cf32> iq;
        double ph = 0;
        unsigned rng = 0xCAFE1234u;
        auto noise = [&]() {
            rng = rng * 1664525u + 1013904223u;
            const float a = ((rng >> 8) & 0xFFFF) / 65536.f - 0.5f;
            rng = rng * 1664525u + 1013904223u;
            const float b = ((rng >> 8) & 0xFFFF) / 65536.f - 0.5f;
            return cf32(a * 0.10f, b * 0.10f);
        };
        auto emit = [&](double freqHz, size_t n, float sigAmp) {
            const double w = 2.0 * M_PI * freqHz / fs;
            for (size_t i = 0; i < n; i++) {
                iq.push_back(cf32((float)std::cos(ph) * sigAmp, (float)std::sin(ph) * sigAmp) + noise());
                ph += w;
                if (ph > M_PI) ph -= 2.0 * M_PI;
                else if (ph < -M_PI) ph += 2.0 * M_PI;
            }
        };
        SondeTruth tr = t;
        tr.unixTime = 1766491400.0;
        for (int fr = 70; fr <= 73; fr++) {
            const std::vector<uint8_t> frame = cf06Frame(tr, fr, 12345678u);
            std::vector<uint8_t> sy;
            for (uint8_t b : frame) for (int k = 0; k < 8; k++) sy.push_back((b >> k) & 1);
            for (int k = 0; k < 8; k++) sy.push_back((uint8_t)(k & 1));
            double acc = 0;
            for (uint8_t bit : sy) {
                const double next = acc + fs / baud;
                const size_t cnt = (size_t)std::llround(next) - (size_t)std::llround(acc);
                acc = next;
                emit(offHz + (bit ? devHz : -devHz), cnt, 1.0f);
            }
            // carrier-off gap (0.25 s > 0.15 s longGap threshold so DC & decoder reset between bursts)
            emit(0.0, (size_t)(0.25 * fs), 0.0f);
        }
        for (size_t i = 0; i < iq.size(); i += 32768)
            rx.feed(iq.data() + i, std::min<size_t>(32768, iq.size() - i));
        SondeTelemetry tel;
        rx.telemetry(tel, 0);
        const SondeInfo* s = find(tel, "CF06-12345678");
        CHECK(s != nullptr && s->framesOk >= 3 && s->frame == 73 && std::fabs(s->lat - tr.lat) < 1e-4,
              "CF-06-AH carrier-off IQ: found=%d ok=%llu lastFrame=%d",
              s != nullptr ? 1 : 0, s ? (unsigned long long)s->framesOk : 0ull, s ? s->frame : -1);
    }
    printf(fails ? "FAILED %d\n" : "ok\n", fails);
    return fails ? 1 : 0;
}
