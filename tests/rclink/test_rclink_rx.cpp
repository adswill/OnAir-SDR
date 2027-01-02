// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// RC and mesh link receiver on simulated signals: every protocol, carrier offsets, hopping channels, overlap, noise, sample
// rates; ExpressLRS channels with a binding phrase or UID.
#include "dect2/rclink/rc_rx.h"
#include "dect2/rclink/rc_binding.h"
#include "rc_test_gen.h"
#include "dect2/mesh/mesh_lora.h"
#include <random>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
using namespace dect2;
using namespace dect2::rclink;
using namespace rctest;
#include "../common/test_util.h"

static RcTelemetry run(RcLinkReceiver& rx, std::vector<cf32>& x, double fs) {
    rx.configure(fs);
    const size_t step = 8192;
    for (size_t i = 0; i < x.size(); i += step) rx.feed(x.data() + i, std::min(step, x.size() - i));
    rx.flush();
    RcTelemetry t;
    rx.telemetry(t, ~0ull);
    return t;
}
static int count(const RcTelemetry& t, const char* type) {
    int n = 0;
    for (const auto& f : t.frames) if (f.type == type) n++;
    return n;
}

static std::vector<uint8_t> frameBytes(std::vector<uint8_t> head, const std::vector<uint8_t>& body) { head.insert(head.end(), body.begin(), body.end()); head.push_back(0x55); head.push_back(0x55); return head; }

int main() {
    // ---- 4.1: the inverted ELRS bank takes conj of the normal bank's channel (Bank::feedConjOf). Check that it is the same, bit for bit, as
    // a second channel filter at -offset fed conj(x), over chunk sizes, offsets and rates (the mixer phasors must be exact conjugates)
    for (double fs : {2.4e6, 8e6, 10e6})
        for (double off : {-3.1e6, -1.25e6, -0.4e6, 0.0, 0.73e6, 2.9e6}) {
            if (std::fabs(off) > 0.5 * fs - 300e3) continue;
            lora::Channelizer a(fs, off, 500000), b(fs, -off, 500000);
            lora::ChanBuf ba, bb; ba.clear(0); bb.clear(0);
            std::mt19937 rng(7);
            std::normal_distribution<float> g(0.f, 0.3f);
            std::uniform_int_distribution<int> len(1, 20000);
            size_t diff = 0, total = 0;
            for (int blk = 0; blk < 60; blk++) {
                std::vector<cf32> x((size_t)len(rng)), xc;
                for (auto& v : x) v = cf32(g(rng), g(rng));
                for (auto& v : x) xc.push_back(std::conj(v));
                a.process(x.data(), x.size(), ba);
                b.process(xc.data(), xc.size(), bb);
                CHECK(a.lastOutCount() == b.lastOutCount(), "conj bank: same output count (%zu, %zu)", a.lastOutCount(), b.lastOutCount());
                for (size_t i = 0; i < std::min(a.lastOutCount(), b.lastOutCount()); i++) {
                    const cf32 p = std::conj(a.lastOut()[i]), q = b.lastOut()[i];
                    if (std::memcmp(&p, &q, sizeof p) != 0) diff++;
                    total++;
                }
            }
            CHECK(total > 0 && diff == 0, "conj bank at %.1f Msps, offset %.2f MHz: %zu of %zu samples differ", fs / 1e6, off / 1e6, diff, total);
        }
    // ---- SiK / MAVLink: every air rate needed, hopping channels inside the capture, carrier offset, noise
    std::vector<uint8_t> pos(28, 0);
    const int32_t lat = 546872000, lon = 252797000, alt = 180000;
    std::memcpy(&pos[4], &lat, 4); std::memcpy(&pos[8], &lon, 4); std::memcpy(&pos[12], &alt, 4);
    const auto mav = mavlinkFrame(1, 33, 1, 1, 1, pos);
    const std::vector<uint8_t> sikPre = {0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0x2D, 0xD4};
    for (double fs : {2.4e6, 8e6})
        for (int kbps : {64, 128, 250})
            for (double cfo : {-30e3, 0.0, 25e3}) {
                std::vector<cf32> x((size_t)(0.05 * fs), cf32(0, 0));
                for (int b = 0; b < 3; b++) {
                    const auto air = frameBytes(sikPre, sikBuild(25, mav, 300, false));
                    addGfsk(x, (size_t)((0.003 + b * 0.012) * fs), toBits(air), kbps * 1e3, kbps * 1e3 * 0.5, fs, cfo + (b - 1) * fs * 0.15, 0.4f);
                }
                addNoise(x, 0.01);
                RcLinkReceiver rx;
                rx.setProtocols(Sik);
                rx.setSikAirRate(kbps);
                const RcTelemetry t = run(rx, x, fs);
                int got = 0; for (const auto& f : t.frames) if (f.type == "GLOBAL_POSITION_INT") got++;
                CHECK(got >= 3, "SiK %d kbps fs %.1f cfo %.0f: %d frames of 3 (%llu bursts)", kbps, fs / 1e6, cfo, got, (unsigned long long)t.bursts);
                bool hasPos = false; for (const auto& d : t.devices) if (d.hasPos && std::fabs(d.lat - 54.6872) < 1e-5) hasPos = true;
                CHECK(hasPos, "SiK position on the device table");
            }
    // every SiK air speed from 16 kbit/s up (2, 4 and 8 kbit/s are too slow for a short test), automatic search and overlap with a second link on another hop channel
    for (int kbps : {16, 19, 24, 32, 48, 64, 96, 128, 192, 250}) {
        const double fs = 8e6;
        const double sec = 0.02 + 450.0 * 8 / (kbps * 1e3);
        std::vector<cf32> x((size_t)(sec * fs), cf32(0, 0));
        const auto air = frameBytes(sikPre, sikBuild(25, mav, 300, false));
        addGfsk(x, 20000, toBits(air), kbps * 1e3, kbps * 1e3 * 0.5, fs, -1.5e6, 0.4f);
        addGfsk(x, 21000, toBits(frameBytes(sikPre, sikBuild(9, mav, 200, false))), kbps * 1e3, kbps * 1e3 * 0.5, fs, 2.0e6, 0.4f);
        addNoise(x, 0.01);
        RcLinkReceiver rx; rx.setProtocols(Sik);
        const RcTelemetry t = run(rx, x, fs);
        CHECK(count(t, "GLOBAL_POSITION_INT") == 2, "SiK auto %d kbit/s, two links overlapping: %d of 2", kbps, count(t, "GLOBAL_POSITION_INT"));
    }
    // Golay frames and auto air rate
    {
        const double fs = 4e6;
        std::vector<cf32> x((size_t)(0.03 * fs), cf32(0, 0));
        addGfsk(x, 10000, toBits(frameBytes(sikPre, sikBuild(7, mav, 100, true))), 64e3, 32e3, fs, 3e5, 0.4f);
        addNoise(x, 0.01);
        RcLinkReceiver rx; rx.setProtocols(Sik);
        const RcTelemetry t = run(rx, x, fs);
        CHECK(count(t, "GLOBAL_POSITION_INT") == 1, "SiK ECC with automatic air rate: %d", count(t, "GLOBAL_POSITION_INT"));
    }
    // ---- noise sweep for one FSK protocol: frames must stop at low SNR without false frames
    for (double sigma : {0.002, 0.01, 0.04, 0.1, 0.2, 0.3}) {
        const double fs = 2.4e6;
        std::vector<cf32> x((size_t)(0.04 * fs), cf32(0, 0));
        const uint16_t c8[8] = {1500, 1600, 1700, 1800, 2000, 2200, 2400, 2600};
        const auto d8 = frskyD8Build(0x4321, 9, c8);
        std::vector<uint8_t> air = {0xAA, 0xAA, 0xAA, 0xAA, 0xD3, 0x91};
        air.insert(air.end(), d8.begin(), d8.end());
        addGfsk(x, 5000, toBits(air), 31044, 31700, fs, 2e5, 0.4f);
        addNoise(x, sigma);
        RcLinkReceiver rx; rx.setProtocols(Frsky);
        const RcTelemetry t = run(rx, x, fs);
        printf("  FrSky D8 sigma %.3f: %d frames\n", sigma, count(t, "D8 channels"));
        if (sigma <= 0.04) CHECK(count(t, "D8 channels") == 1, "D8 sigma %.3f: %d", sigma, count(t, "D8 channels"));
        for (const auto& f : t.frames) CHECK(f.id == "4321", "false FrSky frame %s", f.id.c_str());
    }
    // ---- FrSky D16, FlySky both layouts, overlapping bursts on different frequencies
    {
        const double fs = 8e6;
        std::vector<cf32> x((size_t)(0.02 * fs), cf32(0, 0));
        std::vector<uint8_t> dx = {0xAA, 0xAA, 0xAA, 0xAA, 0xD3, 0x91};
        auto xf = frskyXBuild(0xBEEF, 3, std::vector<uint8_t>(20, 0x11));
        dx.insert(dx.end(), xf.begin(), xf.end());
        addGfsk(x, 20000, toBits(dx), 70e3, 57e3, fs, -2.2e6, 0.4f);
        const uint16_t fc[8] = {1500, 1400, 1300, 1200, 1100, 1000, 1700, 1900};
        const auto fp = flyskyBuild(0x11223344, fc);
        std::vector<uint8_t> fa = {0xAA, 0xAA, 0x54, 0x75, 0xC5, 0x2A};
        fa.insert(fa.end(), fp.begin(), fp.end());
        addGfsk(x, 20500, toBits(fa), 500e3, 186e3, fs, 1.5e6, 0.4f);        // overlaps the D16 burst in time
        const uint16_t f2c[14] = {1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500};
        const auto f2p = afhds2aBuild(0xAABBCCDD, 0x01020304, f2c);
        std::vector<uint8_t> f2a = {0xAA, 0xAA, 0x54, 0x75, 0xC5, 0x2A};
        f2a.insert(f2a.end(), f2p.begin(), f2p.end());
        addGfsk(x, 100000, toBits(f2a), 500e3, 186e3, fs, -1e6, 0.4f);
        addNoise(x, 0.01);
        RcLinkReceiver rx; rx.setProtocols(Frsky | Flysky);
        const RcTelemetry t = run(rx, x, fs);
        CHECK(count(t, "D16 frame") == 1, "D16 %d", count(t, "D16 frame"));
        CHECK(count(t, "AFHDS channels") == 1, "AFHDS %d", count(t, "AFHDS channels"));
        CHECK(count(t, "AFHDS 2A channels") == 1, "AFHDS 2A %d", count(t, "AFHDS 2A channels"));
    }
    // ---- noise only: nothing decoded
    {
        const double fs = 8e6;
        std::vector<cf32> x((size_t)(0.1 * fs), cf32(0, 0));
        addNoise(x, 0.05, 11);
        RcLinkReceiver rx; rx.setProtocols(Sik | Frsky | Flysky | Elrs);
        const RcTelemetry t = run(rx, x, fs);
        CHECK(t.frames.empty(), "%zu frames from noise", t.frames.size());
    }
    // ---- Reticulum on LoRa, several settings
    {
        uint8_t seed[32], x25519[32], rnd[10];
        for (int i = 0; i < 32; i++) { seed[i] = (uint8_t)(i * 5 + 2); x25519[i] = (uint8_t)(150 + i); }
        for (int i = 0; i < 10; i++) rnd[i] = (uint8_t)(i * 7);
        const auto ann = reticulumAnnounce(seed, x25519, "nomadnetwork.node", rnd, {}, 1);
        std::vector<uint8_t> lp = {0x10};
        lp.insert(lp.end(), ann.begin(), ann.end());
        for (auto [bw, sf] : std::vector<std::pair<double, int>>{{125000, 8}, {250000, 9}, {62500, 7}})
            for (double cfo : {0.0, 900.0}) {
                const double fs = 1e6;
                std::vector<cf32> x((size_t)(2.4 * fs), cf32(0, 0));
                lora::Params p;
                p.sf = sf; p.bwHz = bw; p.cr = 5; p.preamble = 18; p.syncWord = 0x12; p.crc = true; p.ldro = lora::autoLdro(sf, bw);
                addLora(x, fs, p, lp, 0.05, cfo, 0.3f);
                addNoise(x, 0.01);
                RcLinkReceiver rx; rx.setProtocols(Reticulum); rx.setLoraPlan(bw, sf);
                const RcTelemetry t = run(rx, x, fs);
                CHECK(count(t, "ANNOUNCE") == 1, "Reticulum SF%d BW%.0f cfo %.0f: %d announces (%llu preambles)", sf, bw, cfo, count(t, "ANNOUNCE"), (unsigned long long)t.loraPreambles);
            }
    }
    // ---- ExpressLRS on a 900 MHz hop channel, IQ inverted or not, phrase or no phrase
    {
        const auto uid = elrsUidFromPhrase("onair test");
        std::vector<uint8_t> sync(8, 0), rc(8, 0);
        sync[0] = 2; sync[1] = 5; sync[2] = 42; sync[3] = 3; sync[5] = uid[4]; sync[6] = uid[5];
        uint8_t m[7]; std::memcpy(m, sync.data(), 7);
        uint16_t c = elrsCrc(14, kElrsCrc14Poly, m, 7, elrsCrcInit(uid[4], uid[5]));
        sync[0] |= (uint8_t)((c >> 8) << 2); sync[7] = (uint8_t)c;
        rc[1] = 0xAB; rc[2] = 0xCD; rc[3] = 0x12; rc[4] = 0x34; rc[5] = 0x56; rc[6] = 0x80;
        std::memcpy(m, rc.data(), 7);
        c = elrsCrc(14, kElrsCrc14Poly, m, 7, (uint16_t)(elrsCrcInit(uid[4], uid[5]) ^ 9));
        rc[0] |= (uint8_t)((c >> 8) << 2); rc[7] = (uint8_t)c;
        for (bool inv : {false, true})
            for (int sf : {6, 7, 8})
                for (bool phrase : {false, true}) {
                    const double fs = 8e6;
                    std::vector<cf32> x((size_t)(0.25 * fs), cf32(0, 0));
                    lora::Params p;
                    p.sf = sf; p.bwHz = 500000; p.cr = 7; p.preamble = sf >= 8 ? 10 : 8; p.syncWord = 0x12; p.crc = false; p.implicitHdr = true; p.implicitLen = 8;
                    // EU868: centre 866.425 MHz; channel 2 and channel 5 of 13
                    const auto& dm = rcElrsDomains()[2];
                    const double step = (dm.stopHz - dm.startHz) / (dm.channels - 1), mid = 0.5 * (dm.startHz + dm.stopHz);
                    addLora(x, fs, p, sync, 0.02, dm.startHz + 6 * step - mid + 400, 0.3f, inv);
                    addLora(x, fs, p, rc, 0.12, dm.startHz + 7 * step - mid - 300, 0.3f, inv);
                    addNoise(x, 0.005);
                    RcLinkReceiver rx; rx.setProtocols(Elrs); rx.setElrsDomain(2);
                    if (phrase) rx.setBindingPhrase("onair test");
                    const RcTelemetry t = run(rx, x, fs);
                    CHECK(count(t, "SYNC") == 1, "ELRS SF%d inv %d: %d SYNC (%llu preambles, %llu bad)", sf, inv, count(t, "SYNC"), (unsigned long long)t.loraPreambles, (unsigned long long)t.blocksBad);
                    int rcSeen = count(t, "RC or link stats");
                    CHECK(rcSeen == 1, "ELRS SF%d inv %d phrase %d: %d RC frames", sf, inv, phrase, rcSeen);
                    CHECK(t.elrsValid >= 2, "ELRS SF%d inv %d phrase %d: %llu valid packets counted", sf, inv, phrase, (unsigned long long)t.elrsValid);
                    for (const auto& f : t.frames) if (f.type == "RC or link stats") CHECK((f.detail.find("ch1") != std::string::npos) == phrase, "ELRS channels shown only with the phrase: %s", f.detail.c_str());
                }
    }
    // FHSS.cpp uses different EU868 grids in 3.x and 4.1. A capture
    // spanning all of FCC915 must retain the central SYNC hop (index 20).
    struct SubVector {
        const char* domain;
        double center, fs, offset;
        int sf, cr, preamble;
        std::vector<uint8_t> sync;
        const char* announcement;
    };
    const SubVector subVectors[] = {
        {"EU868", 866425000, 8e6, 0, 7, 7, 8, {0, 8, 1, 241, 157, 16, 158, 140}, "OTA v0.21"},
        {"EU868 R9 v0.21", 862504640, 8e6, -3000000, 7, 7, 8, {0, 8, 1, 241, 157, 16, 158, 140}, "OTA v0.21"},
        {"FCC915 0.x/1.x", 906500000, 8e6, -3000000, 7, 7, 8, {50, 80, 65, 0, 5, 137, 140, 158}, "OTA R9"},
        {"AU915 0.x/1.x", 918500000, 8e6, -3000000, 7, 7, 8, {0x5a, 80, 65, 64, 5, 0x89, 0x8c, 0xb7}, "LoRa 100 Hz"},
        {"EU433 0.x-2.x", 433775000, 2.4e6, 150000, 7, 7, 8, {50, 80, 65, 66, 5, 137, 140, 26}, "OTA v0.x"},
        {"BR915", 915000000, 8e6, 300000, 6, 7, 8, {190, 80, 65, 5, 5, 137, 140, 226}, "LoRa 200 Hz"},
        {"EU868 v3", 867425000, 8e6, 4300000.0 / 12, 7, 7, 8, {230, 80, 65, 32, 5, 134, 20, 186}, "LoRa 100 Hz"},
        {"FCC915", 915200000, 26e6, 300000, 5, 8, 8, {170, 80, 65, 7, 5, 134, 20, 200}, "LoRa 250 Hz"},
        {"EU868", 866425000, 8e6, 0, 5, 7, 8, {2, 80, 65, 6, 5, 134, 20, 0, 0, 0, 0, 54, 75}, "LoRa 200 Hz Full"},
        {"EU868", 866425000, 8e6, 0, 6, 8, 12, {242, 80, 65, 101, 5, 134, 20, 143}, "Dual LoRa 150 Hz"},
        {"EU868", 866425000, 8e6, 0, 6, 8, 18, {2, 80, 65, 100, 5, 134, 20, 0, 0, 0, 0, 149, 91}, "Dual LoRa 100 Hz Full"}
    };
    for (const auto& v : subVectors) {
        const auto& plans = rcElrsDomains();
        auto plan = std::find_if(plans.begin(), plans.end(), [&](const auto& d) { return std::strcmp(v.domain, d.name) == 0; });
        CHECK(plan != plans.end() && plan->tuneHz() == v.center, "ELRS plan %s", v.domain);
        std::vector<cf32> x((size_t)(0.035 * v.fs));
        lora::Params p;
        p.sf = v.sf;
        p.bwHz = 500000;
        p.cr = v.cr;
        p.preamble = v.preamble;
        const bool prototype = std::strcmp(v.announcement, "OTA v0.21") == 0;
        p.syncWord = prototype ? 0x28 : 0x12;
        p.crc = false;
        p.implicitHdr = true;
        p.implicitLen = (int)v.sync.size();
        addLora(x, v.fs, p, v.sync, 0.003, v.offset + 1200, 0.3f);
        if (std::strcmp(v.domain, "BR915") == 0) {
            // Index 20 lies inside the excluded span, 21 is SYNC.
            addLora(x, v.fs, p, v.sync, 0.016, -300000, 0.3f);
        }
        addNoise(x, 0.004);
        RcLinkReceiver rx;
        rx.setProtocols(Elrs);
        rx.setElrsDomain((int)(plan - plans.begin()));
        rx.setCenterHz(v.center);
        if (prototype) rx.setBindingPhrase("onair test");
        const auto t = run(rx, x, v.fs);
        CHECK(count(t, "SYNC") == 1 && t.frames.front().detail.find(v.announcement) != std::string::npos,
              "%s %s: %d SYNC", v.domain, v.announcement, count(t, "SYNC"));
    }
    // Earliest ISM2G4 firmware used ordinary 4/5 coding at SF5/9/10.
    // Its first hop, 2400.4 MHz, must fall inside the selected band.
    for (int sf : {5, 9, 10}) {
        constexpr double fs = 8e6;
        std::vector<cf32> x((size_t)(fs * 0.06));
        lora::Params p;
        p.sf = sf;
        p.bwHz = 812500;
        p.cr = 5;
        p.preamble = 12;
        p.syncWord = 0x12;
        p.crc = false;
        p.implicitHdr = true;
        p.implicitLen = 8;
        addLora(x, fs, p, {50, 80, 65, 0, 5, 137, 140, 193}, 0.003, -1600000, 0.3f);
        addNoise(x, 0.004);
        RcLinkReceiver rx;
        rx.setProtocols(Elrs);
        rx.setCenterHz(2402e6);
        const auto t = run(rx, x, fs);
        CHECK(count(t, "SYNC") == 1 && t.frames.front().detail.find("OTA v0.x") != std::string::npos,
              "early ISM2G4 SF%d: %d SYNC", sf, count(t, "SYNC"));
    }
    // Independent SX128x long-interleaved symbol vectors: OTA v3 SYNC,
    // hop 80, nonce 65, rates 4..9, UID suffix of the "onair test" fixture.
    struct Vector { int hz, sf; std::vector<uint16_t> bins; const char* version = "OTA v3"; bool dual = false; };
    const Vector vectors[] = {
        {500, 5, {30, 23, 1, 24, 13, 10, 21, 13, 19, 7, 22, 10, 15, 7, 15, 8, 7, 17, 10, 2}},
        {333, 5, {30, 18, 0, 20, 18, 23, 13, 10, 25, 5, 24, 13, 19, 3, 26, 22, 22, 10, 18, 16, 12, 7, 14, 8, 24, 3, 5, 17, 23, 2, 6, 8, 28, 6, 6, 6, 9, 30, 12, 7, 28, 6}},
        {250, 6, {35, 12, 8, 14, 20, 19, 39, 21, 43, 19, 31, 36, 61, 27, 48, 55, 0, 42, 49, 5, 53, 1}},
        {150, 7, {117, 69, 125, 65, 13, 37, 73, 49, 83, 82, 110, 117, 57, 120, 66, 83, 67, 22, 71, 89, 5}},
        {100, 7, {117, 89, 125, 77, 25, 89, 49, 37, 104, 95, 90, 42, 104, 81, 70, 36, 72, 26, 14, 66, 3, 3, 91, 66, 59, 73, 94, 88, 75, 96, 13, 35}},
        {50, 8, {133, 33, 193, 201, 77, 93, 165, 81, 87, 28, 113, 189, 8, 91, 189, 246, 238, 181}},
        // 3.0-3.2 use 4/7 LI for the five slower rates. The other vectors
        // cover 0.1.x, the 25 Hz 1.0 release candidates and 3.0.0-RC1.
        {333, 5, {30, 18, 0, 20, 2, 23, 13, 2, 25, 12, 21, 4, 6, 3, 7, 24, 22, 26, 17, 16, 8, 7, 20, 8, 24, 30, 5, 20, 19, 2, 27, 8, 28, 7, 6, 11, 2}, "OTA v3"},
        {250, 6, {34, 12, 8, 14, 4, 32, 34, 18, 42, 51, 24, 61, 60, 25, 41, 51, 0, 55, 16}, "OTA v3"},
        {150, 7, {121, 69, 125, 65, 13, 5, 125, 13, 70, 87, 51, 113, 65, 104, 95, 91, 67, 27, 2}, "OTA v3"},
        {100, 7, {117, 89, 125, 77, 89, 89, 49, 5, 104, 67, 71, 35, 25, 83, 59, 34, 121, 25, 20, 66, 62, 62, 75, 66, 62, 73, 93, 105, 4}, "OTA v3"},
        {50, 8, {137, 33, 193, 201, 13, 105, 185, 69, 86, 141, 16, 60, 121, 75, 189, 243}, "OTA v3"},
        {150, 7, {121, 89, 125, 69, 45, 37, 89, 13, 83, 85, 110, 101, 57, 24, 127, 83, 61, 22, 2}, "OTA v0.x"},
        {25, 10, {885, 521, 801, 433, 109, 693, 337, 913, 1010, 496, 600, 1}, "OTA legacy"},
        {333, 5, {30, 19, 0, 20, 26, 23, 13, 10, 25, 12, 24, 4, 19, 3, 26, 24, 22, 10, 18, 16, 3, 7, 14, 8, 24, 14, 5, 20, 23, 2, 11, 7, 29, 6, 6, 22, 3}, "OTA v3.0.0-RC1"},
        // Legacy 2.5.2 and OTA v4, a different link ID (8614).
        {500, 5, {31, 23, 15, 18, 13, 11, 24, 29, 22, 2, 22, 7, 12, 7, 20, 0, 6, 21, 0, 2}, "OTA legacy"},
        {250, 6, {34, 21, 60, 51, 21, 32, 34, 54, 44, 14, 36, 4, 5, 30, 40, 0, 63, 54, 7}, "OTA legacy"},
        {150, 7, {117, 89, 69, 89, 49, 41, 113, 113, 86, 82, 15, 115, 80, 97, 98, 2, 66, 37, 1}, "OTA legacy"},
        {50, 9, {137, 469, 129, 357, 325, 269, 85, 169, 196, 505, 418, 81, 8}, "OTA legacy"},
        {150, 7, {121, 85, 57, 65, 13, 41, 101, 49, 43, 84, 14, 126, 80, 16, 66, 2}, "OTA v4", true},
        {100, 7, {117, 89, 69, 77, 101, 93, 13, 41, 104, 83, 103, 43, 25, 86, 54, 40, 40, 26, 19, 65, 19, 126, 126, 66, 49, 73, 92, 88, 73, 97, 14, 3}, "OTA v4", true},
        {150, 7, {117, 69, 69, 93, 49, 41, 93, 113, 86, 84, 13, 99, 65, 1, 66, 2, 64, 37, 72, 97, 6}, "OTA v4"},
        {100, 7, {117, 73, 69, 77, 89, 89, 45, 41, 104, 82, 90, 43, 25, 88, 54, 40, 57, 25, 18, 65, 54, 67, 126, 66, 60, 73, 92, 41, 73, 100, 14, 51}, "OTA v4"},
        {250, 6, {35, 23, 53, 46, 21, 31, 47, 54, 43, 13, 29, 4, 5, 25, 41, 33, 61, 56, 15, 28, 45, 2}, "OTA v4"},
        {333, 5, {30, 18, 18, 20, 15, 24, 13, 11, 25, 5, 23, 20, 22, 3, 26, 23, 11, 7, 20, 16, 3, 7, 18, 1, 24, 19, 5, 21, 0, 2, 30, 7, 29, 10, 6, 11, 10, 14, 20, 7, 5, 7}, "OTA v4"},
        {500, 5, {31, 19, 15, 18, 13, 11, 29, 20, 22, 18, 11, 7, 21, 8, 17, 1, 6, 21, 0, 1}, "OTA v4"},
        {50, 8, {133, 89, 49, 201, 81, 93, 165, 169, 171, 189, 13, 124, 249, 3, 61, 110, 111, 212}, "OTA v4"}
    };
    const auto& domains = rcElrsDomains();
    const auto ism = std::ranges::find_if(domains, &RcElrsDomain::is2G4);
    CHECK(ism != domains.end() && ism->channels == 80 && ism->tuneHz() == 2440e6, "ISM2G4 plan");
    for (const auto& v : vectors) {
        constexpr double fs = 8e6;
        std::vector<cf32> x(v.hz == 25 ? 400000 : 240000);
        lora::TxFrame f;
        f.p.sf = v.sf;
        f.p.preamble = v.sf == 6 || (v.dual && v.hz == 100) ? 14 : 12;
        f.p.bwHz = 812500;
        f.p.syncWord = 0x12;
        f.startSec = 0.002;
        f.freqHz = -1.374e6;
        f.data = v.bins;
        f.render(x.data(), x.size(), 0, fs);
        const bool wide = v.hz == 250 && v.bins.size() == 22 && std::string(v.version) == "OTA v3"; // 4/8 fixture with a following RC frame
        if (wide) {
            // RC at another hop, Wide slot 2. Flip one bit of a 4/8 codeword.
            f.data = {42, 33, 32, 48, 24, 38, 48, 50, 1, 51, 25, 25, 38, 34, 20, 9, 24, 49, 15, 24, 63, 3};
            f.data[0] = 41;
            f.startSec = 0.012;
            f.freqHz = 626000;
            f.render(x.data(), x.size(), 0, fs);
        }
        for (auto& sample : x) sample = std::conj(sample);
        addNoise(x, 0.002);
        for (int setting : {0, v.hz}) {
            RcLinkReceiver rx;
            rx.setProtocols(Elrs);
            if (v.hz == 25) {
                const auto early = std::find_if(domains.begin(), domains.end(), [](const auto& d) { return d.is2G4() && d.firstHopSync; });
                rx.setElrsDomain((int)(early - domains.begin()));
                rx.setCenterHz(2402e6);
            } else if (setting) {
                rx.setElrsDomain((int)(ism - domains.begin()));
            } else {
                rx.setCenterHz(2440e6); // direct tuning
            }
            if (setting) {
                rx.setElrsRateHz(setting);
                rx.setBindingPhrase("onair test");
            }
            const auto t = run(rx, x, fs);
            CHECK(count(t, "SYNC") == 1, "ISM2G4 %s %d Hz (%zu bins, setting %d): %d SYNC",
                  v.version, v.hz, v.bins.size(), setting, count(t, "SYNC"));
            for (const auto& frame : t.frames) {
                CHECK(frame.detail.find(std::to_string(v.hz) + " Hz") == 0, "wrong packet rate: %s", frame.detail.c_str());
                if (frame.type == "SYNC")
                    CHECK(frame.detail.find(v.version) != std::string::npos, "wrong generation: %s", frame.detail.c_str());
                if (v.hz == 25) CHECK(frame.detail.find("50 Hz") == std::string::npos, "ambiguous 25 Hz rate");
                if (v.dual) CHECK(frame.detail.find("Dual LoRa") != std::string::npos, "dual-band announcement");
                if (frame.type == "SYNC" && !setting)
                    CHECK(std::abs(frame.freqHz - (v.hz == 25 ? 2403.374e6 : 2441.374e6)) < 2000, "inverted CFO: %.1f", frame.freqHz);
                if (frame.type == "RC or link stats")
                    CHECK((frame.detail.find("ch1-4") != std::string::npos) == (setting != 0), "phrase gate");
            }
            if (wide) CHECK(count(t, "RC or link stats") == 1, "OTA v3 Wide slot");
        }
    }
    // LR1121 GFSK at 300 kbit/s. Independent OTA v3 and v4 vectors with
    // interleaved Hamming(7,4) on ISM2G4 and plain OTA8 on EU868.
    // Four SYNCs before the first link's next RC packet exercise link isolation.
    for (bool ismBand : {true, false}) {
        constexpr double fs = 8e6;
        std::vector<cf32> x(74000);
        auto burst = [&](size_t start, double off, const std::vector<uint8_t>& data) {
            // The LR1121 driver selects pulse shaping off.
            double phase = 0;
            const auto bits = toBits(data);
            for (size_t i = 0; i * 300000 < bits.size() * fs; ++i) {
                x[start + i] = std::polar(0.35f, (float)phase);
                const double shift = bits[(size_t)(i * 300000 / fs)] ? 100000 : -100000;
                phase += 2 * M_PI * (off + shift) / fs;
            }
        };
        if (ismBand) {
            // One damaged bit in the first SYNC.
            burst(7100, 1426000, {0xaa, 0xaa, 0x8c, 0x89, 0x18, 0x8d, 0x49, 0x2b, 0xb3, 0xf3, 0x56, 0x50, 0x88, 0xca, 0x47, 0x5d, 0xe1, 0xee});
            // Model Match on the second link, original UID in the sync word.
            burst(15100, -574000, {0xaa, 0xaa, 0xe1, 0xbd, 0x58, 0xa5, 0x09, 0x62, 0xf3, 0x57, 0x55, 0x00, 0x8b, 0x16, 0x44, 0x6d, 0xa1, 0x2a});
            burst(23100, 426000, {0xaa, 0xaa, 0x6a, 0x22, 0x18, 0x49, 0x0b, 0x16, 0xf3, 0x43, 0x56, 0x3c, 0xc8, 0xd2, 0x05, 0xc9, 0xe3, 0xa6});
            // ELRS 3.5.6 on the same air interface, rate index 14.
            burst(27100, -574000, {0xaa, 0xaa, 0xda, 0x37, 0x18, 0xe5, 0x49, 0xb6, 0x72, 0xc7, 0xd5, 0x5c, 0xca, 0x9a, 0xc4, 0xa5, 0x20, 0x2e});
            burst(55100, 1426000, {0xaa, 0xaa, 0xda, 0x37, 0x96, 0x82, 0x86, 0x2c, 0xeb, 0xaf, 0x68, 0x0c, 0x60, 0xc5, 0x38, 0x08, 0xf8, 0xbb});
            // A valid payload carried under a different sync word must be ignored.
            burst(63100, 426000, {0xaa, 0xaa, 0xda, 0x27, 0x18, 0xe5, 0x49, 0xb6, 0x72, 0xc7, 0xd5, 0x5c, 0xca, 0x9a, 0xc4, 0xa5, 0x20, 0x2e});
            burst(31100, 426000, {0xaa, 0xaa, 0x8c, 0x89, 0x94, 0x02, 0x84, 0xac, 0xe8, 0xaf, 0x68, 0xcc, 0x61, 0x85, 0x38, 0xc8, 0xfb, 0xbb});
            burst(39100, 1426000, {0xaa, 0xaa, 0xe1, 0xbd, 0x94, 0xc2, 0x86, 0x2c, 0xeb, 0x2f, 0x6b, 0x4c, 0x61, 0x45, 0x39, 0x08, 0xfa, 0x7b});
            burst(47100, -574000, {0xaa, 0xaa, 0x6a, 0x22, 0x94, 0x02, 0x86, 0xac, 0xe9, 0x6f, 0x6b, 0x8c, 0x63, 0x05, 0x39, 0x88, 0xf8, 0x7b});
        } else {
            burst(7100, 18000, {0xaa, 0xaa, 0x9e, 0x43, 0x02, 0xd8, 0x89, 0xe1, 0xdd, 0xa1, 0xca, 0x6c, 0xf9, 0xe2, 0xdc, 0x8b, 0xa4});
            burst(15100, 543000, {0xaa, 0xaa, 0x9e, 0x43, 0x00, 0x23, 0x05, 0xf8, 0xec, 0xb4, 0xd4, 0x6c, 0xf9, 0xe2, 0xdc, 0x3c, 0x19});
        }
        addNoise(x, 0.004);
        RcLinkReceiver rx;
        rx.setCenterHz(ismBand ? 2440e6 : 866425000);
        rx.setProtocols(Elrs);
        rx.setBindingPhrase("onair test");
        const auto t = run(rx, x, fs);
        const int links = ismBand ? 4 : 1;
        CHECK(count(t, "SYNC") == links && count(t, "RC or link stats") == links,
              "GFSK ism=%d: %d SYNC, %d RC", ismBand, count(t, "SYNC"), count(t, "RC or link stats"));
        CHECK(t.devices.size() == (size_t)links, "GFSK device count");
        for (const auto& device : t.devices) CHECK(device.count == 2, "GFSK link %s", device.id.c_str());
        for (const auto& f : t.frames) {
            CHECK(f.detail.starts_with("GFSK"), "GFSK detail");
            if (f.type == "SYNC") {
                const char* rate = "1000 Hz";
                if (f.id == "226A") rate = "250 Hz DVDA";
                if (f.id == "BDE1" || f.id == "37DA") rate = "500 Hz DVDA";
                CHECK((f.detail.find("OTA v3") != std::string::npos) == (f.id == "37DA"), "GFSK generation");
                CHECK(f.detail.find(rate) != std::string::npos, "GFSK announcement: %s", f.detail.c_str());
            }
            if (f.type == "RC or link stats")
                CHECK((f.detail.find("ch1-4") != std::string::npos) == (f.id == "898C"), "per-link phrase gate");
        }
    }
    // SX1280 FLRC on two hop channels. Fixed, MSB-first vectors contain
    // the sync word and 188 convolutionally coded bits (OTA4, CRC24,
    // six tail bits). The test modulator only generates baseband tones.
    struct FlrcVector {
        const char* version;
        const char* rate;
        const char* sync;
        const char* rc;
    };
    constexpr auto rc3 = "cb05898f345f850f8a7c98c14c798f8d56ec34687a500f44d49dc7b";
    constexpr auto rc4 = "cb0589880000d20f8a7c98c14c798f8d56ecdc6a84d490ea806a89c";
    constexpr FlrcVector flrc[] = {
        {"v3", "F1000", "cb05898f372e217787c87cb0003468408f74e7e5fe6caaa1ea3f197", rc3},
        {"v3", "F500",  "cb05898fe8dd0d7787c87fccb03468408f740fdd3a54b1537ee3e70", rc3},
        {"v3", "D500",  "cb05898fe518067787c87142c03468408f740f3b6776fc92c88b50b", rc3},
        {"v3", "D250",  "cb05898f3aeb2a7787c8723e703468408f74e703a34ee7605c57aec", rc3},
        {"v4", "F1000", "cb0589880e83b67787c87141bc8468408f743b692a8da1e7281e6ec", rc4},
        {"v4", "F500",  "cb058988e52fcd7787c87142c03468408f743b505838160dabe0b00", rc4},
        {"v4", "D500",  "cb0589883a34067787c87f2ad94468408f74e445f6017506fc4382c", rc4},
        {"v4", "D250",  "cb058988d1987d7787c87f29a5f468408f74e47c84b4c2ec7fbd5c0", rc4},
        // Model Match changes UID5 in the SYNC payload.
        {"v3", "F1000", "cb05898f0e6b517787c87cb0003468408c059ff79f34c68e0f610cb", rc3},
        {"v4", "F1000", "cb05898837c6c67787c87141bc8468408c05437b4bd5cdc8cd407b0", rc4},
        {"v3.0.0-RC1", "F1000", "cb05898cd147517787c87cb0003468408f74dddcecbce914db326ec",
                                "cb05898cd236f50f8a7c98c14c798f8d56ec0e5168804cf1e590b00"}
    };
    for (const auto& v : flrc) {
        constexpr double fs = 8e6;
        std::vector<cf32> x(55000);
        auto burst = [&](size_t start, double off, const char* encoded) {
            std::vector<int> tones;
            for (int i = 0; i < 32; ++i) tones.push_back(i % 2 ? 1 : -1);
            int last = 0;
            auto append = [&](int bit) {
                const int sign = tones.size() % 2 ? -1 : 1;
                tones.push_back(bit == last ? sign : -sign);
                last = bit;
            };
            for (int i = 20; i >= 0; --i) append((0x1e4d25 >> i) & 1);
            for (; *encoded; ++encoded) {
                const int digit = *encoded <= '9' ? *encoded - '0' : *encoded - 'a' + 10;
                for (int i = 3; i >= 0; --i) append((digit >> i) & 1);
            }
            tones[112] *= -1; // a damaged tone in the coded payload
            double phase = 0;
            for (size_t i = 0; i * 650000 < tones.size() * fs; ++i) {
                x[start + i] = std::polar(0.35f, (float)phase);
                const int tone = tones[(size_t)(i * 650000 / fs)];
                phase += 2 * M_PI * (off + 162500 * tone) / fs;
            }
        };
        burst(1100, 426000, v.rc); // no SYNC yet
        burst(7100, 1426000, v.sync);
        burst(15100, -574000, v.rc);
        const bool negativeTests = &v == &flrc[0];
        if (negativeTests) {
            burst(23100, 426000, "cb05898f345f850f8a7c98c14c798f8d56ec34687a500f44d49ebb0"); // bad CRC24
            burst(31100, 426000, "cb05898f345f850f8a7c98c14c798f8d56ec346b32bc1e26671b65c"); // bad CRC14
            burst(39100, 426000, "4433898f345f850f8a7c98c14c798f8d56ec346874eac69fb15349c"); // other sync word
        }
        addNoise(x, 0.004);
        for (int mode : {0, RcLinkReceiver::kFlrcOnly}) {
            RcLinkReceiver rx;
            rx.setCenterHz(2440e6);
            rx.setProtocols(Elrs);
            rx.setElrsRateHz(mode);
            if (mode) rx.setBindingPhrase("onair test");
            const auto t = run(rx, x, fs);
            CHECK(count(t, "SYNC") == 1 && count(t, "RC or link stats") == 1 && t.elrsValid == 2,
                  "FLRC %s %s mode %d: %d SYNC, %d RC", v.version, v.rate, mode, count(t, "SYNC"), count(t, "RC or link stats"));
            CHECK(t.elrsInvalid == (negativeTests ? 1u : 0u), "only CRC14 failure reaches OTA parser");
            CHECK(t.devices.size() == 1 && t.devices.front().channels.count == (mode ? 12 : 0), "channel gate");
            if (mode) {
                const auto& channels = t.devices.front().channels;
                CHECK(channels.values[0] == 427 && channels.values[3] == 344 && channels.values[4] == 1, "FLRC sticks and CH5");
                rx.setBindingPhrase("");
                RcTelemetry cleared;
                CHECK(rx.telemetry(cleared, t.seq) && !cleared.phraseSet && cleared.devices.front().channels.count == 0 &&
                      cleared.devices.front().lastDetail.empty() && count(cleared, "RC or link stats") == 0, "clear phrase");
            }
            for (const auto& f : t.frames) {
                CHECK(f.detail.find(std::string("FLRC ") + v.rate) != std::string::npos, "FLRC rate: %s", f.detail.c_str());
                if (f.type == "SYNC")
                    CHECK(f.detail.find(v.version) != std::string::npos, "FLRC generation: %s", f.detail.c_str());
                else
                    CHECK((f.detail.find("ch1-4") != std::string::npos) == (mode != 0), "FLRC phrase gate");
            }
        }
        // Wide SYNC nonce 65, TLM 1/128. Drop ticks 8..13, then
        // recover CH6 at nonce 79 on the other hop. F500 has 2 ms ticks.
        const int index = (int)(&v - flrc);
        if (index < 8) {
            constexpr const char* syncWide[] = {
                "cb05898f3452917787c87cbdf2f468408f74d38e1eeb8720a2f5700",
                "cb05898feba1bd7787c87fc142f468408f743bb6dad39cd236298e7",
                "cb05898fe664b67787c8714f32f468408f743b5087f1d113804139c",
                "cb05898f39979a7787c8723382f468408f74d36843c9cae1149dc7b",
                "cb05898837c6c67787c87141bcbd2d308f74dd00bf4a571ca938a97",
                "cb058988dc6abd7787c87142c00d2d308f74dd39cdffe0f62ac677b",
                "cb0589880371767787c87f2ad97d2d308f74022c63c683fd7d65457",
                "cb058988e8dd0d7787c87f29a5cd2d308f74021511733417fe9b9bb",
            };
            constexpr const char* rcWide[2][8] = {
                {
                    "cb05898f3ae63e0f8a7c98c14c798f8d56ef9a3fcba077d08e5bb00",
                    "cb05898f0e8ea20f8a7c98c14c798f8d56e1f18656d637a53af4197",
                    "cb05898fd2de120f8a7c98c14c798f8d56e28e4a006da3b75b4a127",
                    "cb05898febaca90f8a7c98c14c798f8d56dbfc193bd68ba4ca6482c",
                    "cb05898f37fc190f8a7c98c14c798f8d56d883d56d6d1fb6abda89c",
                    "cb05898f0394850f8a7c98c14c798f8d56d6e86cf01b5fc31f7520b",
                    "cb05898fdfc4350f8a7c98c14c798f8d56d597a0a6a0cbd17ecb2bb",
                    "cb05898f37cbd20f8a7c98c14c798f8d5609f375c8853589bf8765c",
                }, {
                    "cb058988e65e690f8a7c98c14c798f8d56ef717b5919f63b907ea5c",
                    "cb05898837cbd20f8a7c98c14c798f8d56e1c8cee047ed7b8b1b65c",
                    "cb0589883a0ed90f8a7c98c14c798f8d56e2b967531e576d72f3a97",
                    "cb058988e681450f8a7c98c14c798f8d56db19384c8d244b4c1750b",
                    "cb058988d195690f8a7c98c14c798f8d56d86b3f9c37c8465855bb0",
                    "cb0589880000d20f8a7c98c14c798f8d56d6d28a2569d30643307b0",
                    "cb058988e681450f8a7c98c14c798f8d56d5ad9a19bd317f0c702bb",
                    "cb058988df1b190f8a7c98c14c798f8d5609c72a927ae123556aa27",
                }
            };
            constexpr int ticks[] = {1, 2, 3, 4, 5, 6, 7, 14};
            const int period = index % 4 == 1 ? 16000 : 8000;
            x.assign(14 * period + 20000, cf32{});
            burst(7100, 1426000, syncWide[index]);
            for (int i = 0; i < 8; ++i)
                burst(7100 + ticks[i] * period, -574000, rcWide[index / 4][i]);
            addNoise(x, .002);
            RcLinkReceiver rx;
            rx.setCenterHz(2440e6);
            rx.setProtocols(Elrs);
            rx.setElrsRateHz(RcLinkReceiver::kFlrcOnly);
            rx.setBindingPhrase("UID:101,187,203,5,137,140");
            const auto t = run(rx, x, fs);
            CHECK(t.elrsValid == 9 && t.devices.size() == 1, "Wide %s %s frames", v.version, v.rate);
            if (t.devices.empty()) continue;
            const auto& c = t.devices.front().channels;
            CHECK(c.mode == ElrsChannels::Wide && c.power == 6 && c.count == 12, "Wide %s %s layout", v.version, v.rate);
            constexpr int expected[] = {427, 179, 833, 344, 1, 14, 7, 1, 2, 3, 4, 5};
            for (int i = 0; i < 12; ++i)
                CHECK(c.maxima[i] && c.values[i] == expected[i], "Wide %s %s CH%d = %d", v.version, v.rate, i+1, c.values[i]);
            if (index == 0) {
                rx.setBindingPhrase("UID:101,187,203,5,137,256");
                RcTelemetry cleared;
                CHECK(rx.telemetry(cleared, t.seq) && !cleared.phraseSet && cleared.devices.front().channels.count == 0 &&
                      cleared.devices.front().lastDetail.empty() && count(cleared, "RC or link stats") == 0, "invalid UID clears channels");
                for (const char* invalid : {"UID:", "UID:1,2,3,4,5", "UID:1,2,3,4,5,6,7", "UID:1,2,3,4,5,-1",
                                            "UID:1,2,3,4,5,6x", "UID:1,2,3,4,,6", "UID:1,2,3,4,5,6,"})
                    CHECK(!parseElrsUid(invalid), "reject %s", invalid);
                rx.setBindingPhrase("UID: 0 , 1, 2, 3, 4, 255 ");
                CHECK(rx.telemetry(cleared, t.seq) && cleared.phraseSet, "allow spaces and byte limits");
                rx.setBindingPhrase("");
                CHECK(rx.telemetry(cleared, t.seq) && !cleared.phraseSet, "forget UID");
            }
        }
    }
    return testSummary("rclink_rx");
}
