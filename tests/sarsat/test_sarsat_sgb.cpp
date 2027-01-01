// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// COSPAS-SARSAT second-generation beacons (C/S T.018): the PRN segments against the 64 first chips of Table 2.2, the BCH generator and check against annex B.1,
// the worked example message (decoded fields, position, 23 hex ID), repair of 6 bit errors, then the receiver on the generated signal: clean, in noise,
// with carrier offsets, a chip rate error and at other sample rates. Noise alone must give nothing.
#include "dect2/sarsat/sarsat_gen.h"
#include "dect2/sarsat/sarsat_rx.h"
#include "dect2/sarsat/sarsat_incidents.h"
#include "dect2/sarsat/sarsat_tel.h"
#include "dect2/sarsat/sgb_proto.h"
#include "dect2/sarsat/sgb_rx.h"
#include <algorithm>
#include <chrono>
#include <functional>
#include <thread>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>
using namespace dect2;
using namespace dect2::sarsat;
#include "../common/test_util.h"

static std::string hex64(const std::vector<uint8_t>& c) {
    std::string s;
    for (int i = 0; i < 64; i += 4) { char b[2]; snprintf(b, sizeof b, "%X", (c[(size_t)i] << 3) | (c[(size_t)i + 1] << 2) | (c[(size_t)i + 2] << 1) | c[(size_t)i + 3]); s += b; }
    return s;
}
static std::vector<uint8_t> fromBin(const std::string& s) {
    std::vector<uint8_t> v;
    for (char c : s) if (c == '0' || c == '1') v.push_back((uint8_t)(c - '0'));
    return v;
}

static SarsatTelemetry run(const SynthConfig& cfg, double rate, double seconds, bool noiseOnly = false) {
    SarsatReceiver rx;
    rx.configure(rate);
    rx.setSignalOffset(-sarsatTuning().tuneOffsetHz);
    auto syn = makeSarsatSynth(cfg, rate);
    std::vector<cf32> buf(32768);
    SarsatTelemetry t;
    uint64_t seq = 0;
    unsigned s = 4242;
    for (double done = 0; done < seconds * rate; done += (double)buf.size()) {
        if (noiseOnly) {
            for (auto& v : buf) { s = s * 1664525u + 1013904223u; const float a = ((s >> 8) & 0xFFFF) / 65536.f - 0.5f; s = s * 1664525u + 1013904223u; v = cf32(a * 0.3f, (((s >> 8) & 0xFFFF) / 65536.f - 0.5f) * 0.3f); }
        } else syn->generate(buf.data(), buf.size());
        rx.feed(buf.data(), buf.size());
        SarsatTelemetry n;
        if (rx.telemetry(n, seq)) { seq = n.seq; t = n; }
    }
    return t;
}

static int countFound(const SarsatTelemetry& t, const char* what) {
    int found = 0;
    for (const SgbSpec& w : sgbTestBeacons()) {
        std::vector<uint8_t> bits = sgbEncode(w);
        Beacon ref;
        sgbDecode(bits, ref);
        bool ok = false;
        for (const SarsatEntry& e : t.log)
            if (e.b.second && e.b.hexId == ref.hexId && e.b.hasPos == ref.hasPos && std::fabs(e.b.lat - ref.lat) < 1e-9 && std::fabs(e.b.lon - ref.lon) < 1e-9 && e.b.rotId == ref.rotId && e.b.beaconType == ref.beaconType) { ok = true; break; }
        CHECK(ok, "%s: missing beacon %s", what, ref.hexId.c_str());
        found += ok;
    }
    int stray = 0;
    for (const SarsatEntry& e : t.log) {
        bool known = false;
        for (const SgbSpec& w : sgbTestBeacons()) { std::vector<uint8_t> b = sgbEncode(w); Beacon r; sgbDecode(b, r); known |= r.hexId == e.b.hexId; }
        if (!known) { stray++; printf("  stray %s snr %.1f cfo %.0f\n", e.b.hexId.c_str(), e.snrDb, e.cfoHz); }
    }
    CHECK(stray == 0, "%s: %d messages that were not sent", what, stray);
    return found;
}

// Background searches are finished and their results taken over by the next samples (one is enough)
static void settle(SarsatReceiver& rx) {
    for (int i = 0; i < 60000 && rx.searchBusy(); i++) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    CHECK(!rx.searchBusy(), "the background search ends");
    const cf32 silence{};
    rx.feed(&silence, 1);
}

int main() {
    // Table 2.2: the first 64 chips of the four segments
    CHECK(hex64(sgbPrn(false, false)) == "80000108421284A1", "normal I: %s", hex64(sgbPrn(false, false)).c_str());
    CHECK(hex64(sgbPrn(true, false)) == "3F8358BAD030F231", "normal Q: %s", hex64(sgbPrn(true, false)).c_str());
    CHECK(hex64(sgbPrn(false, true)) == "0F934A4D4CF3028D", "self-test I: %s", hex64(sgbPrn(false, true)).c_str());
    CHECK(hex64(sgbPrn(true, true)) == "14973DC716CDE124", "self-test Q: %s", hex64(sgbPrn(true, true)).c_str());
    // annex B.1: generator polynomial, and the worked example (202 information bits and the 48 bit check)
    CHECK(sgbGenerator() == 0x1C7EB85DF3C97ull, "generator %llx", (unsigned long long)sgbGenerator());
    const std::vector<uint8_t> info = fromBin("0000 0000 1110 0110 0000 1000 1111 0100 1100 1001 1000 0110 0001 1001 0110 0001 1000 1000 1010 0000 0100 0111 1100 0000 0000 0000 0000 0000 0000 0000 0000 0000 0000 0000 0000 1111 1111 1111 1100 0000 0001 0000 0000 1100 0001 1010 0000 0000 1001 0110 00");
    CHECK(info.size() == 202, "example length %zu", info.size());
    const uint64_t bch = sgbBch(info);
    CHECK(bch == 0x492A4FC57A49ull, "example BCH %llx", (unsigned long long)bch);
    std::vector<uint8_t> msg = info;
    for (int i = 47; i >= 0; i--) msg.push_back((uint8_t)((bch >> i) & 1));
    CHECK(sgbCorrect(msg) == 0, "example word is not clean");
    Beacon ex;
    CHECK(sgbDecode(msg, ex), "example does not decode");
    CHECK(ex.tac == 230 && ex.serial == 573 && ex.mid == 201 && ex.homing && !ex.rls, "example fields %d %d %d", ex.tac, ex.serial, ex.mid);
    CHECK(ex.hasPos && std::fabs(ex.lat - 48.793153539336956) < 2e-5 && std::fabs(ex.lon - 69.00875866413116) < 2e-5, "example position %.6f %.6f", ex.lat, ex.lon);
    CHECK(ex.beaconType == "ELT" && ex.rotId == 0, "example type %s rot %d", ex.beaconType.c_str(), ex.rotId);
    // annex B.2 lists the test protocol flag as 1 although bit 43 of the same example is 0: with the flag taken from bit 43 the last digits differ (...D0 against ...D8)
    CHECK(ex.hexId == "9934039823D000000000000", "example 23 hex ID %s", ex.hexId.c_str());
    // up to 6 errors are repaired, 7 are not claimed to be
    {
        for (int errs = 1; errs <= 6; errs++) {
            std::vector<uint8_t> w = msg;
            for (int k = 0; k < errs; k++) w[(size_t)((k * 37 + 5) % 250)] ^= 1;
            CHECK(sgbCorrect(w) == errs && w == msg, "%d errors not repaired", errs);
        }
        std::vector<uint8_t> w = msg;
        for (int k = 0; k < 9; k++) w[(size_t)((k * 29 + 3) % 250)] ^= 1;
        const std::vector<uint8_t> before = w;
        const int r = sgbCorrect(w);
        CHECK(r < 0 || w != msg, "9 errors gave the original back");
        (void)before;
    }
    // every test beacon: encode -> decode, positions, default position
    for (const SgbSpec& s : sgbTestBeacons()) {
        std::vector<uint8_t> b = sgbEncode(s);
        Beacon o;
        CHECK(sgbCorrect(b) == 0 && sgbDecode(b, o), "test beacon");
        CHECK(o.tac == s.tac && o.serial == s.serial && o.mid == s.mid && o.hasPos == s.hasPos && o.rotId == s.rotId && o.testProto == s.test, "fields of %s", o.hexId.c_str());
        if (s.hasPos) CHECK(std::fabs(o.lat - s.lat) < 2e-5 && std::fabs(o.lon - s.lon) < 2e-5, "position %.5f %.5f", o.lat, o.lon);
    }

    // two real over-the-air bursts from the CNES transmitters (issue #397, F4MLV): normal mode and self-test, system beacons (beacon type 7)
    {
        struct Real { const char* hex; const char* id; int tac, serial; double lat, lon; };
        const Real reals[2] = {
            {"BFFFA18C38C95C7BF00BD8DE00000000001FFFF0FFFF7FFFEF068A6AEAFB31B", "9C77FFFA18CF00000000000", 65534, 8588, 43.56052, 1.48087},
            {"3FFFE1A738C95C7BE00BD8BE00000000001FFFF0FFFF7FFFEF0470400A448FD", "9C77FFFE1A7F00000000000", 65535, 8615, 43.56049, 1.48080}};
        for (const Real& r : reals) {
            std::vector<uint8_t> w;
            for (int i = 2; i < 252; i++) w.push_back((uint8_t)((std::stoi(std::string(1, r.hex[i / 4]), nullptr, 16) >> (3 - i % 4)) & 1));   // 2 pad bits first
            Beacon o;
            CHECK(sgbCorrect(w) == 0 && sgbDecode(w, o), "real burst %s does not decode", r.id);
            CHECK(o.hexId == r.id && o.tac == r.tac && o.serial == r.serial && o.mid == 227 && o.country.find("France") != std::string::npos, "real burst ids %s %d %d %s", o.hexId.c_str(), o.tac, o.serial, o.country.c_str());
            CHECK(o.beaconType == "System beacon" && o.testProto && o.hasPos && std::fabs(o.lat - r.lat) < 2e-5 && std::fabs(o.lon - r.lon) < 2e-5, "real burst type/pos %s %.5f %.5f", o.beaconType.c_str(), o.lat, o.lon);
        }
    }

    // the receiver
    const double rate = 256000;
    const double seconds = 4 * 4.0 + 3;   // four bursts of 1 s, 3 s apart, and the ring that has to fill
    {
        SynthConfig cfg; cfg.snrDb = 30; cfg.modeOpt[2] = 1;
        countFound(run(cfg, rate, seconds), "clean");
    }
    {
        SynthConfig cfg; cfg.snrDb = 12; cfg.cfoHz = 6000; cfg.modeOpt[2] = 1;
        countFound(run(cfg, rate, seconds), "12 dB, +6 kHz");
    }
    {
        SynthConfig cfg; cfg.snrDb = 12; cfg.cfoHz = -9500; cfg.modeOpt[2] = 1;
        countFound(run(cfg, rate, seconds), "12 dB, -9.5 kHz");
    }
    {   // chip rate 25 ppm off (a LEO Doppler shift) and a 300 Hz offset
        SynthConfig cfg; cfg.snrDb = 15; cfg.cfoHz = 300; cfg.modeVal[0] = 25; cfg.modeOpt[2] = 1;
        countFound(run(cfg, rate, seconds), "chip rate +25 ppm");
    }
    {
        SynthConfig cfg; cfg.snrDb = 15; cfg.cfoHz = 2000; cfg.modeOpt[2] = 1;
        countFound(run(cfg, 1024000, seconds), "1.024 Msps");
        countFound(run(cfg, 2400000, seconds), "2.4 Msps");
    }
    {
        SynthConfig cfg; cfg.snrDb = 7; cfg.cfoHz = 1000; cfg.modeOpt[2] = 1;
        countFound(run(cfg, rate, seconds * 2), "7 dB");
    }
    {
        SynthConfig cfg;
        const SarsatTelemetry t = run(cfg, rate, 25, true);
        CHECK(t.log.empty(), "noise gave %zu messages", t.log.size());
    }
    // regression (#397): biased initial CFO hint (beyond lag-1 +-960 Hz pull-in) AND guaranteed Chase-only recovery (>6 low-confidence flipped bits)
    {
        const SgbSpec spec = sgbTestBeacons()[0];
        const std::vector<uint8_t> bits = sgbEncode(spec);
        Beacon ref;
        CHECK(sgbDecode(bits, ref), "regression ref");
        // Flip 8 trailing bits (indices 240..247) cleanly with small opposite-polarity amplitude (0.08x) so hard BCH (t=6) MUST fail while Chase recovers all 8
        std::vector<uint8_t> corrupted = bits;
        for (int k = 240; k < 248; k++) corrupted[(size_t)k] ^= 1;
        {
            std::vector<uint8_t> checkHard = corrupted;
            CHECK(sgbCorrect(checkHard) < 0, "hard BCH must fail on 8 corrupted bits");
        }
        std::vector<cf32> burst = sgbBurstSamples(corrupted, kSgbFs, 1030.0, true);
        // Attenuate symbols 145..148 (message bits 240..247) to 8% amplitude so those 8 flipped bits are unambiguously low-reliability
        const size_t att0 = (size_t)(145 * 256 * 4);
        const size_t att1 = std::min(burst.size(), (size_t)(149 * 256 * 4));
        for (size_t i = att0; i < att1; i++) burst[i] *= 0.08f;
        std::vector<cf32> sig(1000, cf32(0, 0));
        sig.insert(sig.end(), burst.begin(), burst.end());
        sig.resize(sig.size() + 2000, cf32(0, 0));
        SgbHit hit;
        // Pass a deliberately wrong +4500 Hz CFO hint (3.5 kHz off true +1030 Hz)
        CHECK(sgbDemodBurst(sig, 1000, 4500.0, hit), "biased CFO + 8-error Chase burst failed to decode");
        CHECK(hit.b.hexId == ref.hexId && hit.b.selfTest && hit.b.corrected == 8 && hit.b.fixedBits.size() == 8 &&
              std::fabs(hit.b.lat - ref.lat) < 1e-4 && std::fabs(hit.b.lon - ref.lon) < 1e-4 &&
              std::fabs(hit.cfoHz - 1030.0) < 5.0,
              "Chase recovery mismatch: id=%s st=%d corr=%d cfo=%.1f", hit.b.hexId.c_str(), (int)hit.b.selfTest, hit.b.corrected, hit.cfoHz);
    }
    // negative Chase tests (#397): severely truncated tail, high-confidence 8-bit corruption, and random payload with valid preamble MUST be rejected
    {
        const SgbSpec spec = sgbTestBeacons()[0];
        const std::vector<uint8_t> bits = sgbEncode(spec);
        // 1. Severely truncated burst: last 50 bits (25 symbols) zeroed out (>16 weak bits -> rejected)
        {
            std::vector<cf32> burst = sgbBurstSamples(bits, kSgbFs, 500.0, false);
            const size_t cut = (size_t)(125 * 256 * 4);
            for (size_t i = cut; i < burst.size(); i++) burst[i] = cf32(0, 0);
            std::vector<cf32> sig(1000, cf32(0, 0));
            sig.insert(sig.end(), burst.begin(), burst.end());
            sig.resize(sig.size() + 2000, cf32(0, 0));
            SgbHit hit;
            CHECK(!sgbDemodBurst(sig, 1000, 0.0, hit), "severely truncated burst (50 erased bits) must be rejected");
        }
        // 2. 8 full-amplitude (high-confidence) bit errors -> hard BCH fails and Chase must NOT overturn high-confidence bits
        {
            std::vector<uint8_t> corrupted = bits;
            for (int k = 10; k < 18; k++) corrupted[(size_t)k] ^= 1;
            std::vector<cf32> burst = sgbBurstSamples(corrupted, kSgbFs, -750.0, false);
            std::vector<cf32> sig(1000, cf32(0, 0));
            sig.insert(sig.end(), burst.begin(), burst.end());
            sig.resize(sig.size() + 2000, cf32(0, 0));
            SgbHit hit;
            CHECK(!sgbDemodBurst(sig, 1000, 0.0, hit), "8 high-confidence bit errors must be rejected");
        }
        // 3. Valid preamble followed by pseudo-random garbage payload -> must be rejected
        {
            std::vector<uint8_t> rnd(kSgbMsgBits);
            unsigned r = 0xDEADBEEFu;
            for (int k = 0; k < kSgbMsgBits; k++) { r = r * 1664525u + 1013904223u; rnd[(size_t)k] = (uint8_t)((r >> 24) & 1); }
            std::vector<cf32> burst = sgbBurstSamples(rnd, kSgbFs, 200.0, true);
            std::vector<cf32> sig(1000, cf32(0, 0));
            sig.insert(sig.end(), burst.begin(), burst.end());
            sig.resize(sig.size() + 2000, cf32(0, 0));
            SgbHit hit;
            CHECK(!sgbDemodBurst(sig, 1000, 0.0, hit), "valid preamble + random payload must be rejected");
        }
    }
    // regression (#397): setCenterHz() with 406.050 MHz file (offset 0), live radio at 406.028 MHz with tuneOffsetHz +20 kHz (off=-20 kHz, SGB at +2 kHz),
    // wide search odd channels (k=3) and wide search even channels (k=2 at 200 ksps: no center blind spot)
    {
        const SgbSpec spec = sgbTestBeacons()[1];
        const std::vector<uint8_t> bits = sgbEncode(spec);
        Beacon ref;
        CHECK(sgbDecode(bits, ref), "center ref");
        for (int mode = 0; mode < 4; mode++) {
            const double fs = (mode == 3) ? 200000.0 : 256000.0;
            const double centerHz = (mode == 1) ? 406.028e6 : 406.050e6;
            const double sigOff = (mode == 1) ? -20000.0 : 0.0;
            const double expectedBasebandHz = sigOff + (406.050e6 - centerHz);   // mode 1: -20k + 22k = +2 kHz!
            const double cfo = 1026.0;
            std::vector<cf32> burst = sgbBurstSamples(bits, fs, expectedBasebandHz + cfo, false);
            std::vector<cf32> sig((size_t)(fs * 0.8), cf32(0, 0));
            sig.insert(sig.end(), burst.begin(), burst.end());
            sig.resize(sig.size() + (size_t)(fs * (mode >= 2 ? 2.5 : 1.2)), cf32(0, 0));
            unsigned rng = 0xCAFEBABEu ^ (unsigned)mode;
            for (cf32& s : sig) {
                rng = rng * 1664525u + 1013904223u;
                const float a = (((rng >> 8) & 0xFFFF) / 65536.f - 0.5f) * 0.04f;
                rng = rng * 1664525u + 1013904223u;
                const float b = (((rng >> 8) & 0xFFFF) / 65536.f - 0.5f) * 0.04f;
                s += cf32(a, b);
            }
            SarsatReceiver rx;
            rx.setAsyncSearch(false);
            rx.configure(fs);
            rx.setSignalOffset(sigOff);
            rx.setCenterHz(centerHz);
            if (mode == 2) { rx.setWideMaxChannels(3); rx.setWideSearch(true); }
            if (mode == 3) { rx.setWideMaxChannels(2); rx.setWideSearch(true); }
            for (size_t i = 0; i < sig.size(); i += 32768)
                rx.feed(sig.data() + i, std::min<size_t>(32768, sig.size() - i));
            SarsatTelemetry tel;
            rx.telemetry(tel, 0);
            if (mode == 2) CHECK(tel.wideChannels == 3 && std::fabs(tel.wideSpanHz - 270e3) < 1.0, "wide k=3 span %.0f", tel.wideSpanHz);
            if (mode == 3) CHECK(tel.wideChannels == 2 && std::fabs(tel.wideSpanHz - 180e3) < 1.0, "wide k=2 span %.0f", tel.wideSpanHz);
            CHECK(tel.log.size() == 1 && tel.log[0].b.hexId == ref.hexId && std::fabs(tel.log[0].cfoHz - cfo) < 15.0,
                  "center mode %d: count=%zu cfo=%.1f (expected %.1f)", mode, tel.log.size(), tel.log.empty() ? 0.0f : tel.log[0].cfoHz, cfo);
        }
        // wide search toggled mid-stream (after 2 s) with even k=2 and small chunk sizes: parent SGB and kids share one sample-exact clock
        for (size_t preChunk : {32768u, 1u}) {
            const double fs = 256000.0;
            SarsatReceiver rx;
            rx.setAsyncSearch(false);
            rx.configure(fs);
            rx.setCenterHz(406.050e6);
            std::vector<cf32> pre((size_t)(fs * 2.0), cf32(0, 0));
            for (size_t i = 0; i < pre.size(); i += 32768) rx.feed(pre.data() + i, std::min<size_t>(32768, pre.size() - i));
            rx.setWideMaxChannels(2);
            rx.setWideSearch(true);
            std::vector<cf32> gap((size_t)(fs * 0.5), cf32(0, 0));
            for (size_t i = 0; i < gap.size(); i += preChunk) rx.feed(gap.data() + i, std::min<size_t>(preChunk, gap.size() - i));
            std::vector<cf32> burst = sgbBurstSamples(bits, fs, 20000.0, false);
            std::vector<cf32> sig((size_t)(fs * 0.3), cf32(0, 0));
            sig.insert(sig.end(), burst.begin(), burst.end());
            sig.resize(sig.size() + (size_t)(fs * 2.5), cf32(0, 0));
            for (size_t i = 0; i < sig.size(); i += 32768) rx.feed(sig.data() + i, std::min<size_t>(32768, sig.size() - i));
            SarsatTelemetry tel;
            rx.telemetry(tel, 0);
            CHECK(tel.log.size() == 1 && tel.log[0].b.hexId == ref.hexId && std::fabs(tel.log[0].cfoHz - 20000.0) < 25.0 &&
                  std::fabs(tel.log[0].timeSec - 3.8) < 0.15,
                  "mid-stream wide k=2 chunk=%zu dedup: count=%zu cfo=%.1f t=%.3f", preChunk, tel.log.size(),
                  tel.log.empty() ? 0.0f : tel.log[0].cfoHz, tel.log.empty() ? 0.0 : tel.log[0].timeSec);
        }
        // Distinct beacons in adjacent channels can finish within one duplicate window.
        {
            const double fs = 256000.0;
            SarsatReceiver rx;
            rx.setAsyncSearch(false);
            rx.configure(fs);
            rx.setCenterHz(406.050e6);
            rx.setWideMaxChannels(3);
            rx.setWideSearch(true);
            const auto otherBits = sgbEncode(sgbTestBeacons()[0]);
            Beacon other;
            CHECK(sgbDecode(otherBits, other) && other.hexId != ref.hexId, "second beacon reference");
            std::vector<cf32> sig((size_t)(3.6 * fs));
            const auto a = sgbBurstSamples(bits, fs, -90000.0, false);
            const auto b = sgbBurstSamples(otherBits, fs, 90000.0, false);
            std::copy(a.begin(), a.end(), sig.begin() + (size_t)(0.5 * fs));
            std::transform(b.begin(), b.end(), sig.begin() + (size_t)(0.8 * fs), sig.begin() + (size_t)(0.8 * fs), std::plus<cf32>());
            for (size_t off = 0; off < sig.size(); off += 2560) rx.feed(sig.data() + off, std::min<size_t>(2560, sig.size() - off));
            SarsatTelemetry tel;
            rx.telemetry(tel, 0);
            CHECK(tel.blocksOk == 2 && tel.log.size() == 2 && tel.log[0].b.hexId == other.hexId &&
                  tel.log[1].b.hexId == ref.hexId, "distinct overlapping SGB hits count=%zu", tel.log.size());
            rx.configure(fs);
            rx.setWideSearch(false);
            rx.feed(sig.data(), 1);
            rx.telemetry(tel, 0);
            CHECK(tel.wideChannels == 0 && tel.wideSpanHz == 0, "narrow after reconfigure");
        }
        // Retire a channel after a full burst but before its first scheduled FFT.
        for (bool async : {false, true}) {
            const double fs = 256000.0;
            SarsatReceiver rx;
            rx.setAsyncSearch(async);
            rx.configure(fs);
            rx.setCenterHz(406.028e6);
            rx.setWideMaxChannels(2);
            rx.setWideSearch(false);
            auto burst = sgbBurstSamples(bits, fs, 22000.0, false);
            std::vector<cf32> sig((size_t)(1.5 * fs));
            std::copy(burst.begin(), burst.end(), sig.begin() + (size_t)(0.4 * fs));
            rx.feed(sig.data(), sig.size());
            rx.setWideSearch(true);
            rx.feed(sig.data(), 1);
            SarsatTelemetry tel;
            // #771: with the search in the background the change of channels hands the last look over and does not wait for it
            if (async) CHECK(rx.telemetry(tel, 0) && tel.blocksOk == 0, "the change of channels searched on the feeding thread");
            rx.setWideSearch(false);
            std::vector<cf32> silence((size_t)(2 * fs));
            rx.feed(silence.data(), silence.size());
            settle(rx);
            rx.telemetry(tel, 0);
            CHECK(tel.blocksOk == 1 && tel.log.size() == 1 && tel.log.front().b.hexId == ref.hexId &&
                  std::fabs(tel.log.front().timeSec - 1.4) < 0.15, "retire before first FFT async=%d count=%zu", async, tel.log.size());
        }
        // At exactly two input samples per SGB sample the demodulator needs only 16 extra samples.
        for (bool async : {false, true}) for (int tail : {16, 31, 32}) for (bool scheduled : {false, true}) {
            const double fs = 307200.0;
            SarsatReceiver rx;
            rx.setAsyncSearch(async);
            rx.configure(fs);
            rx.setWideSearch(false);
            // Also end exactly on the first scheduled FFT, when the last look is not repeated.
            const size_t count = (size_t)fs + 2 * tail;
            const auto burst = sgbBurstSamples(bits, fs, 22000.0, false);
            std::vector<cf32> sig(scheduled ? 2 * 262144 : count);
            std::copy_n(burst.begin(), count, sig.end() - (ptrdiff_t)count);
            rx.feed(sig.data(), sig.size());
            rx.setWideSearch(true);
            const cf32 silence{};
            rx.feed(&silence, 1);
            settle(rx);
            SarsatTelemetry tel;
            rx.telemetry(tel, 0);
            CHECK(tel.blocksOk == 1 && tel.log.size() == 1 && tel.log.front().b.hexId == ref.hexId,
                  "short final look async=%d tail=%d scheduled=%d count=%zu", async, tail, scheduled, tel.log.size());
        }
        // Retire channels immediately after the first async look.
        for (int k : {0, 2, 3}) {
            const double fs = 256000.0;
            SarsatReceiver rx;
            rx.setAsyncSearch(true);
            rx.configure(fs);
            rx.setCenterHz(406.050e6);
            rx.setWideMaxChannels(k ? k : 2);
            rx.setWideSearch(k != 0);
            auto burst = sgbBurstSamples(bits, fs, k == 2 ? 20000.0 : 0.0, false);
            std::vector<cf32> sig((size_t)(1.8 * fs));
            std::copy(burst.begin(), burst.end(), sig.begin() + (size_t)(0.4 * fs));
            rx.feed(sig.data(), sig.size());
            rx.setWideSearch(k == 0);
            rx.feed(sig.data(), 1);
            settle(rx);
            SarsatTelemetry tel;
            rx.telemetry(tel, 0);
            CHECK(tel.blocksOk == 1 && tel.log.size() == 1 && tel.log.front().b.hexId == ref.hexId &&
                  std::fabs(tel.log.front().timeSec - 1.4) < 0.15, "async channel handoff k=%d count=%zu", k, tel.log.size());
            rx.setWideSearch(k != 0);
            rx.feed(sig.data(), 1);
            settle(rx);
            rx.telemetry(tel, 0);
            CHECK(tel.blocksOk == 1, "no duplicate after async channel handoff k=%d", k);
            // Replaying the same burst on a new input stream is a separate hit.
            rx.configure(fs);
            rx.feed(sig.data(), sig.size());
            rx.setWideSearch(k == 0);
            rx.feed(sig.data(), 1);
            settle(rx);
            rx.telemetry(tel, 0);
            CHECK(tel.blocksOk == 2 && tel.log.size() == 2 && tel.log.front().b.hexId == ref.hexId,
                  "same SGB after configure k=%d count=%zu", k, tel.log.size());
        }
        // A hit already decoded by a wide channel is still in the 1.5 s duplicate window when we leave wide mode.
        for (int k : {2, 3}) {
            const double fs = 256000.0;
            SarsatReceiver rx;
            rx.setAsyncSearch(false);
            rx.configure(fs);
            rx.setCenterHz(406.050e6);
            std::vector<cf32> quiet((size_t)fs);
            rx.feed(quiet.data(), quiet.size());
            rx.setWideMaxChannels(k);
            rx.setWideSearch(true);
            rx.feed(quiet.data(), 1024);
            SarsatTelemetry tel;
            rx.telemetry(tel, 0);
            CHECK(tel.timeSec >= 1.0, "parent clock rewound on wide entry k=%d", k);
            auto burst = sgbBurstSamples(bits, fs, 0.0, false);
            rx.feed(quiet.data(), 101376);
            rx.feed(burst.data(), burst.size());
            rx.feed(quiet.data(), quiet.size());
            rx.telemetry(tel, 0);
            CHECK(tel.log.empty(), "expected pending duplicate window k=%d", k);
            rx.setWideSearch(false);
            rx.feed(quiet.data(), 1);
            rx.telemetry(tel, 0);
            CHECK(tel.wideChannels == 0 && tel.dataValid && tel.blocksOk == 1 && tel.bursts == 1 &&
                  tel.log.size() == 1 && tel.log.front().b.hexId == ref.hexId && std::fabs(tel.log.front().timeSec - 2.4) < 0.15,
                  "missing pending hit on wide exit k=%d count=%zu", k, tel.log.size());
            rx.setWideSearch(true);
            rx.feed(quiet.data(), quiet.size());
            rx.telemetry(tel, 0);
            CHECK(tel.blocksOk == 1 && tel.log.size() == 1, "duplicate on re-entry k=%d", k);
        }
        // leaving wide search (k=2 and k=3) back to narrow keeps SGB timestamps aligned to stream time (#397)
        for (int k : {2, 3}) {
            const double fs = 256000.0;
            SarsatReceiver rx;
            rx.setAsyncSearch(false);
            rx.configure(fs);
            rx.setCenterHz(406.050e6);
            std::vector<cf32> z2((size_t)(fs * 2.0), cf32(0, 0));
            for (size_t i = 0; i < z2.size(); i += 32768) rx.feed(z2.data() + i, std::min<size_t>(32768, z2.size() - i));
            rx.setWideMaxChannels(k);
            rx.setWideSearch(true);
            for (size_t i = 0; i < z2.size(); i += 32768) rx.feed(z2.data() + i, std::min<size_t>(32768, z2.size() - i));
            rx.setWideSearch(false);
            std::vector<cf32> burst = sgbBurstSamples(bits, fs, 0.0, false);
            std::vector<cf32> sig((size_t)(fs * 0.8), cf32(0, 0));
            sig.insert(sig.end(), burst.begin(), burst.end());
            sig.resize(sig.size() + (size_t)(fs * 1.0), cf32(0, 0));
            for (size_t i = 0; i < sig.size(); i += 32768) rx.feed(sig.data() + i, std::min<size_t>(32768, sig.size() - i));
            SarsatTelemetry tel;
            rx.telemetry(tel, 0);
            // 2.0 s narrow + 2.0 s wide + 0.8 s lead + 1.0 s burst = 5.8 s
            CHECK(tel.log.size() == 1 && tel.log[0].b.hexId == ref.hexId && std::fabs(tel.log[0].timeSec - 5.8) < 0.15,
                  "wide(k=%d)->narrow SGB timestamp: count=%zu t=%.3f (expected 5.8)", k, tel.log.size(),
                  tel.log.empty() ? 0.0 : tel.log[0].timeSec);
        }
        // test-protocol SGB beacon sent with normal PRN (testProto=true, selfTest=false) must NOT trigger distress alert
        {
            sarsat::Beacon tb = ref;
            tb.selfTest = false;
            tb.testProto = true;
            SarsatIncidents inc;
            inc.add(tb, 5.0);
            inc.add(tb, 55.0);
            const auto l = inc.list();
            CHECK(l.size() == 1 && l[0].tests == 2 && l[0].bursts == 0 && !l[0].alert,
                  "test-protocol normal-PRN SGB must count as test without alert (tests=%d bursts=%d alert=%d)",
                  l.empty() ? -1 : l[0].tests, l.empty() ? -1 : l[0].bursts, l.empty() ? -1 : (int)l[0].alert);
        }
        // the words the details and the report put after a test message (a self-test burst wins over the protocol flag)
        {
            sarsat::Beacon tb = ref;
            tb.selfTest = tb.testProto = false;
            CHECK(std::string(testNote(tb)).empty(), "a real message has no test note");
            tb.testProto = true;
            CHECK(std::string(testNote(tb)) == " (test protocol)", "test protocol note: %s", testNote(tb));
            tb.selfTest = true;
            CHECK(std::string(testNote(tb)) == " (self-test burst)", "self-test note: %s", testNote(tb));
        }
        // Clear while the worker still has the last look at a replaced channel: what it held does not come back
        {
            const double fs = 256000.0;
            SarsatReceiver rx;
            rx.setAsyncSearch(true);
            rx.configure(fs);
            rx.setCenterHz(406.050e6);
            rx.setWideMaxChannels(2);
            rx.setWideSearch(true);
            auto burst = sgbBurstSamples(bits, fs, 0.0, false);
            std::vector<cf32> sig((size_t)(1.8 * fs));
            std::copy(burst.begin(), burst.end(), sig.begin() + (size_t)(0.4 * fs));
            rx.feed(sig.data(), sig.size());
            rx.setWideSearch(false);
            rx.feed(sig.data(), 1);   // hands the last look over
            rx.clearResults();
            settle(rx);
            SarsatTelemetry tel;
            rx.telemetry(tel, 0);
            CHECK(tel.log.empty() && tel.blocksOk == 0 && tel.bursts == 0, "a cleared burst came back (count=%zu)", tel.log.size());
        }
        // a first-generation burst whose search is still with a replaced channel's own worker is not lost
        {
            const double fs = 256000.0;
            const Spec spec = testBeacons().front();
            std::vector<uint8_t> frame = encode(spec);
            Beacon want;
            decode(frame, want);
            SarsatReceiver rx;
            rx.setAsyncSearch(true);
            rx.configure(fs);
            rx.setWideMaxChannels(2);
            rx.setWideSearch(true);
            const auto burst = burstSamples(encode(spec), fs, 30000.0);   // in the upper channel only
            std::vector<cf32> sig((size_t)(2.5 * fs));
            std::copy(burst.begin(), burst.end(), sig.begin() + (size_t)(1.0 * fs));   // the noise floor is learnt first
            bool searching = false;
            for (size_t i = 0; i < sig.size() && !searching; i += 1024) {
                rx.feed(sig.data() + i, std::min<size_t>(1024, sig.size() - i));
                searching = rx.searchBusy();
            }
            CHECK(searching, "no first-generation search was started");
            rx.setWideSearch(false);   // the channel is not fed again: only the hand-over can collect the result
            rx.feed(sig.data(), 1);
            settle(rx);
            SarsatTelemetry tel;
            rx.telemetry(tel, 0);
            CHECK(tel.blocksOk == 1 && tel.log.size() == 1 && tel.log.front().b.hexId == want.hexId, "first-generation burst lost at the change of channels (count=%zu)", tel.log.size());
        }
        // wide search keeps full 90 kHz/channel span for FGB (8 channels = 720 kHz at 1 Msps)
        {
            SarsatReceiver rx;
            rx.setAsyncSearch(false);
            rx.configure(1e6);
            rx.setWideMaxChannels(8);
            rx.setWideSearch(true);
            std::vector<cf32> z(4096, cf32(0, 0));
            rx.feed(z.data(), z.size());
            SarsatTelemetry tel;
            rx.telemetry(tel, 0);
            CHECK(tel.wideChannels == 8 && std::fabs(tel.wideSpanHz - 720e3) < 1.0, "wide k=8 span %.0f ch %d", tel.wideSpanHz, tel.wideChannels);
        }
    }
    return testSummary("test_sarsat_sgb");
}
