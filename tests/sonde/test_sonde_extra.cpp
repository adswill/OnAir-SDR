// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// iMet-1/4, iMet-54, MRZ and iMS-100: frame layouts, FEC, CRC and sync on symbol streams in both polarities, with bit errors, and the iMet AFSK through the channel's tone
// detector with noise. Simulated signals only.
#include "dect2/sonde/sonde_bits.h"
#include <bit>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <random>
#include <string>
using namespace dect2;
#include "../common/test_util.h"
#undef CHECK
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

static SondeTruth truth() {
    SondeTruth t;
    t.frame = 321; t.lat = 54.6789; t.lon = 25.2791; t.altM = 12345.6; t.vSpeed = 5.2; t.hSpeed = 11.0; t.headingDeg = 88.0; t.sats = 11;
    t.unixTime = (double)((int64_t)time(nullptr) / 86400 * 86400 + 12 * 3600 + 34 * 60 + 56); t.tempC = -42.5; t.humidity = 33.5; t.pressureHpa = 205.25; t.batteryV = 3.1;
    return t;
}
static bool near(double a, double b, double e) { return std::fabs(a - b) <= e; }

static void imetBitsTest() {
    SondeTruth t = truth();
    auto b = imetBits(t);
    auto d = makeImetDecoder();
    std::vector<SondeFix> out;
    d->push(b.data(), b.size(), 0, out);
    CHECK(out.size() == 1);
    if (out.size() == 1) {
        const SondeFix& o = out[0];
        CHECK(o.crcOk && o.hasPos && near(o.lat, t.lat, 1e-4) && near(o.lon, t.lon, 1e-4) && near(o.altM, t.altM, 0.6));
        CHECK(o.hasTemp && near(o.tempC, t.tempC, 0.01) && near(o.humidity, t.humidity, 0.01) && near(o.pressureHpa, t.pressureHpa, 0.01) && near(o.batteryV, 3.1, 0.01));
        CHECK(o.sats == 11 && o.frame == 321 && o.hasTime && near(fmod(o.unixTime, 86400), 12 * 3600 + 34 * 60 + 56, 0.01));
    }
    b[200] ^= 1;   // a CRC error loses the packet
    auto d2 = makeImetDecoder(); out.clear(); d2->push(b.data(), b.size(), 0, out);
    CHECK(out.empty() || !out[0].hasTemp);
}

static void mrzTest() {
    SondeTruth t = truth();
    for (bool ll : {false, true}) for (int inv = 0; inv < 2; inv++) {
        auto d = makeMrzDecoder();
        std::vector<SondeFix> out;
        for (int sub : {0xC, 0xD, 0x1}) {
            auto s = mrzSymbols(t, sub, ll);
            if (inv) for (auto& x : s) x = !x;
            std::vector<uint8_t> pad(50, inv ? 0 : 1);
            d->push(pad.data(), pad.size(), 0, out);
            d->push(s.data(), s.size(), 0, out);
        }
        CHECK(out.size() == 3);
        if (!out.empty()) {
            const SondeFix& o = out.back();
            CHECK(o.crcOk && o.hasPos && near(o.lat, t.lat, 1e-4) && near(o.lon, t.lon, 1e-4) && near(o.altM, t.altM, ll ? 0.02 : 0.1));
            CHECK(o.serial == "MRZ-11223-4455");
            CHECK(o.hasTemp && near(o.tempC, t.tempC, 0.01) && near(o.humidity, t.humidity, 0.01) && o.sats == 11);
        }
    }
}

// 4.0: the MRZ config sub-frames C and D (the serial) survive the reset after a pause, and expire after 5 minutes of stream time
// 4.9 (#733): the lat/lon layout's T/RH words (bytes 26 and 28), fixed bytes as the reference reads them: T = -53.65 C (0xEB0B), RH = 41.13 % (0x1011)
static uint16_t crc16(const uint8_t* d, size_t n) {
    uint16_t c = 0xFFFF;
    for (size_t i = 0; i < n; i++) { c ^= d[i]; for (int b = 0; b < 8; b++) c = (c & 1) ? (uint16_t)((c >> 1) ^ 0xA001) : (uint16_t)(c >> 1); }
    return c;
}
static void mrzLatLonPtu() {
    SondeTruth t = truth();
    uint8_t f[51];
    const auto fb = mrzFrameBytes(t, 0x1, true);
    std::copy(fb.begin(), fb.end(), f);
    f[26] = 0x0B; f[27] = 0xEB; f[28] = 0x11; f[29] = 0x10;
    const uint16_t c = crc16(f + 3, 42); f[45] = (uint8_t)(c & 255); f[46] = (uint8_t)(c >> 8);
    SondeFix o;
    CHECK(mrzParseFrame(f, sizeof f, o) && o.hasTemp && near(o.tempC, -53.65, 1e-6) && o.hasHumidity && near(o.humidity, 41.13, 1e-6));
    // 0x8000 (-327.68 C) is not a temperature: dropped
    f[26] = 0x00; f[27] = 0x80;
    const uint16_t c2 = crc16(f + 3, 42); f[45] = (uint8_t)(c2 & 255); f[46] = (uint8_t)(c2 >> 8);
    SondeFix o2;
    CHECK(mrzParseFrame(f, sizeof f, o2) && !o2.hasTemp);
}

// #733: MRZ-N1 raw ADC temperature and humidity calibration fallback from config sub-frames 0..8
static std::vector<uint8_t> mrzSymbolsFromFrame(const uint8_t f[51]) {
    std::vector<uint8_t> s;
    auto put = [&s](uint8_t v) { for (int i = 7; i >= 0; i--) { const int b = (v >> i) & 1; s.push_back((uint8_t)b); s.push_back((uint8_t)!b); } };
    for (int r = 0; r < 2; r++) {
        for (int i = 0; i < (r == 0 ? 3 : 1); i++) put(0xAA);
        for (size_t b = 1; b < 51; b++) put(f[b]);
    }
    return s;
}
static void mrzAdcPtuFallback() {
    auto put32 = [](uint8_t* p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); };
    const auto word = [](float value) { return std::bit_cast<uint32_t>(value); };
    // Realistic calibration words: NTC + ADC_T (0..5) and HIH-4000 ADC_H (6..8); C_adcH=1200 contributes ~5% RH to distinguish it from A_adcH
    const float cal[9] = {
        0.02f, 3450.0f, 0.0f,       // calA, calB, calC
        0.0f, 1.0f, 0.0f,           // A_adcT, B_adcT, C_adcT
        -2.04775e-8f, 0.996185f, 1200.0f  // A_adcH, B_adcH, C_adcH
    };
    // Target T = -20 C -> Rt = calA * exp(calB / (T + 273.15 + calC)), poly = 32767 * Rt / (100000 + Rt)
    const double targetT = -20.0;
    const double rt = cal[0] * std::exp(cal[1] / (targetT + 273.15 + cal[2]));
    const double adcT = 32767.0 * rt / (100000.0 + rt);
    const uint32_t rawAdcT = (uint32_t)std::llround(adcT * 100.0);
    // Target RH = 45 % at -20 C -> K = 0.1515 + 0.00636 * (1.05460 - 0.00216 * T) * RH
    const double targetRh = 45.0;
    const double kWant = 0.1515 + 0.00636 * (1.05460 - 0.00216 * targetT) * targetRh;
    const double poly2Want = kWant * 32767.0;
    // Solve A*x^2 + B*x + (C - poly2Want) = 0 (positive root near poly2Want/B)
    const double disc = cal[7] * cal[7] - 4.0 * cal[6] * (cal[8] - poly2Want);
    const double adcH = (-cal[7] + std::sqrt(disc)) / (2.0 * cal[6]);
    const uint32_t rawAdcH = (uint32_t)std::llround(adcH * 100.0);

    for (bool ll : {false, true}) {
        auto d = makeMrzDecoder();
        std::vector<SondeFix> out;
        SondeTruth t = truth();
        const int ofs = ll ? -3 : 0;
        const int crcLen = ll ? 42 : 45;
        auto sendSub = [&](int sub, uint32_t cfgWord, bool clearT, bool clearH, uint32_t adct, uint32_t adch, double tm) {
            auto fb = mrzFrameBytes(t, sub, ll);
            uint8_t f[51];
            std::copy(fb.begin(), fb.end(), f);
            if (clearT) { f[29 + ofs] = 0x00; f[30 + ofs] = 0x80; }   // -327.68 C (invalid)
            if (clearH) { f[31 + ofs] = 0x00; f[32 + ofs] = 0x80; }   // -327.68 % (invalid)
            put32(f + 35 + ofs, adct);
            put32(f + 39 + ofs, adch);
            put32(f + 44 + ofs, cfgWord);
            const uint16_t c = crc16(f + 3, (size_t)crcLen);
            f[3 + crcLen] = (uint8_t)(c & 255); f[4 + crcLen] = (uint8_t)(c >> 8);
            const auto sym = mrzSymbolsFromFrame(f);
            d->push(sym.data(), sym.size(), tm, out);
        };
        // Send sub-frames 0..8 with both T16 and H16 invalid
        double tm = 1.0;
        for (int sub = 0; sub < 9; sub++) {
            sendSub(sub, word(cal[sub]), true, true, rawAdcT, rawAdcH, tm);
            tm += 1.0;
        }
        CHECK(out.size() == 9);
        if (out.size() == 9) {
            // Sub-frame 5 completes T calibration; sub-frame 8 completes RH calibration and T still works after bits 6..8 are set
            CHECK(!out[4].hasTemp && !out[4].hasHumidity);
            CHECK(out[5].hasTemp && near(out[5].tempC, targetT, 0.05) && !out[5].hasHumidity);
            CHECK(out[8].hasTemp && near(out[8].tempC, targetT, 0.05));
            CHECK(out[8].hasHumidity && near(out[8].humidity, targetRh, 0.1));
        }
        // Out-of-range humidity (< -10% or > 120%) is rejected; slight overshoot (105% -> 100%, -5% -> 0%) clamps
        const double denomT = 0.00636 * (1.05460 - 0.00216 * targetT);
        auto rawForRh = [&](double rh) -> uint32_t {
            const double p2 = (0.1515 + denomT * rh) * 32767.0;
            const double dd = cal[7] * cal[7] - 4.0 * cal[6] * (cal[8] - p2);
            return (uint32_t)std::llround(((-cal[7] + std::sqrt(dd)) / (2.0 * cal[6])) * 100.0);
        };
        sendSub(0xA, 0, true, true, rawAdcT, rawForRh(105.0), tm + 1.0);
        CHECK(out.size() == 10 && out.back().hasHumidity && near(out.back().humidity, 100.0, 1e-6));
        sendSub(0xB, 0, true, true, rawAdcT, rawForRh(-5.0), tm + 2.0);
        CHECK(out.size() == 11 && out.back().hasHumidity && near(out.back().humidity, 0.0, 1e-6));
        sendSub(0xA, 0, true, true, rawAdcT, rawForRh(125.0), tm + 3.0);
        CHECK(out.size() == 12 && !out.back().hasHumidity);
        sendSub(0xB, 0, true, true, rawAdcT, 0u, tm + 4.0);   // K ~ 0.036 -> rh < -15 -> rejected
        CHECK(out.size() == 13 && !out.back().hasHumidity);

        // Valid H16 takes precedence over ADC_H fallback
        sendSub(0xA, 0, true, false, rawAdcT, rawAdcH, tm + 5.0);
        CHECK(out.size() == 14 && out.back().hasHumidity && near(out.back().humidity, t.humidity, 0.01));

        // Non-finite calibration word (+INFINITY on calA or NAN on B_adcH) is rejected and clears the valid bit
        sendSub(0, word(INFINITY), true, true, rawAdcT, rawAdcH, tm + 6.0);
        CHECK(out.size() == 15 && !out.back().hasTemp && !out.back().hasHumidity);
        sendSub(0xA, 0, true, true, rawAdcT, rawAdcH, tm + 6.5);   // different frame number (MRZ deduplicates identical consecutive frame#)
        sendSub(0, word(cal[0]), true, true, rawAdcT, rawAdcH, tm + 7.0);   // restore valid calA
        CHECK(out.size() == 17 && out.back().hasTemp && out.back().hasHumidity);
        sendSub(7, word(NAN), true, true, rawAdcT, rawAdcH, tm + 8.0);
        CHECK(out.size() == 18 && out.back().hasTemp && !out.back().hasHumidity);
        sendSub(0xA, 0, true, true, rawAdcT, rawAdcH, tm + 8.5);
        sendSub(7, word(cal[7]), true, true, rawAdcT, rawAdcH, tm + 9.0);   // restore valid B_adcH
        CHECK(out.size() == 20 && out.back().hasHumidity && near(out.back().humidity, targetRh, 0.1));

        // Calibration-only 5-minute timeout clears cached calibration even without serial C/D
        sendSub(0xA, 0, true, true, rawAdcT, rawAdcH, tm + 400.0);
        CHECK(out.size() == 21 && !out.back().hasTemp && !out.back().hasHumidity);

        // Partial serial (D only) expires after 5 minutes and does not merge with a later C
        auto dPartial = makeMrzDecoder();
        std::vector<SondeFix> outP;
        auto sendP = [&](int sub, uint32_t cfgWord, double tNow) {
            auto fb = mrzFrameBytes(t, sub, ll);
            uint8_t f[51]; std::copy(fb.begin(), fb.end(), f);
            f[31 + ofs] = 0x00; f[32 + ofs] = 0x80;
            put32(f + 39 + ofs, rawAdcH);
            put32(f + 44 + ofs, cfgWord);
            const uint16_t c = crc16(f + 3, (size_t)crcLen);
            f[3 + crcLen] = (uint8_t)(c & 255); f[4 + crcLen] = (uint8_t)(c >> 8);
            const auto sym = mrzSymbolsFromFrame(f);
            dPartial->push(sym.data(), sym.size(), tNow, outP);
        };
        sendP(0xD, 222u, 1.0);
        for (int sub = 6; sub < 9; sub++) sendP(sub, word(cal[sub]), 2.0 + sub);
        CHECK(!outP.empty() && outP.back().hasHumidity);
        sendP(0xC, 333u, 400.0);   // >300 s later: old D=222 and cal 6..8 expired
        CHECK(outP.back().serial.empty() && !outP.back().hasHumidity);

        // Serial change (C or D) clears cached calibration and emits frames without an ID until both halves are known
        sendP(0xD, 444u, 401.0);
        for (int sub = 6; sub < 9; sub++) sendP(sub, word(cal[sub]), 402.0 + sub);
        CHECK(outP.back().serial == "MRZ-333-444" && outP.back().hasHumidity);
        const size_t nBeforeSwitch = outP.size();
        sendP(0xC, 555u, 412.0);   // C changed -> clears D & cal, emits empty-serial CRC-ok frame to keep receiver channel alive
        CHECK(outP.size() == nBeforeSwitch + 1 && outP.back().serial.empty() && !outP.back().hasHumidity);
        // Even if waiting >30 s for new D, valid frames keep emitting with empty serial so SondeReceiver does not release the channel
        sendP(0x9, 0u, 422.0);
        sendP(0xA, 0u, 432.0);
        sendP(0x9, 0u, 445.0);
        CHECK(outP.size() == nBeforeSwitch + 4 && outP.back().serial.empty() && !outP.back().hasHumidity);
        sendP(0xD, 666u, 447.0);   // new D arrives -> confirmed new serial, old calibration cleared
        CHECK(outP.size() == nBeforeSwitch + 5 && outP.back().serial == "MRZ-555-666" && !outP.back().hasHumidity);

        // Refresh just one serial half. The other expires independently, invalidating even recent calibration.
        for (int fresh : {0xC, 0xD}) {
            dPartial = makeMrzDecoder();
            outP.clear();
            sendP(0xC, 111u, 0.0);
            sendP(0xD, 222u, 0.0);
            for (int tm = 10; tm <= 280; tm += 10) {
                sendP(fresh, fresh == 0xC ? 111u : 222u, tm);
                sendP(0xA, 0, tm + 1);
            }
            for (int sub = 6; sub < 9; sub++) sendP(sub, word(cal[sub]), 285.0 + sub);
            sendP(0x9, 0, 300.0);
            CHECK(outP.back().serial == "MRZ-111-222" && outP.back().hasHumidity);
            sendP(0xA, 0, 301.0);
            CHECK(outP.back().serial.empty() && !outP.back().hasHumidity);
            sendP(fresh == 0xC ? 0xD : 0xC, 333u, 302.0);
            CHECK(outP.back().serial == (fresh == 0xC ? "MRZ-111-333" : "MRZ-333-222"));
        }

        // Time rewind after an ordinary frame clears serial and calibration even if t > old calT_
        auto dRewind = makeMrzDecoder();
        std::vector<SondeFix> outR;
        auto sendR = [&](int sub, uint32_t cfgWord, double tNow) {
            auto fb = mrzFrameBytes(t, sub, ll);
            uint8_t f[51]; std::copy(fb.begin(), fb.end(), f);
            f[31 + ofs] = 0x00; f[32 + ofs] = 0x80;
            put32(f + 39 + ofs, rawAdcH);
            put32(f + 44 + ofs, cfgWord);
            const uint16_t c = crc16(f + 3, (size_t)crcLen);
            f[3 + crcLen] = (uint8_t)(c & 255); f[4 + crcLen] = (uint8_t)(c >> 8);
            const auto sym = mrzSymbolsFromFrame(f);
            dRewind->push(sym.data(), sym.size(), tNow, outR);
        };
        sendR(0xD, 444u, 0.0);
        for (int sub = 6; sub < 9; sub++) sendR(sub, word(cal[sub]), 1.0 + sub);
        sendR(0xA, 0u, 100.0);     // ordinary frame advances tPush_ to 100
        sendR(0xC, 777u, 50.0);    // rewind 100 -> 50 clears D=444 and cal 6..8
        CHECK(!outR.empty() && outR.back().serial.empty() && !outR.back().hasHumidity);

        // Incomplete frame held across a time rewind must be discarded so it cannot inject stale calibration after rewind
        auto dCut = makeMrzDecoder();
        std::vector<SondeFix> outCut;
        auto makeSym = [&](int sub, uint32_t cfgWord) {
            auto fb = mrzFrameBytes(t, sub, ll);
            uint8_t f[51]; std::copy(fb.begin(), fb.end(), f);
            f[31 + ofs] = 0x00; f[32 + ofs] = 0x80;
            put32(f + 39 + ofs, rawAdcH);
            put32(f + 44 + ofs, cfgWord);
            const uint16_t c = crc16(f + 3, (size_t)crcLen);
            f[3 + crcLen] = (uint8_t)(c & 255); f[4 + crcLen] = (uint8_t)(c >> 8);
            return mrzSymbolsFromFrame(f);
        };
        const auto s6 = makeSym(6, word(cal[6]));
        dCut->push(s6.data(), 53 * 16 - 1, 100.0, outCut);   // 1 symbol short of completing sub-frame 6
        CHECK(outCut.empty());
        const auto s7 = makeSym(7, word(cal[7]));
        dCut->push(s7.data(), s7.size(), 10.0, outCut);      // rewind discards incomplete sub-frame 6
        const auto s8 = makeSym(8, word(cal[8]));
        dCut->push(s8.data(), s8.size(), 11.0, outCut);
        CHECK(!outCut.empty() && !outCut.back().hasHumidity);

        // Incomplete frame held across a > 300 s forward time jump must also be discarded
        auto dFwd = makeMrzDecoder();
        std::vector<SondeFix> outFwd;
        dFwd->push(s6.data(), 53 * 16 - 1, 100.0, outFwd);
        CHECK(outFwd.empty());
        dFwd->push(s7.data(), s7.size(), 401.0, outFwd);
        dFwd->push(s8.data(), s8.size(), 402.0, outFwd);
        CHECK(!outFwd.empty() && !outFwd.back().hasHumidity);

        // Unrelated temperature sub-frame 0 arriving repeatedly must NOT extend humidity sub-frames 6..8 past 300 s
        auto dExp = makeMrzDecoder();
        std::vector<SondeFix> outExp;
        const auto s0 = makeSym(0, word(cal[0])), sC = makeSym(0xC, 111u), sD = makeSym(0xD, 222u), sA = makeSym(0xA, 0u);
        dExp->push(sC.data(), sC.size(), 1.0, outExp);
        dExp->push(sD.data(), sD.size(), 2.0, outExp);
        dExp->push(s6.data(), s6.size(), 3.0, outExp);
        dExp->push(s7.data(), s7.size(), 4.0, outExp);
        dExp->push(s8.data(), s8.size(), 5.0, outExp);
        CHECK(!outExp.empty() && outExp.back().hasHumidity);
        for (int tm = 20; tm < 305; tm += 20) {
            dExp->push(sC.data(), sC.size(), (double)tm, outExp);
            dExp->push(sD.data(), sD.size(), (double)(tm + 1), outExp);
            dExp->push(s0.data(), s0.size(), (double)(tm + 2), outExp);
        }
        outExp.clear();
        dExp->push(sA.data(), sA.size(), 310.0, outExp);
        CHECK(!outExp.empty() && outExp.back().serial == "MRZ-111-222" && !outExp.back().hasHumidity);

        // Valid T16 + missing H16 with only sub-frames 6..8 (no 0..5 needed) still computes RH using T16
        auto d2 = makeMrzDecoder();
        std::vector<SondeFix> out2;
        SondeTruth t2 = truth(); t2.tempC = targetT;
        auto sendSub2 = [&](int sub, uint32_t cfgWord) {
            auto fb = mrzFrameBytes(t2, sub, ll);
            uint8_t f[51]; std::copy(fb.begin(), fb.end(), f);
            f[31 + ofs] = 0x00; f[32 + ofs] = 0x80;
            put32(f + 39 + ofs, rawAdcH);
            put32(f + 44 + ofs, cfgWord);
            const uint16_t c = crc16(f + 3, (size_t)crcLen);
            f[3 + crcLen] = (uint8_t)(c & 255); f[4 + crcLen] = (uint8_t)(c >> 8);
            const auto sym = mrzSymbolsFromFrame(f);
            d2->push(sym.data(), sym.size(), 1.0 + sub, out2);
        };
        for (int sub = 6; sub < 9; sub++) sendSub2(sub, word(cal[sub]));
        CHECK(out2.size() == 3 && out2.back().hasTemp && out2.back().hasHumidity && near(out2.back().humidity, targetRh, 0.1));
    }
}

// 5.2 (#379): config sub-frame 0xF carries the date (ddmmyy); a fix after it is dated from the frame, not put on today's date
static void mrzDate() {
    SondeTruth t = truth();
    t.unixTime = 1678867750.0;   // 2023-03-15 08:09:10 UTC
    for (int ll = 0; ll < 2; ll++) {
        auto d = makeMrzDecoder();
        std::vector<SondeFix> out;
        auto s0 = mrzSymbols(t, 0x1, ll != 0); d->push(s0.data(), s0.size(), 0, out);   // before the date: today's date
        const size_t before = out.size();
        t.unixTime += 1;
        auto s1 = mrzSymbols(t, 0xF, ll != 0); d->push(s1.data(), s1.size(), 10, out);
        CHECK(before == 1 && out.size() == 2 && out[1].hasTime && near(out[1].unixTime, 1678867751.0, 0.01));
        t.unixTime += 1;
        auto s2 = mrzSymbols(t, 0x2, ll != 0); d->push(s2.data(), s2.size(), 20, out);
        CHECK(out.size() == 3 && near(out[2].unixTime, 1678867752.0, 0.01));
        t.unixTime = 1678867750.0;
    }
}

static void mrzConfigKept() {
    SondeTruth t = truth();
    auto d = makeMrzDecoder();
    std::vector<SondeFix> out;
    std::vector<uint8_t> pad(50, 1);
    double tm = 10;
    for (int sub : {0xC, 0xD, 0x1}) {
        auto s = mrzSymbols(t, sub, false);
        d->push(pad.data(), pad.size(), tm, out);
        d->push(s.data(), s.size(), tm, out);
        d->reset();   // the pause between bursts
        tm += 1;
    }
    CHECK(out.size() == 3 && out.back().serial == "MRZ-11223-4455");
    out.clear();
    auto s = mrzSymbols(t, 0x1, false);
    d->push(s.data(), s.size(), tm + 100, out);   // within 5 minutes: still known
    d->reset();
    CHECK(out.size() == 1 && out[0].serial == "MRZ-11223-4455");
    out.clear();
    auto s2 = mrzSymbols(t, 0x2, false);
    d->push(s2.data(), s2.size(), tm + 400, out);   // after 5 minutes: forgotten
    CHECK(out.size() == 1 && out[0].serial.empty());
}

// 4.0: the MRZ sync (9 x 1001 and 10101010) is found with up to 3 symbol errors, at most one in its last 8; copies shifted by 2 and 4 symbols never lock
static void mrzSyncTolerance() {
    SondeTruth t = truth();
    auto s = mrzSymbols(t, 0xC, false);
    // find the sync: the first position where 44 symbols match the pattern
    const uint64_t pat = 0x99999999999AAULL & ((1ULL << 44) - 1);
    size_t end = 0;
    {
        uint64_t reg = 0;
        for (size_t i = 0; i < s.size(); i++) { reg = (reg << 1) | (s[i] & 1); if ((reg & ((1ULL << 44) - 1)) == pat) { end = i + 1; break; } }
    }
    CHECK(end >= 44);
    const struct { int e[4]; int n; bool ok; } cases[] = {
        {{5, 20, 30, 0}, 3, true},        // three errors in the preamble part
        {{43, 10, 0, 0}, 2, true},        // one in the last 8 symbols
        {{43, 42, 0, 0}, 2, false},       // two in the last 8: not accepted
        {{1, 2, 3, 4}, 4, false},         // four errors
    };
    for (const auto& c : cases) {
        auto d = makeMrzDecoder();
        std::vector<SondeFix> out;
        auto q = s;
        for (int k = 0; k < c.n; k++) q[end - 44 + (size_t)c.e[k]] ^= 1;
        std::vector<uint8_t> pad(50, 1);
        d->push(pad.data(), pad.size(), 0, out);
        d->push(q.data(), q.size(), 0, out);
        CHECK((out.size() == 1) == c.ok);
    }
}

static void imet54Test() {
    SondeTruth t = truth();
    for (int flips : {0, 8, 16}) for (int inv = 0; inv < 2; inv++) {
        auto s = imet54Symbols(t, 100123);
        const size_t start = 22 * 10 + 5 * 10;
        std::mt19937 g(7 + flips);
        // single flips in distinct 80-bit groups: the interleaver spreads them so that each codeword sees at most one
        for (int k = 0; k < flips; k++) { size_t idx = start + (size_t)k * 80 + g() % 40; if (((idx - start) % 10) >= 1 && ((idx - start) % 10) <= 8) s[idx] ^= 1; }
        if (inv) for (auto& x : s) x = !x;
        auto d = makeImet54Decoder();
        std::vector<SondeFix> out;
        d->push(s.data(), s.size(), 0, out);
        CHECK(out.size() == 1);
        if (!out.empty()) {
            const SondeFix& o = out[0];
            CHECK(o.serial == "iMet54-100123" && o.crcOk && o.hasPos && near(o.lat, t.lat, 2e-5) && near(o.lon, t.lon, 2e-5) && near(o.altM, t.altM, 0.11) && near(o.tempC, t.tempC, 0.01));
        }
    }
    auto bad = imet54FrameBytes(t, 5); bad[20] ^= 0x10;
    SondeFix o; CHECK(!imet54ParseFrame(bad.data(), bad.size(), o));
}

static void meiseiTest() {
    SondeTruth t = truth();
    for (int flips : {0, 1, 2}) for (int inv = 0; inv < 2; inv++) {
        auto d = makeMeiseiDecoder();
        std::vector<SondeFix> out;
        for (int cnt = 0; cnt < 18; cnt++) {
            auto s = meiseiSymbols(t, cnt, 12345678);
            std::mt19937 g(cnt + 1);
            // flips inside blocks: up to 2 in each 46-bit block, bits flipped by inverting a whole symbol pair
            for (int sub = 0; sub < 2; sub++) for (int b = 0; b < 6; b++) for (int k = 0; k < flips; k++) {
                const size_t bit = 24 + (size_t)sub * 300 + (size_t)b * 46 + 3 + (size_t)k * 20;
                if (bit * 2 + 1 < s.size()) { s[bit * 2 + 1] ^= 1; }   // the second symbol alone flips only that bit
            }
            if (inv) for (auto& x : s) x = !x;
            d->push(s.data(), s.size(), 0, out);
        }
        CHECK(!out.empty());
        if (!out.empty()) {
            const SondeFix& o = out.back();
            CHECK(o.serial == "12345678" && o.hasPos && near(o.lat, t.lat, 5e-5) && near(o.lon, t.lon, 5e-5) && near(o.altM, t.altM, 0.02));
        }
    }
}

// 4.0: the iMS-100 serial (one frame in 16) survives the reset after a pause, and expires after 5 minutes of stream time
static void meiseiSerialKept() {
    SondeTruth t = truth();
    auto d = makeMeiseiDecoder();
    std::vector<SondeFix> out;
    double tm = 5;
    for (int cnt : {0, 1, 2, 3, 4, 5, 6, 7, 8, 9}) {   // frame 0 carries the serial; a pause (reset) after every frame
        auto s = meiseiSymbols(t, cnt, 12345678);
        d->push(s.data(), s.size(), tm, out);
        d->reset();
        tm += 1;
    }
    int withSerial = 0;
    for (const auto& o : out) withSerial += o.serial == "12345678";
    CHECK(withSerial >= 3);   // 3.9: only frame 0 itself (the serial was forgotten at the pause)
    CHECK(withSerial >= (int)out.size() - 1);
    out.clear();
    for (int cnt : {17, 18, 19, 20, 21, 22}) {
        auto s2 = meiseiSymbols(t, cnt, 12345678);
        d->push(s2.data(), s2.size(), tm + 500 + cnt, out);   // 500 s later: forgotten, nothing is reported until the next serial frame
        d->reset();
    }
    CHECK(out.empty());
}

// 4.0: the iMS-100 sync (48 symbols) is found with up to 3 symbol errors
static void meiseiSyncTolerance() {
    SondeTruth t = truth();
    const uint64_t k0 = 0b101010101011010100101011001101001100101011001101ULL, k1 = 0b110011001101001101001101010100101010110010101010ULL, m = (1ULL << 48) - 1;
    for (int inv = 0; inv < 2; inv++) for (int e : {0, 3, 4, 6}) {
        auto d = makeMeiseiDecoder();
        std::vector<SondeFix> out;
        for (int cnt = 0; cnt < 18; cnt++) {
            auto s = meiseiSymbols(t, cnt, 12345678);
            uint64_t reg = 0; size_t end = 0;
            for (size_t i = 0; i < s.size(); i++) { reg = (reg << 1) | (s[i] & 1); if ((reg & m) == k0 || (reg & m) == k1) { end = i + 1; break; } }
            CHECK(end >= 48);
            for (int k = 0; k < e; k++) s[end - 48 + (size_t)(5 + 9 * k)] ^= 1;
            if (inv) for (auto& x : s) x = !x;
            std::vector<uint8_t> pad(64, inv ? 1 : 0);
            d->push(pad.data(), pad.size(), 0, out);
            d->push(s.data(), s.size(), 0, out);
        }
        CHECK(e <= 3 ? !out.empty() : out.empty());
    }
}

int main() {
    imetBitsTest();
    mrzTest();
    mrzLatLonPtu();
    mrzAdcPtuFallback();
    mrzSyncTolerance();
    mrzConfigKept();
    mrzDate();
    imet54Test();
    meiseiTest();
    meiseiSyncTolerance();
    meiseiSerialKept();
    return testSummary("sonde_extra");
}
