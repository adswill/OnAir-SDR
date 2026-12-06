// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DRM SBR for 960 sample frames, first part: the SBR bits are read backwards from the end of the audio frame; its CRC-8; the sbr_header; the frequency band
// tables against values worked out by hand from the formulas of MPEG-4 Audio 4.6.18.3.2. (The envelope, HF generation and QMF parts are not written yet.)
#include "../../core/src/drm/drm_sbr.h"
#include "../../core/src/drm/drm_sbrdsp.h"
#include "../../core/src/drm/drm_sbrhf.h"
#include "../../core/src/drm/drm_sbrps.h"
#include "dect2/drm/drm_fec.h"
#include "../common/test_util.h"
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstring>
#include <vector>

using namespace dect2::drm;

namespace {
void put(std::vector<uint8_t>& v, uint32_t x, int n) { for (int i = n - 1; i >= 0; i--) v.push_back((x >> i) & 1u); }
// a frame of `len` bytes whose SBR bit stream (reading order) is `bits`: reading bit i is the frame's bit (len*8 - 1 - i)
std::vector<uint8_t> frameWith(const std::vector<uint8_t>& bits, int len) {
    std::vector<uint8_t> f((size_t)len, 0xA5);               // filler for the AAC part
    for (size_t i = 0; i < bits.size(); i++) {
        const size_t p = (size_t)len * 8 - 1 - i;
        if (bits[i]) f[p >> 3] |= (uint8_t)(0x80 >> (p & 7)); else f[p >> 3] &= (uint8_t)~(0x80 >> (p & 7));
    }
    return f;
}

void putH(std::vector<uint8_t>& v, int table, int value) {
    uint32_t code = 0; int len = 0;
    if (!sbr::huffCode(table, value, code, len)) { CHECK(false, "no code for %d in table %d", value, table); return; }
    put(v, code, len);
}
// a frame holding exactly the SBR bits (reading order), padded with filler up to a byte
std::vector<uint8_t> tight(const std::vector<uint8_t>& bits) { return frameWith(bits, (int)((bits.size() + 7) / 8)); }
}

int main() {
    static_assert(sbr::kQmfSlots == 30, "960 core samples are 30 QMF slots");
    // header: amp_res 0, start 4, stop 14, xover 0, reserved, extra_1 on (freq_scale 0, alter 1, noise_bands 2), extra_2 off
    std::vector<uint8_t> data;
    put(data, 0, 1); put(data, 4, 4); put(data, 14, 4); put(data, 0, 3); put(data, 0, 2); put(data, 1, 1); put(data, 0, 1);
    put(data, 0, 2); put(data, 1, 1); put(data, 2, 2);
    std::vector<uint8_t> bits;
    put(bits, crc8(data.data(), data.size()), 8);
    bits.insert(bits.end(), data.begin(), data.end());
    std::vector<uint8_t> frame = frameWith(bits, 40);

    sbr::ReverseBits in(frame.data(), 40);
    CHECK(in.get(8) == crc8(data.data(), data.size()), "the first byte read is the CRC");
    sbr::Header h;
    CHECK(sbr::parseHeader(in, h), "header parses");
    CHECK(h.startFreq == 4 && h.stopFreq == 14 && h.xoverBand == 0 && h.ampRes == 0, "header fields");
    CHECK(h.freqScale == 0 && h.alterScale == 1 && h.noiseBands == 2, "extra 1 fields");
    CHECK(h.limiterBands == 2 && h.limiterGains == 2 && h.interpolFreq == 1 && h.smoothingMode == 1, "extra 2 defaults");
    CHECK(in.pos() == 8 + data.size(), "read %zu bits", in.pos());
    CHECK(sbr::crcOk(frame.data(), 40, data.size()), "CRC ok");
    frame[39] ^= 0x10;                                      // a bit inside the data (reading bit 3)
    CHECK(!sbr::crcOk(frame.data(), 40, data.size()), "CRC detects a flipped bit");

    // 48 kHz SBR rate (24 kHz core): start_min 16, stop_min 32, offset row 4 for 48 kHz: start 4 -> +0... the table for 48 kHz is row 4 {-4,-2,-1,0,1,...}:
    // startMin = ((4000<<7) + 24000) / 48000 = 10, so k0 = 10 + offset[4] = 11. Worked by hand for the 24 kHz SBR rate (12 kHz core) instead:
    // startMin = ((3000<<7)+12000)/24000 = 16, offset row 2 {-5,-3,-2,-1,0,...} at 4 = 0 -> k0 16; stop 14 -> k2 = 32; dk 2: n_master = ((16+2)>>2)<<1 = 8
    sbr::Tables t;
    CHECK(sbr::makeTables(24000, h, t), "tables for 24 kHz");
    CHECK(t.k0 == 16 && t.k2 == 32, "k0 %d k2 %d", t.k0, t.k2);
    const std::vector<int> master = {16, 18, 20, 22, 24, 26, 28, 30, 32};
    CHECK(t.master == master, "f_master");
    CHECK(t.nHigh == 8 && t.high == master && t.kx == 16 && t.M == 16, "high table");
    const std::vector<int> low = {16, 20, 24, 28, 32};
    CHECK(t.nLow == 4 && t.low == low, "low table");
    const std::vector<int> noise = {16, 24, 32};
    CHECK(t.nNoise == 2 && t.noise == noise, "noise table (nq 2: 16, 24, 32)");
    // a crossover of 2 bands drops the lowest two bands of the high table
    sbr::Header h2 = h; h2.xoverBand = 2;
    CHECK(sbr::makeTables(24000, h2, t) && t.kx == 20 && t.M == 12 && t.nHigh == 6 && t.nLow == 3, "xover 2: kx %d M %d", t.kx, t.M);
    // freq_scale 2 (10 bands per octave pair): invariants only - increasing tables that end at k2, with the low table a subset of the high one
    sbr::Header h3 = h; h3.freqScale = 2;
    CHECK(sbr::makeTables(24000, h3, t), "tables with freq_scale 2");
    bool inc = true;
    for (size_t i = 1; i < t.master.size(); i++) inc = inc && t.master[i] > t.master[i - 1];
    CHECK(inc && t.master.front() == t.k0 && t.master.back() == t.k2, "master increasing from k0 to k2");
    CHECK(t.low.front() == t.high.front() && t.low.back() == t.high.back(), "low table spans the high one");
    // invalid: stop below start for an unsupported rate
    CHECK(!sbr::makeTables(11025, h, t), "unsupported rate refused");

    // ---- sbr_data ----
    // known code words (table 4.A.80 of the standard): t_env 1.5 dB: 0 = 00, -1 = 01, +1 = 100
    { uint32_t c; int l; CHECK(sbr::huffCode(0, 0, c, l) && c == 0 && l == 2, "t_env 0");
      CHECK(sbr::huffCode(0, -1, c, l) && c == 1 && l == 2, "t_env -1");
      CHECK(sbr::huffCode(0, 1, c, l) && c == 4 && l == 3, "t_env +1"); }
    sbr::Header hd = h;                                      // amp_res 0, 24 kHz: nHigh 8, nLow 4, nNoise 2
    sbr::Tables tb; CHECK(sbr::makeTables(24000, hd, tb) && tb.nHigh == 8 && tb.nLow == 4 && tb.nNoise == 2, "tables for data");

    // single channel, FIXFIX with two envelopes on the high table
    const int d1[2][7] = {{0, 1, -1, 2, 0, -3, 5}, {-2, 0, 0, 1, 1, -1, 3}};
    const int dn1[2] = {1, -2};
    std::vector<uint8_t> b1;
    put(b1, 0, 1);                                           // bs_data_extra
    put(b1, 0, 2); put(b1, 1, 2); put(b1, 1, 1);             // FIXFIX, 2 envelopes, high resolution
    put(b1, 0, 1); put(b1, 0, 1); put(b1, 0, 1); put(b1, 0, 1);   // dtdf: env 0 1, noise 0 1 all frequency coded
    put(b1, 1, 2); put(b1, 3, 2);                            // invf
    const int start[2] = {20, 22};
    for (int e = 0; e < 2; e++) { put(b1, start[e], 7); for (int j = 0; j < 7; j++) putH(b1, 1, d1[e][j]); }
    const int nstart[2] = {10, 12};
    for (int n = 0; n < 2; n++) { put(b1, nstart[n], 5); putH(b1, 5, dn1[n]); }
    put(b1, 1, 1); put(b1, 0xA5, 8);                         // sinusoids on, pattern 10100101
    put(b1, 0, 1);                                           // no extension
    std::vector<uint8_t> f1 = tight(b1);
    sbr::Data sd;
    { sbr::ReverseBits r(f1.data(), (int)f1.size());
      CHECK(sbr::parseData(r, tb, hd, false, sd), "single channel parses");
      CHECK(r.pos() == b1.size(), "read %zu of %zu bits", r.pos(), b1.size()); }
    const sbr::Channel& c0 = sd.ch[0];
    CHECK(!sd.pair && !sd.coupling && c0.frameClass == sbr::FIXFIX && c0.numEnv == 2 && c0.numNoise == 2, "grid");
    CHECK(c0.tEnv[0] == 0 && c0.tEnv[1] == 8 && c0.tEnv[2] == 15 && c0.tNoise[1] == 8 && c0.tNoise[2] == 15, "960 frame borders 0 8 15");
    CHECK(c0.freqRes[1] == 1 && c0.freqRes[2] == 1 && c0.ampRes == 0, "freq_res and amp_res");
    CHECK(c0.invf[0] == 1 && c0.invf[1] == 3, "invf");
    bool envOk = true;
    for (int e = 0; e < 2; e++) { int v = start[e]; envOk = envOk && c0.env[e + 1][0] == v;
        for (int j = 0; j < 7; j++) { v += d1[e][j]; envOk = envOk && c0.env[e + 1][j + 1] == v; } }
    CHECK(envOk, "envelope values");
    CHECK(c0.noise[1][0] == 10 && c0.noise[1][1] == 11 && c0.noise[2][0] == 12 && c0.noise[2][1] == 10, "noise values");
    CHECK(c0.addHarmonicFlag && c0.addHarmonic[0] == 1 && c0.addHarmonic[1] == 0 && c0.addHarmonic[2] == 1 && c0.addHarmonic[5] == 1 && c0.addHarmonic[7] == 1,
          "sinusoids");
    CHECK(!sd.ps.present, "no PS");
    // the next frame: one envelope on the low table, delta coded along time from the previous (high) envelope: band j refers to high band 2j (0 for j 0)
    const int prevEnv2[8] = {c0.env[2][0], c0.env[2][1], c0.env[2][2], c0.env[2][3], c0.env[2][4], c0.env[2][5], c0.env[2][6], c0.env[2][7]};
    const int dt[4] = {1, -1, 0, 2}, dnt[2] = {2, -1};
    std::vector<uint8_t> b2;
    put(b2, 0, 1); put(b2, 0, 2); put(b2, 0, 2); put(b2, 0, 1);      // FIXFIX, 1 envelope, low resolution
    put(b2, 1, 1); put(b2, 1, 1);                                    // dtdf: env time, noise time
    put(b2, 0, 2); put(b2, 2, 2);
    for (int j = 0; j < 4; j++) putH(b2, 0, dt[j]);
    for (int j = 0; j < 2; j++) putH(b2, 8, dnt[j]);
    put(b2, 0, 1); put(b2, 0, 1);
    std::vector<uint8_t> f2 = tight(b2);
    { sbr::ReverseBits r(f2.data(), (int)f2.size());
      CHECK(sbr::parseData(r, tb, hd, false, sd), "second frame parses"); }
    CHECK(sd.ch[0].numEnv == 1 && sd.ch[0].numNoise == 1 && sd.ch[0].tEnv[1] == 15 && sd.ch[0].freqRes[0] == 1 && sd.ch[0].freqRes[1] == 0, "second grid");
    bool tOk = true;
    for (int j = 0; j < 4; j++) tOk = tOk && sd.ch[0].env[1][j] == prevEnv2[j ? 2 * j : 0] + dt[j];
    CHECK(tOk, "time-differential envelope across a resolution change");
    CHECK(sd.ch[0].noise[1][0] == 12 + 2 && sd.ch[0].noise[1][1] == 10 - 1, "time-differential noise");

    // truncation: every cut on a byte boundary short of the full stream fails without reading outside the frame
    for (size_t k = 0; k < b1.size(); k += 8) {
        std::vector<uint8_t> pre(b1.begin(), b1.begin() + (long)k);
        std::vector<uint8_t> fr = tight(pre);
        sbr::Data x; sbr::ReverseBits r(fr.data(), (int)fr.size());
        CHECK(!sbr::parseData(r, tb, hd, false, x), "truncated to %zu bits must fail", k);
    }
    { sbr::Data x; sbr::ReverseBits r(nullptr, 0); CHECK(!sbr::parseData(r, tb, hd, false, x), "empty frame fails"); }
    // an invalid grid: FIXFIX with 8 envelopes
    { std::vector<uint8_t> b; put(b, 0, 1); put(b, 0, 2); put(b, 3, 2); put(b, 0, 60);
      std::vector<uint8_t> fr = tight(b); sbr::Data x; sbr::ReverseBits r(fr.data(), (int)fr.size());
      CHECK(!sbr::parseData(r, tb, hd, false, x), "8 envelopes refused"); }

    // channel pair with coupling: one FIXFIX envelope on the low table; the second channel holds balance values (doubled)
    {
        const int dl[3] = {1, 1, -1}, bl[3] = {1, 0, -1};
        std::vector<uint8_t> b;
        put(b, 0, 1); put(b, 1, 1);                          // no extra data, coupling
        put(b, 0, 2); put(b, 0, 2); put(b, 0, 1);            // FIXFIX, 1 envelope, low
        put(b, 0, 1); put(b, 0, 1); put(b, 0, 1); put(b, 0, 1);   // dtdf of both channels
        put(b, 0, 2); put(b, 2, 2);                          // invf (channel 0)
        put(b, 30, 7); for (int j = 0; j < 3; j++) putH(b, 1, dl[j]);     // ch0 envelope
        put(b, 8, 5); putH(b, 5, 0);                         // ch0 noise
        put(b, 10, 6); for (int j = 0; j < 3; j++) putH(b, 3, bl[j]);     // ch1 balance envelope (amp_res 0: 6 bits, f_env_bal_1.5)
        put(b, 4, 5); putH(b, 7, 1);                         // ch1 balance noise
        put(b, 0, 1); put(b, 1, 1); put(b, 0x81, 8);         // sinusoids: none for ch0, 10000001 for ch1
        put(b, 0, 1);
        std::vector<uint8_t> f = tight(b);
        sbr::Data pd; sbr::ReverseBits r(f.data(), (int)f.size());
        CHECK(sbr::parseData(r, tb, hd, true, pd), "pair parses");
        CHECK(r.pos() == b.size(), "pair read %zu of %zu", r.pos(), b.size());
        CHECK(pd.pair && pd.coupling && pd.ch[0].numEnv == 1 && pd.ch[1].numEnv == 1 && pd.ch[1].tEnv[1] == 15 && pd.ch[1].freqRes[1] == 0, "shared grid");
        CHECK(pd.ch[1].invf[0] == 0 && pd.ch[1].invf[1] == 2, "invf shared");
        CHECK(pd.ch[0].env[1][0] == 30 && pd.ch[0].env[1][1] == 31 && pd.ch[0].env[1][2] == 32 && pd.ch[0].env[1][3] == 31, "ch0 levels");
        CHECK(pd.ch[1].env[1][0] == 20 && pd.ch[1].env[1][1] == 22 && pd.ch[1].env[1][2] == 22 && pd.ch[1].env[1][3] == 20, "ch1 balance %d %d %d %d",
              pd.ch[1].env[1][0], pd.ch[1].env[1][1], pd.ch[1].env[1][2], pd.ch[1].env[1][3]);
        CHECK(pd.ch[0].noise[1][0] == 8 && pd.ch[0].noise[1][1] == 8 && pd.ch[1].noise[1][0] == 8 && pd.ch[1].noise[1][1] == 10, "pair noise");
        CHECK(!pd.ch[0].addHarmonicFlag && pd.ch[1].addHarmonicFlag && pd.ch[1].addHarmonic[0] == 1 && pd.ch[1].addHarmonic[7] == 1 && pd.ch[1].addHarmonic[3] == 0, "pair sinusoids");
        for (size_t k = 0; k < b.size(); k += 8) {
            std::vector<uint8_t> pre(b.begin(), b.begin() + (long)k); std::vector<uint8_t> fr = tight(pre);
            sbr::Data x; sbr::ReverseBits rr(fr.data(), (int)fr.size());
            CHECK(!sbr::parseData(rr, tb, hd, true, x), "pair truncated to %zu bits must fail", k);
        }
    }
    // an extension with the PS id reaches the PS parser
    {
        std::vector<uint8_t> b = b1; b.pop_back(); put(b, 1, 1); put(b, 1, 4);     // bs_extended_data, 1 byte
        put(b, 2, 2); put(b, 0, 4); put(b, 3, 2);         // PS id, a PS payload without header and with no envelope (4 bits), 2 fill bits
        std::vector<uint8_t> f = tight(b); sbr::Data x; sbr::ReverseBits r(f.data(), (int)f.size());
        CHECK(sbr::parseData(r, tb, hd, false, x) && x.ps.present && !x.ps.start && x.ps.numEnv == 1 && x.ps.border[1] == 29, "PS payload handed over");
    }
    // QMF round trip: a 1 kHz tone at a 24 kHz core, 32 analysis bands into the low 32 of 64 synthesis bands, out at 48 kHz
    {
        sbr::QmfAnalysis32 an; sbr::QmfSynthesis64 sy;
        std::vector<float> y; bool finite = true;
        for (int s = 0; s < 60; s++) {
            float in[32]; std::complex<float> X[32], Y[64]; float o[64];
            for (int i = 0; i < 32; i++) in[i] = (float)std::sin(2 * 3.14159265358979 * 1000.0 * (s * 32 + i) / 24000.0);
            an.slot(in, X);
            for (int k = 0; k < 64; k++) Y[k] = k < 32 ? X[k] : std::complex<float>(0, 0);
            sy.slot(Y, o);
            for (int i = 0; i < 64; i++) { if (!std::isfinite(o[i])) finite = false; y.push_back(o[i]); }
        }
        CHECK(finite, "QMF output finite");
        auto amp = [&](double f) {
            const int N = 1920; double re = 0, im = 0;
            for (int i = 0; i < N; i++) { size_t idx = y.size() - N + i; double p = 2 * 3.14159265358979 * f * (double)idx / 48000.0; re += y[idx] * std::cos(p); im += y[idx] * std::sin(p); }
            return 2.0 * std::sqrt(re * re + im * im) / N;
        };
        double g = amp(1000.0);
        CHECK(g > 0.9 && g < 1.1, "QMF round trip gain %.3f", g);
        CHECK(amp(2000.0) < 0.1 && amp(500.0) < 0.1, "QMF no other tones (%.3f %.3f)", amp(2000.0), amp(500.0));
    }
    // dequantisation
    {
        sbr::Tables dt; dt.nHigh = 8; dt.nLow = 4; dt.nNoise = 2;
        for (int amp = 0; amp <= 1; amp++) {
            sbr::Data d; d.ch[0].numEnv = 1; d.ch[0].numNoise = 1; d.ch[0].ampRes = amp; d.ch[0].freqRes[1] = 0;
            for (int q = 0; q <= 10; q++) { d.ch[0].env[1][q % 4] = q; d.ch[0].noise[1][0] = q;
                sbr::Dequant o; sbr::dequant(d, dt, o);
                double e = std::pow(2.0, q * (amp ? 1.0 : 0.5) + 6), nz = std::pow(2.0, 6 - q);
                CHECK(std::fabs(o.env[0][1][q % 4] / e - 1) < 1e-5 && std::fabs(o.noise[0][1][0] / nz - 1) < 1e-5, "dequant amp %d q %d", amp, q); }
        }
        sbr::Data c; c.pair = true; c.coupling = true; c.ch[0].numEnv = c.ch[1].numEnv = 1; c.ch[0].numNoise = c.ch[1].numNoise = 1;
        c.ch[0].ampRes = c.ch[1].ampRes = 1; c.ch[0].env[1][0] = 5; c.ch[1].env[1][0] = 10; c.ch[0].noise[1][0] = 3; c.ch[1].noise[1][0] = 14;
        sbr::Dequant o; sbr::dequant(c, dt, o);
        double t1 = std::pow(2.0, 12), t2 = std::pow(2.0, 2), f = t1 / (1 + t2);
        CHECK(std::fabs(o.env[0][1][0] / f - 1) < 1e-5 && std::fabs(o.env[1][1][0] / (f * t2) - 1) < 1e-5, "coupled envelope %g %g", o.env[0][1][0], o.env[1][1][0]);
        double n1 = std::pow(2.0, 4), n2 = std::pow(2.0, -2), nf = n1 / (1 + n2);
        CHECK(std::fabs(o.noise[0][1][0] / nf - 1) < 1e-5 && std::fabs(o.noise[1][1][0] / (nf * n2) - 1) < 1e-5, "coupled noise");
    }
    // the whole chain: a flat envelope over a 1 kHz core tone (24 kHz core with a 48 kHz SBR rate: out at 48 kHz), 50 frames
    {
        sbr::Header ch; ch.ampRes = 1; ch.startFreq = 4; ch.stopFreq = 14; ch.xoverBand = 0; ch.freqScale = 0; ch.alterScale = 1; ch.noiseBands = 2;
        ch.smoothingMode = 0; ch.limiterBands = 2; ch.limiterGains = 2; ch.interpolFreq = 1;
        sbr::Tables ct;
        CHECK(sbr::makeTables(48000, ch, ct) && ct.M > 0 && ct.kx <= 32, "chain tables kx %d k2 %d", ct.kx, ct.k2);
        sbr::Data sd; sd.pair = false;
        sbr::Channel& c = sd.ch[0];
        c.frameClass = sbr::FIXFIX; c.numEnv = 1; c.numNoise = 1; c.ampRes = 1; c.tEnv[0] = 0; c.tEnv[1] = 15; c.tNoise[0] = 0; c.tNoise[1] = 15;
        c.freqRes[1] = 1; c.lA = -1; c.lAPrev = -1;
        for (int k = 0; k < ct.nHigh; k++) c.env[1][k] = 28;          // 2^(28+6) in the int16 energy scale
        for (int k = 0; k < ct.nNoise; k++) c.noise[1][k] = 0;        // noise to signal 64 : 1
        sbr::Dequant dq; sbr::dequant(sd, ct, dq);
        sbr::Chain chain; chain.setRate(48000);
        std::vector<float> y; bool finite = true;
        for (int f = 0; f < 50; f++) {
            float core[960], o[1920];
            for (int i = 0; i < 960; i++) core[i] = 0.3f * (float)std::sin(2 * 3.14159265358979 * 1000.0 * (f * 960 + i) / 24000.0);
            const bool lose = f == 30;                                // one frame without valid SBR data: core alone, then back
            chain.process(core, &ct, &ch, lose ? nullptr : &c, dq.env[0], dq.noise[0], o);
            for (int i = 0; i < 1920; i++) { if (!std::isfinite(o[i])) finite = false; y.push_back(o[i]); }
        }
        CHECK(y.size() == 50 * 1920 && finite, "chain output size and finite");
        auto band = [&](size_t frame, double f0, double f1) {             // rms of the tones between f0 and f1 (Goertzel, 1 kHz steps) in one frame
            double e = 0;
            for (double f = f0; f <= f1; f += 1000.0) {
                double re = 0, im = 0;
                for (int i = 0; i < 1920; i++) { double p = 2 * 3.14159265358979 * f * (double)(frame * 1920 + i) / 48000.0; re += y[frame * 1920 + i] * std::cos(p); im += y[frame * 1920 + i] * std::sin(p); }
                e += (re * re + im * im) * 4.0 / (1920.0 * 1920.0);
            }
            return std::sqrt(e);
        };
        CHECK(band(20, 1000, 1000) > 0.2, "core tone survives (%.3f)", band(20, 1000, 1000));
        auto energy = [&](size_t frame) { double e = 0; for (int i = 0; i < 1920; i++) e += (double)y[frame * 1920 + i] * y[frame * 1920 + i]; return e; };
        CHECK(energy(20) > 1.01 * energy(30) && energy(20) > 0, "energy above the crossover: frame energy %.2f against the core alone %.2f", energy(20), energy(30));
        CHECK(energy(30) > 80.0 && energy(30) < 0.8 * energy(20), "a frame without SBR data is the core alone (%.2f, with SBR %.2f)", energy(30), energy(20));
        double jb = 0, jo = 0;
        for (size_t n = 10 * 1920 + 1; n < y.size(); n++) { double j = std::fabs(y[n] - y[n - 1]); if (n % 1920 == 0) jb = std::max(jb, j); else jo = std::max(jo, j); }
        CHECK(jb <= 1.5 * jo && jb < 4.0, "no clicks at frame boundaries (%.4f vs %.4f)", jb, jo);
    }
    // parametric stereo: the payload parses back exactly
    {
        static const int iidT[20] = {0, 1, -2, 3, 7, 5, 0, -7, -3, 0, 1, 2, 2, 2, -1, 0, 0, 4, -4, 0};
        static const int iccT[20] = {0, 1, 2, 3, 4, 5, 6, 7, 6, 5, 4, 3, 2, 1, 0, 0, 1, 1, 2, 7};
        std::vector<uint8_t> b;
        put(b, 1, 1); put(b, 1, 1); put(b, 1, 3); put(b, 1, 1); put(b, 1, 3); put(b, 0, 1);   // enable_ps_header, iid on mode 1, icc on mode 1, no extension
        put(b, 0, 1); put(b, 1, 2);                                                           // frame_class 0, one envelope
        put(b, 0, 1);                                                                         // iid: frequency delta
        for (int i = 0; i < 20; i++) { uint32_t c; int l; CHECK(sbr::psHuffCode(2, iidT[i] - (i ? iidT[i - 1] : 0), c, l), "iid code %d", i); put(b, c, l); }
        put(b, 0, 1);                                                                         // icc: frequency delta
        for (int i = 0; i < 20; i++) { uint32_t c; int l; CHECK(sbr::psHuffCode(4, iccT[i] - (i ? iccT[i - 1] : 0), c, l), "icc code %d", i); put(b, c, l); }
        const size_t nbits = b.size();
        std::vector<uint8_t> fr = tight(b);
        sbr::ReverseBits in(fr.data(), (int)fr.size());
        sbr::PsData ps;
        const int used = sbr::psParse(in, (int)nbits + 3, ps);
        CHECK(used == (int)nbits && ps.start && ps.present, "PS parse used %d of %zu bits", used, nbits);
        CHECK(ps.enableIid && ps.enableIcc && ps.iidMode == 1 && ps.iccMode == 1 && ps.nrIid == 20 && ps.nrIcc == 20 && ps.numEnv == 1 && ps.border[0] == -1 && ps.border[1] == 29, "PS header fields");
        bool same = true;
        for (int i = 0; i < 20; i++) if (ps.iid[0][i] != iidT[i] || ps.icc[0][i] != iccT[i]) same = false;
        CHECK(same, "PS iid and icc values come back exactly");
        // every PS Huffman table is a complete prefix code
        for (int t = 0; t < 10; t++) {
            double kraft = 0;
            for (int i = 0; i < sbr::kPsHuffCount[t]; i++) { int o = 0; for (int u = 0; u < t; u++) o += sbr::kPsHuffCount[u]; kraft += std::ldexp(1.0, -(int)sbr::kPsHuffTab[o + i][1]); }
            CHECK(std::fabs(kraft - 1.0) < 1e-9, "PS table %d Kraft sum %.6f", t, kraft);
        }
    }
    // parametric stereo: mixing. Noise-like mono input in the QMF domain, 50 frames
    {
        sbr::Ps psA, psB;
        sbr::PsData centred; centred.start = centred.present = true; centred.numEnv = 1; centred.border[0] = -1; centred.border[1] = 29; centred.nrIid = centred.nrIcc = 20;
        sbr::PsData strong = centred;
        for (int bnd = 0; bnd < 20; bnd++) strong.iid[0][bnd] = 7;
        static sbr::Ps::cf q[30][64], l[30][64], r[30][64], l2[30][64], r2[30][64];
        unsigned seed = 12345; bool finite = true;
        double eL = 0, eR = 0, maxDiff = 0, maxLag = 0, eIn = 0, eOut = 0;
        sbr::Ps::cf prev[6][64] = {};
        for (int f = 0; f < 50; f++) {
            for (int s = 0; s < 30; s++) for (int k = 0; k < 64; k++) {
                seed = seed * 1664525u + 1013904223u; const float a = ((seed >> 8) & 0xFFFF) / 32768.0f - 1.0f;
                seed = seed * 1664525u + 1013904223u; const float c = ((seed >> 8) & 0xFFFF) / 32768.0f - 1.0f;
                q[s][k] = sbr::Ps::cf(a, c);
            }
            psA.process(q, &centred, l, r);
            psB.process(q, &strong, l2, r2);
            for (int s = 0; s < 30; s++) for (int k = 0; k < 64; k++) {
                if (!std::isfinite(l[s][k].real() + l[s][k].imag() + r[s][k].real() + r[s][k].imag() + l2[s][k].real() + r2[s][k].imag())) finite = false;
                if (f >= 2) { eL += std::norm(l2[s][k]); eR += std::norm(r2[s][k]); }
            }
            // centred, fully correlated: left equals right (the mix has no decorrelated part), and above the hybrid bands it is the mono signal 6 slots later
            for (int s = 0; s < 30; s++) for (int k = 0; k < 64; k++) {
                maxDiff = std::max(maxDiff, (double)std::abs(l[s][k] - r[s][k]));
                if (k >= 5 && f >= 2) { const sbr::Ps::cf ref = s >= 6 ? q[s - 6][k] : prev[s][k]; maxLag = std::max(maxLag, (double)std::abs(l[s][k] - ref)); }
                if (f >= 2) { eIn += std::norm(q[s][k]); eOut += std::norm(l[s][k]); }
            }
            for (int s = 0; s < 6; s++) std::memcpy(prev[s], q[24 + s], sizeof prev[s]);
        }
        CHECK(finite, "PS output stays finite over 50 frames");
        CHECK(maxDiff < 1e-4, "IID 0, ICC 1: left equals right (max difference %g)", maxDiff);
        CHECK(maxLag < 1e-4, "IID 0, ICC 1: the high bands are the mono signal 6 slots later (max difference %g)", maxLag);
        CHECK(eOut > 0.6 * eIn && eOut < 1.4 * eIn, "IID 0, ICC 1: left keeps the mono energy (%.0f of %.0f)", eOut, eIn);
        CHECK(eL > 20.0 * eR, "strong IID: the energy goes to the left (%.0f against %.0f)", eL, eR);
    }
    return testSummary("drm_sbr960");
}
