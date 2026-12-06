// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DRM AAC stereo and 48 kHz: a stereo frame assembled bit by bit (ics_info, ms data, two channels, TNS, spectral data of both channels) must become a
// valid CPE and decode to 960 stereo samples; an intensity codebook (14, 15) must not hang the frame writer (it looped for ever on dim 0); mono stays an
// SCE; 48 kHz (mode E) is accepted.
#include "../../core/src/drm/drm_aac_internal.h"
#include "dect2/drm/drm_aac.h"
#include "dect2/drm/drm_fec.h"
#include "../common/test_util.h"
#include <chrono>
#include <cstdint>
#include <future>
#include <vector>
#include <cstdlib>
#include <unistd.h>

using namespace dect2::drm;

namespace {
struct Bits {
    std::vector<uint8_t> v;
    void put(uint32_t x, int n) { for (int i = n - 1; i >= 0; i--) v.push_back((x >> i) & 1u); }
    std::vector<uint8_t> bytes() const {
        std::vector<uint8_t> b((v.size() + 7) / 8 + 1, 0);
        for (size_t i = 0; i < v.size(); i++) if (v[i]) b[i >> 3] |= (uint8_t)(0x80 >> (i & 7));
        return b;
    }
};
uint32_t rd(const std::vector<uint8_t>& b, size_t& pos, int n) {
    uint32_t v = 0;
    for (int i = 0; i < n; i++, pos++) v = (v << 1) | ((b[pos >> 3] >> (7 - (pos & 7))) & 1u);
    return v;
}
void scale(Bits& b) { b.put(aac::kScaleCode[60], aac::kScaleBits[60]); }   // delta 0
void zeroWord(Bits& b, int w) {                                            // a codebook 1 quad of zeros, padded to w bits
    const int z[4] = {0, 0, 0, 0};
    const int idx = aac::cbIndex(1, z);
    const aac::CbInfo& ci = aac::cbInfo(1);
    b.put(ci.code[idx], ci.bits[idx]);
    for (int i = ci.bits[idx]; i < w; i++) b.put(0, 1);
}
struct Built { std::vector<uint8_t> bytes; uint8_t crc; };
Built finish(const Bits& head, const Bits& spec) {
    std::vector<uint8_t> unpacked = head.v;
    Built r;
    r.crc = (uint8_t)crc8(unpacked.data(), unpacked.size());
    Bits all = head;
    all.v.insert(all.v.end(), spec.v.begin(), spec.v.end());
    r.bytes = all.bytes();
    return r;
}
// Stereo, long window, two bands of four lines. ch2Cb: codebook of the second band of channel 2 (1 or 14/15 or 13).
Built stereoFrame(int msMask, int ch2Cb) {
    const int w = aac::kMaxCwLen[1];
    Bits h, sp;
    h.put(0, 1); h.put(0, 2); h.put(0, 1); h.put(2, 6);          // ics_info: reserved, long window, sine shape, max_sfb 2
    h.put((uint32_t)msMask, 2);
    if (msMask == 1) { h.put(1, 1); h.put(0, 1); }
    // channel 1: both bands codebook 1
    h.put(0, 1); h.put(0, 1); h.put(100, 8);
    h.put(1, 5); h.put(2, 5);
    scale(h); scale(h);
    h.put(2 * w, 14); h.put(w, 6);
    // channel 2: band 0 codebook 1, band 1 ch2Cb
    h.put(0, 1); h.put(0, 1); h.put(90, 8);
    h.put(1, 5); h.put(1, 5); h.put((uint32_t)ch2Cb, 5); h.put(1, 5);
    scale(h); scale(h);
    const bool second1 = ch2Cb >= 1 && ch2Cb <= 11;
    h.put(second1 ? 2 * w : w, 14); h.put(w, 6);
    zeroWord(sp, w); zeroWord(sp, w);                              // channel 1
    zeroWord(sp, w); if (second1) zeroWord(sp, w);                 // channel 2
    return finish(h, sp);
}
Built monoFrame(int cb) {
    const int w = aac::kMaxCwLen[1];
    Bits h, sp;
    h.put(0, 1); h.put(0, 2); h.put(0, 1); h.put(1, 6);
    h.put(0, 1); h.put(0, 1); h.put(100, 8);
    h.put((uint32_t)cb, 5); h.put(1, 5);
    scale(h);
    h.put(cb == 1 ? w : 0, 14); h.put(cb == 1 ? w : 0, 6);
    if (cb == 1) zeroWord(sp, w);
    return finish(h, sp);
}
// runs f with a time limit: the intensity bug never returned
template <class F> bool within(F f, int secs) {
    auto fut = std::async(std::launch::async, f);
    if (fut.wait_for(std::chrono::seconds(secs)) != std::future_status::ready) { printf("FAIL: call did not return within %d s (hang)\n", secs); fflush(stdout); _exit(1); }
    return fut.get();
}
} // namespace

int main() {
    // 48 kHz band tables
    { int n = 0; const uint16_t* t = aac::swbLong(48000, n); CHECK(n == 49 && t[n] == 960 && t[0] == 0, "48 kHz long bands: %d", n); }
    { int n = 0; const uint16_t* t = aac::swbShort(48000, n); CHECK(n == 14 && t[n] == 120, "48 kHz short bands: %d", n); }

    // stereo with ms data and a codebook 1 band in channel 2
    {
        const Built b = stereoFrame(1, 1);
        int st = -1; std::vector<uint8_t> raw;
        within([&] { raw = aac::frameToRaw(b.bytes.data(), (int)b.bytes.size() - 1, b.crc, 24000, true, st); return true; }, 20);
        CHECK(st == 0 && !raw.empty(), "stereo frame status %d", st);
        if (st == 0) {
            size_t p = 0;
            CHECK(rd(raw, p, 3) == 1, "not an ID_CPE");
            rd(raw, p, 4);
            CHECK(rd(raw, p, 1) == 1, "common_window not set");
            CHECK(rd(raw, p, 1) == 0 && rd(raw, p, 2) == 0 && rd(raw, p, 1) == 0, "ics_info start");
            CHECK(rd(raw, p, 6) == 2, "max_sfb");
            CHECK(rd(raw, p, 1) == 0, "predictor_data_present");
            CHECK(rd(raw, p, 2) == 1, "ms_mask_present");
            CHECK(rd(raw, p, 1) == 1 && rd(raw, p, 1) == 0, "ms_used");
            CHECK(rd(raw, p, 8) == 100, "global_gain of channel 1");
        }
        // end to end through the AAC decoder, when this build has one
        AacCoreDecoder dec;
        if (dec.configure(24000, true)) {
            std::vector<float> out;
            const AacFrameStatus fs = dec.frame(b.bytes.data(), (int)b.bytes.size() - 1, b.crc, out);
            CHECK(fs == AacFrameStatus::kOk, "stereo frame decode status %d", (int)fs);
            CHECK(out.size() == 1920, "stereo frame gave %zu floats, want 1920", out.size());
        }
    }

    // regression: intensity codebooks 14 and 15 in channel 2 (the writer looped for ever on their tuple size 0)
    for (int cb : {14, 15}) {
        const Built b = stereoFrame(1, cb);
        int st = -1; std::vector<uint8_t> raw;
        within([&] { raw = aac::frameToRaw(b.bytes.data(), (int)b.bytes.size() - 1, b.crc, 24000, true, st); return true; }, 20);
        CHECK(st == 0 && !raw.empty(), "intensity codebook %d: status %d", cb, st);
        AacCoreDecoder dec;
        if (dec.configure(24000, true)) {
            std::vector<float> out;
            within([&] { dec.frame(b.bytes.data(), (int)b.bytes.size() - 1, b.crc, out); return true; }, 20);
            CHECK(out.size() == 1920, "intensity codebook %d: %zu floats", cb, out.size());
        }
    }

    // damaged: ms_mask_present 3, noise codebook 13, intensity in the first channel
    { const Built b = stereoFrame(3, 1); int st = -1; aac::frameToRaw(b.bytes.data(), (int)b.bytes.size() - 1, b.crc, 24000, true, st); CHECK(st == 1, "ms_mask 3 status %d", st); }
    { const Built b = stereoFrame(2, 13); int st = -1; within([&] { aac::frameToRaw(b.bytes.data(), (int)b.bytes.size() - 1, b.crc, 24000, true, st); return true; }, 20); CHECK(st == 1, "codebook 13 status %d", st); }
    for (int cb : {13, 14, 15}) { const Built b = monoFrame(cb); int st = -1; within([&] { aac::frameToRaw(b.bytes.data(), (int)b.bytes.size() - 1, b.crc, 24000, false, st); return true; }, 20); CHECK(st == 1, "mono codebook %d status %d", cb, st); }

    // mono stays a single channel element
    {
        const Built b = monoFrame(1);
        int st = -1; std::vector<uint8_t> raw;
        raw = aac::frameToRaw(b.bytes.data(), (int)b.bytes.size() - 1, b.crc, 24000, false, st);
        CHECK(st == 0 && !raw.empty(), "mono status %d", st);
        if (st == 0) { size_t p = 0; CHECK(rd(raw, p, 3) == 0, "mono is not an ID_SCE"); rd(raw, p, 4); CHECK(rd(raw, p, 8) == 100, "mono global_gain"); }
    }

    // 48 kHz is accepted wherever 24 kHz is
    {
        AacCoreDecoder a, b;
        const bool ok24 = a.configure(24000, false);
        CHECK(b.configure(48000, false) == ok24, "48 kHz configure differs from 24 kHz (%d)", (int)ok24);
        AacCoreDecoder c;
        CHECK(c.configure(48000, true) == ok24, "48 kHz stereo configure differs from 24 kHz");
        AacCoreDecoder d;
        CHECK(!d.configure(16000, false), "16 kHz must be refused");
    }
    return testSummary("drm_aacstereo");
}
