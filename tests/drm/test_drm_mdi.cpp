// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DRM MDI (ETSI TS 102 820 / TS 102 821): AF packet encode/decode, SDC CRC-16, mode E 120-bit FAC,
// strict DMDI validation, RSCI tag tolerance, incognito rejection, receiver source isolation,
// dlfc continuity/gap propagation, SDCI reconfiguration, MdiPlayer lifecycle, and end-to-end replay.
// Optional command-line argument: path to an existing .af/.mdi file to smoke-test decoding and replay.
#include "dect2/drm/drm_mdi.h"
#include "dect2/common/incognito.h"
#include "dect2/drm/drm_dec.h"
#include "dect2/drm/drm_gen.h"
#include "dect2/drm/drm_rx.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

using namespace dect2;
using namespace dect2::drm;

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { std::cerr << "FAIL line " << __LINE__ << ": " << #c << '\n'; fails++; } } while (0)

static std::string uniqueTempPath(const char* stem) {
    const auto now = std::chrono::steady_clock::now().time_since_epoch().count();
    return (std::filesystem::temp_directory_path() / (std::string(stem) + "_" + std::to_string(now) + ".af")).string();
}

static void appendTag(std::vector<uint8_t>& p, const char t[4], const std::vector<uint8_t>& v, uint32_t bitLen = 0) {
    p.insert(p.end(), t, t + 4);
    const uint32_t bits = bitLen ? bitLen : (uint32_t)(v.size() * 8);
    p.push_back((uint8_t)((bits >> 24) & 0xFF));
    p.push_back((uint8_t)((bits >> 16) & 0xFF));
    p.push_back((uint8_t)((bits >> 8) & 0xFF));
    p.push_back((uint8_t)(bits & 0xFF));
    p.insert(p.end(), v.begin(), v.end());
}

static std::vector<uint8_t> wrapAf(const std::vector<uint8_t>& payload, uint16_t seq = 1) {
    std::vector<uint8_t> pkt = {'A', 'F'};
    const uint32_t pl = (uint32_t)payload.size();
    pkt.push_back((uint8_t)((pl >> 24) & 0xFF));
    pkt.push_back((uint8_t)((pl >> 16) & 0xFF));
    pkt.push_back((uint8_t)((pl >> 8) & 0xFF));
    pkt.push_back((uint8_t)(pl & 0xFF));
    pkt.push_back((uint8_t)((seq >> 8) & 0xFF));
    pkt.push_back((uint8_t)(seq & 0xFF));
    pkt.push_back(0x90);
    pkt.push_back('T');
    pkt.insert(pkt.end(), payload.begin(), payload.end());
    const uint16_t c = afCrc16(pkt.data(), pkt.size());
    pkt.push_back((uint8_t)((c >> 8) & 0xFF));
    pkt.push_back((uint8_t)(c & 0xFF));
    return pkt;
}

static void testCodecAndValidation() {
    MdiFrame f;
    f.mode = kModeB;
    f.hasDlfc = true;
    f.dlfc = 1234;
    f.hasFac = true;
    f.fac = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99};
    f.hasSdci = true;
    f.protA = 0;
    f.protB = 1;
    f.nStreams = 2;
    f.lenA[0] = 20; f.lenB[0] = 100;
    f.lenA[1] = 0;  f.lenB[1] = 50;
    f.hasSdc = true;
    f.sdcAfsIndex = 5;
    f.sdcData = {0x06, 0x01, 0x00, 0x02, 0x03, 0x04};
    f.hasStream[0] = true; f.streams[0].assign(120, 0xA5);
    f.hasStream[1] = true; f.streams[1].assign(50, 0x5A);

    const std::vector<uint8_t> pkt = encodeAfPacket(f, 42);
    MdiFrame dec;
    uint16_t seq = 0;
    bool crcOk = false;
    CHECK(decodeAfPacket(pkt.data(), pkt.size(), dec, &seq, &crcOk), "round-trip decode failed");
    CHECK(crcOk && seq == 42, "seq/crc mismatch (seq=%u crc=%d)", seq, crcOk);
    CHECK(dec.mode == kModeB && dec.hasDlfc && dec.dlfc == 1234, "mode/dlfc mismatch (%d/%u)", dec.mode, dec.dlfc);
    CHECK(dec.hasFac && dec.fac == f.fac, "fac mismatch");
    CHECK(dec.hasSdci && dec.nStreams == 2 && dec.protA == 0 && dec.protB == 1, "sdci header mismatch");
    CHECK(dec.lenA[0] == 20 && dec.lenB[0] == 100 && dec.lenA[1] == 0 && dec.lenB[1] == 50, "sdci lengths mismatch");
    // sdcData must have the trailing 2-byte TS 102 820 §5.1.4 CRC stripped.
    CHECK(dec.hasSdc && dec.sdcAfsIndex == 5 && dec.sdcData == f.sdcData, "sdc mismatch (len=%zu)", dec.sdcData.size());
    CHECK(dec.hasStream[0] && dec.streams[0] == f.streams[0], "str0 mismatch");
    CHECK(dec.hasStream[1] && dec.streams[1] == f.streams[1], "str1 mismatch");

    // Verify wire-level sdc_ CRC-16 is present and corrupting it is rejected (even with valid outer AF CRC).
    {
        std::vector<uint8_t> badSdc;
        appendTag(badSdc, "*ptr", {'D', 'M', 'D', 'I', 0x00, 0x01, 0x00, 0x00});
        appendTag(badSdc, "dlfc", {0x00, 0x00, 0x00, 0x01});
        appendTag(badSdc, "robm", {0x01});
        appendTag(badSdc, "fac_", f.fac);
        appendTag(badSdc, "sdci", {0x05, 0x00, 0x00, 0x04});
        std::vector<uint8_t> sdcWire = {0x00, 0x06, 0x05, 0x00, 0x00, 0x04};
        const uint16_t scrc = (uint16_t)(afCrc16(sdcWire.data(), sdcWire.size()) ^ 0xFFFF);  // intentionally wrong
        sdcWire.push_back((uint8_t)((scrc >> 8) & 0xFF));
        sdcWire.push_back((uint8_t)(scrc & 0xFF));
        appendTag(badSdc, "sdc_", sdcWire);
        appendTag(badSdc, "str0", {1, 2, 3, 4});
        const auto bp = wrapAf(badSdc);
        CHECK(!decodeAfPacket(bp.data(), bp.size(), dec, &seq, &crcOk) && crcOk, "corrupted sdc_ CRC must be rejected");
    }

    // Mode E FAC must be 120 bits (15 bytes) with low 4 bits zero (TS 102 820 §5.1.3).
    {
        MdiFrame fe;
        fe.mode = kModeE;
        fe.hasDlfc = true;
        fe.dlfc = 9;
        fe.hasFac = true;
        fe.fac.assign(15, 0xAB);
        fe.hasSdci = true;
        fe.protA = 0; fe.protB = 1; fe.nStreams = 1; fe.lenA[0] = 0; fe.lenB[0] = 4;
        fe.hasStream[0] = true; fe.streams[0] = {1, 2, 3, 4};
        const auto ep = encodeAfPacket(fe, 1);
        MdiFrame ed;
        CHECK(decodeAfPacket(ep.data(), ep.size(), ed, &seq, &crcOk), "mode E 120-bit FAC packet must decode");
        CHECK(ed.hasFac && ed.fac.size() == 15 && (ed.fac[14] & 0x0F) == 0, "mode E FAC alignment bits must be zero");

        // Reject 116-bit mode E FAC.
        std::vector<uint8_t> badE;
        appendTag(badE, "*ptr", {'D', 'M', 'D', 'I', 0x00, 0x01, 0x00, 0x00});
        appendTag(badE, "dlfc", {0x00, 0x00, 0x00, 0x09});
        appendTag(badE, "robm", {0x04});
        std::vector<uint8_t> fac15(15, 0);
        appendTag(badE, "fac_", fac15, 116);
        appendTag(badE, "sdci", {0x01, 0x00, 0x00, 0x04});
        const auto bep = wrapAf(badE);
        CHECK(!decodeAfPacket(bep.data(), bep.size(), ed, &seq, &crcOk), "116-bit mode E FAC must be rejected");
    }

    // Strict DMDI checks: missing mandatory tag, duplicate tag, str0 length mismatch vs sdci.
    {
        std::vector<uint8_t> missingSdci;
        appendTag(missingSdci, "*ptr", {'D', 'M', 'D', 'I', 0x00, 0x01, 0x00, 0x00});
        appendTag(missingSdci, "dlfc", {0x00, 0x00, 0x00, 0x01});
        appendTag(missingSdci, "robm", {0x01});
        appendTag(missingSdci, "fac_", f.fac);
        const auto mp = wrapAf(missingSdci);
        CHECK(!decodeAfPacket(mp.data(), mp.size(), dec, &seq, &crcOk), "DMDI missing sdci must fail");

        std::vector<uint8_t> dupTag = missingSdci;
        appendTag(dupTag, "sdci", {0x01, 0x00, 0x00, 0x04});
        appendTag(dupTag, "robm", {0x01});
        const auto dp = wrapAf(dupTag);
        CHECK(!decodeAfPacket(dp.data(), dp.size(), dec, &seq, &crcOk), "duplicate tag must fail");

        std::vector<uint8_t> badLen = missingSdci;
        appendTag(badLen, "sdci", {0x01, 0x00, 0x00, 0x04});
        appendTag(badLen, "str0", {1, 2, 3});
        const auto lp = wrapAf(badLen);
        CHECK(!decodeAfPacket(lp.data(), lp.size(), dec, &seq, &crcOk), "str0 length mismatch vs sdci must fail");

        // Missing declared nonempty str0 must fail for DMDI (TS 102 820 §5.1.7).
        std::vector<uint8_t> missingStr = missingSdci;
        appendTag(missingStr, "sdci", {0x01, 0x00, 0x00, 0x04});
        const auto msp = wrapAf(missingStr);
        CHECK(!decodeAfPacket(msp.data(), msp.size(), dec, &seq, &crcOk), "DMDI missing nonempty str0 must fail");

        // Nonzero reserved upper nibble in sdci / sdc_ must fail.
        std::vector<uint8_t> badSdciRes = missingSdci;
        appendTag(badSdciRes, "sdci", {0x11, 0x00, 0x00, 0x04});
        appendTag(badSdciRes, "str0", {1, 2, 3, 4});
        const auto brp = wrapAf(badSdciRes);
        CHECK(!decodeAfPacket(brp.data(), brp.size(), dec, &seq, &crcOk), "nonzero sdci reserved nibble must fail");

        // DMDI rev 0.0, trailing 1..7 byte padding, and zero-length absent str1 must pass.
        std::vector<uint8_t> compat;
        appendTag(compat, "*ptr", {'D', 'M', 'D', 'I', 0x00, 0x00, 0x00, 0x00});
        appendTag(compat, "dlfc", {0x00, 0x00, 0x00, 0x02});
        appendTag(compat, "robm", {0x01});
        appendTag(compat, "fac_", f.fac);
        appendTag(compat, "sdci", {0x01, 0x00, 0x00, 0x04});
        appendTag(compat, "str0", {1, 2, 3, 4});
        appendTag(compat, "str1", {});
        compat.push_back(0x00); compat.push_back(0x00); compat.push_back(0x00);  // 3 bytes padding
        const auto cp = wrapAf(compat, 9);
        CHECK(decodeAfPacket(cp.data(), cp.size(), dec, &seq, &crcOk), "DMDI v0.0 + padding + empty str1 must pass");
        CHECK(!dec.hasStream[1], "zero-length absent str1 should be ignored");

        // CF=0 with nonzero CRC field must fail (TS 102 821 §6.1).
        std::vector<uint8_t> cf0 = cp;
        cf0[8] = 0x10;  // CF=0, MAJ=1, MIN=0
        cf0[cf0.size() - 1] = 0x01;
        CHECK(!decodeAfPacket(cf0.data(), cf0.size(), dec, &seq, &crcOk), "CF=0 with nonzero CRC must fail");
    }

    // Corrupt outer AF payload byte -> CRC must fail.
    std::vector<uint8_t> bad = pkt;
    bad[bad.size() / 2] ^= 0x01;
    crcOk = true;
    CHECK(!decodeAfPacket(bad.data(), bad.size(), dec, &seq, &crcOk) && !crcOk, "corrupted packet must fail CRC");

    // RSCI *ptr with an unknown extension tag must still decode cleanly.
    std::vector<uint8_t> payload;
    appendTag(payload, "*ptr", {'R', 'S', 'C', 'I', 0x00, 0x01, 0x00, 0x00});
    appendTag(payload, "robm", {0x00});
    appendTag(payload, "rsn_", {0x00, 0x01, 0x02, 0x03});
    appendTag(payload, "str0", {0xDE, 0xAD, 0xBE, 0xEF});
    const auto rsci = wrapAf(payload, 7);

    MdiFrame rdec;
    CHECK(decodeAfPacket(rsci.data(), rsci.size(), rdec, &seq, &crcOk), "RSCI packet should decode");
    CHECK(crcOk && seq == 7 && rdec.isRsci && rdec.mode == kModeA && rdec.hasStream[0] && rdec.streams[0].size() == 4, "RSCI fields mismatch");
}

static void testDlfcReconfigAndIsolation() {
    // dlfc duplicate suppression & gap propagation + SDCI reconfiguration.
    DrmBackend be;
    std::vector<std::pair<uint64_t, bool>> seen;
    int lastLenB = -1;
    be.onLogical = [&](const LogicalFrame& lf) {
        seen.emplace_back(lf.index, lf.afterGap);
        lastLenB = lf.lenB;
    };

    MdiFrame m;
    m.mode = kModeB; m.hasDlfc = true; m.dlfc = 10;
    m.hasSdci = true; m.protA = 0; m.protB = 1; m.nStreams = 1; m.lenA[0] = 0; m.lenB[0] = 4;
    m.hasStream[0] = true; m.streams[0] = {1, 2, 3, 4};
    CHECK(be.feedMdi(m), "frame 10 accepted");
    CHECK(!be.feedMdi(m), "duplicate frame 10 ignored");
    m.dlfc = 12;  // skipped 11 -> afterGap must be true
    CHECK(be.feedMdi(m), "frame 12 accepted");
    CHECK(seen.size() == 2 && seen[1].second, "dlfc jump must set afterGap=true");
    // SDCI reconfiguration updates stream length
    m.dlfc = 13; m.lenB[0] = 6; m.streams[0] = {1, 2, 3, 4, 5, 6};
    CHECK(be.feedMdi(m), "reconfigured frame 13 accepted");
    CHECK(lastLenB == 6, "SDCI reconfiguration must update lenB (got %d)", lastLenB);

    // Incognito mode must reject MdiRecorder::start().
    const std::string incPath = uniqueTempPath("onair_mdi_incognito");
    incognito::detail::gRoot = std::filesystem::temp_directory_path().string();
    std::string err;
    CHECK(!MdiRecorder::instance().start(incPath, err, 0), "incognito must reject MDI recording");
    incognito::detail::gRoot.clear();
    std::filesystem::remove(incPath);

    // Source isolation: recorder bound to sourceId 100 ignores frames from sourceId 200.
    const std::string isoPath = uniqueTempPath("onair_mdi_iso");
    std::filesystem::remove(isoPath);
    CHECK(MdiRecorder::instance().start(isoPath, err, 100), "bound recorder start failed: %s", err.c_str());
    MdiRecorder::instance().offer(m, 200);
    CHECK(MdiRecorder::instance().stats().frames == 0, "unrelated source frame must be ignored");
    MdiRecorder::instance().offer(m, 100);
    CHECK(MdiRecorder::instance().stats().frames == 1, "bound source frame must be recorded");
    MdiRecorder::instance().stop();
    std::filesystem::remove(isoPath);
}

static void testEndToEndAndPlayer() {
    DrmTxConfig tc;
    tc.mode = kModeB;
    tc.occupancy = 3;  // 10 kHz
    tc.mscQam = 64;
    tc.protB = 1;
    tc.longInterleave = true;  // exercise interleaver delay metadata alignment
    tc.label = "OnAir MDI Test";
    tc.textMessage = true;
    tc.text = "Hello MDI World";
    tc.sdcRotate = true;

    auto txAudio = makeDrmAacSource(tc, 1);  // 1 kHz tone
    CHECK(txAudio != nullptr, "makeDrmAacSource failed");
    DrmTransmitter tx(tc, std::move(txAudio));
    CHECK(tx.ok(), "DrmTransmitter config invalid");

    const std::string path = uniqueTempPath("onair_test_drm_mdi");
    std::filesystem::remove(path);

    MdiRecorder& rec = MdiRecorder::instance();
    std::string err;
    DrmReceiver rx;
    rx.configure(DrmTransmitter::kRate);
    rx.setSilent(true);

    CHECK(rec.start(path, err, rx.mdiSourceId()), "MdiRecorder start failed: %s", err.c_str());
    CHECK(rec.active() && !rec.stats().writing, "recorder active but not yet writing");
    CHECK(!std::filesystem::exists(path), "no file should exist before first frame");

    std::vector<cf32> iq;
    for (int sf = 0; sf < 14; ++sf) {
        iq.clear();
        tx.superFrame(iq);
        if (sf == 8) std::fill(iq.begin() + iq.size() / 3, iq.begin() + 2 * iq.size() / 3, cf32{});
        rx.feed(iq.data(), iq.size());
    }

    const MdiRecStats rs = rec.stats();
    rec.stop();
    CHECK(rs.writing && rs.frames >= 6, "expected >= 6 recorded MDI frames, got %llu", (unsigned long long)rs.frames);
    CHECK(rs.bytes > 0 && rs.seconds > 2.0, "expected bytes > 0 and seconds > 2.0 (%.2f)", rs.seconds);

    std::vector<MdiFrame> frames;
    uint64_t badPackets = 0;
    CHECK(readMdiFile(path, frames, err, &badPackets), "readMdiFile failed: %s", err.c_str());
    CHECK(badPackets == 0 && frames.size() == rs.frames, "readMdiFile count mismatch (%zu vs %llu, bad=%llu)",
          frames.size(), (unsigned long long)rs.frames, (unsigned long long)badPackets);

    DrmReceiver replay;
    replay.setSilent(true);
    size_t audioSamples = 0;
    double audioEnergy = 0;
    replay.setAudioTap([&](const float* l, const float* r, size_t n) {
        for (size_t i = 0; i < n; ++i) {
            audioEnergy += (double)l[i] * l[i] + (double)r[i] * r[i];
        }
        audioSamples += n;
    });

    for (const auto& mf : frames) {
        CHECK(replay.feedMdi(mf, true), "feedMdi returned false");
    }

    DrmTelemetry tel;
    CHECK(replay.telemetry(tel, 0), "replay telemetry missing");
    CHECK(tel.mode == kModeB && tel.state == 2, "replay state/mode unexpected (mode=%d state=%d)", tel.mode, tel.state);
    CHECK(!tel.services.empty() && tel.services[0].label == "OnAir MDI Test",
          "replay label mismatch: '%s'", tel.services.empty() ? "" : tel.services[0].label.c_str());
    CHECK(tel.blocksOk > 0 && audioSamples > 0 && audioEnergy > 1e-3,
          "replay audio missing (blocksOk=%llu samples=%zu energy=%g)",
          (unsigned long long)tel.blocksOk, audioSamples, audioEnergy);

    // Check FAC identity sequence matches (0, 1, 2) for mode B.
    std::vector<int> idsB;
    for (const auto& mf : frames) {
        if (!mf.hasFac || mf.fac.size() < 9) continue;
        uint8_t bits[72];
        for (int i = 0; i < 72; ++i) bits[i] = (uint8_t)((mf.fac[(size_t)i / 8] >> (7 - (i & 7))) & 1);
        FacInfo fi;
        if (facParse(bits, false, fi)) idsB.push_back(fi.identity);
    }
    bool saw012 = false;
    for (size_t i = 0; i + 2 < idsB.size(); ++i)
        if ((idsB[i] == 0 || idsB[i] == 3) && idsB[i + 1] == 1 && idsB[i + 2] == 2) { saw012 = true; break; }
    CHECK(saw012, "mode B recorded FAC identities did not follow 0/3,1,2");

    // Exercise MdiPlayer background indexing, pause/resume, seek, failed replacement start, and clean stop.
    MdiPlayer& player = MdiPlayer::instance();
    player.setSilent(true);
    CHECK(player.start(path, err), "MdiPlayer start failed: %s", err.c_str());
    bool loaded = false;
    for (int i = 0; i < 100; ++i) {
        const MdiPlayStats ps = player.stats();
        if (ps.active && !ps.loading && ps.totalFrames == frames.size()) { loaded = true; break; }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    CHECK(loaded, "MdiPlayer failed to index file in time");
    player.setPaused(true);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    CHECK(player.stats().paused, "MdiPlayer pause failed");
    player.seekFrame(frames.size() > 2 ? frames.size() - 2 : 0);
    player.setPaused(false);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    DrmTelemetry pt;
    player.telemetry(pt, 0);
    CHECK(pt.mode == kModeB, "MdiPlayer telemetry mode unexpected (%d)", pt.mode);
    // Failed replacement start must clear active state (no stale active player).
    CHECK(!player.start(path + ".missing", err) && !player.active(), "failed replacement start must clear active()");
    player.stop();
    CHECK(!player.active(), "MdiPlayer stop failed");

    // Non-adjacent duplicate dlfc during backward reorder (0, 2, 1, 1, 3) must index 4 unique frames (1.6 s).
    if (frames.size() >= 4) {
        const std::string dupPath = uniqueTempPath("onair_test_drm_mdi_dup");
        std::filesystem::remove(dupPath);
        CHECK(MdiRecorder::instance().start(dupPath, err, 777), "dup recorder start failed: %s", err.c_str());
        for (int idx : {0, 2, 1, 1, 3}) MdiRecorder::instance().offer(frames[(size_t)idx], 777);
        MdiRecorder::instance().stop();
        player.setSilent(true);
        CHECK(player.start(dupPath, err), "dup player start failed: %s", err.c_str());
        bool dupLoaded = false;
        for (int i = 0; i < 100; ++i) {
            const MdiPlayStats ps = player.stats();
            if (ps.active && !ps.loading) {
                CHECK(ps.totalFrames == 4 && std::fabs(ps.durationSecs - 1.6) < 0.05,
                      "non-adjacent dup dlfc expected 4 frames / 1.6s, got %zu / %.2fs", ps.totalFrames, ps.durationSecs);
                dupLoaded = true;
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        CHECK(dupLoaded, "dup player did not finish indexing");
        player.stop();
        std::filesystem::remove(dupPath);
    }

    std::filesystem::remove(path);
}

static void testModeERoundTrip() {
    DrmTxConfig tc;
    tc.mode = kModeE;
    tc.occupancy = 0;  // 100 kHz DRM+
    tc.mscQam = 16;
    tc.protB = 2;
    tc.longInterleave = true;
    tc.label = "OnAir DRM+ MDI";
    tc.textMessage = true;
    tc.text = "Hello DRM+ MDI";
    tc.sdcRotate = false;

    auto txAudio = makeDrmAacSource(tc, 1);
    CHECK(txAudio != nullptr, "mode E makeDrmAacSource failed");
    DrmTransmitter tx(tc, std::move(txAudio));
    CHECK(tx.ok(), "mode E DrmTransmitter invalid");

    const std::string path = uniqueTempPath("onair_test_drm_mdi_e");
    std::filesystem::remove(path);

    DrmReceiver rx;
    rx.configure(tx.sampleRate());
    rx.setSilent(true);
    std::string err;
    CHECK(MdiRecorder::instance().start(path, err, rx.mdiSourceId()), "mode E recorder start failed: %s", err.c_str());

    std::vector<cf32> iq;
    for (int sf = 0; sf < 16; ++sf) {
        iq.clear();
        tx.superFrame(iq);
        rx.feed(iq.data(), iq.size());
    }
    const MdiRecStats rs = MdiRecorder::instance().stats();
    MdiRecorder::instance().stop();
    CHECK(rs.frames >= 8, "expected >= 8 mode E recorded frames, got %llu", (unsigned long long)rs.frames);

    std::vector<MdiFrame> frames;
    uint64_t bad = 0;
    CHECK(readMdiFile(path, frames, err, &bad) && bad == 0, "mode E readMdiFile failed (bad=%llu): %s",
          (unsigned long long)bad, err.c_str());

    // Assert exact mode E FAC identity sequence (0/3, 1, 1, 2).
    std::vector<int> idsE;
    for (const auto& mf : frames) {
        if (!mf.hasFac || mf.fac.size() < 15) continue;
        uint8_t bits[116];
        for (int i = 0; i < 116; ++i) bits[i] = (uint8_t)((mf.fac[(size_t)i / 8] >> (7 - (i & 7))) & 1);
        FacInfo fi;
        if (facParse(bits, true, fi)) idsE.push_back(fi.identity);
    }
    bool saw0112 = false;
    for (size_t i = 0; i + 3 < idsE.size(); ++i)
        if ((idsE[i] == 0 || idsE[i] == 3) && idsE[i + 1] == 1 && idsE[i + 2] == 1 && idsE[i + 3] == 2) { saw0112 = true; break; }
    CHECK(saw0112, "mode E recorded FAC identities did not follow 0/3,1,1,2");

    DrmReceiver replay;
    replay.setSilent(true);
    for (const auto& mf : frames) CHECK(replay.feedMdi(mf, true), "mode E feedMdi failed");
    DrmTelemetry t;
    replay.telemetry(t, 0);
    CHECK(t.mode == kModeE && t.state == 2, "mode E replay mode/state unexpected (mode=%d state=%d)", t.mode, t.state);
    CHECK(t.blocksOk > 0 && t.blocksBad == 0, "mode E replay audio failed (ok=%llu bad=%llu)",
          (unsigned long long)t.blocksOk, (unsigned long long)t.blocksBad);
    CHECK(!t.services.empty() && t.services[0].label == "OnAir DRM+ MDI",
          "mode E replay label mismatch: '%s'", t.services.empty() ? "" : t.services[0].label.c_str());

    // RSCI mode E 5-frame delayed replay with a dropped frame (14) must keep FAC/MSC aligned (blocksBad == 0).
    if (frames.size() > 20) {
        DrmReceiver rsciRx;
        rsciRx.setSilent(true);
        for (size_t i = 0; i + 5 < frames.size(); ++i) {
            if (i == 14) continue;
            MdiFrame rf = frames[i + 5];
            rf.isRsci = true;
            for (int j = 0; j < 4; ++j) {
                rf.hasStream[j] = frames[i].hasStream[j];
                rf.streams[j] = frames[i].streams[j];
            }
            rsciRx.feedMdi(rf, true);
        }
        DrmTelemetry rt;
        rsciRx.telemetry(rt, 0);
        CHECK(rt.blocksOk > 0 && rt.blocksBad == 0,
              "RSCI mode E replay with dropped frame 14 failed (ok=%llu bad=%llu)",
              (unsigned long long)rt.blocksOk, (unsigned long long)rt.blocksBad);
    }

    std::filesystem::remove(path);
}

static int probeExternalFile(const std::string& path) {
    std::vector<MdiFrame> frames;
    std::string err;
    uint64_t bad = 0;
    if (!readMdiFile(path, frames, err, &bad)) {
        printf("ERROR reading %s: %s\n", path.c_str(), err.c_str());
        return 2;
    }
    DrmReceiver rx;
    rx.setSilent(true);
    size_t pcmSamples = 0;
    double energy = 0;
    rx.setAudioTap([&](const float* l, const float* r, size_t n) {
        for (size_t i = 0; i < n; ++i) energy += (double)l[i] * l[i] + (double)r[i] * r[i];
        pcmSamples += n;
    });
    const size_t limit = std::min<size_t>(frames.size(), 150);
    for (size_t i = 0; i < limit; ++i) rx.feedMdi(frames[i], true);

    DrmTelemetry t;
    rx.telemetry(t, 0);
    printf("MDI file: %s\n", path.c_str());
    printf("  packets: %zu valid, %llu bad\n", frames.size(), (unsigned long long)bad);
    printf("  replayed: %zu frames | mode=%c occ=%d bw=%.1fkHz | state=%d | facOk=%llu sdcOk=%llu mscOk=%llu\n",
           limit, t.mode >= 0 && t.mode < 5 ? "ABCDE"[t.mode] : '?', t.occupancy, t.bandwidthKhz,
           t.state, (unsigned long long)t.facOk, (unsigned long long)t.sdcOk, (unsigned long long)t.mscFramesOk);
    printf("  audio: ok=%llu bad=%llu state=%d info='%s' pcmSamples=%zu rms=%.5f\n",
           (unsigned long long)t.blocksOk, (unsigned long long)t.blocksBad, t.audioState,
           t.audioInfo.c_str(), pcmSamples, pcmSamples ? std::sqrt(energy / (2.0 * pcmSamples)) : 0.0);
    printf("  text: '%s'\n", t.textMessage.c_str());
    for (const auto& s : t.services) {
        printf("  service[%d]: id=%06X label='%s' audio=%d codec='%s' lang='%s' country='%s'\n",
               s.shortId, s.id & 0xFFFFFF, s.label.c_str(), s.audio ? 1 : 0,
               s.codecText.c_str(), s.languageName.c_str(), s.country.c_str());
    }
    return 0;
}

int main(int argc, char** argv) {
    if (argc >= 2) return probeExternalFile(argv[1]);
    testCodecAndValidation();
    testDlfcReconfigAndIsolation();
    testEndToEndAndPlayer();
    testModeERoundTrip();
    printf("%s\n", fails ? "FAILED" : "ok");
    return fails ? 1 : 0;
}
