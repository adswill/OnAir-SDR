// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Packet layers of the RC and mesh links: known answers (values from the upstream sources), self-consistency, damage.
#include "dect2/rclink/rc_proto.h"
#include "dect2/rclink/rc_trend.h"
#include "../../core/src/rclink/rc_elrs_legacy.h"
#include "../../core/src/rclink/rc_elrs_state.h"
#include <cmath>
#include <cstring>
#include <cstdio>
using namespace dect2;
using namespace dect2::rclink;
#include "../common/test_util.h"

int main() {
    // ---- ExpressLRS
    const auto uid = elrsUidFromPhrase("onair test");
    CHECK(hexOf(uid.data(), 6) == "65bbcb05898c", "UID from phrase: %s (python hashlib)", hexOf(uid.data(), 6).c_str());
    ElrsLink link;
    std::vector<uint8_t> sync(8, 0);
    sync[0] = 2; sync[1] = 17; sync[2] = 42; sync[3] = 3; sync[4] = 0; sync[5] = uid[4]; sync[6] = uid[5];
    {
        uint8_t m[7]; std::memcpy(m, sync.data(), 7);
        const uint16_t c = elrsCrc(14, kElrsCrc14Poly, m, 7, elrsCrcInit(uid[4], uid[5]));
        sync[0] |= (uint8_t)((c >> 8) << 2); sync[7] = (uint8_t)c;
    }
    Decoded d = elrsParse(sync.data(), sync.size(), link);
    CHECK(d.ok && d.type == "SYNC" && link.known && link.uid4 == uid[4], "ELRS SYNC");
    std::vector<uint8_t> bad = sync; bad[3] ^= 1;
    ElrsLink l2;
    CHECK(!elrsParse(bad.data(), bad.size(), l2).ok, "damaged SYNC accepted");
    // RC frame: type 0, nonce 77; without the phrase the channels stay hidden
    std::vector<uint8_t> rc(8, 0);
    rc[1] = 0xAB; rc[2] = 0xCD; rc[3] = 0x12; rc[4] = 0x34; rc[5] = 0x56; rc[6] = 0x80;
    {
        uint8_t m[7]; std::memcpy(m, rc.data(), 7);
        const uint16_t c = elrsCrc(14, kElrsCrc14Poly, m, 7, (uint16_t)(elrsCrcInit(uid[4], uid[5]) ^ 77));
        rc[0] |= (uint8_t)((c >> 8) << 2); rc[7] = (uint8_t)c;
    }
    d = elrsParse(rc.data(), rc.size(), link);
    CHECK(d.ok && d.encrypted && d.detail.find("ch1") == std::string::npos, "ELRS frame without phrase must stay structure only: %s", d.detail.c_str());
    ElrsLink withPhrase; withPhrase.known = true; withPhrase.phrase = true; withPhrase.uid = uid; withPhrase.uid4 = uid[4]; withPhrase.uid5 = uid[5];
    d = elrsParse(rc.data(), rc.size(), withPhrase);
    CHECK(d.ok && d.detail.find("ch1-4") != std::string::npos, "ELRS frame with phrase: %s", d.detail.c_str());
    ElrsLink noLink;
    CHECK(!elrsParse(rc.data(), rc.size(), noLink).ok, "ELRS frame with no link known must not decode");

    // ExpressLRS 3.3.1 packet layer only. OTA CRC14 vectors for
    // "onair test", hop 80, nonce 65. A LoRa SYNC can announce a new rate.
    const uint8_t sync2G4[][8] = {
        {0x4e, 80, 65, 0x00, 5, 0x89, 0x8c, 0x0e},
        {0xc6, 80, 65, 0x10, 5, 0x89, 0x8c, 0xc6},
        {0xe2, 80, 65, 0x20, 5, 0x89, 0x8c, 0xc9},
        {0x6a, 80, 65, 0x30, 5, 0x89, 0x8c, 0x01}
    };
    // 4.1.0 OTA v4 SYNC vectors in the same mode order as above.
    const uint8_t syncV4[][8] = {
        {0x32, 80, 65, 33, 5, 0x89, 0x8c, 0x97},
        {0xe6, 80, 65, 32, 5, 0x89, 0x8c, 0x90},
        {0x62, 80, 65, 31, 5, 0x89, 0x8c, 0x17},
        {0xb6, 80, 65, 30, 5, 0x89, 0x8c, 0x10}
    };
    const char* modes[] = {"F1000", "F500", "D500", "D250"};
    const uint8_t slot2[] = {0xf8, 0xab, 0xcd, 0x12, 0x34, 0x56, 0x80, 0xef};
    const uint8_t slot3[] = {0x74, 0xab, 0xcd, 0x12, 0x34, 0x56, 0x80, 0x1f};
    for (int i = 0; i < 4; ++i) {
        ElrsLink ism, sub;
        auto announcement = elrsParse(sync2G4[i], 8, ism, ElrsPhy::LoRa2G4);
        CHECK(announcement.ok && announcement.detail.find(modes[i]) != std::string::npos, "ISM2G4 rate %d", i);
        CHECK(elrsParse(slot2, 8, ism, ElrsPhy::Flrc2G4).ok, "FLRC Wide slot 2");
        CHECK(!elrsParse(slot3, 8, ism, ElrsPhy::Flrc2G4).ok, "FLRC rejects slot 3");
        CHECK(elrsParse(slot3, 8, ism, ElrsPhy::LoRa2G4).ok, "rate announcement precedes the switch");
        auto other = elrsParse(sync2G4[i], 8, sub);
        CHECK(other.ok && other.detail.find(modes[i]) == std::string::npos, "sub-GHz rate %d", i);
        auto v4 = elrsParse(syncV4[i], 8, ism, ElrsPhy::LoRa2G4);
        CHECK(v4.ok && ism.version == 4 && ism.rateIndex == 33 - i &&
              v4.detail.find(modes[i]) != std::string::npos, "OTA v4 FLRC announcement %d", i);
    }
    const uint8_t lora500[] = {0x72, 80, 65, 29, 5, 0x89, 0x8c, 0x4e};
    ElrsLink loraLink;
    auto normal = elrsParse(lora500, 8, loraLink, ElrsPhy::LoRa2G4);
    CHECK(normal.ok && normal.detail.find("LoRa 500 Hz") != std::string::npos, "LoRa 500 Hz mislabeled FLRC");

    // Model ID 10: the advertised byte is 0x8c ^ 0x35, CRC uses 0x8c.
    const uint8_t modelSync[] = {0x92, 80, 65, 29, 5, 0x89, 0xb9, 0x57};
    CHECK(!elrsParse(modelSync, 8, noLink, ElrsPhy::LoRa2G4).ok, "missing Model Match UID");
    auto model = elrsParse(modelSync, 8, withPhrase, ElrsPhy::LoRa2G4);
    CHECK(model.ok && model.id == "898C" && model.detail.find("Model Match") != std::string::npos,
          "Model Match SYNC with phrase");
    CHECK(elrsParse(rc.data(), rc.size(), withPhrase).ok, "Model Match retains original UID");

    // 2.5.2 Hybrid uses a different channel packing from 3.x.
    const uint8_t legacySync[] = {0x5a, 80, 65, 64, 5, 0x89, 0x8c, 0xb7};
    const uint8_t legacyRc[] = {0xac, 0xab, 0xcd, 0x12, 0x34, 0x56, 0x80, 0x38};
    auto legacy = elrsParse(legacySync, 8, withPhrase, ElrsPhy::LoRa2G4);
    CHECK(legacy.ok && legacy.detail.find("LoRa 250 Hz") != std::string::npos, "legacy 250 Hz");
    auto channels = elrsParse(legacyRc, 8, withPhrase, ElrsPhy::LoRa2G4);
    CHECK(channels.ok && channels.detail.starts_with("ch1-4 685 821 73 210") && channels.channels.values[4] == 1, "legacy: %s", channels.detail.c_str());

    // The unversioned Wide layout is initially ambiguous. A CRC slot
    // of four resolves it. SF8 is already unambiguous on 2.4 GHz.
    const uint8_t rc1Sync[] = {246, 80, 65, 96, 5, 137, 140, 112};
    const uint8_t rc1Slow[] = {66, 80, 65, 144, 5, 137, 140, 67};
    const uint8_t rc1Slot4[] = {88, 171, 205, 18, 52, 86, 128, 1};
    CHECK(elrsParse(rc1Sync, 8, withPhrase, ElrsPhy::LoRa2G4, 6).ok, "ambiguous SYNC");
    auto rc1 = elrsParse(rc1Slot4, 8, withPhrase, ElrsPhy::LoRa2G4);
    CHECK(rc1.ok && withPhrase.unversioned && rc1.detail.starts_with("ch1-4 427 179 833 344, AUX1 1") && rc1.channels.values[4] == 1, "RC1 slot 4");
    CHECK(elrsParse(rc1Slow, 8, withPhrase, ElrsPhy::LoRa2G4, 8).ok &&
          withPhrase.unversioned && withPhrase.rateIndex == 9, "RC1 SF8");
    CHECK(!elrsParse(rc1Slot4, 8, withPhrase, ElrsPhy::LoRa2G4).ok, "50 Hz has only two slots");

    // Early firmware uses two addressed CRC8 formats.
    const uint8_t earlySync[] = {50, 80, 65, 66, 5, 137, 140, 26};
    const uint8_t earlyRc[] = {48, 171, 205, 18, 52, 86, 128, 248};
    const uint8_t r9[] = {50, 80, 65, 0, 5, 137, 140, 158};
    CHECK(elrsParse(earlySync, 8, withPhrase).detail.find("OTA v0.x") != std::string::npos, "v0 CRC8");
    CHECK(elrsParse(earlyRc, 8, withPhrase).detail.starts_with("ch1-4 685 821 73 210"), "v0 Hybrid");
    CHECK(elrsParse(r9, 8, withPhrase).detail.find("OTA R9") != std::string::npos, "R9 CRC8");
    CHECK(withPhrase.rateIndex == -1, "R9 has no rate field");
    CHECK(!elrsParse(earlyRc, 8, withPhrase).ok, "mixed addressed CRC formats");
    const uint8_t oldSync[] = {0, 8, 1, 241, 157, 16, 158, 140};
    const uint8_t oldRc[] = {2, 20, 3, 4, 5, 6, 59, 127};
    auto prototype = elrs021Link("onair test");
    CHECK(!elrs021Parse(oldSync, noLink).ok, "v0.21 needs the full UID");
    CHECK(!elrs021Parse(oldRc, prototype).ok, "v0.21 requires SYNC");
    CHECK(elrs021Parse(oldSync, prototype).detail.find("OTA v0.21") != std::string::npos, "v0.21 SYNC");
    CHECK(elrs021Parse(oldRc, prototype).type == "RC or link stats", "v0.21 type in byte 6");

    // In 16-channel mode the second bank carries no stick values.
    // 4.2.0-RC1 adds bit 7 of the flags to distinguish 12-channel mode.
    const uint8_t fullSync[][13] = {
        {2, 80, 65, 81, 5, 137, 140, 0, 0, 0, 0, 209, 237},
        {2, 80, 65, 81, 5, 137, 140, 0, 0, 0, 0, 100, 161},
        {2, 80, 65, 28, 1, 137, 140, 0, 0, 0, 0, 190, 80},
        {2, 80, 65, 28, 128, 137, 140, 0, 0, 0, 0, 123, 228}
    };
    const uint8_t highBank[][13] = {
        {64, 171, 205, 18, 52, 86, 128, 0, 0, 0, 0, 60, 152},
        {64, 171, 205, 18, 52, 86, 128, 0, 0, 0, 0, 137, 212},
        {64, 171, 205, 18, 52, 86, 128, 0, 0, 0, 0, 132, 77}
    };
    for (int i = 0; i < 4; ++i) {
        auto announcement = elrsParse(fullSync[i], 13, withPhrase, ElrsPhy::LoRa2G4);
        CHECK(announcement.ok && withPhrase.unversioned == (i == 0), "Full SYNC %d", i);
        auto bank = elrsParse(highBank[i == 3 ? 2 : i], 13, withPhrase, ElrsPhy::LoRa2G4);
        CHECK(bank.ok && bank.detail.find(i == 3 ? "ch1-4" : "CH9-16") != std::string::npos, "high bank %d", i);
    }

    // Check raw values and presence separately. A zero switch is valid.
    auto ota4 = [&](std::array<uint8_t, 8> packet, int version, int slotOrNonce, double time) {
        uint16_t init = (uid[4] << 8) | uid[5];
        if (version == 3) {
            init ^= 3;
            packet[0] |= slotOrNonce << 2;
        } else {
            init = elrsCrcInit(uid[4], uid[5]) ^ slotOrNonce;
        }
        const auto sum = elrsCrc(14, kElrsCrc14Poly, packet.data(), 7, init);
        packet[0] = (packet[0] & 3) | ((sum >> 8) << 2);
        packet[7] = (uint8_t)sum;
        return elrsParse(packet.data(), 8, withPhrase, ElrsPhy::Flrc2G4, 0, time);
    };
    RcDevice dev;
    for (int version : {3, 4}) {
        const auto flags = (uint8_t)(version == 3 ? 1 : 33);
        CHECK(ota4({2, 80, 65, flags, 5, 137, 140}, version, 0, 0).ok, "Hybrid SYNC");
        for (int i = 0; i < 7; ++i) {
            const int value = i == 6 ? 15 : i;
            const uint8_t sw = 0xc0 | (i << 3) | value;
            auto frame = ota4({0, 0xab, 0xcd, 0x12, 0x34, 0x56, sw}, version, version == 3 ? 0 : 67 + 2*i, .01);
            const auto& c = frame.channels;
            CHECK(c.mode == ElrsChannels::Hybrid && c.count == 12 && c.ack == 1, "Hybrid flags");
            CHECK(c.values[4] == 1 && c.values[5 + i] == value && c.maxima[5 + i] == (i == 6 ? 15 : 7), "Hybrid CH%d", i + 6);
            ota::updateChannels(dev, frame, i * .01);
        }
        CHECK(dev.channels.maxima[5] == 7 && dev.channels.values[5] == 0 && dev.channels.values[11] == 15, "rotating switches");
        CHECK(dev.channelTimes[5] == 0 && dev.channelTimes[11] == .06, "per-channel timestamps");
    }
    for (int rate = 0; rate < 4; ++rate) {
        const auto flags = (uint8_t)((rate << 4) | 2);
        CHECK(ota4({2, 80, 65, flags, 5, 137, 140}, 3, 0, 1).ok, "Wide SYNC");
        const double tick = rate == 1 ? .002 : .001;
        auto frame = ota4({0, 0, 0, 0, 0, 0, 0x85}, 3, 1, 1 + tick);
        CHECK(frame.channels.mode == ElrsChannels::Wide && frame.channels.values[7] == 5, "Wide %s nonce 66", modes[rate]);
        ota::updateChannels(dev, frame, 1);
        CHECK(!dev.channels.maxima[11], "reset switches on mode change");
        frame = ota4({0, 0, 0, 0, 0, 0, 0x43}, 3, 2, 1 + 6 * tick);
        CHECK(frame.channels.power == 3 && frame.channels.ack == 1, "Wide TX power");
        for (double time : {1 + tick * 1.49, 1 + tick * 2, 5.0}) {
            frame = ota4({0, 0, 0, 0, 0, 0, 0x85}, 3, 1, time);
            CHECK(frame.channels.maxima[4] == 1 && !frame.channels.maxima[7] && !frame.channels.maxima[8],
                  "unverified Wide index");
        }
        CHECK(ota4({2, 80, 65, (uint8_t)(33 - rate), 14, 137, 140}, 4, 0, 2).ok, "v4 Wide SYNC");
        auto wide4 = ota4({0, 0, 0, 0, 0, 0, 0xc9}, 4, 73, 2.1);
        CHECK(wide4.channels.values[7] == 9 && wide4.channels.maxima[7] == 63 &&
              wide4.channels.armed == 1 && wide4.channels.ack == 1, "v4 Wide rotated index");
        auto stats = ota4({0, 129, 0xb7, 0xc1, 0xe2, 0xf6, 42}, 4, 74, 2.2);
        CHECK(stats.type == "Link stats" && stats.channels.count == 0 && stats.fragment == std::vector<uint8_t>{42} &&
              stats.linkStats.find("LQ 98%, RSSI -55/-65 dBm, SNR -2.50 dB") == 0, "v4 stats: %s", stats.detail.c_str());
    }
    elrsParse(sync2G4[0], 8, withPhrase, ElrsPhy::Flrc2G4, 0, 1);
    auto ambiguous = ota4({0, 0, 0, 0, 0, 0, 127}, 3, 1, 1.001);
    CHECK(!ambiguous.channels.maxima[7] && ambiguous.detail.find("Wide raw 127") != std::string::npos, "TLM off");
    auto stats3 = ota4({3, 1, 55, 65, 98, 8, 0}, 3, 0, 1);
    CHECK(stats3.type == "Link stats" && stats3.fragment.empty() && stats3.linkStats.find("MSP ACK 0") != std::string::npos,
          "v3 short stats");
    auto msp = ota4({1, 3, 42, 11, 12, 13, 14}, 3, 0, 1);
    CHECK(msp.type == "MSP" && msp.fragmentIndex == 3 && msp.fragment.size() == 5 && !msp.downlink, "MSP data");
    for (int version : {3, 4}) {
        for (int mode : {0, 1, 2}) {
            if (version == 3 && mode == 2) continue;
            withPhrase.version = version;
            withPhrase.switchMode = mode;
            withPhrase.tlmDenom = 1;
            withPhrase.unversioned = false;
            ota::clearChannels(dev);
            for (int high : {0, 1, 0}) {
                uint8_t packet[13] = {uint8_t(0x94 | (high << 6)), 171, 205, 18, 52, 86, 128};
                const uint16_t init = version == 3 ? 0x898f : elrsCrcInit(uid[4], uid[5]) ^ 73;
                const uint16_t sum = elrsCrc(16, kElrsCrc16Poly, packet, 11, init);
                packet[11] = (uint8_t)sum;
                packet[12] = sum >> 8;
                auto frame = elrsParse(packet, 13, withPhrase, ElrsPhy::LoRa2G4);
                const auto& c = frame.channels;
                const int first = high && mode == 1 ? 8 : 0;
                const int second = mode == 1 ? first + 4 : 4 + (version == 3) + 4 * high;
                CHECK(c.values[first] == 427 && c.values[second] == 128 && c.power == 3 && c.ack == 1, "Full banks");
                CHECK((version == 3 ? c.aux1 : c.armed) == 1, "Full arm/AUX1 bit");
                if (mode == 1 && high) CHECK(!c.maxima[0] && c.maxima[15], "Full high bank");
                ota::updateChannels(dev, frame, 1);
            }
            const int expected = mode == 1 ? 16 : 12 + (version == 3);
            CHECK(dev.channels.count == expected && dev.channels.maxima[expected - 1] == 1023, "merged Full banks");
            CHECK(dev.channels.values[0] == 427 && dev.channels.values[4] == (version == 3 && mode != 1 ? 1 : 128), "Full CH5");
        }
    }
    // A fragment may be repeated, lost or corrupted. Require the inner CRC8.
    std::vector<uint8_t> battery = {0xea, 10, 8, 0, 168, 0, 21, 0, 1, 2, 89};
    battery.push_back(crc::msbBytes<8, 0xd5>(battery.data() + 2, 9, 0));
    ota::Assembly assembly;
    auto part = [&](int index, size_t offset, size_t length) {
        Decoded frame;
        frame.fragmentIndex = index;
        frame.fragment.assign(battery.begin() + offset, battery.begin() + offset + length);
        assembly.feed(frame, 1);
        return frame.telemetry;
    };
    CHECK(part(1, 0, 5).empty() && part(0, 10, 2).empty(), "missing fragment");
    part(1, 0, 5);
    part(2, 5, 5);
    part(2, 5, 5);
    CHECK(part(0, 10, 2) == "CRSF Battery 16.8 V, 2.1 A, 258 mAh, 89%", "CRSF reassembly");
    battery[4] ^= 1;
    part(1, 0, 5);
    CHECK(part(0, 5, 7).empty(), "bad CRSF CRC");

    // Barometric altitude can arrive with or without the optional climb rate.
    auto baro = [](std::vector<uint8_t> bytes) {
        bytes.push_back(crc::msbBytes<8, 0xd5>(bytes.data() + 2, bytes.size() - 2, 0));
        Decoded frame;
        ota::crsf(frame, bytes);
        return frame.telemetry;
    };
    CHECK(baro({0xea, 4, 0x09, 0x27, 0x15}) == "CRSF Baro 0.5 m", "CRSF altitude only");
    CHECK(baro({0xea, 5, 0x09, 0x80, 42, 0xff}) == "CRSF Baro 42.0 m, -0.03 m/s", "CRSF altitude and descent");

    // ---- MAVLink
    CHECK(mavCrcExtra(0) == 50 && mavCrcExtra(33) == 104 && mavCrcExtra(253) == 83, "CRC_EXTRA");
    std::vector<uint8_t> hb = {0, 0, 0, 0, 2, 3, 0x51, 4, 3};
    const auto f1 = mavlinkFrame(1, 0, 5, 1, 1, hb);
    const auto f2 = mavlinkFrame(2, 0, 6, 1, 1, hb);
    Decoded chunk;
    chunk.fragmentIndex = 1;
    chunk.fragment = {0x10, 5, f1[0], f1[1], f1[2], f1[3], f1[4]};
    assembly.feed(chunk, 2);
    chunk.fragmentIndex = 0;
    chunk.fragment = {0};
    assembly.feed(chunk, 2);
    CHECK(chunk.telemetry.empty(), "partial MAVLink");
    chunk.fragmentIndex = 1;
    chunk.fragment = {0x10, (uint8_t)(f1.size() - 5)};
    chunk.fragment.insert(chunk.fragment.end(), f1.begin() + 5, f1.end());
    assembly.feed(chunk, 2.1);
    chunk.fragmentIndex = 0;
    chunk.fragment = {0};
    assembly.feed(chunk, 2.1);
    CHECK(chunk.telemetry.find("HEARTBEAT") != std::string::npos, "MAVLink over ELRS");
    std::vector<uint8_t> stream = {0x11, 0x22};
    stream.insert(stream.end(), f1.begin(), f1.end());
    stream.insert(stream.end(), f2.begin(), f2.end());
    size_t used = 0;
    auto v = mavlinkScan(stream.data(), stream.size(), &used);
    CHECK(v.size() == 2 && v[0].type == "HEARTBEAT" && used == stream.size(), "two heartbeats, got %zu", v.size());
    // position: 54.6872 N, 25.2797 E, 180 m
    std::vector<uint8_t> pos(28, 0);
    const int32_t lat = 546872000, lon = 252797000, alt = 180000;
    std::memcpy(&pos[4], &lat, 4); std::memcpy(&pos[8], &lon, 4); std::memcpy(&pos[12], &alt, 4);
    const auto f3 = mavlinkFrame(1, 33, 0, 1, 1, pos);
    v = mavlinkScan(f3.data(), f3.size());
    CHECK(v.size() == 1 && v[0].hasPos && std::fabs(v[0].lat - 54.6872) < 1e-6 && std::fabs(v[0].lon - 25.2797) < 1e-6, "position");
    auto corrupt = f3; corrupt[10] ^= 4;
    CHECK(mavlinkScan(corrupt.data(), corrupt.size()).empty(), "bad MAVLink CRC accepted");
    const size_t half = f3.size() / 2;
    size_t u = 99;
    v = mavlinkScan(f3.data(), half, &u);
    CHECK(v.empty() && u == 0, "a partial frame stays for the next packet (used %zu)", u);

    // ---- SiK
    const uint8_t t9[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    CHECK(sikCrc16(t9, 9) == 0xBEEF, "SiK crc16 0x%04X (from the tables of crc.c)", sikCrc16(t9, 9));
    std::vector<uint8_t> ge = {0x12, 0x34, 0x56, 0xAB, 0xCD, 0xEF}, enc, dec;
    sikGolayEncode(ge.data(), ge.size(), enc);
    int cor = 0;
    enc[1] ^= 0x10; enc[8] ^= 0x41;
    CHECK(sikGolayDecode(enc.data(), enc.size(), dec, &cor) && dec == ge && cor >= 2, "Golay corrects bit errors (corrected %d)", cor);
    for (bool golay : {false, true}) {
        std::vector<uint8_t> data(40, 0x5A);
        auto pkt = sikBuild(0x1234, data, 777, golay);
        SikPacket s = sikParse(pkt.data(), pkt.size());
        CHECK(s.ok && s.netId == 0x1234 && s.data == data && s.window == 777 && s.golay == golay, "SiK packet golay=%d: ok %d net %x", golay, s.ok, s.netId);
        pkt[golay ? 30 : 10] ^= 0xFF;
        CHECK(!sikParse(pkt.data(), pkt.size()).ok, "damaged SiK packet golay=%d accepted", golay);
    }

    // ---- FrSky
    const uint16_t ch[8] = {1500, 1600, 1700, 1800, 2000, 2200, 2400, 2600};
    auto d8 = frskyD8Build(0xABCD, 3, ch);
    d = frskyD8Parse(d8.data(), d8.size());
    CHECK(d.ok && d.id == "ABCD" && d.detail.find("1500 1600") == 0, "D8: %s", d.detail.c_str());
    d8[8] ^= 1;
    CHECK(!frskyD8Parse(d8.data(), d8.size()).ok, "damaged D8");
    auto x = frskyXBuild(0x1234, 12, std::vector<uint8_t>(14, 0x40));
    d = frskyXParse(x.data(), x.size());
    CHECK(d.ok && d.id == "1234", "D16");

    // ---- FlySky
    const uint16_t fc[8] = {1500, 1400, 1300, 1200, 1100, 1000, 1700, 1900};
    auto fp = flyskyBuild(0x11223344, fc);
    d = flyskyParse(fp.data(), fp.size());
    CHECK(d.ok && d.id == "11223344" && d.detail.find("1500 1400") == 0, "AFHDS: %s %s", d.id.c_str(), d.detail.c_str());
    const uint16_t f2c[14] = {1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500};
    auto f2p = afhds2aBuild(0xAABBCCDD, 0x01020304, f2c);
    d = flyskyParse(f2p.data(), f2p.size());
    CHECK(d.ok && d.type == "AFHDS 2A channels", "AFHDS 2A");
    f2p[9] = 0x10; f2p[10] = 0x00;   // 16 us is no servo value
    CHECK(!flyskyParse(f2p.data(), f2p.size()).ok, "implausible AFHDS 2A accepted");

    // ---- Reticulum
    uint8_t seed[32], x25519[32], rnd[10];
    for (int i = 0; i < 32; i++) { seed[i] = (uint8_t)(i * 3 + 1); x25519[i] = (uint8_t)(200 - i); }
    for (int i = 0; i < 10; i++) rnd[i] = (uint8_t)(i + 9);
    std::array<uint8_t, 16> dst{};
    const std::string app = "node one";
    auto ann = reticulumAnnounce(seed, x25519, "lxmf.delivery", rnd, std::vector<uint8_t>(app.begin(), app.end()), 2, &dst);
    d = reticulumParse(ann.data(), ann.size());
    CHECK(d.ok && d.type == "ANNOUNCE" && d.id == hexOf(dst.data(), 16) && d.detail.find("signature good") != std::string::npos && d.detail.find("node one") != std::string::npos, "announce: %s", d.detail.c_str());
    auto tampered = ann; tampered[20] ^= 1;
    CHECK(!reticulumParse(tampered.data(), tampered.size()).ok, "tampered announce accepted");
    std::vector<uint8_t> data = {0x00, 1};                       // HEADER_1, single, DATA
    data.insert(data.end(), 16, 0x77);
    data.push_back(0);
    data.insert(data.end(), 30, 0xEE);
    d = reticulumParse(data.data(), data.size());
    CHECK(d.ok && d.type == "DATA" && d.encrypted, "encrypted data frame is structure only");
    // RNode split
    RnodeReassembly st;
    std::vector<uint8_t> a = {0x31, 1, 2, 3}, b = {0x31, 4, 5}, pkt;
    CHECK(!rnodeUnframe(a.data(), a.size(), st, pkt), "first half is not a packet");
    CHECK(rnodeUnframe(b.data(), b.size(), st, pkt) && pkt.size() == 5 && pkt[3] == 4, "split packet");
    // ---- MAVLink battery and relative altitude (SYS_STATUS, GLOBAL_POSITION_INT)
    {
        std::vector<uint8_t> sys(31, 0);
        sys[14] = 0x10; sys[15] = 0x2A;                       // voltage_battery 10768 mV
        const auto fv = mavlinkFrame(1, 1, 7, 1, 1, sys);
        auto vs = mavlinkScan(fv.data(), fv.size());
        CHECK(!vs.empty() && vs[0].hasVolt && std::fabs(vs[0].voltV - 10.768) < 1e-6, "SYS_STATUS battery voltage");
        std::vector<uint8_t> gp(28, 0);
        gp[16] = 0x39; gp[17] = 0x30;                         // relative_alt 12345 mm
        const auto fg = mavlinkFrame(1, 33, 8, 1, 1, gp);
        auto gs = mavlinkScan(fg.data(), fg.size());
        CHECK(!gs.empty() && gs[0].hasAlt && std::fabs(gs[0].relAltM - 12.345) < 1e-6, "GLOBAL_POSITION_INT relative altitude");
    }
    // ---- trends: the series keeps its window and its minimum gap; a rate counts events per whole second and forgets old seconds
    {
        TrendSeries ts(10, 0.5);
        for (int i = 0; i < 120; i++) ts.add(i * 0.25, (float)i);   // a point every 0.5 s, the last one takes the value of the last sample
        CHECK(ts.size() == 21, "trend window keeps 21 points, got %zu", ts.size());
        CHECK(ts.values().back() == 119.f, "trend keeps the newest value of a gap");
        ts.add(5.0, 1.f);                                     // time went back: a new capture
        CHECK(ts.size() == 1, "trend restarts when time goes back");
        RateRing r(5);
        r.count(0.2); r.count(0.7); r.count(1.5); r.count(1.6); r.count(1.6, 3);
        const auto s1 = r.series(2.3);                        // last complete second 1: 2 in second 0, 5 in second 1
        CHECK(s1.size() == 5 && s1[3] == 2.f && s1[4] == 5.f && s1[0] == 0.f, "rate bins of the last complete seconds");
        r.count(7.0);                                         // seconds 2..6 are empty, and the old bins are gone
        const auto s2 = r.series(7.5);
        CHECK(s2[0] == 0.f && s2[4] == 0.f && s2[3] == 0.f, "rate forgets seconds older than the window");
        r.count(7.1);
        const auto s3 = r.series(8.5);
        CHECK(s3[4] == 2.f, "rate counts the newest second");
    }
    return testSummary("rclink_proto");
}
