// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Regression tests for the G6 audit fixes (science, smart devices, mesh): hostile NFC NDEF records, SCADA noise and caps, health tracker caps,
// W-MBus 0xFD extension codes and VIFE, Zigbee APS command acks, LoRaWAN regional plans.
#include "dect2/lorawan/lorawan_health.h"
#include "dect2/lorawan/lorawan_plan.h"
#include "dect2/mesh/mesh_census.h"
#include "dect2/mesh/mesh_coverage.h"
#include "dect2/nfc/nfc_proto.h"
#include "dect2/wmbus/wmbus_proto.h"
#include "dect2/x40/scada_proto.h"
#include "dect2/zwave/homenet_health.h"
#include <cstring>
#include <string>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

static std::vector<uint8_t> tlv(const std::vector<uint8_t>& rec) {
    std::vector<uint8_t> m = {0x03, (uint8_t)rec.size()};
    m.insert(m.end(), rec.begin(), rec.end());
    m.push_back(0xFE);
    return m;
}

static void testNfc() {
    // fails without the fix: the 0xF0-byte record ID runs past the end, end - p underflows and the payload copy reads far out of bounds
    nfc::NdefMessage a = nfc::parseType2Ndef(tlv({0xD9, 0x01, 0x05, 0xF0, 'T', 'a', 'b', 'c'}));
    CHECK(!a.valid || a.records.empty() || a.records[0].payload.empty(), "oversized ID: no payload invented");
    // fails without the fix: the four-byte length is built with a signed shift of a byte over 0x7F (undefined), the length then clamps, not wraps
    nfc::NdefMessage b = nfc::parseType2Ndef(tlv({0xC1, 0x01, 0x80, 0x00, 0x00, 0x00, 'T', 0x02, 'e', 'n', 'x'}));
    CHECK(!b.valid || b.records[0].payload.size() <= 4, "huge payload length clamps to the bytes present");
    // fails without the fix: UTF-16 text is shown as bytes with NULs, and the record ID and MB/ME flags are dropped
    nfc::NdefMessage c = nfc::parseType2Ndef(tlv({0xD9, 0x01, 0x0A, 0x02, 'T', 'i', 'd', 0x82, 'e', 'n', 0xFF, 0xFE, 'h', 0, 'i', 0}));
    CHECK(c.valid && c.records.size() == 1 && c.records[0].text == "hi" && c.records[0].id == "id" && c.records[0].mb && c.records[0].me,
          "UTF-16 text, id and flags: valid %d text '%s'", c.valid, c.records.empty() ? "" : c.records[0].text.c_str());
}

static scada::Frame dnpFrame(int src, int dst, bool crcOk) {
    scada::Frame f; f.proto = scada::Dnp3; f.crcOk = crcOk; f.timeSec = 1;
    f.bytes = {0x05, 0x64, 5, 0xC0, (uint8_t)(dst & 255), (uint8_t)(dst >> 8), (uint8_t)(src & 255), (uint8_t)(src >> 8), 0, 0};
    return f;
}

static void testScada() {
    scada::Tracker t;
    // fails without the fix: devices and peer lists are created from the addresses of frames whose CRC failed
    for (int i = 0; i < 3000; i++) t.add(dnpFrame(1 + i * 7 % 60000, 2 + i * 13 % 60000, false));
    for (int a = 1; a < 200; a++) { scada::Frame f; f.proto = scada::Modbus; f.crcOk = false; f.bytes = {(uint8_t)a, 3, 0, 0}; t.add(f); }
    CHECK(t.devices().empty(), "noise created %zu devices", t.devices().size());
    // fails without the fix: the device map has no cap, so valid-looking frames with random addresses grow it without limit
    for (int i = 0; i < 3000; i++) t.add(dnpFrame(1 + i * 7 % 60000, 2 + i * 13 % 60000, true));
    CHECK(t.devices().size() <= scada::Tracker::kMaxDevices, "devices %zu over the cap", t.devices().size());
    // fails without the fix: one device keeps every address it talked to
    scada::Tracker u;
    for (int i = 0; i < 1000; i++) u.add(dnpFrame(5, 100 + i, true));
    for (const auto& d : u.devices()) CHECK(d.peers.size() <= scada::Tracker::kMaxPeers, "peers %zu over the cap", d.peers.size());
}

static void testTrackers() {
    // fails without the fix: devices, join times and alert keys are all unbounded
    LorawanHealth lw;
    std::vector<LorawanHealth::Finding> out;
    for (int i = 0; i < 20000; i++) {
        LwHealthFrame f; f.t = 1000 + i; f.mtype = 0; char b[20]; snprintf(b, sizeof b, "%016X", i); f.devEui = b;
        lw.add(f, out);
    }
    CHECK(lw.devices().size() <= 5000, "LoRaWAN devices %zu", lw.devices().size());
    // fails without the fix: nodes_, gaps_, first_ and recent_ grow with every id heard
    HomeNetHealth hn;
    for (int i = 0; i < 20000; i++) { HomeNetFrame f; f.t = 1000 + i; f.src = "n" + std::to_string(i); f.dst = "x"; f.seq = 1; f.rssi = -80; hn.add(f); }
    CHECK(hn.nodes().size() <= 5000, "Z-Wave nodes %zu", hn.nodes().size());
    // fails without the fix: the census node map is unbounded
    MeshCensus mc;
    for (int i = 0; i < 20000; i++) { MeshCensusFrame f; f.t = 1000 + i; f.from = "!" + std::to_string(i); f.packetId = (uint32_t)i + 1; mc.add(f); }
    CHECK(mc.nodes().size() <= 5000, "mesh nodes %zu", mc.nodes().size());
    // fails without the fix: coverage cells are unbounded
    MeshCoverage cov(0.01);
    for (int i = 0; i < 60000; i++) cov.add(10 + (i % 200) * 0.01, 10 + (i / 200) * 0.01, 5, 9, true, i);
    CHECK(cov.size() <= 20000, "coverage cells %zu", cov.size());
}

static void testWmbus() {
    using namespace dect2::wmbus;
    std::vector<Record> r; bool m = false;
    // fails without the fix: 0xFD 0x46 is shown as "VIF FD 46" with a raw integer and no unit
    const uint8_t volt[] = {0x02, 0xFD, 0x46, 0x10, 0x27};
    CHECK(parseRecords(volt, sizeof volt, r, m) && r.size() == 1 && r[0].quantity == "Voltage" && r[0].value == "10.000 V", "voltage '%s' '%s'", r.empty() ? "" : r[0].quantity.c_str(), r.empty() ? "" : r[0].value.c_str());
    r.clear();
    const uint8_t cur[] = {0x02, 0xFD, 0x5B, 0x2C, 0x01};
    CHECK(parseRecords(cur, sizeof cur, r, m) && r.size() == 1 && r[0].quantity == "Current" && r[0].value == "30.0 A", "current '%s'", r.empty() ? "" : r[0].value.c_str());
    r.clear();
    // fails without the fix: the VIFE are skipped, so the factor 10^1 is lost (1000 x 10^-3 m3 would read 1.000)
    const uint8_t mul[] = {0x04, 0x93, 0x77, 0xE8, 0x03, 0x00, 0x00};
    CHECK(parseRecords(mul, sizeof mul, r, m) && r.size() == 1 && r[0].value == "10.00 m3", "multiplicative VIFE '%s'", r.empty() ? "" : r[0].value.c_str());
    r.clear();
    // fails without the fix: the per-hour VIFE is ignored, so the unit stays m3
    const uint8_t per[] = {0x04, 0x93, 0x22, 0xE8, 0x03, 0x00, 0x00};
    CHECK(parseRecords(per, sizeof per, r, m) && r.size() == 1 && r[0].value == "1.000 m3/h", "per hour VIFE '%s'", r.empty() ? "" : r[0].value.c_str());
    r.clear();
    // fails without the fix: the additive correction constant 10^-1 is ignored
    const uint8_t addc[] = {0x04, 0x93, 0x7A, 0xE8, 0x03, 0x00, 0x00};
    CHECK(parseRecords(addc, sizeof addc, r, m) && r.size() == 1 && r[0].value == "1.100 m3", "additive VIFE '%s'", r.empty() ? "" : r[0].value.c_str());
}

static void testPlans() {
    // fails without the fix: these four regional plans do not exist
    CHECK(lorawan::kPlans >= 12 && std::string(lorawan::planName(lorawan::IN865)) == "IN865" && !lorawan::planChannels(lorawan::KR920).empty()
          && !lorawan::planChannels(lorawan::RU864).empty() && lorawan::planChannels(lorawan::CN470).size() >= 96, "IN865 / KR920 / RU864 / CN470 plans");
}

int main() {
    testNfc();
    testScada();
    testTrackers();
    testWmbus();
    testPlans();
    return testSummary("g6 fix");
}
