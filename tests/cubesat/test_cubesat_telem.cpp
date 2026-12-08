// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Telemetry parsing on frames built here field by field from the layouts: the FUNcube family, GOMX-1 beacon A and text beacons.
#include "dect2/cubesat/cubesat_telem.h"
#include <cmath>
#include <string>
#include <vector>
using namespace dect2::cubesat;
#include "../common/test_util.h"

struct Writer {
    std::vector<uint8_t> d;
    size_t n = 0;
    void put(uint32_t v, int bits) {
        for (int i = bits - 1; i >= 0; i--, n++) {
            if (n / 8 >= d.size()) d.push_back(0);
            d[n / 8] |= (uint8_t)(((v >> i) & 1u) << (7 - n % 8));
        }
    }
};
static const TelField* find(const TelResult& r, const std::string& group, const std::string& name) {
    for (const auto& f : r.fields) if (f.group == group && f.name == name) return &f;
    return nullptr;
}
static void expect(const TelResult& r, const char* group, const char* name, const char* text) {
    const TelField* f = find(r, group, name);
    CHECK(f && f->text == text, "%s / %s: '%s', wanted '%s'", group, name, f ? f->text.c_str() : "(missing)", text);
}

int main() {
    Writer w;                                  // AO-73, WO10
    w.put(2, 2); w.put(9, 6);
    for (uint32_t v : {1000u, 2000u, 3000u, 150u, 8140u, 120u, 7u, 0u}) w.put(v, 16);
    for (uint32_t v : {20u, 21u, 22u, 12u, 1u, 2u, 3u, 4u}) w.put(v, 8);
    for (uint32_t v : {10u, 11u, 12u, 700u, 700u, 700u, 700u, 825u, 90u, 830u}) w.put(v, 10);
    for (uint32_t v : {100u, 101u, 200u, 100u, 100u, 100u}) w.put(v, 8);      // RF
    w.d.resize(256, 0);
    TelResult r;
    CHECK(parseTelemetry(kFramingAo40, w.d, {}, r), "FUNcube-1");
    CHECK(r.kind == "FUNcube realtime, frame WO10" && r.satellite == "FUNcube-1 (AO-73)", "%s / %s", r.kind.c_str(), r.satellite.c_str());
    expect(r, "EPS", "Battery voltage", "8140 mV");
    expect(r, "EPS", "MPPT mode", "4");
    expect(r, "BOB", "Panel temperature X+", "13.1 degC");
    expect(r, "BOB", "3.3 V bus", "3300 mV");
    expect(r, "BOB", "5 V bus", "4980 mV");
    expect(r, "RF", "RF temperature", "22.3 degC");
    expect(r, "RF", "TX 5 V current", "127.2 mA");

    std::vector<uint8_t> f2(256, 0);
    f2[0] = 0x40 | 12;
    CHECK(parseFuncube(f2, r) && r.satellite == "FUNcube-2" && r.kind.find("HR1") != std::string::npos, "FUNcube-2");
    expect(r, "EPS", "Battery heater", "off");
    expect(r, "EPS", "Battery 2 direction", "discharging");
    std::vector<uint8_t> nayif(256, 0);
    nayif[0] = 0xC0 | 17; nayif[1] = 0x08;
    CHECK(parseFuncube(nayif, r) && r.kind.find("FM1") != std::string::npos && find(r, "ASIB", "iMTQ uptime"), "Nayif-1");
    nayif[1] = 0x09;
    CHECK(!parseFuncube(nayif, r), "unknown extended id");
    f2[0] = 0x40 | 24;
    CHECK(!parseFuncube(f2, r), "frame type above 23");
    CHECK(!parseFuncube(std::vector<uint8_t>(255, 0), r), "wrong length");

    Writer g;
    g.put(0, 32);                              // CSP header
    g.put(123456, 32); g.put(5, 8);
    g.put(9, 16);
    g.put((uint16_t)(int16_t)-10, 16);         // OBC temperature 1: -2.5 degC
    g.d.resize(220, 0);
    CHECK(parseTelemetry(0, g.d, {}, r, 39430) && r.kind == "GOMX-1 beacon A" && r.satellite == "GOMX 1", "GOMX-1");
    expect(r, "Beacon", "Time", "123456 s");
    expect(r, "OBC", "Boot count", "9");
    expect(r, "OBC", "Temperature 1", "-2.50 degC");
    CHECK(!parseGomx1(std::vector<uint8_t>(215, 0), r), "short beacon");

    const std::string hello = "HELLO from orbit\r\n73";
    std::vector<uint8_t> t = {0, 1, 2};
    t.insert(t.end(), hello.begin(), hello.end());
    t.push_back(0xFF);
    CHECK(beaconText(t) == "HELLO from orbit  73", "'%s'", beaconText(t).c_str());
    CHECK(parseTelemetry(0, {1, 2}, t, r) && r.kind == "text beacon" && r.fields.size() == 1 && r.fields[0].name == "Text", "text beacon");
    CHECK(beaconText({'s', 'h', 'o', 'r', 't'}).empty(), "too short");
    CHECK(beaconText(std::vector<uint8_t>(20, '#')).empty(), "not words");
    CHECK(!parseTelemetry(0, {1, 2, 3}, {}, r), "nothing to read");
    return testSummary("cubesat_telem");
}
