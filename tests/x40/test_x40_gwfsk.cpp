// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// GW FSK: a channel marker, packets of each kind and an acknowledgement with impairments; nothing from other signals.
#include "x40_gen_hf.h"
#include <array>
using namespace x40hf; using namespace dect2;

static void field(std::vector<bool>& b, uint32_t v, int n) { for (int i = n - 1; i >= 0; i--) b.push_back((v >> i) & 1); }

static std::vector<bool> packet(int type, int sub, const std::array<uint8_t, 6>& d) {
    std::vector<bool> b;
    field(b, 2, 2); field(b, (uint32_t)type, 4); field(b, 0, 1); field(b, (uint32_t)sub, 7);
    for (uint8_t v : d) field(b, v, 8);
    field(b, 0x2AA, 10);
    return b;
}

int main() {
    std::vector<std::vector<bool>> bursts;
    std::vector<bool> marker;
    for (int v : {0xAA, 0x55, 0x38, 0xA3, 0x12, 0x34, 0x56, 0x78, 0x9A, 0xF2, 0xF2, 0xF2, 0xDE, 0xDE, 0xDE, 0xDE, 0xDE, 0xDE, 0xFF, 0x55}) field(marker, (uint32_t)v, 8);
    bursts.push_back(marker);
    bursts.push_back(packet(2, 106, {0x27, 0x47, 0x37, 0x17, 0x60, 0x20}));
    bursts.push_back(packet(2, 101, {0x26, 0x80, 0x00, 0x00, 0x00, 0x00}));
    bursts.push_back(packet(2, 101, {0xE2, 0x72, 0xFF, 0xFF, 0xE7, 0xE6}));
    bursts.push_back(packet(5, 41, {0x21, 0x00, 0x00, 0x00, 0x00, 0x00}));
    bursts.push_back(packet(5, 63, {0x55, 0x55, 0x55, 0x55, 0x55, 0x55}));
    const uint8_t digit[10] = {0x60, 0x20, 0x40, 0x00, 0x70, 0x30, 0x50, 0x10, 0x68, 0x28};
    std::string report;
    bursts.push_back(packet(5, 102, {0, 0, 0, 0, 0, 0}));
    for (int i = 0; i < 10; i++) {
        bursts.push_back(packet(5, 86, {i ? digit[i] : (uint8_t)0x74, digit[i], 0x2E, digit[9 - i], 0x5F, 0x13}));
        report += std::string(1, i ? (char)('0' + i) : '$') + (char)('0' + i) + "," + (char)('0' + 9 - i) + "NW";
    }
    bursts.push_back(packet(5, 118, {0x4C, 0x4C, 0x4C, 0x4C, 0x4C, 0x4C}));
    report += "******";
    std::vector<bool> ack;
    field(ack, 0x2AC, 10);
    bursts.push_back(ack);

    struct Case { Link l; double centre = 1500; bool reversed = false; };
    std::vector<Case> cases(7);
    for (auto& c : cases) c.l.snr = 12;
    cases[1].l.dial = -15; cases[1].l.ppm = 300;
    cases[2].centre = 600; cases[2].l.fs = 48000;
    cases[3].l.drift = 0.5;
    cases[4].reversed = true;
    cases[5].l.fs = 250000; cases[5].l.offset = -20000;
    cases[6].centre = 2400;
    for (size_t i = 0; i < cases.size(); i++) {
        const Case& c = cases[i];
        const double low = c.centre - 100, high = c.centre + 100;
        std::vector<double> hz(60, kOff);
        for (const auto& b : bursts) {
            const auto k = keyed(b, c.reversed ? low : high, c.reversed ? high : low);
            hz.insert(hz.end(), k.begin(), k.end());
            hz.insert(hz.end(), 60, kOff);
        }
        auto t = x40gen::run(x40::Gw, tones(hz, 100, c.l), c.l.fs, c.l.offset);
        const std::string p = allText(t, "Packet");
        const int before = fails;
        check(x40gen::countKind(t, "Packet") == 17, "GW", "packets", x40gen::countKind(t, "Packet"));
        check(allText(t, "Channel marker").find("station 0xDE (SAB Goeteborg, Sweden)") != std::string::npos, "GW", "marker", 0);
        check(p.find("ABEG01") != std::string::npos, "GW", "text", 0);
        check(p.find("MMSI : 813333333") != std::string::npos, "GW", "ship number", 0);
        check(p.find("545800000 | Command=444") != std::string::npos, "GW", "shore number", 0);
        check(p.find("Traffic for : MMSI ") != std::string::npos, "GW", "traffic list", 0);
        check(allText(t, "Position") == report + " ", "GW", "position report", x40gen::countKind(t, "Position"));
        check(x40gen::countKind(t, "ACK") == 1, "GW", "ACK", x40gen::countKind(t, "ACK"));
        if (fails != before) printf("case %d\n", (int)i);
    }
    quiet(x40::Gw, "GW");
    Link l; l.snr = 15;
    auto t = x40gen::run(x40::Gw, tones(keyed(f01Bits(lines(groups(30, 2))), 1500, 1000), 400, l), l.fs, 0);
    check(t.rows.empty(), "GW", "rows from FSK200/500", (int)t.rows.size());
    return result("x40 gw fsk");
}
