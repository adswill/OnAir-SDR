// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The lean build's makeSource(): only the rtl_tcp network input of the main app (source_rtltcp.cpp); no USB drivers.
#include "../../core/src/source/native_common.h"
#include "dect2/net/net_proto.h"

namespace dect2 {
std::unique_ptr<IqSource> makeSource(const DeviceInfo& d) {
    if (d.kind == DeviceInfo::Native && d.board == "rtltcp") return native::makeRtlTcp(d);
    return nullptr;
}
}  // namespace dect2

// The rtl_tcp protocol helpers that the main build takes from the Rust crate onair_net (rust/onair_net/src/rtltcp.rs), written out here in C++ for the lean build.
namespace dect2::netp {
bool rtlGreeting(const unsigned char* h, size_t n, RtlGreeting& g) {
    if (n < 12) return false;
    for (int i = 0; i < 4; i++) if (h[i] < 0x20 || h[i] > 0x7e) return false;
    auto be = [&](int o) { return (uint32_t)h[o] << 24 | (uint32_t)h[o + 1] << 16 | (uint32_t)h[o + 2] << 8 | h[o + 3]; };
    g.tuner = be(4); g.nGains = be(8);
    if (g.tuner > 0xffff || g.nGains > 0xffff) return false;
    g.magic.assign((const char*)h, 4);
    g.other = g.magic != "RTL0" || g.tuner < 1 || g.tuner > 6;
    return true;
}
std::vector<int> rtlTunerGains(int tuner) {
    static const int e4k[] = {-10, 15, 40, 65, 90, 115, 140, 165, 190, 215, 240, 290, 340, 420};
    static const int fc12[] = {-99, -40, 71, 179, 192};
    static const int fc13[] = {-99, -73, -65, -63, -60, -58, -54, 58, 61, 63, 65, 67, 68, 70, 71, 179, 181, 182, 184, 186, 188, 191, 197};
    static const int fc25[] = {0};
    static const int r82[] = {0, 9, 14, 27, 37, 77, 87, 125, 144, 157, 166, 197, 207, 229, 254, 280, 297, 328, 338, 364, 372, 386, 402, 421, 434, 439, 445, 480, 496};
    switch (tuner) {
        case 1: return {std::begin(e4k), std::end(e4k)};
        case 2: return {std::begin(fc12), std::end(fc12)};
        case 3: return {std::begin(fc13), std::end(fc13)};
        case 4: return {std::begin(fc25), std::end(fc25)};
        default: return {std::begin(r82), std::end(r82)};
    }
}
std::string rtlTunerName(int t) {
    static const char* n[] = {"unknown tuner", "E4000", "FC0012", "FC0013", "FC2580", "R820T", "R828D"};
    return n[t >= 1 && t <= 6 ? t : 0];
}
std::string rtlCommand(uint8_t cmd, uint32_t v) {
    const char o[5] = {(char)cmd, (char)(v >> 24), (char)(v >> 16), (char)(v >> 8), (char)v};
    return std::string(o, 5);
}
bool splitHostPort(const std::string& a, std::string& host, int& port) {
    const size_t c = a.rfind(':');
    if (c == std::string::npos || c == 0) return false;
    const int p = atoi(a.c_str() + c + 1);
    if (p <= 0 || p >= 65536) return false;
    host = (c > 2 && a[0] == '[' && a[c - 1] == ']') ? a.substr(1, c - 2) : a.substr(0, c);
    port = p;
    return true;
}
}  // namespace dect2::netp

// The radio setting builders of the main build's radio code (the lean build has no other radios) and the capability hooks of the other network inputs (none here).
namespace dect2 {
RadioSetting ppmSetting(double step) {
    RadioSetting r;
    r.type = RadioSetting::Number; r.key = "ppm"; r.label = "Frequency correction"; r.unit = "ppm"; r.def = "0";
    r.minV = -200; r.maxV = 200; r.step = step > 0 ? step : 0.1;
    return r;
}
RadioSetting boolSetting(const std::string& key, const std::string& label, const std::string& help, bool def, bool restart) {
    RadioSetting r;
    r.type = RadioSetting::Bool; r.key = key; r.label = label; r.help = help; r.def = def ? "1" : "0"; r.restart = restart;
    return r;
}
RadioSetting choiceSetting(const std::string& key, const std::string& label, const std::string& help, std::vector<std::string> values,
                           std::vector<std::string> names, const std::string& def, bool restart) {
    RadioSetting r;
    r.type = RadioSetting::Choice; r.key = key; r.label = label; r.help = help;
    r.values = std::move(values); r.names = std::move(names);
    if (r.names.size() != r.values.size()) r.names = r.values;
    r.def = def; r.restart = restart;
    return r;
}
namespace native {
void spyServerCaps(DeviceInfo&) {}
void sdrppCaps(DeviceInfo&) {}
void tciCaps(DeviceInfo&) {}
void nrspStCaps(DeviceInfo&) {}
void kiwiSdrCaps(DeviceInfo&) {}
void openWebRxCaps(DeviceInfo&) {}
}  // namespace native
}  // namespace dect2
