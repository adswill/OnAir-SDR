// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Telemetry parsing: see cubesat_telem.h.
#include "dect2/cubesat/cubesat_telem.h"
#include <cmath>
#include <cstdio>

namespace dect2 {
namespace cubesat {
namespace {

// reads big endian bit fields one after another and records them
class Reader {
public:
    Reader(const std::vector<uint8_t>& d, size_t byteOffset, TelResult& out) : d_(d), pos_(byteOffset * 8), out_(out) {}
    void group(const char* g) { group_ = g; }
    uint32_t take(int bits) {
        uint32_t v = 0;
        for (int i = 0; i < bits; i++, pos_++) {
            const uint32_t b = pos_ / 8 < d_.size() ? (d_[pos_ / 8] >> (7 - pos_ % 8)) & 1u : 0u;
            v = (v << 1) | b;
        }
        return v;
    }
    int32_t signed16() { return (int16_t)take(16); }
    void value(const std::string& name, double v, const char* unit = "", int decimals = 0) {
        char buf[64];
        std::snprintf(buf, sizeof buf, "%.*f%s%s", decimals, v, *unit ? " " : "", unit);
        out_.fields.push_back({group_, name, v, true, buf});
    }
    void raw(const std::string& name, int bits, const char* unit = "") { value(name, take(bits), unit); }
    void linear(const std::string& name, int bits, double gain, double offset, const char* unit, int decimals = 1) {
        value(name, gain * take(bits) + offset, unit, decimals);
    }
    void flag(const std::string& name, const char* yes = "yes", const char* no = "no") {
        const bool v = take(1) != 0;
        out_.fields.push_back({group_, name, v ? 1.0 : 0.0, true, v ? yes : no});
    }
    // name 1 .. name n, all of the same form
    void series(const char* name, int n, int bits, const char* unit = "") {
        for (int i = 1; i <= n; i++) raw(name + (" " + std::to_string(i)), bits, unit);
    }

private:
    const std::vector<uint8_t>& d_;
    size_t pos_;
    TelResult& out_;
    std::string group_;
};

// ---------------------------------------------------------------- FUNcube blocks

void rfBlock(Reader& r) {
    r.group("RF");
    r.raw("RX Doppler", 8);
    r.raw("RX RSSI", 8);
    r.linear("RF temperature", 8, -0.857, 193.672, "degC");
    r.linear("RX current", 8, 0.636, 0, "mA");
    r.linear("TX 3.3 V current", 8, 0.636, 0, "mA");
    r.linear("TX 5 V current", 8, 1.272, 0, "mA");
}

void paBlock(Reader& r) {
    r.group("PA");
    for (const char* name : {"Reverse power", "Forward power"}) r.value(name, 0.005 * std::pow((double)r.take(8), 2.0629), "mW", 1);
    r.raw("Board temperature", 8);
    r.linear("Board current", 8, 0.5496, 2.5435, "mA");
}

void antennaBlock(Reader& r) {
    r.group("Antennas");
    r.raw("Antenna temperature 0", 8);
    r.raw("Antenna temperature 1", 8);
    for (int i = 1; i <= 4; i++) r.flag("Antenna " + std::to_string(i) + " deployed");
}

void softwareBlock(Reader& r, bool longForm) {
    r.group("Software");
    r.raw("Sequence number", 24);
    r.raw("DTMF command count", 6);
    r.raw("DTMF last command", 5);
    r.flag("DTMF command success");
    if (!longForm) return;
    for (int i = 1; i <= 7; i++) r.flag("Data valid " + std::to_string(i));
    for (const char* name : {"Eclipse", "Safe mode", "Hardware ABF", "Software ABF", "Deployment wait"}) r.flag(name);
}

void funcube1(Reader& r) {
    r.group("EPS");
    r.series("Solar panel voltage", 3, 16, "mV");
    r.raw("Photo current", 16, "mA");
    r.raw("Battery voltage", 16, "mV");
    r.raw("System current", 16, "mA");
    r.raw("Reboot count", 16);
    r.raw("Software errors", 16);
    r.series("Boost converter temperature", 3, 8, "degC");
    r.raw("Battery temperature", 8, "degC");
    r.raw("Latch-up count 5 V", 8);
    r.raw("Latch-up count 3.3 V", 8);
    r.raw("Reset cause", 8);
    r.raw("MPPT mode", 8);
    r.group("BOB");
    r.series("Sun sensor", 3, 10);
    r.linear("Panel temperature X+", 10, -0.2073, 158.239, "degC");
    r.linear("Panel temperature X-", 10, -0.2083, 159.227, "degC");
    r.linear("Panel temperature Y+", 10, -0.2076, 158.656, "degC");
    r.linear("Panel temperature Y-", 10, -0.2087, 159.045, "degC");
    r.linear("3.3 V bus", 10, 4, 0, "mV", 0);
    r.raw("3.3 V current", 10);
    r.linear("5 V bus", 10, 6, 0, "mV", 0);
    rfBlock(r);
    paBlock(r);
    antennaBlock(r);
    softwareBlock(r, true);
}

void funcube2(Reader& r) {
    r.group("EPS");
    r.flag("Sunlight");
    r.series("Solar current", 12, 10);
    r.raw("Solar temperature", 8, "degC");
    for (int n = 0; n < 3; n++) {
        const std::string b = "Battery " + std::to_string(n);
        r.flag(b + " direction", "charging", "discharging");
        r.raw(b + " current", 8);
        r.raw(b + " voltage", 8);
        r.raw(b + " temperature", 8);
    }
    r.flag("Battery heater", "on", "off");
    r.group("Antennas");
    r.raw("Deployment timeout", 8);
    r.raw("Deployment status", 12);
    r.raw("Antenna temperature", 8);
    rfBlock(r);
    paBlock(r);
    r.group("Platform");
    r.raw("AMAC mode", 3);
    for (const char* name : {"Magnetometer X", "Magnetometer Y", "Magnetometer Z"}) r.raw(name, 12);
    r.flag("FUNtrx enabled");
    r.flag("FUNtrx sampling");
    r.raw("Mode manager mode", 3);
    r.flag("Comms nominal");
    r.raw("Comms state", 2);
    r.take(8);
    r.raw("OBC soft reset count", 8);
    r.raw("EPS hard reset count", 8);
    r.take(20);
    softwareBlock(r, false);
}

void nayif1(Reader& r) {
    r.group("EPS");
    r.series("Solar panel voltage", 3, 14, "mV");
    r.raw("Battery voltage", 14, "mV");
    r.series("Photo current", 3, 10, "mA");
    r.raw("Total photo current", 10, "mA");
    r.raw("System current", 10, "mA");
    r.raw("Reboot count", 8);
    r.series("Boost converter temperature", 3, 8, "degC");
    r.raw("Battery temperature", 8, "degC");
    r.raw("Latch-up count 5 V", 8);
    r.raw("5 V channel current", 8);
    r.raw("Reset cause", 4);
    r.raw("MPPT mode", 4);
    r.group("iMTQ");
    r.raw("Mode (0 idle, 1 self test, 2 detumble)", 2);
    r.raw("Error code", 3);
    r.raw("Configuration set", 1);
    r.raw("MCU temperature", 8, "degC");
    r.group("ASIB");
    r.series("Sun sensor", 6, 10);
    r.linear("3.3 V bus", 10, 4, 0, "mV", 0);
    r.raw("iMTQ uptime", 20, "s");
    r.linear("5 V bus", 10, 6, 0, "mV", 0);
    rfBlock(r);
    paBlock(r);
    antennaBlock(r);
    softwareBlock(r, true);
}

} // namespace

bool parseFuncube(const std::vector<uint8_t>& frame, TelResult& out) {
    if (frame.size() != 256) return false;
    const int id = frame[0] >> 6, type = frame[0] & 0x3F;
    if (type > 23 || (id == 3 && frame[1] != 0x08)) return false;
    // frame type: whole orbit (WO), high resolution (HR) or fitter message (FM)
    static const char* const kNames[24] = {"WO1", "WO2", "WO3", "WO4", "WO5", "WO6", "WO7", "WO8", "WO9", "WO10", "WO11", "WO12",
                                           "HR1", "FM1", "FM2", "FM3", "HR2", "FM4", "FM5", "FM6", "HR3", "FM7", "FM8", "FM9"};
    static const char* const kNayif[12] = {"HR1", "HR2", "HR3", "HR4", "HR5", "FM1", "FM2", "FM3", "FM4", "FM5", "FM6", "FM7"};
    static const char* const kSats[4] = {"FUNcube-1 EM", "FUNcube-2", "FUNcube-1 (AO-73)", "extended"};
    const std::string name = id == 3 && type >= 12 ? kNayif[type - 12] : kNames[type];
    out = TelResult{};
    out.kind = "FUNcube realtime, frame " + name;
    out.satellite = kSats[id];
    out.fields.push_back({"Frame", "Frame type", 1, false, name});
    Reader r(frame, id == 3 ? 2 : 1, out);
    if (id == 3) nayif1(r);
    else if (id == 1) funcube2(r);
    else funcube1(r);
    return true;
}

bool parseGomx1(const std::vector<uint8_t>& csp, TelResult& out) {
    if (csp.size() < 216) return false;
    out = TelResult{};
    out.kind = "GOMX-1 beacon A";
    out.satellite = "GOMX 1";
    Reader r(csp, 4, out);                 // after the CSP header
    const auto words = [&r](const char* name, int n, double scale, const char* unit, int decimals, bool isSigned) {
        for (int i = 1; i <= n; i++) {
            const double v = isSigned ? (double)r.signed16() : (double)r.take(16);
            r.value(n > 1 ? name + (" " + std::to_string(i)) : std::string(name), v / scale, unit, decimals);
        }
    };
    r.group("Beacon");
    r.raw("Time", 32, "s");
    r.raw("Flags", 8);
    r.group("OBC");
    words("Boot count", 1, 1, "", 0, false);
    words("Temperature", 2, 4, "degC", 2, true);
    words("Panel temperature", 6, 4, "degC", 2, true);
    r.group("COM");
    for (const char* name : {"Bytes corrected", "RX packets", "RX errors", "TX packets"}) words(name, 1, 1, "", 0, false);
    words("Temperature", 2, 1, "degC", 0, true);
    words("RSSI", 1, 1, "dBm", 0, true);
    words("RF error", 1, 1, "Hz", 0, true);
    words("Battery", 1, 100, "V", 2, false);
    words("TX current", 1, 1, "mA", 0, false);
    words("Boot count", 1, 1, "", 0, false);
    r.group("EPS");
    words("Boost voltage", 3, 1000, "V", 3, false);
    words("Battery voltage", 1, 1000, "V", 3, false);
    words("Output current", 6, 1, "mA", 0, false);
    words("Input current", 3, 1, "mA", 0, false);
    words("Boost current", 1, 1, "mA", 0, false);
    words("Battery current", 1, 1, "mA", 0, false);
    words("Temperature", 6, 1, "degC", 0, true);
    return true;
}

std::string beaconText(const std::vector<uint8_t>& info) {
    std::string best, run;
    for (size_t i = 0; i <= info.size(); i++) {
        const uint8_t c = i < info.size() ? info[i] : 0;
        if ((c >= 32 && c <= 126) || c == '\t' || c == '\r' || c == '\n') { run += (char)(c < 32 ? ' ' : c); continue; }
        if (run.size() > best.size()) best = run;
        run.clear();
    }
    if (best.size() < 12) return "";
    size_t plain = 0;
    for (char c : best) plain += (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == ' ';
    return plain * 10 >= best.size() * 6 ? best : "";
}

bool parseTelemetry(int framing, const std::vector<uint8_t>& data, const std::vector<uint8_t>& payload, TelResult& out, int norad) {
    out = TelResult{};
    if (framing == kFramingAo40 && parseFuncube(data, out)) return true;
    const std::vector<uint8_t>& body = payload.empty() ? data : payload;
    if (norad == 39430 && parseGomx1(body, out)) return true;
    const std::string text = beaconText(body);
    if (text.empty()) return false;
    out.kind = "text beacon";
    out.fields.push_back({"", "Text", 0, false, text});
    return true;
}

} // namespace cubesat
} // namespace dect2
