// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KLW and TDCS application frames.
#include "dect2/railway/railway_proto.h"
#include <algorithm>
#include <cstdio>

namespace dect2::railway {
namespace {

uint32_t little(const uint8_t* p, int n) {
    uint32_t v = 0;
    for (int i = n - 1; i >= 0; i--) v = (v << 8) | p[i];
    return v;
}

std::string bcd(const std::vector<uint8_t>& bytes) {
    static const char alphabet[] = "0123456789?B -][";
    std::string s;
    for (uint8_t b : bytes) {
        s += alphabet[b >> 4];
        s += alphabet[b & 15];
    }
    return s;
}

std::string hex(const std::vector<uint8_t>& bytes) {
    static const char digits[] = "0123456789abcdef";
    std::string s;
    for (uint8_t b : bytes) {
        s += digits[b >> 4];
        s += digits[b & 15];
    }
    return s;
}

bool allDigits(const std::string& s) {
    return !s.empty() && std::all_of(s.begin(), s.end(), [](char c) { return c >= '0' && c <= '9'; });
}

std::string padded(unsigned v, int width) {
    char b[16];
    snprintf(b, sizeof b, "%0*u", width, v);
    return b;
}

const char* actionName(unsigned code) {
    switch (code) {
    case 0x24: return "Vent";
    case 0x25: return "Vent response";
    case 0x30: return "Tail pressure alarm";
    case 0x31: return "Pressure alarm response";
    case 0x5B: return "Tail connection request";
    case 0x83: return "Disconnect";
    case 0x84: return "Disconnect response";
    case 0x91: return "Pressure query";
    case 0x92: return "Pressure response";
    case 0x93: return "Automatic pressure query";
    case 0x94: return "Automatic pressure response";
    case 0xA1: return "Clock calibration";
    case 0xA2: return "Clock calibration response";
    case 0xA3: return "Pressure calibration";
    case 0xA4: return "Pressure calibration response";
    case 0xB0: return "Tail low battery alarm";
    case 0xB1: return "Low battery response";
    case 0xB5: return "Connect";
    case 0xB6: return "Connect response";
    default: return nullptr;
    }
}

bool carriesPressure(unsigned code) {
    return code == 0x30 || code == 0x31 || (code >= 0x91 && code <= 0x94) || code == 0xA3 || code == 0xA4;
}

// YY MM DD hh mm ss in BCD -> ISO time, or empty when it is not a real date and time
std::string clockText(const std::vector<uint8_t>& bytes) {
    const std::string s = bcd(bytes);
    if (!allDigits(s)) return {};
    int v[6];
    for (int i = 0; i < 6; i++) v[i] = (s[size_t(2 * i)] - '0') * 10 + (s[size_t(2 * i + 1)] - '0');
    static const int days[] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
    if (v[1] < 1 || v[1] > 12 || v[2] < 1 || v[2] > days[v[1] - 1] + (v[1] == 2 && v[0] % 4 == 0 ? 1 : 0)) return {};
    if (v[3] > 23 || v[4] > 59 || v[5] > 59) return {};
    char b[32];
    snprintf(b, sizeof b, "20%02d-%02d-%02dT%02d:%02d:%02d", v[0], v[1], v[2], v[3], v[4], v[5]);
    return b;
}

bool parseKlw(const uint8_t* p, size_t n, Message& m) {
    std::vector<uint8_t> loco, tail;
    size_t command = 0, parameter = 0;
    switch (n) {
    case 6:
        loco = {p[0], p[1]};
        command = 2;
        parameter = 4;
        break;
    case 11:
    case 17:
        if (n == 17 && p[5] != 0xA1 && p[5] != 0xA2) return false;
        command = 4;
        parameter = 9;
        if (n == 11 && p[6] == 0xAA && p[7] == 0xAA && p[8] == 0xA0) {
            loco = {p[0], p[1]};
            m.extra = hex({p[2], p[3], p[6], p[7], p[8]});
        } else {
            loco = {p[0], p[1], p[2], p[3]};
            tail = {p[6], p[7], p[8]};
        }
        break;
    case 15:
        loco = {p[7], p[8], p[0], p[1]};
        command = 2;
        parameter = 4;
        tail = {p[6], p[9], p[10]};
        m.extra = hex({p[11], p[12], p[13], p[14]});
        break;
    default:
        return false;
    }
    const std::string text = bcd(loco);
    if (text.size() == 8 && allDigits(text)) {
        m.locoCode = text.substr(0, 3);
        m.locoSerial = text.substr(4);
        const std::string name = locomotiveModel(unsigned(std::stoul(m.locoCode)));
        m.locomotive = (name.empty() ? m.locoCode : name) + "-" + m.locoSerial;
    } else {
        m.locomotive = text;
    }
    m.tailId = bcd(tail);
    m.commandReserved = p[command];
    m.actionCode = p[command + 1];
    if (const char* name = actionName(m.actionCode)) m.action = name;
    else m.action = "Unknown 0x" + hex({uint8_t(m.actionCode)});
    const uint8_t a = p[parameter], b = p[parameter + 1];
    if (!(a == 0xFF && (b == 0xFF || b == 0xA5))) m.parameter = bcd({a, b});
    if (carriesPressure(m.actionCode) && allDigits(m.parameter)) m.pressureKpa = std::stoi(m.parameter);
    if (n == 17) m.clockSync = clockText({p[11], p[12], p[13], p[14], p[15], p[16]});
    return true;
}

bool parseTdcs(const uint8_t* p, Message& m) {
    m.signalType = p[0];
    m.semaphoreType = p[1];
    m.locomotiveRole = p[2] & 3;
    std::string prefix;
    for (int i = 3; i < 7; i++) {
        if (p[i] == 0 || p[i] == ' ') continue;
        if (p[i] < 0x20 || p[i] > 0x7E) return false;
        prefix += char(p[i]);
    }
    m.train = prefix + std::to_string(little(p + 7, 3));
    const unsigned type = little(p + 10, 2);
    m.locoCode = padded(type, 3);
    m.locoSerial = padded(little(p + 12, 2), 4);
    const std::string name = locomotiveModel(type);
    m.locomotive = (name.empty() ? m.locoCode : name) + "-" + m.locoSerial;
    const uint32_t mileage = little(p + 14, 3);
    m.testFrame = mileage == 9999888 || mileage == 8888888;
    if (!m.testFrame && mileage != 9999999 && mileage != 0xFFFFFF) {
        m.kilometerValid = true;
        m.kilometer = double(mileage & 0x3FFFFF) / 1000.0;
        if (mileage & 0x800000) m.kilometer = -m.kilometer;
        m.increasingMileage = (mileage & 0x400000) != 0;
    }
    m.speedKmh = little(p + 17, 3) & 0x3FF;
    m.weightTonnes = little(p + 20, 2);
    m.length = double(little(p + 22, 2)) / 10.0;
    m.carCount = p[24];
    m.station = little(p + 25, 2);
    m.track = p[27];
    m.actualTrack = p[28];
    m.driver = little(p + 29, 3);
    return true;
}

} // namespace

bool parseFrame(const std::vector<uint8_t>& f, Message& out) {
    out = Message();
    if (f.size() < 13 || f[0] != 0x0C || size_t(f[1]) + 2 != f.size() || size_t(f[10]) + 13 != f.size()) return false;
    if (f[3] != 0x3F || f[4] != 0x1F || f[5] != 0x00 || f[7] != 0x1F || f[8] != 0x8C) return false;
    const size_t n = f[10];
    const bool tdcs = f[2] == 0x00 && f[6] == 0x00 && f[9] == 0x30 && n == 32;
    const bool klw = f[2] == 0x41 && f[6] <= 0x01 && f[9] == 0xA5;
    if (!tdcs && !klw) return false;
    if (crc16(f.data(), f.size() - 2) != uint16_t((f[f.size() - 2] << 8) | f.back())) return false;
    Message m;
    m.protocol = tdcs ? Protocol::Tdcs : Protocol::Klw;
    if (!(tdcs ? parseTdcs(f.data() + 11, m) : parseKlw(f.data() + 11, n, m))) return false;
    m.raw = f;
    out = std::move(m);
    return true;
}

} // namespace dect2::railway
