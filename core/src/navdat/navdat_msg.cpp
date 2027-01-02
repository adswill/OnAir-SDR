// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// NAVDAT: packets, the message head, names and text (see navdat_defs.h). Table numbers are those of M.2010-3 Annexes 4, 5 and 7.
#include "dect2/common/bits.h"
#include "dect2/common/text_charset.h"
#include "dect2/navdat/navdat_defs.h"
#include <algorithm>
#include <cmath>

namespace dect2::navdat {

// ---------------------------------------------------------------- packets (5.1, Table 21)
Bits packPacket(const PacketHeader& h, const uint8_t* data, size_t n, int bytes, Assumptions::Crc c) {
    if (bytes < 6 || bytes - 6 > 0xFFFF) return {};
    const size_t room = (size_t)bytes - 4;
    const bool padded = n != room;
    if (padded && n + 2 > room) return {};
    Bits b;
    b.reserve((size_t)bytes * 8);
    for (bool f : {h.toggle, h.first, h.last}) b.push_back(f);
    bits::pushMsb(b, (uint32_t)h.id & 1023, 10);
    b.push_back(padded);
    bits::pushMsb(b, (uint32_t)h.reserved & 3, 2);
    if (padded) bits::pushMsb(b, n, 16);
    for (size_t i = 0; i < n; i++) bits::pushMsb(b, data[i], 8);
    b.resize(((size_t)bytes - 2) * 8, 0);
    bits::pushMsb(b, crc16(b.data(), b.size(), c), 16);
    return b;
}

bool parsePacket(const uint8_t* b, int bytes, Assumptions::Crc c, PacketHeader& h, std::vector<uint8_t>& useful) {
    if (bytes < 6) return false;
    const size_t crcAt = ((size_t)bytes - 2) * 8;
    if (std::none_of(b, b + crcAt, [](uint8_t x) { return x & 1; })) return false;   // passes a CRC that starts from zero
    if (crc16(b, crcAt, c) != bits::getMsb(b, crcAt, 16)) return false;
    size_t at = 16, n = (size_t)bytes - 4;
    const bool padded = b[13] & 1;
    if (padded) {
        const size_t room = n - 2;
        n = (size_t)bits::getMsb(b, at, 16);
        at += 16;
        if (n > room) return false;
    }
    h.toggle = b[0] & 1; h.first = b[1] & 1; h.last = b[2] & 1; h.padded = padded;
    h.id = (int)bits::getMsb(b, 3, 10);
    h.reserved = (int)bits::getMsb(b, 14, 2);
    useful.resize(n);
    bits::bitsToBytesMsb(b + at, n, useful.data());
    return true;
}

bool isFiller(const uint8_t* b, int bytes) { return bytes > 0 && std::all_of(b, b + (size_t)bytes * 8, [](uint8_t x) { return x & 1; }); }

// ---------------------------------------------------------------- message head (Tables 22, 23, 24, 27)
int headBytes(int mode) { return mode == 3 ? 33 : 16; }

// Degrees in one's complement: 0 degrees south or west is all ones. Minutes and seconds have no sign.
static bool putAngle(Bits& b, double v, int limit, int degBits) {
    if (!(std::fabs(v) <= limit)) return false;
    const uint32_t t = (uint32_t)std::lround(std::fabs(v) * 3600), deg = t / 3600;
    bits::pushMsb(b, v < 0 && t ? ~deg : deg, degBits);
    bits::pushMsb(b, t / 60 % 60, 6);
    bits::pushMsb(b, t % 60, 6);
    return true;
}
static double getAngle(const uint8_t* b, size_t& at, int limit, int degBits, bool& valid) {
    const uint32_t ones = (1u << degBits) - 1;
    uint32_t deg = (uint32_t)bits::getMsb(b, at, degBits);
    const uint32_t min = (uint32_t)bits::getMsb(b, at + (size_t)degBits, 6), sec = (uint32_t)bits::getMsb(b, at + (size_t)degBits + 6, 6);
    at += (size_t)degBits + 12;
    const bool neg = deg >> (degBits - 1);
    if (neg) deg = ~deg & ones;
    const uint32_t t = deg * 3600 + min * 60 + sec;
    if (min > 59 || sec > 59 || t > (uint32_t)limit * 3600) valid = false;
    return neg && t ? -(t / 3600.0) : t / 3600.0;
}

std::vector<uint8_t> packHead(const MessageHead& h, Assumptions::Crc c) {
    auto in = [](int v, int lo, int hi) { return v >= lo && v <= hi; };
    if (!in(h.mode, 0, 3) || !in(h.priority, 0, 3) || !in(h.subject, 1, 63) || !in(h.number, 1, 999) || !in(h.count, 1, 15) || !in(h.packets, 1, kPacketsMax)
        || !in(h.type, 0, 2) || h.length < 1 || h.length > (uint32_t)kFileMax) return {};
    Bits b;
    bits::pushMsb(b, (uint32_t)h.mode, 2);
    bits::pushMsb(b, (uint32_t)h.priority, 2);
    bits::pushMsb(b, (uint32_t)h.subject, 6);
    bits::pushMsb(b, (uint32_t)h.number, 10);
    bits::pushMsb(b, (uint32_t)h.count, 4);
    bits::pushMsb(b, h.length, 24);
    bits::pushMsb(b, (uint32_t)h.packets, 14);
    bits::pushMsb(b, (uint32_t)h.type, 2);
    bits::pushMsb(b, 0, 8);
    if (h.mode == 3) {
        const Area& a = h.area;
        if (!in(a.zone, 0, 127) || !in(a.radiusNm, 0, 310)) return {};
        bits::pushMsb(b, (uint32_t)a.zone, 7);
        for (int i = 0; i < 4; i++) {
            const Area::Point p = a.radiusNm && i ? Area::Point{} : a.p[i];
            if (!putAngle(b, p.lat, 90, 8) || !putAngle(b, p.lon, 180, 9)) return {};
        }
        bits::pushMsb(b, (uint32_t)(a.radiusNm + 9) / 10, 5);
    } else if (h.mode) {
        if (h.mmsi.empty() || h.mmsi.size() > 10) return {};
        for (size_t i = 0; i < 10; i++) {
            const char d = i < h.mmsi.size() ? h.mmsi[i] : '0';
            if (d < '0' || d > '9') return {};
            bits::pushMsb(b, (uint32_t)(d - '0'), 4);
        }
    } else bits::pushMsb(b, 0, 40);
    bits::pushMsb(b, crc16(b.data(), b.size(), c), 16);
    std::vector<uint8_t> out(b.size() / 8);
    bits::bitsToBytesMsb(b.data(), out.size(), out.data());
    return out;
}

int parseHead(const uint8_t* p, size_t n, Assumptions::Crc c, MessageHead& out) {
    if (!n) return 0;
    const int len = headBytes(p[0] >> 6);
    if (n < (size_t)len) return 0;
    Bits b((size_t)len * 8);
    bits::bytesToBitsMsb(p, (size_t)len, b.data());
    const size_t crcAt = b.size() - 16;
    if (crc16(b.data(), crcAt, c) != bits::getMsb(b.data(), crcAt, 16)) return 0;
    size_t at = 0;
    auto get = [&](int w) { const uint32_t v = (uint32_t)bits::getMsb(b.data(), at, w); at += (size_t)w; return v; };
    MessageHead h;
    h.mode = (int)get(2); h.priority = (int)get(2); h.subject = (int)get(6); h.number = (int)get(10); h.count = (int)get(4);
    h.length = get(24); h.packets = (int)get(14); h.type = (int)get(2);
    get(8);
    if (!h.length || !h.packets) return 0;           // also the all-zero head, which passes a CRC that starts from zero
    if (h.mode == 3) {
        h.area.zone = (int)get(7);
        for (auto& q : h.area.p) {
            q.lat = getAngle(b.data(), at, 90, 8, h.area.valid);
            q.lon = getAngle(b.data(), at, 180, 9, h.area.valid);
        }
        h.area.radiusNm = (int)get(5) * 10;
    } else if (h.mode) for (int i = 0; i < 10; i++) { const uint32_t d = get(4); h.mmsi += d < 10 ? (char)('0' + d) : '?'; }
    out = std::move(h);
    return len;
}

// ---------------------------------------------------------------- names
const char* subjectName(int s) {   // Table 29
    static const char* const t[64] = {
        "Reserved", "Sub-area warning", "Coastal warning", "Local warning", "Drifting hazards", "Reserved", "Reserved", "No message on hand",
        "GNSS malfunction", "LORAN or Chayka malfunction", "Differential correction information", "ECDIS anomalies", "Search and rescue areas to avoid", "Reserved", "Reserved", "Piracy and armed robbery",
        "Chart of piracy attacks", "Reserved", "Tsunami or sea level warning", "Reserved", "Security information", "Chart of security levels", "Reserved", "Reserved",
        "WHO health advice", "Pandemic warning", "Reserved", "Meteorological warning", "Meteorological synopsis", "Meteorological forecast", "Current and tide", "Wave height and direction",
        "Reserved", "Reserved", "Ice chart", "Iceberg", "Polar road information", "Icebreaker patrol", "Distress relay (MAYDAY RELAY)", "Ship overdue",
        "Search and rescue coordination", "Search and rescue pattern", "Reserved", "Reserved", "Pilot service", "Tug service", "Time and height of the tide", "Port information",
        "Hydrographic and environmental information", "Vessel traffic service", "Maritime messaging service (MMS)", "Reserved", "Pollution information", "Pollution chart", "Reserved", "AIS",
        "LRIT", "Nautical chart corrections", "Nautical chart update", "Fishing regulations", "Fishing maps", "Fishing quota", "Encrypted message", "Receiver software update"};
    return t[s >= 0 && s < 64 ? s : 0];
}
const char* broadcastModeName(int m) {
    static const char* const t[4] = {"General", "One ship", "Group of ships", "Area"};
    return t[m & 3];
}
const char* priorityName(int p) {
    static const char* const t[4] = {"Routine", "Safety", "Urgency", "Distress"};
    return t[p & 3];
}

// ---------------------------------------------------------------- text
// The length of the character at p; 0 when it is none, -1 when the text ends inside it
static int utf8Char(const uint8_t* p, size_t n, uint32_t& cp) {
    const uint8_t c = p[0];
    if (c < 0x80) { cp = c; return 1; }
    if (c < 0xC2 || c > 0xF4) return 0;
    const int len = c < 0xE0 ? 2 : c < 0xF0 ? 3 : 4;
    cp = c & (0x7Fu >> len);
    for (int i = 1; i < len; i++) {
        if ((size_t)i >= n) return -1;
        // the second byte rules out overlong forms, surrogates and what is above U+10FFFF
        const uint8_t lo = i > 1 ? 0x80 : c == 0xE0 ? 0xA0 : c == 0xF0 ? 0x90 : 0x80, hi = i > 1 ? 0xBF : c == 0xED ? 0x9F : c == 0xF4 ? 0x8F : 0xBF;
        if (p[i] < lo || p[i] > hi) return 0;
        cp = cp << 6 | (p[i] & 0x3F);
    }
    return len;
}

bool validUtf8(const uint8_t* p, size_t n, bool cut) {
    size_t i = 0;
    if (cut) while (i < n && i < 3 && (p[i] & 0xC0) == 0x80) i++;
    for (uint32_t cp; i < n;) {
        const int l = utf8Char(p + i, n - i, cp);
        if (l < 0) return cut;
        if (!l) return false;
        i += (size_t)l;
    }
    return true;
}

static bool invisible(uint32_t c) {
    return c < 0x20 || (c >= 0x7F && c < 0xA0) || c == 0xAD || c == 0x61C || c == 0x180E || (c >= 0x200B && c <= 0x200F) || (c >= 0x202A && c <= 0x202E)
        || (c >= 0x2060 && c <= 0x206F) || c == 0xFEFF || (c >= 0xFFF9 && c <= 0xFFFB) || (c >= 0xE0000 && c <= 0xE007F);
}

std::string decodeText(const uint8_t* p, size_t n, Assumptions::Text t) {
    const bool utf8 = t == Assumptions::Text::Utf8 || (t == Assumptions::Text::Auto && validUtf8(p, n));
    std::string s;
    s.reserve(n);
    for (size_t i = 0; i < n;) {
        uint32_t cp = p[i];
        int l = 1;
        if (utf8 && (l = utf8Char(p + i, n - i, cp)) <= 0) { cp = 0xFFFD; l = 1; }   // only when UTF-8 was asked for
        i += (size_t)l;
        if (cp == '\r') { if (i < n && p[i] == '\n') continue; cp = '\n'; }
        else if (cp == 0x2028 || cp == 0x2029) cp = '\n';
        else if (cp == '\t') cp = ' ';
        if (cp == '\n' || !invisible(cp)) text::appendUtf8(s, cp);
    }
    return s;
}

} // namespace dect2::navdat
