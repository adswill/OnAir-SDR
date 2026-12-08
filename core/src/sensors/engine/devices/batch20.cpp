// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Garage and car remotes, TV remotes and the Philips outdoor sensor. Bit 0 is the first bit of a row.
#include "../decoders.h"
#include "dect2/sensors/subghz_check.h"
#include <chrono>
#include <initializer_list>
#include <cstdio>

namespace dect2::subghz {
namespace {

using Bytes = std::vector<uint8_t>;
using Clock = std::chrono::steady_clock;

std::string fmt(const char* f, unsigned v) {
    char buf[16];
    snprintf(buf, sizeof buf, f, v);
    return buf;
}

Record rec(const char* model) {
    Record r;
    r.add("model", model);
    return r;
}

int one(const RecordSink& sink, const Record& r) {
    sink(r);
    return 1;
}

bool allOnes(const Row& r, unsigned from, unsigned to) {
    for (unsigned i = from; i < to; i++) if (!r.bit(i)) return false;
    return true;
}

// ---------------------------------------------------------------- garage remotes

int megacode(BitRows& rows, const RecordSink& sink) {
    for (unsigned k = 0; k < rows.size(); k++) {
        const Row& row = rows[k];
        if (row.size() < 144 || row.size() > 148) continue;
        uint32_t value = 0, seen = 0;
        unsigned pulses = 0;
        for (unsigned i = 0; i < row.size(); i++) {
            if (!row.bit(i)) continue;
            const unsigned cell = (i + 4) / 6;
            pulses++;
            if (cell >= 24 || (seen >> cell & 1)) return kRejectContent;
            seen |= 1u << cell;
            if ((i + 4) % 6 >= 3) value |= 1u << (23 - cell);
        }
        if (pulses != 24 || !(value >> 23)) return kRejectContent;
        Record r = rec("Megacode-Remote");
        r.add("id", (value >> 3) & 0xffff).add("raw", fmt("%06X", value)).add("facility", (value >> 19) & 15).add("button", value & 7);
        return one(sink, r);
    }
    return kRejectLength;
}

int dickert(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() != 37) return kRejectLength;
    static const char symbol[4] = {'-', '0', '?', '+'};
    std::string dip, factory;
    uint32_t id = 0;
    bool any = false;
    for (unsigned i = 0; i < 18; i++) {
        const unsigned v = (unsigned)(rows[0].bit(1 + 2 * i) << 1 | rows[0].bit(2 + 2 * i));
        any = any || v;
        if (i < 10) {
            dip += symbol[v];
            id = id << 2 | v;
        } else {
            factory += symbol[v];
        }
    }
    if (!any) return kRejectContent;
    Record r = rec("Dickert-MAHS433");
    r.add("id", id).add("dipswitch", dip).add("facswitch", factory);
    return one(sink, r);
}

// halves are paired when the second follows the first within 800 ms
template <class Half> struct Pairing {
    Half half[2];
    bool have[2] = {false, false};
    Clock::time_point when[2];
    bool add(int which, const Half& h) {
        const auto now = Clock::now();
        half[which] = h;
        have[which] = true;
        when[which] = now;
        const int other = 1 - which;
        if (!have[other] || now - when[other] > std::chrono::milliseconds(800)) return false;
        have[0] = have[1] = false;
        return true;
    }
};

struct SecOne { uint8_t digit[20]; };

bool secOneHalf(const Row& row, unsigned at, int& which, SecOne& out) {
    int d[21];
    for (unsigned i = 0; i < 21; i++) {
        const unsigned v = row.byteAt(at + 4 * i) >> 4;
        if (v == 1) d[i] = 0;
        else if (v == 3) d[i] = 1;
        else if (v == 7) d[i] = 2;
        else return false;
    }
    if (d[0] == 1) return false;
    which = d[0] / 2;
    for (int i = 0; i < 20; i++) out.digit[i] = (uint8_t)d[i + 1];
    return true;
}

int secOneEmit(const SecOne& first, const SecOne& second, const RecordSink& sink) {
    uint64_t rolling = 0, fixed = 0;
    for (const SecOne* h : {&first, &second}) {
        int acc = 0;
        for (int i = 0; i < 20; i += 2) {
            const int r = h->digit[i], s = h->digit[i + 1];
            acc += r;
            const int f = ((s - acc) % 3 + 3) % 3;
            acc += f;
            rolling = rolling * 3 + (unsigned)r;
            fixed = fixed * 3 + (unsigned)f;
        }
    }
    const int switchId = (int)(fixed % 3), id0 = (int)(fixed / 3 % 3), id1 = (int)(fixed / 9 % 3);
    const bool keypad = id1 == 0;
    const unsigned padId = keypad ? (unsigned)(fixed / 27 % 2187) : 0;
    const unsigned remoteId = keypad ? 0 : (unsigned)(fixed / 27);
    const unsigned pin = keypad ? (unsigned)(fixed / 59049 % 19683) : 0;
    std::string pinText;
    if (pin) {
        if (pin <= 9999) pinText = fmt("%04u", pin);
        else if (pin <= 11029) pinText = "enter";
        const unsigned suffix = (unsigned)(fixed / 1162261467ull % 3);
        if (suffix == 1) pinText += "#";
        else if (suffix == 2) pinText += "*";
    }
    Record r = rec("Secplus-v1");
    r.add("id", keypad ? padId : remoteId).add("id0", id0).add("id1", id1).add("switch_id", switchId)
        .addIf(padId != 0, "pad_id", padId).addIf(pin != 0, "pin", pinText).addIf(remoteId != 0, "remote_id", remoteId)
        .addIf(remoteId != 0, "button_id", switchId == 1 ? "left" : switchId == 0 ? "middle" : "right")
        .add("fixed", std::to_string(fixed)).add("rolling", std::to_string(reverse32((uint32_t)rolling)));
    return one(sink, r);
}

int secplusOne(BitRows& rows, const RecordSink& sink) {
    thread_local Pairing<SecOne> pairing;
    int n = 0, why = kRejectLength;
    for (unsigned k = 0; k < rows.size(); k++) {
        if (rows[k].size() < 81) continue;
        // give a first symbol back the zeros it lost in front of the first pulse
        Row row;
        if (rows[k].bit(0) && rows[k].bit(1) && rows[k].bit(2)) row.pushBits(0, 1);
        else if (rows[k].bit(0) && !rows[k].bit(1)) row.pushBits(0, 3);
        for (unsigned i = 0; i < rows[k].size(); i++) row.push(rows[k].bit(i));

        static const uint8_t lowStart = 0x02, highStart = 0x07;
        unsigned from = 0;
        while (from + 84 <= row.size()) {
            const unsigned lead = row.byteAt(0) >> 4;
            unsigned at = 0;
            if (from || (lead != 1 && lead != 7)) {
                const unsigned a = row.find(&lowStart, 8, from), b = row.find(&highStart, 8, from);
                const unsigned atA = a < row.size() ? a + 3 : row.size();
                const unsigned atB = b < row.size() ? b + 4 : row.size();
                at = atA < atB ? atA : atB;
            }
            if (at + 84 > row.size()) break;
            int which = 0;
            SecOne half;
            if (!secOneHalf(row, at, which, half)) {
                why = kRejectContent;
                from = at + 4;
                continue;
            }
            if (pairing.add(which, half)) n += secOneEmit(pairing.half[0], pairing.half[1], sink);
            from = at + 88;
        }
    }
    return n ? n : why;
}

struct SecTwo { uint32_t fixed; uint8_t digit[9]; };

bool secTwoHalf(const Row& bits, int& which, SecTwo& out) {
    if (bits.size() < 42 || bits.bit(0) || bits.bit(2) || bits.bit(3)) return false;
    which = bits.bit(1);
    const unsigned codes = bits.byteAt(4);
    const unsigned order = codes >> 4, inversion = codes & 15;
    unsigned w[3] = {0, 0, 0};
    for (unsigned i = 0; i < 30; i++) w[i % 3] = w[i % 3] << 1 | (unsigned)bits.bit(12 + i);
    unsigned flip;   // bit 0 = A, bit 1 = B, bit 2 = C
    switch (inversion) {
    case 0x0: flip = 3; break;
    case 0x1: flip = 2; break;
    case 0x2: flip = 4; break;
    case 0x4: flip = 7; break;
    case 0x5: case 0xa: flip = 5; break;
    case 0x6: flip = 6; break;
    case 0x8: flip = 1; break;
    case 0x9: flip = 0; break;
    default: return false;
    }
    for (int i = 0; i < 3; i++) if (flip >> i & 1) w[i] ^= 0x3ff;
    int p0, p1, p2;
    switch (order) {
    case 0x0: p0 = 0; p1 = 2; p2 = 1; break;
    case 0x1: p0 = 1; p1 = 2; p2 = 0; break;
    case 0x2: case 0xa: p0 = 0; p1 = 1; p2 = 2; break;
    case 0x4: case 0x8: p0 = 2; p1 = 0; p2 = 1; break;
    case 0x5: p0 = 1; p1 = 0; p2 = 2; break;
    case 0x6: case 0x9: p0 = 2; p1 = 1; p2 = 0; break;
    default: return false;
    }
    out.fixed = w[p0] << 10 | w[p1];
    for (int i = 0; i < 4; i++) out.digit[i] = (uint8_t)(codes >> (6 - 2 * i) & 3);
    for (int i = 0; i < 5; i++) out.digit[4 + i] = (uint8_t)(w[p2] >> (8 - 2 * i) & 3);
    for (const uint8_t d : out.digit) if (d == 3) return false;
    return true;
}

int secTwoEmit(const SecTwo& f, const SecTwo& s, const RecordSink& sink) {
    uint64_t v = s.digit[8];
    v = v * 3 + f.digit[8];
    for (int i = 4; i < 8; i++) v = v * 3 + s.digit[i];
    for (int i = 4; i < 8; i++) v = v * 3 + f.digit[i];
    for (int i = 0; i < 4; i++) v = v * 3 + s.digit[i];
    for (int i = 0; i < 4; i++) v = v * 3 + f.digit[i];
    if (v >= (1u << 28)) return 0;
    const uint32_t rolling = reverse32((uint32_t)v) >> 4;
    const uint64_t fixed = (uint64_t)f.fixed << 20 | s.fixed;
    const uint32_t remoteId = (uint32_t)fixed;
    Record r = rec("Secplus-v2");
    r.add("id", remoteId).add("button_id", (unsigned)(fixed >> 32)).add("remote_id", remoteId)
        .add("fixed", std::to_string(fixed)).add("rolling", std::to_string(rolling));
    return one(sink, r);
}

int secplusTwo(BitRows& rows, const RecordSink& sink) {
    thread_local Pairing<SecTwo> pairing;
    static const uint8_t sync[4] = {0xaa, 0xaa, 0x95, 0x60};
    int n = 0, why = kRejectLength;
    for (unsigned k = 0; k < rows.size(); k++) {
        if (rows[k].size() < 110) continue;
        const unsigned pos = rows[k].find(sync, 28);
        if (pos >= rows[k].size()) { why = kRejectNotMine; continue; }
        Row bits;
        rows[k].manchesterDecode(pos + 26, bits, 80);
        int which = 0;
        SecTwo half;
        if (!secTwoHalf(bits, which, half)) { why = kRejectContent; continue; }
        if (pairing.add(which, half)) n += secTwoEmit(pairing.half[0], pairing.half[1], sink);
    }
    return n ? n : why;
}

// ---------------------------------------------------------------- KeeLoq

struct KeeLoq { uint32_t hop = 0, serial = 0; int button = 0, low = 0; };

KeeLoq keeloq(const Row& r) {
    KeeLoq k;
    for (unsigned i = 0; i < 32; i++) k.hop |= (uint32_t)r.bit(i) << i;
    for (unsigned i = 0; i < 28; i++) k.serial |= (uint32_t)r.bit(32 + i) << i;
    k.button = r.bit(60) << 3 | r.bit(63) << 2 | r.bit(62) << 1 | r.bit(61);
    k.low = r.bit(64);
    return k;
}

// the two check bits over bits 0..64, bit 64 optionally inverted
bool keeloqCrcOk(const Row& r, bool flipLast) {
    int c0 = 0, c1 = 0;
    for (unsigned i = 0; i < 65; i++) {
        const int d = r.bit(i) ^ (i == 64 && flipLast ? 1 : 0);
        const int n1 = c0 ^ d, n0 = c0 ^ d ^ c1;
        c0 = n0;
        c1 = n1;
    }
    return r.bit(65) == c0 && r.bit(66) == c1;
}

int hcs200(BitRows& rows, const RecordSink& sink) {
    if (rows.size() < 2 || rows[0].size() != 12 || !allOnes(rows[0], 0, 12) || rows[1].size() != 66) return kRejectLength;
    const Row& r1 = rows[1];
    if (allOnes(r1, 8, 64)) return kRejectContent;
    const KeeLoq k = keeloq(r1);
    Record r = rec("Microchip-HCS200");
    r.add("id", fmt("%07X", k.serial)).add("battery_ok", k.low ? 0 : 1).add("button", k.button).add("learn", k.button == 15 ? 1 : 0)
        .add("repeat", r1.bit(65)).add("encrypted", fmt("%08X", k.hop));
    return one(sink, r);
}

int hcs361(BitRows& rows, const RecordSink& sink, bool piwm) {
    if (rows.size() < 2 || rows[1].size() != 67) return kRejectLength;
    const Row& head = rows[0];
    const unsigned h = head.size();
    if (h == 6 || h == 7) {
        if (!allOnes(head, 0, h)) return kRejectNotMine;
    } else if (h == 12) {
        for (unsigned i = 0; i < 12; i++) if (head.bit(i) != (piwm ? (int)(~i & 1) : 1)) return kRejectNotMine;
    } else {
        return kRejectLength;
    }
    const Row& r1 = rows[1];
    if (allOnes(r1, 0, 64)) return kRejectContent;
    if (!keeloqCrcOk(r1, false) && !keeloqCrcOk(r1, true)) return kRejectIntegrity;
    const KeeLoq k = keeloq(r1);
    if (!k.serial) return kRejectContent;
    Record r = rec("Microchip-HCS361");
    r.add("id", fmt("%08X", k.serial)).add("battery_ok", k.low).add("button", k.button).add("encrypted", fmt("%08X", k.hop)).add("mic", "CRC");
    return one(sink, r);
}

int hcs361Pwm(BitRows& rows, const RecordSink& sink) { return hcs361(rows, sink, false); }
int hcs361Piwm(BitRows& rows, const RecordSink& sink) { return hcs361(rows, sink, true); }

int hcs362Frame(const Row& d, const RecordSink& sink) {
    if (allOnes(d, 8, 64)) return kRejectContent;
    if (!keeloqCrcOk(d, false)) return kRejectIntegrity;
    const KeeLoq k = keeloq(d);
    Record r = rec("Microchip-HCS362");
    r.add("id", fmt("%07X", k.serial)).add("battery_ok", k.low ? 0 : 1).add("button", k.button)
        .add("repeat", d.bit(67) + 2 * d.bit(68)).add("encrypted", fmt("%08X", k.hop)).add("mic", "CRC");
    return one(sink, r);
}

int hcs362Pwm(BitRows& rows, const RecordSink& sink) {
    if (rows.size() < 2 || rows[0].size() != 12 || !allOnes(rows[0], 0, 12) || rows[1].size() != 69) return kRejectLength;
    return hcs362Frame(rows[1], sink);
}

int hcs362Mc(BitRows& rows, const RecordSink& sink) {
    if (rows.size() < 2 || rows[0].size() < 16 || rows[0].size() > 32 || rows[1].size() < 142 || rows[1].size() > 148) return kRejectLength;
    for (unsigned i = 0; i < 24 && i < rows[0].size(); i++) if (rows[0].bit(i) != (int)(~i & 1)) return kRejectNotMine;
    const Row& raw = rows[1];
    if (!raw.bit(0) || raw.bit(1)) return kRejectNotMine;
    Row bits;
    raw.manchesterDecode(2, bits);
    bits.invert();   // here the pair 10 is a one
    if (bits.size() < 70) return kRejectLength;
    return hcs362Frame(bits, sink);
}

// ---------------------------------------------------------------- TV remotes

const char* dishName(unsigned button) {
    static const char* const names[64] = {nullptr, nullptr, "Swap", nullptr, "Position", "PIP", "DVR", nullptr, "Skip Forward",
        "Skip Backward", nullptr, "Dish Button", nullptr, "Forward", "Backward", "TV Power", "Reset", nullptr, nullptr, nullptr, nullptr,
        nullptr, "SAT", "Mute/Volume Up/Volume Down", nullptr, "#/Search", "*/Format", nullptr, nullptr, nullptr, "Stop", "Pause",
        "Record", "Channel Down", nullptr, "Left", "Recall", "Channel Up", nullptr, "Right", "TV/Video", "View/Live TV", nullptr,
        "Guide", nullptr, "Cancel", "Digit 0", "Select", "Page Up", "Digit 9", "Digit 8", "Digit 7", "Menu", "Digit 6", "Digit 5",
        "Digit 4", "Page Down", "Digit 3", "Digit 2", "Digit 1", "Play", "Dish Power", nullptr, "Info"};
    return names[button & 63] ? names[button & 63] : "Undefined";
}

int dish(BitRows& rows, const RecordSink& sink) {
    for (unsigned i = 0; i < rows.size(); i++) {
        if (rows[i].size() != 16 || rows.countEqual(i) < 3) continue;
        const Bytes b = rows[i].extract(0, 16);
        if ((b[0] & 0x03) != 0x02 || (b[1] & 0xe8) != 0xa8) return kRejectNotMine;
        Record r = rec("Dish-RC63");
        r.add("button", dishName(b[0] >> 2));
        return one(sink, r);
    }
    return kRejectLength;
}

std::string direcTvName(unsigned code) {
    if (code >= 0x01 && code <= 0x09) return std::to_string(code);
    if (code >= 0x60 && code <= 0x69) return std::to_string(code - 0x60) + " REPEAT";
    static const struct { unsigned code; const char* name; } names[] = {
        {0x0d, "CH UP"}, {0x0e, "CH DOWN"}, {0x0f, "CH PREV"}, {0x10, "PWR"}, {0x11, "0"}, {0x12, "DASH"}, {0x13, "ENTER"},
        {0x14, "DASH REPEAT"}, {0x15, "ENTER REPEAT"}, {0x20, "MENU"}, {0x21, "UP"}, {0x22, "DOWN"}, {0x23, "LEFT"}, {0x24, "RIGHT"},
        {0x25, "SELECT"}, {0x26, "EXIT"}, {0x27, "BACK"}, {0x28, "GUIDE"}, {0x29, "ACTIVE"}, {0x2a, "LIST"}, {0x2b, "LIST REPEAT"},
        {0x2c, "INFO REPEAT"}, {0x2d, "GUIDE REPEAT"}, {0x2e, "INFO"}, {0x30, "VCR PLAY"}, {0x31, "VCR STOP"}, {0x32, "VCR PAUSE"},
        {0x33, "VCR RWD"}, {0x34, "VCR FFD"}, {0x35, "VCR REC"}, {0x36, "VCR BACK"}, {0x37, "VCR SKIP"}, {0x38, "VCR SKIP REPEAT"},
        {0x3a, "VCR PLAY REPEAT"}, {0x3b, "VCR PAUSE REPEAT"}, {0x3c, "VCR RWD REPEAT"}, {0x3d, "VCR FFD REPEAT"},
        {0x3e, "VCR REC REPEAT"}, {0x3f, "VCR BACK REPEAT"}, {0x41, "RED"}, {0x42, "YELLOW"}, {0x43, "GREEN"}, {0x44, "BLUE"},
        {0x45, "MENU REPEAT"}, {0x46, "ACTIVE REPEAT"}, {0x4a, "RED REPEAT"}, {0x4b, "YELLOW REPEAT"}, {0x4c, "GREEN REPEAT"},
        {0x4d, "BLUE REPEAT"}, {0x51, "TV: VCR ALERT"}, {0x59, "VOLUME ALERT"}, {0x5a, "AV1/AV2/TV: IR ALERT 1"}, {0x5b, "DTV: IR ALERT"},
        {0x5c, "AV1/AV2/TV: IR ALERT 2"}, {0x5d, "TV: DTV ALERT"}, {0x5e, "AV1: DTV ALERT"}, {0x5f, "AV2: DTV ALERT"}, {0x73, "FORMAT"},
        {0x75, "FORMAT REPEAT"}, {0x80, "DTV: DTV&TV POWER ON"}, {0x81, "DTV: DTV&TV POWER OFF"}, {0xd6, "SELECT RELEASE"}};
    for (const auto& n : names) if (n.code == code) return n.name;
    return "unknown";
}

int direcTv(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows[0].size() < 44 || rows[0].size() > 99) return kRejectLength;
    const Row& row = rows[0];
    Row bits;
    unsigned run = 1, sync = 0;
    bool skip = false;
    for (unsigned i = 1; i < row.size(); i++) {
        if (row.bit(i) == row.bit(i - 1)) { run++; continue; }
        if (run >= 3) {
            bits.clear();
            sync = run;
            skip = true;
        } else if (skip) {
            skip = false;
        } else {
            bits.push(run == 2);
        }
        run = 1;
    }
    if (run >= 3 && bits.size()) bits.truncate(bits.size() - 1);
    if (bits.size() != 40) return kRejectLength;
    const Bytes b = bits.extract(0, 40);
    if (b[0] != 0x10) return kRejectNotMine;
    if ((sumNibbles(b.data(), 4) + (b[4] >> 4)) % 16 != (b[4] & 15u)) return kRejectIntegrity;
    const uint32_t id = (uint32_t)b[1] << 12 | b[2] << 4 | b[3] >> 4;
    const unsigned button = (b[3] & 15) << 4 | b[4] >> 4;
    if (id > 999999) return kRejectContent;
    Record r = rec("DirecTV-RC66RX");
    r.add("id", fmt("%06u", id)).add("button_id", fmt("0x%02X", button)).add("button_name", direcTvName(button))
        .add("event", sync > 5 ? "INITIAL" : "REPEAT").add("mic", "CHECKSUM");
    return one(sink, r);
}

// ---------------------------------------------------------------- Philips

int philips(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() != 112) return kRejectLength;
    Row row = rows[0];
    row.invert();
    if (row.byteAt(0) >> 4) return kRejectNotMine;
    uint8_t b[4];
    for (unsigned i = 0; i < 4; i++) {
        const uint8_t x = row.byteAt(8 + 8 * i), y = row.byteAt(44 + 8 * i), z = row.byteAt(80 + 8 * i);
        b[i] = (uint8_t)((x & y) | (x & z) | (y & z));
    }
    if (!(b[0] | b[1] | b[2] | b[3]) || crc4(b, 4, 0x9, 0x1)) return kRejectIntegrity;
    const unsigned c = b[0] & 15;
    Record r = rec("Philips-Temperature");
    r.add("channel", c == 0 ? 2 : c == 2 ? 1 : c == 4 ? 3 : 0).add("battery_ok", b[3] & 0x40 ? 0 : 1)
        .add("temperature_C", ((b[1] << 2 | b[2] >> 6) - 500) / 10.0);
    return one(sink, r);
}

}  // namespace

std::vector<DecoderEntry> batch20() {
    return {{94, philips}, {101, dish}, {128, direcTv}, {131, hcs200}, {164, secplusTwo}, {178, secplusOne}, {199, megacode},
            {218, hcs200}, {306, hcs361Pwm}, {307, hcs361Pwm}, {308, hcs361Pwm}, {309, hcs361Pwm}, {310, hcs361Piwm},
            {311, hcs361Piwm}, {329, hcs362Pwm}, {330, hcs362Mc}, {344, dickert}};
}

}  // namespace dect2::subghz
