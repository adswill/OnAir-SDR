// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// FUNcube Dongle Pro+ and Pro: the USB HID control protocol, without any I/O of its own (tests/source/test_funcube.cpp).
// IQ arrives as a stereo sound card (I left, Q right): 192 kHz (Pro+), 96 kHz (Pro). Control is 64-byte HID reports; a reply echoes the
// command in byte 0 and holds 1 in byte 1 on success. Facts read in qthid's fcdhidcmd.h and csete/fcdctl (GPL-3.0) and
// pothosware/SoapyFCDPP (BSL-1.0), credited in THIRD_PARTY.md; the code is OnAir's own. Never tried on a real device.
// Only the application commands in allowed() can be sent: never the boot loader's (8, 24-28) or the reset into it (255).
#pragma once
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <string>
#include <vector>

namespace dect2 {
namespace funcube {

constexpr uint16_t kVid = 0x04D8, kPidProPlus = 0xFB31, kPidPro = 0xFB56;
constexpr int kReportBytes = 64;                 // one report
constexpr int kWireBytes = kReportBytes + 1;     // with the leading report id 0

enum class Model { Pro, ProPlus };
inline bool modelOf(unsigned vid, unsigned pid, Model& m) {
    if (vid != kVid || (pid != kPidProPlus && pid != kPidPro)) return false;
    m = pid == kPidProPlus ? Model::ProPlus : Model::Pro;
    return true;
}
inline double sampleRateHz(Model m) { return m == Model::ProPlus ? 192000.0 : 96000.0; }

enum Cmd : uint8_t {
    kQuery = 1,
    kSetFreqHz = 101, kGetFreqHz = 102,
    kSetLna = 110, kSetRfFilter = 113, kSetMixer = 114,
    kSetIfGain1 = 117,   // Pro+: the IF gain in dB. Pro (E4000): the first of six stages
    kSetIfGain2 = 120, kSetIfGain3 = 121, kSetIfFilter = 122, kSetIfGain4 = 123, kSetIfGain5 = 124, kSetIfGain6 = 125,
    kSetBiasTee = 126,
};
constexpr uint8_t kGetOffset = 40;   // the get of a setting (110..126) is its set + 40

inline bool allowed(uint8_t c) {
    if (c == kQuery || c == kSetFreqHz || c == kGetFreqHz) return true;
    const uint8_t s = c >= kSetLna + kGetOffset ? (uint8_t)(c - kGetOffset) : c;
    switch (s) {
    case kSetLna: case kSetRfFilter: case kSetMixer: case kSetIfGain1: case kSetIfGain2: case kSetIfGain3:
    case kSetIfFilter: case kSetIfGain4: case kSetIfGain5: case kSetIfGain6: case kSetBiasTee: return true;
    default: return false;
    }
}

// out[kWireBytes] = report id 0, the command, its data, zeros. False (out untouched) for a command that is not allowed or too much data.
inline bool buildReport(uint8_t cmd, const uint8_t* data, size_t n, uint8_t* out) {
    if (!allowed(cmd) || n > (size_t)(kReportBytes - 1)) return false;
    std::memset(out, 0, kWireBytes);
    out[1] = cmd;
    if (n) std::memcpy(out + 2, data, n);
    return true;
}

// reply: a report without the report id. True when it answers cmd with success and holds at least `need` bytes after the status.
inline bool replyOk(uint8_t cmd, const uint8_t* reply, int n, size_t need = 0) {
    return reply && n >= 0 && (size_t)n >= 2 + need && reply[0] == cmd && reply[1] == 1;
}

// Sends one report (kWireBytes) and puts the reply that echoes its command into reply[kReportBytes]; returns the bytes there, < 0 on failure.
using Exchange = std::function<int(const uint8_t* report, uint8_t* reply)>;

// The one way a command reaches a dongle. reply (kReportBytes, may be null) is filled on success.
inline bool transact(const Exchange& io, uint8_t cmd, const uint8_t* data, size_t n, size_t need = 0, uint8_t* reply = nullptr) {
    uint8_t out[kWireBytes], in[kReportBytes] = {0};
    if (!io || !buildReport(cmd, data, n, out)) return false;
    const int got = io(out, in);
    if (!replyOk(cmd, in, std::min(got, kReportBytes), need)) return false;
    if (reply) std::memcpy(reply, in, kReportBytes);
    return true;
}

// ---- frequency
inline void put32(double hz, uint8_t* b) {
    const uint32_t v = !(hz > 0) ? 0u : hz >= 4294967295.0 ? 4294967295u : (uint32_t)std::llround(hz);
    for (int i = 0; i < 4; i++) b[i] = (uint8_t)(v >> (8 * i));
}
inline uint32_t get32(const uint8_t* b) { return (uint32_t)b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16 | (uint32_t)b[3] << 24; }

// The specified ranges, for a warning only: the dongle is asked for any frequency.
constexpr double kPlusMinHz = 150e3, kPlusGapLoHz = 240e6, kPlusGapHiHz = 420e6, kPlusMaxHz = 1900e6;
constexpr double kProMinHz = 64e6, kProMaxHz = 1700e6;
inline bool inRange(Model m, double hz) {
    if (m == Model::Pro) return hz >= kProMinHz && hz <= kProMaxHz;
    return (hz >= kPlusMinHz && hz <= kPlusGapLoHz) || (hz >= kPlusGapHiHz && hz <= kPlusMaxHz);
}

// ---- the query string ("FCDAPP 20.03 Brd 1.0 No blk"; "FCDBL ..." = the boot loader is running)
inline std::string queryText(const uint8_t* reply) {
    std::string s;
    for (int i = 2; i < kReportBytes && reply[i] >= 32 && reply[i] < 127; i++) s.push_back((char)reply[i]);
    return s;
}
inline bool isApplication(const std::string& q) { return q.rfind("FCDAPP", 0) == 0; }
// The Pro+ has a bias tee; of the Pro only boards after 1.0 ("Brd 1.1").
inline bool hasBiasTee(Model m, const std::string& q) {
    if (m == Model::ProPlus) return true;
    const size_t p = q.find("Brd ");
    return p != std::string::npos && q.compare(p + 4, 3, "1.0") != 0;
}

// ---- gain
// Pro+: LNA and mixer on/off, IF gain 0..59 dB. Pro: LNA in dB from a table, mixer 4 or 12 dB, IF gain 3..56 dB in six E4000 stages.
inline double ifGainMinDb(Model m) { return m == Model::ProPlus ? 0 : 3; }
inline double ifGainMaxDb(Model m) { return m == Model::ProPlus ? 59 : 56; }

inline uint8_t proLnaCode(double db) {
    static const struct { double db; uint8_t code; } t[] = {{-5, 0}, {-2.5, 1}, {0, 4}, {2.5, 5}, {5, 6}, {7.5, 7}, {10, 8}, {12.5, 9},
                                                            {15, 10}, {17.5, 11}, {20, 12}, {25, 13}, {30, 14}};
    uint8_t best = t[0].code;
    double d = 1e9;
    for (const auto& e : t)
        if (std::fabs(e.db - db) < d) { d = std::fabs(e.db - db); best = e.code; }
    return best;
}

struct Write { uint8_t cmd, value; };

// The commands that set the gains. proLnaDb counts for the Pro only, where "LNA" is a value and not a switch.
inline std::vector<Write> gainWrites(Model m, double ifDb, bool lna, double proLnaDb, bool mixer) {
    const int g = (int)std::lround(std::min(ifGainMaxDb(m), std::max(ifGainMinDb(m), std::isfinite(ifDb) ? ifDb : 0.0)));
    if (m == Model::ProPlus) return {{kSetLna, (uint8_t)lna}, {kSetMixer, (uint8_t)mixer}, {kSetIfGain1, (uint8_t)g}};
    // E4000 stages: 1 is -3 or +6 dB, 2 and 3 are 0..9 in 3 dB steps, 4 is 0..2 in 1 dB steps, 5 and 6 are 3..15 in 3 dB steps.
    // The later stages are raised first and the first stage last, so the early ones are driven as little as possible.
    int steps = (g - 3) / 3;
    int fine = (g - 3) % 3;
    if (steps > 17) { steps = 17; fine = 2; }
    auto take = [&steps](int most) { const int v = std::min(steps, most); steps -= v; return v; };
    const int s6 = take(4), s5 = take(4);
    int s3 = take(3);
    const int s1 = steps >= 3 ? 1 : 0;
    steps -= 3 * s1;
    const int s2 = take(3);
    return {{kSetLna, proLnaCode(proLnaDb)}, {kSetMixer, (uint8_t)mixer},
            {kSetIfGain1, (uint8_t)s1}, {kSetIfGain2, (uint8_t)s2}, {kSetIfGain3, (uint8_t)s3},
            {kSetIfGain4, (uint8_t)fine}, {kSetIfGain5, (uint8_t)s5}, {kSetIfGain6, (uint8_t)s6}};
}

// ---- the sound card that belongs to a dongle
// names: the capture devices. The dongle's own are named "FUNcube Dongle V2.0" (Pro+) or "... V1.0" (Pro), with whatever the system adds.
// nth: which of the dongles of that model (0 = the first). -1 when there is none.
inline int pickCard(Model m, const std::vector<std::string>& names, int nth) {
    std::vector<int> mine, unmarked;
    for (size_t i = 0; i < names.size(); i++) {
        std::string l = names[i];
        for (char& c : l) c = (char)std::tolower((unsigned char)c);
        const size_t p = l.find("funcube dongle");
        if (p == std::string::npos) continue;
        const bool v1 = l.find("v1", p) != std::string::npos, v2 = l.find("v2", p) != std::string::npos;
        if (m == Model::ProPlus ? v2 : v1) mine.push_back((int)i);
        else if (!v1 && !v2) unmarked.push_back((int)i);
    }
    const std::vector<int>& v = mine.empty() ? unmarked : mine;
    if (v.empty()) return -1;
    return v[(size_t)std::min(std::max(nth, 0), (int)v.size() - 1)];
}

} // namespace funcube
} // namespace dect2
