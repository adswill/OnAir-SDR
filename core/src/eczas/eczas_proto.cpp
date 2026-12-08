// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// e-CzasPL time packet, from the GUM description "struktura ramki, przesylane dane i ich przeznaczenie" v1.0 (see eczas_proto.h).
#include "dect2/eczas/eczas_proto.h"
#include <cstring>
#include <ctime>

namespace dect2::eczas {
namespace {

// Bytes 4..8 of the packet are sent XORed with this string; the check byte is computed over them as sent.
constexpr uint8_t kScramble[5] = {0x0A, 0x47, 0x55, 0x4D, 0x2B};
constexpr int kBodyAt = 3, kBodyLen = 5, kCrcAt = 11;

// The 40 descrambled bits of the body, most significant first:
// 3 marker bits, S0..S29 (S0 the most significant), TZ0 TZ1 LS LSS TZC SK0 SK1
constexpr int kMarkerShift = 37, kCounterShift = 7;
constexpr uint32_t kCounterMask = 0x3FFFFFFF;
constexpr int kTz0 = 6, kTz1 = 5, kLs = 4, kLss = 3, kTzc = 2, kSk0 = 1, kSk1 = 0;

} // namespace

const char* txStateText(int s) {
    switch (s) {
    case 0: return "normal";
    case 1: return "off for a day";
    case 2: return "off for a week";
    case 3: return "off for longer than a week";
    default: return "unknown";
    }
}

void civilFromUnix(int64_t sec, int& y, int& mo, int& d, int& h, int& mi, int& s) {
    const std::time_t t = (std::time_t)sec;
    std::tm tm{};
#if defined(_WIN32)
    gmtime_s(&tm, &t);
#else
    gmtime_r(&t, &tm);
#endif
    y = tm.tm_year + 1900; mo = tm.tm_mon + 1; d = tm.tm_mday;
    h = tm.tm_hour; mi = tm.tm_min; s = tm.tm_sec;
}

uint8_t crc8Poly07(const uint8_t* in, int len) {
    unsigned crc = 0;
    for (int i = 0; i < len; i++) {
        crc ^= in[i];
        for (int b = 0; b < 8; b++) crc = (crc & 0x80) ? ((crc << 1) ^ 0x07) & 0xFF : (crc << 1) & 0xFF;
    }
    return (uint8_t)crc;
}

bool decodeTimeFrame(const uint8_t frame[kFrameBytes], TimePacket& out) {
    out = TimePacket();
    if (((frame[0] << 8) | frame[1]) != kSyncWord || frame[2] != kTimeHeader) { out.status = DecodeStatus::WrongType; return false; }
    if (crc8Poly07(frame + kBodyAt, kBodyLen) != frame[kCrcAt]) { out.status = DecodeStatus::BadCrc; return false; }
    uint64_t body = 0;
    for (int i = 0; i < kBodyLen; i++) body = (body << 8) | (uint8_t)(frame[kBodyAt + i] ^ kScramble[i]);
    auto flag = [body](int at) { return (int)((body >> at) & 1); };
    out.timeMarker = (uint8_t)(body >> kMarkerShift);
    if (out.timeMarker != kTimeMarker) { out.status = DecodeStatus::WrongType; return false; }
    out.periods3s = (uint32_t)(body >> kCounterShift) & kCounterMask;
    out.tzHours = flag(kTz0) + 2 * flag(kTz1);
    out.leapAnnounce = flag(kLs) != 0;
    out.leapSubtract = flag(kLss) != 0;
    out.dstChangeSoon = flag(kTzc) != 0;
    out.txState = (uint8_t)(flag(kSk0) + 2 * flag(kSk1));
    out.utcSec = kEpochUtc + 3 * (int64_t)out.periods3s;
    out.localSec = out.utcSec + 3600 * out.tzHours;
    out.status = DecodeStatus::CrcOk;
    return true;
}

void encodeTimeFrameForTest(uint32_t periods3s, int tzHours, uint8_t flags, uint8_t txState, uint8_t out[kFrameBytes]) {
    std::memset(out, 0, kFrameBytes);
    out[0] = (uint8_t)(kSyncWord >> 8);
    out[1] = (uint8_t)(kSyncWord & 0xFF);
    out[2] = kTimeHeader;
    uint64_t body = (uint64_t)kTimeMarker << kMarkerShift;
    body |= (uint64_t)(periods3s & kCounterMask) << kCounterShift;
    auto put = [&body](int at, int v) { body |= (uint64_t)(v & 1) << at; };
    put(kTz0, tzHours); put(kTz1, tzHours >> 1);
    put(kLs, flags >> 2); put(kLss, flags >> 1); put(kTzc, flags);
    put(kSk0, txState); put(kSk1, txState >> 1);
    for (int i = 0; i < kBodyLen; i++) out[kBodyAt + i] = (uint8_t)((body >> (8 * (kBodyLen - 1 - i))) ^ kScramble[i]);
    out[kCrcAt] = crc8Poly07(out + kBodyAt, kBodyLen);
}

} // namespace dect2::eczas
