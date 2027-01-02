// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/hdzero/hdzero_proto.h"
#include "dect2/common/crc.h"
#include <algorithm>
#include <cstdio>
#include <cstring>

namespace dect2::hdzero {

const std::array<int, 24> kContinual = {-444, -400, -360, -312, -280, -240, -224, -200, -168, -136, -96, -56, 56, 104, 128, 160, 184, 216, 264, 280, 312, 364, 404, 444};
const std::array<int, 3> kLinkCarriers = {-9, -10, -11};

const std::array<Mode, 6> kModes = {{
    {ModeId::P720x60, "720p60", false, 960, 720, 426, 7, 19, 60, 90, 62, 0xAA},
    {ModeId::P960x60, "960x720p60", false, 960, 720, 426, 8, 58, 60, 90, 56, 0x55},   // the start was never measured: this one makes the picture end with the frame
    {ModeId::P540x90Crop, "540p90 crop", false, 720, 536, 284, 11, 55, 45, 67, 62, 0x44},
    {ModeId::P540x90, "540p90", false, 720, 536, 284, 11, 38, 45, 67, 66, 0xEE},
    {ModeId::P540x60, "540p60", true, 720, 536, 268, 3, 38, 45, 67, 62, 0x33},
    {ModeId::P1080x30, "1080p30", false, 1440, 1080, 852, 4, 34, 90, 135, 54, 0x77},
}};
const Mode* modeOf(ModeId id) {
    for (const Mode& m : kModes) if (m.id == id) return &m;
    return nullptr;
}
const Mode* modeOfStatus(uint8_t b) {
    if (b == 0x99) b = 0xAA;   // both are 720p60
    for (const Mode& m : kModes) if (m.status == b) return &m;
    return nullptr;
}
std::string formatName(uint8_t b) {
    if (const Mode* m = modeOfStatus(b)) return m->name;
    if (b == 0x66) return "720p50";
    if (b == 0xCC) return "720p30";
    if (b == 0xBB) return "1080p24";
    char s[32];
    snprintf(s, sizeof s, "format 0x%02X", b);
    return s;
}

const Plan& plan() {
    static const Plan p = [] {
        Plan q;
        int b[kCarriers], f[kCarriers], s[kCarriers];
        static const int first[11] = {0, 1, 0, 1, 0, 1, 1, 0, 0, 0, 1};
        for (int c = 0; c < kCarriers; c++) {
            b[c] = c < 11 ? first[c] : b[c - 2] ^ b[c - 11];
            f[c] = c < 22 ? (0x2F0A15 >> c) & 1 : f[c - 4] ^ f[c - 22];
            s[c] = c < 22 ? (0x102264 >> c) & 1 : s[c - 4] ^ s[c - 22];
            q.pilotSign[c] = b[c] ? -1.f : 1.f;
            q.fill[c] = f[c] ? -1.f : 1.f;
            q.sync[c] = s[c] ? -1.f : 1.f;
        }
        for (int c = kCarriers - 1; c >= 0; c--) {
            const int k = c - kEdge;
            if (k >= -11 && k <= 3) continue;   // the data link and the empty carriers
            const bool cont = std::find(kContinual.begin(), kContinual.end(), k) != kContinual.end();
            for (int ph = 0; ph < 4; ph++) (cont || ((k + 1024) & 31) == 4 + 8 * ph ? q.pilots : q.cells)[ph].push_back(c);
            if (!cont && ((k + 1024) & 7) != 4) q.always.push_back(c);
        }
        static const char* const seed[4] = {"11010111101000100110000000011101", "01110110110010101110101101110010", "00011110000100111111101001000110", "00010101001111000010111100010110"};
        std::memset(q.scramble, 0, sizeof q.scramble);
        for (int j = 0; j < 4; j++) {
            int x[kMaxCells];
            for (int n = 0; n < kMaxCells; n++) {
                x[n] = n < 32 ? seed[j][n] - '0' : x[n - 18] ^ x[n - 25] ^ x[n - 29] ^ x[n - 32] ^ 1;
                q.scramble[n] |= (uint8_t)(x[n] << j);
            }
        }
        return q;
    }();
    return p;
}

// ---- the data link ----
static const uint8_t kIdle[8][16] = {
    {24, 147, 197, 181, 217, 103, 6, 7, 148, 114, 170, 106, 252, 47, 215, 176},  {39, 150, 157, 55, 114, 181, 65, 186, 14, 203, 183, 38, 108, 172, 111, 219},
    {39, 21, 150, 98, 184, 7, 135, 165, 210, 225, 111, 13, 217, 159, 41, 139},   {39, 75, 55, 114, 4, 86, 142, 202, 177, 40, 44, 55, 157, 139, 121, 219},
    {39, 217, 255, 66, 102, 163, 129, 1, 31, 162, 40, 80, 188, 39, 159, 124},    {39, 7, 211, 156, 58, 4, 224, 12, 53, 247, 245, 116, 144, 221, 238, 63},
    {39, 157, 160, 92, 139, 250, 25, 113, 111, 134, 238, 233, 140, 5, 43, 162},  {39, 97, 133, 217, 219, 200, 194, 28, 158, 8, 216, 195, 164, 249, 5, 193}};
static const uint8_t kOrder[120] = {
    33, 27, 54, 89, 100, 78, 38, 74, 8, 65, 105, 51, 97, 99, 43, 30, 83, 52, 4, 17, 28, 86, 5, 20, 47, 63, 10, 69, 64, 59, 3, 23, 82, 117, 1, 48, 29, 85, 76, 67,
    116, 14, 109, 61, 11, 2, 42, 24, 18, 72, 102, 56, 112, 46, 110, 22, 84, 37, 71, 12, 106, 60, 94, 40, 25, 26, 9, 21, 66, 49, 36, 118, 77, 98, 68, 75, 55, 95, 6, 103,
    79, 119, 7, 73, 104, 111, 96, 108, 81, 45, 34, 93, 35, 87, 115, 13, 16, 92, 70, 41, 62, 107, 39, 114, 0, 113, 80, 32, 88, 53, 15, 31, 58, 57, 19, 90, 44, 91, 101, 50};

static uint8_t crc8(const uint8_t* p, size_t n) { return (uint8_t)crc::msbBytes<8, 0xD5>(p, n, 0); }
std::vector<uint8_t> packetBytes(const Packet& p) {
    std::vector<uint8_t> v = {0x56, 0x80, p.type, (uint8_t)p.data.size()};
    v.insert(v.end(), p.data.begin(), p.data.end());
    uint8_t x = 0;
    for (uint8_t b : v) x ^= b;
    const uint8_t c = crc8(v.data(), v.size());
    v.push_back(x); v.push_back(c);
    return v;
}
std::array<uint8_t, 16> idleBlock(int place) {
    std::array<uint8_t, 16> b;
    std::memcpy(b.data(), kIdle[place & 7], 16);
    return b;
}
std::array<uint8_t, 16> dataBlock(int place, const uint8_t payload[15]) {
    std::array<uint8_t, 16> b = idleBlock(place);
    b[0] |= 0xC0;
    for (int q = 0; q < 120; q++)
        if (payload[q >> 3] >> (7 - (q & 7)) & 1) b[1 + (size_t)(kOrder[q] >> 3)] ^= (uint8_t)(0x80 >> (kOrder[q] & 7));
    return b;
}

void LinkDeframer::reset() { bits_.clear(); stream_.clear(); place_ = -1; misses_ = 0; }

// 1: the sync word stands here, -1: its inverse, 0: neither
static int syncAt(const uint8_t* b) {
    static const uint8_t w[6] = {1, 0, 0, 1, 1, 1};
    int same = 0;
    for (int i = 0; i < 6; i++) same += b[2 + i] == w[i];
    return same == 6 ? 1 : same == 0 ? -1 : 0;
}
void LinkDeframer::push(const uint8_t* bits, size_t n, std::vector<Packet>& out) {
    bits_.insert(bits_.end(), bits, bits + n);
    size_t at = 0;
    for (;;) {
        if (place_ < 0) {   // eight blocks in a row, one of them (place 0) with the other sign than the rest
            if (bits_.size() - at < (size_t)(kPlaces * kBlockBits)) break;
            int sum = 0, plus = -1, minus = -1;
            bool ok = true;
            for (int i = 0; i < kPlaces && ok; i++) {
                const int s = syncAt(&bits_[at + (size_t)(i * kBlockBits)]);
                if (!s) ok = false;
                sum += s;
                (s > 0 ? plus : minus) = i;
            }
            if (!ok || (sum != 6 && sum != -6)) { at++; continue; }
            inverted_ = sum < 0;
            place_ = (kPlaces - (inverted_ ? plus : minus)) % kPlaces;
            misses_ = 0;
            stream_.clear();
        }
        if (bits_.size() - at < (size_t)kBlockBits) break;
        const uint8_t* b = &bits_[at];
        const int want = (place_ == 0) != inverted_ ? -1 : 1;
        if (syncAt(b) == want) misses_ = 0;
        else if (++misses_ >= 4) { place_ = -1; continue; }
        const int inv = inverted_ ? 1 : 0;
        if ((b[0] ^ inv) + (b[1] ^ inv) == 2) {
            uint8_t v[15] = {};
            for (int q = 0; q < 120; q++) {
                const int p = kOrder[q], bit = b[8 + p] ^ inv ^ (kIdle[place_][1 + (p >> 3)] >> (7 - (p & 7)) & 1);
                v[q >> 3] |= (uint8_t)(bit << (7 - (q & 7)));
            }
            bytes(v, 15, out);
        }
        blocks_++;
        place_ = (place_ + 1) & 7;
        at += kBlockBits;
    }
    bits_.erase(bits_.begin(), bits_.begin() + (ptrdiff_t)at);
}
void LinkDeframer::bytes(const uint8_t* p, size_t n, std::vector<Packet>& out) {
    stream_.insert(stream_.end(), p, p + n);
    size_t i = 0;
    while (stream_.size() - i >= 6) {
        const uint8_t* s = &stream_[i];
        if (s[0] != 0x56 || s[1] != 0x80 || s[3] > 68) { i++; continue; }   // a whole packet has at most 74 bytes
        const size_t len = 4 + (size_t)s[3];
        if (stream_.size() - i < len + 2) break;
        uint8_t x = 0;
        for (size_t j = 0; j < len; j++) x ^= s[j];
        if (x != s[len] || crc8(s, len) != s[len + 1]) { bad_++; i += 2; continue; }
        out.push_back({s[2], {s + 4, s + len}});
        i += len + 2;
    }
    stream_.erase(stream_.begin(), stream_.begin() + (ptrdiff_t)i);
}

bool parseStatus(const Packet& p, Status& s) {
    if (p.type != 0xFF || p.data.size() < 15) return false;
    const auto& d = p.data;
    s.format = d[0];
    s.controller.clear();
    for (int i = 1; i <= 4; i++) if (d[(size_t)i] >= 32 && d[(size_t)i] < 127) s.controller += (char)d[(size_t)i];
    s.counter = d[5]; s.temperatureLevel = d[6] & 0x7F; s.font = d[7]; s.cameraId = d[9]; s.controllerLock = d[10];
    s.aspect = d[11] == 0xAA ? 43 : d[11] == 0x55 ? 169 : 0;
    s.version = {d[12], d[13], d[14]};
    return true;
}
Packet statusPacket(const Status& s) {
    Packet p{0xFF, std::vector<uint8_t>(15, 0)};
    p.data[0] = s.format;
    for (size_t i = 0; i < 4 && i < s.controller.size(); i++) p.data[1 + i] = (uint8_t)s.controller[i];
    p.data[5] = s.counter; p.data[6] = (uint8_t)(0x80 + s.temperatureLevel); p.data[7] = s.font; p.data[9] = s.cameraId; p.data[10] = s.controllerLock;
    p.data[11] = s.aspect == 43 ? 0xAA : 0x55;
    for (size_t i = 0; i < 3; i++) p.data[12 + i] = s.version[i];
    return p;
}

static bool rowLayout(const std::vector<uint8_t>& d, int cols, TextRow& r) {
    const size_t mask = (size_t)(cols + 7) / 8, head = mask + (cols == 30 ? 4 : 0);
    if (d.size() < head) return false;
    std::vector<int> at;
    for (int c = 0; c < (int)mask * 8; c++) if (d[(size_t)c / 8] >> (c & 7) & 1) { if (c >= cols) return false; at.push_back(c); }
    if (d.size() != head + at.size() + (at.size() + 7) / 8) return false;
    r.columns = cols;
    r.chars.assign((size_t)cols, -1);
    for (size_t i = 0; i < at.size(); i++) r.chars[(size_t)at[i]] = d[head + i] | (d[head + at.size() + i / 8] >> (i & 7) & 1) << 8;
    return true;
}
bool parseTextRow(const Packet& p, TextRow& r) {
    if (p.type & 0x80) return false;
    r.row = p.type & 31;
    r.gridKind = p.type >> 5 & 3;
    return rowLayout(p.data, 50, r) || rowLayout(p.data, 53, r) || rowLayout(p.data, 30, r);
}
Packet textPacket(const TextRow& r) {
    const size_t mask = (size_t)(r.columns + 7) / 8;
    Packet p{(uint8_t)(r.gridKind << 5 | r.row), std::vector<uint8_t>(mask + (r.columns == 30 ? 4 : 0), 0)};
    std::vector<uint8_t> page;
    int n = 0;
    for (int c = 0; c < r.columns; c++) {
        const int v = r.chars[(size_t)c];
        if (v < 0) continue;
        p.data[(size_t)c / 8] |= (uint8_t)(1 << (c & 7));
        if (r.columns == 30 && (c == 0 || r.chars[(size_t)c - 1] < 0)) p.data[mask + (size_t)c / 8] |= (uint8_t)(1 << (c & 7));
        if (n % 8 == 0) page.push_back(0);
        page.back() |= (uint8_t)((v >> 8 & 1) << (n & 7));
        p.data.push_back((uint8_t)v);
        n++;
    }
    p.data.insert(p.data.end(), page.begin(), page.end());
    return p;
}

} // namespace dect2::hdzero
