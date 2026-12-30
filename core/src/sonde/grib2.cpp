// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// GRIB2 reader, see dect2/sonde/grib2.h. Section layout and templates after WMO Manual on Codes, FM 92 GRIB edition 2 (regulations 92.x,
// templates 3.0, 4.0, 5.0, 5.2, 5.3 and 7.0, 7.2, 7.3). Signed integers in GRIB2 are sign and magnitude, not two's complement.
#include "dect2/sonde/grib2.h"
#include "dect2/common/endian.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <ctime>

namespace dect2 {
namespace grib2 {
namespace {

uint32_t u16(const uint8_t* p) { return (uint32_t)p[0] << 8 | p[1]; }
uint64_t u64(const uint8_t* p) { return (uint64_t)endian::loadBe32(p) << 32 | endian::loadBe32(p + 4); }
int64_t s16(const uint8_t* p) { const int64_t m = u16(p) & 0x7fff; return (p[0] & 0x80) ? -m : m; }
int64_t s32(const uint8_t* p) { const int64_t m = endian::loadBe32(p) & 0x7fffffffu; return (p[0] & 0x80) ? -m : m; }
int64_t sN(const uint8_t* p, int n) {   // n octets, sign and magnitude
    uint64_t m = p[0] & 0x7f;
    for (int i = 1; i < n; i++) m = m << 8 | p[i];
    return (p[0] & 0x80) ? -(int64_t)m : (int64_t)m;
}
float f32(const uint8_t* p) { const uint32_t u = endian::loadBe32(p); float f; std::memcpy(&f, &u, 4); return f; }

// big-endian bit reader over a byte range; reading past the end sets fail
struct Bits {
    const uint8_t* p; size_t nBits, pos = 0; bool fail = false;
    Bits(const uint8_t* d, size_t nBytes) : p(d), nBits(nBytes * 8) {}
    uint64_t get(int n) {
        if (n <= 0) return 0;
        if (n > 57 || pos + (size_t)n > nBits) { fail = true; pos = nBits; return 0; }
        uint64_t r = 0;
        for (int left = n; left > 0;) {
            const size_t byte = pos >> 3; const int off = (int)(pos & 7), take = std::min(8 - off, left);
            const unsigned b = (p[byte] >> (8 - off - take)) & ((1u << take) - 1);
            r = r << take | b; pos += take; left -= take;
        }
        return r;
    }
    void align() { pos = (pos + 7) & ~(size_t)7; }
};

double daysFromCivil(int y, int m, int d) {   // days since 1970-01-01 (proleptic Gregorian)
    y -= m <= 2;
    const int era = (y >= 0 ? y : y - 399) / 400, yoe = y - era * 400, doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1, doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return (double)era * 146097 + doe - 719468;
}

// A 0.25 degree global grid holds 1.04 M points. A message that declares more than kMaxGridPts, or a file whose fields add up to more than
// kMaxTotalPts, is refused before anything is allocated for it (a zero-width packing needs almost no data for any number of points).
constexpr uint64_t kMaxGridPts = 4000000ull, kMaxTotalPts = 40000000ull;

struct Grid { bool ok = false; int nx = 0, ny = 0; double lat1 = 0, lon1 = 0, dLat = 0, dLon = 0; };
struct Product { bool ok = false; int cat = 0, num = 0, levelType = 0; double level = 0; int fcstHours = 0; };
struct DataDef {
    bool ok = false; int tmpl = 0; uint32_t nPts = 0;
    float R = 0; int E = 0, D = 0, bits = 0;
    // 5.2 / 5.3
    uint32_t ng = 0; int widthRef = 0, widthBits = 0; uint32_t lenRef = 0; int lenInc = 0; uint32_t lastLen = 0, lenBits = 0; int order = 0, extraOctets = 0;
    int missingMgmt = 0;
};

std::string tmplErr(const char* what, int major, int n) { return std::string(what) + " template " + std::to_string(major) + "." + std::to_string(n) + " not supported"; }

bool readGrid(const uint8_t* s, uint32_t len, Grid& g, std::string& err) {
    if (len < 14) { err = "GRIB2 section 3 is cut short"; return false; }
    const int t = (int)u16(s + 12);
    if (t != 0) { err = tmplErr("grid", 3, t); return false; }
    if (len < 72) { err = "GRIB2 section 3 is cut short"; return false; }
    g.nx = (int)endian::loadBe32(s + 30); g.ny = (int)endian::loadBe32(s + 34);
    if (g.nx <= 0 || g.ny <= 0 || (uint64_t)g.nx * (uint64_t)g.ny > kMaxGridPts) { err = "GRIB2 grid size is not usable"; return false; }
    double unit = 1e-6;
    const uint32_t basic = endian::loadBe32(s + 38), sub = endian::loadBe32(s + 42);
    if (basic != 0 && sub != 0 && sub != 0xffffffffu) unit = (double)basic / (double)sub;
    g.lat1 = (double)s32(s + 46) * unit; g.lon1 = (double)s32(s + 50) * unit;
    const double di = (double)endian::loadBe32(s + 63) * unit, dj = (double)endian::loadBe32(s + 67) * unit;
    const unsigned scan = s[71];
    if (scan & 0x30) { err = "GRIB2 grid scanning mode (j-direction or alternating rows) is not supported"; return false; }
    g.dLon = (scan & 0x80) ? -di : di;
    g.dLat = (scan & 0x40) ? dj : -dj;
    if (g.nx > 1 && !(di > 0)) { err = "GRIB2 grid has no longitude step"; return false; }
    if (g.ny > 1 && !(dj > 0)) { err = "GRIB2 grid has no latitude step"; return false; }
    g.ok = true;
    return true;
}

bool readProduct(const uint8_t* s, uint32_t len, Product& p, std::string& err) {
    if (len < 9) { err = "GRIB2 section 4 is cut short"; return false; }
    const int t = (int)u16(s + 7);
    if (t != 0) { err = tmplErr("product", 4, t); return false; }
    if (len < 28) { err = "GRIB2 section 4 is cut short"; return false; }
    p.cat = s[9]; p.num = s[10];
    const int unit = s[17]; const uint32_t ft = endian::loadBe32(s + 18);
    switch (unit) {
        case 0: p.fcstHours = (int)(ft / 60); break;
        case 1: p.fcstHours = (int)ft; break;
        case 2: p.fcstHours = (int)(ft * 24); break;
        case 10: p.fcstHours = (int)(ft * 3); break;
        case 11: p.fcstHours = (int)(ft * 6); break;
        case 12: p.fcstHours = (int)(ft * 12); break;
        default: p.fcstHours = 0; break;
    }
    p.levelType = s[22];
    const int sf = s[23]; const uint32_t sv = endian::loadBe32(s + 24);
    p.level = (sv == 0xffffffffu) ? 0 : (double)sv * std::pow(10.0, -(sf & 0x80 ? -(sf & 0x7f) : sf));
    p.ok = true;
    return true;
}

bool readData(const uint8_t* s, uint32_t len, DataDef& d, std::string& err) {
    if (len < 11) { err = "GRIB2 section 5 is cut short"; return false; }
    d.tmpl = (int)u16(s + 9);
    if (d.tmpl != 0 && d.tmpl != 2 && d.tmpl != 3) { err = tmplErr("data", 5, d.tmpl); return false; }
    const uint32_t need = d.tmpl == 0 ? 21 : (d.tmpl == 2 ? 47 : 49);
    if (len < need) { err = "GRIB2 section 5 is cut short"; return false; }
    d.nPts = endian::loadBe32(s + 5);
    d.R = f32(s + 11); d.E = (int)s16(s + 15); d.D = (int)s16(s + 17); d.bits = s[19];
    if (d.tmpl != 0) {
        d.missingMgmt = s[22];
        if (d.missingMgmt != 0) { err = "data template 5." + std::to_string(d.tmpl) + " with missing values is not supported"; return false; }
        d.ng = endian::loadBe32(s + 31); d.widthRef = s[35]; d.widthBits = s[36]; d.lenRef = endian::loadBe32(s + 37); d.lenInc = s[41]; d.lastLen = endian::loadBe32(s + 42); d.lenBits = s[46];
        if (d.widthBits > 32 || d.lenBits > 32 || d.bits > 32) { err = "GRIB2 data template 5." + std::to_string(d.tmpl) + " has an impossible bit width"; return false; }
    }
    if (d.tmpl == 3) {
        d.order = s[47]; d.extraOctets = s[48];
        if ((d.order != 1 && d.order != 2) || d.extraOctets < 1 || d.extraOctets > 8) { err = "GRIB2 data template 5.3 with spatial differencing order " + std::to_string(d.order) + " is not supported"; return false; }
    }
    if (d.bits > 57) { err = "GRIB2 data template 5." + std::to_string(d.tmpl) + " has an impossible bit width"; return false; }
    d.ok = true;
    return true;
}

// section 7 -> values
bool unpack(const uint8_t* s, uint32_t len, const DataDef& d, size_t n, std::vector<float>& out, std::string& err) {
    const uint8_t* data = s + 5; const size_t dataLen = len >= 5 ? len - 5 : 0;
    const double scaleE = std::pow(2.0, d.E), scaleD = std::pow(10.0, -d.D);
    if (d.tmpl == 0) {
        if (d.bits != 0 && (uint64_t)n * (uint64_t)d.bits > (uint64_t)dataLen * 8) { err = "GRIB2 data section is cut short"; return false; }
        out.assign(n, 0.f);
        if (d.bits == 0) { for (auto& x : out) x = (float)((double)d.R * scaleD); return true; }
        Bits b(data, dataLen);
        for (size_t i = 0; i < n; i++) { const double X = (double)b.get(d.bits); out[i] = (float)(((double)d.R + X * scaleE) * scaleD); }
        if (b.fail) { err = "GRIB2 data section is cut short"; return false; }
        return true;
    }
    // 5.2 / 5.3
    Bits b(data, dataLen);
    int64_t first[2] = {0, 0}, minimum = 0;
    if (d.tmpl == 3) {
        const int k = d.extraOctets;
        size_t at = 0;
        if ((size_t)(k * (d.order + 1)) > dataLen) { err = "GRIB2 data section is cut short"; return false; }
        for (int i = 0; i < d.order; i++, at += k) first[i] = sN(data + at, k);
        minimum = sN(data + at, k); at += k;
        b.pos = at * 8;
    }
    if (d.ng == 0 || d.ng > n) { err = "GRIB2 data section has an impossible group count"; return false; }
    // the three group tables must fit in the data before anything of that size is allocated
    if ((uint64_t)d.ng * ((uint64_t)d.bits + d.widthBits + d.lenBits) > (uint64_t)(dataLen * 8 - std::min(dataLen * 8, b.pos))) { err = "GRIB2 data section is cut short"; return false; }
    std::vector<uint32_t> ref(d.ng), width(d.ng), glen(d.ng);
    for (auto& r : ref) r = (uint32_t)b.get(d.bits);
    b.align();
    for (auto& w : width) w = (uint32_t)b.get(d.widthBits);
    b.align();
    for (auto& l : glen) l = (uint32_t)b.get(d.lenBits);
    b.align();
    if (b.fail) { err = "GRIB2 data section is cut short"; return false; }
    // widthRef: the reference of the group widths (octet 36); lenRef: of the group lengths (octets 38-41)
    for (auto& w : width) w += (uint32_t)d.widthRef;
    // group lengths and the bits the values take, checked against the data before the values are allocated
    std::vector<uint64_t> lens(d.ng);
    uint64_t sum = 0, needBits = 0;
    for (uint32_t g = 0; g < d.ng; g++) {
        lens[g] = (g + 1 == d.ng) ? d.lastLen : (uint64_t)d.lenRef + (uint64_t)glen[g] * (uint64_t)d.lenInc;
        if (lens[g] > n || width[g] > 57) { err = "GRIB2 group lengths do not match the point count"; return false; }
        sum += lens[g]; needBits += lens[g] * width[g];
    }
    if (sum != n) { err = "GRIB2 group lengths do not match the point count"; return false; }
    if (needBits > (uint64_t)(dataLen * 8 - std::min(dataLen * 8, b.pos))) { err = "GRIB2 data section is cut short"; return false; }
    out.assign(n, 0.f);
    std::vector<int64_t> X(n, 0);
    size_t k = 0;
    for (uint32_t g = 0; g < d.ng; g++)
        for (uint64_t i = 0; i < lens[g]; i++) X[k++] = (int64_t)ref[g] + (int64_t)b.get((int)width[g]);
    if (b.fail) { err = "GRIB2 data section is cut short"; return false; }
    if (d.tmpl == 3) {
        if ((size_t)d.order > n) { err = "GRIB2 data section is cut short"; return false; }
        for (size_t i = (size_t)d.order; i < n; i++) X[i] += minimum;
        if (d.order == 1) {
            X[0] = first[0];
            for (size_t i = 1; i < n; i++) X[i] += X[i - 1];
        } else {
            X[0] = first[0]; if (n > 1) X[1] = first[1];
            for (size_t i = 2; i < n; i++) X[i] += 2 * X[i - 1] - X[i - 2];
        }
    }
    for (size_t i = 0; i < n; i++) out[i] = (float)(((double)d.R + (double)X[i] * scaleE) * scaleD);
    return true;
}

}  // namespace

bool parse(const std::vector<uint8_t>& bytes, std::vector<Field>& out, std::string& err) {
    out.clear(); err.clear();
    if (bytes.size() < 16 || std::memcmp(bytes.data(), "GRIB", 4) != 0) { err = "not a GRIB2 file"; return false; }
    size_t pos = 0;
    uint64_t totalPts = 0;
    while (pos + 16 <= bytes.size() && std::memcmp(bytes.data() + pos, "GRIB", 4) == 0) {
        const uint8_t* m = bytes.data() + pos;
        if (m[7] != 2) { out.clear(); err = "GRIB edition " + std::to_string(m[7]) + " is not supported (GRIB2 only)"; return false; }
        const uint64_t total = u64(m + 8);
        if (total < 20 || total > bytes.size() - pos) { out.clear(); err = "the GRIB2 message is cut short"; return false; }
        const int discipline = m[6];
        Grid grid; Product prod; DataDef def;
        double refUnix = 0;
        size_t q = 16; const size_t end = (size_t)total - 4;
        while (q + 5 <= end) {
            const uint8_t* s = m + q;
            const uint32_t sl = endian::loadBe32(s); const int sn = s[4];
            if (sl < 5 || q + sl > end) { out.clear(); err = "the GRIB2 message is cut short"; return false; }
            if (sn == 1) {
                if (sl < 19) { out.clear(); err = "GRIB2 section 1 is cut short"; return false; }
                refUnix = daysFromCivil((int)u16(s + 12), s[14], s[15]) * 86400.0 + s[16] * 3600.0 + s[17] * 60.0 + s[18];
            } else if (sn == 3) {
                if (!readGrid(s, sl, grid, err)) { out.clear(); return false; }
            } else if (sn == 4) {
                if (!readProduct(s, sl, prod, err)) { out.clear(); return false; }
            } else if (sn == 5) {
                if (!readData(s, sl, def, err)) { out.clear(); return false; }
            } else if (sn == 6) {
                if (sl < 6) { out.clear(); err = "GRIB2 section 6 is cut short"; return false; }
                if (s[5] != 255) { out.clear(); err = "GRIB2 bitmap indicator " + std::to_string(s[5]) + " is not supported"; return false; }
            } else if (sn == 7) {
                if (!grid.ok || !prod.ok || !def.ok) { out.clear(); err = "GRIB2 data section without grid, product or data definition"; return false; }
                const size_t n = (size_t)grid.nx * (size_t)grid.ny;
                if (def.nPts != n) { out.clear(); err = "GRIB2 point count does not match the grid"; return false; }
                totalPts += n;
                if (totalPts > kMaxTotalPts) { out.clear(); err = "the GRIB2 file holds more than 40 million points"; return false; }
                Field f;
                f.discipline = discipline; f.category = prod.cat; f.number = prod.num; f.levelType = prod.levelType; f.levelValue = prod.level;
                f.nx = grid.nx; f.ny = grid.ny; f.lat1 = grid.lat1; f.lon1 = grid.lon1; f.dLat = grid.dLat; f.dLon = grid.dLon;
                f.refUnix = refUnix; f.fcstHours = prod.fcstHours;
                if (!unpack(s, sl, def, n, f.v, err)) { out.clear(); return false; }
                out.push_back(std::move(f));
            }
            q += sl;
        }
        if (std::memcmp(m + total - 4, "7777", 4) != 0) { out.clear(); err = "the GRIB2 message has no end marker"; return false; }
        pos += (size_t)total;
    }
    if (out.empty()) { err = "the GRIB2 file holds no fields"; return false; }
    return true;
}

}  // namespace grib2
}  // namespace dect2
