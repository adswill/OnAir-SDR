// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Utility meters: ERT, CurrentCost, Efergy, Neptune, EnergyCount 3000, Wireless M-Bus and RADIAN.
#include "../decoders.h"
#include "dect2/sensors/subghz_check.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace dect2::subghz {
namespace {

using Bytes = std::vector<uint8_t>;

std::string hexText(const uint8_t* d, size_t n, bool upper = false) {
    const char* digits = upper ? "0123456789ABCDEF" : "0123456789abcdef";
    std::string s;
    for (size_t i = 0; i < n; i++) { s += digits[d[i] >> 4]; s += digits[d[i] & 15]; }
    return s;
}
std::string fmt(const char* f, unsigned v) {
    char s[32];
    std::snprintf(s, sizeof s, f, v);
    return s;
}
uint32_t be(const uint8_t* d, unsigned n) {
    uint32_t v = 0;
    for (unsigned i = 0; i < n; i++) v = v << 8 | d[i];
    return v;
}
uint32_t bitsAt(const uint8_t* d, unsigned pos, unsigned n) {
    uint32_t v = 0;
    for (unsigned i = pos; i < pos + n; i++) v = v << 1 | (d[i >> 3] >> (7 - (i & 7)) & 1);
    return v;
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

const char* meterType(unsigned type) {
    switch (type & 15) {
    case 4: case 5: case 7: case 8: return "Electric";
    case 0: case 1: case 2: case 9: case 12: return "Gas";
    case 3: case 11: case 13: return "Water";
    default: return "unknown";
    }
}

// ---------------------------------------------------------------- ERT

int ertScm(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows[0].size() != 96) return kRejectLength;
    const Bytes b = rows[0].extract(0, 96);
    if (!be(b.data(), 4)) return kRejectContent;
    if (crc16(b.data() + 2, 10, 0x6f63, 0)) return kRejectIntegrity;
    Record r = rec("ERT-SCM");
    r.add("id", (uint32_t)((b[2] >> 1) & 3) << 24 | be(&b[7], 3)).add("physical_tamper", b[3] >> 6).add("ert_type", (b[3] >> 2) & 15)
        .add("encoder_tamper", b[3] & 3).add("consumption_data", be(&b[4], 3)).add("mic", "CRC");
    return one(sink, r);
}

int scmPlus(BitRows& rows, const RecordSink& sink) {
    static const uint8_t sync[3] = {0x16, 0xa3, 0x1e};
    if (rows.empty() || rows[0].size() < 128) return kRejectLength;
    const unsigned p = rows[0].find(sync, 24);
    if (p >= rows[0].size()) return kRejectNotMine;
    if (p + 128 > rows[0].size()) return kRejectLength;
    const Bytes b = rows[0].extract(p, 128);
    const unsigned crc = be(&b[14], 2);
    if (crc16(&b[2], 12, 0x1021, 0x0971) != crc) return kRejectIntegrity;
    const uint32_t id = be(&b[4], 4);
    Record r = rec("SCMplus");
    r.add("id", id).add("ProtocolID", fmt("0x%02X", b[2])).add("EndpointType", fmt("0x%02X", b[3])).add("EndpointID", id)
        .add("Consumption", be(&b[8], 4)).add("Tamper", fmt("0x%04X", be(&b[12], 2))).add("PacketCRC", fmt("0x%04X", crc))
        .add("MeterType", meterType(b[3])).add("mic", "CRC");
    return one(sink, r);
}

int idm(BitRows& rows, const RecordSink& sink, bool net) {
    static const uint8_t sync[3] = {0x16, 0xa3, 0x1c};
    if (rows.empty() || rows[0].size() < 720) return kRejectLength;
    const unsigned p = rows[0].find(sync, 24);
    if (p >= rows[0].size()) return kRejectNotMine;
    if (p + 720 > rows[0].size()) return kRejectLength;
    const Bytes b = rows[0].extract(p, 720);
    if (crc16(&b[2], 86, 0x1021, 0xd895) != be(&b[88], 2)) return kRejectIntegrity;
    const uint32_t serial = be(&b[7], 4);
    Record r = rec(net ? "NETIDM" : "IDM");
    r.add("id", serial).add("PacketTypeID", fmt("0x%02X", b[2])).add("PacketLength", b[3]).add("ApplicationVersion", b[5])
        .add("ERTType", b[6]).add("ERTSerialNumber", serial).add("ConsumptionIntervalCount", b[11]).add("ModuleProgrammingState", b[12])
        .add("TamperCounters", "0x" + hexText(&b[13], 6, true));
    Value intervals = Value::array();
    if (net) {
        r.add("Unknown_field_1", "0x" + hexText(&b[19], 7, true)).add("LastGenerationCount", be(&b[26], 3))
            .add("Unknown_field_2", "0x" + hexText(&b[29], 3, true)).add("LastConsumptionCount", be(&b[32], 4));
        for (unsigned i = 0; i < 27; i++) intervals.push(bitsAt(b.data(), 36 * 8 + 14 * i, 14));
    } else {
        r.add("AsynchronousCounters", be(&b[19], 2)).add("PowerOutageFlags", "0x" + hexText(&b[21], 6, true))
            .add("LastConsumptionCount", be(&b[27], 4));
        for (unsigned i = 0; i < 47; i++) intervals.push(bitsAt(b.data(), 31 * 8 + 9 * i, 9));
    }
    r.add("DifferentialConsumptionIntervals", intervals).add("TransmitTimeOffset", be(&b[84], 2)).add("MeterIdCRC", be(&b[86], 2))
        .add("PacketCRC", be(&b[88], 2)).add("MeterType", meterType(b[6])).add("mic", "CRC");
    return one(sink, r);
}
int ertIdm(BitRows& rows, const RecordSink& sink) { return idm(rows, sink, false); }
int ertNetIdm(BitRows& rows, const RecordSink& sink) { return idm(rows, sink, true); }

// ---------------------------------------------------------------- CurrentCost, Efergy

int currentCost(BitRows& rows, const RecordSink& sink) {
    static const uint8_t envirSync[6] = {0x55, 0x55, 0x55, 0x55, 0xa4, 0x57};
    static const uint8_t classicSync[6] = {0xcc, 0xcc, 0xcc, 0xce, 0x91, 0x5d};
    if (rows.empty()) return kRejectLength;
    Row row = rows[0];
    row.invert();
    bool envir = true;
    unsigned p = row.find(envirSync, 48), start = p + 47;
    if (p >= row.size()) {
        envir = false;
        p = row.find(classicSync, 45);
        start = p + 45;
    }
    if (p >= row.size()) return kRejectNotMine;
    if (start + 112 > row.size()) return kRejectLength;
    Row data;
    row.manchesterDecode(start, data);
    if (data.size() < 64) return kRejectLength;
    const Bytes b = data.extract(0, 64);
    const int id = (b[0] & 15) << 8 | b[1];
    if ((b[0] >> 4) == 0) {
        Record r = rec(envir ? "CurrentCost-EnviR" : "CurrentCost-TX");
        r.add("id", id);
        for (unsigned c = 0; c < 3; c++) {
            const unsigned v = be(&b[2 + 2 * c], 2);
            r.add("power" + std::to_string(c) + "_W", v & 0x8000 ? v & 0x7fff : 0u);
        }
        return one(sink, r);
    }
    if ((b[0] >> 4) == 4) {
        Record r = rec(envir ? "CurrentCost-EnviRCounter" : "CurrentCost-Counter");
        r.add("subtype", b[3]).add("id", id).add("power0", be(&b[4], 4));
        return one(sink, r);
    }
    return kRejectContent;
}

int efergyE2(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() < 64 || rows[0].size() > 65) return kRejectLength;
    Bytes b = rows[0].extract(0, 64);
    if ((b[0] >> 4) != 0 && (b[0] >> 4) != 15) return kRejectNotMine;
    if ((b[0] >> 4) == 15) for (uint8_t& v : b) v = (uint8_t)~v;
    unsigned zeros = 0;
    for (const uint8_t v : b) zeros += v == 0;
    if (zeros >= 6) return kRejectContent;
    const unsigned sum = sumBytes(b.data(), 7) & 0xff;
    if (!sum || sum != b[7]) return kRejectIntegrity;
    const int k = 15 - (int8_t)b[6];
    if (k < 7 || k > 23) return kRejectContent;
    Record r = rec("Efergy-e2CT");
    r.add("id", b[2] << 8 | b[1]).add("battery_ok", (b[3] >> 6) & 1).add("current", be(&b[4], 2) / (double)(1u << k))
        .add("interval", 6 * (((b[3] >> 4) & 3) + 1)).add("learn", b[3] & 0x80 ? "YES" : "NO").add("mic", "CHECKSUM");
    return one(sink, r);
}

int efergyOptical(BitRows& rows, const RecordSink& sink) {
    if (rows.empty() || rows[0].size() < 96 || rows[0].size() > 100) return kRejectLength;
    const Row& row = rows[0];
    unsigned p = 0;
    for (; p + 96 <= row.size(); p++) {
        const unsigned n = row.byteAt(p) >> 4;
        if (n == 0 || n == 15) break;
    }
    if (p + 96 > row.size()) return kRejectNotMine;
    Bytes b = row.extract(p, 96);
    if ((b[0] >> 4) == 15) for (uint8_t& v : b) v = (uint8_t)~v;
    if (!be(&b[8], 4)) return kRejectContent;
    if (crc16(b.data(), 10, 0x1021, 0) != be(&b[10], 2)) return kRejectIntegrity;
    const int seconds = 30 * (((b[3] >> 4) & 3) + 1);
    int n = 0;
    for (const int pulses : {4000, 3200, 2000, 1000, 500}) {
        Record r = rec("Efergy-Optical");
        r.add("id", be(b.data(), 3)).add("pulses", pulses).add("pulsecount", b[8])
            .add("energy_kWh", (double)b[8] / pulses * 3600.0 / seconds).add("mic", "CRC");
        n += one(sink, r);
    }
    return n;
}

// ---------------------------------------------------------------- Neptune R900

int neptune(BitRows& rows, const RecordSink& sink, bool bcd) {
    static const uint8_t sync[7] = {0x55, 0x55, 0x55, 0xa9, 0x66, 0x69, 0x65};
    static const uint8_t chips[6] = {0x3, 0x5, 0x6, 0xc, 0xa, 0x9};
    if (rows.size() != 1) return kRejectLength;
    const Row& row = rows[0];
    unsigned p = row.find(sync, 56);
    if (p >= row.size()) return kRejectNotMine;
    p += 56;
    if (p + 168 > row.size()) return kRejectLength;
    Row bits;
    for (unsigned i = 0; i < 21; i++) {
        unsigned v = 0;
        for (unsigned k = 0; k < 2; k++) {
            const unsigned c = row.byteAt(p + 8 * i + 4 * k) >> 4;
            unsigned digit = 0;
            while (digit < 6 && chips[digit] != c) digit++;
            if (digit == 6) return kRejectContent;
            v = v * 6 + digit;
        }
        bits.pushBits(v & 31, 5);
    }
    const Bytes b = bits.extract(0, 104);
    uint32_t used = be(&b[6], 3);
    if (bcd) {
        used = 0;
        for (unsigned i = 0; i < 6; i++) {
            const unsigned d = i & 1 ? b[6 + i / 2] & 15 : b[6 + i / 2] >> 4;
            if (d > 9) return kRejectContent;
            used = used * 10 + d;
        }
    } else {
        used += (uint32_t)(b[9] >> 5) << 24;
    }
    Record r = rec(bcd ? "Neptune-R900BCD" : "Neptune-R900");
    r.add("id", be(b.data(), 4)).add("unkn1", b[4] >> 4).add("metertype", b[4] & 15).add("unkn2", b[5] >> 5).add("nouse", (b[5] >> 2) & 7)
        .add("backflow", b[5] & 3).add("consumption", used).add("leak", (b[9] >> 2) & 7).add("leaknow", b[9] & 3).add("extra", hexText(&b[10], 3));
    return one(sink, r);
}
int neptuneBinary(BitRows& rows, const RecordSink& sink) { return neptune(rows, sink, false); }
int neptuneBcd(BitRows& rows, const RecordSink& sink) { return neptune(rows, sink, true); }

// ---------------------------------------------------------------- Voltcraft EnergyCount 3000

int ec3k(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() < 90) return kRejectLength;
    Row s = rows[0];
    s.nrzsDecode();
    Row d;
    for (unsigned n = 17; n < s.size(); n++) d.push(s.bit(n) ^ s.bit(n - 17) ^ s.bit(n - 12));
    int why = kRejectNotMine;
    uint8_t b[41] = {};
    unsigned got = 0, ones = 0;
    bool inside = false;
    for (unsigned i = 0; i < d.size(); i++) {
        const int bit = d.bit(i);
        if (bit) {
            if (++ones > 6) inside = false;
        } else {
            const unsigned run = ones;
            ones = 0;
            if (run == 6) {   // each flag toggles between outside and inside a frame
                inside = !inside;
                got = 0;
                std::fill(b, b + 41, (uint8_t)0);
                continue;
            }
            if (run == 5) continue;   // stuffed bit
        }
        if (!inside) continue;
        b[got >> 3] |= (uint8_t)(bit << (got & 7));
        if (++got < 328) continue;
        inside = false;
        if ((uint16_t)(crc16Lsb(b, 39, 0x8408, 0xffff) ^ 0xffff) != (uint16_t)(b[39] | b[40] << 8)) { why = kRejectIntegrity; continue; }
        const auto nib = [&](unsigned from, unsigned count) {
            uint64_t v = 0;
            for (unsigned i = from; i < from + count; i++) v = v << 4 | (i & 1 ? b[i / 2] & 15 : b[i / 2] >> 4);
            return v;
        };
        if (nib(9, 4) || nib(17, 7) || nib(62, 5) || nib(77, 1)) { why = kRejectContent; continue; }
        Record r = rec("Voltcraft-EC3k");
        r.add("id", (unsigned)nib(1, 4)).add("power", nib(31, 4) / 10.0).add("energy", (nib(67, 4) << 28 | nib(24, 7)) / 3600000.0)
            .add("energy2", nib(39, 6) / 3600000.0).add("time_total", (unsigned long long)(nib(59, 3) << 16 | nib(5, 4)))
            .add("time_on", (unsigned long long)(nib(71, 3) << 16 | nib(13, 4))).add("power_max", nib(35, 4) / 10.0)
            .add("reset_counter", (unsigned)nib(74, 2)).add("flags", (unsigned)nib(76, 1)).add("mic", "CRC");
        return one(sink, r);
    }
    return why;
}

// ---------------------------------------------------------------- M-Bus data records (EN 13757-3)

std::string dateText(const uint8_t* d, unsigned n) {
    char s[32];
    if (n == 2) {
        const unsigned day = d[0] & 31, month = d[1] & 15, year = (d[1] & 0xf0) >> 1 | d[0] >> 5;
        if (month > 12) return "invalid";
        std::snprintf(s, sizeof s, "%02u-%02u-%02u", year, month, day);
    } else if (n == 4) {
        if (d[0] & 0x80) return "invalid";
        std::snprintf(s, sizeof s, "%02u-%02u-%02uT%02u:%02u:00", (d[3] & 0xf0) >> 1 | d[2] >> 5, d[3] & 15, d[2] & 31, d[1] & 31, d[0] & 63);
    } else if (n == 6) {
        if (d[1] & 0x80) return "invalid";
        std::snprintf(s, sizeof s, "%02u-%02u-%02uT%02u:%02u:%02u", (d[4] & 0xf0) >> 1 | d[3] >> 5, d[4] & 15, d[3] & 31, d[2] & 31, d[1] & 63, d[0] & 63);
    } else {
        return "unknown";
    }
    return s;
}

std::string scaled(int64_t raw, int e, const char* unit) {
    const char* prefix = "";
    int rest = e;
    if (e < -6) { prefix = "u"; rest = e + 6; }
    else if (e < -3) { prefix = "m"; rest = e + 3; }
    else if (e > 6) { prefix = "G"; rest = e - 9; }
    else if (e > 3) { prefix = "M"; rest = e - 6; }
    else if (e > 0) { prefix = "k"; rest = e - 3; }
    char s[64];
    std::snprintf(s, sizeof s, "%.3f %s%s", (double)raw * std::pow(10.0, rest), prefix, unit);
    return s;
}

int64_t bcdValue(const uint8_t* d, unsigned n) {
    int64_t v = 0;
    for (unsigned i = n; i-- > 0;) v = v * 100 + (d[i] >> 4) * 10 + (d[i] & 15);
    return v;
}

void primaryValue(Record& r, const char* function, unsigned storage, unsigned code, unsigned modifier, const uint8_t* d, unsigned n, int64_t raw) {
    const auto key = [&](const char* name) { return std::string(function) + "_" + name + "_" + std::to_string(storage); };
    const int n3 = code & 7, n2 = code & 3;
    static const char* const times[4] = {"s", "min", "hours", "days"};
    static const char* const onKeys[4] = {"ontime_s", "ontime_m", "ontime_h", "ontime_d"};
    static const char* const opKeys[4] = {"opertime_s", "opertime_m", "opertime_h", "opertime_d"};
    static const char* const temps[4] = {"temperature_flow", "temperature_return", "temperature_diff", "temperature_ext"};
    if (code <= 0x07) r.add(key("energy_wh"), scaled(raw, n3 - 3, "Wh"));
    else if (code <= 0x0f) r.add(key("energy_j"), scaled(raw, n3, "J"));
    else if (code <= 0x17) {
        // storage 8 to 19 is the monthly history, later storage numbers are left out
        if (storage > 19) return;
        const std::string k = storage < 8 ? key("volume")
            : std::string(function) + "_volume_m" + std::to_string(storage - 7) + "_" + std::to_string(storage - 8);
        r.add(k, scaled(raw, n3 - 6, "m3"));
    } else if (code <= 0x1f) r.add(key("energy_j"), scaled(raw, n3 - 3, "J"));
    else if (code <= 0x23) r.add(key(onKeys[n2]), scaled(raw, 0, times[n2]));
    else if (code <= 0x27) r.add(key(opKeys[n2]), scaled(raw, 0, times[n2]));
    else if (code <= 0x2f) r.add(key("power_w"), scaled(raw, n3 - 3, "W"));
    else if (code <= 0x37) r.add(key("power_jh"), scaled(raw, n3, "J/h"));
    else if (code <= 0x3f) r.add(key("volume_flow_h"), scaled(raw, n3 - 6, "m3/h"));
    else if (code <= 0x47) r.add(key("volume_flow_min"), scaled(raw, n3 - 7, "m3/min"));
    else if (code <= 0x4f) r.add(key("volume_flow_s"), scaled(raw, n3 - 3, "l/s"));
    else if (code <= 0x57) r.add(key("mass_flow"), scaled(raw, n3 - 3, "kg/h"));
    else if (code <= 0x67) r.add(key(temps[(code - 0x58) >> 2]), scaled(raw, n2 - 3, code >= 0x60 && code <= 0x63 ? "K" : "C"));
    else if (code <= 0x6b) r.add(key("pressure"), scaled(raw, n2 - 3, "bar"));
    else if (code == 0x6c) r.add(key("date"), dateText(d, n));
    else if (code == 0x6d) r.add(key(modifier == 0x39 ? "timedate_start" : "timedate"), dateText(d, n));
    else if (code == 0x6e) r.add(key("hca"), scaled(raw, 0, ""));
}

void dataRecords(Record& r, const uint8_t* d, size_t len) {
    static const char* const functions[4] = {"inst", "max", "min", "err"};
    static const unsigned sizes[16] = {0, 1, 2, 3, 4, 4, 6, 8, 0, 1, 2, 3, 4, 0, 6, 0};
    size_t p = 0;
    for (int i = 0; i < 2 && p < len && d[p] == 0x2f; i++) p++;
    while (p < len) {
        const unsigned dif = d[p++];
        const unsigned coding = dif & 15;
        if (coding == 0 || coding == 8 || coding == 15) return;
        unsigned storage = (dif >> 6) & 1, subunit = 0, last = dif, count = 0;
        while (last & 0x80) {
            if (p >= len || ++count > 10) return;
            last = d[p++];
            if (count == 1) { storage |= (last & 15) << 1; subunit = (last >> 6) & 1; }
        }
        if (p >= len) return;
        const unsigned vif = d[p++];
        unsigned first = 0;
        bool haveFirst = false;
        last = vif;
        count = 0;
        while (last & 0x80) {
            if (p >= len || ++count > 10) return;
            last = d[p++];
            if (count == 1) { first = last; haveFirst = true; }
        }
        if (coding == 13) {
            if (p >= len) return;
            const unsigned lvar = d[p];
            if (lvar <= 0xbf) p += 1 + lvar;
            else if (lvar <= 0xdf) p += 2 * (lvar & 15);
            else if (lvar <= 0xfa) p += lvar & 15;
            else return;
            continue;
        }
        const unsigned n = sizes[coding];
        if (p + n > len) return;
        const uint8_t* v = d + p;
        p += n;
        int64_t raw = 0;
        if (coding >= 9) {
            raw = bcdValue(v, n);
        } else if (coding == 5) {
            const uint32_t u = (uint32_t)v[0] | (uint32_t)v[1] << 8 | (uint32_t)v[2] << 16 | (uint32_t)v[3] << 24;
            float f;
            std::memcpy(&f, &u, 4);
            if (std::isfinite(f) && std::fabs(f) < 9e18f) raw = std::llround(f);
        } else {
            uint64_t u = 0;
            for (unsigned i = n; i-- > 0;) u = u << 8 | v[i];
            if (n < 8 && (u >> (8 * n - 1) & 1)) u |= ~0ull << (8 * n);
            raw = (int64_t)u;
        }
        const unsigned function = (dif >> 4) & 3;
        if (vif == 0xfb) {
            const unsigned code = first & 0x7f;
            if (!haveFirst || (code != 0x1a && code != 0x1b)) continue;
            static const char* const keys[3][4] = {{"humidity", "average_humidity_1h", "average_humidity_24h", nullptr},
                                                   {"maximum_humidity_1h", "maximum_humidity_24h", nullptr, nullptr},
                                                   {"minimum_humidity_1h", "minimum_humidity_24h", nullptr, nullptr}};
            const char* name = function < 3 ? keys[function][storage & 3] : nullptr;
            if (!name) continue;
            r.add(name, (double)raw * (code == 0x1a ? 0.1 : 1.0));
        } else if (vif == 0xfd) {
            const unsigned code = first & 0x7f;
            if (!haveFirst) continue;
            static const char* const versions[4] = {"model_version", "hardware_version", "firmware_version", "software_version"};
            if (code >= 0x0c && code <= 0x0f) r.add(versions[code - 0x0c], (long long)raw);
            else if (code == 0x1b) r.add("switch", (v[0] & 0x44) == 0x44 ? "open" : "closed");
            else if (code == 0x3a) {
                uint32_t u = 0;
                for (unsigned i = n < 4 ? n : 4; i-- > 0;) u = u << 8 | v[i];
                r.add(subunit ? "counter_1" : "counter_0", u);
            }
        } else if (vif != 0xff) {
            primaryValue(r, functions[function], storage, vif & 0x7f, haveFirst ? first : 0, v, n, raw);
        }
    }
}

// ---------------------------------------------------------------- Wireless M-Bus link layer (EN 13757-4)

bool blockOk(const uint8_t* d, size_t n) { return (uint16_t)~crc16(d, n, 0x3d65, 0) == be(d + n, 2); }

// the frame without its CRCs into out; 0 or a Reject value
int deframeA(const Bytes& in, Bytes& out) {
    if (in.empty() || in[0] < 9) return kRejectLength;
    const size_t total = (size_t)in[0] + 1;
    size_t p = 0;
    while (out.size() < total) {
        const size_t want = out.empty() ? 10 : std::min<size_t>(16, total - out.size());
        if (p + want + 2 > in.size()) return kRejectLength;
        if (!blockOk(&in[p], want)) return kRejectIntegrity;
        out.insert(out.end(), in.begin() + p, in.begin() + p + want);
        p += want + 2;
    }
    return 0;
}
int deframeB(const Bytes& in, Bytes& out) {
    if (in.empty() || in[0] < 12) return kRejectLength;
    const size_t total = (size_t)in[0] + 1;
    if (total > in.size()) return kRejectLength;
    if (in[0] <= 129) {
        if (!blockOk(in.data(), total - 2)) return kRejectIntegrity;
        out.assign(in.begin(), in.begin() + (total - 2));
    } else {
        if (!blockOk(in.data(), 126) || !blockOk(&in[128], total - 130)) return kRejectIntegrity;
        out.assign(in.begin(), in.begin() + 126);
        out.insert(out.end(), in.begin() + 128, in.begin() + (total - 2));
    }
    return 0;
}

const char* deviceType(unsigned t) {
    switch (t) {
    case 0x00: return "Other"; case 0x01: return "Oil"; case 0x02: return "Electricity"; case 0x03: return "Gas"; case 0x04: return "Heat";
    case 0x05: return "Steam"; case 0x06: return "Warm Water"; case 0x07: return "Water"; case 0x08: return "Heat Cost Allocator";
    case 0x09: return "Compressed Air"; case 0x0a: case 0x0b: return "Cooling load meter"; case 0x0c: return "Heat";
    case 0x0d: return "Heat/Cooling load meter"; case 0x0e: return "Bus/System component"; case 0x0f: return "Unknown";
    case 0x15: return "Hot Water"; case 0x16: return "Cold Water"; case 0x17: return "Hot/Cold Water meter"; case 0x18: return "Pressure";
    case 0x19: return "A/D Converter"; case 0x1a: return "Smoke detector"; case 0x1b: return "Room sensor"; case 0x1c: return "Gas detector";
    case 0x20: return "Breaker (electricity)"; case 0x21: return "Valve (gas or water)"; case 0x25: return "Customer unit (display device)";
    case 0x28: return "Waste water meter"; case 0x29: return "Garbage"; case 0x2a: return "Carbon dioxide";
    case 0x31: return "Communication controller"; case 0x32: return "Unidirectional repeater"; case 0x33: return "Bidirectional repeater";
    case 0x36: return "Radio converter (system side)"; case 0x37: return "Radio converter (meter side)";
    default: return "";
    }
}

// everything behind the data link header: extended link layer, transport header and records
void upperLayers(Record& r, const Bytes& f) {
    size_t ci = 10;
    for (int layer = 0; layer < 4 && ci < f.size(); layer++) {
        const unsigned c = f[ci];
        if (c >= 0x8c && c <= 0x8f) {
            const size_t next = c == 0x8c ? 3 : c == 0x8d ? 9 : c == 0x8e ? 11 : 17;
            if (ci + next > f.size()) return;
            r.add("ell_ci", c).add("ell_cc", f[ci + 1]).add("ell_acc", f[ci + 2]);
            const size_t sn = c == 0x8d ? 3 : c == 0x8f ? 11 : 0;
            if (sn && f[ci + sn + 3] >> 5) { r.add("payload_encrypted", 1); return; }
            ci += next;
        } else if (c == 0x90) {
            if (ci + 1 >= f.size()) return;
            ci += 2 + (size_t)f[ci + 1];
        } else {
            break;
        }
    }
    if (ci >= f.size()) return;
    const unsigned c = f[ci];
    r.add("CI", c);
    unsigned ac = 0, st = 0, cw = 0;
    size_t start = 0;
    const bool qundis = c == 0x78 && ci + 10 <= f.size() && f[ci + 1] == 0x0d && f[ci + 2] == 0xff && f[ci + 3] == 0x5f && f[ci + 4] == 0x35;
    if (c == 0x7a || c == 0x72) {
        const size_t at = c == 0x7a ? 1 : 9;
        if (ci + at + 4 > f.size()) return;
        ac = f[ci + at];
        st = f[ci + at + 1];
        cw = f[ci + at + 2] | f[ci + at + 3] << 8;
        start = ci + at + 4;
    } else if (c == 0x78) {
        if (qundis) { st = f[ci + 5]; ac = f[ci + 7]; cw = f[ci + 8] | f[ci + 9] << 8; }
        start = ci + 1;
    } else {
        return;
    }
    r.add("AC", ac).add("ST", st).add("CW", cw);
    if (cw & 0x0500) { r.add("payload_encrypted", 1); return; }
    const unsigned type = f[9];
    if (qundis && (type == 0x06 || type == 0x08) && ci + 33 <= f.size()) {
        const unsigned vif = type == 0x06 ? 0x13 : 0x6e;
        const auto value = [&](size_t at, unsigned storage) { primaryValue(r, "inst", storage, vif, 0, &f[ci + at], 4, bcdValue(&f[ci + at], 4)); };
        const auto date = [&](size_t at, unsigned storage) { primaryValue(r, "inst", storage, 0x6c, 0, &f[ci + at], 2, 0); };
        value(17, 0);
        date(21, 1);
        value(23, 1);
        date(27, 17);
        value(29, 17);
    }
    if (start < f.size()) dataRecords(r, &f[start], f.size() - start);
}

int mbusRecord(const Bytes& f, const char* mode, const RecordSink& sink) {
    if (f.size() < 10) return kRejectLength;
    if (f[2] == 0xff && f[3] == 0x03) {
        if (f.size() < 18) return kRejectLength;
        Record r = rec("KNX-RF");
        r.add("sn", hexText(&f[4], 6)).add("knx_ctrl", f[10]).add("src", be(&f[11], 2)).add("dst", be(&f[13], 2)).add("l_npci", f[15])
            .add("tpci", f[16]).add("apci", f[17]).add("data", hexText(f.data(), f.size())).add("mic", "CRC");
        return one(sink, r);
    }
    const unsigned m = f[2] | f[3] << 8;
    const std::string maker = {(char)(((m >> 10) & 31) + 64), (char)(((m >> 5) & 31) + 64), (char)((m & 31) + 64)};
    Record r = rec("Wireless-MBus");
    r.add("mode", mode).add("M", maker).add("id", (long long)bcdValue(&f[4], 4)).add("version", f[8]).add("type", f[9])
        .add("type_string", deviceType(f[9])).add("C", f[1]).add("data", hexText(f.data(), f.size()));
    upperLayers(r, f);
    r.add("mic", "CRC");
    return one(sink, r);
}

int mbusCT(BitRows& rows, const RecordSink& sink) {
    static const uint8_t sync[2] = {0x54, 0x3d};
    if (rows.empty() || rows[0].size() < 136 || rows[0].size() > 3136) return kRejectLength;
    const Row& row = rows[0];
    unsigned p = row.find(sync, 16);
    if (p >= row.size()) return kRejectNotMine;
    p += 16;
    if (p + 13 * 8 > row.size()) return kRejectLength;
    Bytes in, out;
    if (row.byteAt(p) == 0x54) {
        const unsigned format = row.byteAt(p + 8);
        if (format != 0xcd && format != 0x3d) return kRejectNotMine;
        p += 16;
        in = row.extract(p, (row.size() - p) / 8 * 8);
        const int why = format == 0xcd ? deframeA(in, out) : deframeB(in, out);
        return why ? why : mbusRecord(out, "C", sink);
    }
    static const uint8_t code[16] = {0x16, 0x0d, 0x0e, 0x0b, 0x1c, 0x19, 0x1a, 0x13, 0x2c, 0x25, 0x26, 0x23, 0x34, 0x31, 0x32, 0x29};
    const auto nibble = [&](unsigned at) {
        const unsigned c = row.byteAt(at) >> 2;
        for (unsigned n = 0; n < 16; n++)
            if (code[n] == c) return n;
        return 0u;
    };
    for (; p + 12 <= row.size(); p += 12) in.push_back((uint8_t)(nibble(p) << 4 | nibble(p + 6)));
    const int why = deframeA(in, out);
    return why ? why : mbusRecord(out, "T", sink);
}

int mbusSR(BitRows& rows, const RecordSink& sink, bool modeS) {
    static const uint8_t downlink[3] = {0xaa, 0xab, 0x32};
    static const uint8_t syncS[3] = {0x54, 0x76, 0x96};
    static const uint8_t syncR[4] = {0x55, 0x54, 0x76, 0x96};
    if (rows.empty() || rows[0].size() < 136 || rows[0].size() > 2112) return kRejectLength;
    Row row = rows[0];
    // the mode T downlink pattern with at least one bit after it: not a mode S frame
    if (modeS && row.find(downlink, 24) + 24 < row.size()) return kRejectNotMine;
    const unsigned width = modeS ? 24 : 32;
    unsigned p = row.find(modeS ? syncS : syncR, width);
    if (p >= row.size()) return kRejectNotMine;
    p += width;
    if (p + 13 * 8 > row.size()) return kRejectLength;
    Row data;
    if (modeS) row.manchesterDecode(p, data);
    const Bytes in = modeS ? data.extract(0, data.size() / 8 * 8) : row.extract(p, (row.size() - p) / 8 * 8);
    Bytes out;
    const int why = deframeA(in, out);
    return why ? why : mbusRecord(out, modeS ? "S" : "R", sink);
}
int mbusS(BitRows& rows, const RecordSink& sink) { return mbusSR(rows, sink, true); }
int mbusR(BitRows& rows, const RecordSink& sink) { return mbusSR(rows, sink, false); }
int mbusF(BitRows&, const RecordSink&) { return kRejectNotMine; }   // no frame decoding in this mode

// ---------------------------------------------------------------- RADIAN

int radianFrame(const Row& row, const RecordSink& sink) {
    static const uint8_t sync[5] = {0x0f, 0xff, 0xff, 0xff, 0xf0};
    const unsigned p = row.find(sync, 36);
    if (p >= row.size()) return kRejectNotMine;
    const Bytes all = uart8n2(row, p + 36);
    if (all.empty() || all[0] < 6 || all[0] > all.size()) return kRejectLength;
    const unsigned len = all[0];
    const unsigned crc = all[len - 2] | all[len - 1] << 8;
    if (crc16Lsb(all.data(), len - 2, 0x8408, 0) != crc) return kRejectIntegrity;
    const Bytes b(all.begin(), all.begin() + len);
    const bool spaced = len >= 18 && !b[2] && !b[8] && !b[14];
    const unsigned receiver = spaced ? 3 : 2, sender = spaced ? 9 : 7, body = spaced ? 15 : 12;
    if (body + 2 > len) return kRejectLength;
    const unsigned bodyLen = len - 2 - body;
    const char* what = b[1] == 0x06 ? "ack" : b[1] == 0x10 ? "request" : b[1] == 0x11 ? "response" : "unknown";
    Record r = rec("RADIAN");
    r.add("len", len).add("control", b[1]).add("control_string", what).add("header_variant", spaced ? "spaced" : "compact")
        .add("receiver_id", hexText(&b[receiver], 5)).add("sender_id", hexText(&b[sender], 5)).add("body_len", bodyLen)
        .add("body", hexText(b.data() + body, bodyLen)).add("crc", crc).add("data", hexText(b.data(), len));
    for (unsigned i = body; i + 6 <= len - 2; i++) {
        const unsigned n = b[i + 1];
        if (b[i] != 0x68 || b[i + 3] != 0x68 || b[i + 2] != n || n < 3 || i + 6 + n > len - 2) continue;
        if ((sumBytes(&b[i + 4], n) & 0xff) != b[i + 4 + n] || b[i + 5 + n] != 0x16) continue;
        const unsigned ci = b[i + 6], head = ci == 0x72 ? 13 : ci == 0x7a ? 5 : 0;
        if (head && n > 2 + head) dataRecords(r, &b[i + 6 + head], n - 2 - head);
        break;
    }
    r.add("mic", "CRC");
    return one(sink, r);
}
int radian(BitRows& rows, const RecordSink& sink) {
    int n = 0, why = kRejectLength;
    for (unsigned i = 0; i < rows.size(); i++) {
        if (rows[i].size() < 102) continue;
        const int got = radianFrame(rows[i], sink);
        if (got > 0) n += got;
        else why = got;
    }
    return n ? n : why;
}

}  // namespace

std::vector<DecoderEntry> batch13() {
    return {{36, efergyE2}, {44, currentCost}, {63, efergyOptical}, {104, mbusCT}, {105, mbusS}, {106, mbusR}, {107, mbusF},
            {149, ertScm}, {154, scmPlus}, {160, ertIdm}, {161, ertNetIdm}, {228, neptuneBinary}, {238, mbusCT}, {289, ec3k},
            {379, radian}, {385, neptuneBcd}};
}

}  // namespace dect2::subghz
