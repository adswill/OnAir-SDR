// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Esperanza and TFA Dostmann sensors. Bytes are numbered from the first bit of a row, MSB first.
#include "../decoders.h"
#include "dect2/sensors/subghz_check.h"

namespace dect2::subghz {
namespace {

using Bytes = std::vector<uint8_t>;

// n bytes of a row, zeros past its end
Bytes head(const Row& r, unsigned n, unsigned from = 0) { return r.extract(from, 8 * n); }

std::string hexText(const uint8_t* d, size_t n, bool upper = false) {
    const char* digits = upper ? "0123456789ABCDEF" : "0123456789abcdef";
    std::string s;
    for (size_t i = 0; i < n; i++) { s += digits[d[i] >> 4]; s += digits[d[i] & 15]; }
    return s;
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

int esperanza(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 14 || !rows[0].empty() || !rows[1].empty() || rows[2].size() != 42) return kRejectLength;
    for (unsigned i = 4; i <= 12; i += 2)
        if (!rows[i].sameAs(rows[2])) return kRejectContent;
    const Bytes b = head(rows[2], 5, 2);
    if (!(b[0] | b[1] | b[2] | b[3] | b[4])) return kRejectContent;
    if ((crc4(b.data(), 4, 0x3, 0) ^ (b[4] >> 4)) != (b[4] & 15)) return kRejectIntegrity;
    const int raw = (b[2] & 15) << 8 | (b[2] >> 4) << 4 | (b[1] & 15);
    Record r = rec("Esperanza-EWS");
    r.add("id", b[0]).add("channel", ((b[1] >> 4) & 3) + 1).add("battery_ok", b[4] & 0x40 ? 0 : 1).add("temperature_F", (raw - 900) / 10.0)
        .add("humidity", (b[3] & 15) << 4 | b[3] >> 4).add("mic", "CRC");
    return one(sink, r);
}

int tfaGrill(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1) return kRejectLength;
    static const uint8_t preamble[3] = {0xaa, 0xaa, 0x5c};
    const unsigned at = rows[0].find(preamble, 24);
    const unsigned left = rows[0].size() - at;
    if (at >= rows[0].size() || left < 64 || left > 76) return kRejectLength;
    const Bytes b = head(rows[0], 5, at + 24);
    const int flags = b[0] >> 4;
    if ((flags & 5) == 5) return kRejectNotMine;
    if (b[2] != 0xff) return kRejectContent;
    if ((lfsrDigest16(b.data(), 3, 0x8810, 0x0d42) ^ 0x16eb) != (b[3] << 8 | b[4])) return kRejectIntegrity;
    const int raw = (b[0] & 15) << 6 | b[1] >> 2;
    const bool noProbe = raw == 0x1c0;
    Record r = rec("TFA-141504v2");
    r.add("battery_ok", (flags >> 1) & 1).add("probe_fail", noProbe ? 1 : 0).addIf(!noProbe, "temperature_C", (double)(raw - 532)).add("mic", "CRC");
    return one(sink, r);
}

int tfa303196(BitRows& rows, const RecordSink& sink) {
    const int i = rows.findRepeated(2, 108);
    if (i < 0) return kRejectLength;
    const Row& row = rows[i];
    static const uint8_t sync[2] = {0x55, 0x56};
    const unsigned at = row.find(sync, 16);
    if (at >= row.size() || row.size() - at < 12 + 96) return kRejectLength;
    Row data;
    row.manchesterDecode(at + 12, data, 48);
    if (data.size() < 48) return kRejectContent;
    const Bytes b = head(data, 6);
    if (b[0] != 0xa8) return kRejectNotMine;
    Record r = rec("TFA-303196");
    r.add("id", (b[4] << 8 | b[5]) ^ lfsrDigest16(b.data(), 4, 0x8810, 0x22d0)).add("channel", (b[1] >> 4) + 1)
        .add("battery_ok", b[3] & 0x80 ? 0 : 1).add("temperature_C", (((b[1] & 15) << 8 | b[2]) - 400) / 10.0).add("humidity", b[3] & 0x7f)
        .add("mic", "missing");
    return one(sink, r);
}

int tfa303221(BitRows& rows, const RecordSink& sink) {
    const int i = rows.findRepeated(rows.size() > 4 ? 4 : 2, 40);
    if (i < 0 || rows[i].size() > 41) return kRejectLength;
    Bytes b = head(rows[i], 5);
    for (uint8_t& v : b) v = (uint8_t)~v;
    if (!b[0]) return kRejectContent;
    if (lfsrDigest8Reflect(b.data(), 4, 0x31, 0xf4) != b[4]) return kRejectIntegrity;
    Record r = rec("TFA-303221");
    r.add("id", b[0]).add("channel", ((b[1] >> 4) & 3) + 1).add("battery_ok", b[1] & 0x80 ? 0 : 1)
        .add("temperature_C", (((b[1] & 15) << 8 | b[2]) - 500) / 10.0).add("humidity", b[3]).add("sendmode", (b[1] >> 6) & 1).add("mic", "CRC");
    return one(sink, r);
}

int tfaWind(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1) return kRejectLength;
    const Row& raw = rows[0];
    Row plain;   // self-synchronising descrambler, taps 12 and 17
    for (unsigned i = 0; i < raw.size(); i++) plain.push(raw.bit(i) ^ (i >= 12 ? raw.bit(i - 12) : 0) ^ (i >= 17 ? raw.bit(i - 17) : 0));
    // bytes are sent LSB first, so the sync bytes 4B 2D D4 2B appear bit reversed
    static const uint8_t sync[4] = {0xd2, 0xb4, 0x2b, 0xd4};
    const unsigned at = plain.find(sync, 32);
    if (at >= plain.size()) return kRejectNotMine;
    unsigned count = (plain.size() - at) / 8;
    if (count > 48) count = 48;
    if (count < 12) return kRejectLength;
    Bytes b = head(plain, count, at);
    reverseBuffer(b.data(), b.size());
    const unsigned len = b[4];
    if (len < 11 || len + 4 > count) return kRejectLength;
    if (b[5] != 0x0b) return kRejectNotMine;
    uint32_t crc = 0xe7720ae4u;
    for (unsigned i = 4; i < len; i++) {
        crc ^= (uint32_t)b[i] << 24;
        for (int k = 0; k < 8; k++) crc = crc & 0x80000000u ? (crc << 1) ^ 0x04c11db7u : crc << 1;
    }
    if (crc != ((uint32_t)b[len] << 24 | (uint32_t)b[len + 1] << 16 | (uint32_t)b[len + 2] << 8 | b[len + 3])) return kRejectIntegrity;
    if (len < 11 + 7) return kRejectLength;   // sequence number and one reading
    const uint32_t w = (uint32_t)b[14] << 24 | (uint32_t)b[15] << 16 | (uint32_t)b[16] << 8 | b[17];
    const unsigned speed = ((w >> 16) & 0xff) + 256 * ((w >> 25) & 1), gust = ((w >> 8) & 0xff) + 256 * ((w >> 24) & 1);
    Record r = rec("TFA-303307");
    r.add("id", hexText(b.data() + 5, 6)).add("wind_dir_deg", (w >> 28) * 22.5).add("wind_avg_m_s", speed / 10.0).add("wind_max_m_s", gust / 10.0)
        .add("mic", "CRC");
    return one(sink, r);
}

uint32_t crc32Reflected(const uint8_t* d, size_t n) {
    uint32_t crc = 0xffffffffu;
    for (size_t i = 0; i < n; i++) {
        crc ^= d[i];
        for (int k = 0; k < 8; k++) crc = crc & 1 ? (crc >> 1) ^ 0xedb88320u : crc >> 1;
    }
    return ~crc;
}

// Which word of a reading holds what, -1 when the variant has none
struct IdPlus { uint8_t kind; const char* model; unsigned len, words, bits; int hum, ext; };
const IdPlus kIdPlus[] = {
    {0xa0, "TFA-303908", 30, 3, 11, 1, -1}, {0xa6, "TFA-303906", 30, 3, 11, 1, -1}, {0xa3, "TFA-303902", 30, 3, 11, -1, 1},
    {0xa4, "TFA-303905", 36, 4, 12, 1, 2},  {0xa5, "TFA-303901", 24, 2, 11, -1, -1}};

int tfaIdPlus(BitRows& rows, const RecordSink& sink) {
    if (rows.empty()) return kRejectLength;
    const Row& row = rows[0];
    static const uint8_t sync[4] = {0x4b, 0x2d, 0xd4, 0x2b};
    const unsigned at = row.find(sync, 32);
    if (at >= row.size()) return kRejectNotMine;
    const unsigned len = row.byteAt(at + 32);
    if ((len != 24 && len != 30 && len != 36) || row.size() - at - 32 < 8 * len) return kRejectLength;
    const Bytes p = head(row, len, at + 32);
    const uint32_t sent = p[len - 4] | (uint32_t)p[len - 3] << 8 | (uint32_t)p[len - 2] << 16 | (uint32_t)p[len - 1] << 24;
    if (crc32Reflected(p.data(), len - 4) != sent) return kRejectIntegrity;
    if (!(p[1] | p[2] | p[3] | p[4])) return kRejectContent;
    const IdPlus* v = nullptr;
    for (const IdPlus& k : kIdPlus)
        if (k.kind == p[1]) v = &k;
    if (!v) return kRejectNotMine;
    if (v->len != len) return kRejectLength;
    auto word = [&](unsigned reading, unsigned k) {
        const unsigned o = 8 + 2 * (reading * v->words + k);
        return p[o] | p[o + 1] << 8;
    };
    auto temperature = [&](unsigned reading, unsigned k) {
        const int sign = 1 << (v->bits - 1);
        const int t = word(reading, k) & (2 * sign - 1);
        return (t & sign ? t - 2 * sign : t) / 10.0;
    };
    Value t = Value::array(), h = Value::array(), e = Value::array();
    for (unsigned i = 0; i < 3; i++) {
        t.push(temperature(i, 0));
        if (v->hum >= 0) h.push(word(i, v->hum) / 10.0);
        if (v->ext >= 0) e.push(temperature(i, v->ext));
    }
    Record r = rec(v->model);
    r.add("id", hexText(p.data() + 1, 4, true)).add("battery_ok", p[5] & 8 ? 0 : 1).add("manual_transmit", (p[5] >> 1) & 1)
        .add("seq_number", p[6] | p[7] << 8).add("temperature_C", temperature(0, 0)).add("temperature_C_last", t);
    if (v->hum >= 0) r.add("humidity", word(0, v->hum) / 10.0).add("humidity_last", h);
    if (v->ext >= 0) r.add("temperature_C_ext", temperature(0, v->ext)).add("temperature_C_ext_last", e);
    r.add("mic", "CRC");
    return one(sink, r);
}

int tfaDrop(BitRows& rows, const RecordSink& sink) {
    rows.invert();
    const int i = rows.findRepeated(2, 66);
    if (i < 0 || rows[i].size() > 82) return kRejectLength;
    const Bytes b = head(rows[i], 8);
    if (b[0] >> 4 != 3) return kRejectNotMine;
    if (lfsrDigest8Reflect(b.data(), 7, 0x31, 0xf4) != b[7]) return kRejectIntegrity;
    if (b[5] != 0xaa) return kRejectContent;
    const unsigned tips = (((unsigned)b[6] << 8 | b[4]) + 10) & 0xffff;
    Record r = rec("TFA-Drop");
    r.add("id", (b[0] & 15) << 16 | b[1] << 8 | b[2]).add("battery_ok", b[3] & 0x80 ? 0 : 1).add("rain_mm", tips * 0.254).add("mic", "CHECKSUM");
    return one(sink, r);
}

int tfaMarbella(BitRows& rows, const RecordSink& sink) {
    if (rows.empty()) return kRejectLength;
    static const uint8_t preamble[3] = {0xaa, 0x2d, 0xd4};
    const unsigned at = rows[0].find(preamble, 24);
    if (at >= rows[0].size() || rows[0].size() - at < 88) return kRejectLength;
    const Bytes b = head(rows[0], 11, at);
    if (b[9] != 0xaa) return kRejectContent;
    if (lfsrDigest8Reflect(b.data() + 3, 7, 0x31, 0x31) != b[10]) return kRejectIntegrity;
    Record r = rec("TFA-Marbella");
    r.add("id", hexText(b.data() + 3, 3)).add("counter", (b[6] >> 1) & 7).add("battery_ok", b[6] & 0x80 ? 0 : 1)
        .add("temperature_C", ((b[7] << 4 | b[8] >> 4) - 400) / 10.0).add("mic", "CRC");
    return one(sink, r);
}

int tfaPool(BitRows& rows, const RecordSink& sink) {
    const int i = rows.findRepeated(7, 28);
    if (i < 0 || rows[i].size() != 28) return kRejectLength;
    int n[7], sum = 0;
    for (unsigned k = 0; k < 7; k++) n[k] = rows[i].byteAt(4 * k) >> 4;
    for (int k = 1; k < 7; k++) sum += n[k];
    if (((sum - 1) & 15) != n[0]) return kRejectIntegrity;
    int t = n[3] << 8 | n[4] << 4 | n[5];
    if (t > 2048) t -= 4096;
    Record r = rec("TFA-Pool");
    r.add("id", n[1] << 4 | n[2]).add("channel", n[6] >> 2).add("battery_ok", (n[6] >> 1) & 1).add("temperature_C", t / 10.0).add("mic", "CHECKSUM");
    return one(sink, r);
}

int tfaTwinPlus(BitRows& rows, const RecordSink& sink) {
    const int i = rows.findRepeated(2, 36);
    if (i < 0 || rows[i].size() != 36) return kRejectLength;
    const Bytes b = head(rows[i], 5);
    if (!(b[0] | b[1] | b[2] | b[3] | b[4])) return kRejectContent;
    Bytes v = b;
    reverseBuffer(v.data(), v.size());
    if ((sumNibbles(v.data(), 4) & 15) != (v[4] & 15u)) return kRejectIntegrity;
    int t = (v[2] & 0x1f) << 4 | v[1] >> 4;
    if (b[2] & 7) t -= 512;
    Record r = rec("TFA-TwinPlus");
    r.add("id", (v[0] & 15) | (v[0] & 0xc0) >> 2).add("channel", (b[0] >> 2) & 3).add("battery_ok", b[1] & 0x80 ? 0 : 1)
        .add("temperature_C", t / 10.0).add("humidity", (v[3] & 0x7f) - 28).add("mic", "CHECKSUM");
    return one(sink, r);
}

}  // namespace

std::vector<DecoderEntry> batch06() {
    return {{31, tfaTwinPlus}, {35, esperanza},    {56, tfaPool},   {132, tfa303196}, {147, tfaDrop},
            {165, tfa303221},  {182, tfaMarbella}, {232, tfaGrill}, {347, tfaIdPlus}, {367, tfaWind}};
}

}  // namespace dect2::subghz
