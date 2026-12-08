// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Tyre pressure sensors: Schrader, Sefis, SmarTire, Toyota, solar truck sensors, TRW, TyreGuard, Steelmate.
#include "tpms_frame.h"

namespace dect2::subghz {
namespace {

using namespace tpms;

int schraderMotorcycle(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1) return kRejectLength;
    const Row& r = rows[0];
    Row sync;
    sync.pushBits(0x0fff, 13);
    const unsigned p = r.find(sync);
    if (p >= r.size()) return kRejectNotMine;
    if (r.size() < p + 13 + 56) return kRejectLength;
    const Bytes b = r.extract(p + 13, 56);
    if (crc8(b.data(), 6, 0x07, 0xe0) != b[6]) return kRejectIntegrity;
    Record o = rec("Schrader-Motorcycle");
    o.add("id", field(r, p + 13 + 6, 24)).add("pressure_kPa", field(r, p + 13 + 30, 10) * 0.5).add("temperature_C", b[5] - 50.0)
        .add("mic", "CRC");
    return one(sink, o);
}

int sefis(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1) return kRejectLength;
    return eachSync(rows, 0x669996a6, 32, false, [&](const Row& r, unsigned p) -> int {
        Row m;
        if (!manchester(r, p + 32, 72, m)) return kRejectLength;
        m.invert();
        const Bytes b = m.extract(0, 72);
        if (crc16(b.data(), 7, 0x1021, 0) != (b[7] << 8 | b[8])) return kRejectIntegrity;
        int page = -1;
        switch (b[4] >> 5) {
        case 7: page = 0; break;
        case 4: page = 1; break;
        case 5: page = 2; break;
        case 2: page = 3; break;
        default: break;
        }
        const double kpa = (page * 8192 + (b[4] & 0x1f) * 256 + b[5] - 3584) / 102.4;
        Record o = rec("Sefis-M3");
        o.addIf(page >= 0, "pressure_kPa", kpa < 0 ? 0.0 : kpa).add("temperature_C", 14.0 + ((b[2] + b[5]) & 0x0f))
            .add("code", hexBytes(b, 0, 7)).add("mic", "CRC");
        return one(sink, o);
    });
}

int smartire(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1) return kRejectLength;
    return eachSync(rows, 0x32b4, 16, false, [&](const Row& r, unsigned p) -> int {
        Row m;
        if (!diffManchester(r, p + 16, 47, m)) return kRejectLength;
        const Bytes b = m.extract(0, 40);
        if (crc7(b.data(), 5, 0x45, 0x6f) != field(m, 40, 7)) return kRejectIntegrity;
        const int v = b[0], kind = b[1] >> 6;
        if (kind > 1) return kRejectContent;
        Record o = rec("SmarTire-AM");
        o.add("id", field(m, 10, 22));
        if (kind == 0) o.add("pressure_kPa", (v - 40) * 2.5);
        else o.add("temperature_C", v - 40.0);
        o.addIf(m.bit(32), "inflate", 1).add("flags", field(m, 33, 7)).add("mic", "CRC");
        return one(sink, o);
    });
}

int toyota(BitRows& rows, const RecordSink& sink) {
    return eachSync(rows, 0xa9e, 12, false, [&](const Row& r, unsigned p) -> int {
        Row m;
        if (r.size() < p + 156 || !diffManchester(r, p + 11, 72, m)) return kRejectLength;
        const Bytes b = m.extract(0, 72);
        const uint32_t press = field(m, 33, 8);
        if ((press ^ 0xff) != b[7] || crc8(b.data(), 8, 0x07, 0x80) != b[8]) return kRejectIntegrity;
        Record o = rec("Toyota");
        o.add("id", hexNumber(be32(b, 0), 8)).add("status", m.bit(32) * 128 + field(m, 49, 7)).add("pressure_PSI", press * 0.25 - 7.0)
            .add("temperature_C", field(m, 41, 8) - 40.0).add("mic", "CRC");
        return one(sink, o);
    });
}

int truck(BitRows& rows, const RecordSink& sink) {
    return eachSync(rows, 0xaaaaa9, 24, true, [&](const Row& r, unsigned p) -> int {
        Row m;
        if (r.size() < p + 160 || !manchester(r, p + 24, 76, m)) return kRejectLength;
        const Bytes b = m.extract(4, 72);
        if (xorBytes(b.data(), 9)) return kRejectIntegrity;
        if (!be32(b, 0)) return kRejectContent;
        const int flags = b[5] >> 4;
        Record o = rec("Truck");
        o.add("id", hexNumber(be32(b, 0), 8)).add("wheel", (int)b[4]).add("pressure_kPa", (double)((b[5] & 15) << 8 | b[6]))
            .add("temperature_C", (double)b[7]).addIf(flags & 4, "pressure_alert", 1).add("battery_ok", (flags & 3) == 3 ? 1 : 0)
            .add("flags", flags).add("mic", "CHECKSUM");
        return one(sink, o);
    });
}

int trw(BitRows& rows, const RecordSink& sink, uint32_t sync) {
    if (rows.size() != 1 || rows[0].size() > 98) return kRejectLength;
    return eachSync(rows, sync, 16, false, [&](const Row& r, unsigned p) -> int {
        if (r.size() < p + 16 + 81) return kRejectLength;
        const Bytes b = r.extract(p + 16, 88);
        if (b[0] < 0x5c || b[0] > 0x5e) return kRejectNotMine;
        if (crc8(b.data(), 9, 0x07, 0) != b[9]) return kRejectIntegrity;
        const int flags = b[5] >> 4, oem = b[10] >> 4;
        Record o = rec("TRW");
        o.add("mode", (int)b[0]).add("id", be32(b, 1)).add("flags", flags)
            .addIf(flags == 6 || flags == 9, "alert", "Pressure increase/decrease !").add("seq_num", b[5] & 15)
            .add("pressure_PSI", b[6] * 0.4).add("temperature_C", b[7] - 50.0).add("motion_flags", (int)b[8])
            .add("motion_status", b[8] == 0x0e ? "Parked" : "Moving")
            .addIf(oem == 4 || oem == 0, "oem_model", oem == 4 ? "OEM" : "Clone").add("mic", "CRC");
        return one(sink, o);
    });
}
int trwOok(BitRows& rows, const RecordSink& sink) { return trw(rows, sink, 0x0001); }
int trwFsk(BitRows& rows, const RecordSink& sink) { return trw(rows, sink, 0x7fff); }

int tyreguard400(BitRows& rows, const RecordSink& sink) {
    return eachSync(rows, 0x0fd5fd5f, 28, false, [&](const Row& r, unsigned p) -> int {
        if (r.size() < p + 88) return kRejectLength;
        const Bytes b = r.extract(p, 88);
        if (crc8(b.data(), 10, 0x31, 0xdd) != b[10]) return kRejectIntegrity;
        const int flags = b[9];
        Record o = rec("TyreGuard400");
        o.add("id", hexNumber(be32(b, 3) & 0x0fffffff, 7)).add("pressure_kPa", (double)(((flags >> 4) & 7) << 8 | b[7]))
            .add("temperature_C", b[8] - 40.0).add("peering_request", flags & 3).add("leaking", flags & 3)
            .add("ack_leaking", flags & 8).add("mic", "CRC");
        return one(sink, o);
    });
}

int schrader(BitRows& rows, const RecordSink& sink) {
    int n = 0, why = kRejectLength;
    for (unsigned i = 0; i < rows.size(); i++) {
        if (rows[i].size() != 68) continue;
        const Bytes b = rows[i].extract(4, 64);
        if (crc8(b.data(), 7, 0x07, 0xf0) != b[7]) { why = kRejectIntegrity; continue; }
        Record o = rec("Schrader");
        o.add("flags", hexNumber((b[0] & 15) << 4 | b[1] >> 4, 2)).add("id", hexNumber(be32(b, 1) & 0x0fffffff, 7, true))
            .add("pressure_kPa", b[5] * 2.5).add("temperature_C", b[6] - 50.0).add("mic", "CRC");
        n += one(sink, o);
    }
    return n ? n : why;
}

int schraderEg53(BitRows& rows, const RecordSink& sink) {
    int n = 0, why = kRejectLength;
    for (unsigned i = 0; i < rows.size(); i++) {
        if (rows[i].size() != 120) continue;
        const Bytes b = rows[i].extract(40, 80);
        if ((sumBytes(b.data(), 9) & 0xff) != b[9]) { why = kRejectIntegrity; continue; }
        if (!(b[1] | b[2] | b[4] | b[5] | b[7] | b[8])) { why = kRejectContent; continue; }
        Record o = rec("Schrader-EG53MA4");
        o.add("flags", hexNumber(be32(b, 0), 8)).add("id", hexNumber((uint32_t)b[4] << 16 | b[5] << 8 | b[6], 6, true))
            .add("pressure_kPa", b[7] * 2.5).add("temperature_F", (double)b[8]).add("mic", "CHECKSUM");
        n += one(sink, o);
    }
    return n ? n : why;
}

// two sensors with one frame, told apart only by the pressure step
int schraderPcm(BitRows& rows, const RecordSink& sink, const char* model, double step) {
    return eachSync(rows, 0x555e, 16, false, [&](const Row& r, unsigned p) -> int {
        Row m;
        if (r.size() < 94 || r.size() > 119 || !manchester(r, p + 14, 38, m)) return kRejectLength;
        m.invert();
        unsigned sum = 0;
        for (unsigned i = 0; i < 38; i += 2) sum += field(m, i, 2);
        if ((sum & 3) != 1) return kRejectIntegrity;
        if (!field(m, 0, 32)) return kRejectContent;
        const int flags = (int)field(m, 1, 3);
        Record o = rec(model);
        o.add("id", hexNumber(field(m, 4, 24), 6, true)).add("flags", flags).addIf(flags == 0, "learn", 1)
            .addIf(flags == 3, "alarm", 1).addIf(flags == 5, "wakeup", 1).add("pressure_PSI", field(m, 28, 8) * step)
            .add("mic", "PARITY");
        return one(sink, o);
    });
}
int schraderSmd3(BitRows& rows, const RecordSink& sink) { return schraderPcm(rows, sink, "Schrader-SMD3MA4", 0.2); }
int schraderNis(BitRows& rows, const RecordSink& sink) { return schraderPcm(rows, sink, "Schrader-NIS315G3", 0.25); }

int schraderBmw(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1 || rows[0].size() != 61) return kRejectLength;
    const Row& r = rows[0];
    if (field(r, 0, 16) != 0x7fff) return kRejectNotMine;
    const unsigned at = 16;
    unsigned ones = 0, even = 0;
    for (unsigned i = 0; i < 35; i++) {
        if (!r.bit(at + 3 + i)) continue;
        ones++;
        if (!(i & 1)) even++;
    }
    if (((even + 2 * ones + 3) & 3) != field(r, at + 36, 2)) return kRejectIntegrity;
    const uint32_t flags = field(r, at, 3), id = field(r, at + 3, 24), press = field(r, at + 27, 9);
    const int t = (int)field(r, at + 38, 7) - 50;
    if (!id || id == 0xffffff || press > 450 || t < -40 || t > 85) return kRejectContent;
    Record o = rec("Schrader-MRXBC5A4");
    o.add("flags", hexNumber(flags, 1)).add("id", hexNumber(id, 6, true)).add("pressure_kPa", (double)press)
        .add("temperature_C", (double)t).add("sleep", flags == 2 ? "True" : "False").add("mic", "PARITY");
    return one(sink, o);
}

int steelmate(BitRows& rows, const RecordSink& sink) {
    int n = 0, why = kRejectLength;
    Row sync;
    sync.pushBits(0x00007f, 24);
    for (unsigned i = 0; i < rows.size(); i++) {
        const Row& r = rows[i];
        const unsigned len = r.size();
        if (len != 72 && len != 73 && len != 208 && len != 209) continue;
        const unsigned p = r.find(sync);
        if (p >= len) { why = kRejectNotMine; continue; }
        if (len < p + 72) continue;
        Bytes b = r.extract(p, 72);
        for (uint8_t& v : b) v = reverse8((uint8_t)~v);
        if (b[2] != 0x01 || (sumBytes(b.data() + 2, 6) & 0xff) != b[8]) { why = kRejectIntegrity; continue; }
        Record o;
        o.add("type", "TPMS").add("model", "Steelmate").add("id", "0x" + hexNumber(b[3] << 8 | b[4], 4))
            .add("pressure_kPa", b[5] * 3.125).add("temperature_C", b[6] - 50).addIf(b[7] < 0xfe, "battery_mV", 3900 - 10 * b[7])
            .addIf(b[7] >= 0xfe, "alarm", b[7] == 0xff ? "fast leak" : "slow leak").add("mic", "CHECKSUM");
        n += one(sink, o);
    }
    return n ? n : why;
}

}  // namespace

std::vector<DecoderEntry> batch12() {
    return {{59, steelmate},    {60, schrader},       {88, toyota},      {95, schraderEg53},        {168, schraderSmd3},
            {201, truck},       {225, tyreguard400},  {298, trwOok},     {299, trwFsk},             {321, schraderMotorcycle},
            {328, schraderBmw}, {343, smartire},      {352, schraderNis}, {378, sefis}};
}

}  // namespace dect2::subghz
