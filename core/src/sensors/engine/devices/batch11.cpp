// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Tyre pressure sensors: Jansite, Jeep, Kia, Mercedes-Benz, Nissan, PMV-107J, Porsche, Renault.
#include "tpms_frame.h"

namespace dect2::subghz {
namespace {

using namespace tpms;

int jansite(BitRows& rows, const RecordSink& sink) {
    return eachSync(rows, 0x99aa5a, 24, false, [&](const Row& r, unsigned p) -> int {
        Row m;
        if (r.size() < p + 172 || !manchester(r, p + 44, 64, m)) return kRejectLength;
        const Bytes b = m.extract(0, 64);
        if (b[7] != b[0] || ((b[3] + b[4]) & 0xff) != 0x30 || (b[0] & 15) != (b[1] & 15)) return kRejectIntegrity;
        const int t = ((b[2] + b[5]) & 0xff) - 139, press = ((b[5] + b[6]) & 0xff) - 90;
        if (t < -40 || t > 120 || press < 0) return kRejectContent;
        Record o = rec("Jansite-TY588");
        o.add("pressure_kPa", press * 2.5).add("temperature_C", (double)t).add("code", hexBytes(b, 0, 7)).add("mic", "CHECKSUM");
        return one(sink, o);
    });
}

int jeep(BitRows& rows, const RecordSink& sink) {
    return eachSync(rows, 0xaaa9, 16, true, [&](const Row& r, unsigned p) -> int {
        Row m;
        if (r.size() < p + 178 || !manchester(r, p + 16, 80, m)) return kRejectLength;
        const Bytes b = m.extract(0, 80);
        if (xorBytes(b.data() + 1, 9)) return kRejectIntegrity;
        if (!b[6] || !b[7]) return kRejectContent;
        Record o = rec("Jeep");
        o.add("id", hexNumber(be32(b, 1), 8)).add("state", hexNumber(b[0], 2)).add("flags", b[5] >> 4).add("repeat", b[5] & 15)
            .add("pressure_kPa", b[6] * 2.728).add("temperature_C", b[7] - 50.0).add("maybe_battery", (int)b[8]).add("mic", "CHECKSUM");
        return one(sink, o);
    });
}

int kia(BitRows& rows, const RecordSink& sink) {
    return eachSync(rows, 0xed71, 16, false, [&](const Row& r, unsigned p) -> int {
        Row m;
        if (!manchester(r, p + 16, 69, m)) return kRejectLength;
        const Bytes b = m.extract(0, 72);   // 69 bits taken: the five check bits come out followed by zeros
        if (crc8(b.data(), 8, 0x07, 0x76) != b[8]) return kRejectIntegrity;
        Record o = rec("Kia");
        o.add("id", hexNumber(field(m, 20, 32), 8)).add("unknown1", hexNumber(field(m, 0, 4), 2))
            .add("unknown2", hexNumber(field(m, 56, 8), 3)).add("pressure_PSI", field(m, 4, 8) / 5.0)
            .add("temperature_C", field(m, 12, 8) - 50.0).add("raw", hexBytes(b, 0, 9)).add("mic", "CRC");
        return one(sink, o);
    });
}

int mercedes(BitRows& rows, const RecordSink& sink) {
    if (rows.size() != 1) return kRejectLength;
    return eachSync(rows, 0x002, 12, false, [&](const Row& r, unsigned p) -> int {
        if (r.size() < p + 12 + 80) return kRejectLength;
        const Bytes b = r.extract(p + 12, 80);
        if (b[0] != 0x83 && b[0] != 0xa3) return kRejectNotMine;
        if (crc8(b.data(), 9, 0x2f, 0xaa) != b[9]) return kRejectIntegrity;
        Record o = rec("MercedesBenz-Sprinter");
        o.add("id", hexNumber(be32(b, 1), 8)).add("pressure_PSI", b[5] / 2.75).add("temperature_C", b[6] - 51.0)
            .add("counter", b[7] & 0x1f).add("flags1", b[7] >> 5).add("flags2", (int)b[8]).add("mic", "CRC");
        return one(sink, o);
    });
}

int nissan(BitRows& rows, const RecordSink& sink) {
    // the sync is f5555555e, 36 bits: the search takes its last 32, the first nibble is checked here
    return eachSync(rows, 0x5555555e, 32, false, [&](const Row& r, unsigned p) -> int {
        if (p < 4 || field(r, p - 4, 4) != 0xf) return kRejectNotMine;
        Row m;
        if (!manchester(r, p + 32, 37, m)) return kRejectLength;
        m.invert();
        const Bytes b = m.extract(0, 37);
        unsigned s = 0;
        for (int i = 0; i < 4; i++) s += (b[i] >> 7) + (b[i] >> 5) + (b[i] >> 3) + (b[i] >> 1) + ((2u * b[i]) & 0xff);
        s += (b[4] >> 7) + (b[4] >> 5) + (b[4] >> 3);
        if ((s & 3) != 3) return kRejectIntegrity;
        Record o = rec("Nissan");
        o.add("id", hexNumber(field(m, 3, 24), 6)).add("mode", field(m, 0, 3)).add("pressure_PSI", field(m, 27, 8) / 4.0 - 3.0)
            .add("unknown", field(m, 35, 2)).add("mic", "CHECKSUM");
        return one(sink, o);
    });
}

int pmv107j(BitRows& rows, const RecordSink& sink) {
    return eachSync(rows, 0x3e, 6, false, [&](const Row& r, unsigned p) -> int {
        Row m;
        if (!diffManchester(r, p + 6, 67, m)) return kRejectLength;
        const uint32_t press = field(m, 34, 8);
        if ((press ^ 0xff) != field(m, 42, 8)) return kRejectIntegrity;
        Row padded;
        padded.pushBits(0, 6);
        for (unsigned i = 0; i < 58; i++) padded.push(m.bit(i));
        const Bytes b = padded.extract(0, 64);
        if (crc8(b.data(), 8, 0x13, 0) != field(m, 58, 8)) return kRejectIntegrity;
        Record o = rec("PMV-107J");
        o.add("id", hexNumber(field(m, 0, 28), 8)).add("status", field(m, 28, 6)).add("battery_ok", m.bit(28) ? 0 : 1)
            .add("counter", field(m, 29, 2)).add("rapid_change", m.bit(32)).add("failed", m.bit(33) ? "FAIL" : "OK")
            .add("pressure_kPa", ((int)press - 40) * 2.48).add("temperature_C", field(m, 50, 8) - 40.0).add("mic", "CRC");
        return one(sink, o);
    });
}

int porsche(BitRows& rows, const RecordSink& sink) {
    return eachSync(rows, 0x33332, 20, false, [&](const Row& r, unsigned p) -> int {
        Row m;
        if (!diffManchester(r, p + 20, 80, m)) return kRejectLength;
        const Bytes b = m.extract(0, 80);
        if (crc16(b.data(), 8, 0x1021, 0xffff) != (b[8] << 8 | b[9])) return kRejectIntegrity;
        Record o = rec("Porsche");
        o.add("id", hexNumber(be32(b, 0), 8)).add("pressure_kPa", (double)(b[4] * 5 / 2 - 100)).add("temperature_C", b[5] - 40.0)
            .add("flags", b[6] << 8 | b[7]).add("mic", "CRC");
        return one(sink, o);
    });
}

// the two Renault families share their framing; take gets the nine bytes
template <class Take>
int renaultFrame(BitRows& rows, Take take) {
    return eachSync(rows, 0xaaa9, 16, true, [&](const Row& r, unsigned p) -> int {
        Row m;
        if (r.size() < p + 160 || !manchester(r, p + 16, 72, m)) return kRejectLength;
        return take(m.extract(0, 72));
    });
}

int renault(BitRows& rows, const RecordSink& sink) {
    return renaultFrame(rows, [&](const Bytes& b) -> int {
        if (crc8(b.data(), 8, 0x07, 0) != b[8]) return kRejectIntegrity;
        Record o = rec("Renault");
        o.add("id", hexNumber((uint32_t)b[5] << 16 | b[4] << 8 | b[3], 6)).add("flags", hexNumber(b[0] >> 2, 2))
            .add("pressure_kPa", ((b[0] & 3) << 8 | b[1]) * 0.75).add("temperature_C", b[2] - 30.0).add("mic", "CRC");
        return one(sink, o);
    });
}

int renault0435r(BitRows& rows, const RecordSink& sink) {
    return renaultFrame(rows, [&](const Bytes& b) -> int {
        if (xorBytes(b.data(), 9)) return kRejectIntegrity;
        const int hasTick = b[8] >> 7, count = b[8] & 0x7f;
        if (b[8] && !(hasTick && count <= 30)) return kRejectContent;
        Record o = rec("Renault-0435R");
        o.add("id", hexBytes(b, 0, 3)).add("flags", hexNumber(b[3], 2)).add("pressure_kPa", b[4] / 0.75)
            .add("temperature_C", b[5] - 50.0).add("centrifugal_acc", b[6] * 5.0).add("mic", "CHECKSUM").add("has_tick", hasTick)
            .add("tick", hasTick ? count : count - 128);
        return one(sink, o);
    });
}

}  // namespace

std::vector<DecoderEntry> batch11() {
    return {{90, renault}, {110, pmv107j}, {203, porsche}, {212, renault0435r}, {226, kia},
            {248, nissan}, {362, jansite}, {365, mercedes}, {380, jeep}};
}

}  // namespace dect2::subghz
