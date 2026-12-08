// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Records and the protocol registry of the sub-GHz engine.
#include "dect2/sensors/subghz.h"
#include "../common/test_util.h"
using namespace dect2::subghz;

int main() {
    Record r;
    r.add("model", "Nexus-TH").add("id", 106).add("temperature_C", 21.4).addIf(false, "humidity", 47);
    Value a = Value::array();
    a.push(1).push("x\"\n");
    Value o;
    o.add("len", 4);
    a.push(o);
    r.add("rows", a);
    CHECK(r.json() == "{\"model\":\"Nexus-TH\",\"id\":106,\"temperature_C\":21.400,\"rows\":[1,\"x\\\"\\n\",{\"len\":4}]}", "json %s", r.json().c_str());
    CHECK(r.get("id") && r.get("id")->i == 106 && !r.get("humidity"), "get");

    CHECK(protocolCount() == 386, "count %zu", protocolCount());
    size_t listed = 0, onByDefault = 0, hidden = 0;
    for (size_t i = 0; i < protocolCount(); i++) {
        const Device& d = protocol(i);
        CHECK(d.num == i + 1, "number at %zu", i);
        CHECK(!d.name.empty(), "name %u", d.num);
        if (d.state == DefaultState::Hidden) { hidden++; CHECK(d.name == "Template decoder", "hidden %u", d.num); }
        else listed++;
        onByDefault += d.state == DefaultState::On;
    }
    CHECK(hidden == 6 && listed > 250 && onByDefault > 200, "hidden %zu listed %zu on %zu", hidden, listed, onByDefault);
    CHECK(protocol(0).name == "Silvercrest Remote Control" && protocol(2).priority == 10 && protocol(3).timing.toleranceUs == 200, "rows");
    CHECK(protocol(385).coding == Coding::FskPcm && protocol(385).timing.shortUs == 366, "last row");

    DeviceSet s, other;
    CHECK(s.enabled(1) && !s.enabled(5) && !s.enabled(6) && !s.enabled(0) && !s.enabled(1000), "defaults");
    s.setEnabled(5, true);
    s.setEnabled(6, true);
    s.setEnabled(1, false);
    CHECK(!s.enabled(5) && s.enabled(6) && !s.enabled(1) && other.enabled(1) && !other.enabled(6), "own switches, hidden stays off");
    s.select({2, 5, 7});
    CHECK(s.enabled(2) && !s.enabled(5) && s.enabled(7) && !s.enabled(3), "select");
    s.enableAll(true);
    CHECK(s.enabled(6) && !s.enabled(9), "all");
    s.resetToDefaults();
    CHECK(!s.enabled(6) && s.enabled(1), "reset");

    // offline rows go to custom decoders whatever their coding, and rejections are counted
    Device d;
    d.name = "probe";
    d.coding = Coding::FskPcm;
    d.decode = [](BitRows& rows, const RecordSink& sink) {
        if (rows[0].size() != 8) return (int)kRejectLength;
        Record rec;
        rec.add("data", rows[0].hex());
        rows[0].invert();
        sink(rec);
        return 1;
    };
    s.addCustom(d);
    BitRows rows;
    BitRows::parse("a5", rows);
    std::string got;
    CHECK(s.decodeRows(rows, [&](const Record& rec) { got = rec.json(); }) == 1 && got == "{\"data\":\"a5\"}", "decode %s", got.c_str());
    BitRows::parse("a", rows);
    CHECK(s.decodeRows(rows, [](const Record&) {}) == 0, "reject");
    const DeviceStats st = s.customStats(0);
    CHECK(st.tries == 2 && st.successes == 1 && st.records == 1 && st.badLength == 1, "stats");

    return testSummary("sensors_sg_records");
}
