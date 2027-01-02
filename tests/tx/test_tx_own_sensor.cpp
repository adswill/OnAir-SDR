// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Own sensor values and messages (core/src/tx/tx_own_sensor.cpp): made into samples by the transmitter and read back by the mode's own receiver.
// Everything is generated into memory; NOTHING is transmitted.
#include "dect2/tx/tx.h"
#include "dect2/ant/ant_rx.h"
#include "dect2/ant/ant_tel.h"
#include "dect2/goesdcs/goesdcs_live.h"
#include "dect2/goesdcs/goesdcs_proto.h"
#include "dect2/goesdcs/goesdcs_tel.h"
#include "dect2/ism/ism_gen.h"
#include "dect2/ism/ism_rx.h"
#include "dect2/ism/ism_tel.h"
#include "dect2/tetra/tetra_rx.h"
#include "dect2/tetra/tetra_tel.h"
#include "dect2/wmbus/wmbus_live.h"
#include "dect2/wmbus/wmbus_tel.h"
#include <cmath>
#include <cstdio>
#include <functional>
#include <chrono>
#include <string>
#include <thread>
#include <vector>
using namespace dect2;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); fflush(stdout); fails++; } } while (0)

// The request's signal through receiver R for up to `secs` seconds, until done(telemetry)
template <class R, class T>
static T receive(const TxRequest& r, double rate, double tuneOffsetHz, double secs, const std::function<bool(const T&)>& done) {
    T res;
    std::string err;
    auto g = makeTxGenerator(*txModeById(r.modeId), r, rate, err);
    if (!g) { printf("%s: no generator: %s\n", r.modeId.c_str(), err.c_str()); return res; }
    R rx;
    rx.configure(rate);
    rx.setSignalOffset(-tuneOffsetHz);
    std::vector<cf32> x(65536);
    uint64_t seq = 0;
    size_t until = 0;
    for (size_t n = 0; n < (size_t)(secs * rate); n += x.size()) {
        g->generate(x.data(), x.size());
        rx.feed(x.data(), x.size());
        if constexpr (requires { rx.busy(); }) while (rx.busy()) std::this_thread::sleep_for(std::chrono::milliseconds(2));   // it decodes on a thread of its own, and skips what comes faster
        if (n < until) continue;
        until = n + (size_t)(rate / 2);
        T t;
        if (rx.telemetry(t, seq)) { seq = t.seq; res = std::move(t); if (done(res)) break; }
    }
    return res;
}
static TxRequest request(const char* id) { TxRequest r; r.modeId = id; r.synth.snrDb = 99; return r; }

static double field(const IsmDevice& d, const char* name) {
    for (const auto& f : d.fields) if (f.name == name) return f.value;
    return -1000;
}

static void ism() {
    const char* model[3] = {"Nexus-TH", "LaCrosse-TX141THBv2", "Acurite-Tower"};
    const char* shown[3] = {"201", "c9", "201"};   // this receiver gives a LaCrosse ID in hex, as rtl_433 does
    const IsmTx proto[3] = {IsmTx::Nexus, IsmTx::Tx141th, IsmTx::AcuriteTower};
    for (int i = 0; i < 3; i++) {
        TxRequest r = request("ism");
        r.opt["ism.send"] = 1; r.opt["ism.proto"] = (double)proto[i]; r.opt["ism.id"] = 201; r.opt["ism.temp"] = -7.5; r.opt["ism.hum"] = 83;
        const auto t = receive<IsmReceiver, IsmTelemetry>(r, 1e6, ismTuning().tuneOffsetHz, 12, [](const IsmTelemetry& t) { return !t.devices.empty(); });
        CHECK(t.devices.size() == 1, "ISM %s: %zu devices", model[i], t.devices.size());
        if (t.devices.empty()) continue;
        const IsmDevice& d = t.devices[0];
        CHECK(d.model == model[i] && d.id == shown[i], "ISM: %s %s", d.model.c_str(), d.id.c_str());
        CHECK(std::fabs(field(d, "Temperature") + 7.5) < 0.05 && std::fabs(field(d, "Humidity") - 83) < 0.5, "ISM %s: %g C, %g %%", model[i], field(d, "Temperature"), field(d, "Humidity"));
    }
}

static void wmbusMeters() {
    for (int kind = 1; kind <= 4; kind++) {
        TxRequest r = request("wmbus");
        r.opt["wmbus.send"] = kind; r.opt["wmbus.id"] = 87654321; r.opt["wmbus.value"] = 4567.8;
        const auto t = receive<WmbusLiveReceiver, WmbusTelemetry>(r, 2e6, wmbusTuning().tuneOffsetHz, 8, [](const WmbusTelemetry& t) { return !t.devices.empty(); });
        CHECK(!t.devices.empty(), "wM-Bus kind %d: nothing received", kind);
        if (t.devices.empty()) continue;
        const WmbusDevice& d = t.devices[0];
        CHECK(d.id == "87654321", "wM-Bus: meter %s", d.id.c_str());
        const char* want[4] = {"4567.800 m3", "4567800 Wh", "4567800 Wh", "4567.800 m3"};   // water, heat, electricity, gas
        CHECK(!d.records.empty() && d.records[0].value == want[kind - 1], "wM-Bus kind %d: %s", kind, d.records.empty() ? "no record" : d.records[0].value.c_str());
    }
}

static void antSensors() {
    for (int kind = 1; kind <= 2; kind++) {
        TxRequest r = request("ant");
        r.opt["ant.send"] = kind; r.opt["ant.device"] = 31337; r.opt["ant.hr"] = 151; r.opt["ant.temp"] = -7.25;
        const auto t = receive<AntReceiver, AntTelemetry>(r, 4e6, antTuning().tuneOffsetHz, 4, [](const AntTelemetry& t) { return !t.devices.empty(); });
        CHECK(t.devices.size() == 1, "ANT+ kind %d: %zu sensors", kind, t.devices.size());
        if (t.devices.empty()) continue;
        const AntDevice& d = t.devices[0];
        CHECK(d.deviceNumber == 31337, "ANT+: device %d", d.deviceNumber);
        if (kind == 1) CHECK(d.heartRate == 151, "ANT+: %d bpm", d.heartRate);
        else CHECK(std::fabs(d.temperatureC + 7.25) < 0.005, "ANT+: %g C", d.temperatureC);
    }
}

static void goesDcs() {
    TxRequest r = request("goesdcs");
    r.text = "MY OWN PLATFORM 12.34";
    const uint32_t address = dcs::addressWord(0x1A2B3);
    const auto t = receive<GoesDcsReceiver, DcsTelemetry>(r, 1e6, 0, 14, [](const DcsTelemetry& t) { return !t.messages.empty(); });
    CHECK(!t.messages.empty(), "DCS: nothing received");
    if (!t.messages.empty()) CHECK(t.messages[0].address == address && t.messages[0].text.find(r.text) != std::string::npos, "DCS: %08X '%s'", (unsigned)t.messages[0].address, t.messages[0].text.c_str());
}

// The message as the receiver lists it: a short one is one entry, a long one an entry per part, "[part 2 of 4] ..." (it does not join them)
static std::string tetraText(const TetraTelemetry& t) {
    std::vector<std::string> parts;
    for (const auto& m : t.sds) {
        if (m.fromIssi != 1000001 || m.toAddr != 0xFFFFFF) continue;
        int seq = 0, count = 0, at = 0;
        if (sscanf(m.text.c_str(), "[part %d of %d]%n", &seq, &count, &at) < 2 || !at) return m.text;
        parts.resize((size_t)count);
        if (seq >= 1 && seq <= count) parts[(size_t)seq - 1] = m.text.substr((size_t)at + 1);
    }
    std::string all;
    for (const auto& p : parts) { if (p.empty()) return ""; all += p; }
    return all;
}

static void tetraMessage() {
    for (const std::string text : {"HELLO OWN TETRA", "A LONG MESSAGE OF MY OWN, SENT IN SEVERAL PARTS 73"}) {
        TxRequest r = request("tetra");
        r.text = text;
        const auto t = receive<TetraReceiver, TetraTelemetry>(r, 500e3, tetraTuning().tuneOffsetHz, 12, [&](const TetraTelemetry& t) { return tetraText(t) == text; });
        CHECK(tetraText(t) == text, "TETRA: sent '%s', got '%s' (%zu entries)", text.c_str(), tetraText(t).c_str(), t.sds.size());
    }
}

int main(int argc, char** argv) {
    const std::string only = argc > 1 ? argv[1] : "";
    const std::pair<const char*, void (*)()> all[] = {{"ism", ism}, {"wmbus", wmbusMeters}, {"ant", antSensors}, {"goesdcs", goesDcs}, {"tetra", tetraMessage}};
    for (const auto& [name, run] : all) if (only.empty() || only == name) run();
    printf("%s\n", fails ? "FAILED" : "all ok");
    return fails ? 1 : 0;
}
