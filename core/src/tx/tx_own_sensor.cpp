// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Own content of sensors, meters, data platforms and TETRA text messages
#include "tx_own.h"
#include "dect2/ant/ant_gen.h"
#include "dect2/ant/ant_rx.h"
#include "dect2/goesdcs/goesdcs_gen.h"
#include "dect2/goesdcs/goesdcs_proto.h"
#include "dect2/ism/ism_gen.h"
#include "dect2/ism/ism_rx.h"
#include "dect2/tetra/tetra_gen.h"
#include "dect2/tetra/tetra_sds.h"
#include "dect2/wmbus/wmbus_gen.h"
#include "dect2/wmbus/wmbus_live.h"
#include <algorithm>
#include <cmath>

namespace dect2::txown {
namespace {

TxParamDef shownWhen(TxParamDef d, const char* when) { d.when = when; return d; }

// ---- ISM weather sensor
void ismRows(std::vector<TxParamDef>& v) {
    v.push_back(choice("ism.send", "What is sent", "The built-in scene of many devices, or one weather sensor with your values.", 0, {"Built-in scene", "Own sensor"}, {0, 1}, 1));
    v.push_back(shownWhen(choice("ism.proto", "Sensor type", "Which weather sensor is imitated.", 0, {"Nexus", "LaCrosse TX141TH", "Acurite tower"},
                                 {(double)IsmTx::Nexus, (double)IsmTx::Tx141th, (double)IsmTx::AcuriteTower}, 1), "ism.send=1"));
    v.push_back(shownWhen(number("ism.id", "Sensor ID", "The number the receiver knows the sensor by.", "", 42, 0, 255, "%.0f", 201), "ism.send=1"));
    v.push_back(shownWhen(number("ism.temp", "Temperature", "The temperature the sensor reports.", "°C", 21.5, -40, 60, "%.1f", -7.5), "ism.send=1"));
    v.push_back(shownWhen(number("ism.hum", "Humidity", "The relative humidity the sensor reports.", "%", 50, 1, 99, "%.0f", 83), "ism.send=1"));
}
std::unique_ptr<ModeSynth> ismMake(const TxRequest& r, const SynthConfig& s, double rate, std::string&) {
    if (r.o("ism.send", 0) < 0.5) return nullptr;
    IsmGenConfig c;
    c.rate = rate; c.dialOffsetHz = -ismTuning().tuneOffsetHz; c.cfoHz = s.cfoHz; c.snrDb = s.snrDb;
    IsmGenDevice d;
    d.proto = (IsmTx)(int)r.o("ism.proto", (double)IsmTx::Nexus);
    if (d.proto != IsmTx::Tx141th && d.proto != IsmTx::AcuriteTower) d.proto = IsmTx::Nexus;
    d.phase = 0.05; d.period = 5;
    d.own.on = true;
    d.own.id = std::clamp((int)std::lround(r.o("ism.id", 42)), 0, 255);
    d.own.tempC = std::clamp(r.o("ism.temp", 21.5), -40.0, 60.0);
    d.own.humidity = std::clamp((int)std::lround(r.o("ism.hum", 50)), 1, 99);
    c.devs = {d};
    return wrap<IsmGenerator>(c, rate);
}

// ---- Wireless M-Bus meter
void wmbusRows(std::vector<TxParamDef>& v) {
    v.push_back(choice("wmbus.send", "What is sent", "The built-in meters, or one meter of your own (mode T1, not encrypted).", 0,
                       {"Built-in scene", "Own water meter", "Own heat meter", "Own electricity meter", "Own gas meter"}, {0, 1, 2, 3, 4}, 1));
    v.push_back(shownWhen(number("wmbus.id", "Meter ID", "The meter's number, up to 8 digits.", "", 12345678, 0, 99999999, "%.0f", 87654321), "wmbus.send=1|2|3|4"));
    v.push_back(shownWhen(number("wmbus.value", "Reading", "The meter reading: m3 for water and gas, kWh for heat and electricity.", "", 123.456, 0, 99999, "%.3f", 4567.8),
                          "wmbus.send=1|2|3|4"));
}
std::unique_ptr<ModeSynth> wmbusMake(const TxRequest& r, const SynthConfig& s, double rate, std::string&) {
    const int kind = (int)r.o("wmbus.send", 0);
    if (kind < 1 || kind > 4) return nullptr;
    const uint32_t id = (uint32_t)std::clamp(std::llround(r.o("wmbus.id", 12345678)), 0LL, 99999999LL);
    const double value = std::clamp(r.o("wmbus.value", 123.456), 0.0, 99999.0);
    static const uint8_t type[4] = {0x07, 0x04, 0x02, 0x03};       // water, heat, electricity, gas
    static const uint8_t vif[4] = {0x13, 0x05, 0x03, 0x13};        // litres, 100 Wh, Wh, litres
    static const double scale[4] = {1000, 10, 1000, 1000};
    static const char* const maker[4] = {"KAM", "ELV", "EMH", "GWF"};   // those of the built-in scene's water, heat, electricity and gas meters
    const uint8_t t = type[kind - 1], unit = vif[kind - 1];
    const uint64_t count = (uint64_t)std::llround(value * scale[kind - 1]);
    WmbusGenConfig c;
    c.rate = rate; c.centreHz = wmbusTuning().defMhz * 1e6; c.cfoHz = s.cfoHz; c.snrDb = s.snrDb; c.gapSec = 2;
    const uint16_t mfr = wmbus::mfrStringToCode(maker[kind - 1]);
    c.own = [id, t, unit, count, mfr](uint32_t n) {
        std::vector<uint8_t> b = {0x44};                           // C: SND-NR
        auto bcd = [&b](uint64_t x) { for (int i = 0; i < 4; i++) { b.push_back((uint8_t)(((x / 10) % 10) << 4 | (x % 10))); x /= 100; } };
        b.push_back((uint8_t)mfr); b.push_back((uint8_t)(mfr >> 8));
        bcd(id);
        b.insert(b.end(), {0x01, t, 0x7A, (uint8_t)n, 0x00, 0x00, 0x00, 0x0C, unit});   // version, type, short header (not encrypted), one 8 digit record
        bcd(count);
        return wmbus::buildFrame(b, false);
    };
    return wrap<WmbusGenerator>(c, rate);
}

// ---- ANT+ sensor
void antRows(std::vector<TxParamDef>& v) {
    v.push_back(choice("ant.send", "What is sent", "The built-in sensors, or one sensor of your own.", 0, {"Built-in scene", "Own heart rate strap", "Own temperature sensor"}, {0, 1, 2}, 1));
    v.push_back(shownWhen(number("ant.device", "Device number", "The number the receiver knows the sensor by.", "", 4242, 1, 65535, "%.0f", 31337), "ant.send=1|2"));
    v.push_back(shownWhen(number("ant.hr", "Heart rate", "The beats a minute the strap reports.", "bpm", 72, 30, 240, "%.0f", 151), "ant.send=1"));
    v.push_back(shownWhen(number("ant.temp", "Temperature", "The temperature the sensor reports.", "°C", 21.5, -40, 100, "%.2f", -7.25), "ant.send=2"));
}
std::unique_ptr<ModeSynth> antMake(const TxRequest& r, const SynthConfig& s, double rate, std::string&) {
    const int kind = (int)r.o("ant.send", 0);
    if (kind != 1 && kind != 2) return nullptr;
    AntGenConfig c;
    c.rate = rate; c.dialOffsetHz = -antTuning().tuneOffsetHz; c.cfoHz = s.cfoHz; c.snrDb = s.snrDb;
    AntGenSensor x;
    x.deviceNumber = (uint16_t)std::clamp((int)std::lround(r.o("ant.device", 4242)), 1, 65535);
    if (kind == 1) { x.heartRate = std::clamp((int)std::lround(r.o("ant.hr", 72)), 30, 240); x.sweep = false; }
    else { x.type = ant::Environment; x.periodSec = 0.25; x.temperatureC = std::clamp(r.o("ant.temp", 21.5), -40.0, 100.0); }
    c.sensors = {x};
    return wrap<AntGenerator>(c, rate);
}

// ---- GOES DCS platform
void goesRows(std::vector<TxParamDef>& v) {
    v.push_back(text("goesdcs.text", "Report text", "What your platform reports (plain ASCII), under a made-up test address. Empty: the built-in platforms.", TxPField::Text));
    v.back().meta = "after the carrier and preamble, seconds into the signal; tests/tx/test_tx_own_sensor.cpp receives it";
}
std::unique_ptr<ModeSynth> goesMake(const TxRequest& r, const SynthConfig& s, double rate, std::string& err) {
    if (r.text.empty()) return nullptr;
    const std::string& body = r.text;
    for (unsigned char ch : body) if (ch >= 0x7F || (ch < 0x20 && ch != '\r' && ch != '\n')) { err = "DCS carries plain ASCII only: remove accented letters and symbols."; return nullptr; }
    if (body.size() > 500) { err = "The report is too long: 500 characters at most."; return nullptr; }
    GoesDcsGenConfig c;
    c.rate = rate; c.snrDb = s.snrDb;
    GoesDcsGenTx t;   // 300 bit/s on channel 100, as the built-in scene's middle platform
    t.address21 = 0x1A2B3;   // made up: never a real platform's
    t.startSec = 0.1;
    t.edge = 0.8;            // phase jumps put -40 dB far outside the 3 kHz channel, this -62 dB
    t.data.assign(body.begin(), body.end());
    t.repeatSec = 2 + t.carrierSec + (double)body.size() * 8 / 300 + 2;
    t.extraHz = s.cfoHz;
    c.tx = {t};
    return wrap<GoesDcsGenerator>(c, rate);
}

// ---- TETRA text message
void tetraRows(std::vector<TxParamDef>& v) {
    v.push_back(text("tetra.text", "Text message", "An SDS message sent in the test cell, 100 characters at most. Empty: the built-in cells.", TxPField::Text));
}
// UTF-8 to ISO 8859-1; false: a character outside it
bool latin1(const std::string& s, std::string& out) {
    out.clear();
    for (size_t i = 0; i < s.size(); i++) {
        const unsigned char c = (unsigned char)s[i];
        if (c < 0x80) out.push_back((char)c);
        else if ((c == 0xC2 || c == 0xC3) && i + 1 < s.size() && ((unsigned char)s[i + 1] & 0xC0) == 0x80)
            out.push_back((char)(((c & 3) << 6) | ((unsigned char)s[++i] & 0x3F)));
        else return false;
    }
    return true;
}
std::unique_ptr<ModeSynth> tetraMake(const TxRequest& r, const SynthConfig& s, double rate, std::string& err) {
    if (r.text.empty()) return nullptr;
    std::string msg;
    if (!latin1(r.text, msg)) { err = "This TETRA message can only carry Western European letters (ISO 8859-1)."; return nullptr; }
    if (msg.size() > 100) { err = "The message is too long: 100 characters at most."; return nullptr; }
    constexpr int from = 1000001;   // a fixed test number; the message goes to everybody
    TetraCellCfg c = tetraTestCell(1, 1);   // the clear cell, on the carrier of the default scene
    const TetraCellCfg first = tetraTestCell(0, 0);
    c.si.mainCarrier = first.si.mainCarrier; c.si.offset = first.si.offset; c.amp = first.amp;
    c.startSlot = 8;   // frame 3, timeslot 1: the message goes out at once
    constexpr size_t kOne = 18, kPart = 11;   // characters that fit one slot (215 bits for the SDS PDU), whole and as a part of a long message
    if (msg.size() <= kOne) c.sds = {tetra::buildSdsText(from, msg)};
    else {
        std::vector<std::vector<uint8_t>> parts;
        for (size_t i = 0; i < msg.size(); i += kPart) parts.emplace_back(msg.begin() + i, msg.begin() + std::min(msg.size(), i + kPart));
        c.sds = tetra::buildSdsUdhText(from, 1, 1, 1, parts);
    }
    return makeTetraCellSynth(c, s, rate);
}

const Mode kModes[] = {
    {"ism", ismRows, ismMake},
    {"wmbus", wmbusRows, wmbusMake},
    {"ant", antRows, antMake},
    {"goesdcs", goesRows, goesMake},
    {"tetra", tetraRows, tetraMake},
};
} // namespace

Table sensorModes() { return {kModes, sizeof kModes / sizeof kModes[0]}; }

} // namespace dect2::txown
