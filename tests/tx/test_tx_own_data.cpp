// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Own packets (core/src/tx/tx_own_data.cpp): what the user typed is made into samples by the transmitter and read back by the mode's own receiver.
// Everything is generated into memory; NOTHING is transmitted.
#include "dect2/tx/tx.h"
#include "dect2/zwave/zwave_proto.h"
#include "dect2/espnow/espnow_rx.h"
#include "dect2/espnow/espnow_tel.h"
#include "dect2/nrf24/nrf24_rx.h"
#include "dect2/nrf24/nrf24_tel.h"
#include "dect2/ble/ble_rx.h"
#include "dect2/ble/ble_tel.h"
#include "dect2/wifi/wifi_rx.h"
#include "dect2/wifi/wifi_tel.h"
#include "dect2/sigfox/sigfox_rx.h"
#include "dect2/sigfox/sigfox_tel.h"
#include "dect2/zigbee/zigbee_rx.h"
#include "dect2/zigbee/zigbee_tel.h"
#include "dect2/zwave/zwave_rx.h"
#include "dect2/zwave/zwave_tel.h"
#include <algorithm>
#include <cctype>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>
using namespace dect2;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); fflush(stdout); fails++; } } while (0)

// The request's signal through receiver R for up to `secs` seconds, until ok(telemetry); false: never
template <class R, class T>
static bool receive(const char* id, const std::vector<std::pair<const char*, const char*>>& typed, double rate, double tuneOffsetHz, double secs,
                    const std::function<bool(const T&)>& ok) {
    TxRequest r;
    r.modeId = id; r.synth.snrDb = 99;
    for (const auto& kv : typed) r.texts[kv.first] = kv.second;
    std::string err;
    auto g = makeTxGenerator(*txModeById(id), r, rate, err);
    if (!g) { printf("%s: no generator: %s\n", id, err.c_str()); return false; }
    rate = g->sampleRate();
    R rx;
    rx.configure(rate);
    rx.setSignalOffset(-tuneOffsetHz);
    if constexpr (requires { rx.setCenterHz(0.0); }) { if (std::string(id) == "zwave") rx.setCenterHz(zwave::regions()[0].centreMhz * 1e6); }
    std::vector<cf32> x(65536);
    uint64_t seq = 0;
    for (size_t n = 0; n < (size_t)(secs * rate); n += x.size()) {
        g->generate(x.data(), x.size());
        rx.feed(x.data(), x.size());
        T t;
        if (rx.telemetry(t, seq)) { seq = t.seq; if (ok(t)) return true; }
    }
    return false;
}
static std::string up(std::string s) { for (char& c : s) c = (char)std::toupper((unsigned char)c); return s; }
static bool has(const std::string& s, const char* part) { return up(s).find(up(part)) != std::string::npos; }
static std::vector<uint8_t> bytes(const std::string& s) { return {s.begin(), s.end()}; }

static void t_espnow() {
    CHECK((receive<EspnowReceiver, EspnowTelemetry>("espnow", {{"espnow.text", "my own message 73"}}, 20e6, 0, 3, [](const EspnowTelemetry& t) {
        for (const auto& m : t.log) if (m.payload == bytes("my own message 73")) return true;
        return false; })), "ESP-NOW: the typed message did not arrive");
}
static void t_nrf24() {
    CHECK((receive<Nrf24Receiver, Nrf24Telemetry>("nrf24", {{"nrf24.data", "KEYED TEXT"}}, 8e6, nrf24Tuning().tuneOffsetHz, 3, [](const Nrf24Telemetry& t) {
        for (const auto& f : t.frames) if (has(f.address, "A1") && has(f.address, "E5") && has(f.text, "KEYED TEXT")) return true;
        return false; })), "nRF24: the typed payload did not arrive");
}
static void t_ble() {
    CHECK((receive<BleReceiver, BleTelemetry>("ble", {{"ble.name", "My own beacon"}}, 4e6, bleTuning().tuneOffsetHz, 3, [](const BleTelemetry& t) {
        for (const auto& d : t.devices) if (has(d.addr, "C0:11:22:33:44:55") && d.name == "My own beacon") return true;
        return false; })), "BLE: the typed name did not arrive");
}
static void t_wifi() {
    CHECK((receive<WifiReceiver, WifiTelemetry>("wifi", {{"wifi.ssid", "My own network"}}, 20e6, 0, 3, [](const WifiTelemetry& t) {
        for (const auto& a : t.aps) if (has(a.bssid, "02:00:00:00:00:01") && a.ssid == "My own network") return true;
        return false; })), "Wi-Fi: the typed network did not arrive");
}
static void t_sigfox() {
    CHECK((receive<SigfoxReceiver, SigfoxModeTelemetry>("sigfox", {{"sigfox.data", "CA FE 01"}}, 500e3, sigfoxTuning().tuneOffsetHz, 20, [](const SigfoxModeTelemetry& t) {
        for (const auto& m : t.sf.messages) if (has(m.id, "C0FFEE") && has(m.payload, "CA") && has(m.payload, "FE")) return true;
        return false; })), "Sigfox: the typed message did not arrive");
}
static void t_zigbee() {
    CHECK((receive<ZigbeeReceiver, ZigbeeTelemetry>("zigbee", {{"zigbee.data", "KEYED TEXT"}}, 4e6, zigbeeTuning().tuneOffsetHz, 3, [](const ZigbeeTelemetry& t) {
        for (const auto& f : t.log) if (f.pan == 0xBEEF && has(f.src, "1234") && has(f.dst, "5678") && f.fcsOk) return true;
        return false; })), "Zigbee: the typed frame did not arrive");
}
static void t_zwave() {
    CHECK((receive<ZwaveReceiver, ZwaveTelemetry>("zwave", {{"zwave.data", "25 01 00"}}, 2e6, 0, 5, [](const ZwaveTelemetry& t) {
        for (const auto& f : t.log) if (has(f.home, "C0FFEE01") && has(f.hex, "25")) return true;
        return false; })), "Z-Wave: the typed command did not arrive");
}

int main() {
    t_espnow();
    t_nrf24();
    t_ble();
    t_wifi();
    t_sigfox();
    t_zigbee();
    t_zwave();
    printf("%s\n", fails ? "FAILED" : "all ok");
    return fails ? 1 : 0;
}
