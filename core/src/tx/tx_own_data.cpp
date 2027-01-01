// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Own packets: the user's message in the modes that carry data. The addresses are fixed, made-up ones: never those of somebody's device.
#include "tx_own.h"
#include "dect2/ble/ble_gen.h"
#include "dect2/ble/ble_proto.h"
#include "dect2/ble/ble_rx.h"
#include "dect2/engine/mode_tuning.h"
#include "dect2/espnow/espnow_proto.h"
#include "dect2/nrf24/nrf24_gen.h"
#include "dect2/nrf24/nrf24_rx.h"
#include "dect2/sigfox/sigfox_gen.h"
#include "dect2/wifi/wifi_chan.h"
#include "dect2/wifi/wifi_gen.h"
#include "dect2/wifi/wifi_proto.h"
#include "dect2/zigbee/zigbee_gen.h"
#include "dect2/zigbee/zigbee_proto.h"
#include "dect2/zigbee/zigbee_rx.h"
#include "dect2/zwave/zwave_gen.h"
#include "dect2/zwave/zwave_rx.h"
#include <algorithm>

namespace dect2::txown {
namespace {

using Bytes = std::vector<uint8_t>;

std::string typed(const TxRequest& r, const char* key) {
    const auto it = r.texts.find(key);
    return it == r.texts.end() ? std::string() : it->second;
}
// Data: hex bytes, or else the text itself. false: too long.
bool data(const std::string& s, size_t max, Bytes& out, const char* what, std::string& err) {
    if (s.empty()) return true;
    if (!hexBytes(s, out)) out.assign(s.begin(), s.end());
    if (out.size() <= max) return true;
    err = std::string(what) + " is too long: at most " + std::to_string(max) + " bytes.";
    return false;
}
TxParamDef row(const char* key, const char* label, const char* help) { return text(key, label, help, TxPField::KeyedText); }

// ---- ESP-NOW
void espnowRows(std::vector<TxParamDef>& v) {
    v.push_back(row("espnow.text", "Message", "What is broadcast, repeated until Stop, from a made-up test address. Empty: the built-in test devices."));
}
std::unique_ptr<ModeSynth> espnowMake(const TxRequest& r, const SynthConfig& s, double rate, std::string& err) {
    const std::string body = typed(r, "espnow.text");
    if (body.empty()) return nullptr;
    espnow::Build b;
    if (body.size() > espnow::kMaxBodyV1) { err = "The message is too long: at most 250 bytes."; return nullptr; }
    b.body.assign(body.begin(), body.end());
    WifiGenConfig c;
    c.rate = rate; c.snrDb = s.snrDb; c.cfoHz = s.cfoHz;
    for (int i = 0; i < 16; i++) {
        b.seq = (uint16_t)i;
        WifiGenFrame f;
        f.mpdu = espnow::makeFrame(b); f.gapSec = 0.05;
        c.frames.push_back(std::move(f));
    }
    return wrap<WifiGenerator>(c, rate);
}

// ---- nRF24
void nrf24Rows(std::vector<TxParamDef>& v) {
    v.push_back(row("nrf24.data", "Payload", "Up to 32 bytes, as hex or as text, to a made-up test address. Empty: the built-in test devices."));
}
std::unique_ptr<ModeSynth> nrf24Make(const TxRequest& r, const SynthConfig& s, double rate, std::string& err) {
    const std::string pay = typed(r, "nrf24.data");
    if (pay.empty()) return nullptr;
    nrf24::Frame f;
    f.address = {0xA1, 0xB2, 0xC3, 0xD4, 0xE5};
    if (!data(pay, nrf24::kMaxPayload, f.payload, "The payload", err)) return nullptr;
    f.crcBits = s.modeOpt[1] == 1 ? 8 : 16;
    Nrf24GenConfig c;
    c.rate = rate; c.dialOffsetHz = -nrf24Tuning().tuneOffsetHz; c.cfoHz = s.cfoHz; c.ebn0Db = s.snrDb;
    const int k = s.modeOpt[0];
    c.rateKbps = k == 1 ? 2000 : k == 2 ? 250 : 1000;
    for (int i = 0; i < 4; i++) { f.pid = i; c.frames.push_back(f); }
    if (k == 3) c.rates = {1000, 2000, 250, 1000};
    return wrap<Nrf24Generator>(c, rate);
}

// ---- Bluetooth LE
void bleRows(std::vector<TxParamDef>& v) {
    v.push_back(row("ble.name", "Device name", "The name that is advertised, up to 26 bytes, from a made-up test address. Empty: the built-in test devices."));
}
std::unique_ptr<ModeSynth> bleMake(const TxRequest& r, const SynthConfig& s, double rate, std::string& err) {
    const std::string name = typed(r, "ble.name");
    if (name.empty()) return nullptr;
    if (name.size() > 26) { err = "The device name is too long: at most 26 bytes."; return nullptr; }
    const uint8_t adv[6] = {0x55, 0x44, 0x33, 0x22, 0x11, 0xC0};   // C0:11:22:33:44:55, sent lowest byte first
    const Bytes pdu = ble::makePdu(ble::AdvInd, true, ble::advPayload(adv, ble::AdBuilder().flags(0x06).name(name).b));
    BleGenConfig c;
    c.rate = rate; c.dialOffsetHz = -bleTuning().tuneOffsetHz; c.snrDb = s.snrDb; c.cfoHz = s.cfoHz;
    const int o = s.modeOpt[0];
    for (int ch = 37; ch <= 39; ch++) {
        BleGenPacket p;
        p.pdu = pdu; p.channel = o >= 1 && o <= 3 ? 36 + o : ch;
        c.pkts.push_back(std::move(p));
    }
    return wrap<BleGenerator>(c, rate);
}

// ---- Wi-Fi
void wifiRows(std::vector<TxParamDef>& v) {
    v.push_back(row("wifi.ssid", "Network name", "The SSID in the beacon, up to 32 bytes, from a made-up test address. Empty: the built-in test networks."));
}
std::unique_ptr<ModeSynth> wifiMake(const TxRequest& r, const SynthConfig& s, double rate, std::string& err) {
    const std::string ssid = typed(r, "wifi.ssid");
    if (ssid.empty()) return nullptr;
    wifi::ApSpec ap;
    if (ssid.size() > 32) { err = "The network name is too long: at most 32 bytes."; return nullptr; }
    const Bytes a = {0x02, 0x00, 0x00, 0x00, 0x00, 0x01};
    std::copy(a.begin(), a.end(), ap.bssid);
    ap.ssid = ssid;
    const int band = s.modeOpt[0] == 1 ? 1 : s.modeOpt[0] == 2 ? 2 : 0;   // 2.4 / 5 / 6 GHz, as the built-in scene
    int ch = s.modeOpt[1];
    if (band && !wifi::validChannel(band, ch)) ch = band == 1 ? 36 : 5;
    ap.band = band;
    ap.channel = band ? ch : 6;
    WifiGenConfig c;
    c.rate = rate; c.snrDb = s.snrDb; c.cfoHz = s.cfoHz;
    for (int i = 0; i < 16; i++) {
        ap.seq = (uint16_t)i; ap.tsf = (uint64_t)i * 102400;
        WifiGenFrame f;
        f.mpdu = wifi::makeBeacon(ap); f.gapSec = 0.1; f.phy = band ? 1 : 0;
        c.frames.push_back(std::move(f));
    }
    return wrap<WifiGenerator>(c, rate);
}

// ---- Sigfox
void sigfoxRows(std::vector<TxParamDef>& v) {
    v.push_back(row("sigfox.data", "Payload", "Up to 12 bytes, as hex or as text, from a made-up test device. Empty: the built-in test devices."));
    v.back().probeSec = 1.5;
}
std::unique_ptr<ModeSynth> sigfoxMake(const TxRequest& r, const SynthConfig& s, double rate, std::string& err) {
    const std::string pay = typed(r, "sigfox.data");
    if (pay.empty()) return nullptr;
    sigfox::TestDevice d{0x00C0FFEE, {}, false, false, false};
    if (!data(pay, 12, d.payload, "The payload", err)) return nullptr;
    return makeSigfoxSynthOwn(s, rate, {d});
}

// ---- Zigbee
void zigbeeRows(std::vector<TxParamDef>& v) {
    v.push_back(row("zigbee.data", "Payload", "The data of the frame, as hex or as text, up to 116 bytes, in a made-up test network. Empty: the built-in test network."));
}
std::unique_ptr<ModeSynth> zigbeeMake(const TxRequest& r, const SynthConfig& s, double rate, std::string& err) {
    const std::string pay = typed(r, "zigbee.data");
    if (pay.empty()) return nullptr;
    zigbee::MacBuild m;
    m.destPan = m.srcPan = 0xBEEF;
    m.srcShort = 0x1234;
    m.destShort = 0x5678;
    if (!data(pay, 116, m.payload, "The payload", err)) return nullptr;
    ZigbeeGenConfig c;
    c.rate = rate; c.dialOffsetHz = -zigbeeTuning().tuneOffsetHz; c.snrDb = s.snrDb; c.cfoHz = s.cfoHz;
    for (int i = 0; i < 16; i++) {
        m.seq = (uint8_t)i;
        ZigbeeGenFrame f;
        f.psdu = zigbee::buildMac(m); f.gapSec = 0.02;
        c.frames.push_back(std::move(f));
    }
    return wrap<ZigbeeGenerator>(c, rate);
}

// ---- Z-Wave
void zwaveRows(std::vector<TxParamDef>& v) {
    v.push_back(row("zwave.data", "Command", "The command bytes, in hex or as text, up to 40 bytes, in a made-up test network. Empty: the built-in test network."));
}
std::unique_ptr<ModeSynth> zwaveMake(const TxRequest& r, const SynthConfig& s, double rate, std::string& err) {
    const std::string pay = typed(r, "zwave.data");
    if (pay.empty()) return nullptr;
    if (rate < zwaveTuning().minSampleRate - 1) return nullptr;
    zwave::Frame f;
    f.src = 1; f.dst = 2; f.headerType = 1;
    if (!data(pay, 40, f.payload, "The command", err)) return nullptr;
    f.homeId = 0xC0FFEE01;
    const auto& regs = zwave::regions();
    const auto& reg = regs[s.modeOpt[0] >= 0 && s.modeOpt[0] < (int)regs.size() ? (size_t)s.modeOpt[0] : 0];
    ZwGenConfig g;
    g.rate = rate; g.centerMhz = reg.centreMhz; g.snrDb = s.snrDb; g.cfoHz = s.cfoHz; g.clockPpm = s.sroPpm;
    for (int i = 0; i < 15; i++) {
        f.seq = i + 1;
        ZwGenFrame z;
        z.rate = reg.chans[0].rate; z.mhz = reg.chans[0].mhz;
        for (const auto& ch : reg.chans) if (ch.rate == 2) { z.rate = 2; z.mhz = ch.mhz; break; }   // R2 where the region has it
        z.mpdu = zwave::build(f, z.rate); z.gapSec = 0.1;
        g.frames.push_back(std::move(z));
    }
    return wrap<ZwaveGenerator>(g, rate);
}

const Mode kModes[] = {
    {"espnow", espnowRows, espnowMake},
    {"nrf24", nrf24Rows, nrf24Make},
    {"ble", bleRows, bleMake},
    {"wifi", wifiRows, wifiMake},
    {"sigfox", sigfoxRows, sigfoxMake},
    {"zigbee", zigbeeRows, zigbeeMake},
    {"zwave", zwaveRows, zwaveMake},
};
} // namespace

Table dataModes() { return {kModes, sizeof kModes / sizeof kModes[0]}; }

} // namespace dect2::txown
