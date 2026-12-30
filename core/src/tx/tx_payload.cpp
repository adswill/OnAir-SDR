// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Transmit payload: turn the operator's own strings (callsign, text, a file) into a ModeSynth. Empty fields keep the mode's demo signal.
#include "dect2/atv/atv_nbtv_sound.h"
#include "dect2/tx/tx_params.h"
#include "dect2/tx/tx_station.h"
#include "dect2/tx/tx.h"
#include "dect2/acars/acars_gen.h"
#include "dect2/adsb/adsb_encode.h"
#include "dect2/adsb/adsb_gen.h"
#include "dect2/ais/ais_gen.h"
#include "dect2/atv/atv_gen.h"
#include "dect2/mac/mac_gen.h"
#include "dect2/fpv/fpv_gen.h"
#include "dect2/dab/dab_gen.h"
#include "dect2/cdr/cdr_dra_enc.h"
#include "dect2/cdr/cdr_gen.h"
#include "dect2/cdr/cdr_units.h"
#include "dect2/drm/drm_gen.h"
#include "dect2/drm/drm_msg.h"
#include "dect2/drm/drm_xhe_enc.h"
#include "dect2/cquam/cquam_gen.h"
#include "dect2/cquam/cquam_rx.h"
#include "dect2/hdr/hdr_gen.h"
#include "dect2/hdr/hdr_hdc_enc.h"
#include <ctime>
#include <deque>
#include <filesystem>
#include <fstream>
#include "dect2/ais/ais_proto.h"
#include "dect2/airband/airband_rx.h"
#include "dect2/ale/ale_gen.h"
#include "dect2/ale/ale_rx.h"
#include "dect2/cw/cw_gen.h"
#include "dect2/cw/cw_rx.h"
#include "dect2/dect/dect_gen.h"
#include "dect2/dect/dect_rx.h"
#include "dect2/dmr/dmr_gen.h"
#include "dect2/dmr/dmr_tx.h"
#include "dect2/dpmr/dpmr_gen.h"
#include "dect2/dpmr/dpmr_rx.h"
#include "dect2/dstar/dstar_gen.h"
#include "dect2/dstar/dstar_rx.h"
#include "dect2/fm/fm_gen.h"
#include "dect2/hfdig/hfdig_ftx.h"
#include "dect2/hfdig/hfdig_gen.h"
#include "dect2/hfdig/hfdig_hamdrm.h"
#include "dect2/hfdig/hfdig_kbd.h"
#include "dect2/ham/ham_kbd.h"
#include "dect2/hfdig/hfdig_rtty.h"
#include "dect2/hfdig/hfdig_sstv.h"
#include "dect2/hfdl/hfdl_gen.h"
#include "dect2/hfdl/hfdl_proto.h"
#include "dect2/hfdl/hfdl_rx.h"
#include "dect2/js8/js8_gen.h"
#include "dect2/js8/js8_proto.h"
#include "dect2/js8/js8_rx.h"
#include "dect2/loraraw/loraraw_gen.h"
#include "dect2/loraraw/loraraw_bw.h"
#include "dect2/loraraw/loraraw_tel.h"
#include "dect2/mesh/mesh_crypto.h"
#include "dect2/mesh/mesh_gen.h"
#include "dect2/mesh/mesh_proto.h"
#include "dect2/mesh/mesh_rx.h"
#include "dect2/mesh/mesh_tx.h"
#include "dect2/loraraw/loraraw_rx.h"
#include "dect2/m17/m17_gen.h"
#include "dect2/m17/m17_rx.h"
#include "dect2/marine/marine_gen.h"
#include "dect2/engine/mode_tuning.h"
#include "dect2/nxdn/nxdn_gen.h"
#include "dect2/nxdn/nxdn_rx.h"
#include "dect2/p25/p25_gen.h"
#include "dect2/p25/p25_rx.h"
#include "dect2/packet/packet_ax25.h"
#include "dect2/packet/packet_gen.h"
#include "dect2/pager/pager_gen.h"
#include "dect2/pager/pager_tel.h"
#include "dect2/psk/psk_gen.h"
#include "dect2/psk/psk_rx.h"
#include "dect2/psk/psk_tel.h"
#include "dect2/same/same_gen.h"
#include "dect2/same/same_rx.h"
#include "dect2/sonde/sonde_gen.h"
#include "dect2/vdl2/vdl2_gen.h"
#include "dect2/vdl2/vdl2_proto.h"
#include "dect2/vor/vor_gen.h"
#include "dect2/vor/vor_rx.h"
#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <functional>
#include <iterator>
#include <memory>
#include <string>
#include <vector>
#include "dect2/common/str.h"
#include "dect2/common/mathconst.h"

namespace dect2 {

std::unique_ptr<ModeSynth> makeTxVoiceSynth(const TxModeSpec& m, const TxRequest& r, double rate);
void txPullPcm8k(const TxRequest& r, int16_t* pcm, int n);

namespace {

double utcNow() { return (double)std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now().time_since_epoch()).count() / 1000.0; }

// how far the computer's local time is from UTC, seconds
double localOffset(double utc) {
    const time_t now = (time_t)utc;
    std::tm g{};
#ifdef _WIN32
    gmtime_s(&g, &now);
#else
    gmtime_r(&now, &g);
#endif
    g.tm_isdst = -1;
    const time_t asLocal = std::mktime(&g);   // the UTC time read as local time: as far off as the clocks differ
    return asLocal == (time_t)-1 ? 0 : std::round((double)(now - asLocal) / 900) * 900;
}
using dect2::math::kPi;

std::string upper(std::string s) { return dect2::str::upper(std::move(s)); }

// "CALL-SSID" as typed ("wide2-1", " A61HS-9 ") -> an AX.25 address: spaces dropped, capitals, at most six characters, SSID 0..15;
// a trailing '*' (as in a received path) is dropped too
ax25::Address ax25Addr(const std::string& in) {
    std::string s;
    for (char c : in) if (c != ' ' && c != '\t' && c != '*') s += c;
    ax25::Address a;
    const size_t d = s.find('-');
    a.call = upper(d == std::string::npos ? s : s.substr(0, d));
    if (a.call.size() > 6) a.call.resize(6);
    a.ssid = d == std::string::npos ? 0 : std::max(0, std::min(15, atoi(s.c_str() + (int)d + 1)));
    return a;
}

template<class G>
class WrapGen : public ModeSynth {
public:
    WrapGen(std::unique_ptr<G> g, double rate) : g_(std::move(g)), rate_(rate) {}
    double sampleRate() const override { return rate_; }
    void generate(cf32* out, size_t n) override { g_->generate(out, n); }
private:
    std::unique_ptr<G> g_;
    double rate_;
};

class LoopIq : public ModeSynth {
public:
    LoopIq(std::vector<cf32> b, double rate) : b_(std::move(b)), rate_(rate) {}
    double sampleRate() const override { return rate_; }
    void generate(cf32* out, size_t n) override {
        if (b_.empty()) { for (size_t i = 0; i < n; i++) out[i] = cf32(0.f, 0.f); return; }
        for (size_t i = 0; i < n; i++) { out[i] = b_[pos_]; if (++pos_ >= b_.size()) pos_ = 0; }
    }
private:
    std::vector<cf32> b_;
    double rate_;
    size_t pos_ = 0;
};

class FmWrap : public ModeSynth {
public:
    FmWrap(FmGenConfig c, double rate, float level) : rate_(rate), level_(level), g_(c) {}
    double sampleRate() const override { return rate_; }
    void generate(cf32* out, size_t n) override { g_.generate(out, n, level_); }
private:
    double rate_;
    float level_;
    FmGenerator g_;
};

std::vector<uint8_t> loadBin(const std::string& path) {
    if (path.empty()) return {};
    std::ifstream f(path, std::ios::binary);
    if (!f) return {};
    return std::vector<uint8_t>((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
}

bool loadPpm(const std::string& path, int wantW, int wantH, std::vector<uint8_t>& rgb) {
    FILE* f = fopen(path.c_str(), "rb");
    if (!f) return false;
    char mag[3] = {};
    if (fread(mag, 1, 2, f) != 2 || mag[0] != 'P' || mag[1] != '6') { fclose(f); return false; }
    auto skip = [&] {
        int c;
        do {
            c = fgetc(f);
            if (c == '#') { while (c != '\n' && c != EOF) c = fgetc(f); }
        } while (c == ' ' || c == '\n' || c == '\r' || c == '\t');
        if (c != EOF) ungetc(c, f);
    };
    int w = 0, h = 0, maxv = 0;
    skip(); if (fscanf(f, "%d", &w) != 1) { fclose(f); return false; }
    skip(); if (fscanf(f, "%d", &h) != 1) { fclose(f); return false; }
    skip(); if (fscanf(f, "%d", &maxv) != 1 || maxv != 255) { fclose(f); return false; }
    fgetc(f);
    std::vector<uint8_t> raw((size_t)w * h * 3);
    if (fread(raw.data(), 1, raw.size(), f) != raw.size()) { fclose(f); return false; }
    fclose(f);
    rgb.assign((size_t)wantW * wantH * 3, 0);
    for (int y = 0; y < wantH; y++) for (int x = 0; x < wantW; x++) {
        const int sx = x * w / wantW, sy = y * h / wantH;
        memcpy(&rgb[((size_t)y * wantW + x) * 3], &raw[((size_t)sy * w + sx) * 3], 3);
    }
    return true;
}

class AdsbIdent : public ModeSynth {
public:
    AdsbIdent(double rate, uint32_t icao, const std::string& call) : rate_(rate), mix_(rate, 0, 0) {
        fr_ = adsb::encodeIdentification(icao ? icao : 0xABCDEF, 5, 4, 0, call.empty() ? "TESTTX" : call);
        next_ = 0.01;
    }
    double sampleRate() const override { return rate_; }
    void generate(cf32* out, size_t n) override {
        const double t1 = mix_.time() + (double)n / rate_;
        while (next_ < t1 + 0.002) {
            AdsbTx tx;
            tx.t = next_;
            tx.frame = fr_;
            tx.amp = 0.25f;
            mix_.add(tx);
            next_ += 0.5;
        }
        mix_.render(out, n, true);
    }
private:
    double rate_, next_ = 0;
    AdsbMixer mix_;
    adsb::Frame fr_;
};

int ftxModeOf(int which) {
    if (which == 3) return 0;
    if (which == 4) return 1;
    if (which == 6) return 2;
    if (which == 5) return 3;
    if (which >= 21 && which <= 25) return 4 + (which - 21);
    return -1;
}

std::unique_ptr<ModeSynth> aisVessel(const TxRequest& r, const SynthConfig& s, double rate) {
    using namespace ais;
    Bits pos, stat;
    const uint32_t mmsi = r.address ? r.address : 247000000;
    putU(pos, 0, 6, 1);
    putU(pos, 8, 30, mmsi);
    putU(pos, 38, 4, 0);
    putS(pos, 42, 8, 0);
    putU(pos, 50, 10, 0);
    putU(pos, 60, 1, 1);
    putS(pos, 61, 28, (int32_t)std::lround(r.lon * 600000));
    putS(pos, 89, 27, (int32_t)std::lround(r.lat * 600000));
    putU(pos, 116, 12, 0);
    putU(pos, 128, 9, 511);
    putU(pos, 137, 6, 60);
    pos.resize(168, 0);
    putU(stat, 0, 6, 5);
    putU(stat, 8, 30, mmsi);
    putText(stat, 112, 120, r.name.empty() ? r.callsign : r.name);
    putText(stat, 70, 42, r.callsign);
    stat.resize(424, 0);
    const ModeTuning* mt = modeTuning(16);
    AisRenderConfig rc;
    rc.rate = rate;
    rc.durationSec = 6;
    rc.snrDb = 200;
    rc.cfoHz = 0;
    rc.tuneOffsetHz = mt ? mt->tuneOffsetHz : 0;
    std::vector<AisBurstSpec> b(2);
    b[0].payload = pos; b[0].channel = 'A'; b[0].startSec = 0.4;
    b[1].payload = stat; b[1].channel = 'B'; b[1].startSec = 2.0;
    return std::make_unique<LoopIq>(renderAisBursts(b, rc), rate);
}

// The APRS info field of APRS over AFSK and of LoRa APRS: a position (house symbol) with the comment when lat / lon are set, else a status
std::string aprsInfo(const TxRequest& r) {
    if (r.lat == 0 && r.lon == 0) return ">" + (r.text.empty() ? std::string("OnAir") : r.text);
    // n as `width` digits with leading zeros
    auto digits = [](long n, size_t width) { std::string d = std::to_string(n); return d.size() < width ? std::string(width - d.size(), '0') + d : d; };
    // degrees and minutes to hundredths of a minute, rounded first so 59.999' becomes the next degree and not "60.00"
    auto dm = [&](double v, size_t degWidth) {
        const long h = std::lround(std::fabs(v) * 6000.0);
        return digits(h / 6000, degWidth) + digits((h % 6000) / 100, 2) + "." + digits(h % 100, 2);
    };
    return "!" + dm(r.lat, 2) + (r.lat < 0 ? "S" : "N") + "/" + dm(r.lon, 3) + (r.lon < 0 ? "W" : "E") + "-" + r.text;
}

// a TNC2 header field as typed: spaces dropped, capitals
std::string tnc2Call(const std::string& in) {
    std::string s;
    for (char c : in) if (c != ' ' && c != '\t') s += c;
    return upper(s);
}

// LoRa APRS: the TNC2 packet with its prefix on the frame's radio settings, sent again after lora.gapSec. No callsign: the 70 cm test scene's
// LoRa APRS stations (mesh_gen.h region 2, tuned to 433.775 MHz), always on the EU settings.
std::unique_ptr<ModeSynth> loraAprsSynth(const TxRequest& r, const SynthConfig& s, double rate) {
    const std::string tnc2 = txLoraAprsTnc2(r);
    if (tnc2.empty()) {
        SynthConfig d = s;
        d.modeOpt[0] = 4;   // LoRa APRS only
        d.modeOpt[1] = 2;   // the 70 cm scene
        d.modeOpt[4] = 1;   // placed for a receiver tuned to 433.775 MHz
        return makeMeshSynth(d, rate);
    }
    const TxLoraAprsRadio lr = txLoraAprsRadio(r);
    LoraRawGenConfig c;
    c.rate = rate;
    c.dialOffsetHz = -meshTuning().tuneOffsetHz;
    c.snrDb = 99;
    c.loop = true;
    LoraRawGenFrame g;
    g.p.sf = lr.sf; g.p.bwHz = lr.bwHz; g.p.cr = lr.cr; g.p.preamble = lr.preamble; g.p.syncWord = (uint8_t)lr.syncWord;
    g.p.ldro = meshLoraLdro(lr.sf, lr.bwHz);
    g.p.crc = lr.crc;
    g.payload = loraAprsFrame(tnc2);
    if (g.payload.size() > 255) g.payload.resize(255);   // a LoRa frame carries at most 255 bytes
    g.gapSec = std::max(0.1, r.o("lora.gapSec", 10));
    c.frames.push_back(std::move(g));
    return std::make_unique<WrapGen<LoraRawGenerator>>(std::make_unique<LoraRawGenerator>(c), rate);
}

} // namespace

TxLoraAprsRadio txLoraAprsRadio(const TxRequest& r) {
    TxLoraAprsRadio p;
    switch ((int)std::lround(r.o("lora.preset", 0))) {
    case 1: p.name = "PL"; p.mhz = 434.855; p.sf = 9; p.cr = 7; break;
    case 2: p.name = "UK"; p.mhz = 439.9125; break;
    case 3: p.name = "915"; p.mhz = 915.0; break;
    case 4: {
        static const double kBw[] = {62500, 125000, 250000, 500000};
        p.name = "own";
        p.mhz = 0;
        p.sf = std::max(7, std::min(12, (int)std::lround(r.o("lora.sf", 12))));
        p.bwHz = kBw[std::max(0, std::min(3, (int)std::lround(r.o("lora.bwIdx", 1))))];
        p.cr = std::max(5, std::min(8, (int)std::lround(r.o("lora.cr", 5))));
        p.preamble = std::max(6, std::min(65535, (int)std::lround(r.o("lora.preamble", 8))));
        p.syncWord = std::max(0, std::min(255, (int)std::lround(r.o("lora.sync", 0x12))));
        p.crc = r.o("lora.crc", 1) > 0.5;
        break;
    }
    default: break;   // EU
    }
    return p;
}

std::string txLoraAprsTnc2(const TxRequest& r) {
    const std::string call = tnc2Call(r.callsign);
    if (call.empty()) return {};
    const std::string dest = r.dest.empty() ? "APRS" : tnc2Call(r.dest);
    std::string path = tnc2Call(r.path.empty() ? "WIDE1-1" : r.path);
    if (path == "-" || path == "NONE") path.clear();
    return call + ">" + dest + (path.empty() ? "" : "," + path) + ":" + aprsInfo(r);
}

double txModeDefaultMhz(const TxModeSpec& m) {
    if (m.id && std::string(m.id) == "loraaprs") return 433.775;   // LoRa APRS EU; the mode's engine tuning (mesh) starts at Meshtastic's 869.525
    if (m.id && std::string(m.id) == "hamtv") return 1280;   // the FM-ATV part of the 23 cm band
    const ModeTuning* mt = modeTuning(m.stdMode);
    return mt && mt->defMhz > 0 ? mt->defMhz : 0;
}

std::string txFtxMessage(const TxRequest& r) {
    const std::string call = upper(r.callsign), grid = upper(r.grid), dest = upper(r.dest);
    if (r.kind == 2 && !r.text.empty()) return r.text;
    if (r.kind == 3 || r.modeId == "wspr") {
        if (call.empty() || grid.empty()) return {};
        char b[40];
        snprintf(b, sizeof b, "%s %s %d", call.c_str(), grid.c_str(), r.dbm);
        return b;
    }
    if (r.kind == 1 && !call.empty() && !dest.empty()) return dest + " " + call + " -10";
    if (!call.empty() && !grid.empty()) return "CQ " + call + " " + grid;
    if (!call.empty()) return "CQ " + call;
    if (!r.text.empty()) return r.text;
    return {};
}

namespace {

using Synth = std::unique_ptr<ModeSynth>;

// What each kind of mode sends for the request, one function per kind; makeTxPayloadSynth picks one.

Synth ftxPayload(int ftxm, const TxRequest& r, const SynthConfig& s, double rate) {
    const std::string msg = txFtxMessage(r);
    if (msg.empty()) return nullptr;
    auto audio = makeFtxTxAudio(ftxm, msg, r.toneHz > 100 ? r.toneHz : 1500, r.variant == 1, r.loop);
    if (!audio) return nullptr;   // not encodable: makeTxGenerator says so instead of sending the demo
    return makeHfdigSynthFromAudio(std::move(audio), s, rate, r.variant == 1);
}

Synth rttyPayload(const TxRequest& r, const SynthConfig& s, double rate) {
    auto audio = makeRttyTxAudio(r.text, r.baudIdx, r.shiftIdx, r.reverse, std::max(100.0, r.o("rtty.markHz", 2125)));
    return makeHfdigSynthFromAudio(std::move(audio), s, rate, r.variant == 1);
}

Synth keyboardPayload(int family, const TxRequest& r, const SynthConfig& s, double rate) {
    KbdTxConfig k;
    k.cfg.family = family;
    if (!r.text.empty()) k.text = r.text;
    if (r.toneHz > 100) k.cfg.centreHz = r.toneHz;
    // the mode's own settings (tx_params.h): Olivia / Contestia tones and bandwidth, the variant of the others
    if (k.cfg.family == KbdOlivia || k.cfg.family == KbdContestia) {
        k.cfg.tones = (int)std::lround(r.o("kbd.tones", k.cfg.tones));
        k.cfg.bandwidth = (int)std::lround(r.o("kbd.bw", k.cfg.bandwidth));
    } else if (kbdVariantCount(k.cfg.family) > 1) {
        k.cfg.variant = std::max(0, std::min(kbdVariantCount(k.cfg.family) - 1, (int)std::lround(r.o("kbd.variant", kbdDefaultVariant(k.cfg.family)))));
    }
    k.cfg.autoParams = false;
    k.cfg.edgeTones = ham::kbdEdgeTones();   // the same switch as the ham keyboard (Settings, ham.oliviaEdgeTones)
    auto audio = makeKbdTx(k);
    // the sideband is the mode's own key kbd.lsb, not r.variant: that is another payload's field (the RTTY sideband, the PSK variant, the SSTV
    // mode), which put the signal on the lower sideband, below the dial, whenever it was 1 (#225)
    return makeHfdigSynthFromAudio(std::move(audio), s, rate, r.o("kbd.lsb", 0) > 0.5);
}

Synth freedvPayload(const TxModeSpec& m, const TxRequest& r, const SynthConfig& s, double rate) {
    SynthConfig sc = s;
    sc.modeOpt[0] = 2;
    auto held = std::make_shared<TxRequest>(r);
    auto pull = r.pullAudio ? std::function<void(float*, int)>{[held](float* mo, int n) {
        std::vector<int16_t> pcm((size_t)n);
        txPullPcm8k(*held, pcm.data(), n);
        for (int i = 0; i < n; i++) mo[i] = pcm[(size_t)i] / 32768.f;
    }} : std::function<void(float*, int)>{};
    auto audio = makeFreedvTxAudio(sc, pull);
    if (audio) return makeHfdigSynthFromAudio(std::move(audio), s, rate, r.variant == 1);
    if (r.analogVoice) return makeTxVoiceSynth(m, r, rate);
    return nullptr;
}

Synth sstvPayload(const TxRequest& r, const SynthConfig& s, double rate) {
    if (r.file.empty() && r.callsign.empty() && r.text.empty()) return nullptr;
    const auto& info = sstvModeInfo(std::max(0, r.variant));
    std::vector<uint8_t> rgb;
    if (!loadPpm(r.file, info.width, info.height, rgb)) sstvTestPicture(info.width, info.height, rgb);
    const std::string cap = !r.callsign.empty() ? r.callsign : r.text;
    // the editor's own picture (app/panels/sstv_editor_ui.cpp) already carries its header and texts: no second callsign on it
    const bool editorPic = r.file.size() >= 19 && r.file.compare(r.file.size() - 19, 19, "sstv_editor_out.ppm") == 0;
    if (!cap.empty() && !editorPic) sstvStampText(info.width, info.height, rgb, cap);
    auto audio = makeSstvTx(r.variant, rgb, r.loop);   // loop off: the picture goes out once and the session ends
    return makeHfdigSynthFromAudio(std::move(audio), s, rate, false);
}

Synth hamdrmPayload(const TxRequest& r, const SynthConfig& s, double rate) {
    if (r.file.empty() && r.callsign.empty()) return nullptr;
    HamdrmTxConfig c;
    c.callsign = r.callsign.empty() ? "N0CALL" : upper(r.callsign);
    auto file = loadBin(r.file);
    if (file.empty()) file = hamdrmTestPicture();
    if (!r.file.empty()) {
        const auto slash = r.file.find_last_of("/\\");
        c.name = slash == std::string::npos ? r.file : r.file.substr(slash + 1);
        if (c.name.size() > 24) c.name.resize(24);
    }
    auto audio = makeHamdrmTx(c, file);
    return makeHfdigSynthFromAudio(std::move(audio), s, rate, false, 0.65f);   // OFDM: peaks about 1.85 x the tone level, kept under the limiter's knee
}

Synth hfDigitalPayload(const TxModeSpec& m, const TxRequest& r, const SynthConfig& s, double rate) {
    const int which = m.variant;
    const int ftxm = ftxModeOf(which);
    if (ftxm >= 0) return ftxPayload(ftxm, r, s, rate);
    if (which >= 26 && which <= 31) return keyboardPayload(which - 26, r, s, rate);
    switch (which) {
    case 0: return rttyPayload(r, s, rate);
    case 1: return sstvPayload(r, s, rate);
    case 2: return freedvPayload(m, r, s, rate);
    case 7: return hamdrmPayload(r, s, rate);
    default: return nullptr;
    }
}

Synth cwPayload(const TxRequest& r, double rate) {
    CwGenConfig c;
    c.rate = rate;
    c.dialOffsetHz = -cwTuning().tuneOffsetHz;
    c.cfoHz = 0;
    c.noiseSigma = 0;
    CwGenSignal g;
    g.offsetHz = r.toneHz > 100 ? r.toneHz : 700;
    g.wpm = r.wpm > 0 ? r.wpm : 20;
    g.text = r.text;
    g.snrDb = 40;
    c.signals = {g};
    return std::make_unique<WrapGen<CwGenerator>>(std::make_unique<CwGenerator>(c), rate);
}

Synth pskPayload(const TxRequest& r, double rate) {
    PskGenConfig c;
    c.rate = rate;
    c.dialOffsetHz = -pskTuning().tuneOffsetHz;
    c.noiseSigma = 0;
    PskGenSignal g;
    g.offsetHz = r.toneHz > 100 ? r.toneHz : 1000;
    g.mode = std::max(0, std::min(kPskModes - 1, r.variant));
    g.text = r.text;
    g.snrDb = 40;
    c.signals = {g};
    return std::make_unique<WrapGen<PskGenerator>>(std::make_unique<PskGenerator>(c), rate);
}

Synth js8Payload(const TxRequest& r, double rate) {
    Js8GenConfig c;
    c.rate = rate;
    c.dialOffsetHz = -js8Tuning().tuneOffsetHz;
    c.noiseSigma = 0;
    Js8GenStation g;
    g.call = r.callsign.empty() ? "N0CALL" : upper(r.callsign);
    g.grid = r.grid.empty() ? "FN42" : upper(r.grid);
    g.to = upper(r.dest);
    if (g.to.empty() && !r.text.empty()) g.to = "@ALLCALL";   // a text needs a recipient in its first frame: without one nothing was sent at all
    g.text = r.text;
    g.kind = r.text.empty() ? Js8GenStation::Cq : Js8GenStation::Text;
    g.hz = r.toneHz > 100 ? r.toneHz : 1000;
    g.snrDb = 20;
    // JS8 frames start on the UTC 15 s slots (a receiver only looks there): the slot clock of sample 0 from the system clock, and the first
    // frame in the next whole slot. Without it the frames sat at the moment Start was pressed plus up to a minute of silence.
    c.slotPhaseSec = std::fmod(std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count(), 3600.0);
    g.firstSlot = (int)std::floor(c.slotPhaseSec / js8::spec(g.submode).period) + 1;
    c.stations = {g};
    return std::make_unique<WrapGen<Js8Generator>>(std::make_unique<Js8Generator>(c), rate);
}

Synth cubesatPayload(const TxRequest& r, const SynthConfig& s, double rate) {
    ax25::Frame f;
    f.from = ax25Addr(r.callsign.empty() ? "N0CALL" : r.callsign);
    f.to = ax25Addr(r.dest.empty() ? "CQ" : r.dest);
    f.info = r.text.empty() ? ">CubeSat" : r.text;
    return makePacketSynthFrame(s, rate, f, r.baudIdx == 1 ? 9600 : 1200);
}

Synth aprsPayload(const TxRequest& r, const SynthConfig& s, double rate) {
    ax25::Frame f;
    f.from = ax25Addr(r.callsign);
    f.to = ax25Addr(r.dest.empty() ? "APRS" : r.dest);
    std::string path = r.path.empty() ? "WIDE1-1,WIDE2-1" : r.path;
    size_t i = 0;
    while (i < path.size() && f.path.size() < 8) {   // AX.25 carries at most eight digipeaters
        const size_t c = path.find(',', i);
        const ax25::Address a = ax25Addr(path.substr(i, c == std::string::npos ? std::string::npos : c - i));
        if (!a.call.empty()) f.path.push_back(a);
        if (c == std::string::npos) break;
        i = c + 1;
    }
    f.info = aprsInfo(r);
    if (f.info.size() > 255) f.info.resize(255);   // as the 256 byte buffer this replaced cut it
    return makePacketSynthFrame(s, rate, f, r.baudIdx == 1 ? 9600 : 1200);
}

Synth m17Payload(const TxModeSpec& m, const TxRequest& r, double rate) {
    if (r.analogVoice) return makeTxVoiceSynth(m, r, rate);
    M17GenConfig c;
    c.rate = rate;
    c.dialOffsetHz = -m17Tuning().tuneOffsetHz;
    c.snrDb = 200;
    c.voice = true;
    M17GenTx t;
    t.src = r.callsign.empty() ? "N0CALL" : upper(r.callsign);
    t.dst = r.dest.empty() ? "@ALL" : upper(r.dest);
    t.text = r.text;
    t.packet = !r.text.empty() && !r.pullAudio;
    t.durSec = r.pullAudio ? 3600 : 2;
    t.gapSec = r.pullAudio ? 0 : 1;
    if (r.pullAudio && !t.packet) {
        t.dataType = 2;
        auto held = std::make_shared<TxRequest>(r);
        t.pullPcm = [held](int16_t* pcm, int n) { txPullPcm8k(*held, pcm, n); };
    }
    c.txs = {t};
    return std::make_unique<WrapGen<M17Generator>>(std::make_unique<M17Generator>(c), rate);
}

Synth dstarPayload(const TxRequest& r, double rate) {
    DstarGenConfig c;
    c.rate = rate;
    c.dialOffsetHz = -dstarTuning().tuneOffsetHz;
    c.snrDb = 200;
    DstarGenTx t;
    t.hdr.my = upper(r.callsign);
    t.hdr.ur = r.dest.empty() ? "CQCQCQ" : upper(r.dest);
    t.text = r.text;
    c.txs = {t};
    return std::make_unique<WrapGen<DstarGenerator>>(std::make_unique<DstarGenerator>(c), rate);
}

Synth p25Payload(const TxRequest& r, double rate) {
    P25GenConfig c;
    c.rate = rate;
    c.dialOffsetHz = -p25Tuning().tuneOffsetHz;
    c.snrDb = 200;
    P25GenTx t;
    t.kind = P25GenTx::Voice;
    t.src = (int)r.address;
    t.dst = r.dest.empty() ? 1201 : atoi(r.dest.c_str());
    c.txs = {t};
    return std::make_unique<WrapGen<P25Generator>>(std::make_unique<P25Generator>(c), rate);
}

Synth nxdnPayload(const TxRequest& r, double rate) {
    NxdnGenConfig c;
    c.rate = rate;
    c.dialOffsetHz = -nxdnTuning().tuneOffsetHz;
    c.snrDb = 200;
    NxdnGenTx t;
    t.src = (int)r.address;
    t.dst = r.dest.empty() ? 200 : atoi(r.dest.c_str());
    t.text = r.text;
    if (!t.text.empty()) t.kind = NxdnGenTx::Data;   // the text goes out as short data (a voice call carries none)
    c.txs = {t};
    return std::make_unique<WrapGen<NxdnGenerator>>(std::make_unique<NxdnGenerator>(c), rate);
}

Synth dpmrPayload(const TxRequest& r, double rate) {
    DpmrGenConfig c;
    c.rate = rate;
    c.dialOffsetHz = -dpmrTuning().tuneOffsetHz;
    c.snrDb = 200;
    DpmrGenTx t;
    t.own = r.address;
    t.called = r.dest.empty() ? 200 : (uint32_t)atoi(r.dest.c_str());
    t.text = r.text;
    if (!t.text.empty()) t.kind = DpmrGenTx::Message;   // the text goes out as a message (a voice call carries none)
    c.txs = {t};
    return std::make_unique<WrapGen<DpmrGenerator>>(std::make_unique<DpmrGenerator>(c), rate);
}

// DMR
Synth dmrPayload(const TxModeSpec& m, const TxRequest& r, const SynthConfig& s, double rate) {
    if (r.analogVoice) return makeTxVoiceSynth(m, r, rate);
    // Real subscriber transmit (dmr_tx.h): built from the operator's own DMR ID and the payload when an identity or message is given.
    const uint32_t destId = (uint32_t)(r.dest.empty() ? 0 : strtoul(r.dest.c_str(), nullptr, 10));
    const bool haveId = r.address != 0 || destId != 0 || r.talkgroup != 0 || !r.text.empty() || r.lat != 0 || r.lon != 0 || r.kind != 0;
    if (haveId) {
        DmrTxConfig t;
        t.rate = rate;
        t.myId = r.address;
        t.callsign = r.callsign;
        t.colourCode = r.colorCode ? r.colorCode : 1;
        t.slot = r.slot;
        t.mobile = true;                 // a repeater uplink by default
        t.call = (DmrTxCall)std::max(0, std::min(7, r.kind));
        t.text = r.text;
        t.lat = r.lat; t.lon = r.lon;
        // destination: a talkgroup for group voice / SMS / LRRP, a radio ID for private and Tier III
        const bool toUnit = t.call == DmrTxCall::PrivateVoice || t.call == DmrTxCall::Tier3Register || t.call == DmrTxCall::Tier3VoiceRequest;
        t.dest = toUnit ? (destId ? destId : (uint32_t)r.talkgroup) : ((uint32_t)r.talkgroup ? (uint32_t)r.talkgroup : destId);
        // slot sync (dmr_slot_sync.h): when the DMR receiver heard the repeater's output in the last 10 s, the first burst waits for the inbound
        // slot; otherwise the transmission starts at once (BS activation). dmr.latencyMs: the radio's delay from here to the air, set by the user.
        if (r.o("dmr.slotSync", 1) > 0.5 && t.mobile)
            dmrTxApplySlotSync(t, t.slot == 2 ? 2 : 1, r.o("dmr.aligned", 0) > 0.5, dmrSteadySec() + r.o("dmr.latencyMs", 0) / 1000.0);
        return makeDmrTxSynth(t);
    }
    // nothing entered: the demo base-station test signal
    SynthConfig s2 = s;
    if (r.colorCode) s2.modeOpt[0] = r.colorCode;
    if (r.slot == 2) s2.modeOpt[2] = 1;
    return makeDmrSynth(s2, rate);
}

// analog TV: test card / bars with ident; mic or file on the FM/AM sound carrier
Synth analogTvPayload(const TxModeSpec& m, const TxRequest& r, const SynthConfig& s, double rate) {
    AtvGenConfig extra;
    extra.ident = r.name.empty() ? r.callsign : r.name;
    if (r.pullAudio) extra.pullAudio = r.pullAudio;
    if (r.pullVideo) extra.pullVideo = r.pullVideo;
    if (r.pullAspect) extra.pullAspect = r.pullAspect;
    extra.aspect = std::max(0, std::min(5, (int)std::lround(r.o("atv.aspect", 0))));   // picture format: Auto, 4:3, 16:9, 4:3 cut or squeezed, PALplus (atv_aspect.h)
    SynthConfig sv = s;
    auto services = [&] {   // tvServiceRows (tx_params.cpp): the second sound, the data in the blanking lines, the transmitter's filters
        extra.sound2 = std::max(0, std::min(13, (int)std::lround(r.o("atv.stereo", 0))));
        if (r.o("atv.textOn", 0) > 0.5) {
            extra.vbiTeletext = true; extra.vbiText = r.text;
            extra.vbiCaptions = r.text.empty() ? "OnAir SDR closed captions test" : r.text;
        }
        if (r.o("atv.station", 0) > 0.5) { extra.vbiStation = extra.ident.empty() ? "OnAir" : extra.ident; extra.vbiCni = (int)r.o("atv.cni", 0xEEE) & 0xFFF; }
        extra.vbiVitc = r.o("atv.vitc", 0) > 0.5;
        extra.vbiCopy = std::max(0, std::min(4, (int)std::lround(r.o("atv.copy", 0)))) - 1;
        if (r.o("atv.vits", 0) > 0.5) extra.vbiTestLine = 17;
        extra.soundDevKhz = r.o("atv.sndDev", 0); extra.soundLevelDb = r.o("atv.sndDb", 0);
        sv.modeOpt[6] = r.o("atv.nyquist", 0) > 0.5; sv.modeOpt[5] = r.o("atv.noGd", 0) > 0.5;
        extra.clockUtc = utcNow();
        extra.clockOffset = localOffset(extra.clockUtc);
    };
    if (m.id && !strcmp(m.id, "hamtv")) {   // amateur television: FM with a sound subcarrier, AM in a broadcast channel layout, or NBTV
        const int sig = std::max(0, std::min(6, (int)std::lround(r.o("hamtv.signal", 0))));
        const bool l525 = r.o("hamtv.lines", 0) > 0.5, colour = r.o("hamtv.colour", 1) > 0.5;
        sv.modeVal[0] = sv.modeVal[1] = 0; sv.modeOpt[4] = sv.modeOpt[5] = sv.modeOpt[6] = sv.modeOpt[7] = 0;
        if (sig >= 2) {
            const NbtvFormat f = txNarrowTvFormat(r);
            sv.modeOpt[0] = sig == 3 ? 14 : 13; sv.modeOpt[1] = f.lines; sv.modeVal[0] = f.frameHz;
            sv.modeOpt[2] = std::max(0, std::min(5, (int)std::lround(r.o("hamtv.nbPicture", 0))));
            sv.modeOpt[8] = sig >= 4 ? sig - 2 : 0;   // NbtvMod: USB 2, LSB 3, VSB 4
            sv.modeOpt[9] = f.vertical ? 0 : 1;
            sv.modeOpt[10] = f.colour ? 1 : 0;
            extra.nbtvFit = std::max(0, std::min(2, (int)std::lround(r.o("hamtv.nbFit", 0))));
            if (r.o("hamtv.nbText", 1) < 0.5) extra.ident.clear();
            extra.nbtvOppKhz = r.o("hamtv.nbOppKhz", -1);
            extra.nbtvDevKhz = r.o("hamtv.nbDevKhz", 5);
            if (const double sw = txNarrowTvSoundWidthHz(r); sw > 0) {   // the sound on a carrier of its own (atv_nbtv_sound.h)
                NbtvSoundConfig& so = extra.nbtvSound;
                so.mod = r.o("hamtv.nbSound", 0) > 1.5 ? kNbtvSoundAm : kNbtvSoundWfm;
                so.audioBwHz = 1e3 * r.o("hamtv.nbSndBwKhz", 5);
                if (so.mod == kNbtvSoundWfm) so.devHz = 1e3 * r.o("hamtv.nbSndDevKhz", 25);
                so.offsetHz = txNarrowTvSoundOffsetHz(r);
                so.level = 0.4 * std::pow(10.0, r.o("hamtv.nbSndDb", -10) / 20);
                const double ms = r.o("hamtv.nbSyncMs", 0);
                so.delaySec = nbtvAudioDelaySec(ms);
                extra.nbtvVideoDelaySec = nbtvVideoDelaySec(ms);
                so.toneHz = r.toneHz > 0 ? r.toneHz : 1000;
                const int prog = std::max(0, std::min(5, s.modeOpt[3]));   // the Sound row: tone, melody, carrier only, no carrier, -, sync beep
                if ((r.audioSrc == 0 || r.audioSrc == 1) && r.pullAudio) so.pull = r.pullAudio;
                else if (r.audioSrc == 3 || prog == 3) so.mod = kNbtvSoundOff;
                else so.prog = prog == 1 ? kNbtvProgMelody : prog == 2 ? kNbtvProgCarrier : prog == 5 ? kNbtvProgBeep : kNbtvProgTone;
            }
        }
        else {
            sv.modeOpt[0] = sig == 0 ? 15 : l525 ? 4 : 0;
            sv.modeOpt[1] = !colour ? 4 : l525 ? 2 : 1;
            if (sig == 0 && l525) sv.modeOpt[6] = 2;
            if (sig == 1) services();
        }
        extra.fmDevMhz = r.o("hamtv.devMhz", 7);
        extra.fmSoundMhz = r.o("hamtv.soundMhz", 6.5);
        extra.fmEmphasis = r.o("hamtv.emph", 1) > 0.5;
    } else {
        services();
        const bool secam = sv.modeOpt[1] == 3;
        sv.modeOpt[7] = secam ? std::max(0, std::min(2, (int)std::lround(r.o("atv.secam", 0)))) : r.o("atv.setup", 0) > 0.5;
    }
    auto vid = makeAtvSynth(sv, rate, extra);
    if (vid) return vid;
    return nullptr;
}

// analog FPV video: the picture and sound sources of analog TV on an FM video link
Synth fpvPayload(const TxRequest& r, const SynthConfig& s, double rate) {
    FpvGenConfig c;
    c.ident = r.name.empty() ? r.callsign : r.name;
    c.pullVideo = r.pullVideo; c.pullAspect = r.pullAspect;
    c.aspect = std::max(0, std::min(4, (int)std::lround(r.o("fpv.aspect", 0))));
    if (r.pullAudio && (r.audioSrc == 0 || r.audioSrc == 1)) c.pullAudio = r.pullAudio;
    else if (r.audioSrc == 3) c.soundDevHz = 0;   // silence: the subcarrier alone
    return makeFpvSynth(s, rate, c);
}

// D2-MAC / D-MAC: the picture and sound sources of analog TV, the sound's format, names, teletext and the clock
Synth macPayload(const TxRequest& r, const SynthConfig& s, double rate) {
    MacGenConfig c;
    c.rate = rate; c.snrDb = 100;
    c.variant = s.modeOpt[0] ? 1 : 0;
    c.pattern = std::max(0, std::min(2, s.modeOpt[3]));
    c.wide = s.modeOpt[2] != 0;
    c.autoWide = r.o("mac.aspect", 0) < 0.5 && !c.wide;
    if (s.modeVal[0] > 0) c.toneHz = s.modeVal[0];
    if (r.audioSrc == 3) c.toneDbfs = -300;   // silence
    if (r.pullAudio && (r.audioSrc == 0 || r.audioSrc == 1)) c.pullAudio = r.pullAudio;
    if (r.pullVideo) { c.pullVideo = r.pullVideo; c.pullAspect = r.pullAspect; c.fit = true; }
    c.sound.stereo = r.o("mac.stereo", 0) > 0.5; c.sound.high = r.o("mac.quality", 0) < 0.5;
    c.sound.linear = r.o("mac.coding", 0) > 0.5; c.sound.level2 = r.o("mac.protection", 0) > 0.5;
    c.language = std::max(0, std::min(127, (int)std::lround(r.o("mac.language", 9))));
    c.name = !r.name.empty() ? r.name : !r.callsign.empty() ? r.callsign : "OnAir TV";
    c.network = r.network.empty() ? "OnAir" : r.network;
    c.country.clear();
    c.name.resize(std::min<size_t>(c.name.size(), 32)); c.network.resize(std::min<size_t>(c.network.size(), 32));
    c.teletext = r.o("mac.textOn", 0) > 0.5; c.text = r.text;
    if (c.teletext || r.o("mac.clock", 0) > 0.5) { c.clockUtc = utcNow(); c.clockOffset = localOffset(c.clockUtc); }
    return makeMacTxSynth(c);
}

// DAB: the ensemble and up to four services, each with its own sound, coding and protection (tx_params.cpp dabRows)
Synth dabPayload(const TxRequest& r, const SynthConfig& s, double rate) {
    dabgen::TxConfig tc;
    tc.ensembleLabel = !r.network.empty() ? r.network : !r.provider.empty() ? r.provider : "OnAir SDR DAB";
    if (tc.ensembleLabel.size() > 16 && !r.o("dab.utf8", 0)) tc.ensembleLabel.resize(16);
    tc.eid = (uint16_t)std::clamp((int)r.o("dab.eid", 0xCE15), 1, 0xFFFF);
    tc.utf8Labels = r.o("dab.utf8", 0) >= 0.5;
    if (r.o("dab.tii", 0) >= 0.5) tc.tii = {{std::clamp((int)r.o("dab.tiiMain", 1), 0, 69), std::clamp((int)r.o("dab.tiiSub", 1), 1, 23), 0.0}};
    // the audio input: the microphone or a file as it comes, the test tone, or silence
    if (r.pullAudio && (r.audioSrc == 0 || r.audioSrc == 1)) { auto pull = r.pullAudio; tc.pull48k = [pull](float* st, int n) { pull(st, n); }; }
    else if (r.audioSrc == 2) {
        const double step = 2 * M_PI * (r.toneHz > 0 ? r.toneHz : 1000) / 48000;
        tc.pull48k = [step, ph = 0.0](float* st, int n) mutable {
            for (int i = 0; i < n; i++) { st[2 * i] = st[2 * i + 1] = 0.5f * (float)std::sin(ph); ph = std::fmod(ph + step, 2 * M_PI); }
        };
    }
    static const int kProtLevel[8] = {0, 1, 2, 3, 0, 1, 2, 3};
    const int n = std::clamp((int)r.o("dab.n", 1), 1, 4);
    for (int i = 0; i < n; i++) {
        const std::string p = "dab.s" + std::to_string(i + 1) + ".";
        dabgen::TxService sv;
        sv.subId = i + 1;
        sv.sid = (uint32_t)std::clamp((int)r.o(p + "sid", 0xCE01 + i), 1, 0xFFFF);
        const std::string nm = i < (int)r.services.size() && !r.services[(size_t)i].empty() ? r.services[(size_t)i]
                             : i == 0 && !r.name.empty() ? r.name : "OnAir SDR " + std::to_string(i + 1);
        sv.label = tc.utf8Labels ? nm : nm.substr(0, 16);
        sv.dabPlus = r.o(p + "codec", 0) < 0.5;
        sv.bitrate = (int)r.o(p + "kbps", 64);
        const int rateIdx = (int)r.o(p + "rate", 0);
        sv.sampleRate = rateIdx == 1 && sv.dabPlus ? 32000 : rateIdx == 2 && !sv.dabPlus ? 24000 : 48000;
        sv.channels = r.o(p + "mono", 0) >= 0.5 ? 1 : 2;
        const int prot = std::clamp((int)r.o(p + "prot", 2), 0, 7);
        sv.option = prot >= 4 ? 1 : 0; sv.level = kProtLevel[prot];
        const int pty = (int)r.o(p + "pty", 0);
        sv.pty = pty > 0 ? pty : -1;
        sv.slide = sv.dabPlus && r.o(p + "slide", 0) >= 0.5;
        const int snd = (int)r.o(p + "sound", 0);
        sv.live = snd == 0 || snd == 3;
        sv.melody = snd == 2;
        sv.leftHz = std::round(r.o(p + "leftHz", 1000)); sv.rightHz = std::round(r.o(p + "rightHz", 3000));
        if (snd == 3) sv.amplitude = 0;
        tc.services.push_back(sv);
    }
    return makeDabSynth(tc, s, rate);
}

// HD Radio: the station's texts, HD1's song and logo, the sound; an empty text keeps the demo content
Synth hdRadioPayload(const TxRequest& r, const SynthConfig& s, double rate) {
    constexpr size_t kLogoMax = 65536;   // the data carousel moves about 1 KB/s: a larger picture takes minutes to arrive
    // the texts go on the air as ISO-8859-1, the panel types UTF-8; what Latin-1 has not becomes '?'
    auto latin1 = [](const std::string& u, size_t max) {
        std::string o;
        for (size_t i = 0; i < u.size() && o.size() < max; i++) {
            const unsigned char ch = (unsigned char)u[i];
            if (ch < 0x80) o += (char)ch;
            else if ((ch == 0xC2 || ch == 0xC3) && i + 1 < u.size()) o += (char)(((ch & 3) << 6) | ((unsigned char)u[++i] & 0x3F));
            else if (ch >= 0xC0) o += '?';
        }
        return o;
    };
    HdrTestContent c = hdrTestContent();
    // the station guide takes UTF-8 and makes its own ISO-8859-1
    auto clip = [](const std::string& u, size_t max) {
        size_t i = 0;
        for (size_t n = 0; i < u.size(); i++) if (((unsigned char)u[i] & 0xC0) != 0x80 && n++ == max) break;
        return u.substr(0, i);
    };
    if (!r.name.empty()) { c.name = c.longName = latin1(r.name, 12); c.programs[0].sigName = clip(r.name, 12); }
    if (!r.text.empty()) c.programs[0].title = latin1(r.text, 120);
    if (!r.dest.empty()) c.programs[0].artist = latin1(r.dest, 120);
    if (r.callsign.size() >= 4) c.callSign = upper(r.callsign).substr(0, 4);
    if (!r.network.empty()) { c.slogan = latin1(r.network, 95); c.message = c.slogan; }
    std::string note;
    auto picture = [](const std::string& path, const char* name, HdrTestContent::Picture& out) {
        std::ifstream in(std::filesystem::u8path(path), std::ios::binary);
        std::vector<uint8_t> b(kLogoMax + 1);
        in.read(reinterpret_cast<char*>(b.data()), (std::streamsize)b.size());
        b.resize((size_t)in.gcount());
        const bool png = b.size() > 8 && b[0] == 0x89 && b[1] == 'P' && b[2] == 'N' && b[3] == 'G';
        const bool jpeg = b.size() > 3 && b[0] == 0xFF && b[1] == 0xD8 && b[2] == 0xFF;
        if ((!png && !jpeg) || b.size() > kLogoMax) return false;
        out.bytes = std::move(b);
        out.name = std::string(name) + (png ? ".png" : ".jpg");
        return true;
    };
    if (!r.logo.empty()) {
        HdrTestContent::Picture p;
        if (picture(r.logo, "logo", p)) { c.logo = std::move(p.bytes); c.artName = p.name; }
        else note = "The logo must be a PNG or JPEG file of at most 64 KB: the built-in logo is sent.";
    }
    auto own = [&](const std::string& key) { const auto it = r.texts.find(key); return it == r.texts.end() ? std::string() : it->second; };
    const int programmes = s.modeOpt[0] == 4 ? 4 : s.modeOpt[0] == 2 ? 3 : 2;
    bool refused = false;
    if (!own("hdr.stationLogo").empty() && !picture(own("hdr.stationLogo"), "station_logo", c.stationLogo)) refused = true;
    for (int n = 2; n <= programmes; n++) {
        HdrTestContent::Prog& p = n == 2 ? c.programs[1] : n == 3 ? c.extended : c.extended2;
        const std::string k = "hdr.hd" + std::to_string(n), nm = own(k + "name"), ti = own(k + "title"), ar = own(k + "artist"), pic = own(k + "pic");
        if (!nm.empty()) p.sigName = clip(nm, 12);
        if (!ti.empty()) p.title = latin1(ti, 120);
        if (!ar.empty()) p.artist = latin1(ar, 120);
        if (!pic.empty() && !picture(pic, ("hd" + std::to_string(n)).c_str(), c.pictures[n - 2])) refused = true;
    }
    if (refused) {
        if (!note.empty()) note += " ";
        note += "Every picture must be a PNG or JPEG file of at most 64 KB: the others are not sent.";
    }
    const bool coder = hdr::hdcEncoderAvailable(), live = r.pullAudio && (r.audioSrc == 0 || r.audioSrc == 1);
    c.soundSplit = (int)r.o("hdr.split", 0);
    if (live) { auto pull = r.pullAudio; c.pull48k = [pull](float* st, int n) { pull(st, n); }; }
    else if (r.audioSrc == 3) c.pull48k = [](float* st, int n) { std::memset(st, 0, (size_t)n * 2 * sizeof(float)); };
    else if (r.audioSrc == 2 && coder) {
        const double step = 2 * M_PI * (r.toneHz > 0 ? r.toneHz : 1000) / 48000;
        c.pull48k = [step, ph = 0.0](float* st, int n) mutable {
            for (int i = 0; i < n; i++) { st[2 * i] = st[2 * i + 1] = 0.5f * (float)std::sin(ph); ph = std::fmod(ph + step, 2 * M_PI); }
        };
    }
    if (c.pull48k && r.network.empty()) c.slogan = c.message = c.name;     // the demo's texts say that there is no sound
    if (live && !coder) {
        if (!note.empty()) note += " ";
        note += s.modeOpt[0] == 3 ? "No HDC encoder is installed: MA3 has no analog sound, so nothing is heard."
                                  : "No HDC encoder is installed: the sound goes out on the analog signal only, the digital programmes are silent.";
    }
    const_cast<TxRequest&>(r).fileNote = note;
    return makeHdrSynth(s, rate, c);
}

// DRM: the channel coding from the panel, the SDC, live sound or the test sound, a slide show
struct DrmPayload {
    const TxRequest& r;
    const SynthConfig& s;
    DrmTxConfig tc = drmTxConfigFromSynth(s);
    std::string note;   // what the panel tells the user about this transmission
    struct DataRow { const char* what; DrmMoreData d; bool extra; };
    std::vector<DataRow> rows;   // The data services in the order they are sent in: slide show or website, news, guide, TPEG, second slide show (`extra`: the rows of "More data services")
    bool station2 = false;
    std::unique_ptr<DrmAudioSource> audio, audio2;

    DrmPayload(const TxRequest& request, const SynthConfig& synth) : r(request), s(synth) {}

    void addNote(const std::string& t) { if (!t.empty()) note += (note.empty() ? "" : " ") + t; }

    void station() {
        if (!r.name.empty()) tc.label = r.name;
        if (!r.text.empty()) tc.text = r.text;
        if (!r.callsign.empty() && r.name.empty()) tc.label = r.callsign;
        if (tc.label.size() > 16) tc.label.resize(16);
        tc.audioRateHz = tc.mode == drm::kModeE || r.o("drm.rate", 0) < 0.5 ? 24000 : 12000;
        tc.serviceId = (uint32_t)r.o("drm.sid", 0xE12345) & 0xFFFFFF;
        if (tc.serviceId == 0) tc.serviceId = 0xE12345;
        static const char* kLang3[16] = {"und", "ara", "ben", "zho", "nld", "eng", "fra", "deu", "hin", "jpn", "jav", "kor", "por", "rus", "spa", "mul"};
        tc.language = std::max(0, std::min(15, (int)r.o("drm.lang", 5)));
        tc.language3 = kLang3[tc.language];
        tc.programmeType = std::max(0, std::min(15, (int)r.o("drm.ptype", 10)));
        {   // the clock of SDC type 8: now, in UTC
            const std::time_t now = std::time(nullptr);
            std::tm u{};
#ifdef _WIN32
            gmtime_s(&u, &now);
#else
            gmtime_r(&now, &u);
#endif
            tc.year = u.tm_year + 1900; tc.month = u.tm_mon + 1; tc.day = u.tm_mday; tc.hour = u.tm_hour; tc.minute = u.tm_min;
        }
        tc.sdcMode = r.o("drm.sdcq", 0) > 0.5 ? 1 : 0;
        tc.sendTime = r.o("drm.time", 1) > 0.5;
        if (r.o("drm.textOn", 1) < 0.5) tc.textMessage = false;
        tc.messages = drmTextMessages(tc.text);
        tc.country2 = txCountryCode((int)r.o("drm.country", 0));
        {   // SDC type 3: other frequencies of the same programme, in kHz (above 32767 kHz in steps of 10 kHz)
            std::vector<uint8_t> e = {0x00};
            for (const char* k : {"drm.af1", "drm.af2", "drm.af3"}) {
                const double khz = r.o(k, 0);
                if (khz < 1) continue;
                const uint32_t v = khz > 32767 ? 0x8000u | (uint32_t)std::min(32767.0, std::round(khz / 10)) : (uint32_t)std::lround(khz);
                e.push_back((uint8_t)(v >> 8)); e.push_back((uint8_t)v);
            }
            if (e.size() > 1) tc.extraEntities.push_back({3, e});
        }
    }

    void dataServices() {
        const std::string label = r.network.empty() ? tc.label : r.network.substr(0, 16);
        auto addRow = [&](const char* what, int app, int packets, std::shared_ptr<DrmDataSource> src, bool extra) {
            DrmMoreData d;
            d.app = app; d.packets = packets; d.label = label; d.source = std::move(src);
            rows.push_back({what, std::move(d), extra});
        };
        std::string err;
        int app = 0;
        if (!r.path.empty()) {
            if (auto src = makeDrmFileSource(r.path, app, err)) addRow("the slide show or website", app, std::max(1, (int)r.o("drm.dataRate", 4)), src, false);
            addNote(err);
        }
        if (!r.logo.empty()) {
            auto src = makeDrmFileSource(r.logo, app, err);
            if (src && app == 0x44A) { addRow("the news pages", app, std::max(1, (int)r.o("drm.newsRate", 2)), src, false); addNote(err); }
            else addNote("The news pages must be a text file of at most 256 kB with something in it: they are not sent.");
        }
        if (r.o("drm.more", 0) > 0.5) {
            const int packets = std::max(1, (int)r.o("drm.moreRate", 2));
            const std::string guide = r.txt("drm.guide"), tpeg = r.txt("drm.tpeg"), second = r.txt("drm.slides2");
            if (guide.find_first_not_of(" \t\r\n") != std::string::npos) {
                std::vector<int> bad;
                const auto list = drmParseGuide(guide, drm::dateToMjd(tc.year, tc.month, tc.day), bad);
                std::vector<std::string> lines(1);
                for (const char c : guide) { if (c == '\n') lines.emplace_back(); else if (c != '\r') lines.back() += c; }
                for (size_t i = 0; i < bad.size() && i < 3; i++)
                    addNote("Line " + std::to_string(bad[i]) + " of the programme guide is not a programme: " + (bad[i] >= 1 && (size_t)bad[i] <= lines.size() ? lines[(size_t)bad[i] - 1] : std::string()) + ".");
                if (bad.size() > 3) addNote(std::to_string(bad.size() - 3) + " more lines of the programme guide are not programmes.");
                if (auto src = makeDrmEpgSource({{tc.serviceId, tc.label, list}})) addRow("the programme guide", 0x007, packets, src, true);
                else addNote("The programme guide has no programme: it is not sent.");
            }
            if (!tpeg.empty()) {
                err.clear();
                if (auto src = makeDrmTpegFileSource(tpeg, err)) addRow("the TPEG data", 0x004, packets, src, true);
                addNote(err);
            }
            if (!second.empty()) {
                err.clear();
                if (auto src = makeDrmFileSource(second, app, err)) addRow("the second slide show or website", app, packets, src, true);
                addNote(err);
            }
        }
    }

    // the first `most` of them into the configuration
    void useRows(DrmTxConfig& c, size_t most) {
            c.dataApp = 0; c.dataSource = nullptr; c.moreData.clear();
            for (size_t i = 0; i < rows.size() && i < most; i++) {
                const DrmMoreData& d = rows[i].d;
                if (i) c.moreData.push_back(d);
                else { c.dataApp = d.app; c.dataPackets = d.packets; c.dataLabel = d.label; c.dataSource = d.source; }
            }
    }

    void secondStation() {
        DrmSecondAudio& a2 = tc.audio2;
        a2.on = true;
        a2.sharePercent = std::max(1, std::min(99, (int)r.o("drm.st2share", 50)));
        auto cut = [](std::string t, size_t n) {   // never inside a letter
            if (t.size() > n) { while (n > 0 && ((unsigned char)t[n] & 0xC0) == 0x80) n--; t.resize(n); }
            return t;
        };
        const std::string name = r.txt("drm.st2name");
        a2.label = name.empty() ? cut(tc.label, 14) + " 2" : cut(name, 16);
        a2.serviceId = (uint32_t)r.o("drm.st2sid", 0xE12340) & 0xFFFFFF;
        if (a2.serviceId == 0 || ((a2.serviceId - tc.serviceId) & 0xFFFFFF) < 4) {   // the first station and its data services have these
            a2.serviceId = (tc.serviceId + 4) & 0xFFFFFF;
            if (a2.serviceId == 0) a2.serviceId = 1;
            char id[8];
            snprintf(id, sizeof id, "%06X", (unsigned)a2.serviceId);
            addNote(std::string("The ID of the second station is taken by the first station or its data services: ") + id + " is sent.");
        }
        a2.language = tc.language; a2.language3 = tc.language3; a2.country2 = tc.country2; a2.programmeType = tc.programmeType;
        a2.audioRateHz = tc.audioRateHz;
        a2.audioMode = r.o("drm.st2stereo", 0) > 0.5 ? 2 : 0;
        useRows(tc, 2);
        if (a2.audioMode == 2 && !DrmTransmitter(tc, nullptr).ok()) {
            a2.audioMode = 0;
            if (DrmTransmitter(tc, nullptr).ok()) addNote("There is no room for stereo on the second station: its sound is mono.");
        }
        if (!DrmTransmitter(tc, nullptr).ok()) {
            station2 = a2.on = false;
            addNote("There is no room for the sound of the second station in this channel: it is left out. Choose a wider channel, slower data services or another share.");
        }
    }

    // no more data services than a signal can have, and none of the extra ones when the sound has no room beside them
    void fitDataServices() {
        const size_t most = station2 ? 2 : 3;
        while (rows.size() > most) {
            addNote(std::string("Not sent: ") + rows.back().what + (station2 ? ". A signal with two stations has at most two data services." : ". A signal has at most three data services."));
            rows.pop_back();
        }
        useRows(tc, most);
        while (!rows.empty() && rows.back().extra && !DrmTransmitter(tc, nullptr).ok()) {
            addNote(std::string("Not sent: ") + rows.back().what + ". There is no room for it beside the sound in this channel.");
            rows.pop_back();
            useRows(tc, most);
        }
    }

    // xHE-AAC through a user-installed exhale
    void xheSound() {
        DrmTxConfig x = tc;
        const double cap = drmXheCapacityKbps(x);
        const int want = (int)r.o("drm.xhech", 0);           // 0 auto, 1 mono, 2 stereo
        int ch = want == 2 ? 2 : 1;
        if (want == 0 && xhePresetFor(cap, 2) >= 1) ch = 2;   // stereo only with room for at least preset b
        int preset = xhePresetFor(cap, ch);
        if (preset < 0 && ch == 2) { ch = 1; preset = xhePresetFor(cap, 1); }
        std::string err;
        const std::string f = r.file;
        std::string ext = f.size() > 4 ? f.substr(f.size() - 4) : std::string();
        for (char& c : ext) c = (char)std::tolower((unsigned char)c);
        if (r.audioSrc == 1 && (ext == ".m4a" || ext == ".mp4")) audio = makeDrmXheM4aSource(x, f, err);   // already xHE-AAC: as it is
        if (!audio && preset < 0) err = "the channel leaves " + std::to_string((int)cap) + " kbit/s, xHE-AAC needs about 19 (choose a wider channel, 64-QAM or weaker protection)";
        else if (!audio && r.audioSrc == 1) { err.clear(); audio = makeDrmXheFileEncoded(x, f, preset, ch, err, 600); }
        else if (!audio && r.pullAudio) { err.clear(); audio = makeDrmXheLiveSource(x, r.pullAudio, preset, ch, err); }
        if (audio && DrmTransmitter(x, nullptr).ok()) {
            tc = x;
            addNote(audio->describe() + ", channel " + std::to_string((int)cap) + " kbit/s.");
        } else {
            audio.reset();
            const XheEncoderStatus st = xheEncoderStatus();
            addNote("xHE-AAC: " + (err.empty() ? std::string("the encoder refused") : err) +
                    (st.any() ? std::string() : std::string(" Get exhale with the button under Audio coding.")) + " Sent as AAC instead.");
        }
    }

    void aacSound() {
        if (r.o("drm.stereo", 0) > 0.5) {
            tc.audioMode = 2;
            if (!DrmTransmitter(tc, nullptr).ok()) { tc.audioMode = 0; addNote("There is no room for stereo in this channel: the sound is mono."); }
        }
        const int uep = (int)r.o("drm.uep", 0);
        if (uep > 0 && tc.mode != drm::kModeE && !drmSetHigherProtection(tc, uep - 1)) addNote("There is no room for the stronger protection of the sound's main part in this channel.");
        if (r.pullAudio && (r.audioSrc == 0 || r.audioSrc == 1)) audio = makeDrmAacPullSource(tc, r.pullAudio);
        else if (r.audioSrc == 2 && s.modeOpt[5] == 1) {   // the test tone: its own pitch and level
            const double step = 2 * M_PI * (r.toneHz > 0 ? r.toneHz : 1000) / 48000, amp = std::pow(10.0, r.o("drm.toneDb", -6) / 20);
            audio = makeDrmAacPullSource(tc, [step, amp, ph = 0.0](float* st, int n) mutable {
                for (int i = 0; i < n; i++) { st[2 * i] = st[2 * i + 1] = (float)(amp * std::sin(ph)); ph = std::fmod(ph + step, 2 * M_PI); }
                return n;
            });
        }
        else audio = makeDrmAacSource(tc, r.audioSrc == 3 ? 2 : std::max(0, std::min(2, s.modeOpt[5])));
    }

    // the second station: its file over and over, or the test melody
    void secondSound() {
        const DrmTxConfig c2 = drmSecondAudioConfig(tc);
        const std::string file = r.txt("drm.st2file");
        const int ch = tc.audio2.audioMode == 2 ? 2 : 1;
        std::vector<float> pcm;
        std::string err;
        if (file.empty()) addNote("The second station has no sound file: it sends the test melody.");
        else if (!drmDecodeSoundFile(file, ch, 600, pcm, err) || pcm.size() < (size_t)ch) addNote("The sound file of the second station cannot be used (" + err + "): it sends the test melody.");
        else audio2 = makeDrmAacPullSource(c2, [pcm = std::move(pcm), ch, at = (size_t)0](float* st, int n) mutable {
            for (int i = 0; i < n; i++) {
                st[2 * i] = pcm[at]; st[2 * i + 1] = pcm[at + (size_t)ch - 1];
                at += (size_t)ch;
                if (at + (size_t)ch > pcm.size()) at = 0;
            }
            return n;
        });
        if (!audio2) audio2 = makeDrmAacSource(c2, 0);
    }

    Synth make(double rate) {
        station();
        dataServices();
        station2 = r.o("drm.st2", 0) > 0.5;
        if (station2) secondStation();
        fitDataServices();
        if (r.o("drm.codec", 0) > 0.5 && (r.audioSrc == 0 || r.audioSrc == 1)) xheSound();
        if (!audio) aacSound();
        std::string& shown = const_cast<TxRequest&>(r).fileNote;
        shown = note;
        if (tc.audioCoding == 0 && !DrmTransmitter(tc, nullptr).ok()) {   // no room for the sound (a narrow channel with strong protection, or the slide show on top)
            shown = "This bandwidth, modulation and protection leave no room for the sound" + std::string(tc.dataApp ? " and the data services" : "") +
                                                 ": the usual signal (mode B, 10 kHz, 64-QAM) is sent. Choose a wider channel, 64-QAM or weaker protection.";
            return makeDrmSynth(tc, s, rate);   // DrmSynth falls back to the usual signal with the label and text
        }
        if (station2) {
            secondSound();
            shown = note;
        }
        return makeDrmSynth(tc, s, rate, std::move(audio), std::move(audio2));
    }
};

// One sound for two takers (the FM programme and the DRA+ encoder of a CDR station), which ask at different times: each gets all of it, in order
class SoundTee {
public:
    explicit SoundTee(std::function<int(float*, int)> pull) : pull_(std::move(pull)) {}
    void read(int taker, float* st, int n) {
        std::deque<float>& q = q_[taker];
        const size_t want = (size_t)n * 2;
        if (q.size() < want) {
            buf_.assign(want - q.size(), 0.f);
            pull_(buf_.data(), (int)(buf_.size() / 2));
            for (int t = 0; t < 2; t++) q_[t].insert(q_[t].end(), buf_.begin(), buf_.end());
        }
        std::copy(q.begin(), q.begin() + (std::ptrdiff_t)want, st);
        q.erase(q.begin(), q.begin() + (std::ptrdiff_t)want);
        std::deque<float>& other = q_[1 - taker];      // a taker that has stopped (or never starts) must not fill the memory
        if (other.size() > kMost) other.erase(other.begin(), other.end() - (std::ptrdiff_t)kMost);
    }
private:
    static constexpr size_t kMost = 2 * 48000 * 4;     // 4 s: far more than the logical frame (640 ms) the encoder is ahead
    std::function<int(float*, int)> pull_;
    std::deque<float> q_[2];
    std::vector<float> buf_;
};

// CDR: the station's name, text and sound. The digital sound is DRA+: a saved stream as it is, or the sound input through the encoder add-on the
// user installed (cdr_dra_enc.h). The FM programme of the hybrid spectrum modes needs neither. Nothing set: the same station with a default
// name and text and the test tone, as DRM and DAB do.
Synth cdrPayload(const TxRequest& r, const SynthConfig& s, double rate, std::string& err) {
    CdrTxConfig c = cdrTxConfigFrom(s);
    std::string note;
    auto addNote = [&note](const std::string& t) { if (!t.empty()) note += (note.empty() ? "" : " ") + t; };
    c.networkId = (uint64_t)std::max(0.0, r.o("cdr.nid", 0x100));
    c.serviceA = (uint16_t)std::clamp((int)r.o("cdr.sid", 0x1001), 1, 0xFFFD);
    c.serviceB = (uint16_t)(c.serviceA + 1);
    c.serviceText = (uint16_t)(c.serviceA + 2);
    if (const double hz = r.tune.centerHz; hz > 0) c.freq10Hz = (uint32_t)std::llround(std::min(hz / 10, 4294967295.0));
    if (const std::string code = upper(r.txt("cdr.country")); !code.empty()) {
        if (code.size() == 3 && std::all_of(code.begin(), code.end(), [](char ch) { return ch >= 'A' && ch <= 'Z'; })) c.country = code;
        else addNote("The country must be three letters, for example CHN: CHN is sent.");
    }
    const std::string stream = r.txt("cdr.stream");
    const bool live = r.pullAudio && (r.audioSrc == 0 || r.audioSrc == 1);
    c.ownContent = true;
    if (!r.name.empty()) c.network = r.name;
    if (!r.text.empty() || !r.name.empty()) c.text = r.text;   // nothing typed: the default name and text
    c.textService = true;

    const double step = 2 * M_PI * (r.toneHz > 0 ? r.toneHz : 1000) / 48000;
    std::function<int(float*, int)> pull = r.pullAudio;
    if (r.audioSrc == 3) pull = [](float* st, int n) { std::fill(st, st + 2 * n, 0.f); return n; };
    else if (!live) pull = [step, ph = 0.0](float* st, int n) mutable {
        for (int i = 0; i < n; i++) { st[2 * i] = st[2 * i + 1] = 0.5f * (float)std::sin(ph); ph = std::fmod(ph + step, 2 * M_PI); }
        return n;
    };
    auto sound = std::make_shared<SoundTee>(pull);
    const bool fm = c.sm >= 9 && s.modeOpt[6] == 0;
    if (fm) c.fmAudio = [sound](float* st, int n) { sound->read(0, st, n); };

    if (!stream.empty()) {
        constexpr size_t kMost = 64u << 20;
        std::ifstream f(std::filesystem::u8path(stream), std::ios::binary);
        std::vector<uint8_t> bytes(kMost);
        f.read((char*)bytes.data(), (std::streamsize)bytes.size());
        bytes.resize((size_t)std::max<std::streamsize>(0, f.gcount()));
        auto units = std::make_shared<std::vector<std::vector<uint8_t>>>(cdr::splitDraUnits(bytes));
        const cdr::DraFormat fmt = units->empty() ? cdr::DraFormat() : cdr::draFormat(units->front().data(), units->front().size());
        if (!fmt.sampleRate) addNote("The DRA+ file cannot be used: there is no DRA+ sound in it.");
        else {
            c.audioRate = fmt.sampleRate;
            c.audioChannels = fmt.channels;
            c.audioUnits = [units, at = (size_t)0](std::vector<uint8_t>& u) mutable { u = (*units)[at++ % units->size()]; return true; };
        }
    }
    std::string problem;
    if (!c.audioUnits && cdr::draEncAvailable(nullptr, &problem)) {
        // the room for sound: what the signal carries less the text, the tables around the sound units and a tenth for an uneven bit rate
        const double bytes = CdrTransmitter(cdrTxConfigFrom(s)).plan().capacityBytes - 300.0 - (double)std::min<size_t>(c.text.size(), 500);
        const double room = bytes * 8 / 0.64 / 1000 * 0.9;
        int kbps = (int)r.o("cdr.kbps", 0);
        if (kbps <= 0) { kbps = 16; for (int k : {24, 32, 40, 48, 56, 64, 80, 96, 128}) if (k <= room) kbps = k; }
        int hz = (int)r.o("cdr.arate", 0);
        if (hz <= 0) hz = kbps < 64 ? 24000 : kbps < 96 ? 32000 : 48000;
        int ch = (int)r.o("cdr.ach", 0);
        if (ch <= 0) ch = kbps < 32 ? 1 : 2;
        auto feed = std::make_shared<cdr::DraFeed>(hz, ch, kbps * 1000);
        if (feed->ok() && feed->frameSamples() != 1024) problem = "its frames are not 1024 samples long";
        else if (!feed->ok()) problem = feed->problem();
        else {
            c.audioRate = hz;
            c.audioChannels = ch;
            c.audioUnits = [sound, feed, hz, ch, kbps, st = std::vector<float>(2048)](std::vector<uint8_t>& u) mutable {
                if (!feed->ok()) feed = std::make_shared<cdr::DraFeed>(hz, ch, kbps * 1000);   // it failed: a new one, at most once in a logical frame
                for (int i = 0; i < 64 && feed->ok(); i++) {                                  // the first unit can take a few blocks
                    if (feed->take(u)) return true;
                    sound->read(1, st.data(), 1024);
                    feed->push(st.data(), 1024);
                }
                return feed->take(u);
            };
        }
    }
    if (!c.audioUnits) {
        addNote(problem.empty() ? std::string("No DRA+ encoder is installed.") : "The DRA+ encoder cannot be used: " + problem + ".");
        addNote(fm ? "The sound goes out on the analog FM signal only, the digital programme has none."
                   : "This signal has no analog FM, so no sound is sent. Pick a spectrum mode with FM, or a saved DRA+ file.");
    }
    auto gen = makeCdrStation(c, s, rate);
    if (!gen) { err = "CDR cannot be sent at this sample rate."; return nullptr; }
    addNote(gen->note());
    const_cast<TxRequest&>(r).fileNote = note;
    return gen;
}

// AM stereo (C-QUAM): the microphone or a file in stereo, or the left / right test tones
Synth amStereoPayload(const TxRequest& r, double rate) {
    CquamTxConfig c;
    c.carrierHz = -cquamTuning().tuneOffsetHz;
    if (r.pullAudio && (r.audioSrc == 0 || r.audioSrc == 1)) { auto pull = r.pullAudio; c.pull48k = [pull](float* st, int n) { pull(st, n); }; }
    else if (r.audioSrc == 3) c.pull48k = [](float* st, int n) { std::memset(st, 0, (size_t)n * 2 * sizeof(float)); };
    c.stereo = r.o("cquam.stereo", 0) < 0.5;
    c.depth = r.o("cquam.depthPct", 90) / 100.0;
    static const double bw[] = {4500, 5000, 7500, 10000, 15000, 20000};
    c.audioBwHz = bw[std::clamp((int)r.o("cquam.bw", 1), 0, 5)];
    c.pilotPct = r.o("cquam.pilotPct", 5);
    c.testSound = (int)r.o("cquam.sound", 0);
    return makeCquamTxSynth(c, rate);
}

// DSC was chosen: a DSC call, never NAVTEX (no MMSI given: the test identity 247000000)
Synth marineDscPayload(const TxRequest& r, const SynthConfig& s, double rate) {
    const int svc = s.modeOpt[0];
    std::string digits;
    const std::string raw = r.callsign.empty() ? r.text : r.callsign;
    for (char c : raw) if (std::isdigit((unsigned char)c)) digits += c;
    char mmsi[16];
    if (r.address) snprintf(mmsi, sizeof mmsi, "%09u", (unsigned)(r.address % 1000000000u));
    else {
        if (digits.size() < 5) digits = "247000000";
        while (digits.size() < 9) digits.insert(digits.begin(), '0');
        if (digits.size() > 9) digits.resize(9);
        snprintf(mmsi, sizeof mmsi, "%s", digits.c_str());
    }
    return makeMarineSynthDsc(s, rate, mmsi, svc == 4);
}

Synth acarsPayload(const TxRequest& r, const SynthConfig& s, double rate) {
    AcarsGenOptions o;
    o.aircraft = 1;
    o.uplinks = false;
    o.positions = false;
    o.cfoSpreadHz = 0;
    o.channelsHz = {131.525e6};
    o.rateFactor = 4;
    o.text = r.text.empty() ? "HELLO ACARS" : r.text;
    o.reg = r.callsign.empty() ? "A6-TX1" : r.callsign;
    return makeAcarsSynthEx(o, s, rate);
}

Synth vdl2Payload(const TxRequest& r, const SynthConfig& s, double rate) {
    Vdl2GenOptions o;
    o.aircraft = 1;
    o.channelsHz = {136.975e6};
    o.rateFactor = 4;
    o.cfoSpreadHz = 0;
    o.text = r.text.empty() ? "HELLO VDL2" : r.text;
    o.reg = r.callsign.empty() ? "G-TEST" : r.callsign;
    return makeVdl2SynthEx(o, s, rate);
}

Synth hfdlPayload(const TxRequest& r, const SynthConfig& s, double rate) {
    HfdlGenOptions o;
    o.aircraft = 1;
    o.channelsHz = {8.927e6};
    o.gsIds = {1};
    o.rateFactor = 4;
    o.cfoSpreadHz = 0;
    o.text = r.text.empty() ? "HELLO HFDL" : r.text;
    o.reg = r.callsign.empty() ? "N1TEST" : r.callsign;
    return makeHfdlSynthEx(o, s, rate);
}

Synth samePayload(const TxRequest& r, double rate) {
    SameGenConfig c;
    c.rate = rate;
    c.snrDb = 200;
    c.cfoHz = 0;
    c.tuneOffsetHz = sameTuning().tuneOffsetHz;
    SameGenMessage msg;
    msg.text = r.text.find("ZCZC") == 0 ? r.text : "ZCZC-WXR-RWT-000000+" + r.text + "-";
    msg.repeats = 3;
    msg.toneSec = 0;
    c.messages = {msg};
    return std::make_unique<WrapGen<SameGenerator>>(std::make_unique<SameGenerator>(c), rate);
}

Synth alePayload(const TxRequest& r, double rate) {
    AleGenConfig c;
    c.rate = rate;
    c.dialOffsetHz = -aleTuning().tuneOffsetHz;
    c.snrDb = 20;          // sets the tone level against the 0.02 reference (unchanged)
    c.noiseSigma = 0;      // but no noise: it filled the whole span, above the signal's own power
    c.repeat = true;
    AleGenCall g;
    g.kind = AleGenCall::Amd;
    g.from = r.callsign.empty() ? "N0CALL" : upper(r.callsign);
    g.to = r.dest.empty() ? "CQ" : upper(r.dest);
    g.text = r.text.empty() ? "TEST" : r.text;
    g.answer = false;
    c.calls = {g};
    return std::make_unique<WrapGen<AleGenerator>>(std::make_unique<AleGenerator>(c), rate);
}

Synth vorPayload(const TxRequest& r, const SynthConfig& s, double rate) {
    VorGenConfig c;
    c.rate = rate;
    c.dialOffsetHz = -vorTuning().tuneOffsetHz;
    c.snrDb = 99;
    c.ident = upper(r.callsign).substr(0, 4);
    c.voice = false;
    c.kind = std::max(0, std::min(6, s.modeOpt[0]));   // the navaid and its radial / DDM chosen with the ident (they were the demo's only)
    if (c.kind <= 1) c.radialDeg = s.modeVal[0];
    else if (c.kind <= 3) c.ddm = s.modeVal[0];
    return std::make_unique<WrapGen<VorGenerator>>(std::make_unique<VorGenerator>(c), rate);
}

// Meshtastic text from the user's own node identity (mesh_tx.h); warnings only, never a refusal
Synth meshtasticPayload(const TxRequest& r, double rate) {
    MeshLoraSettings ls;
    if (!meshtasticPreset(r.mesh.preset.empty() ? "LongFast" : r.mesh.preset, ls)) meshtasticPreset("LongFast", ls);
    LoraRawGenConfig c;
    c.rate = rate;
    c.dialOffsetHz = -meshTuning().tuneOffsetHz;
    c.snrDb = 99;
    c.loop = true;
    for (const MeshTxFrame& f : meshTxPackets(r.mesh, r.text, (uint32_t)std::chrono::system_clock::now().time_since_epoch().count() | 1u)) {
        LoraRawGenFrame g;
        g.p.sf = ls.sf; g.p.bwHz = ls.bwHz; g.p.cr = ls.cr; g.p.preamble = ls.preamble; g.p.syncWord = ls.syncWord; g.p.ldro = ls.ldro;
        g.p.crc = true;
        g.payload = f.bytes;
        g.gapSec = 2.0;
        c.frames.push_back(std::move(g));
    }
    if (c.frames.empty()) return nullptr;
    return std::make_unique<WrapGen<LoraRawGenerator>>(std::make_unique<LoraRawGenerator>(c), rate);
}

Synth loraRawPayload(const TxRequest& r, double rate, std::string& err) {
    const bool hex = r.o("lora.payloadFormat", 0) > 0.5;
    const bool implicit = r.o("lora.header", 0) > 0.5;
    if (!hex && r.text.empty()) {
        if (implicit) err = "Enter a payload to generate an implicit LoRa frame.";
        return nullptr;
    }

    LoraRawGenConfig c;
    c.rate = rate;
    c.dialOffsetHz = -loraRawTuning().tuneOffsetHz;
    c.snrDb = 99;
    LoraRawGenFrame f;
    constexpr size_t maxPayloadBytes = 255;
    if (hex) {
        std::string digits;
        for (unsigned char ch : r.text) if (!std::isspace(ch) && ch != ':') digits += (char)ch;
        if (digits.empty()) err = "Enter at least one byte in HEX Payload.";
        else if (digits.size() > maxPayloadBytes * 2) err = "LoRa HEX Payload must be at most 255 bytes.";
        else if (!meshcrypto::hexDecode(digits, f.payload)) err = "LoRa HEX Payload needs complete pairs of hex digits (0-9, A-F).";
        if (!err.empty()) return nullptr;
    } else {
        f.payload.assign(r.text.begin(), r.text.begin() + std::min(r.text.size(), maxPayloadBytes));
    }

    // The common LoRa keys also serve LoRa APRS's own settings.
    const int bwIndex = std::clamp((int)std::lround(r.o("lora.bwIdx", 1)), 0, (int)kLoraRawBandwidths.size() - 1);
    f.p.sf = std::clamp((int)std::lround(r.o("lora.sf", 7)), 5, 12);
    f.p.bwHz = loraRawBwHz(kLoraRawBandwidths[(size_t)bwIndex].setting);
    f.p.cr = std::max(5, std::min(8, (int)std::lround(r.o("lora.cr", 5))));
    f.p.preamble = std::max(6, std::min(65535, (int)std::lround(r.o("lora.preamble", 8))));
    if (r.o("lora.syncMode", 0) > 0.5) {
        const int maxBin = (1 << f.p.sf) - 1;
        const double bin1 = std::round(r.o("lora.syncBin1", 8));
        const double bin2 = std::round(r.o("lora.syncBin2", 16));
        if (!(bin1 >= 0 && bin1 <= maxBin && bin2 >= 0 && bin2 <= maxBin)) {
            err = "LoRa sync bins must be in 0-" + std::to_string(maxBin) + " for SF" + std::to_string(f.p.sf);
            return nullptr;
        }
        f.p.syncBins[0] = (int)bin1;
        f.p.syncBins[1] = (int)bin2;
    } else {
        f.p.syncWord = (uint8_t)std::clamp((int)std::lround(r.o("lora.sync", 0x12)), 0, 255);
    }
    f.p.crc = r.o("lora.crc", 1) > 0.5;
    f.p.implicitHdr = implicit;
    if (implicit) f.p.implicitLen = (int)f.payload.size();
    const double ldro = r.o("lora.ldro", -1);
    f.p.ldro = ldro < 0 ? meshLoraLdro(f.p.sf, f.p.bwHz) : ldro > 0.5;
    f.gapSec = std::max(0.1, r.o("lora.gapSec", 2));
    c.frames.push_back(std::move(f));
    return std::make_unique<WrapGen<LoraRawGenerator>>(std::make_unique<LoraRawGenerator>(c), rate);
}

Synth dectPayload(const TxRequest& r, double rate) {
    DectGenConfig c;
    c.rate = rate;
    c.snrDb = 99;
    c.dialOffsetHz = -dectTuning().tuneOffsetHz;
    DectGenBase b;
    b.rfpi = r.address;
    c.bases = {b};
    return std::make_unique<WrapGen<DectGenerator>>(std::make_unique<DectGenerator>(c), rate);
}

Synth broadcastFmPayload(const TxRequest& r, double rate) {
    FmGenConfig g;
    float fmOutLevel = 0.3f;
    g.rate = rate;
    g.cnrDb = 200;
    g.leftHz = r.toneHz > 0 ? r.toneHz : 1000;
    g.rightHz = r.toneHz > 0 ? r.toneHz * 3 : 3000;
    g.preemphUs = r.preemphUs > 0 ? r.preemphUs : 50;
    g.deviationHz = r.deviationHz > 0 ? r.deviationHz : 75000;
    g.pi = r.rdsPi ? r.rdsPi : 0x4A21;
    // the advanced parameters (bfm.* keys of the panel): stereo and the pilot, the RDS, the programme type and flags, the test tones and the output level
    g.stereo = r.o("bfm.stereo", 1) > 0.5;
    g.pilotPct = r.o("bfm.pilotPct", 9);
    g.rds = r.o("bfm.rds", 1) > 0.5;
    g.rdsDevKhz = r.o("bfm.rdsDevKhz", 2);
    g.rds2 = r.o("bfm.rds2", 0) > 0.5;
    g.rds2DevKhz = r.o("bfm.rds2DevKhz", 2);
    if (g.rds2) g.logo = loadBin(r.logo);
    g.pty = (int)r.o("bfm.pty", 10);
    g.tp = r.o("bfm.tp", 1) > 0.5;
    g.ta = r.o("bfm.ta", 0) > 0.5;
    g.music = r.o("bfm.music", 1) > 0.5;
    g.leftAmp = (float)r.o("bfm.leftAmp", 0.5);
    g.rightAmp = (float)r.o("bfm.rightAmp", 0.5);
    if (r.o("bfm.rightHz", 0) > 0) g.rightHz = r.o("bfm.rightHz", 0);
    fmOutLevel = (float)r.o("bfm.level", 0.3);
    if (!r.name.empty()) { g.ps = r.name; if (g.ps.size() < 8) g.ps.append(8 - g.ps.size(), ' '); if (g.ps.size() > 8) g.ps.resize(8); }
    if (!r.text.empty()) g.rt = r.text;
    if (r.pullAudio) {
        auto pull = r.pullAudio;
        g.pull48k = [pull](float* st, int n) { if (pull) pull(st, n); else memset(st, 0, (size_t)n * 2 * sizeof(float)); };
    }
    {   // live RDS (rds_live.h): the request's values start it; the panel, the REST / MCP / text port and a watched file change it while on the air
        RdsState rs;
        rs.ps = g.ps; rs.ps.resize(8, ' '); rs.rt = g.rt; rs.pi = g.pi; rs.pty = g.pty; rs.tp = g.tp; rs.ta = g.ta; rs.music = g.music;
        rs.ct = r.o("bfm.ct", 0) > 0.5;
        RdsLive::global().seed(rs);
        TxStation::global().pushRds();   // the station's name and what plays now (tx_station.h), when the station is used
        g.live = std::shared_ptr<RdsLive>(&RdsLive::global(), [](RdsLive*) {});
    }
    return std::make_unique<FmWrap>(g, rate, fmOutLevel);
}

} // namespace

std::unique_ptr<ModeSynth> makeTxPayloadSynth(const TxModeSpec& m, const TxRequest& r, const SynthConfig& s, double rate, std::string& err) {
    switch (m.stdMode) {
    case 4:
        return dabPayload(r, s, rate);
    case 7:
        return broadcastFmPayload(r, rate);
    case 10:
        return analogTvPayload(m, r, s, rate);
    case 11:
        return dmrPayload(m, r, s, rate);
    case 12:
        return DrmPayload(r, s).make(rate);
    case 13:
        if (!r.callsign.empty()) return std::make_unique<AdsbIdent>(rate, r.address, upper(r.callsign));
        break;
    case 15:
        if (!r.callsign.empty() || !r.text.empty()) return makeSondeSynthEx(s, rate, r.callsign.empty() ? r.text : r.callsign, r.lat, r.lon);
        break;
    case 16:
        if (r.address || !r.callsign.empty() || !r.name.empty() || r.lat != 0 || r.lon != 0) return aisVessel(r, s, rate);
        break;
    case 17:
        if ((s.modeOpt[0] == 2 || s.modeOpt[0] == 4) && (!r.text.empty() || r.address || !r.callsign.empty())) return marineDscPayload(r, s, rate);
        if (s.modeOpt[0] != 2 && s.modeOpt[0] != 4 && !r.text.empty()) return makeMarineSynthNavtex(s, rate, r.text);
        break;
    case 18:
        if (!r.text.empty() || !r.callsign.empty()) return acarsPayload(r, s, rate);
        break;
    case 24:
        return cdrPayload(r, s, rate, err);
    case 22:   // LoRa APRS and Meshtastic: the same engine mode, their own packets
        if (m.id && !strcmp(m.id, "loraaprs")) return loraAprsSynth(r, s, rate);
        if (!r.text.empty() && !r.analogVoice)
            if (auto mesh = meshtasticPayload(r, rate)) return mesh;
        break;
    case 23:
        return hdRadioPayload(r, s, rate);
    case 25:
        if (r.address || !r.text.empty()) return makePagerSynthPage(s, rate, r.baudIdx, r.address, r.function, r.text.empty() ? kPagerTone : kPagerAlpha, r.text);
        break;
    case 26:
        if (!r.callsign.empty()) return aprsPayload(r, s, rate);
        break;
    case 27:
        return hfDigitalPayload(m, r, s, rate);
    case 28:
    case 55:
        return makeTxVoiceSynth(m, r, rate);
    case 29:
        if (!r.text.empty() || !r.callsign.empty()) return vdl2Payload(r, s, rate);
        break;
    case 32:
        if (!r.callsign.empty()) return vorPayload(r, s, rate);
        break;
    case 33:
        if (!r.callsign.empty() || r.pullAudio || r.analogVoice) return m17Payload(m, r, rate);
        break;
    case 35:
        if (!r.callsign.empty() && !r.analogVoice) return dstarPayload(r, rate);
        break;
    case 36:
        if (!r.text.empty()) return cwPayload(r, rate);
        break;
    case 37:
        if (!r.text.empty() || !r.callsign.empty()) return hfdlPayload(r, s, rate);
        break;
    case 38:
        if (!r.text.empty()) return pskPayload(r, rate);
        break;
    case 39:
        if (!r.callsign.empty() || !r.text.empty()) return js8Payload(r, rate);
        break;
    case 40:
        if (r.address && !r.analogVoice) return nxdnPayload(r, rate);
        break;
    case 47:
        if (r.address && !r.analogVoice) return dpmrPayload(r, rate);
        break;
    case 49:
        return macPayload(r, s, rate);
    case 51:
        if (!r.callsign.empty() || !r.text.empty() || !r.dest.empty()) return alePayload(r, rate);
        break;
    case 52:
        if (r.address && !r.analogVoice) return p25Payload(r, rate);
        break;
    case 63:
        if (!r.callsign.empty() || !r.text.empty()) return cubesatPayload(r, s, rate);
        break;
    case 73:
        return loraRawPayload(r, rate, err);
    case 78:
        if (!r.text.empty()) return samePayload(r, rate);
        break;
    case 80:
        if (r.address) return dectPayload(r, rate);
        break;
    case 103:
        return fpvPayload(r, s, rate);
    case 109:
        return amStereoPayload(r, rate);
    default:
        break;
    }
    // no text or identity of its own: analog NFM of mic/file when asked, else the demo (nullptr)
    if (r.analogVoice || r.pullAudio) return makeTxVoiceSynth(m, r, rate);
    return nullptr;
}

} // namespace dect2
