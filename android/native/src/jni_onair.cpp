// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// JNI bridge: the Android app talks to the desktop receiver library (dect2::Engine) through these functions only.
// One engine for the whole process. Receive only: nothing here transmits.
#include <jni.h>
#include <android/log.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <ctime>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include "dect2/power/power.h"
#include "dect2/audio/audioout.h"
#include "dect2/common/verbose_log.h"
#include "dect2/engine/engine.h"
#include "dect2/source/gain.h"
#include "dect2/source/iq_file.h"
#include "dect2/engine/mode_tuning.h"
#include "dect2/engine/rate_choice.h"
#include "dect2/engine/mode_registry.h"
#include "dect2/net/netradio.h"
#include "dect2/net/remote_api.h"
#include "dect2/general/general_rx.h"
#include "dect2/fm/fm_rx.h"
#include "results_json.h"
#include "dect2/cdr/cdr_rx.h"
#include "dect2/drm/drm_rx.h"
#include "dect2/cdr/cdr_dra.h"
#include "dect2/codec/codec_paths.h"
#include "dect2/hdr/hdr_hdc.h"
#include "dect2/nxdn/nxdn_ambe.h"
#include "dect2/dstar/dstar_ambe.h"
#include "dect2/p25/p25_imbe.h"
#include "dect2/codec/codec_import.h"
#include "dect2/codec/codec_registry.h"
#include <cstdio>
#include <filesystem>
#include "jni_radio.h"
#include "jni_voice.h"
#include "dect2/common/version.h"

#define LOGI(...) __android_log_print(ANDROID_LOG_INFO, "OnAir", __VA_ARGS__)

namespace dect2 { void applySubMode(Engine& e, const SubMode* s); }

using namespace dect2;

namespace {

// 4 USB radio, 5 network radio, 6 sound card: onair::RadioSource (jni_radio.h)
enum Source { kSynth = 0, kFile = 1, kRtlTcp = 2, kSpyServer = 3 };
bool isRadioSource(int k) { return k == onair::kSrcUsb || k == onair::kSrcNet || k == onair::kSrcSoundCard; }

struct Bridge {
    Engine eng;
    std::mutex mu;                // the control calls (start/stop/retune) one at a time
    TuneSettings tune;
    DeviceInfo dev;
    FileOptions file;
    int std = 7;                  // engine standard asked for
    int sourceKind = kSynth;
    const SubMode* sub = nullptr;
    // AGC (the desktop's AutoGain on the spectrum statistics)
    AutoGain agc;
    bool agcOn = false;
    int gainMax = 0;
    uint64_t specSeq = 0, rxSeq = 0;
    std::string lastError;
    int hdrProgram = 0;           // HD Radio program to play: 0 = HD1 (the desktop's panel sets it every frame; the phone when it is chosen)
    int cdrListen = -1;           // CDR service to play (#463): -1 the first audio service, as the desktop's panel picks it; 0 none
};
Bridge* gB = nullptr;

std::string jstr(JNIEnv* e, jstring s) {
    if (!s) return "";
    const char* c = e->GetStringUTFChars(s, nullptr);
    std::string r = c ? c : "";
    if (c) e->ReleaseStringUTFChars(s, c);
    return r;
}
jstring mk(JNIEnv* e, const std::string& s) {
    // JNI wants modified UTF-8: build UTF-16 by hand so that any byte string (decoded text with odd bytes) cannot crash NewStringUTF
    std::u16string u;
    for (size_t i = 0; i < s.size();) {
        unsigned char c = (unsigned char)s[i];
        uint32_t cp = 0xFFFD; int n = 1;
        if (c < 0x80) cp = c;
        else if (c >= 0xC2 && c < 0xE0 && i + 1 < s.size() && (s[i + 1] & 0xC0) == 0x80) { cp = ((c & 0x1F) << 6) | (s[i + 1] & 0x3F); n = 2; }
        else if (c >= 0xE0 && c < 0xF0 && i + 2 < s.size() && (s[i + 1] & 0xC0) == 0x80 && (s[i + 2] & 0xC0) == 0x80) { cp = ((c & 0x0F) << 12) | ((s[i + 1] & 0x3F) << 6) | (s[i + 2] & 0x3F); n = 3; }
        else if (c >= 0xF0 && c < 0xF5 && i + 3 < s.size() && (s[i + 1] & 0xC0) == 0x80 && (s[i + 2] & 0xC0) == 0x80 && (s[i + 3] & 0xC0) == 0x80) {
            cp = ((c & 0x07) << 18) | ((s[i + 1] & 0x3F) << 12) | ((s[i + 2] & 0x3F) << 6) | (s[i + 3] & 0x3F); n = 4;
        }
        i += n;
        if (cp >= 0x10000) { cp -= 0x10000; u.push_back((char16_t)(0xD800 + (cp >> 10))); u.push_back((char16_t)(0xDC00 + (cp & 0x3FF))); }
        else u.push_back((char16_t)cp);
    }
    return e->NewString(reinterpret_cast<const jchar*>(u.data()), (jsize)u.size());
}

std::string q(const std::string& s) { return '"' + jsonEscape(s) + '"'; }
std::string n(double v) { return jsonNum(v); }

int engineStdForFamily(int f) { return f >= 6 ? f + 2 : f == 1 ? 3 : f == 2 ? 4 : f == 3 ? 5 : f == 4 ? 6 : f == 5 ? 7 : 0; }

std::string tuningJson(int std, const SubMode* sm) {
    const ModeTuning* mt = modeTuning(std);
    double def = 100, mn = 0.01, mx = 6000, rate = 2e6, bw = 1, minRate = 0;
    std::string name;
    switch (std) {   // the modes before the tuning table
    case 0: case 1: case 2: def = 522; mn = 170; mx = 870; rate = 10e6; bw = 8; minRate = 7.9e6; name = "DVB"; break;
    case 3: def = 473; mn = 170; mx = 870; rate = 8e6; bw = 6; minRate = 6.5e6; name = "ATSC"; break;
    case 4: def = 218.64; mn = 174; mx = 240; rate = 2.048e6; bw = 1.7; minRate = 1.6e6; name = "DAB"; break;
    case 5: def = 522; mn = 170; mx = 870; rate = 8e6; bw = 6; minRate = 6.5e6; name = "ATSC 3.0"; break;
    case 6: def = 473.143; mn = 170; mx = 770; rate = 8e6; bw = 6; minRate = 6e6; name = "ISDB-T"; break;
    case 7: def = 100; mn = 64; mx = 108; rate = 2.4e6; bw = 0.25; minRate = 0.5e6; name = "FM"; break;
    default: break;
    }
    if (mt) { def = mt->defMhz; mn = mt->minMhz; mx = mt->maxMhz; rate = mt->sampleRate; bw = mt->bandwidthMhz; minRate = mt->minSampleRate; name = mt->name; }
    if (sm) { def = sm->defMhz; name = sm->name; }
    return "{\"std\":" + std::to_string(std) + ",\"name\":" + q(name) + ",\"sub\":" + q(sm ? sm->id : "") + ",\"defMhz\":" + n(def) + ",\"minMhz\":" + n(mn) +
           ",\"maxMhz\":" + n(mx) + ",\"rate\":" + n(rate) + ",\"bwMhz\":" + n(bw) + ",\"minRate\":" + n(minRate) + "}";
}

// what the radio and the sample rate should be for the active mode (the desktop's applyBandwidth, without its screens)
int gDtmbWidth = 0;   // DTMB channel width the user picked: 0 automatic (the receiver measures it), 6 or 8 MHz (#785)

void applyModeTuning(Bridge& b, double wantRate) {
    TuneSettings& t = b.tune;
    t.synth.atsc = b.std == 3;
    t.synth.dab = b.std == 4;
    t.synth.mode = b.std >= 4 ? b.std : 0;
    t.basebandFilterHz = 0;
    switch (b.std) {
    case 0: case 1: case 2: t.bandwidthMhz = 8; t.sampleRate = 10e6; break;
    case 3: t.bandwidthMhz = 6; t.sampleRate = 8e6; break;
    case 4: t.bandwidthMhz = 1.7; t.sampleRate = 2.048e6; t.basebandFilterHz = 1.75e6; break;
    case 5: t.bandwidthMhz = 6; t.sampleRate = 8e6; break;
    case 6: t.bandwidthMhz = 8; t.sampleRate = 10e6; t.isdbtBwMhz = 6; t.synth.isdbtBwMhz = 6; break;
    case 7: t.bandwidthMhz = 0.25; t.sampleRate = b.sourceKind == kSynth ? 4e6 : 2.4e6; t.basebandFilterHz = 0; break;
    default:
        if (const ModeTuning* mt = modeTuning(b.std)) {
            t.bandwidthMhz = mt->bandwidthMhz; t.sampleRate = mt->sampleRate; t.basebandFilterHz = mt->basebandHz;
            if (mt->stdMode == 9) {   // DTMB: as the desktop does, automatic captures the whole 8 MHz and the receiver measures the width
                const int w = gDtmbWidth == 6 ? 6 : 8;
                t.bandwidthMhz = w; t.basebandFilterHz = w * 1e6;
                t.synth.modeOpt[7] = gDtmbWidth == 6 ? 1 : 0;
                b.eng.dtmb().setAutoWidth(gDtmbWidth == 0);
            }
            const bool rtl = b.sourceKind == kRtlTcp || (b.sourceKind == onair::kSrcUsb && b.dev.board == "rtlsdr");
            if (rtl && mt->minSampleRate <= 2.56e6 && t.sampleRate > 2.56e6) t.sampleRate = 2.4e6;
            if (b.sourceKind == onair::kSrcSoundCard) t.sampleRate = 48000;   // the card's rate; the source interpolates for modes that want more
        }
        if (b.sub) applySubModeSynth(t.synth, *b.sub);
        break;
    }
    // a PlutoSDR runs no faster than its USB link carries when the mode works at that rate; one that needs more keeps its own
    if (b.dev.board == "pluto-push") t.sampleRate = linkRateFor(b.dev, t, t.sampleRate, minSampleRateFor(b.std, b.std == 6 ? t.isdbtBwMhz : t.bandwidthMhz));
    if (wantRate > 0) t.sampleRate = wantRate;
}

// The HackRF's three gain stages on the phone (the desktop has them in the radio settings row): each is Auto (the gain slider's split, as
// before) or set by hand. Added to what the list offers for this radio only on Android.
std::vector<RadioSetting> hackrfStageSettings() {
    std::vector<std::string> lv = {"auto"}, ln = {"Auto (gain slider)"}, vv = {"auto"}, vn = {"Auto (gain slider)"};
    for (int g = 0; g <= 40; g += 8) { lv.push_back(std::to_string(g)); ln.push_back(std::to_string(g) + " dB"); }
    for (int g = 0; g <= 62; g += 2) { vv.push_back(std::to_string(g)); vn.push_back(std::to_string(g) + " dB"); }
    return {
        choiceSetting("hackrf.amp", "RF amplifier", "The 14 dB amplifier at the antenna input. Auto: on when the gain slider is high. Off keeps strong VHF signals from overloading it.",
                      {"auto", "0", "1"}, {"Auto (gain slider)", "Off", "On"}, "auto"),
        choiceSetting("hackrf.lna", "LNA gain (IF)", "The LNA in 8 dB steps, 0 to 40 dB. Auto: the gain slider sets it.", lv, ln, "auto"),
        choiceSetting("hackrf.vga", "VGA gain (baseband)", "The baseband amplifier in 2 dB steps, 0 to 62 dB. Auto: the gain slider sets it.", vv, vn, "auto"),
    };
}

// A SpyServer advertises discrete IQ rates at HELLO. Before that its desktop defaults
// describe an Airspy R2, so leave the phone's controls empty until a probe or start.
std::string tunerCaps(const DeviceInfo& d, const SpyServerStatus& spy) {
    // a PlutoSDR runs at any rate, but only these arrive whole over its USB 2 cable: the list offers no faster one
    if (d.board == "pluto-push") return ",\"sampleRates\":[500000,1000000,2000000,2400000,3000000,4000000,5000000,6000000]";
    // a radio with fixed rates only (HydraSDR 2.5, 5 and 10, Airspy): its own list instead of the usual one, which lacks 2.5 and 5 (#1098)
    bool fixed = d.board != "spyserver" && !d.rateRanges.empty();
    for (const auto& r : d.rateRanges) fixed = fixed && r.first == r.second && r.first > 0;
    if (!spy.known && !fixed && d.board != "airspyhf") return {};
    std::string out = ",\"sampleRates\":[";
    bool first = true;
    for (const auto& range : d.rateRanges) {
        if (range.first != range.second || range.first <= 0) continue;
        if (!first) out += ',';
        out += n(range.first);
        first = false;
    }
    out += ']';
    if (spy.known) {
        out += ",\"gainIndex\":" + std::to_string(spy.gainIndex);
        out += spy.canControl ? ",\"canControl\":true" : ",\"canControl\":false";
    }
    return out;
}

// The spike a zero-IF radio leaves in the middle of its band (its own oscillator). In FM it sits on the station's carrier and the station
// cannot be heard (#1037), so Auto tunes such a radio beside the station; the engine moves the channel back.
bool hasDcSpike(const DeviceInfo& d) { return d.isRadio() && !d.tunesAtDial() && d.board != "kiwisdr"; }
RadioSetting dcSpikeSetting() {
    return choiceSetting("dcspike", "Spike in the middle", "The radio's own oscillator leaks into the middle of the spectrum. Auto tunes a HackRF or a Mirics stick beside an FM station, "
                         "so the spike falls outside it.", {"auto", "leave", "remove", "beside"}, {"Auto", "Leave", "Remove", "Tune beside it"}, "auto");
}
// true when the change needs the radio opened again (offset tuning is set up at the start)
bool applyDcSpike(Bridge& b) {
    std::string v = hasDcSpike(b.dev) ? radioOption(b.tune, "dcspike", "auto") : "leave";
    if (v == "auto") v = b.std == 7 && (b.dev.kind == DeviceInfo::HackRF || b.dev.board == "mirics") ? "beside" : "leave";
    b.eng.iqFix().dc = v == "remove";
    const bool was = b.eng.autoOffset(), beside = v == "beside";
    b.eng.setAutoOffset(beside);
    return was != beside;
}

std::string deviceJson(const DeviceInfo& d0) {
    DeviceInfo d = d0;
    if (hasDcSpike(d)) d.settings.push_back(dcSpikeSetting());
    if (d.kind == DeviceInfo::HackRF) {
        for (auto& r : hackrfStageSettings()) d.settings.push_back(r);
        d.gainMinDb = 0; d.gainMaxDb = 116;   // the slider is the total of the three stages (startSource does the same)
    }
    const auto spy = spyServerStatus(d);
    const double maxGain = d.board == "spyserver" ? spy.maxGainIndex : d.gainMaxDb;
    std::string s = "{\"name\":" + q(d.name) + ",\"gainMin\":" + n(d.gainMinDb) + ",\"gainMax\":" + n(maxGain) + tunerCaps(d, spy) + ",\"maxRate\":" + n(d.maxRateHz) +
                    ",\"minRate\":" + n(d.minRateHz) + ",\"biasTee\":" + (d.hasBiasTee ? "true" : "false") + ",\"settings\":[";
    bool first = true;
    for (const RadioSetting& r : d.settings) {
        if (r.type == RadioSetting::Text) continue;   // free text (a host, a password): the Android settings list has no text field yet
        if (!first) s += ','; first = false;
        const char* type = r.type == RadioSetting::Bool ? "bool" : r.type == RadioSetting::Choice ? "choice" : "number";
        s += "{\"key\":" + q(r.key) + ",\"label\":" + q(r.label) + ",\"help\":" + q(r.help) + ",\"type\":\"" + type + "\",\"def\":" + q(r.def) +
             ",\"min\":" + n(r.minV) + ",\"max\":" + n(r.maxV) + ",\"step\":" + n(r.step) + ",\"unit\":" + q(r.unit) + ",\"values\":[";
        for (size_t i = 0; i < r.values.size(); i++) s += (i ? "," : "") + q(r.values[i]);
        s += "],\"names\":[";
        for (size_t i = 0; i < r.names.size(); i++) s += (i ? "," : "") + q(r.names[i]);
        s += "]}";
    }
    return s + "]}";
}

DeviceInfo makeDevice(int kind, const std::string& host, int port, std::string* err = nullptr) {
    if (isRadioSource(kind)) {   // USB (host = the descriptor's registry name), network (host = the radio's settings text), sound card
        DeviceInfo d;
        std::string e;
        if (onair::radioDevice(kind, host, d, e)) return d;
        if (err) *err = e;
        d.kind = DeviceInfo::Synthetic; d.name = "";
        return d;
    }
    if (kind == kRtlTcp || kind == kSpyServer) {
        NetRadio r; r.type = kind == kRtlTcp ? NetRadio::RtlTcp : NetRadio::SpyServer; r.host = host; r.port = port;
        auto v = netRadioDevices({r});
        if (!v.empty()) return v[0];
    }
    DeviceInfo d;
    d.kind = kind == kFile ? DeviceInfo::File : DeviceInfo::Synthetic;
    d.name = kind == kFile ? "IQ file" : "Test signal";
    return d;
}

void parseRadio(const std::string& s, std::map<std::string, std::string>& out) {   // "k=v;k=v"
    out.clear();
    std::stringstream ss(s); std::string item;
    while (std::getline(ss, item, ';')) { auto p = item.find('='); if (p != std::string::npos && p > 0) out[item.substr(0, p)] = item.substr(p + 1); }
}

void pushGain(Bridge& b) {
    const bool generic = b.dev.isGeneric();
    if (generic) b.tune.gainDb = std::max(0.0, std::min((double)b.gainMax, b.tune.gainDb));
    if (b.dev.board == "spyserver") b.tune.gainDb = std::round(b.tune.gainDb);
    if (b.dev.kind == DeviceInfo::HackRF) {   // one slider on the phone: the total split over LNA, VGA and the amplifier as the desktop does
        const GainSetting g = gainForTotal((int)std::lround(std::max(0.0, std::min(116.0, b.tune.gainDb))));
        b.tune.lnaDb = g.lna; b.tune.vgaDb = g.vga; b.tune.ampOn = g.amp;
        // a stage set by hand in the radio settings replaces the slider's share for that stage
        auto opt = [&](const char* k) { auto it = b.tune.radio.find(k); return it == b.tune.radio.end() ? std::string("auto") : it->second; };
        if (const std::string v = opt("hackrf.lna"); v != "auto" && !v.empty()) b.tune.lnaDb = std::max(0, std::min(40, atoi(v.c_str()) / 8 * 8));
        if (const std::string v = opt("hackrf.vga"); v != "auto" && !v.empty()) b.tune.vgaDb = std::max(0, std::min(62, atoi(v.c_str()) / 2 * 2));
        if (const std::string v = opt("hackrf.amp"); v == "0" || v == "1") b.tune.ampOn = v == "1";
    }
}

} // namespace

std::string onair::deviceJsonOf(const DeviceInfo& d) { return deviceJson(d); }
dect2::Engine* onair::bridgeEngine() { return gB ? &gB->eng : nullptr; }

#define FN(ret, name) extern "C" JNIEXPORT ret JNICALL Java_io_github_adswill_onair_OnAirNative_##name

FN(jboolean, nativeInit)(JNIEnv* e, jobject, jstring resultsDir) {
    if (gB) return JNI_TRUE;
    gB = new Bridge();
    gB->eng.setSpectrumEnabled(true);
    dect2::setDiagSink([](const std::string& s) { if (gB) gB->eng.log(s); });   // driver messages (radio lost, stream restarted, verbose lines) into the log the app shows: stderr goes nowhere on Android
    const std::string dir = jstr(e, resultsDir);
    if (!dir.empty()) gB->eng.setResultsDir(dir);
    gB->eng.cdr().setListen(gB->cdrListen);
    gB->eng.hdr().setProgram(gB->hdrProgram);
    gB->eng.fpv().setAudio(true);   // FPV sound is off until a screen asks for it, as the desktop's FPV panel does
    onair::voiceWire(gB->eng);
    return JNI_TRUE;
}

// every mode of the engine's tuning table + the protocols that are their own entries, as the desktop lists them
FN(jstring, nativeModeTable)(JNIEnv* e, jobject) {
    std::string s = "[";
    bool first = true;
    for (const ModeTuning& mt : modeTunings()) {   // the whole table: standards above 120 exist too
        if (!first) s += ','; first = false;
        s += tuningJson(mt.stdMode, nullptr);
    }
    s += "],";
    std::string subs = "[";
    int cnt = 0;
    const SubMode* t = subModes(cnt);
    for (int i = 0; i < cnt; i++) subs += (i ? "," : "") + tuningJson(t[i].stdMode, &t[i]);
    subs += "]";
    return mk(e, "{\"modes\":" + s.substr(0, s.size() - 1) + ",\"subs\":" + subs + "}");
}

FN(jstring, nativeSetMode)(JNIEnv* e, jobject, jint family, jstring subId) {
    if (!gB) return mk(e, "");
    Bridge& b = *gB;
    std::lock_guard<std::mutex> lk(b.mu);
    const std::string sid = jstr(e, subId);
    b.sub = sid.empty() ? nullptr : subModeById(sid);
    b.std = b.sub ? b.sub->stdMode : engineStdForFamily(family);
    b.eng.setStandard(b.std);
    applySubMode(b.eng, b.sub);
    return mk(e, tuningJson(b.std, b.sub));
}

FN(jstring, nativeDeviceInfo)(JNIEnv* e, jobject, jint kind, jstring host, jint port) {
    DeviceInfo d = makeDevice(kind, jstr(e, host), port);
    return mk(e, deviceJson(d));
}

// radio: "key=value;key=value" (the settings DeviceInfo lists), file: path (/proc/self/fd/N), fmt: 0 cs8, 1 cu8, 2 cf32, 3 ci16, 4 cu16
FN(jstring, nativeStart)(JNIEnv* e, jobject, jint kind, jstring host, jint port, jstring path, jint fmt, jdouble fileRate, jdouble freqHz,
                         jdouble rate, jdouble gainDb, jboolean agc, jboolean bias, jstring radio) {
    if (!gB) return mk(e, "");
    Bridge& b = *gB;
    std::lock_guard<std::mutex> lk(b.mu);
    if (b.eng.running()) b.eng.stop();
    if (b.eng.dabSelected() != -1) b.eng.dabSelect(-1);
    b.sourceKind = kind;
    std::string devErr;
    b.dev = makeDevice(kind, jstr(e, host), port, &devErr);
    if (!devErr.empty()) { b.lastError = devErr; return mk(e, devErr); }
    // LNA 40 + VGA 62 + amp 14: the slider covers the whole split. A HackRF Pro listed a smaller maximum, so the slider stopped at 50 dB and
    // never reached the amplifier
    if (b.dev.kind == DeviceInfo::HackRF) { b.dev.gainMinDb = 0; b.dev.gainMaxDb = 116; }
    b.tune.centerHz = freqHz;
    b.tune.gainDb = gainDb;
    b.tune.biasTee = bias && b.dev.hasBiasTee;
    parseRadio(jstr(e, radio), b.tune.radio);
    applyModeTuning(b, rate);
    b.gainMax = b.dev.gainMaxDb > 0 ? (int)b.dev.gainMaxDb : 0;
    // The server clamps the first request to its own range during the handshake.
    if (b.dev.board != "spyserver") pushGain(b);
    b.agcOn = agc; b.agc.reset(); b.agc.setGenericMax(b.gainMax);
    b.file = FileOptions();
    if (kind == kFile) {
        b.file.path = jstr(e, path);
        static const FileFormat f[] = {FileFormat::CS8, FileFormat::CU8, FileFormat::CF32, FileFormat::CI16, FileFormat::CU16};
        b.file.format = f[fmt < 0 || fmt > 4 ? 0 : fmt];
        b.file.sampleRate = fileRate > 0 ? fileRate : 2e6;
        {   // a WAV (or BLUE) file carries its own rate and sample format; the picked file is a /proc/self/fd path with no extension, so it is recognised by its header (#789)
            IqFileInfo info; std::string perr;
            if (probeIqFile(b.file.path, info, perr)) {
                b.file.path = info.dataPath; b.file.format = info.format; b.file.bigEndian = info.bigEndian;
                b.file.offsetBytes = info.offsetBytes; b.file.endBytes = info.endBytes;
                if (info.sampleRate > 0) b.file.sampleRate = info.sampleRate;
            }
        }
        b.file.loop = true;
        b.dev.serial = b.file.path;
    }
    b.eng.setStandard(b.std);
    applySubMode(b.eng, b.sub);
    b.specSeq = 0; b.rxSeq = 0;
    if (b.std == 4) b.eng.dabSelect(DabReceiver::kAutoDabPlus);
    applyDcSpike(b);
    const bool ok = b.eng.start(b.dev, b.tune, b.file);
    if (ok && b.dev.board == "spyserver") {   // its gain steps are known now that it answered (#962): the gain and the AGC go over all of them
        applyRadioOptionCaps(b.dev, b.tune);
        b.gainMax = (int)spyServerStatus(b.dev).maxGainIndex;
        b.agc.setGenericMax(b.gainMax);
        pushGain(b);
    }
    b.eng.cdr().setListen(b.cdrListen);
    b.eng.hdr().setProgram(b.hdrProgram);
    b.lastError = ok ? "" : (b.eng.sourceNote().empty() ? "could not start the source" : b.eng.sourceNote());
    return mk(e, b.lastError);
}

FN(void, nativeStop)(JNIEnv*, jobject) {
    if (!gB) return;
    std::lock_guard<std::mutex> lk(gB->mu);
    gB->eng.stop();
    if (gB->eng.dabSelected() != -1) gB->eng.dabSelect(-1);
    onair::voiceStop();
}
// The phone's power saver and the screen: fewer spectrum and telemetry updates while either asks for it (power/power.h); decoding is not touched
FN(void, nativeSetPower)(JNIEnv*, jobject, jboolean saving, jboolean hidden) {
    dect2::power::setSettings({saving ? dect2::power::LowPowerMode::On : dect2::power::LowPowerMode::Off, dect2::power::HiddenPolicy::Always});
    dect2::power::setAppHidden(hidden);
}
FN(jboolean, nativeRunning)(JNIEnv*, jobject) { return gB && gB->eng.running(); }
FN(jstring, nativeNote)(JNIEnv* e, jobject) { if (!gB) return mk(e, ""); return mk(e, gB->eng.sourceNote()); }

FN(void, nativeRetune)(JNIEnv*, jobject, jdouble hz) {
    if (!gB) return;
    Bridge& b = *gB;
    std::lock_guard<std::mutex> lk(b.mu);
    const bool moved = std::fabs(b.tune.centerHz - hz) > 1;
    b.tune.centerHz = hz;
    // a new frequency forgets the old station (its RDS name and text, its queued sound), as the desktop does for FM and the modes after the TV
    // standards (#463: the next station kept the previous one's RDS); the gain and radio calls below keep using retune()
    if (b.eng.running()) {
        if (moved && b.std == 4) b.eng.dabSelect(DabReceiver::kAutoDabPlus);
        if (moved && (b.std == 4 || b.std >= 6)) b.eng.retuneReset(b.tune); else b.eng.retune(b.tune);
    }
}
FN(void, nativeSetGain)(JNIEnv*, jobject, jdouble db, jboolean agc) {
    if (!gB) return;
    Bridge& b = *gB;
    std::lock_guard<std::mutex> lk(b.mu);
    b.tune.gainDb = db;
    if (agc && !b.agcOn) b.agc.reset();
    b.agcOn = agc;
    pushGain(b);
    if (b.eng.running()) b.eng.retune(b.tune);
}
FN(void, nativeSetRadio)(JNIEnv* e, jobject, jstring radio, jboolean bias) {
    if (!gB) return;
    Bridge& b = *gB;
    std::lock_guard<std::mutex> lk(b.mu);
    parseRadio(jstr(e, radio), b.tune.radio);
    b.tune.biasTee = bias && b.dev.hasBiasTee;
    pushGain(b);   // the HackRF's stages set by hand are radio settings
    const bool reopen = applyDcSpike(b);
    if (!b.eng.running()) return;
    if (!reopen) { b.eng.retune(b.tune); return; }
    if (!b.eng.start(b.dev, b.tune, b.file)) b.lastError = b.eng.sourceNote().empty() ? "could not start the source" : b.eng.sourceNote();
}

// meta: [centreHz, spanHz, rmsDbfs, clipFraction]. true when a new line was copied into out (max-decimated to out.size() bins)
FN(jboolean, nativeSpectrum)(JNIEnv* e, jobject, jfloatArray out, jdoubleArray meta) {
    if (!gB) return JNI_FALSE;
    Bridge& b = *gB;
    if (!out || !meta || e->GetArrayLength(meta) < 4) return JNI_FALSE;
    SpectrumFrame f;
    if (!b.eng.latestSpectrum(f, b.specSeq)) return JNI_FALSE;
    b.specSeq = f.seq;
    if (f.dbfs.empty()) return JNI_FALSE;
    const jsize m = e->GetArrayLength(out);
    std::vector<float> v((size_t)m);
    const size_t N = f.dbfs.size();
    for (jsize i = 0; i < m; i++) {
        const size_t a = (size_t)i * N / (size_t)m, c = std::max(a + 1, (size_t)(i + 1) * N / (size_t)m);
        float mx = f.dbfs[a];
        for (size_t k = a + 1; k < c && k < N; k++) mx = std::max(mx, f.dbfs[k]);
        v[(size_t)i] = mx;
    }
    e->SetFloatArrayRegion(out, 0, m, v.data());
    const double md[4] = {b.eng.captureCentreHz(), b.eng.sampleRate(), f.stats.rmsDbfs, f.stats.clipFraction};
    e->SetDoubleArrayRegion(meta, 0, 4, md);
    if (b.agcOn && b.eng.running() && b.dev.isGeneric() && b.dev.board != "pluto-push") {   // a PlutoSDR's AGC runs on the board
        if (b.dev.board == "spyserver" && (b.gainMax == 0 || !spyServerStatus(b.dev).canControl)) return JNI_TRUE;
        GainSetting g = genericGain((int)std::lround(b.tune.gainDb), b.gainMax);
        const double now = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
        if (b.agc.update(now, f.stats, g)) {
            std::lock_guard<std::mutex> lk(b.mu);
            b.tune.gainDb = g.vga;
            b.eng.retune(b.tune);
        }
    }
    return JNI_TRUE;
}

FN(jdouble, nativeGainNow)(JNIEnv*, jobject) { if (!gB) return 0; return gB->tune.gainDb; }

// Listen for the programme guide on a packet component, or in the PAD of
// the station actually playing (including automatic DAB+ selection).
static void collectDabGuide(Engine& eng, const DabEnsemble& ens, int playing) {
    bool pad = false;
    for (const auto& entry : ens.services) {
        const auto& station = entry.second;
        if (!station.spi) continue;
        // SCIdS zero denotes the primary component. Never guess between several secondary components.
        const bool primary = station.spiScIdS == 0;
        if (std::count_if(station.comps.begin(), station.comps.end(),
                          [primary](const DabComponent& c) { return c.primary == primary; }) != 1) continue;
        for (const auto& c : station.comps) {
            if (c.ca || c.primary != primary) continue;
            if (c.tmid == 0 && c.subId == playing && playing >= 0) pad = true;
            if (c.tmid != 3) continue;
            const auto it = ens.packet.find(c.scid);
            if (it == ens.packet.end() || it->second.address < 0 || !ens.subs.count(it->second.subId)) continue;
            eng.dabSelectSpi(it->second.subId, it->second.address);
            return;
        }
    }
    eng.dabSelectSpi(pad ? playing : -1, pad ? -2 : -1);
}

// the telemetry JSON of the active mode (rx_json header + the mode's cards and tables); empty when nothing new since the last call and !force
FN(jstring, nativeTelemetry)(JNIEnv* e, jobject, jboolean force) {
    if (!gB) return mk(e, "");
    Bridge& b = *gB;
    RxTelemetry rx;
    if (!b.eng.latestRx(rx, force ? 0 : b.rxSeq)) {
        if (!force) return mk(e, "");
        return mk(e, std::string("{\"running\":") + (b.eng.running() ? "true" : "false") + ",\"available\":false,\"cards\":[],\"tables\":[]}");
    }
    b.rxSeq = rx.seq;
    const dect2::SampleLoss loss = b.eng.sampleLoss();
    if (rx.standard == 3) {
        const DabEnsemble ens = b.eng.dabEnsemble();
        if (ens.valid && b.eng.running()) collectDabGuide(b.eng, ens, rx.dab.audio.sub);
        return mk(e, onair::resultsJson(rx, b.eng.running(), &ens, &loss, b.cdrListen));
    }
    if (rx.standard == 4) { dect2::Atsc3Telemetry a3; const bool hasA3 = b.eng.atsc3Telemetry(a3); return mk(e, onair::resultsJson(rx, b.eng.running(), nullptr, &loss, b.cdrListen, hasA3 ? &a3 : nullptr)); }
    return mk(e, onair::resultsJson(rx, b.eng.running(), nullptr, &loss, b.cdrListen));
}

// "total\nline\nline..." : the log lines after the first `since` ones
FN(jstring, nativeLog)(JNIEnv* e, jobject, jlong since) {
    if (!gB) return mk(e, "");
    size_t total = 0;
    auto lines = gB->eng.logSnapshot(total);
    std::string s = std::to_string(total);
    const size_t want = total > (size_t)since ? total - (size_t)since : 0;
    const size_t from = lines.size() > want ? lines.size() - want : 0;
    for (size_t i = from; i < lines.size(); i++) s += "\n" + lines[i];
    return mk(e, s);
}
FN(void, nativeClearResults)(JNIEnv*, jobject) { if (!gB) return; gB->eng.clearResults(gB->std); }

// Verbose logging (Settings): extra diagnostic lines (USB transfer counts, stall restarts ...) into the core log
FN(void, nativeSetVerbose)(JNIEnv*, jobject, jboolean on) { dect2::setVerboseLogging(on); }

// sound: volume 0..1 and mute, at the one place every receiver plays through (core AudioOut)
FN(void, nativeSetVolume)(JNIEnv*, jobject, jfloat v, jboolean mute) { AudioOut::setMasterSound(v, mute); }
// general receiver: demod 0 NFM 1 WFM 2 AM 3 USB 4 LSB 5 CW, filter width (0 = default), squelch (auto or level dBFS)
FN(void, nativeGeneral)(JNIEnv*, jobject, jint demod, jdouble widthHz, jboolean sqOn, jboolean sqAuto, jfloat sqDb) {
    if (!gB) return;
    GeneralReceiver& g = gB->eng.general();
    g.setDemod(demod);
    if (widthHz > 0) g.setWidthHz(widthHz);
    g.setSquelch(sqOn, sqAuto, sqDb);
}
// Only the tuned channel (#1061): the receivers that search the capture keep to the dial; the app sets it again at every start of the program
FN(void, nativeSetOnlyTuned)(JNIEnv*, jobject, jboolean on) { if (gB) gB->eng.setOnlyTuned(on); }
FN(void, nativeSetDtmbWidth)(JNIEnv*, jobject, jint mhz) { gDtmbWidth = mhz == 6 || mhz == 8 ? mhz : 0; }
FN(void, nativeFmDeemphasis)(JNIEnv*, jobject, jdouble us) { if (!gB) return; gB->eng.fm().setDeemphasis(us); }

// IQ recording of the radio's raw samples (the core's IqRecorder: CS8 + SigMF meta). Returns "ok\t<path>" or "err\t<reason>".
// Nothing is recorded unless the app asks; no network use. hasGeo only when the user allowed the location.
FN(jstring, nativeRecStart)(JNIEnv* e, jobject, jstring dir, jstring hw, jboolean hasGeo, jdouble lat, jdouble lon, jlong maxBytes) {
    if (!gB) return mk(e, "");
    Bridge& b = *gB;
    std::lock_guard<std::mutex> lk(b.mu);
    b.eng.setRecordSigmf(true);
    b.eng.setRecordExtra(jstr(e, hw), hasGeo, lat, lon);
    b.eng.setRecordMaxBytes(maxBytes > 0 ? (uint64_t)maxBytes : 0);
    std::string d = jstr(e, dir);
    if (!d.empty() && d.back() != '/') d += '/';
    const std::string path = d + b.eng.recordingName(FileFormat::CS8);
    std::string err;
    if (!b.eng.startRecording(path, FileFormat::CS8, err)) return mk(e, "err\t" + err);
    return mk(e, "ok\t" + path);
}
// "active\tseconds\tbytes\tdropped\tcapReached\terror\tpath"
FN(jstring, nativeRecStats)(JNIEnv* e, jobject) {
    if (!gB) return mk(e, "");
    const RecordingStats r = gB->eng.recordingStats();
    return mk(e, std::string(r.active ? "1" : "0") + "\t" + std::to_string(r.seconds) + "\t" + std::to_string(r.bytes) + "\t" +
                     std::to_string(r.droppedSamples) + "\t" + (gB->eng.recordingCapReached() ? "1" : "0") + "\t" + r.error + "\t" + r.path);
}
FN(void, nativeRecStop)(JNIEnv*, jobject) { if (!gB) return; gB->eng.stopRecording(); }

// A row may be from a previous ensemble. Check the service again before selecting it.
FN(void, nativeDabListen)(JNIEnv*, jobject, jint serviceId) {
    if (!gB) return;
    std::lock_guard<std::mutex> lk(gB->mu);
    if (gB->std != 4 || !gB->eng.running()) return;
    const DabEnsemble ens = gB->eng.dabEnsemble();
    auto it = ens.services.find(serviceId);
    if (it == ens.services.end()) return;
    const auto* a = it->second.audio();
    if (a && !a->ca && a->ascty == 63 && ens.subs.count(a->subId)) gB->eng.dabSelect(a->subId);
}

// CDR (#463): the service whose DRA+ sound plays; -1 the first audio service, 0 none
FN(void, nativeCdrListen)(JNIEnv*, jobject, jint serviceId) {
    if (!gB) return;
    Bridge& b = *gB;
    b.cdrListen = serviceId < -1 ? -1 : serviceId;
    b.eng.cdr().setListen(b.cdrListen);
}
// HD Radio: the program to play (0 = HD1 .. 7 = HD8)
FN(void, nativeHdrProgram)(JNIEnv*, jobject, jint program) {
    if (!gB) return;
    gB->hdrProgram = program < 0 ? 0 : program > 7 ? 7 : program;
    gB->eng.hdr().setProgram(gB->hdrProgram);
}
// HD Radio: the bytes of a complete picture (album art, station logo: the file as sent, JPEG or PNG); empty when it has not come in yet
FN(jbyteArray, nativeHdrImage)(JNIEnv* e, jobject, jint port, jint lot) {
    std::vector<uint8_t> b;
    if (!gB || !gB->eng.hdr().lotBytes(port, lot, b) || b.size() > (8u << 20)) b.clear();
    jbyteArray a = e->NewByteArray((jsize)b.size());
    if (a && !b.empty()) e->SetByteArrayRegion(a, 0, (jsize)b.size(), reinterpret_cast<const jbyte*>(b.data()));
    return a;
}
static jbyteArray radioPicture(JNIEnv* e, uint64_t seq, int w, int h, const std::vector<uint8_t>& rgba,
                               const std::string& type, const std::string& caption) {
    if (w <= 0 || h <= 0 || w > 4096 || h > 4096 || rgba.size() != (size_t)w * h * 4) return e->NewByteArray(0);
    std::vector<uint8_t> o;
    auto u = [&](uint64_t v, int n) { for (int i = 0; i < n; i++) o.push_back((uint8_t)(v >> (8 * i))); };
    auto str = [&](const std::string& t) { const size_t n = t.size() > 600 ? 600 : t.size(); u(n, 2); o.insert(o.end(), t.begin(), t.begin() + n); };
    u(seq, 8); u((uint32_t)w, 4); u((uint32_t)h, 4);
    str(type); str(caption);
    o.insert(o.end(), rgba.begin(), rgba.end());
    jbyteArray a = e->NewByteArray((jsize)o.size());
    if (a) e->SetByteArrayRegion(a, 0, (jsize)o.size(), reinterpret_cast<const jbyte*>(o.data()));
    return a;
}
// DRM data services (#645). The latest MOT slide show picture of any data service, only when newer than lastSeq: empty array when nothing new.
// Bytes: u64 seq, u32 w, u32 h (little endian), u16 length + type ("image/JPEG" ...), u16 length + caption (UTF-8), then w * h pixels R G B A.
FN(jbyteArray, nativeDrmSlide)(JNIEnv* e, jobject, jlong lastSeq) {
    if (!gB) return e->NewByteArray(0);
    dect2::DrmReceiver& rx = gB->eng.drm();
    const dect2::DrmSlide* best = nullptr;
    dect2::DrmDataView views[4];
    for (int i = 0; i < 4; i++) {
        if (!rx.dataView(i, views[i])) continue;
        const dect2::DrmSlide& sl = views[i].slide;
        if (sl.seq != 0 && !sl.rgba.empty() && (!best || sl.seq > best->seq)) best = &sl;
    }
    if (!best || (jlong)best->seq <= lastSeq) return e->NewByteArray(0);
    return radioPicture(e, best->seq, best->w, best->h, best->rgba, best->type, best->caption.empty() ? best->name : best->caption);
}

static bool playingDab(const DabEnsemble& ens, uint32_t sid) {
    auto it = ens.services.find(sid);
    const auto* a = it != ens.services.end() ? it->second.audio() : nullptr;
    return ens.valid && a && !a->ca && a->subId >= 0 && a->subId == gB->eng.dabAudio().stats().sub;
}

FN(jbyteArray, nativeDabPicture)(JNIEnv* e, jobject, jint serviceId, jboolean logo, jlong lastSeq) {
    if (!gB || gB->std != 4 || !gB->eng.running() || !playingDab(gB->eng.dabEnsemble(), serviceId)) return e->NewByteArray(0);
    auto& audio = gB->eng.dabAudio();
    if (logo) {
        std::vector<DabLogo> logos;
        const uint64_t seq = audio.logoSeq();
        if (audio.logos(logos, (uint64_t)lastSeq)) {
            for (const auto& l : logos) {
                if ((l.sid == 0 || l.sid == (uint32_t)serviceId) && l.rgba.size() <= (4u << 20))
                    return radioPicture(e, seq, l.w, l.h, l.rgba, "logo", l.name);
            }
        }
    } else {
        DabSlide slide;
        if (audio.slide(slide, (uint64_t)lastSeq) && slide.rgba.size() <= (8u << 20))
            return radioPicture(e, slide.seq, slide.w, slide.h, slide.rgba, "slide", slide.name);
    }
    return e->NewByteArray(0);
}

// Empty means no BWS service. An unchanged snapshot sends just its revision.
FN(jbyteArray, nativeDrmWebsite)(JNIEnv* e, jobject, jlong previous) {
    dect2::DrmWebsite site;
    if (!gB || !gB->eng.drm().website(site)) return e->NewByteArray(0);
    std::vector<uint8_t> out;
    auto put = [&](uint64_t n, int width) {
        for (int i = 0; i < width; ++i) out.push_back((uint8_t)(n >> (8 * i)));
    };
    put(site.revision, 8);
    if (site.revision != (uint64_t)previous) {
        put(site.expected, 4);
        put(site.files.size(), 4);
        for (const auto& file : site.files) {
            put(file.name.size(), 4);
            put(file.bytes->size(), 4);
            out.insert(out.end(), file.name.begin(), file.name.end());
            out.insert(out.end(), file.bytes->begin(), file.bytes->end());
        }
    }
    jbyteArray a = e->NewByteArray((jsize)out.size());
    if (a) e->SetByteArrayRegion(a, 0, (jsize)out.size(), reinterpret_cast<const jbyte*>(out.data()));
    return a;
}
// DAB and DRM share the SPI snapshot format. Only send the encoded MOT logo when it changes.
static jbyteArray radioGuide(JNIEnv* e, const DrmEpgView& guide, jlong lastLogoHash) {
    // Little endian: u64 logo hash, u32 logo size, u16 received/expected/count,
    // length-prefixed station name, programme records (i64 start, u32 duration, two strings), then logo bytes.
    std::vector<uint8_t> bytes;
    auto u = [&](uint64_t v, int n) { for (int i = 0; i < n; ++i) bytes.push_back((uint8_t)(v >> (8 * i))); };
    auto str = [&](const std::string& x) {
        size_t n = std::min<size_t>(x.size(), 4096);
        if (n < x.size()) {
            while (n > 0 && ((uint8_t)x[n] & 0xc0) == 0x80) --n;
        }
        u(n, 2);
        bytes.insert(bytes.end(), x.begin(), x.begin() + n);
    };
    constexpr size_t maxProgrammes = 128;
    size_t first = 0;
    if (guide.programmes.size() > maxProgrammes) {
        const auto next = std::upper_bound(guide.programmes.begin(), guide.programmes.end(), (int64_t)std::time(nullptr),
            [](int64_t now, const DrmEpgProgramme& p) { return now < p.start; });
        const size_t offset = (size_t)(next - guide.programmes.begin());
        if (offset > 16) first = offset - 16;
    }
    const size_t count = std::min(maxProgrammes, guide.programmes.size() - first);
    const bool sendLogo = guide.logoHash != (uint64_t)lastLogoHash && !guide.logo.empty();
    u(guide.logoHash, 8);
    u(sendLogo ? guide.logo.size() : 0, 4);
    u(guide.receivedObjects, 2); u(guide.expectedObjects, 2); u(count, 2);
    str(guide.serviceName);
    for (size_t i = first; i < first + count; ++i) {
        const auto& p = guide.programmes[i];
        u((uint64_t)p.start, 8); u(p.duration, 4);
        str(p.title); str(p.description);
    }
    if (sendLogo) bytes.insert(bytes.end(), guide.logo.begin(), guide.logo.end());
    jbyteArray out = e->NewByteArray((jsize)bytes.size());
    if (out) e->SetByteArrayRegion(out, 0, (jsize)bytes.size(), reinterpret_cast<const jbyte*>(bytes.data()));
    return out;
}
FN(jbyteArray, nativeDrmEpg)(JNIEnv* e, jobject, jlong lastLogoHash) {
    if (!gB) return e->NewByteArray(0);
    auto& rx = gB->eng.drm();
    DrmTelemetry t;
    if (!rx.telemetry(t, 0)) return e->NewByteArray(0);
    const DrmService* service = nullptr;
    for (const auto& candidate : t.services) {
        if (!candidate.audio) continue;
        if (!service || candidate.shortId == t.serviceAudioSelected) service = &candidate;
    }
    DrmEpgView guide;
    if (!service || !rx.epgView(service->shortId, service->id, guide)) return e->NewByteArray(0);

    return radioGuide(e, guide, lastLogoHash);
}

FN(jbyteArray, nativeDabEpg)(JNIEnv* e, jobject, jint serviceId, jlong lastLogoHash) {
    if (!gB || gB->std != 4 || !gB->eng.running()) return e->NewByteArray(0);
    const auto ens = gB->eng.dabEnsemble();
    if (!playingDab(ens, serviceId)) return e->NewByteArray(0);
    auto& spi = gB->eng.dabSpi();
    const int64_t nowUtc = ens.utc ? ens.utc : std::time(nullptr);
    static int64_t pruned = 0;   // programmes that are over go every ten minutes: the store has a limit, and full it takes no new ones
    if (std::llabs(nowUtc - pruned) > 600) { pruned = nowUtc; spi.store().prune(nowUtc); }
    const auto snap = spi.store().serviceGuide(serviceId, ens.utc ? ens.utc : std::time(nullptr), 32);
    DrmEpgView guide;
    const auto progress = spi.progress();
    guide.expectedObjects = std::clamp(progress.expected, 0, 65535);
    guide.receivedObjects = std::clamp(progress.have, 0, guide.expectedObjects);
    for (const auto& event : snap.events) {
        const auto& p = snap.programmes.at(event.progKey);
        guide.programmes.push_back({event.start, event.duration, p.title(), p.description()});
    }
    const auto station = snap.services.find(serviceId);
    if (station != snap.services.end()) {
        guide.serviceName = station->second.display();
        for (const auto& media : station->second.media) {
            if (media.type.find("logo") != 0 || !spi.image(media.url, guide.logoSubtype, guide.logo)) continue;
            if (guide.logo.empty() || guide.logo.size() >= (2u << 20)) { guide.logo.clear(); continue; }
            guide.logoHash = 14695981039346656037ULL;
            for (uint8_t byte : guide.logo) guide.logoHash = (guide.logoHash ^ byte) * 1099511628211ULL;
            break;
        }
    }
    return radioGuide(e, guide, lastLogoHash);
}
// One Journaline page: "" when the multiplex has no Journaline or the page has not arrived (yet); else "type\ttitle" then lines:
// "L\ttarget\ttext" a menu link, "T\ttext" one line of a message or list item. type 1 menu, 2 text, 3 title only, 4 list. objectId < 0: the root.
FN(jstring, nativeDrmJournaline)(JNIEnv* e, jobject, jint objectId) {
    if (!gB) return mk(e, "");
    dect2::DrmReceiver& rx = gB->eng.drm();
    if (!rx.hasJournaline()) return mk(e, "");
    dect2::JlObject o;
    if (!rx.journaline().get((uint16_t)(objectId < 0 ? 0 : objectId), o)) return mk(e, "");
    auto clean = [](std::string t) { for (char& c : t) if (c == '\t' || c == '\n' || c == '\r') c = ' '; return t; };
    std::string s = std::to_string(o.type) + "\t" + clean(o.title);
    for (const auto& l : o.links) s += "\nL\t" + std::to_string(l.target) + "\t" + clean(l.text);
    std::string line;
    for (char c : o.body) { if (c == '\n') { s += "\nT\t" + clean(line); line.clear(); } else line += c; }
    if (!line.empty()) s += "\nT\t" + clean(line);
    for (const auto& it : o.items) s += "\nT\t" + clean(it);
    return mk(e, s);
}
// Optional "apps" line for the whole multiplex, then one line per service (#795 #516).
// The tags come from the SDC, never from service names or received file types.
FN(jstring, nativeDrmServices)(JNIEnv* e, jobject) {
    if (!gB || !gB->eng.running()) return mk(e, "");
    dect2::DrmTelemetry t;
    std::string s;
    if (gB->eng.drm().telemetry(t, 0)) {
        const auto& apps = t.announcedApps;
        if (apps.any()) {
            s = "apps";
            if (apps.epg) s += "\tEPG";
            if (apps.slides) s += "\tSLS";
            if (apps.journaline) s += "\tJournaline";
            if (apps.website) s += "\tBWS";
            if (apps.tpeg) s += "\tTPEG";
        }
        for (const auto& v : t.services) {
            auto clean = [](std::string x) { for (char& c : x) if (c == '\t' || c == '\n' || c == '\r') c = ' '; return x; };
            if (!s.empty()) s += "\n";
            s += std::to_string(v.shortId) + "\t" + (v.audio ? "1" : "0") + "\t" + clean(v.label) + "\t" + clean(v.codecText);
        }
    }
    return mk(e, s);
}
// The DRM alarm / announcement line: "" when none (FAC alarm, SDC announcements switched on).
FN(jstring, nativeDrmAlert)(JNIEnv* e, jobject) {
    if (!gB) return mk(e, "");
    dect2::DrmTelemetry t;
    std::string s;
    if (gB->eng.drm().telemetry(t, 0) && (t.alarm || !t.announcements.empty())) {
        s = t.alarm ? "ALARM: emergency announcement" : "Announcement";
        for (size_t i = 0; i < t.announcements.size(); i++) s += (i ? ", " : ": ") + t.announcements[i];
    }
    return mk(e, s);
}
// #904: atomic snapshot of the playing service's current and previous text messages ("" when stopped or none yet)
FN(jstring, nativeDrmText)(JNIEnv* e, jobject) {
    if (!gB || !gB->eng.running()) return mk(e, "");
    dect2::DrmTextHistoryView h;
    if (!gB->eng.drm().textHistory(-1, 0, h)) return mk(e, "");
    if (h.current.empty() && h.previous.empty()) return mk(e, "");
    auto esc = [](const std::string& s) {
        std::string o;
        o.reserve(s.size());
        for (char c : s) {
            if (c == '\\') o += "\\\\";
            else if (c == '\n') o += "\\n";
            else if (c == '\r') o += "\\r";
            else if (c == '\t') o += "\\t";
            else o += c;
        }
        return o;
    };
    std::string out = "v1\t" + std::to_string(h.shortId) + "\t" + std::to_string(h.serviceId) + "\t" + esc(h.current);
    for (const auto& m : h.previous) {
        out += "\n" + std::to_string(m.timestamp) + "\t" + esc(m.text);
    }
    return mk(e, out);
}
FN(void, nativeDrmSelect)(JNIEnv*, jobject, jint shortId) { if (!gB) return; gB->eng.drm().selectService(shortId); }
// The app's codecs folder (files/codecs: the add-ons the user imported, docs/CODECS.md) and a new look for the DRA+ add-on.
// Returns "found\tpath\tproblem" (found 1 or 0; problem empty when no library was found at all).
FN(jstring, nativeCodecs)(JNIEnv* e, jobject, jstring dir) {
    const std::string d = jstr(e, dir);
    if (!d.empty()) dect2::codec::setExtraCodecDir(d);
    // The mbelib / mbelib-neo loaders look once, on first use, and keep a miss: one that ran before the folder was known, or before the user
    // imported the library, never saw it until the app restarted (#683, #701). Look again now (a library already loaded is kept).
    dect2::nxdnAmbeRescan(); dect2::dstarAmbeRescan(); dect2::p25ImbeRescan();
    // Speech codec plug-ins (onair-codec-<id>.so) are only used once registered. The desktop does that from its voice screens; the phone has
    // none, so without this a plug-in shown as Installed never decoded a frame. The user accepted the patent and licence warning when
    // importing (codecs_warning), and only files imported into this folder are looked at.
    if (!d.empty())
        dect2::codec::registerAcceptedPlugins({d}, [](const std::string&) { return true; }, [](const std::string& id, const dect2::codec::CodecLookup& r) {
            if (!gB || r.status == dect2::codec::CodecStatus::NotInstalled) return;
            gB->eng.log(r.status == dect2::codec::CodecStatus::Ready ? "Voice codec " + id + " is ready." : "No sound from the " + id + " voice codec: " + r.message);
        });
    if (gB) onair::voiceCodecs(gB->eng);
    dect2::hdr::hdcRescan();   // HD Radio: the HDC codec the user imported (docs/CODECS.md, HDC on Android)
    const bool ok = dect2::cdr::draRescan();
    std::string path, problem;
    dect2::cdr::draAvailable(&path, &problem);
    return mk(e, std::string(ok ? "1" : "0") + "\t" + path + "\t" + problem);
}

// Settings > Codecs. The list of importable codecs with what is installed in the app's codecs folder `dir`:
// one line per codec "id\tname\tusedFor\tfiles\tsource\tinstalledFile\tabi\tproblem". installedFile is set only when the file LOADS (dlopen, the same
// test the receiver's loaders pass); a file that is there but cannot be used is in unusableFile's place with the reason in problem: "...\t\t\tabi\tproblem"
// and the file name in the 9th column.
FN(jstring, nativeCodecList)(JNIEnv* e, jobject, jstring dir) {
    const std::string d = jstr(e, dir);
    std::vector<std::string> names;
    try {
        std::error_code ec;
        for (std::filesystem::directory_iterator it(d, ec), end; !ec && it != end; it.increment(ec)) {
            std::error_code e2;
            if (it->is_regular_file(e2)) names.push_back(it->path().filename().string());
        }
    } catch (const std::exception&) {}
    std::string out;
    for (const auto& c : dect2::codec::importableCodecs()) {
        std::string file, abi, problem, bad;
        for (const auto& n : names) {
            if (dect2::codec::checkCodecName(n).id != c.id) continue;
            const auto r = dect2::codec::checkCodecFile(n, d + "/" + n, true);
            if (r.ok) { file = n; abi = r.abi; problem.clear(); bad.clear(); break; }
            if (bad.empty()) { bad = n; abi = r.abi; problem = r.problem; }
        }
        out += c.id + "\t" + c.name + "\t" + c.usedFor + "\t" + c.files + "\t" + c.source + "\t" + file + "\t" + abi + "\t" + problem + "\t" + bad + "\n";
    }
    return mk(e, out);
}
// Is this file (picked by the user, copied to a temporary place) allowed into the codecs folder? "ok\tid\tname\tusedFor\tabi\tproblem".
// tryLoad (the file is already in the app's codecs folder): also dlopen it.
FN(jstring, nativeCodecCheck)(JNIEnv* e, jobject, jstring name, jstring path, jboolean tryLoad) {
    const auto r = dect2::codec::checkCodecFile(jstr(e, name), jstr(e, path), tryLoad == JNI_TRUE);
    return mk(e, std::string(r.ok ? "1" : "0") + "\t" + r.id + "\t" + r.name + "\t" + r.usedFor + "\t" + r.abi + "\t" + r.problem);
}

FN(jstring, nativeVersion)(JNIEnv* e, jobject) { return mk(e, ONAIR_VERSION); }
