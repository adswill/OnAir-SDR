// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Sub-GHz sensors receiver, see sensors_rx.h: the samples go to the decoder program (sensors_helper.h), its lines make the device table.
#include "dect2/sensors/sensors_rx.h"
#include "dect2/sensors/sensors_health.h"
#include "dect2/sensors/sensors_names.h"
#include "dect2/sensors/sensors_tel.h"
#include "sensors_helper.h"
#include "dect2/automation/engine.h"
#include "dect2/common/mathconst.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <mutex>
#include <set>
#include <string_view>

namespace dect2 {

namespace {

int64_t wallNow() {
    return (int64_t)std::chrono::duration_cast<std::chrono::seconds>(std::chrono::system_clock::now().time_since_epoch()).count();
}

void jsonEscape(std::string& o, const char* s) {
    o += '"';
    for (; s && *s; s++) {
        const unsigned char c = (unsigned char)*s;
        if (c == '"' || c == '\\') { o += '\\'; o += (char)c; }
        else if (c == '\n') o += "\\n";
        else if (c < 0x20) { char b[8]; std::snprintf(b, sizeof b, "\\u%04x", c); o += b; }
        else o += (char)c;
    }
    o += '"';
}

std::string num3(double v) {
    char b[48];
    std::snprintf(b, sizeof b, "%.3f", v);
    return b;
}

std::string numText(double v) {
    char b[48];
    if (std::fabs(v - std::round(v)) < 1e-9 && std::fabs(v) < 1e12) std::snprintf(b, sizeof b, "%.0f", v);
    else std::snprintf(b, sizeof b, "%.3f", v);
    return b;
}

// ---- the program's JSON lines ----
size_t skipString(std::string_view s, size_t i) {   // i at the opening quote; returns the position after the closing one
    for (i++; i < s.size(); i++) {
        if (s[i] == '\\') i++;
        else if (s[i] == '"') return i + 1;
    }
    return s.size();
}
size_t skipValue(std::string_view s, size_t i) {
    if (i < s.size() && s[i] == '"') return skipString(s, i);
    int depth = 0;
    while (i < s.size()) {
        const char c = s[i];
        if (c == '"') { i = skipString(s, i); continue; }
        if (c == '{' || c == '[') depth++;
        else if (c == '}' || c == ']') { if (!depth) return i; depth--; }
        else if (c == ',' && !depth) return i;
        i++;
    }
    return i;
}
std::string unquote(std::string_view v) {
    std::string o;
    if (v.size() < 2 || v.front() != '"') return o;
    for (size_t i = 1; i + 1 < v.size(); i++) {
        if (v[i] != '\\' || i + 2 >= v.size()) { o += v[i]; continue; }
        const char c = v[++i];
        if (c == 'n') o += '\n';
        else if (c == 'u' && i + 4 < v.size()) { o += (char)std::strtol(std::string(v.substr(i + 1, 4)).c_str(), nullptr, 16); i += 4; }
        else o += c;
    }
    return o;
}
using Items = std::vector<std::pair<std::string, std::string_view>>;
// an object's keys and raw values, in order
Items items(std::string_view s) {
    Items out;
    if (s.empty() || s.front() != '{') return out;
    size_t i = 1;
    while (i < s.size() && s[i] == '"') {
        const size_t k = skipString(s, i);
        if (k >= s.size() || s[k] != ':') break;
        const size_t e = skipValue(s, k + 1);
        out.push_back({unquote(s.substr(i, k - i)), s.substr(k + 1, e - k - 1)});
        i = e < s.size() && s[e] == ',' ? e + 1 : s.size();
    }
    return out;
}
std::string_view item(const Items& v, const char* key) {
    for (const auto& e : v) if (e.first == key) return e.second;
    return {};
}
double numberOf(std::string_view v) { return std::strtod(std::string(v).c_str(), nullptr); }
std::vector<float> floats(std::string_view v) {
    std::vector<float> out;
    for (size_t i = 1; i + 1 < v.size();) {
        const size_t e = skipValue(v, i);
        out.push_back((float)numberOf(v.substr(i, e - i)));
        i = e + 1;
    }
    return out;
}

// the message as it is shown and exported: the program sends doubles in full, here they get three decimals (integers and strings stay)
std::string rounded(std::string_view s) {
    std::string o;
    for (size_t i = 0; i < s.size();) {
        size_t e = i + 1;
        if (s[i] == '"') e = skipString(s, i);
        else if (s[i] == '-' || std::isdigit((unsigned char)s[i])) {
            while (e < s.size() && std::strchr("0123456789.eE+-", s[e])) e++;
            const std::string n(s.substr(i, e - i));
            if (n.find_first_of(".eE") != std::string::npos) { o += num3(std::strtod(n.c_str(), nullptr)); i = e; continue; }
        }
        o.append(s.substr(i, e - i));
        i = e;
    }
    return o;
}

void flatten(std::vector<SensorField>& out, std::string_view obj, const std::string& prefix) {
    for (const auto& e : items(obj)) {
        const std::string key = prefix + e.first;
        const std::string_view v = e.second;
        SensorField f;
        f.key = key;
        if (v.empty() || v == "null") continue;
        if (v.front() == '"') f.text = unquote(v);
        else if (v.front() == '{') { flatten(out, v, key + "."); continue; }
        else if (v.front() == '[') f.text = rounded(v);
        else { f.numeric = true; f.num = numberOf(v); f.text = numText(f.num); }
        out.push_back(std::move(f));
    }
}

const SensorField* findField(const std::vector<SensorField>& v, const char* k) {
    for (const auto& f : v) if (f.key == k) return &f;
    return nullptr;
}

std::string kindOf(const std::vector<SensorField>& f, const std::string& model) {
    auto has = [&](const char* k) { return findField(f, k) != nullptr; };
    auto lc = model;
    for (auto& c : lc) c = (char)std::tolower((unsigned char)c);
    auto mod = [&](const char* s) { return lc.find(s) != std::string::npos; };
    if (mod("tpms") || mod("tire") || mod("tyre") || has("pressure_kPa") || has("pressure_PSI") || has("pressure_bar")) return "tpms";
    if (mod("honeywell") || mod("visonic") || mod("dsc") || mod("interlogix") || mod("kerui") || mod("alarm") || mod("smoke") || mod("pir") || mod("x10-sec") || mod("chuango") || has("alarm") || has("tamper") || has("opened") || has("motion")) return "security";
    if (has("temperature_C") || has("temperature_F") || has("humidity") || has("wind_avg_km_h") || has("wind_avg_m_s") || has("wind_avg_mi_h") || has("rain_mm") || has("pressure_hPa") || has("uv") || has("lux") || has("temperature_1_C") || has("moisture") || has("light_lux")) return "weather";
    if (has("energy_kWh") || has("power_W") || has("consumption") || has("volume_m3") || has("current_A") || has("meter_type") || has("wmbus") || mod("meter") || mod("ert") || mod("itron") || mod("r900") || mod("neptune")) return "meter";
    if (has("cmd") || has("button") || has("code") || has("command") || mod("remote") || mod("doorbell") || mod("x10") || mod("intertechno") || mod("somfy")) return "remote";
    return "other";
}

} // namespace

struct SensorsReceiver::Impl {
    // settings
    double inRate = 0, offsetHz = 0, centerHz = 433.92e6;
    uint32_t rate = 0;                 // the rate the decoder program is given
    int decim = 1;
    bool isReady = false;
    std::function<void(const std::string&)> logCb;
    std::function<void(const std::string&)> jsonCb;
    std::function<int64_t()> clock = wallNow;
    int fskMode = 0;                   // classic
    bool autoLevel = false;
    float fixedLevel = 0.0f, minLevel = -12.1442f;
    int removeAfter = 0;
    std::set<std::string> pinned;      // keys that are never removed (under setMu)
    std::mutex namesMu;
    std::map<std::string, std::string> names;   // the user's names by key (setNames, under namesMu)
    std::map<std::string, int64_t> lastEvent;   // sensor.reading: when each sensor last went out (telMu)

    // decoders: the base set and the user's changes to it
    std::string base = "default";
    std::map<unsigned, bool> changes;
    std::vector<std::string> customSpecs;
    std::mutex setMu;
    unsigned running = 0, runningCustom = 0;
    std::mutex viewMu;
    std::vector<std::string> viewPat;  // setView(): lower-case parts of the model names this view reports (empty: every sensor)

    // the decoder program and what it reported
    sensors::HelperLink link;
    std::recursive_mutex drainMu;      // its lines are handled by whoever feeds, flushes or asks for the telemetry
    std::string problem;
    bool dropped = false;
    std::vector<uint8_t> u8;           // live: the 8-bit IQ gathered for the next block
    double accI = 0, accQ = 0; int accN = 0;
    cf32 rot = cf32(1, 0), rotStep = cf32(1, 0);

    // results
    std::mutex telMu;
    SensorsTelemetry pub;
    std::vector<SensorDevice> devices;
    std::vector<SensorUnknown> unknown;
    std::vector<std::string> recent;
    uint64_t pubSeq = 0, seenSeq = ~0ull, announcedIn = 0;   // the number telemetry() reports: it moves with the content, and at least twice a second of signal
    bool announced = false;
    uint64_t seq = 0, okMsgs = 0, badPk = 0, pk = 0, pkOok = 0, pkFsk = 0;
    float lastSnr = 0, lastRssi = -200;
    uint64_t nIn = 0;
    int64_t lastPrune = 0;
    uint64_t lastUnknownHash = 0; int64_t lastUnknownUtc = 0;

    void say(const std::string& s) { if (logCb) logCb(s); }

    std::string settings() {
        std::lock_guard<std::mutex> lk(setMu);
        char b[200];
        std::snprintf(b, sizeof b, "rate %u\ncenter %.0f\nfsk %d\nautolevel %d\nlevel %.4f\nminlevel %.4f\nanalyse 1\n", rate, centerHz, fskMode,
                      autoLevel ? 1 : 0, fixedLevel, minLevel);
        std::string o = b;
        o += "decoders " + base + "\n";
        for (const auto& c : changes) o += (c.second ? "enable " : "disable ") + std::to_string(c.first) + "\n";
        o += "noflex\n";
        for (const auto& s : customSpecs) o += "flex " + s + "\n";
        return o + "sync 0\n";
    }

    static std::string dataCommand(const uint8_t* iq, size_t nSamples) {
        std::string o = "data " + std::to_string(2 * nSamples) + "\n";
        o.append((const char*)iq, 2 * nSamples);
        return o;
    }

    // live: never waits; the results come with a later call
    void process(const uint8_t* iq, size_t n) {
        link.setSettings(settings());
        if (!link.send(dataCommand(iq, n), true) && !dropped) {
            dropped = true;
            say("Sensors: the decoder program cannot keep up, some of the signal was skipped");
        }
    }

    // offline: returns when the program has done it
    void processNow(const std::string& commands) {
        link.setSettings(settings());
        link.sync(commands, 30000);
    }

    // handles what the program printed; true when there was something
    bool drain() {
        std::vector<std::string> lines;
        link.take(lines);
        const std::string why = link.problem();
        if (why != problem) {
            problem = why;
            if (!why.empty()) say("Sensors: " + why);
            std::lock_guard<std::mutex> lk(telMu);
            seq++;
        }
        for (const auto& l : lines) onLine(l);
        return !lines.empty();
    }

    void onLine(const std::string& line) {
        const Items v = items(line);
        const std::string type = unquote(item(v, "type"));
        if (type == "message") onData(unquote(item(v, "name")), v);
        else if (type == "package") {
            std::lock_guard<std::mutex> lk(telMu);
            pk++;
            if (numberOf(item(v, "fsk")) != 0) pkFsk++; else pkOok++;
            lastRssi = (float)numberOf(item(v, "rssi_db"));
            lastSnr = (float)numberOf(item(v, "snr_db"));
            if (numberOf(item(v, "decoded")) == 0) { badPk++; seq++; }
        } else if (type == "unknown") onUnknown(v);
        else if (type == "sync") {
            running = (unsigned)numberOf(item(v, "decoders"));
            runningCustom = (unsigned)numberOf(item(v, "custom"));
        }
    }

    // ---- results ----
    bool viewAccepts(const std::string& model, const std::string& kind) {
        std::lock_guard<std::mutex> lk(viewMu);
        if (viewPat.empty()) return true;
        std::string a = model;
        for (auto& c : a) c = (char)std::tolower((unsigned char)c);
        for (const auto& p : viewPat) {
            if (p.rfind("kind:", 0) == 0) { if (kind == p.substr(5)) return true; }       // "kind:meter": the kind the decoder's fields say (kindOf)
            else if (a.find(p) != std::string::npos) return true;
        }
        return false;
    }
    void onData(const std::string& decoder, const Items& v) {
        const std::string_view data = item(v, "data");
        const bool haveLevel = !item(v, "rssi_db").empty();
        std::vector<SensorField> f;
        flatten(f, data, "");
        {   // a sensor-family entry (setView) reports its own family only; the package still counts as recognised
            const SensorField* vm = findField(f, "model");
            const std::string vmodel = vm ? vm->text : decoder;
            if (!viewAccepts(vmodel, kindOf(f, vmodel))) return;
        }
        const std::string js = rounded(data);
        if (jsonCb) jsonCb(js);
        const int64_t now = clock();
        std::lock_guard<std::mutex> lk(telMu);
        okMsgs++;
        const SensorField* mf = findField(f, "model");
        std::string model = mf ? mf->text : decoder;
        std::string id, ch;
        if (auto* x = findField(f, "id")) id = x->text;
        if (auto* x = findField(f, "channel")) ch = x->text;
        const std::string key = model + "|" + id + "|" + ch;
        SensorDevice* dev = nullptr;
        for (auto& e : devices) if (e.key == key) { dev = &e; break; }
        if (!dev) {
            if (devices.size() >= kSensorsDevicesMax) devices.pop_back();
            devices.insert(devices.begin(), SensorDevice());
            dev = &devices.front();
            dev->key = key; dev->model = model; dev->id = id; dev->channel = ch;
            dev->firstSeen = now;
        } else if (dev != &devices.front()) {
            std::rotate(devices.begin(), devices.begin() + (dev - devices.data()), devices.begin() + (dev - devices.data()) + 1);
            dev = &devices.front();
        }
        dev->count++;
        dev->lastSeen = now;
        dev->json = js;
        if (haveLevel) { dev->rssiDb = (float)numberOf(item(v, "rssi_db")); dev->snrDb = (float)numberOf(item(v, "snr_db")); }
        for (const auto& nf : f) {
            bool done = false;
            for (auto& e : dev->latest) if (e.key == nf.key) { e = nf; done = true; break; }
            if (!done) dev->latest.push_back(nf);
            if (nf.numeric && nf.key != "id" && nf.key != "channel" && nf.key != "subtype" && nf.key != "mic") {
                SensorSeries* s = nullptr;
                for (auto& e : dev->history) if (e.key == nf.key) { s = &e; break; }
                if (!s) { dev->history.push_back(SensorSeries()); s = &dev->history.back(); s->key = nf.key; }
                // the radios send each message several times: one history point per second and value
                if (s->pts.empty() || s->pts.back().utc != now) {
                    s->pts.push_back({now, nf.num});
                    if (s->pts.size() > kSensorsHistoryMax) s->pts.erase(s->pts.begin(), s->pts.begin() + (s->pts.size() - kSensorsHistoryMax));
                } else s->pts.back().v = nf.num;
            }
            if (nf.key == "battery_ok" && nf.numeric) dev->batteryOk = nf.num > 0.5 ? 1 : 0;
            if (nf.key == "battery" && !nf.numeric) dev->batteryOk = (nf.text == "OK" || nf.text == "ok") ? 1 : (nf.text == "LOW" || nf.text == "Low" || nf.text == "low") ? 0 : dev->batteryOk;
        }
        dev->kind = kindOf(dev->latest, dev->model);
        sensorHealthMessage(dev->health, *dev, dev->lastSeen);
        recent.insert(recent.begin(), js);
        if (recent.size() > kSensorsRecentMax) recent.pop_back();
        if (haveLevel) lastSnr = (float)numberOf(item(v, "snr_db"));
        seq++;
        // sensor.reading for the automations and Integrations: once per transmission (the radio's repeats within 2 s are one reading)
        if (automation::wants(automation::FSensor)) {
            if (lastEvent.size() > 4 * kSensorsDevicesMax) lastEvent.clear();
            int64_t& le = lastEvent[key];
            if (le == 0 || now - le >= 2 || now < le) {
                le = now;
                std::string nm;
                { std::lock_guard<std::mutex> sl(namesMu); auto it = names.find(key); if (it != names.end()) nm = it->second; }
                automation::Event ev = sensorReadingEvent(*dev, nm, (double)now, centerHz);
                automation::emit(std::move(ev));
            }
        }
    }

    void onUnknown(const Items& v) {
        const uint64_t h = std::strtoull(unquote(item(v, "hash")).c_str(), nullptr, 10);
        const int64_t now = clock();
        if (h == lastUnknownHash && now - lastUnknownUtc < 3) return;   // the repeat of a package that was just shown
        lastUnknownHash = h; lastUnknownUtc = now;
        SensorUnknown u;
        auto num = [&](const char* k) { return numberOf(item(v, k)); };
        auto str = [&](const char* k) { return unquote(item(v, k)); };
        u.utc = now;
        u.fsk = num("fsk") != 0;
        u.pulses = (int)num("pulses");
        u.durationMs = num("duration_ms");
        u.rssiDb = (float)num("rssi_db"); u.snrDb = (float)num("snr_db");
        u.freqMHz = num("freq_mhz");
        u.shortUs = num("short_us"); u.longUs = num("long_us"); u.gapLimitUs = num("gap_limit_us"); u.resetUs = num("reset_us");
        u.guess = str("guess"); u.flexSpec = str("flex"); u.bits = str("bits"); u.hex = str("hex"); u.widths = str("widths"); u.modName = str("modulation");
        u.pulseUs = floats(item(v, "pulse_us")); u.gapUs = floats(item(v, "gap_us"));
        std::lock_guard<std::mutex> lk(telMu);
        unknown.insert(unknown.begin(), std::move(u));
        if (unknown.size() > kSensorsUnknownMax) unknown.pop_back();
        seq++;
    }

    void prune(int64_t now) {
        if (removeAfter <= 0) return;
        std::lock_guard<std::mutex> lk(setMu);
        for (auto& d : devices) sensorHealthTick(d.health, now);
        for (size_t i = devices.size(); i-- > 0;)
            if (now - devices[i].lastSeen > removeAfter && !pinned.count(devices[i].key)) devices.erase(devices.begin() + (long)i);
    }

    void publish() {
        std::lock_guard<std::mutex> lk(telMu);
        const int64_t now = clock();
        if (now != lastPrune) { lastPrune = now; prune(now); }
        // telemetry() hands out only a newer seq. The content counter alone stays 0 until the first sensor is heard, so the screen said
        // "starting" until then: the first block of a run, a change, and every half second of signal are announced too
        if (!announced || seq != seenSeq || (rate && nIn - announcedIn >= rate / 2)) { announced = true; seenSeq = seq; announcedIn = nIn; ++pubSeq; }
        pub.seq = pubSeq;
        pub.state = okMsgs ? 2 : (pk ? 1 : 0);
        pub.snrDb = lastSnr; pub.levelDb = lastRssi;
        pub.dataValid = okMsgs > 0;
        pub.blocksOk = okMsgs; pub.blocksBad = badPk;
        pub.packages = pk; pub.ookPackages = pkOok; pub.fskPackages = pkFsk;
        pub.inputRate = inRate; pub.workRate = rate;
        pub.timeSec = rate ? (double)nIn / rate : 0;
        pub.protocols = running;
        pub.customProtocols = runningCustom;
        pub.problem = problem;
        pub.devices = devices;
        { std::lock_guard<std::mutex> vl(viewMu); if (viewPat.empty()) pub.unknown = unknown; else pub.unknown.clear(); }
        pub.recent = recent;
    }
};

SensorsReceiver::SensorsReceiver() : p_(new Impl) {}
SensorsReceiver::~SensorsReceiver() = default;

void SensorsReceiver::setLogCallback(std::function<void(const std::string&)> cb) { p_->logCb = std::move(cb); }
void SensorsReceiver::setJsonCallback(std::function<void(const std::string&)> cb) { p_->jsonCb = std::move(cb); }
void SensorsReceiver::setClock(std::function<int64_t()> clk) { p_->clock = std::move(clk); }
void SensorsReceiver::setFskMode(int m) { p_->fskMode = m; }
void SensorsReceiver::setFixedLevelDb(float db) { p_->fixedLevel = db; }
void SensorsReceiver::setMinLevelDb(float db) { p_->minLevel = db; }
void SensorsReceiver::setAutoLevel(bool on) { p_->autoLevel = on; }
void SensorsReceiver::setRemoveAfterSec(int s) { p_->removeAfter = s; }
void SensorsReceiver::setPinned(const std::vector<std::string>& keys) {
    std::lock_guard<std::mutex> lk(p_->setMu);
    p_->pinned = std::set<std::string>(keys.begin(), keys.end());
}
void SensorsReceiver::setNames(const std::map<std::string, std::string>& byKey) {
    std::lock_guard<std::mutex> lk(p_->namesMu);
    p_->names = byKey;
}
void SensorsReceiver::setCenterHz(double hz) { p_->centerHz = hz; }
bool SensorsReceiver::ready() const { return p_->isReady; }

void SensorsReceiver::configure(double inputRateHz) {
    Impl& s = *p_;
    s.inRate = inputRateHz;
    s.isReady = inputRateHz >= sensorsTuning().minSampleRate - 1;
    if (!s.isReady) { if (inputRateHz > 0) s.say("Sensors: the sample rate is too low (200 ksps at least)"); return; }
    // up to 1.1 Msps the input is used as it is (smart meters need the fast clock); faster inputs are averaged down towards 1 Msps
    s.decim = std::max(1, (int)std::lround(inputRateHz / 1.024e6));
    s.rate = (uint32_t)std::lround(inputRateHz / s.decim);
    s.u8.clear(); s.u8.reserve(1 << 17);
    s.announced = false;
    s.accI = s.accQ = 0; s.accN = 0;
    const double w = -2 * math::kPi * s.offsetHz / inputRateHz;
    s.rotStep = cf32((float)std::cos(w), (float)std::sin(w)); s.rot = cf32(1, 0);
    s.say("Sensors: listening, rtl_433 decoders (OOK and FSK, PWM / PPM / Manchester / PCM), pulse detector at " + std::to_string(s.rate / 1000) + " ksps");
}

void SensorsReceiver::setSignalOffset(double hz) {
    Impl& s = *p_;
    s.offsetHz = hz;
    if (s.inRate > 0) {
        const double w = -2 * math::kPi * hz / s.inRate;
        s.rotStep = cf32((float)std::cos(w), (float)std::sin(w));
    }
}

void SensorsReceiver::reset() {
    Impl& s = *p_;
    std::lock_guard<std::recursive_mutex> dl(s.drainMu);
    s.u8.clear(); s.accI = s.accQ = 0; s.accN = 0; s.nIn = 0;
    s.announced = false;   // the first block of the new run is reported at once
    s.dropped = false;
    s.link.clearQueue();
    s.link.sendIfRunning("reset\n");
}

void SensorsReceiver::setView(const std::string& patterns) {
    Impl& s = *p_;
    std::lock_guard<std::mutex> lk(s.viewMu);
    s.viewPat.clear();
    std::string cur;
    for (char c : patterns + "|") {
        if (c == '|') { if (!cur.empty()) s.viewPat.push_back(cur); cur.clear(); }
        else cur += (char)std::tolower((unsigned char)c);
    }
}

void SensorsReceiver::clearResults() {
    Impl& s = *p_;
    std::lock_guard<std::mutex> lk(s.telMu);
    s.devices.clear(); s.unknown.clear(); s.recent.clear();
    s.okMsgs = s.badPk = s.pk = s.pkOok = s.pkFsk = 0;
    s.seq++;
}

void SensorsReceiver::feedCu8(const uint8_t* iq, size_t n, uint32_t rate) {
    Impl& s = *p_;
    s.rate = rate;
    s.processNow(Impl::dataCommand(iq, n));
    std::lock_guard<std::recursive_mutex> dl(s.drainMu);
    s.nIn += n;
    s.drain();
    s.publish();
}

void SensorsReceiver::flush() {
    Impl& s = *p_;
    const size_t n = s.u8.size() / 2;
    if (s.rate) {
        std::string cmd = n ? Impl::dataCommand(s.u8.data(), n) : std::string();
        s.processNow(cmd + "flush\n");
    }
    s.u8.clear();
    std::lock_guard<std::recursive_mutex> dl(s.drainMu);
    s.nIn += n;
    s.drain();
    s.publish();
}

void SensorsReceiver::feed(const cf32* x, size_t n) {
    Impl& s = *p_;
    if (!s.isReady) return;
    const int D = s.decim;
    const float inv = 127.5f / (float)D;
    for (size_t i = 0; i < n; i++) {
        const cf32 v = x[i] * s.rot;
        s.rot *= s.rotStep;
        s.accI += v.real(); s.accQ += v.imag();
        if (++s.accN == D) {
            const float fi = (float)s.accI * inv + 127.5f, fq = (float)s.accQ * inv + 127.5f;
            s.u8.push_back((uint8_t)std::min(255.f, std::max(0.f, std::floor(fi + 0.5f))));
            s.u8.push_back((uint8_t)std::min(255.f, std::max(0.f, std::floor(fq + 0.5f))));
            s.accI = s.accQ = 0; s.accN = 0;
        }
    }
    if (s.u8.size() / 2 >= 32768) {
        const size_t k = s.u8.size() / 2;
        s.process(s.u8.data(), k);
        s.u8.clear();
        std::lock_guard<std::recursive_mutex> dl(s.drainMu);
        s.nIn += k;
        s.drain();
        s.publish();
    }
    // keep the unit-magnitude drift of the rotator in check
    const float m = std::abs(s.rot);
    if (m > 0) s.rot /= m;
}

bool SensorsReceiver::telemetry(SensorsTelemetry& out, uint64_t lastSeq) {
    {   // results that arrived after the last block of a stream
        std::unique_lock<std::recursive_mutex> dl(p_->drainMu, std::try_to_lock);
        if (dl.owns_lock() && p_->drain()) p_->publish();
    }
    std::lock_guard<std::mutex> lk(p_->telMu);
    if (p_->pub.seq <= lastSeq) return false;
    out = p_->pub;
    return true;
}

int SensorsReceiver::setCustomDecoders(const std::vector<std::string>& specs) {
    Impl& s = *p_;
    std::vector<std::string> ok;
    for (const auto& sp : specs) if (checkFlexSpec(sp).empty()) ok.push_back(sp);
    std::lock_guard<std::mutex> lk(s.setMu);
    s.customSpecs = ok;
    return (int)ok.size();
}

std::string SensorsReceiver::checkFlexSpec(const std::string& spec) {
    if (spec.empty()) return "empty";
    static const char* const kBad = "not a valid flex decoder definition (needs n=name,m=OOK_PWM|OOK_PPM|OOK_PCM|OOK_MC_ZEROBIT|OOK_DMC|FSK_PCM|FSK_PWM|FSK_MC_ZEROBIT, s=, l=, r= in microseconds)";
    if (spec.find_first_of("\r\n") != std::string::npos) return kBad;
    static std::mutex mu;
    static std::map<std::string, bool> known;
    std::lock_guard<std::mutex> lk(mu);
    auto it = known.find(spec);
    if (it == known.end()) {
        // tried in a program of its own: whatever a definition does there, OnAir carries on
        std::string out, err;
        if (!sensors::helperRun({"--pipe"}, "flex " + spec + "\nquit\n", out, err)) return err;
        if (known.size() > 500) known.clear();
        it = known.emplace(spec, out.find("{\"type\":\"flex\",\"ok\":1}") != std::string::npos).first;
    }
    return it->second ? "" : kBad;
}

std::vector<SensorProtocolInfo> SensorsReceiver::protocols() {
    static std::mutex mu;
    static std::vector<SensorProtocolInfo> list;
    static std::chrono::steady_clock::time_point retry;
    std::lock_guard<std::mutex> lk(mu);
    if (!list.empty() || std::chrono::steady_clock::now() < retry) return list;
    std::string out, err;
    sensors::helperRun({"--list"}, "", out, err);
    for (size_t from = 0, nl; (nl = out.find('\n', from)) != std::string::npos; from = nl + 1) {
        const Items v = items(std::string_view(out).substr(from, nl - from));
        const unsigned num = (unsigned)numberOf(item(v, "protocol"));
        if (num) list.push_back({num, unquote(item(v, "name")), numberOf(item(v, "default")) != 0, (unsigned)numberOf(item(v, "modulation"))});
    }
    if (list.empty()) retry = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    return list;
}

void SensorsReceiver::enableAll(bool includeDefaultOff) {
    Impl& s = *p_;
    std::lock_guard<std::mutex> lk(s.setMu);
    s.base = includeDefaultOff ? "all" : "default";
    s.changes.clear();
}

void SensorsReceiver::setProtocolEnabled(unsigned num, bool on) {
    Impl& s = *p_;
    std::lock_guard<std::mutex> lk(s.setMu);
    if (num) s.changes[num] = on;
}

int SensorsReceiver::decodeCode(const std::string& code, std::vector<std::string>* json) {
    Impl& s = *p_;
    std::string line = code;
    for (auto& c : line) if (c == '\r' || c == '\n') c = ' ';
    std::lock_guard<std::recursive_mutex> dl(s.drainMu);
    auto prev = s.jsonCb;
    s.jsonCb = [&](const std::string& j) { if (json) json->push_back(j); };
    const unsigned before = (unsigned)s.okMsgs;
    s.processNow("code " + line + "\n");
    s.drain();
    s.jsonCb = prev;
    s.publish();
    return (int)((unsigned)s.okMsgs - before);
}

void SensorsReceiver::setProtocolsOnly(const std::vector<unsigned>& nums) {
    Impl& s = *p_;
    std::lock_guard<std::mutex> lk(s.setMu);
    s.base = "none";
    s.changes.clear();
    for (unsigned n : nums) if (n) s.changes[n] = true;
}

void SensorsReceiver::killDecoderProgram() { p_->link.kill(); }

// ---- export ----
std::string sensorsCsv(const SensorsTelemetry& t) {
    std::set<std::string> keys;
    for (const auto& d : t.devices)
        for (const auto& f : d.latest)
            if (f.numeric && f.key != "id" && f.key != "channel") keys.insert(f.key);
    auto q = [](const std::string& s) {
        if (s.find_first_of(",\"\n") == std::string::npos) return s;
        std::string o = "\"";
        for (char c : s) { if (c == '"') o += '"'; o += c; }
        return o + "\"";
    };
    std::string o = "model,id,channel,kind,count,first_seen,last_seen,rssi_db,snr_db";
    for (const auto& k : keys) o += "," + k;
    o += "\n";
    for (const auto& d : t.devices) {
        char b[160];
        std::snprintf(b, sizeof b, ",%s,%llu,%lld,%lld,%.1f,%.1f", d.kind.c_str(), (unsigned long long)d.count, (long long)d.firstSeen, (long long)d.lastSeen, d.rssiDb, d.snrDb);
        o += q(d.model) + "," + q(d.id) + "," + q(d.channel) + b;
        for (const auto& k : keys) {
            o += ",";
            if (auto* f = findField(d.latest, k.c_str())) o += f->text;
        }
        o += "\n";
    }
    return o;
}

std::string sensorsJson(const SensorsTelemetry& t) {
    std::string o = "[";
    bool first = true;
    for (const auto& d : t.devices) {
        if (!first) o += ",\n";
        first = false;
        o += "{";
        o += "\"model\":"; jsonEscape(o, d.model.c_str());
        o += ",\"id\":"; jsonEscape(o, d.id.c_str());
        o += ",\"channel\":"; jsonEscape(o, d.channel.c_str());
        o += ",\"kind\":"; jsonEscape(o, d.kind.c_str());
        o += ",\"count\":" + std::to_string(d.count);
        o += ",\"first_seen\":" + std::to_string(d.firstSeen) + ",\"last_seen\":" + std::to_string(d.lastSeen);
        o += ",\"rssi_db\":" + num3(d.rssiDb) + ",\"snr_db\":" + num3(d.snrDb);
        o += ",\"values\":{";
        bool f1 = true;
        for (const auto& f : d.latest) {
            if (!f1) o += ",";
            f1 = false;
            jsonEscape(o, f.key.c_str());
            o += ":";
            if (f.numeric) o += numText(f.num); else jsonEscape(o, f.text.c_str());
        }
        o += "}}";
    }
    return o + "]\n";
}

std::string sensorsMqtt(const SensorsTelemetry& t, const std::string& prefix) {
    auto clean = [](std::string s) { for (auto& c : s) if (c == '/' || c == ' ' || c == '#' || c == '+') c = '_'; return s; };
    std::string o;
    for (const auto& d : t.devices) {
        std::string topic = prefix + "/devices/" + clean(d.model);
        if (!d.channel.empty()) topic += "/" + clean(d.channel);
        if (!d.id.empty()) topic += "/" + clean(d.id);
        for (const auto& f : d.latest) {
            if (f.key == "model" || f.key == "id" || f.key == "channel") continue;
            o += topic + "/" + clean(f.key) + " " + f.text + "\n";
        }
        o += topic + "/rssi " + num3(d.rssiDb) + "\n";
    }
    return o;
}

ModeTuning sensorsTuning() {
    ModeTuning t;
    t.stdMode = 243; t.id = "sensors"; t.name = "Sub-GHz sensors";
    t.minMhz = 300; t.maxMhz = 928; t.defMhz = 433.92;
    t.sampleRate = 250e3;
    t.basebandHz = 0;
    t.bandwidthMhz = 0.25;
    t.minSampleRate = 200e3;
    t.tuneOffsetHz = 0;
    t.carrierAtCentre = true;   // OOK carriers can sit on the centre: the DC removal would take them with the spike
    return t;
}

} // namespace dect2
