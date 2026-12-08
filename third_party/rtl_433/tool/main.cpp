// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-rtl433: rtl_433's pulse detector, slicers and device decoders as a filter. 8-bit IQ in on stdin, JSON lines out on stdout.
// The command line and the text protocol of --pipe are described in README.md next to this file.
//
// The pipeline in process() follows rtl_433's push_sdr_flow() (src/r_flow.c, GPL-2.0-or-later, (C) Benjamin Larsson, Tommy Vestermark
// and others), the slicer dispatch follows r_api.c.
#include "analyze.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

extern "C" {
#include "baseband.h"
#include "bitbuffer.h"
#include "data.h"
#include "list.h"
#include "onair_rtl433.h"
#include "pulse_data.h"
#include "pulse_detect.h"
#include "pulse_slicer.h"
#include "r_device.h"
}

namespace {

constexpr size_t kBlockSamples = 32768;

void jsonString(std::string& o, const char* s) {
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

// --pipe sends every double in full and always with a point or an exponent (so it stays apart from an integer); the shell prints three decimals
bool gFull = false;
std::string numStr(double v) {
    char b[48];
    std::snprintf(b, sizeof b, gFull ? "%.17g" : "%.3f", std::isfinite(v) ? v : 0.0);
    std::string o = b;
    if (o.find_first_of(".eE") == std::string::npos) o += ".0";
    return o;
}

// the value of a data_t as rtl_433's JSON output prints it
void valueJson(std::string& o, data_type_t type, data_value_t v);
void dataJson(std::string& o, const data_t* d) {
    o += '{';
    bool first = true;
    for (; d; d = d->next) {
        if (!first) o += ',';
        first = false;
        jsonString(o, d->key);
        o += ':';
        valueJson(o, d->type, d->value);
    }
    o += '}';
}
void valueJson(std::string& o, data_type_t type, data_value_t v) {
    switch (type) {
    case DATA_INT: o += std::to_string(v.v_int); break;
    case DATA_DOUBLE: o += numStr(v.v_dbl); break;
    case DATA_STRING: jsonString(o, (const char*)v.v_ptr); break;
    case DATA_DATA: dataJson(o, (const data_t*)v.v_ptr); break;
    case DATA_ARRAY: {
        const data_array_t* a = (const data_array_t*)v.v_ptr;
        o += '[';
        for (int i = 0; a && i < a->num_values; i++) {
            if (i) o += ',';
            if (a->type == DATA_INT) o += std::to_string(((const int*)a->values)[i]);
            else if (a->type == DATA_DOUBLE) o += numStr(((const double*)a->values)[i]);
            else if (a->type == DATA_STRING) jsonString(o, ((const char* const*)a->values)[i]);
            else if (a->type == DATA_ARRAY) {
                data_value_t e; e.v_ptr = ((void* const*)a->values)[i];
                valueJson(o, DATA_ARRAY, e);
            } else o += "null";
        }
        o += ']';
        break;
    }
    default: o += "null"; break;
    }
}

int runSlicer(const pulse_data_t* pd, r_device* d, bool fsk) {
    switch (d->modulation) {
    case OOK_PULSE_PCM: return fsk ? 0 : pulse_slicer_pcm(pd, d);
    case OOK_PULSE_PPM: return fsk ? 0 : pulse_slicer_ppm(pd, d);
    case OOK_PULSE_PWM: return fsk ? 0 : pulse_slicer_pwm(pd, d);
    case OOK_PULSE_MANCHESTER_ZEROBIT: return fsk ? 0 : pulse_slicer_manchester_zerobit(pd, d);
    case OOK_PULSE_PIWM_RAW: return fsk ? 0 : pulse_slicer_piwm_raw(pd, d);
    case OOK_PULSE_PIWM_DC: return fsk ? 0 : pulse_slicer_piwm_dc(pd, d);
    case OOK_PULSE_DMC: return fsk ? 0 : pulse_slicer_dmc(pd, d);
    case OOK_PULSE_PWM_OSV1: return fsk ? 0 : pulse_slicer_osv1(pd, d);
    case OOK_PULSE_NRZS: return fsk ? 0 : pulse_slicer_nrzs(pd, d);
    case OOK_PULSE_RZI: return fsk ? 0 : pulse_slicer_rzi(pd, d);
    case FSK_PULSE_PCM: return fsk ? pulse_slicer_pcm(pd, d) : 0;
    case FSK_PULSE_PWM: return fsk ? pulse_slicer_pwm(pd, d) : 0;
    case FSK_PULSE_MANCHESTER_ZEROBIT: return fsk ? pulse_slicer_manchester_zerobit(pd, d) : 0;
    default: return 0;
    }
}

bool isDecoder(const r_device* d) { return d && d->decode_fn && !d->create_fn; }

struct Receiver {
    // output: pipe mode wraps every line in a typed object, the plain mode prints the decoded data only
    bool pipe = false, analyseUnknown = false;
    uint32_t rate = 250000;
    double centerHz = 433.92e6;
    int fskMode = FSK_PULSE_DETECT_OLD;   // classic: 2946 of 3031 rtl_433 test samples pass with it, 2147 with the auto mode of the vendored version
    bool autoLevel = false;
    float fixedLevel = 0.0f, minLevel = -12.1442f, minSnr = 9.0f;
    float minLevelAuto = 0, noiseLevel = 0;

    std::vector<char> on;                 // by device index (protocol number - 1)
    std::vector<std::string> flex;
    std::vector<r_device*> devs, customDevs;
    bool dirty = true;

    pulse_detect_t* pd = nullptr;
    pulse_data_t* pulse = nullptr;        // heap: the arrays are large
    pulse_data_t* fskPulse = nullptr;
    filter_state_t lp;
    demodfm_state_t fm;
    std::vector<uint16_t> tmp;
    std::vector<int16_t> am, fmb;
    uint64_t inputPos = 0;
    const pulse_data_t* curPd = nullptr;
    int eventsInPackage = 0;

    Receiver() {
        baseband_init();
        pd = pulse_detect_create();
        pulse = (pulse_data_t*)calloc(1, sizeof(pulse_data_t));
        fskPulse = (pulse_data_t*)calloc(1, sizeof(pulse_data_t));
        on.assign(onair_rtl433_device_count(), 0);
        select("default");
        reset();
    }
    ~Receiver() {
        freeDevs();
        pulse_detect_free(pd);
        free(pulse);
        free(fskPulse);
    }
    void reset() {
        std::memset(&lp, 0, sizeof lp);
        std::memset(&fm, 0, sizeof fm);
        baseband_low_pass_filter_reset(&lp);
        baseband_demod_FM_reset(&fm);
        pulse_detect_reset(pd);
        inputPos = 0;
        minLevelAuto = noiseLevel = 0;
        levels();
    }
    void levels() { pulse_detect_set_levels(pd, 0, fixedLevel, autoLevel && minLevelAuto != 0.0f ? minLevelAuto : minLevel, minSnr, 0); }

    void select(const std::string& what) {
        for (unsigned i = 0; i < on.size(); i++) {
            const r_device* d = onair_rtl433_device(i);
            on[i] = isDecoder(d) && what != "none" && (d->disabled == 0 || (what == "all" && d->disabled <= 2));
        }
        dirty = true;
    }
    void enable(unsigned num, bool v) {
        if (num >= 1 && num <= on.size()) { on[num - 1] = v; dirty = true; }
    }
    bool addFlex(const std::string& spec) {
        r_device* d = spec.empty() ? nullptr : onair_rtl433_flex_create(spec.c_str());
        if (!d) return false;
        free(d->decode_ctx);
        free(d);
        flex.push_back(spec);
        dirty = true;
        return true;
    }

    void freeDevs() {
        for (auto* d : devs) { free(d->decode_ctx); free(d); }
        for (auto* d : customDevs) { free(d->decode_ctx); free(d); }
        devs.clear(); customDevs.clear();
    }
    void rebuild() {
        if (!dirty) return;
        freeDevs();
        for (unsigned i = 0; i < on.size(); i++) {
            const r_device* src = onair_rtl433_device(i);
            if (!on[i] || !isDecoder(src)) continue;
            r_device* d = (r_device*)malloc(sizeof(r_device));
            *d = *src;
            d->protocol_num = i + 1;
            d->verbose = 0; d->verbose_bits = 0;
            d->log_fn = nullptr;
            d->output_fn = outFn;
            d->output_ctx = this;
            devs.push_back(d);
        }
        for (const auto& s : flex) {
            r_device* d = onair_rtl433_flex_create(s.c_str());
            if (!d) continue;
            d->verbose = 0; d->verbose_bits = 0; d->log_fn = nullptr;
            d->output_fn = outFn; d->output_ctx = this;
            d->priority = 0;
            customDevs.push_back(d);
        }
        dirty = false;
    }

    static void emit(const std::string& line) {
        std::fwrite(line.data(), 1, line.size(), stdout);
        std::fputc('\n', stdout);
    }

    static void outFn(r_device* d, data_t* data) {
        Receiver* self = (Receiver*)d->output_ctx;
        if (self) self->onData(d, data);
        data_free(data);
    }
    void onData(r_device* d, data_t* data) {
        eventsInPackage++;
        std::string o;
        if (!pipe) { dataJson(o, data); emit(o); std::fflush(stdout); return; }
        o = "{\"type\":\"message\",\"name\":";
        jsonString(o, d && d->name ? d->name : "?");
        o += ",\"protocol\":" + std::to_string(d ? d->protocol_num : 0u);
        if (curPd) o += ",\"rssi_db\":" + numStr(curPd->rssi_db) + ",\"snr_db\":" + numStr(curPd->snr_db);
        o += ",\"data\":";
        dataJson(o, data);
        o += '}';
        emit(o);
    }

    void calcRssiSnr(pulse_data_t* p) {
        const float hi = p->ook_high_estimate > 0 ? (float)p->ook_high_estimate : 1.f;
        const float lo = p->ook_low_estimate > 0 ? (float)p->ook_low_estimate : 1.f;
        const int maxHigh = DB_TO_AMP(0);
        const float mx = hi < maxHigh ? hi : (float)maxHigh;
        const float asnr = mx / lo;
        const float f1 = (float)p->fsk_f1_est / INT16_MAX * (float)rate / 2.0f;
        const float f2 = (float)p->fsk_f2_est / INT16_MAX * (float)rate / 2.0f;
        p->freq1_hz = f1 + (float)centerHz;
        p->freq2_hz = f2 + (float)centerHz;
        p->centerfreq_hz = (float)centerHz;
        p->depth_bits = 8;
        p->range_db = 42.1442f;
        p->rssi_db = 10.0f * log10f(hi) - 42.1442f;
        p->noise_db = 10.0f * log10f(lo) - 42.1442f;
        p->snr_db = 10.0f * log10f(asnr);
    }

    // every enabled decoder, by priority; run(d) applies one decoder to the input
    template <class F> int runAll(F run) {
        unsigned nextPrio = 0;
        int events = 0;
        for (unsigned prio = 0; !events && prio < 0xffffffffu; prio = nextPrio) {
            nextPrio = 0xffffffffu;
            auto each = [&](r_device* d) {
                if (d->priority > prio && d->priority < nextPrio) nextPrio = d->priority;
                if (d->priority != prio) return;
                events += run(d);
            };
            for (auto* d : devs) each(d);
            for (auto* d : customDevs) each(d);
        }
        return events;
    }

    void packageDone(pulse_data_t* p, bool fsk) {
        calcRssiSnr(p);
        curPd = p;
        eventsInPackage = 0;
        const int ev = runAll([&](r_device* d) { return runSlicer(p, d, fsk); });
        curPd = nullptr;
        const bool decoded = ev > 0 || eventsInPackage > 0;
        if (pipe)
            emit(std::string("{\"type\":\"package\",\"fsk\":") + (fsk ? "1" : "0") + ",\"decoded\":" + (decoded ? "1" : "0") +
                 ",\"rssi_db\":" + numStr(p->rssi_db) + ",\"snr_db\":" + numStr(p->snr_db) + "}");
        // a package that nothing took: noise mostly; a clear one goes to the analyser
        if (!decoded && analyseUnknown && p->num_pulses >= 24 && p->snr_db >= 8.f) unknown(p, fsk);
    }

    void unknown(const pulse_data_t* p, bool fsk) {
        r433tool::Unknown u;
        r433tool::analyse(p, fsk, u);
        uint64_t h = 1469598103934665603ull;
        for (unsigned i = 0; i < p->num_pulses; i++) {
            h = (h ^ (uint64_t)(p->pulse[i] / 4)) * 1099511628211ull;
            h = (h ^ (uint64_t)(p->gap[i] / 4)) * 1099511628211ull;
        }
        std::string o = "{\"type\":\"unknown\",\"hash\":\"" + std::to_string(h) + "\",\"fsk\":" + (fsk ? "1" : "0");
        auto num = [&](const char* k, double v) { o += std::string(",\"") + k + "\":" + numStr(v); };
        auto str = [&](const char* k, const std::string& v) { o += std::string(",\"") + k + "\":"; jsonString(o, v.c_str()); };
        auto list = [&](const char* k, const std::vector<float>& v) {
            o += std::string(",\"") + k + "\":[";
            for (size_t i = 0; i < v.size(); i++) { if (i) o += ','; o += numStr(v[i]); }
            o += ']';
        };
        num("pulses", u.pulses); num("duration_ms", u.durationMs); num("rssi_db", p->rssi_db); num("snr_db", p->snr_db);
        num("freq_mhz", (fsk ? p->freq1_hz : p->centerfreq_hz) / 1e6);
        num("short_us", u.shortUs); num("long_us", u.longUs); num("gap_limit_us", u.gapLimitUs); num("reset_us", u.resetUs);
        str("guess", u.guess); str("flex", u.flexSpec); str("bits", u.bits); str("hex", u.hex); str("widths", u.widths); str("modulation", u.modName);
        list("pulse_us", u.pulseUs); list("gap_us", u.gapUs);
        o += '}';
        emit(o);
    }

    // one block of 8-bit IQ (n == 0: flush the package that is still open)
    void process(const uint8_t* iq, size_t n) {
        rebuild();
        if (n) {
            tmp.resize(n); am.resize(n); fmb.resize(n);
            const float avg = envelope_detect_nolut(iq, tmp.data(), (uint32_t)n);
            if (autoLevel) {
                if (minLevelAuto == 0.0f) minLevelAuto = minLevel;
                if (noiseLevel == 0.0f) noiseLevel = minLevelAuto - 3.0f;
                const bool noiseOnly = avg < noiseLevel + 3.0f;
                if (noiseOnly) {
                    noiseLevel = (noiseLevel * 7 + avg) / 8;
                    if (noiseLevel < minLevel - 3.0f && std::fabs(minLevelAuto - noiseLevel - 3.0f) > 1.0f) {
                        minLevelAuto = noiseLevel + 3.0f;
                        levels();
                    }
                } else noiseLevel = (noiseLevel * 31 + avg) / 32;
            }
            baseband_low_pass_filter(&lp, tmp.data(), am.data(), (uint32_t)n);
            const float fmLow = fskMode ? 0.2f : 0.1f;
            baseband_demod_FM(&fm, iq, fmb.data(), (uint32_t)n, rate, fmLow);
        }
        int type = PULSE_DATA_OOK;
        while (type) {
            type = pulse_detect_package(pd, am.data(), fmb.data(), (int)n, rate, inputPos, pulse, fskPulse, (unsigned)fskMode);
            if (type == PULSE_DATA_OOK) packageDone(pulse, false);
            else if (type == PULSE_DATA_FSK) packageDone(fskPulse, true);
        }
        inputPos += n;
    }

    void code(const std::string& c) {
        rebuild();
        curPd = nullptr;
        runAll([&](r_device* d) { return pulse_slicer_string(c.c_str(), d); });
    }
};

bool readLine(std::string& line) {
    line.clear();
    for (;;) {
        const int c = std::fgetc(stdin);
        if (c == EOF) return !line.empty();
        if (c == '\n') return true;
        if (c != '\r' && line.size() < 65536) line += (char)c;
    }
}

int pipeLoop(Receiver& rx) {
    std::string line;
    std::vector<uint8_t> buf;
    while (readLine(line)) {
        const size_t sp = line.find(' ');
        const std::string cmd = line.substr(0, sp), arg = sp == std::string::npos ? std::string() : line.substr(sp + 1);
        if (cmd == "data") {
            const long long n = std::atoll(arg.c_str());
            if (n < 0 || n > (1 << 24)) return 2;
            buf.resize((size_t)n);
            if (n && std::fread(buf.data(), 1, (size_t)n, stdin) != (size_t)n) break;
            for (size_t o = 0; o < (size_t)n / 2; o += kBlockSamples) rx.process(buf.data() + 2 * o, std::min(kBlockSamples, (size_t)n / 2 - o));
        } else if (cmd == "rate") { const long v = std::atol(arg.c_str()); if (v > 0) rx.rate = (uint32_t)v; }
        else if (cmd == "center") rx.centerHz = std::atof(arg.c_str());
        else if (cmd == "fsk") rx.fskMode = std::atoi(arg.c_str());
        else if (cmd == "level") { rx.fixedLevel = (float)std::atof(arg.c_str()); rx.levels(); }
        else if (cmd == "minlevel") { rx.minLevel = (float)std::atof(arg.c_str()); rx.levels(); }
        else if (cmd == "autolevel") rx.autoLevel = std::atoi(arg.c_str()) != 0;
        else if (cmd == "decoders") rx.select(arg);
        else if (cmd == "enable") rx.enable((unsigned)std::atoi(arg.c_str()), true);
        else if (cmd == "disable") rx.enable((unsigned)std::atoi(arg.c_str()), false);
        else if (cmd == "noflex") { rx.flex.clear(); rx.dirty = true; }
        else if (cmd == "flex") {
            const bool ok = rx.addFlex(arg);
            Receiver::emit(std::string("{\"type\":\"flex\",\"ok\":") + (ok ? "1}" : "0}"));
        } else if (cmd == "analyse") rx.analyseUnknown = std::atoi(arg.c_str()) != 0;
        else if (cmd == "reset") rx.reset();
        else if (cmd == "flush") rx.process(nullptr, 0);
        else if (cmd == "code") rx.code(arg);
        else if (cmd == "sync") {
            rx.rebuild();
            std::string o = "{\"type\":\"sync\",\"token\":";
            jsonString(o, arg.c_str());
            o += ",\"decoders\":" + std::to_string(rx.devs.size()) + ",\"custom\":" + std::to_string(rx.customDevs.size()) + "}";
            Receiver::emit(o);
        } else if (cmd == "quit") break;
        else if (!cmd.empty()) Receiver::emit("{\"type\":\"error\",\"text\":\"unknown command\"}");
        std::fflush(stdout);
    }
    std::fflush(stdout);
    return 0;
}

void listDecoders() {
    for (unsigned i = 0; i < onair_rtl433_device_count(); i++) {
        const r_device* d = onair_rtl433_device(i);
        if (!isDecoder(d) || d->disabled > 2) continue;
        std::string o = "{\"protocol\":" + std::to_string(i + 1) + ",\"name\":";
        jsonString(o, d->name ? d->name : "");
        o += std::string(",\"default\":") + (d->disabled == 0 ? "1" : "0") + ",\"modulation\":" + std::to_string(d->modulation) + "}";
        Receiver::emit(o);
    }
}

int usage() {
    std::fputs("usage: onair-rtl433 [-s rate] [-f centre_hz] [-R n]... [-G] [-X flex_spec]... [-Y classic|minmax|auto|level=dB|minlevel=dB|autolevel]\n"
               "                    [-A] [-y code] [file.cu8]\n"
               "       onair-rtl433 --list | --pipe\n"
               "8-bit IQ (cu8) from the file or stdin, one JSON object per decoded message on stdout. See README.md.\n", stderr);
    return 1;
}

} // namespace

int main(int argc, char** argv) {
#ifdef _WIN32
    _setmode(_fileno(stdin), _O_BINARY);
    _setmode(_fileno(stdout), _O_BINARY);
#endif
    Receiver rx;
    std::string file, code;
    bool only = false;
    for (int i = 1; i < argc; i++) {
        const std::string a = argv[i];
        const char* next = i + 1 < argc ? argv[i + 1] : nullptr;
        if (a == "--list") { listDecoders(); return 0; }
        if (a == "--pipe") { rx.pipe = gFull = true; return pipeLoop(rx); }
        if (a == "-A") rx.analyseUnknown = true;
        else if (a == "-G") rx.select("all");
        else if (a.size() == 2 && a[0] == '-' && std::strchr("sfRXYy", a[1])) {
            if (!next) return usage();
            const std::string v = next;
            i++;
            if (a == "-s") { const long r = std::atol(v.c_str()); if (r <= 0) return usage(); rx.rate = (uint32_t)r; }
            else if (a == "-f") rx.centerHz = std::atof(v.c_str());
            else if (a == "-R") { if (!only) { rx.select("none"); only = true; } rx.enable((unsigned)std::atoi(v.c_str()), true); }
            else if (a == "-X") { if (!rx.addFlex(v)) { std::fprintf(stderr, "onair-rtl433: bad flex decoder: %s\n", v.c_str()); return 2; } }
            else if (a == "-y") code = v;
            else if (v == "classic") rx.fskMode = FSK_PULSE_DETECT_OLD;
            else if (v == "minmax") rx.fskMode = 1;
            else if (v == "auto") rx.fskMode = 2;
            else if (v == "autolevel") rx.autoLevel = true;
            else if (v.rfind("level=", 0) == 0) rx.fixedLevel = (float)std::atof(v.c_str() + 6);
            else if (v.rfind("minlevel=", 0) == 0) rx.minLevel = (float)std::atof(v.c_str() + 9);
            else return usage();
        } else if (a[0] == '-' && a != "-") return usage();
        else file = a;
    }
    rx.levels();
    if (!code.empty()) { rx.code(code); return 0; }
    FILE* in = stdin;
    if (!file.empty() && file != "-") {
        in = std::fopen(file.c_str(), "rb");
        if (!in) { std::fprintf(stderr, "onair-rtl433: cannot open %s\n", file.c_str()); return 1; }
    }
    std::vector<uint8_t> buf(2 * kBlockSamples);
    size_t n;
    while ((n = std::fread(buf.data(), 1, buf.size(), in)) > 1) rx.process(buf.data(), n / 2);
    rx.process(nullptr, 0);
    if (in != stdin) std::fclose(in);
    return 0;
}
