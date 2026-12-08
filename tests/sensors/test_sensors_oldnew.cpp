// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Report only: the same bit frames and pulse trains through the previous library and through the new engine, per protocol.
// Output lines start with "CMP". Each protocol runs in its own process, so a crash is reported and the rest goes on.
#include "dect2/sensors/sensors_gen.h"
#include "dect2/sensors/subghz.h"
extern "C" {
#include "data.h"
#include "onair_rtl433.h"
#include "pulse_data.h"
#include "pulse_slicer.h"
}
#include "dev01_frames.h"
#include "dev02_frames.h"
#include "dev03_frames.h"
#include "dev04_frames.h"
#include "dev06_frames.h"
#include "dev08_frames.h"
#include "dev09_frames.h"
#include "dev10_frames.h"
#include "dev11_frames.h"
#include "dev13_frames.h"
#include "dev14_frames.h"
#include "dev15_frames.h"
#include "dev16_frames.h"
#include "dev17_frames.h"
#include "dev18_frames.h"
#include "dev19_frames.h"
#include "dev20_frames.h"
#include "dev21_frames.h"
#include "dev22_frames.h"
#include "dev23_frames.h"
#include "dev24_frames.h"
#include "dev25_frames.h"
#include "dev26_frames.h"
#include "dev27_frames.h"
#include "dev28_frames.h"
#include "dev29_frames.h"
#include "dev30_frames.h"
#include "dev31_frames.h"
#include "dev32_frames.h"
#include "dev33_frames.h"
#include "dev34_frames.h"
#include "../common/test_util.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <map>
#include <memory>
#include <random>
#include <set>
#include <sstream>
#ifndef _WIN32
#include <sys/wait.h>
#include <unistd.h>
#endif
using dect2::subghz::BitRows;
using dect2::subghz::Coding;
using dect2::subghz::DefaultState;
using dect2::subghz::Device;
using dect2::subghz::DeviceSet;
using dect2::subghz::Package;
using dect2::subghz::Record;
using dect2::subghz::RecordSink;

namespace {

struct Train { std::string name; bool fsk; std::vector<int> pulse, gap; };
struct Own { unsigned num; std::vector<std::string> codes; };
using Lines = std::vector<std::string>;

std::vector<Own> ownFrames() {
    std::vector<Own> v;
#define ADD(ns) for (const auto& f : ns::frames()) v.push_back({f.num, {f.code}})
    ADD(dev01); ADD(dev02); ADD(dev03); ADD(dev04); ADD(dev06); ADD(dev08); ADD(dev09); ADD(dev10); ADD(dev11); ADD(dev13);
    ADD(dev14); ADD(dev15); ADD(dev16); ADD(dev17); ADD(dev18); ADD(dev19); ADD(dev21); ADD(dev22); ADD(dev23); ADD(dev24);
    ADD(dev25); ADD(dev26); ADD(dev27); ADD(dev28); ADD(dev29); ADD(dev30); ADD(dev31); ADD(dev32); ADD(dev33); ADD(dev34);
#undef ADD
    for (const auto& f : dev20::frames()) v.push_back({f.num, dev20::packets(f)});
    return v;
}

// widths in microseconds, sample rate 1 MHz
std::vector<Train> trains() {
    std::vector<Train> v;
    std::ifstream in(std::string(DECT2_SOURCE_DIR) + "/tests/sensors/families.txt");
    std::string l, t;
    while (std::getline(in, l)) {
        std::vector<std::string> f;
        std::stringstream ss(l);
        while (std::getline(ss, t, '|')) f.push_back(t);
        if (f.size() < 7) continue;
        Train tr{f[1], f[3] == "fsk", {}, {}};
        std::stringstream ps(f[6]);
        for (size_t i = 0; std::getline(ps, t, ','); i++) (i & 1 ? tr.gap : tr.pulse).push_back(atoi(t.c_str()));
        tr.gap.resize(tr.pulse.size(), 0);
        v.push_back(std::move(tr));
    }
    Train n{"generated-Nexus-TH", false, {}, {}};
    for (const auto& pg : dect2::sensorsNexusPulses(42, 2, true, 21.5, 55)) {
        n.pulse.push_back((int)pg.first);
        n.gap.push_back((int)pg.second);
    }
    v.push_back(std::move(n));
    return v;
}

void oldOut(r_device* d, data_t* data) {
    char* s = data_print_jsons_dup(data);
    if (s) ((Lines*)d->output_ctx)->push_back(s);
    free(s);
    data_free(data);
}

unsigned oldModulation(Coding c) {
    switch (c) {
    case Coding::OokPcm: return OOK_PULSE_PCM;
    case Coding::OokPpm: return OOK_PULSE_PPM;
    case Coding::OokPwm: return OOK_PULSE_PWM;
    case Coding::OokMcZerobit: return OOK_PULSE_MANCHESTER_ZEROBIT;
    case Coding::OokDmc: return OOK_PULSE_DMC;
    case Coding::OokPiwmRaw: return OOK_PULSE_PIWM_RAW;
    case Coding::OokPiwmDc: return OOK_PULSE_PIWM_DC;
    case Coding::OokNrzs: return OOK_PULSE_NRZS;
    case Coding::OokMcOsv1: return OOK_PULSE_PWM_OSV1;
    case Coding::OokRzi: return OOK_PULSE_RZI;
    case Coding::FskPcm: return FSK_PULSE_PCM;
    case Coding::FskPwm: return FSK_PULSE_PWM;
    case Coding::FskMcZerobit: return FSK_PULSE_MANCHESTER_ZEROBIT;
    }
    return 0;
}

int oldSlice(const pulse_data_t* pd, r_device* d, bool fsk) {
    if ((d->modulation >= (unsigned)FSK_DEMOD_MIN_VAL) != fsk) return 0;
    switch (d->modulation) {
    case OOK_PULSE_PCM: case FSK_PULSE_PCM: return pulse_slicer_pcm(pd, d);
    case OOK_PULSE_PPM: return pulse_slicer_ppm(pd, d);
    case OOK_PULSE_PWM: case FSK_PULSE_PWM: return pulse_slicer_pwm(pd, d);
    case OOK_PULSE_MANCHESTER_ZEROBIT: case FSK_PULSE_MANCHESTER_ZEROBIT: return pulse_slicer_manchester_zerobit(pd, d);
    case OOK_PULSE_PIWM_RAW: return pulse_slicer_piwm_raw(pd, d);
    case OOK_PULSE_PIWM_DC: return pulse_slicer_piwm_dc(pd, d);
    case OOK_PULSE_DMC: return pulse_slicer_dmc(pd, d);
    case OOK_PULSE_PWM_OSV1: return pulse_slicer_osv1(pd, d);
    case OOK_PULSE_NRZS: return pulse_slicer_nrzs(pd, d);
    case OOK_PULSE_RZI: return pulse_slicer_rzi(pd, d);
    default: return 0;
    }
}

// the top level of a JSON object as key -> value text
std::map<std::string, std::string> split(const std::string& j) {
    std::map<std::string, std::string> m;
    std::string key, cur;
    int depth = 0;
    bool str = false;
    for (size_t i = 0; i < j.size(); i++) {
        const char c = j[i];
        if (str) {
            cur += c;
            if (c == '\\' && i + 1 < j.size()) cur += j[++i];
            else if (c == '"') str = false;
            continue;
        }
        if (c == ' ' || c == '\n') continue;
        if (c == '{' || c == '[') { if (depth++ == 0) continue; }
        if (c == '}' || c == ']') { if (--depth == 0) break; }
        if (depth == 1 && c == ':' && key.empty()) { key = cur; cur.clear(); continue; }
        if (depth == 1 && c == ',') { m[key] = cur; key.clear(); cur.clear(); continue; }
        if (c == '"') str = true;
        cur += c;
    }
    if (!key.empty()) m[key] = cur;
    return m;
}

bool sameValue(const std::string& a, const std::string& b) {
    if (a == b) return true;
    char *ea = nullptr, *eb = nullptr;
    const double x = std::strtod(a.c_str(), &ea), y = std::strtod(b.c_str(), &eb);
    return !a.empty() && !b.empty() && !*ea && !*eb && std::fabs(x - y) <= 0.0015;
}

// empty when equal, else the differing fields
std::string diff(const Lines& o, const Lines& n) {
    std::string d;
    if (o.size() != n.size()) d += " records(old=" + std::to_string(o.size()) + ",new=" + std::to_string(n.size()) + ")";
    for (size_t i = 0; i < o.size() && i < n.size() && d.size() < 300; i++) {
        auto a = split(o[i]), b = split(n[i]);
        std::set<std::string> keys;
        for (const auto& kv : a) keys.insert(kv.first);
        for (const auto& kv : b) keys.insert(kv.first);
        for (const auto& k : keys) {
            const std::string x = a.count(k) ? a[k] : "-", y = b.count(k) ? b[k] : "-";
            if (!sameValue(x, y)) d += " " + k + "(old=" + x.substr(0, 40) + ",new=" + y.substr(0, 40) + ")";
        }
    }
    return d;
}

struct Pair {
    unsigned num;
    const r_device* src;
    r_device old{};
    Lines o, n;
    DeviceSet set;

    Pair(unsigned num_, const r_device* src_) : num(num_), src(src_) {
        if (src) old = *src;
        old.protocol_num = num;
        old.verbose = 0;
        old.verbose_bits = 0;
        old.log_fn = nullptr;
        old.output_fn = oldOut;
        old.output_ctx = &o;
        set.select({num});
    }
    // the previous receiver does not run decoders that take a parameter
    bool oldRuns() const { return src && src->decode_fn && !src->create_fn; }
    void clear() { o.clear(); n.clear(); }
    RecordSink sink() { return [this](const Record& r) { n.push_back(r.json()); }; }
    // the new side first, so its result is out even when the previous library crashes
    void codes(const std::vector<std::string>& cs, bool announce) {
        clear();
        for (const auto& c : cs) {
            BitRows rows;
            BitRows::parse(c, rows);
            set.decodeRows(rows, sink());
        }
        if (announce) {
            printf("CMP NEW %u %zu\n", num, n.size());
            fflush(stdout);
        }
        if (oldRuns())
            for (const auto& c : cs) pulse_slicer_string(c.c_str(), &old);
    }
    void train(const Train& t) {
        clear();
        Package p;
        p.fsk = t.fsk;
        p.pulse = t.pulse;
        p.gap = t.gap;
        p.rate = 1000000;
        set.decode(p, sink());
        if (!oldRuns()) return;
        auto pd = std::make_unique<pulse_data_t>();
        *pd = pulse_data_t{};
        pd->sample_rate = 1000000;
        pd->num_pulses = (unsigned)std::min<size_t>(t.pulse.size(), PD_MAX_PULSES);
        for (unsigned i = 0; i < pd->num_pulses; i++) {
            pd->pulse[i] = t.pulse[i];
            pd->gap[i] = t.gap[i];
        }
        oldSlice(pd.get(), &old, t.fsk);
    }
};

struct Tally {
    unsigned agree = 0, differ = 0, onlyOld = 0, onlyNew = 0;
    std::string example;
    void add(const Lines& o, const Lines& n, const std::string& input) {
        if (o.empty() && n.empty()) return;
        const std::string d = o.empty() || n.empty() ? "" : diff(o, n);
        std::string kind;
        if (o.empty()) { onlyNew++; kind = "only-new " + n[0].substr(0, 160); }
        else if (n.empty()) { onlyOld++; kind = "only-old " + o[0].substr(0, 160); }
        else if (!d.empty()) { differ++; kind = "differ" + d; }
        else agree++;
        if (example.empty() && !kind.empty()) example = kind + "  input " + input.substr(0, 100);
    }
};

void report(const char* what, unsigned num, const Tally& t) {
    printf("CMP %s %u agree=%u differ=%u onlyOld=%u onlyNew=%u", what, num, t.agree, t.differ, t.onlyOld, t.onlyNew);
    if (!t.example.empty()) printf(" | %s", t.example.c_str());
    printf("\n");
    fflush(stdout);
}

void runProtocol(unsigned num, const r_device* src, const std::vector<Own>& own, const std::vector<Train>& tr) {
    Pair p(num, src);
    Tally sig, cross, rnd;
    for (const auto& f : own) {
        if (f.num != num) continue;
        p.codes(f.codes, true);
        if (p.oldRuns()) sig.add(p.o, p.n, f.codes[0]);
        else printf("CMP OLDOFF %u new records=%zu\n", num, p.n.size());
    }
    if (!p.oldRuns()) return;
    for (const auto& t : tr) {
        p.train(t);
        sig.add(p.o, p.n, t.name);
    }
    report("SIG", num, sig);
    // other devices' frames, then random repeated rows: mostly rejected by both, a record on one side only is a difference
    for (const auto& f : own) {
        if (f.num == num) continue;
        p.codes(f.codes, false);
        cross.add(p.o, p.n, f.codes[0]);
    }
    report("CROSS", num, cross);
    std::mt19937 rng(num);
    static const unsigned lengths[] = {24, 25, 28, 32, 33, 36, 37, 40, 41, 42, 48, 56, 64, 65, 72, 80, 88, 96, 120, 160};
    for (int i = 0; i < 4000; i++) {
        const unsigned bits = lengths[i % 20];
        std::string row = "{" + std::to_string(bits) + "}";
        for (unsigned k = 0; k < (bits + 3) / 4; k++) row += "0123456789abcdef"[rng() & 15];
        std::string code;
        for (int k = 0; k < 6; k++) code += row;
        p.codes({code}, false);
        rnd.add(p.o, p.n, row);
    }
    report("RANDOM", num, rnd);
}

// coding, timings, priority, default state and field names of the two tables
void tables(unsigned count) {
    for (unsigned i = 0; i < count; i++) {
        const Device& n = dect2::subghz::protocol(i);
        const r_device* o = onair_rtl433_device(i);
        if (!o) { printf("CMP TABLE %u missing in old\n", n.num); continue; }
        std::string d;
        auto num = [&](const char* k, double a, double b) {
            if (std::fabs(a - b) > 0.01) d += std::string(" ") + k + "(old=" + std::to_string((long)a) + ",new=" + std::to_string((long)b) + ")";
        };
        num("coding", o->modulation, oldModulation(n.coding));
        num("short", o->short_width, n.timing.shortUs);
        num("long", o->long_width, n.timing.longUs);
        num("reset", o->reset_limit, n.timing.resetUs);
        num("gap", o->gap_limit, n.timing.gapUs);
        num("sync", o->sync_width, n.timing.syncUs);
        num("tolerance", o->tolerance, n.timing.toleranceUs);
        num("priority", o->priority, n.priority);
        num("state", o->disabled, (int)n.state);
        std::set<std::string> a, b;
        for (char const* const* f = o->fields; f && *f; f++) a.insert(*f);
        std::stringstream ss(n.fields);
        for (std::string t; std::getline(ss, t, ',');) b.insert(t);
        for (const auto& k : a) if (!b.count(k)) d += " -field:" + k;
        for (const auto& k : b) if (!a.count(k)) d += " +field:" + k;
        if (o->name && n.name != o->name) d += " name";
        if (!n.decode) d += " NO-NEW-DECODER";
        if (!d.empty()) printf("CMP TABLE %u%s\n", n.num, d.c_str());
    }
}

}  // namespace

int main() {
    const auto own = ownFrames();
    const auto tr = trains();
    const unsigned newCount = (unsigned)dect2::subghz::protocolCount(), oldCount = onair_rtl433_device_count();
    printf("CMP COUNT protocols old=%u new=%u frames=%zu trains=%zu\n", oldCount, newCount, own.size(), tr.size());
    CHECK(!own.empty() && tr.size() > 20, "inputs missing");
    for (unsigned i = 0; i < newCount; i++) {
        const Device& d = dect2::subghz::protocol(i);
        printf("CMP NAME %u state=%d decoder=%d %s\n", i + 1, (int)d.state, d.decode ? 1 : 0, d.name.c_str());
    }
    tables(newCount);
    for (unsigned num = 1; num <= newCount; num++) {
        const r_device* src = onair_rtl433_device(num - 1);
        if (dect2::subghz::protocol(num - 1).state == DefaultState::Hidden) continue;
        fflush(stdout);
#ifndef _WIN32
        const pid_t pid = fork();
        if (pid == 0) {
            alarm(120);
            runProtocol(num, src, own, tr);
            fflush(stdout);
            _exit(0);
        }
        int status = 0;
        waitpid(pid, &status, 0);
        if (!WIFEXITED(status) || WEXITSTATUS(status)) printf("CMP CRASH %u signal=%d\n", num, WIFSIGNALED(status) ? WTERMSIG(status) : 0);
#else
        runProtocol(num, src, own, tr);
#endif
    }
    return testSummary("sensors_oldnew");
}
