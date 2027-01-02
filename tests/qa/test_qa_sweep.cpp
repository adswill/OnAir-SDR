// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// All-modes QA sweep (3.9, docs/QA-SWEEP-3.9.md): every mode that has a built-in test signal goes generator -> file -> Engine -> decoder under
// five conditions, and the mode's own checked output is counted:
//   clean   the generator's signal as it comes (generator SNR 60 dB, 16-bit file)
//   pos     carrier +2 kHz and the sample clock +50 ppm (a cheap radio's crystal)
//   neg     carrier -2 kHz and the sample clock -50 ppm
//   snr     the clean signal with white noise at --snr dB (default 12) inside the signal's own 99 % band, measured over its active part
//   noise   the same noise with no signal: nothing may decode (false-decode check)
//   rate    the clean signal at a non-default sample rate (1.37 x) and a custom bandwidth (1.3 x the mode's), as a user who sets both by hand
//   tx      the mode's own transmitter (TX registry: generator, output stage, limiter) instead of the test signal, at its rate
// "Decoded" is the receiver's count of blocks that passed the protocol's own check (CRC, FEC, parity: Engine telemetry blocksOk; DVB-T and
// ISDB-T: RS-clean + corrected packets; FM: RDS groups), so a decoded block carries the bits the generator sent. A mode that counts no blocks
// (text and slot decoders: RTTY, FT8, NAVTEX ...) is measured by what it saves (Engine::saveResults) beyond what it saves for silence (a
// sixth file, the baseline). A mode that only measures or locks (spectrum tools, audio) passes on its lock flag (dataValid). After the clean
// run the same engine is retuned away and back, stopped, started again on the file and stopped again, each step under a watchdog.
// Lengths: 3 s, 8 s (also when the clean run had fewer than 8 blocks), 32 s, then 32 s played at the radio's speed (decoders on their own threads skip slots when a file runs faster than real
// time); ONAIR_TEST_LONG=1 or --long: 8, 32, 120 s, then 32 s at real time.
// CPU: CPU seconds (all threads) the receiver used per second of signal in the clean run, steady state, as bench_modes measures it.
//
// Every mode runs in child processes (a crash or hang marks only that row). The ctest entries qa_sweep_1..N each take one shard of the modes.
// Known failures with a reason live in qa_known.inc; anything else that fails, fails the test. POSIX only (fork, getrusage).
//
//   test_qa_sweep --cpu      CPU only (4.1, docs/CPU-4.1.md): each mode's test signal at its default rate, then noise alone, through the Engine;
//                            CPU s per s of signal for the whole process and for its busiest thread (steady state: after the first quarter)
//                            with --noisy the signal has noise as on the air: 12 dB in its band, 30 dB where the mode needs more
//   test_qa_sweep --wake     5.9: does the receiver find a signal that comes after noise, with strong impulses on both, and again after a gap (see
//                            wakeSweep below); --seconds, --snr and --max-samples as for --cpu; QA_IMP_US, QA_IMP_MS, QA_IMP_DB: the impulses
//   test_qa_sweep --hostile  every mode on broken input (zeros, clipped, NaN ...): no crash, no hang (qa_hostile.inc)
//   test_qa_sweep --switch   one Engine, every mode in turn (start, 0.4 s, stop): no stale state, no hang, no thread or memory growth
//   test_qa_sweep [--long] [--shard k/N] [--mode id[,id..]] [--seconds S] [--snr dB] [--out prefix] [--list] [--strict]
//                            QA_JOBS=n (ctest: 4, sanitizers 2): that many modes side by side with at most n children; a mode that runs
//                            at the radio's speed is alone. Without it one mode at a time
#include "dect2/dsp/simd.h"
#include "dect2/dsp/fftutil.h"
#include "dect2/dsp/gen_util.h"
#include "dect2/engine/engine.h"
#include "dect2/engine/mode_registry.h"
#include "dect2/engine/mode_synth.h"
#include "dect2/engine/mode_tuning.h"
#include "dect2/hfdig/hfdig_ftx.h"
#include "dect2/hfdig/hfdig_rx.h"
#include "dect2/nbiot/nbiot_rx.h"
#include "dect2/source/source.h"
#include "dect2/tx/tx.h"
#include "../common/cpu_time.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <condition_variable>
#include <cstring>
#include <deque>
#include <filesystem>
#include <functional>
#include <map>
#include <mutex>
#include <set>
#include <shared_mutex>
#include <string>
#include <thread>
#include <vector>
#include <fcntl.h>
#include <signal.h>
#include <sys/resource.h>
#include <sys/wait.h>
#include <unistd.h>
#ifdef __GLIBC__
#include <malloc.h>
#endif
#ifdef __APPLE__
#include <mach/mach.h>
#include <mach/thread_info.h>
#endif
#include <dirent.h>
using namespace dect2;
using Clock = std::chrono::steady_clock;

namespace {

// "rate" is generated at its own sample rate: a second --gen run; "rpos" (+2 kHz, +50 ppm) and "rnoise" (noise only) are that run's other files
const char* const kConds[] = {"clean", "pos", "neg", "snr", "noise", "rate", "rpos", "rnoise"};
constexpr int kNC = 8, kCRate = 5;
inline bool isNoiseCond(int c) { return c == 4 || c == 7; }
static const double kRateMul = getenv("QA_RATEMUL") ? atof(getenv("QA_RATEMUL")) : 1.37, kBwMul = getenv("QA_BWMUL") ? atof(getenv("QA_BWMUL")) : 1.3;   // QA_RATEMUL / QA_BWMUL: for finding which of the two a mode fails on;   // "rate": the clean signal at a sample rate 1.37 x the default (a non-integer ratio) with a 1.3 x wider custom bandwidth

// ------------------------------------------------------------------ known failures: "id/cond" -> reason (the table in the doc says the same)
struct Known { const char* key; const char* why; };
const Known kKnown[] = {
#include "qa_known.inc"
    {nullptr, nullptr}
};
// The first signal of a wideband mode: at most this many samples (16 M: 8 s at 2 Msps). A mode at tens or hundreds of Msps used to get the
// whole per-file limit on every condition (70 M samples, 280 MB written and read 8 times: 60-230 s a mode, 27 % of the long run); the
// ladder below still goes to the full length when the short signal holds too few blocks, and attempt 1 when a condition fails.
constexpr double kFirstSamples = 16e6;
// The modes played at the radio's speed only. FT8 follows its slots by the computer's clock there, as with a radio. Sixteen more were here
// until 6.0: their decoders skipped what came faster than they search; now a file played as fast as it goes waits for them (bench_run.h)
const std::set<std::string> kRealTime = {"ft8"};

const char* knownWhy(const std::string& id, const char* cond) {
    const std::string k1 = id + "/" + cond, k2 = id + "/*";
    for (const Known* k = kKnown; k->key; k++) if (k1 == k->key || k2 == k->key) return k->why;
    return nullptr;
}

// ------------------------------------------------------------------ modes whose lock alone is not a pass (4.5): they decode frames / text / lines with a check
// of their own, so the synthetic signal must give a counted decode (blocksOk, characters, saved bytes). Modes that only detect a carrier or measure
// something (QO-100, SuperSID, Pulsar, TDRS, the identification-only CIS-36 / OFDM HDR / CIS-128 / CIS-3000, whose result is the 'identified' line that
// tests/cishf checks ...) are not listed: for them the lock is the result.
bool needsDecode(const std::string& id, int stdMode) {
    static const char* const ids[] = {"wefax", "geoscan", "lucky7", "spino", "erminaz", "stanag4285", "datawell", "time", "mscatter", "hfbeacon", "pskd", nullptr};
    for (const char* const* p = ids; *p; p++) if (id == *p) return true;
    static const int stds[] = {732, 748, 743, 642, 605, 606, 607, 608, 842, 845, 848, 851, 854, 857, 349, 662, 663, 900, 901, 702, 872, 882,
                               622, 623, 624, 802, 803, 804, 0};
    for (const int* p = stds; *p; p++) if (stdMode == *p) return true;
    return false;
}

// ------------------------------------------------------------------ the mode list (as bench_modes)
struct Entry {
    std::string id, name;
    int stdMode = 0, synthMode = 0, kind = 0;   // kind: 0 table, 1 t2, 2 dvbt, 3 atsc, 4 dab, 5 atsc3, 6 isdbt, 7 fm
    const SubMode* sub = nullptr;
    const ModeTuning* mt = nullptr;
    double defMhz = 100, bwMhz = 1, rate = 2e6, offsetHz = 0;
};

std::vector<Entry> allEntries() {
    std::vector<Entry> v;
    auto core = [&](const char* id, const char* name, int std_, int kind, double bw, double rate, double mhz) {
        Entry e; e.id = id; e.name = name; e.stdMode = std_; e.synthMode = std_ >= 4 ? std_ : 0; e.kind = kind; e.bwMhz = bw; e.rate = rate; e.defMhz = mhz;
        v.push_back(e);
    };
    core("t2", "DVB-T2", 1, 1, 8, 0, 522);
    core("dvbt", "DVB-T", 2, 2, 8, 0, 522);
    core("atsc", "ATSC 1.0", 3, 3, 6, 8e6, 600);
    core("dab", "DAB", 4, 4, 8, 10e6, 225);
    core("atsc3", "ATSC 3.0", 5, 5, 8, 10e6, 600);
    core("isdbt", "ISDB-T", 6, 6, 6, 8e6, 600);
    core("fm", "FM", 7, 7, 0.25, 4e6, 93.9);
    std::set<std::string> seen;
    for (const ModeTuning& m : modeTunings()) {
        if (m.stdMode < 8 || seen.count(m.id)) continue;
        seen.insert(m.id);
        Entry e; e.id = m.id; e.name = m.name; e.stdMode = m.stdMode; e.synthMode = m.stdMode; e.mt = &m;
        e.defMhz = m.defMhz; e.bwMhz = m.bandwidthMhz; e.rate = m.sampleRate; e.offsetHz = m.tuneOffsetHz;
        v.push_back(e);
    }
    int n = 0;
    const SubMode* sm = subModes(n);
    for (int i = 0; i < n; i++) {
        const ModeTuning* m = modeTuning(sm[i].stdMode);
        if (!m || seen.count(sm[i].id)) continue;
        seen.insert(sm[i].id);
        Entry e; e.id = sm[i].id; e.name = sm[i].name; e.stdMode = sm[i].stdMode; e.synthMode = sm[i].stdMode; e.sub = &sm[i]; e.mt = m;
        e.defMhz = sm[i].defMhz; e.bwMhz = m->bandwidthMhz; e.rate = m->sampleRate; e.offsetHz = m->tuneOffsetHz;
        v.push_back(e);
    }
    return v;
}

void tuneFor(const Entry& e, double rate, TuneSettings& t) {
    t.bandwidthMhz = e.bwMhz;
    t.sampleRate = rate;
    t.centerHz = e.defMhz * 1e6;
    t.synth.mode = e.synthMode;
    t.synth.snrDb = 60;
    if (e.kind == 2) t.synth.dvbt = true;
    if (e.kind == 3) t.synth.atsc = true;
    if (e.kind == 6) { t.isdbtBwMhz = 6; t.synth.isdbtBwMhz = 6; }
    if (e.sub) applySubModeSynth(t.synth, *e.sub);
    if (t.synth.mode == 903) t.synth.modeOpt[0] = 1;   // CMMB: the receiver is told the modulation and starts with QPSK, the generator with BPSK
}

void muteAndConfigure(Engine& e, const Entry& en) {
    e.setComputeMode(0);
    e.fm().setSilent(true); e.vor().setSilent(true); e.m17().setSilent(true); e.cw().setSilent(true);
    e.psk().setListen(false); e.js8().setListen(false); e.ale().setListen(false); e.hfdig().setListen(false);
    e.specx().setSilent(true); e.uplink().setSilent(true); e.specan().setSilent(true); e.astro().setSilent(true); e.iono().setSilent(true);
    e.qo100().setSilent(true); e.general().setSilent(true); e.hfbeacon().setSilent(true); e.same().setSilent(true);
    e.dstar().setSilent(true); e.nxdn().setSilent(true); e.dpmr().setSilent(true); e.p25().setSilent(true); e.mac().setSilent(true);
    e.setWideMuted(true);
    e.setSpectrumEnabled(false);
    e.setStandard(en.stdMode);
    if (en.sub) applySubMode(e, en.sub);
    if (en.stdMode == 22) e.mesh().setTunedHz(en.defMhz * 1e6);
    if (en.stdMode == 204) { PskdSettings ps = e.pskd().settings(); ps.sync = "1ACFFC1D"; e.pskd().setSettings(ps); }   // the PSK demodulator counts sync words: the one its test signal's frames carry, as a user enters it
}

double cpuSeconds() {
    rusage u;
    getrusage(RUSAGE_SELF, &u);
    return u.ru_utime.tv_sec + u.ru_stime.tv_sec + (u.ru_utime.tv_usec + u.ru_stime.tv_usec) * 1e-6;
}

// CPU seconds of every live thread of this process, by thread id (with its name): the busiest thread of a run
struct ThreadCpu { std::string name; double secs = 0; };
std::map<uint64_t, ThreadCpu> threadCpus() {
    std::map<uint64_t, ThreadCpu> m;
#ifdef __APPLE__
    thread_act_array_t th; mach_msg_type_number_t nth = 0;
    if (task_threads(mach_task_self(), &th, &nth) != KERN_SUCCESS) return m;
    for (mach_msg_type_number_t i = 0; i < nth; i++) {
        thread_identifier_info_data_t id; mach_msg_type_number_t c1 = THREAD_IDENTIFIER_INFO_COUNT;
        thread_extended_info_data_t ex; mach_msg_type_number_t c2 = THREAD_EXTENDED_INFO_COUNT;
        if (thread_info(th[i], THREAD_IDENTIFIER_INFO, (thread_info_t)&id, &c1) == KERN_SUCCESS &&
            thread_info(th[i], THREAD_EXTENDED_INFO, (thread_info_t)&ex, &c2) == KERN_SUCCESS) {
            ThreadCpu& t = m[id.thread_id];
            t.name = ex.pth_name[0] ? ex.pth_name : "main";
            t.secs = (double)(ex.pth_user_time + ex.pth_system_time) * 1e-9;
        }
        mach_port_deallocate(mach_task_self(), th[i]);
    }
    vm_deallocate(mach_task_self(), (vm_address_t)th, nth * sizeof(thread_t));
#else
    if (DIR* d = opendir("/proc/self/task")) {
        while (dirent* de = readdir(d)) {
            if (de->d_name[0] < '0' || de->d_name[0] > '9') continue;
            const std::string base = std::string("/proc/self/task/") + de->d_name;
            unsigned long long ns = 0;
            if (FILE* f = fopen((base + "/schedstat").c_str(), "r")) { if (fscanf(f, "%llu", &ns) != 1) ns = 0; fclose(f); }   // time on the CPU, ns
            char nm[64] = "";
            if (FILE* f = fopen((base + "/comm").c_str(), "r")) { if (fgets(nm, sizeof nm, f)) nm[strcspn(nm, "\n")] = 0; fclose(f); }
            ThreadCpu& t = m[strtoull(de->d_name, nullptr, 10)];
            t.name = nm; t.secs = (double)ns * 1e-9;
        }
        closedir(d);
    }
#endif
    return m;
}

// the receiver's count of checked blocks (see the top of the file)
uint64_t goodOf(const RxTelemetry& r) {
    switch (r.standard) {
    case 1: return r.dvbt.rsClean + r.dvbt.rsCorrected;
    case 5: { uint64_t s = 0; for (auto& l : r.isdbt.layer) s += l.rsClean + l.rsCorrected; return s; }
    case 6: return r.fm.rdsGroups;
    case 26: {   // HF digital: each decoder keeps its own count (keyboard modes and RTTY: characters, Hellschreiber: columns; FT8 & co: decodes; SSTV: picture rows; FreeDV: speech frames with sync)
        const auto& h = r.hfdig;
        return std::max<uint64_t>({r.blocksOk, h.kbd.chars, h.rtty.chars, (uint64_t)h.ftx.decodes.size(), (uint64_t)std::max(0, h.sstv.lines), h.freedv.speechFrames, (uint64_t)std::max(0, h.kbd.hellCols)});
    }
    case 16: return std::max<uint64_t>(r.blocksOk, r.marine.fax.lines >= 10 ? (uint64_t)r.marine.fax.lines : 0);   // weather fax: the pictures end at the stop tone, which a short test signal never reaches: the picture lines are its decode
    default: return r.blocksOk;
    }
}
bool lockOf(const RxTelemetry& r) {
    switch (r.standard) {
    case 1: return r.dvbt.tpsOk;
    case 5: return r.isdbt.tmccOk;
    case 6: return r.fm.carrier || r.fm.rdsSync;
    default: return r.dataValid;
    }
}

// ------------------------------------------------------------------ stage 1: the generator once, five files from it
// n outputs of the 4-point Lagrange interpolator from consecutive inputs: output k is at input x[k] plus f0 + k d, with 0 <= f0 + k d < 1
DECT2_SIMD_BODY void lagrangeRunBody(const float* x, int n, double f0, double d, float* out) {
    for (int k = 0; k < n; k++) {
        const float f = (float)(f0 + (double)k * d);
        const float w0 = -f * (f - 1) * (f - 2) / 6, w1 = (f + 1) * (f - 1) * (f - 2) / 2, w2 = -(f + 1) * f * (f - 2) / 2, w3 = (f + 1) * f * (f - 1) / 6;
        out[2 * k] = x[2 * k - 2] * w0 + x[2 * k] * w1 + x[2 * k + 2] * w2 + x[2 * k + 4] * w3;
        out[2 * k + 1] = x[2 * k - 1] * w0 + x[2 * k + 1] * w1 + x[2 * k + 3] * w2 + x[2 * k + 5] * w3;
    }
}
DECT2_AVX2_DISPATCH(void, lagrangeRun, (const float* x, int n, double f0, double d, float* out), (x, n, f0, d, out))

// The clock error of the pos / neg files, a few parts in 10^5: output n is input position n * step. With a step this close to 1 the outputs take
// the inputs one after the other for thousands of samples, until the fraction wraps, and such a run vectorises.
struct Resampler {
    double step = 1, pos = 1;
    std::vector<cf32> in;
    void push(const cf32* x, size_t n, std::vector<cf32>& out) {
        in.insert(in.end(), x, x + n);
        while (pos + 2 < (double)in.size()) {
            const size_t i0 = (size_t)pos;
            const double f = pos - (double)i0, d = step - 1;
            size_t run = std::min<size_t>(4096, in.size() - 2 - i0);   // the last one reads in[i0 + run + 1]
            if (d > 0) run = std::min(run, (size_t)std::max(1.0, std::ceil((1 - f) / d) - 1));
            else if (d < 0) run = std::min(run, (size_t)std::max(1.0, std::ceil(f / -d)));
            const size_t o = out.size();
            out.resize(o + run);
            lagrangeRun(reinterpret_cast<const float*>(&in[i0]), (int)run, f, d, reinterpret_cast<float*>(&out[o]));
            pos += step * (double)run;
        }
        const size_t drop = (size_t)pos > 2 ? (size_t)pos - 2 : 0;
        if (drop > 0) { in.erase(in.begin(), in.begin() + (long)drop); pos -= (double)drop; }
    }
};

// n floats times g to int16, halves away from zero as lround does (what the truncation leaves of a float in this range is exact); returns
// whether one was clipped
DECT2_SIMD_BODY int toInt16Body(const float* s, size_t n, float g, int16_t* o) {
    int over = 0;
    for (size_t i = 0; i < n; i++) {
        const float x = s[i] * g * 32767.f;
        over |= std::fabs(x) > 32767.f;
        const float c = x > 32767.f ? 32767.f : x < -32767.f ? -32767.f : x;
        const int t = (int)c;
        const float r = c - (float)t;
        o[i] = (int16_t)(t + (r >= 0.5f) - (r <= -0.5f));
    }
    return over;
}
DECT2_AVX2_DISPATCH(int, toInt16, (const float* s, size_t n, float g, int16_t* o), (s, n, g, o))

struct Writer {
    FILE* f = nullptr;
    std::vector<int16_t> buf;
    float gain = 1;
    uint64_t n = 0, clipped = 0;
    void put(const std::vector<cf32>& v) {
        if (!f) return;   // a condition that is not written (--cpu: clean and noise only)
        buf.resize(v.size() * 2);
        if (toInt16(reinterpret_cast<const float*>(v.data()), 2 * v.size(), gain, buf.data()))
            for (size_t i = 0; i < v.size(); i++) clipped += std::fabs(v[i].real() * gain * 32767.f) > 32767.f || std::fabs(v[i].imag() * gain * 32767.f) > 32767.f;
        fwrite(buf.data(), 2, buf.size(), f);
        n += v.size();
    }
};

// n samples of int16 silence: a file of zero bytes the size of the signal's, made by truncate (the file system reads back zeros) instead
// of quantising and writing zeros sample by sample. The same bytes as Writer gives zeros (0 * gain rounds to 0).
bool writeSilence(const std::string& path, uint64_t n) {
    FILE* f = fopen(path.c_str(), "wb");
    if (!f) return false;
    const bool ok = ftruncate(fileno(f), (off_t)(n * 4)) == 0;
    fclose(f);
    return ok;
}

// Turns a stream by a constant step per sample: a table of 256 steps times the exact phase of the block, two sines a block instead of two a
// sample (a fifth of the generator's time for the wide modes)
class Turn {
public:
    explicit Turn(double step) : step_(step) { for (int k = 0; k < B; k++) { c_[k] = std::cos(step * k); s_[k] = std::sin(step * k); } }
    void run(cf32* x, size_t n) {
        if (step_ == 0) return;
        float* f = reinterpret_cast<float*>(x);
        for (size_t i = 0; i < n; i += B) {
            const size_t m = std::min<size_t>(B, n - i);
            const double c0 = std::cos(ph_), s0 = std::sin(ph_);
            for (size_t k = 0; k < m; k++) {
                const float c = (float)(c0 * c_[k] - s0 * s_[k]), s = (float)(c0 * s_[k] + s0 * c_[k]);
                float* v = f + 2 * (i + k);
                const float re = v[0] * c - v[1] * s, im = v[0] * s + v[1] * c;
                v[0] = re; v[1] = im;
            }
            ph_ = std::remainder(ph_ + step_ * (double)m, 2 * M_PI);
        }
    }
private:
    static constexpr int B = 256;
    double step_, ph_ = 0, c_[B], s_[B];
};

// the transmitter of the mode, if it has one (the TX registry's ids are the mode ids, DVB-T2 is "dvbt2")
const TxModeSpec* txFor(const Entry& en) {
    if (en.id == "t2") return txModeById("dvbt2");
    return txModeById(en.id);
}

// the transmitter's own samples (generator, output stage, limiter, as a TX session makes them) into tx.ci16, at the rate it asks for, with
// the channel moved to the centre as a recording has it. Returns the rate, 0 when there is no transmitter
double writeTx(const Entry& en, double secs, const std::string& dir) {
    const TxModeSpec* m = txFor(en);
    if (!m) return 0;
    TxRequest r;
    printf("TXT0 %.3f\n", std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count());   // the wall clock the slot modes (JS8) start from
    r.modeId = m->id; r.callsign = "N0ABC"; r.grid = "KO24"; r.text = "CQ TEST"; r.name = "TEST";
    const double rate = txRequestRate(*m, r, {});
    std::string err;
    auto g = rate > 0 ? makeTxGenerator(*m, r, rate, err) : nullptr;
    if (!g) { fprintf(stderr, "tx %s: %s\n", m->id, err.c_str()); return 0; }
    Writer w;   // the transmitter's signal; its silence of the same length and rate (the baseline of its saved results) is written at the end
    w.f = fopen((dir + "/tx.ci16").c_str(), "wb");
    if (!w.f) return 0;
    w.gain = 0.5f;
    Turn tune(2 * M_PI * txModeTuneOffsetHz(*m) / rate);   // as a TX session tunes the radio (the modes with their own frequency plan: none)
    const size_t n = (size_t)(secs * rate);
    std::vector<cf32> x;
    for (size_t made = 0; made < n;) {
        const size_t k = std::min<size_t>(1 << 15, n - made);
        x.assign(k, cf32(0, 0));
        if (!g->finished()) { g->generate(x.data(), k); txOutputStage(r, x.data(), k, made, rate); txSoftLimit(x.data(), k); }
        tune.run(x.data(), k);
        w.put(x);
        made += k;
    }
    fclose(w.f);
    if (!writeSilence(dir + "/txzero.ci16", w.n)) return 0;
    return rate;
}

// --wake: strong complex noise of QA_IMP_US microseconds (20) every QA_IMP_MS milliseconds (10), the first at 3 ms, each moved by a fixed
// pseudo-random step of up to 5 % of the period; QA_IMP_DB (40) over the signal's mean power
double envNum(const char* k, double def) { const char* v = getenv(k); return v && *v ? atof(v) : def; }
class Impulses {
public:
    Impulses(double rate, double psig) : per_(std::max(1.0, envNum("QA_IMP_MS", 10) * 1e-3 * rate)), first_(3e-3 * rate), len_(std::max<uint64_t>(1, (uint64_t)std::llround(envNum("QA_IMP_US", 20) * 1e-6 * rate))),
        sigma_((float)std::sqrt(psig * std::pow(10.0, envNum("QA_IMP_DB", 40) / 10) / 2)), at_(start(0)) {}
    float sigma() const { return sigma_; }
    void add(cf32* x, size_t n) {   // the next n samples of the stream
        const uint64_t end = pos_ + n;
        for (;;) {
            const uint64_t a = std::max(at_, pos_), b = std::min(at_ + len_, end);
            if (a < b) nz_.add(x + (a - pos_), (size_t)(b - a), sigma_);
            if (at_ + len_ > end) break;   // the rest of it is in the next block
            at_ = std::max(start(++k_), at_ + len_);
        }
        pos_ = end;
    }
private:
    uint64_t start(uint64_t k) const { return (uint64_t)(first_ + per_ * ((double)k + 0.05 * ((double)((k * 2654435761u) % 1000u) / 1000.0))); }
    double per_, first_;
    uint64_t len_;
    float sigma_;
    uint64_t pos_ = 0, k_ = 0, at_;
    genutil::NoiseSource nz_{23};
};

int genChild(const Entry& en, double rate, double secs, double snrDb, const std::string& dir) {
    setenv("DECT2_NOPACE", "1", 1);
    TuneSettings t;
    tuneFor(en, rate, t);
    t.centerHz = (en.defMhz * 1e6) + en.offsetHz;
    const char* const wake = getenv("QA_WAKEGEN");   // --wake: "noise,signal,gap" in seconds; secs is then gap + 2 x signal
    if (en.kind == 0 && !makeModeSynth(en.synthMode, t.synth, rate)) {   // no test signal: the transmitter alone, if there is one
        if (wake) { printf("NOGEN\n"); return 0; }
        const double txRate = writeTx(en, secs, dir);
        {   // no test signal: the receiver still gets noise alone (fresh start, no crash, no false decode, no hang)
            const double nr = en.rate > 0 ? en.rate : 2e6;
            Writer wn; wn.f = fopen((dir + "/noise.ci16").c_str(), "wb");
            if (wn.f) {
                genutil::NoiseSource nz(5);
                std::vector<cf32> z;
                const size_t n = (size_t)(secs * nr);
                for (size_t made = 0; made < n;) {
                    const size_t k = std::min<size_t>(1 << 16, n - made);
                    z.assign(k, cf32(0, 0)); nz.add(z.data(), k, 0.1f); wn.put(z);
                    made += k;
                }
                fclose(wn.f);
            }
            printf("NOISERATE %.4f\n", nr);
        }
        printf("NOGEN TXRATE %.4f\n", txRate);
        return 0;
    }
    DeviceInfo dev; dev.kind = DeviceInfo::Synthetic; dev.name = "synthetic";
    auto src = makeSource(dev);
    IqRing ring(1u << 22);
    printf("T0 %.3f\n", std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count());   // the recording's start on the wall clock
    std::string err;
    if (!src || !src->start(t, ring, err)) { fprintf(stderr, "synthetic source: %s\n", err.c_str()); return 3; }
    const double r = src->sampleRate();
    const uint64_t total = (uint64_t)(r * secs);
    const double dph = en.offsetHz != 0 && en.kind == 0 ? (getenv("QA_MIX") ? atof(getenv("QA_MIX")) : 1.0) * 2 * M_PI * en.offsetHz / r : 0;   // as the engine mixes out the tune offset of a live radio (the test signal sits at -offset)
    Turn tune(dph);
    std::vector<cf32> all;   // the first stretch, kept to measure the signal before anything is written
    const uint64_t warmN = std::min<uint64_t>(total, std::max<uint64_t>((uint64_t)(r * 1.0), 1u << 18));
    std::vector<cf32> buf(1 << 16);
    auto lastProgress = Clock::now();
    uint64_t done = 0;
    auto readSome = [&](size_t want, std::vector<cf32>& out) -> bool {
        out.clear();
        while (out.size() < want) {
            const size_t n = ring.read(buf.data(), std::min(buf.size(), want - out.size()));
            if (!n) {
                if (Clock::now() - lastProgress > std::chrono::seconds(60)) return false;
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                continue;
            }
            lastProgress = Clock::now();
            tune.run(buf.data(), n);
            out.insert(out.end(), buf.begin(), buf.begin() + (ptrdiff_t)n);
        }
        return true;
    };
    if (!readSome((size_t)warmN, all)) { fprintf(stderr, "no samples for 60 s\n"); return 5; }
    done = all.size();
    // the signal: power over its active part (1 ms blocks above a tenth of the strongest) and its 99 % band from the active blocks' spectrum
    const size_t blk = std::max<size_t>(64, (size_t)(r / 1000));
    std::vector<double> bp;
    for (size_t i = 0; i + blk <= all.size(); i += blk) { double p = 0; for (size_t k = 0; k < blk; k++) p += std::norm(all[i + k]); bp.push_back(p / blk); }
    const double maxP = bp.empty() ? 0 : *std::max_element(bp.begin(), bp.end());
    double psig = 0; int act = 0;
    for (double p : bp) if (p > 0.1 * maxP) { psig += p; act++; }
    psig = act ? psig / act : 0;
    const int nfft = 4096;
    std::vector<double> psd(nfft, 0.0);
    Fft fft(nfft);
    std::vector<cf32> fb(nfft);
    int segs = 0;
    for (size_t i = 0; i + nfft <= all.size() && segs < 400; i += nfft) {
        double p = 0; for (int k = 0; k < nfft; k++) p += std::norm(all[i + k]);
        if (p / nfft < 0.1 * maxP) continue;
        for (int k = 0; k < nfft; k++) { const float w = 0.5f - 0.5f * (float)cos(2 * M_PI * k / nfft); fb[k] = all[i + k] * w; }
        fft.forward(fb.data());
        for (int k = 0; k < nfft; k++) psd[k] += std::norm(fb[k]);
        segs++;
    }
    double obw = r;
    {
        std::vector<double> s(nfft);   // fftshifted
        double tot = 0;
        // the floor (the 10th percentile of the bins: a generator's own noise, or an 8-bit radio's dither) is not the signal: without this a
        // bursty narrow signal over a floor of 1 % of its power got a 99 % band of half the rate, and its 12 dB test was 30 dB in its own band
        std::vector<double> srt(psd);
        std::nth_element(srt.begin(), srt.begin() + nfft / 10, srt.end());
        const double floorP = srt[(size_t)(nfft / 10)];
        for (int k = 0; k < nfft; k++) { s[k] = std::max(0.0, psd[(k + nfft / 2) % nfft] - floorP); tot += s[k]; }
        if (tot > 0) {
            double acc = 0; int lo = 0, hi = nfft - 1;
            for (lo = 0; lo < nfft; lo++) { acc += s[lo]; if (acc > 0.005 * tot) break; }
            acc = 0;
            for (hi = nfft - 1; hi > 0; hi--) { acc += s[hi]; if (acc > 0.005 * tot) break; }
            obw = std::max(r / nfft, (hi - lo + 1) * r / nfft);
        }
    }
    // noise for the snr / noise files: total power = psig / snr * (rate / obw)
    const double pn = psig > 0 ? psig / std::pow(10.0, snrDb / 10) * (r / obw) : 1e-4;
    const float sigma = (float)std::sqrt(pn / 2);
    const float clean0 = 1.0f;
    const float g = (float)std::min(1.0, 0.25 / std::sqrt(std::max(1e-12, psig + pn)));   // the noisy files keep a total rms of 0.25 at most
    if (wake) {   // three files from one run of the generator (wakeSweep)
        double ns = 0, ss = 0, gs = 0;
        if (sscanf(wake, "%lf,%lf,%lf", &ns, &ss, &gs) != 3) return 2;
        const uint64_t nN = (uint64_t)(ns * r), nS = (uint64_t)(ss * r), nG = (uint64_t)(gs * r);
        Impulses imp(r, psig > 0 ? psig : pn);
        Writer a, b, c;   // the same scale in all three: the impulses (4 sigma) inside the range of int16, the rest far below as in a radio
        a.f = fopen((dir + "/a.ci16").c_str(), "wb"); b.f = fopen((dir + "/b.ci16").c_str(), "wb"); c.f = fopen((dir + "/c.ci16").c_str(), "wb");
        if (!a.f || !b.f || !c.f) return 4;
        a.gain = b.gain = c.gain = std::min(g, 0.25f / std::max(1e-9f, imp.sigma()));
        genutil::NoiseSource nab(7), nc(11);   // A and B have the same noise
        std::vector<cf32> x;
        auto putAB = [&] { nab.add(x.data(), x.size(), sigma); a.put(x); imp.add(x.data(), x.size()); b.put(x); };
        for (uint64_t made = 0; made < nN; made += x.size()) { x.assign((size_t)std::min<uint64_t>(1u << 16, nN - made), cf32(0, 0)); putAB(); }
        // the generator runs on through the gap, as a transmitter behind a hill does: the slots and frame counters go on
        const uint64_t edge[] = {nS, nS + nG, 2 * nS + nG};
        std::vector<cf32> part = std::move(all);
        for (uint64_t at = 0; at < edge[2];) {
            if (part.empty() && !readSome((size_t)std::min<uint64_t>(1u << 18, edge[2] - at), part)) { fprintf(stderr, "no samples for 60 s\n"); return 5; }
            for (size_t o = 0; o < part.size() && at < edge[2];) {
                const int seg = at < edge[0] ? 0 : at < edge[1] ? 1 : 2;
                const size_t k = (size_t)std::min<uint64_t>(part.size() - o, edge[seg] - at);
                if (seg == 0) { x.assign(part.begin() + (ptrdiff_t)o, part.begin() + (ptrdiff_t)(o + k)); putAB(); }
                if (seg == 1) x.assign(k, cf32(0, 0)); else x.assign(part.begin() + (ptrdiff_t)o, part.begin() + (ptrdiff_t)(o + k));
                nc.add(x.data(), k, sigma); c.put(x);
                o += k; at += k;
            }
            part.clear();
        }
        fclose(a.f); fclose(b.f); fclose(c.f);
        src->stop();
        printf("RATE %.6f PSIG %.6g OBW %.1f NA %llu NC1 %llu NC %llu CLIP %llu SIGLSB %.1f\n", r, psig, obw, (unsigned long long)a.n, (unsigned long long)(nS + nG), (unsigned long long)c.n,
               (unsigned long long)(a.clipped + c.clipped), std::sqrt(psig) * a.gain * 32767);
        fflush(stdout);
        _exit(0);
    }
    // tools/sens/qa_sens.py (4.1): QA_SEED varies the noise of one trial; QA_IMP_NOISE=1 puts the same noise on the pos / neg files too (impairment
    // and noise together); without them the files are the same as before
    const uint32_t seedAdd = getenv("QA_SEED") ? (uint32_t)atoi(getenv("QA_SEED")) * 101u : 0u;
    const bool impNoise = getenv("QA_IMP_NOISE") != nullptr;
    Writer w[kNC];   // the conditions (silence, the baseline of the saved results: writeSilence below)
    for (int c = 0; c < kNC; c++) {   // silence (kNC) is written at the end, from the clean file's length
        if (const char* g = getenv("QA_CPUGEN"); g && c != (g[0] == 'n' ? 3 : 0) && c != 4) continue;   // --cpu: the clean file (--noisy: the one with noise) and noise alone
        if (c >= kCRate && c < kNC) continue;   // "rate" and its variants are their own generator run (below), not a resampled copy: a copy has no noise outside the old band and no image-free signal
        w[c].f = fopen((dir + "/" + (c < kNC ? kConds[c] : "zero") + ".ci16").c_str(), "wb");
        if (!w[c].f) return 4;
        w[c].gain = (c == 3 || c == 4 || (impNoise && (c == 1 || c == 2))) ? g : clean0;
    }
    Resampler rp, rn; rp.step = 1.0 + 50e-6; rn.step = 1.0 - 50e-6;
    Turn tp(2 * M_PI * 2000.0 / r);
    // the neg file's carrier offset (QA_NEG_HZ, default 2 kHz): the 4.1 sensitivity driver (tools/sens/qa_sens.py) moves it off the channel centre
    Turn tn(-2 * M_PI * (getenv("QA_NEG_HZ") ? atof(getenv("QA_NEG_HZ")) : 2000.0) / r);
    genutil::NoiseSource ns1(7 + seedAdd), ns2(11 + seedAdd), ns3(13 + seedAdd), ns4(17 + seedAdd);
    // --cpu: noise that never repeats. NoiseSource reads one table of 2^19 values again and again: the spectrum of a long stretch of it has the ripple
    // of the table's, near a tenth of the level in fine bins, and receivers that search spectra took that for weak carriers.
    genutil::PortableNormal fresh(sigma);
    std::mt19937 rng(7 + seedAdd);
    std::vector<cf32> o, tmp;
    auto emit = [&](const std::vector<cf32>& x) {
        w[0].put(x);
        if (!w[1].f) {   // --cpu
            if (w[3].f) { o = x; fresh.add(o.data(), o.size(), rng); w[3].put(o); }
            o.assign(x.size(), cf32(0, 0)); fresh.add(o.data(), o.size(), rng); w[4].put(o);
            return;
        }
        tmp.clear(); rp.push(x.data(), x.size(), tmp);
        tp.run(tmp.data(), tmp.size());
        if (impNoise) ns3.add(tmp.data(), tmp.size(), sigma);
        w[1].put(tmp);
        tmp.clear(); rn.push(x.data(), x.size(), tmp);
        tn.run(tmp.data(), tmp.size());
        if (impNoise) ns4.add(tmp.data(), tmp.size(), sigma);
        w[2].put(tmp);
        o = x; ns1.add(o.data(), o.size(), sigma); w[3].put(o);
        o.assign(x.size(), cf32(0, 0)); ns2.add(o.data(), o.size(), sigma); w[4].put(o);
    };
    emit(all);
    all.clear(); all.shrink_to_fit();
    std::vector<cf32> chunk;
    while (done < total) {
        if (!readSome((size_t)std::min<uint64_t>(1u << 18, total - done), chunk)) { fprintf(stderr, "no samples for 60 s\n"); return 5; }
        done += chunk.size();
        emit(chunk);
    }
    for (auto& x : w) if (x.f) fclose(x.f);
    const double genCpu = (processCpuSecs() - threadCpuSecs()) / ((double)(done + ring.available()) / r);   // the transmitter's threads, all but this one
    if (!getenv("QA_CPUGEN") && !writeSilence(dir + "/zero.ci16", w[0].n)) return 4;
    src->stop();
    const double txRate = getenv("QA_NOTX") || getenv("QA_CPUGEN") ? 0.0 : writeTx(en, secs, dir);
    printf("RATE %.6f PSIG %.6g OBW %.1f ACTIVE %.3f CLIP %llu TXRATE %.4f GENCPU %.3f\n", r, psig, obw, bp.empty() ? 0.0 : (double)act / bp.size(), (unsigned long long)(w[0].clipped + w[3].clipped), txRate, genCpu);
    fflush(stdout);
    _exit(0);
}

// ------------------------------------------------------------------ stage 2: one file through the Engine
[[noreturn]] void hangExit(const char* stage) { printf("HANG %s\n", stage); fflush(stdout); _exit(42); }

struct Watchdog {   // _exit(42) when a step takes longer than its limit
    std::atomic<int> gen{0};
    std::atomic<bool> quit{false};
    std::atomic<const char*> stage{""};
    std::atomic<double> deadline{0};
    std::thread th;
    Watchdog() {
        th = std::thread([this] {
            while (!quit) {
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
                const double d = deadline.load();
                if (d > 0 && std::chrono::duration<double>(Clock::now().time_since_epoch()).count() > d) hangExit(stage.load());
            }
        });
    }
    void arm(const char* s, double secs) { stage = s; deadline = std::chrono::duration<double>(Clock::now().time_since_epoch()).count() + secs; }
    void disarm() { deadline = 0; }
    ~Watchdog() { quit = true; th.join(); }
};

int runChild(const Entry& en, double rate, double secs, const std::string& path, bool lifecycle, bool custom = false) {
    // ctest gives every test DECT2_NOPACE=1 (CMakeLists.txt, 5.4); the sweep's real-time try (QA_PACE) must really play at the radio's speed, so it
    // takes the variable away: left set, cdma2000, ft8 and the other real-time modes decoded nothing in their only try
    if (!getenv("QA_PACE")) setenv("DECT2_NOPACE", "1", 1); else unsetenv("DECT2_NOPACE");
    TuneSettings t;
    tuneFor(en, rate, t);
    if (custom && en.kind != 1 && en.kind != 2) t.bandwidthMhz *= kBwMul;   // DVB-T / T2: the bandwidth is the channel raster (symbol rate), not a filter
    const bool direct = getenv("QA_DIRECT") != nullptr;   // debugging: the engine on the synthetic source itself, no file
    if (!direct) t.synth = SynthConfig();   // the engine reads a file: no generator
    else t.centerHz += en.offsetHz;
    Watchdog wd;
    Engine e;
    muteAndConfigure(e, en);
    // JS8 takes its 15 s slots from UTC: a file's start time, as a recording's metadata gives it (the generator and the transmitter put their
    // frames on the wall clock's slots when they made the file); without it the slots of the file and of the receiver fall anywhere
    if (en.stdMode == 39 && !direct && getenv("QA_T0")) e.js8().setStartTime(atof(getenv("QA_T0")));
    // FT8 and its family: the test signal starts with a slot (midnight is a slot's start in all of them), the transmitter's file is on the wall
    // clock's slots. At the radio's speed (FT8, kRealTime) the receiver follows the computer's clock instead
    if (en.stdMode == 27 && !direct && !getenv("QA_PACE")) {
        const bool tx = path.find("tx.ci16") != std::string::npos && getenv("QA_T0");
        e.hfdig().ftx().setStartTime(tx ? atof(getenv("QA_T0")) : 1767225600.0);
    }
    DeviceInfo dev; dev.kind = direct ? DeviceInfo::Synthetic : DeviceInfo::File; dev.name = direct ? "synthetic" : path;
    FileOptions fo; fo.path = path; fo.format = FileFormat::CI16; fo.sampleRate = rate; fo.loop = false;
    struct TapStat { std::atomic<uint64_t> n{0}, nz{0}; std::atomic<double> p{0}; std::vector<double> psd; int segs = 0; std::vector<cf32> pend; } tap;   // QA_SWEEP_VERBOSE: what the engine took in, before any processing
    if (getenv("QA_SWEEP_VERBOSE")) e.setIqTap([&tap](const std::complex<float>* x, size_t n, double) {
        double p = 0; uint64_t nz = 0;
        for (size_t i = 0; i < n; i++) { const float m = std::norm(x[i]); p += m; if (m > 0) nz++; }
        tap.n += n; tap.nz += nz; tap.p = tap.p.load() + p;
        constexpr int nf = 4096;   // the spectrum of the first 64 segments: where the energy is
        static Fft fft(nf);
        if (tap.psd.empty()) tap.psd.assign(nf, 0.0);
        tap.pend.insert(tap.pend.end(), x, x + n);
        while (tap.pend.size() >= (size_t)nf && tap.segs < 64) {
            std::vector<cf32> fb(nf);
            for (int k = 0; k < nf; k++) fb[k] = tap.pend[(size_t)k] * (0.5f - 0.5f * (float)cos(2 * M_PI * k / nf));
            fft.forward(fb.data());
            for (int k = 0; k < nf; k++) tap.psd[(size_t)k] += std::norm(fb[(size_t)k]);
            tap.pend.erase(tap.pend.begin(), tap.pend.begin() + nf);
            tap.segs++;
        }
        if (tap.segs >= 64) tap.pend.clear();
    });
    const double cpu0 = cpuSeconds();
    wd.arm("start", 60);
    if (!e.start(dev, t, fo)) {
        size_t n; std::string last; for (auto& l : e.logSnapshot(n)) last = l;
        printf("STARTFAIL %s\n", last.c_str());
        fflush(stdout);
        _exit(3);
    }
    wd.disarm();
    auto processed = [&] {
        double rx = 0, sig = 0;
        const std::string lp = e.loadProfile();
        const char* p = strstr(lp.c_str(), "receiver ");
        if (p && sscanf(p, "receiver %lf s for %lf s", &rx, &sig) == 2) return sig;
        return 0.0;
    };
    struct Pt { double cpu, proc; };
    std::vector<Pt> pts;
    double proc = 0, lastProc = 0, firstGood = -1;
    uint64_t good = 0, bad = 0, seq = 0;
    uint64_t sumDone = 0, sumLast = 0;   // --wake: the count goes on where a receiver starts its own again (a fresh start on the next signal)
    auto tally = [&](uint64_t g) { if (g < sumLast / 2) sumDone += sumLast; sumLast = g; };
    bool locked = false;
    int standard = -1;
    RxTelemetry rx;
    auto tStart = Clock::now(), lastMove = tStart;
    // --cpu: the whole process and each thread at a quarter of the signal and at its end (the steady state between them)
    const bool cpuMode = getenv("QA_CPUMODE") != nullptr;
    std::map<uint64_t, ThreadCpu> thQ;
    double cpuQ = -1, procQ = 0;
    for (;;) {
        std::this_thread::sleep_for(std::chrono::milliseconds(cpuMode ? 5 : 20));
        proc = processed();
        pts.push_back({cpuSeconds() - cpu0, proc});
        if (cpuMode && cpuQ < 0 && proc >= 0.25 * secs) { thQ = threadCpus(); cpuQ = cpuSeconds(); procQ = proc; }
        if (e.latestRx(rx, seq)) {
            seq = rx.seq;
            standard = rx.standard;
            const uint64_t g = goodOf(rx);
            tally(g);
            if (g > good) { good = g; if (firstGood < 0) firstGood = proc; }
            bad = std::max<uint64_t>(bad, rx.blocksBad);
            locked = locked || lockOf(rx);
        }
        if (proc > lastProc + 1e-6) { lastProc = proc; lastMove = Clock::now(); }
        if (proc >= secs - 0.05) break;
        if (Clock::now() - lastMove > std::chrono::seconds(5) && proc >= 0.9 * secs) break;   // the file ended a block short
        if (Clock::now() - lastMove > std::chrono::seconds(90)) break;                         // stuck: report what there is
    }
    if (en.stdMode == 39) { e.js8().flush(); e.js8().waitIdle(); }   // JS8 decodes its slots on its own thread: the slot in progress and the queued ones, as at the end of a recording
    if (en.stdMode == 133)   // KAIT decodes a captured burst on its own thread (several seconds): let a decode that started before the file ended finish
        for (int i = 0; i < 600 && rx.standard == 132 && rx.kait.state == 3; i++) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            if (e.latestRx(rx, seq)) { seq = rx.seq; const uint64_t g = goodOf(rx); if (g > good) { good = g; if (firstGood < 0) firstGood = proc; } }
        }
    if (en.stdMode == 34)   // the cell search of the last block runs on its own thread, 1 to 5 s on a CI runner at 20 Msps: let a search that started before the file ended finish
        for (int i = 0; i < 1500 && e.cell().busy(); i++) {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            if (e.latestRx(rx, seq)) { seq = rx.seq; const uint64_t g = goodOf(rx); if (g > good) { good = g; if (firstGood < 0) firstGood = proc; } locked = locked || lockOf(rx); }
        }
    // FT8 family and MSK144 (hfdig) and NB-IoT decode on their own worker threads: a decode queued or running when the file ended is part of
    // this signal, as at the end of a recording in the app. Reading the count 20 ms after the file ended lost it whenever the runner was busy
    // (nightly 50600326009: msk144 snr, nbiot neg/snr/rate/rpos/tx failed under ctest -j4 and passed alone). Nothing is flushed: the same work
    // as before, only read once it is done.
    auto reread = [&] { if (e.latestRx(rx, seq)) { seq = rx.seq; const uint64_t g = goodOf(rx); if (g > good) { good = g; if (firstGood < 0) firstGood = proc; } locked = locked || lockOf(rx); } };
    if (en.stdMode == 27) { e.hfdig().ftx().waitIdle(); std::this_thread::sleep_for(std::chrono::milliseconds(60)); reread(); }
    if (en.stdMode == 71)
        for (int i = 0; i < 1500 && e.nbiot().busy(); i++) { std::this_thread::sleep_for(std::chrono::milliseconds(20)); reread(); }
    reread();
    std::string cpuJson;
    if (cpuMode) {
        const std::map<uint64_t, ThreadCpu> thE = threadCpus();
        const double cpuE = cpuSeconds(), dp = proc - procQ;
        if (cpuQ < 0 || dp < 0.05) { cpuQ = cpu0; procQ = 0; thQ.clear(); }   // too short for a steady state: the whole run
        const double d = std::max(1e-6, proc - procQ);
        std::vector<std::pair<double, std::string>> per;
        std::map<std::string, double> byName;   // threads of the same name (a pool) summed
        for (auto& [id, t] : thE) {
            auto q = thQ.find(id);
            const double c = (t.secs - (q != thQ.end() ? q->second.secs : 0)) / d;
            if (c <= 0) continue;
            per.push_back({c, t.name});
            byName[t.name] += c;
        }
        std::sort(per.rbegin(), per.rend());
        std::vector<std::pair<double, std::string>> grp;
        for (auto& [n, c] : byName) grp.push_back({c, n});
        std::sort(grp.rbegin(), grp.rend());
        std::string top;
        for (size_t i = 0; i < grp.size() && i < 4; i++) { char b[96]; snprintf(b, sizeof b, "%s%s %.3f", i ? ", " : "", grp[i].second.c_str(), grp[i].first); top += b; }
        for (char& ch : top) if (ch == '"' || ch == '\\') ch = '_';
        std::string bn = per.empty() ? "" : per[0].second;
        for (char& ch : bn) if (ch == '"' || ch == '\\') ch = '_';
        char b[640];
        snprintf(b, sizeof b, ",\"scost\":%.6f,\"tcost\":%.6f,\"tname\":\"%s\",\"top\":\"%s\",\"nthreads\":%zu", (cpuE - cpuQ) / d, per.empty() ? 0.0 : per[0].first, bn.c_str(), top.c_str(), thE.size());
        cpuJson = b;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(300));   // the last report
    if (e.latestRx(rx, seq)) { standard = rx.standard; const uint64_t g = goodOf(rx); if (g > good) { good = g; if (firstGood < 0) firstGood = proc; } locked = locked || lockOf(rx); bad = std::max<uint64_t>(bad, rx.blocksBad); }
    if (getenv("QA_SWEEP_VERBOSE")) {   // the engine's log and the last report, for a mode that does not decode
        size_t n = 0;
        for (auto& l : e.logSnapshot(n)) fprintf(stderr, "  log: %s\n", l.c_str());
        fprintf(stderr, "  last report: std %d state %d valid %d ok %llu bad %llu cfo %.1f snr %.1f processed %.2f s\n", rx.standard, rx.state, rx.dataValid ? 1 : 0,
                (unsigned long long)rx.blocksOk, (unsigned long long)rx.blocksBad, rx.cfoHz, rx.dataSnrDb, proc);
        fprintf(stderr, "  extras: fax state %d lines %d phasing %d | hfu state %d blocks %llu mode '%s' | hfb heard %d | ms pings %zu active %d | pskd state %d syncs %llu bits %llu\n", rx.marine.fax.state, rx.marine.fax.lines, rx.marine.fax.phasingLines,
                rx.hfutil.state, (unsigned long long)rx.hfutil.blocksOk, rx.hfutil.mode.c_str(), rx.hfb.heardNow, rx.mscatter.pings.size(), rx.mscatter.active ? 1 : 0, rx.pskd.state, (unsigned long long)rx.pskd.syncs, (unsigned long long)rx.pskd.bitsTotal);
        fprintf(stderr, "  ingest: %llu samples, %.1f %% non-zero, rms %.6g\n", (unsigned long long)tap.n.load(), tap.n ? 100.0 * (double)tap.nz.load() / (double)tap.n.load() : 0.0, tap.n ? std::sqrt(tap.p.load() / (double)tap.n.load()) : 0.0);
        if (!tap.psd.empty() && tap.segs > 0) {   // the three strongest 1/64 slices of the input band
            const int nf = (int)tap.psd.size(), sl = nf / 64;
            std::vector<std::pair<double, int>> pw;
            double tot = 0;
            for (int j = 0; j < 64; j++) { double q = 0; for (int k = j * sl; k < (j + 1) * sl; k++) q += tap.psd[(size_t)k]; pw.push_back({q, j}); tot += q; }
            std::sort(pw.rbegin(), pw.rend());
            fprintf(stderr, "  input spectrum (first %d segments), strongest slices of %.0f Hz:", tap.segs, rate / 64);
            for (int q = 0; q < 3; q++) { const int j = pw[(size_t)q].second; fprintf(stderr, " %+.0f Hz %.0f %%", ((double)((j * sl + nf / 2) % nf) - nf / 2 + sl / 2.0) * rate / nf, tot > 0 ? 100.0 * pw[(size_t)q].first / tot : 0.0); }
            fprintf(stderr, "\n");
        }
        if (rx.standard == 641) fprintf(stderr, "  vdl3: syncs %llu noise %.1f dB level %.1f dB rate %.0f ok %d center %.0f now %.2f s\n", (unsigned long long)rx.vdl3.syncs, rx.vdl3.noiseDb, rx.vdl3.levelDb, rx.vdl3.inputRate, rx.vdl3.rateOk ? 1 : 0, rx.vdl3.centerHz, rx.vdl3.nowSec);
        if (rx.standard == 791) fprintf(stderr, "  ltpos: state %d pulses %llu floor %.1f dB peak %.1f dB threshold %.1f rate %.0f time %.2f s\n", rx.ltpos.state, (unsigned long long)rx.ltpos.pulses, rx.ltpos.floorDb, rx.ltpos.snrDb, rx.ltpos.thresholdDb, rx.ltpos.inputRate, rx.ltpos.timeSec);
        if (rx.standard == 26) fprintf(stderr, "  hfdig: rtty chars %llu text %zu, ftx decodes %zu, audio %.1f dB, level %.1f dB\n", (unsigned long long)rx.hfdig.rtty.chars, rx.hfdig.rtty.text.size(), rx.hfdig.ftx.decodes.size(), rx.hfdig.audioDb, rx.hfdig.levelDb);
    }
    tally(goodOf(rx));   // the last report
    // what the receiver saved (its decoded lists, text, pictures): the measure of the modes that count no blocks
    uint64_t resBytes = 0;
    {
        char rdir[] = "/tmp/qa_sweep_res_XXXXXX";
        if (mkdtemp(rdir)) {
            e.saveResults(rdir);
            std::error_code ec;
            for (auto& f : std::filesystem::recursive_directory_iterator(rdir, ec)) if (f.is_regular_file(ec)) resBytes += f.file_size(ec);
            std::filesystem::remove_all(rdir, ec);
        }
    }
    const double cpuEnd = cpuSeconds() - cpu0;
    const double wall = std::chrono::duration<double>(Clock::now() - tStart).count();
    double cost = proc > 0 ? cpuEnd / proc : 0;
    if (secs >= 4 && proc > 0) {
        for (auto& p : pts) if (p.proc >= 0.25 * proc) {
            if (proc - p.proc > 0.1) cost = (cpuEnd - p.cpu) / (proc - p.proc);
            break;
        }
    }
    std::string life = "-";
    if (lifecycle) {
        // retune away and back, stop, start again on the file, let it run, stop: each step under the watchdog
        TuneSettings t2 = t; t2.centerHz += 100e3;
        wd.arm("retune", 30); e.retune(t2); std::this_thread::sleep_for(std::chrono::milliseconds(100));
        wd.arm("retune back", 30); e.retune(t); std::this_thread::sleep_for(std::chrono::milliseconds(100));
        wd.arm("stop", 30); e.stop();
        wd.arm("restart", 60);
        const bool ok = e.start(dev, t, fo);
        double p2 = 0;   // the widest modes (X band, up to 300 Msps) take a few seconds to set up
        for (int i = 0; i < 100 && ok && (p2 = processed()) <= 0; i++) std::this_thread::sleep_for(std::chrono::milliseconds(100));
        wd.arm("stop after restart", 30); e.stop();
        wd.disarm();
        life = !ok ? "restart refused" : p2 <= 0 ? "no samples after restart" : "ok";
    } else {
        wd.arm("stop", 30); e.stop(); wd.disarm();
    }
    printf("{\"cost\":%.6f,\"cpu_total\":%.4f,\"processed\":%.4f,\"good\":%llu,\"total\":%llu,\"bad\":%llu,\"locked\":%d,\"std\":%d,\"first\":%.3f,\"wall\":%.3f,\"dropped\":%llu,\"res\":%llu,\"life\":\"%s\"%s}\n",
           cost, cpuEnd, proc, (unsigned long long)good, (unsigned long long)(sumDone + sumLast), (unsigned long long)bad, locked ? 1 : 0, standard, firstGood, wall, (unsigned long long)e.droppedSamples(), (unsigned long long)resBytes, life.c_str(), cpuJson.c_str());
    fflush(stdout);
    _exit(0);   // the engine's destructor adds nothing and some receivers are slow to tear down
}


// ------------------------------------------------------------------ mode switching: one Engine, every mode in turn (a user clicking through the mode list)
// Each step: setStandard / sub-mode, start on the mode's own test signal, run until 0.4 s of signal was processed, check the first reports
// are the new mode's (no state of the previous mode: standard, results), stop. Any step that hangs ends the run (watchdog). After the
// forward pass the list is run again backwards; threads and resident memory at the end of the second pass must not have grown past the end
// of the first (leaked receivers or threads that never stop).
void procStats(double& rssMb, int& threads) {
    rssMb = 0; threads = 0;
#ifdef __APPLE__
    mach_task_basic_info_data_t info; mach_msg_type_number_t cnt = MACH_TASK_BASIC_INFO_COUNT;
    if (task_info(mach_task_self(), MACH_TASK_BASIC_INFO, (task_info_t)&info, &cnt) == KERN_SUCCESS) rssMb = info.resident_size / 1048576.0;
    thread_act_array_t th; mach_msg_type_number_t nth = 0;
    if (task_threads(mach_task_self(), &th, &nth) == KERN_SUCCESS) {
        threads = (int)nth;
        for (mach_msg_type_number_t i = 0; i < nth; i++) mach_port_deallocate(mach_task_self(), th[i]);
        vm_deallocate(mach_task_self(), (vm_address_t)th, nth * sizeof(thread_t));
    }
#endif
    if (FILE* f = fopen("/proc/self/status", "r")) {
        char line[256];
        while (fgets(line, sizeof line, f)) {
            long v;
            if (sscanf(line, "VmRSS: %ld kB", &v) == 1) rssMb = v / 1024.0;
            if (sscanf(line, "Threads: %ld", &v) == 1) threads = (int)v;
        }
        fclose(f);
    }
}

// Memory the program holds now, in MB, without what it gave back and the C library keeps for the next request (0: not known here).
double heapInUseMb() {
#ifdef __GLIBC__
#if __GLIBC_PREREQ(2, 33)
    const struct mallinfo2 m = mallinfo2();
    return (double)(m.uordblks + m.hblkhd) / 1048576.0;
#endif
#endif
    return 0;
}

int switchTest(const std::vector<const Entry*>& sel) {
    setenv("DECT2_NOPACE", "1", 1);
    Watchdog wd;
    Engine e;
    std::vector<const Entry*> order;
    for (auto* en : sel) {
        if (en->kind == 0) { SynthConfig sc; if (!makeModeSynth(en->synthMode, sc, en->rate > 0 ? en->rate : 2e6)) continue; }
        order.push_back(en);
    }
    int fails = 0;
    double rss1 = 0, rss2 = 0; int th1 = 0, th2 = 0;
    std::vector<std::pair<double, std::string>> grew;   // the second pass: what each mode left behind
    for (int pass = 0; pass < 2; pass++) {
        for (size_t i = 0; i < order.size(); i++) {
            const Entry& en = *order[pass == 0 ? i : order.size() - 1 - i];
            const double rate = en.rate > 0 ? en.rate : 9.142857e6;
            TuneSettings t;
            tuneFor(en, rate, t);
            t.centerHz += en.offsetHz;
            muteAndConfigure(e, en);
            DeviceInfo dev; dev.kind = DeviceInfo::Synthetic; dev.name = "synthetic";
            FileOptions fo;
            wd.arm(en.id.c_str(), 90);
            const double held = heapInUseMb();
            const auto t0 = Clock::now();
            if (!e.start(dev, t, fo)) { printf("SWITCH %s: start refused\n", en.id.c_str()); fails++; wd.disarm(); continue; }
            double proc = 0; RxTelemetry rx; uint64_t seq = 0; bool have = false;
            int firstStd = -1;
            while (Clock::now() - t0 < std::chrono::seconds(30)) {
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
                const std::string lp = e.loadProfile();
                const char* p = strstr(lp.c_str(), "receiver ");
                double rxs = 0, sig = 0;
                if (p && sscanf(p, "receiver %lf s for %lf s", &rxs, &sig) == 2) proc = sig;
                if (e.latestRx(rx, seq)) { seq = rx.seq; if (!have) firstStd = rx.standard; have = true; }
                if (proc >= 0.4) break;
            }
            if (have && firstStd != rx.standard) { printf("SWITCH %s: first report is standard %d, later ones %d (state of the previous mode)\n", en.id.c_str(), firstStd, rx.standard); fails++; }
            if (proc <= 0) { printf("SWITCH %s: no samples processed\n", en.id.c_str()); fails++; }
            e.stop();
            wd.disarm();
            if (pass == 1) grew.push_back({heapInUseMb() - held, en.id});
        }
        double rss; int th; procStats(rss, th);
        if (pass == 0) { rss1 = rss; th1 = th; } else { rss2 = rss; th2 = th; }
        printf("SWITCH pass %d done: %zu modes, rss %.0f MB (%.0f MB in use), threads %d\n", pass + 1, order.size(), rss, heapInUseMb(), th);
        fflush(stdout);
    }
    std::sort(grew.begin(), grew.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
    for (size_t i = 0; i < grew.size() && i < 12 && grew[i].first > 1; i++) printf("SWITCH %s: +%.0f MB in the second pass\n", grew[i].second.c_str(), grew[i].first);
    if (th1 > 0 && th2 > th1 + 4) { printf("SWITCH threads grew %d -> %d over the second pass\n", th1, th2); fails++; }
    if (rss1 > 0 && rss2 > rss1 * 1.25 + 200) { printf("SWITCH resident memory grew %.0f -> %.0f MB over the second pass\n", rss1, rss2); fails++; }
    printf("%zu modes switched through, %d problems\n", order.size(), fails);
    return fails ? 1 : 0;
}

// ------------------------------------------------------------------ parent
struct ChildResult { int status = 0; bool timedOut = false; std::string out, err; double cpu = 0, wall = 0; };
using EnvSet = std::vector<std::pair<std::string, std::string>>;   // variables for one child; an empty value takes the variable away
extern "C" char** environ;

// Runs jobs on n threads until all are done; a job may add more. The children of one mode run side by side with it: each is a process of its
// own with its own file, so what a child reports does not depend on the order.
struct JobPool {
    std::mutex mu;
    std::condition_variable cv;
    std::deque<std::function<void()>> q;
    int open = 0;   // queued or running
    void add(std::function<void()> f) { { std::lock_guard<std::mutex> lk(mu); q.push_back(std::move(f)); open++; } cv.notify_all(); }
    void run(int n) {
        auto work = [this] {
            std::unique_lock<std::mutex> lk(mu);
            for (;;) {
                cv.wait(lk, [this] { return !q.empty() || open == 0; });
                if (q.empty()) return;
                std::function<void()> f = std::move(q.front());
                q.pop_front();
                lk.unlock(); f(); lk.lock();
                if (--open == 0) cv.notify_all();
            }
        };
        std::vector<std::thread> th;
        for (int i = 1; i < n; i++) th.emplace_back(work);
        work();
        for (auto& t : th) t.join();
    }
};

// QA_JOBS: at most cap children at once, all modes together (0: no limit)
struct Slots {
    std::mutex mu;
    std::condition_variable cv;
    int cap = 0, used = 0;
    void take() { std::unique_lock<std::mutex> lk(mu); cv.wait(lk, [this] { return cap == 0 || used < cap; }); used++; }
    void give() { { std::lock_guard<std::mutex> lk(mu); used--; } cv.notify_one(); }
} gSlots;

// The progress lines on stderr in the list's order with modes side by side: the oldest unfinished mode writes straight through, a later one is
// held until it is its turn, so each mode's lines stay together
struct ModeLog {
    std::mutex mu;
    std::vector<std::string> held;
    std::vector<char> done;
    size_t head = 0;
    explicit ModeLog(size_t n) : held(n), done(n, 0) {}
    void say(size_t i, const std::string& s) {
        std::lock_guard<std::mutex> lk(mu);
        if (i == head) { fputs(s.c_str(), stderr); fflush(stderr); } else held[i] += s;
    }
    void end(size_t i) {
        std::lock_guard<std::mutex> lk(mu);
        done[i] = 1;
        while (head < done.size() && done[head])
            if (++head < done.size()) fputs(held[head].c_str(), stderr);
        fflush(stderr);
    }
};

std::string strf(const char* f, ...) {
    va_list a, b;
    va_start(a, f); va_copy(b, a);
    const int n = vsnprintf(nullptr, 0, f, a);
    std::string s((size_t)std::max(0, n), 0);
    vsnprintf(s.data(), s.size() + 1, f, b);
    va_end(a); va_end(b);
    return s;
}

// log: where the report of a crashed child goes (null: stderr at once)
ChildResult spawn(const std::vector<std::string>& args, double cpuLimit, double wallLimit, const EnvSet& env = {}, const std::function<void(const std::string&)>& log = {}) {
    ChildResult r;
    gSlots.take();
    struct Give { ~Give() { gSlots.give(); } } give;
    // everything that allocates is made before the fork: other threads may be running
    std::vector<std::string> es;
    for (char** e = environ; *e; e++) {
        const std::string v = *e, k = v.substr(0, v.find('='));
        if (std::none_of(env.begin(), env.end(), [&](const auto& p) { return p.first == k; })) es.push_back(v);
    }
    for (const auto& p : env) if (!p.second.empty()) es.push_back(p.first + "=" + p.second);
    std::vector<char*> ev, av;
    for (auto& s : es) ev.push_back(const_cast<char*>(s.c_str()));
    ev.push_back(nullptr);
    for (auto& a : args) av.push_back(const_cast<char*>(a.c_str()));
    av.push_back(nullptr);
    const bool quiet = !getenv("QA_SWEEP_VERBOSE");
    int fd[2], fe[2] = {-1, -1};
    if (pipe(fd) != 0) { r.status = -1; return r; }
    if (quiet && pipe(fe) != 0) { fe[0] = fe[1] = -1; }   // the child's stderr is kept (last part only) and printed when it crashes
    if (fe[0] >= 0) { fcntl(fe[0], F_SETFD, FD_CLOEXEC); fcntl(fe[1], F_SETFD, FD_CLOEXEC); }
    fcntl(fd[0], F_SETFD, FD_CLOEXEC);
    fcntl(fd[1], F_SETFD, FD_CLOEXEC);   // not for the children of the other threads; dup2 clears it for this one's
    const pid_t pid = fork();
    if (pid == 0) {
        dup2(fd[1], 1);
        close(fd[0]); close(fd[1]);
        if (fe[1] >= 0) dup2(fe[1], 2);
        else if (quiet) { const int dn = open("/dev/null", O_WRONLY); if (dn >= 0) dup2(dn, 2); }
        rlimit rl; rl.rlim_cur = (rlim_t)cpuLimit; rl.rlim_max = (rlim_t)cpuLimit + 5;
        setrlimit(RLIMIT_CPU, &rl);
        execve(av[0], av.data(), ev.data());
        _exit(127);
    }
    close(fd[1]);
    if (fe[1] >= 0) { close(fe[1]); fcntl(fe[0], F_SETFL, O_NONBLOCK); }
    fcntl(fd[0], F_SETFL, O_NONBLOCK);
    auto drainErr = [&] {
        ssize_t m;
        char eb[4096];
        while (fe[0] >= 0 && (m = read(fe[0], eb, sizeof eb)) > 0) { r.err.append(eb, (size_t)m); if (r.err.size() > 8192) r.err.erase(0, r.err.size() - 4096); }
    };
    const auto t0 = Clock::now();
    int st = 0;
    rusage ru{};
    char buf[4096];
    for (;;) {
        ssize_t n;
        while ((n = read(fd[0], buf, sizeof buf)) > 0) r.out.append(buf, (size_t)n);
        drainErr();
        const pid_t w = wait4(pid, &st, WNOHANG, &ru);
        if (w == pid) break;
        if (std::chrono::duration<double>(Clock::now() - t0).count() > wallLimit) { kill(pid, SIGKILL); wait4(pid, &st, 0, &ru); r.timedOut = true; break; }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    ssize_t n;
    while ((n = read(fd[0], buf, sizeof buf)) > 0) r.out.append(buf, (size_t)n);
    drainErr();
    close(fd[0]);
    if (fe[0] >= 0) close(fe[0]);
    r.cpu = (double)(ru.ru_utime.tv_sec + ru.ru_stime.tv_sec) + (double)(ru.ru_utime.tv_usec + ru.ru_stime.tv_usec) * 1e-6;
    r.wall = std::chrono::duration<double>(Clock::now() - t0).count();
    if (WIFSIGNALED(st)) r.status = 128 + WTERMSIG(st);
    else r.status = WEXITSTATUS(st);
    if (r.status != 0 && !r.timedOut && !r.err.empty()) {   // a crash: show why (the libstdc++ assertion text, a sanitizer report)
        const std::string why = strf("\n  child %s %s exit %d, stderr tail:\n", args.size() > 1 ? args[1].c_str() : "", args.size() > 2 ? args[2].c_str() : "", r.status)
            + r.err + (r.err.back() == '\n' ? "" : "\n");
        if (log) log(why); else fputs(why.c_str(), stderr);
    }
    return r;
}

double jnum(const std::string& s, const char* key, double def = 0) {
    const std::string k = std::string("\"") + key + "\":";
    const size_t p = s.find(k);
    return p == std::string::npos ? def : atof(s.c_str() + p + k.size());
}
std::string jstrv(const std::string& s, const char* key) {
    const std::string k = std::string("\"") + key + "\":\"";
    const size_t p = s.find(k);
    if (p == std::string::npos) return "";
    const size_t q = s.find('"', p + k.size());
    return s.substr(p + k.size(), q == std::string::npos ? std::string::npos : q - p - k.size());
}

struct CondRes { std::string verdict = "-"; uint64_t good = 0, bad = 0, res = 0; bool locked = false; double first = -1, proc = 0; };
struct Row {
    std::string id, name, note, life = "-";
    int stdMode = 0;
    double rate = 0, secs = 0, cost = 0, obw = 0, active = 0;
    bool gen = true, byRes = false, paced = false;   // byRes: the mode counts no blocks; its measure is what it saved beyond what it saves for silence
    uint64_t resZero = 0;
    CondRes c[kNC];
    double txRate = 0;   // the transmitter's signal through the receiver (0: the mode has no transmitter)
    CondRes tx;
    // the decoded measure of a condition: checked blocks, or saved bytes beyond silence (more than a line's worth)
    uint64_t m(int k) const { return byRes ? (c[k].res > resZero + 16 ? c[k].res - resZero : 0) : c[k].good; }
    std::vector<std::string> unexpected;
};

std::string md(const std::string& s) { std::string o; for (char c : s) { if (c == '|') o += "\\|"; else o += c; } return o; }

// ------------------------------------------------------------------ --cpu: CPU per second of signal, every selected mode (docs/CPU-4.1.md)
// The mode's test signal at its default sample rate (60 dB, 16-bit file; a mode without a test signal: its transmitter's signal, if it has
// one), then noise alone at the same rate, each through the Engine as fast as it goes. CPU seconds per second of signal after the first
// quarter: the whole process (all threads: what the computer pays) and the busiest single thread (what one core must carry).
struct CpuRow { std::string id, name, src, tname, top, ntname; int stdMode = 0; double rate = 0, secs = 0, scost = 0, tcost = 0, nscost = -1, ntcost = -1, gen = 0; uint64_t good = 0; bool locked = false; std::string err; };

bool cpuRun(const std::string& self, const std::string& id, double rate, double s, const std::string& file, CpuRow& r, bool noise) {
    char rs[64], ss[64];
    snprintf(rs, sizeof rs, "%.4f", rate); snprintf(ss, sizeof ss, "%.3f", s);
    setenv("QA_CPUMODE", "1", 1);
    const ChildResult cr = spawn({self, "--run", id, rs, ss, file, noise ? "noise" : "cpu"}, std::max(300.0, s * 60), std::max(600.0, s * 60));
    unsetenv("QA_CPUMODE");
    const size_t jp = cr.out.rfind('{');
    if (cr.timedOut || cr.out.find("HANG ") != std::string::npos) { r.err += noise ? " noise:HANG" : " HANG"; return false; }
    if (cr.status != 0 || jp == std::string::npos) { r.err += (noise ? " noise:" : " ") + (cr.out.find("STARTFAIL") != std::string::npos ? std::string("NOSTART") : "CRASH(" + std::to_string(cr.status) + ")"); return false; }
    const std::string j = cr.out.substr(jp);
    if (jnum(j, "processed") < 0.5 * s) { r.err += noise ? " noise:SHORT" : " SHORT"; return false; }   // an empty or cut-off file has no cost to speak of
    if (noise) { r.nscost = jnum(j, "scost"); r.ntcost = jnum(j, "tcost"); r.ntname = jstrv(j, "tname"); }
    else { r.scost = jnum(j, "scost"); r.tcost = jnum(j, "tcost"); r.tname = jstrv(j, "tname"); r.top = jstrv(j, "top"); r.good = (uint64_t)jnum(j, "good"); r.locked = jnum(j, "locked") > 0; }
    return true;
}

// noisy: the signal with the noise of the snr condition, as on the air. A clean signal spares some receivers most of their work (DVB-S2 checks a frame
// that is a code word as it stands and skips the phase, the soft bits and the decoder), so the figures without noise do not show it.
int cpuSweep(const std::string& self, const std::vector<const Entry*>& sel, double secs, double maxSamples, const std::string& outPrefix, bool noisy) {
    const std::string tmpDir = (std::filesystem::temp_directory_path() / ("qa_cpu_" + std::to_string(getpid()))).string();
    std::filesystem::create_directories(tmpDir);
    const bool withNoise = !getenv("QA_CPU_NONOISE");
    std::vector<CpuRow> rows;
    for (auto* e : sel) {
        CpuRow r; r.id = e->id; r.name = e->name; r.stdMode = e->stdMode;
        const double rr = e->rate > 0 ? e->rate : 9.142857e6;
        const double s = std::min(secs, maxSamples / rr);
        r.secs = s;
        char rs[64], ss[64], sn[32];
        snprintf(rs, sizeof rs, "%.4f", e->rate); snprintf(ss, sizeof ss, "%.3f", s);
        const double snr = knownWhy(e->id, "snr") ? 30 : 12;
        snprintf(sn, sizeof sn, "%.2f", snr);
        setenv("QA_CPUGEN", noisy ? "noisy" : "1", 1);
        const ChildResult g = spawn({self, "--gen", e->id, rs, ss, sn, tmpDir}, 900, 1200);
        unsetenv("QA_CPUGEN");
        const size_t p0 = g.out.find("T0 ");
        if (p0 != std::string::npos && (p0 == 0 || g.out[p0 - 1] == '\n')) setenv("QA_T0", std::to_string(atof(g.out.c_str() + p0 + 3)).c_str(), 1); else unsetenv("QA_T0");
        if (g.out.find("NOGEN") != std::string::npos) {
            const size_t tp = g.out.find("TXRATE "), np = g.out.find("NOISERATE ");
            const double txr = tp == std::string::npos ? 0 : atof(g.out.c_str() + tp + 7), nr = np == std::string::npos ? rr : atof(g.out.c_str() + np + 10);
            r.rate = txr > 0 ? txr : nr;
            if (txr > 0) {
                const size_t p1 = g.out.find("TXT0 ");
                if (p1 != std::string::npos) setenv("QA_T0", std::to_string(atof(g.out.c_str() + p1 + 5)).c_str(), 1);
                r.src = "tx"; cpuRun(self, e->id, txr, s, tmpDir + "/tx.ci16", r, false);
            } else r.src = "noise only";
            if (withNoise || txr <= 0) { cpuRun(self, e->id, nr, s, tmpDir + "/noise.ci16", r, true); if (txr <= 0) { r.scost = r.nscost; r.tcost = r.ntcost; r.tname = r.ntname; } }
        } else {
            const size_t rp = g.out.find("RATE ");
            if (g.status != 0 || rp == std::string::npos) { r.err = g.timedOut ? " generator hang" : " generator failed"; }
            else {
                r.rate = atof(g.out.c_str() + rp + 5);
                if (const size_t gp = g.out.find("GENCPU "); gp != std::string::npos) r.gen = atof(g.out.c_str() + gp + 7);
                r.src = noisy ? "test signal, " + std::to_string((int)snr) + " dB" : "test signal";
                cpuRun(self, e->id, r.rate, s, tmpDir + (noisy ? "/snr.ci16" : "/clean.ci16"), r, false);
                if (withNoise) cpuRun(self, e->id, r.rate, s, tmpDir + "/noise.ci16", r, true);
            }
        }
        std::error_code ec;
        for (auto& f : std::filesystem::directory_iterator(tmpDir, ec)) std::filesystem::remove_all(f.path(), ec);
        fprintf(stderr, "[%s] %.4g Msps %.2f s: all threads %.3f, busiest %.3f (%s), noise %.3f / %.3f, blocks %llu, test signal %.3f%s\n", r.id.c_str(), r.rate / 1e6, r.secs, r.scost, r.tcost, r.tname.c_str(), r.nscost, r.ntcost,
                (unsigned long long)r.good, r.gen, r.err.c_str());
        rows.push_back(r);
    }
    std::error_code ec;
    std::filesystem::remove_all(tmpDir, ec);
    std::vector<CpuRow> srt = rows;
    std::sort(srt.begin(), srt.end(), [](const CpuRow& a, const CpuRow& b) { return a.scost > b.scost; });
    printf("\n| mode | name | Msps | s | signal | all threads | busiest thread | noise: all | noise: busiest | blocks | threads by CPU |\n|---|---|--:|--:|---|--:|--:|--:|--:|--:|---|\n");
    for (auto& r : srt)
        printf("| %s | %s | %.4g | %.2f | %s | %.3f | %.3f %s | %.3f | %.3f | %llu%s | %s%s |\n", r.id.c_str(), md(r.name).c_str(), r.rate / 1e6, r.secs, r.src.c_str(), r.scost, r.tcost, r.tname.c_str(), r.nscost, r.ntcost,
               (unsigned long long)r.good, r.locked ? "" : " (no lock)", md(r.top).c_str(), r.err.c_str());
    int over = 0;
    for (auto& r : srt) if (r.scost > 1.0 || r.tcost > 1.0) over++;
    printf("\n%zu modes, %d above 1.0 CPU s per s (all threads or busiest)\n", rows.size(), over);
    if (!outPrefix.empty())
        if (FILE* f = fopen((outPrefix + ".tsv").c_str(), "w")) {
            fprintf(f, "id\tname\tstd\trate\tsecs\tsignal\tall\tbusiest\tbusiest_name\tnoise_all\tnoise_busiest\tblocks\tlocked\ttop\terr\n");
            for (auto& r : rows)
                fprintf(f, "%s\t%s\t%d\t%.0f\t%.3f\t%s\t%.4f\t%.4f\t%s\t%.4f\t%.4f\t%llu\t%d\t%s\t%s\n", r.id.c_str(), md(r.name).c_str(), r.stdMode, r.rate, r.secs, r.src.c_str(), r.scost, r.tcost, r.tname.c_str(), r.nscost, r.ntcost,
                        (unsigned long long)r.good, r.locked ? 1 : 0, r.top.c_str(), r.err.c_str());
            fclose(f);
        }
    return 0;
}

// ------------------------------------------------------------------ --wake: does a receiver that rests on noise find the signal (5.9)
// Three files per mode from its own test signal, all with the noise of the snr condition (12 dB in the signal's band; a mode whose threshold is
// above that, qa_known.inc "id/snr", gets 30 dB) and all at the same scale:
//   A  noise 4 s, then the signal
//   B  the same samples with strong impulses throughout (class Impulses)
//   C  the signal, 6 s of noise, the signal again. Counted: the blocks after the gap, which are those of the whole file less those of a run on
//      the file cut off where the signal comes back (reports come by the clock, so a count read in passing would be of any moment)
// Meant for comparing two versions (cpu.yml kind=wake compare=...): a mode may well decode nothing under impulses, the question is whether it
// used to. Noise and signal get shorter together at wide rates (600 MB a file), but no noise is shorter than 1 s, no signal than 0.25 s.
// A mode that counts no blocks (text, pictures) is measured by what it saves beyond what it saves for the noise in front of A, and gets a longer
// signal when six seconds hold nothing. In both kinds the same length of signal decoded from the first sample of a file (C before its gap) is the
// measure for A: a receiver that needs its signal to be there when it starts (Coquelet and Piccolo up to 5.9) shows as "A none" or "A weak".
struct WakeRow { bool text = false; std::string id, name, state, locks, err; int stdMode = 0; double rate = 0, noise = 0, secs = 0, gap = 0, snr = 0, wall = 0; long long a = -1, b = -1, c = -1, c1 = -1; };

int wakeSweep(const std::string& self, const std::vector<const Entry*>& sel, double secs, double maxSamples, double snrDb, bool snrSet, const std::string& outPrefix) {
    const std::string tmpDir = (std::filesystem::temp_directory_path() / ("qa_wake_" + std::to_string(getpid()))).string();
    const int width = std::max(1, (int)envNum("QA_WAKE_JOBS", 3));   // A, B and C side by side
    std::vector<WakeRow> rows;
    constexpr double kTextSecs = 30;
    for (auto* e : sel) for (const double secsNow : {secs, std::max(secs, kTextSecs)}) {
        const auto t0 = Clock::now();
        std::filesystem::create_directories(tmpDir);
        WakeRow r; r.id = e->id; r.name = e->name; r.stdMode = e->stdMode;
        const double rr = e->rate > 0 ? e->rate : 9.142857e6, room = maxSamples / rr, f = std::min(1.0, room / (2 * secsNow + 6));
        r.noise = std::max(1.0, 4 * f); r.gap = std::max(1.0, 6 * f);
        r.secs = std::min(secsNow, std::max(0.25, (room - r.gap) / 2));
        r.snr = !snrSet && knownWhy(e->id, "snr") ? 30 : snrDb;
        char rs[64], ss[64], sn[32], wg[96];
        snprintf(rs, sizeof rs, "%.4f", e->rate); snprintf(ss, sizeof ss, "%.3f", 2 * r.secs + r.gap); snprintf(sn, sizeof sn, "%.2f", r.snr);
        snprintf(wg, sizeof wg, "%.4f,%.4f,%.4f", r.noise, r.secs, r.gap);
        const ChildResult g = spawn({self, "--gen", e->id, rs, ss, sn, tmpDir}, 900, 1200, {{"QA_WAKEGEN", wg}});
        const size_t rp = g.out.find("RATE "), p0 = g.out.find("T0 ");
        auto genNum = [&](const char* k) { const size_t p = g.out.find(k); return p == std::string::npos ? 0.0 : atof(g.out.c_str() + p + strlen(k)); };
        if (g.out.find("NOGEN") != std::string::npos) { r.rate = rr; r.state = "no test signal"; }
        else if (g.status != 0 || rp == std::string::npos) { r.rate = rr; r.state = "failed"; r.err = g.timedOut ? " generator hang" : " generator failed"; }
        else {
            r.rate = genNum("RATE ");
            const double genT0 = p0 == std::string::npos ? 0 : genNum("T0 ");
            bool la = false, lb = false, lc = false;
            std::mutex mu;
            // one file: its checked blocks, -1 when the run failed
            auto run = [&](const char* tag, const std::string& file, double samples, double t, long long& blocks, bool& lock, long long& res) {
                char rt[64], len[64];
                snprintf(rt, sizeof rt, "%.4f", r.rate); snprintf(len, sizeof len, "%.3f", samples / r.rate);
                const double s = samples / r.rate;
                const ChildResult cr = spawn({self, "--run", e->id, rt, len, file, "wake"}, std::max(300.0, s * 60), std::max(600.0, s * 60),
                                             {{"QA_T0", t > 0 ? std::to_string(t) : ""}, {"QA_PACE", kRealTime.count(e->id) ? "1" : ""}});
                const size_t jp = cr.out.rfind('{');
                std::lock_guard<std::mutex> lk(mu);
                if (cr.timedOut || cr.out.find("HANG ") != std::string::npos) r.err += std::string(" ") + tag + ":HANG";
                else if (cr.status != 0 || jp == std::string::npos) r.err += std::string(" ") + tag + ":" + (cr.out.find("STARTFAIL") != std::string::npos ? std::string("NOSTART") : "CRASH(" + std::to_string(cr.status) + ")");
                else { blocks = (long long)jnum(cr.out.substr(jp), "total"); res = (long long)jnum(cr.out.substr(jp), "res"); lock = jnum(cr.out.substr(jp), "locked") > 0; }
            };
            const double nA = genNum(" NA "), nC1 = genNum(" NC1 "), nC = genNum(" NC ");
            long long all = -1, ra = 0, rb = 0, rc = 0, rc1 = 0, rz = 0, none = -1;
            JobPool pool;
            pool.add([&] { run("C", tmpDir + "/c.ci16", nC, genT0, all, lc, rc); });   // the longest first
            pool.add([&] { run("A", tmpDir + "/a.ci16", nA, genT0 - r.noise, r.a, la, ra); });
            pool.add([&] { run("B", tmpDir + "/b.ci16", nA, genT0 - r.noise, r.b, lb, rb); });
            pool.run(width);
            bool l1 = false;
            std::error_code ec;
            r.text = r.a <= 0 && r.b <= 0 && all <= 0 && r.err.empty();
            if (all > 0 || r.text) {
                std::filesystem::resize_file(tmpDir + "/c.ci16", (uintmax_t)nC1 * 4, ec);
                if (!ec) run("C1", tmpDir + "/c.ci16", nC1, genT0, r.c1, l1, rc1);
            }
            if (r.text) {
                const double nZ = std::floor(r.noise * r.rate);
                std::filesystem::resize_file(tmpDir + "/a.ci16", (uintmax_t)nZ * 4, ec);
                if (!ec) run("Z", tmpDir + "/a.ci16", nZ, genT0 - r.noise, none, l1, rz);
                auto beyond = [&](long long v) { return v > rz + 16 ? v - rz : 0LL; };
                r.a = beyond(ra); r.b = beyond(rb); all = beyond(rc); r.c1 = beyond(rc1);
            }
            r.c = all > 0 && r.c1 >= 0 ? std::max(0LL, all - r.c1) : all;   // no first part to take off: the whole
            r.locks = std::string(la ? "A" : "-") + (lb ? "B" : "-") + (lc ? "C" : "-");
            if (!r.err.empty()) r.state = "failed";
            else if (r.a <= 0 && r.b <= 0 && all <= 0 && r.c1 <= 0) r.state = la || lb || lc ? "lock only" : "nothing";
            else {
                if (r.a <= 0) r.state += "A none ";
                if (r.b <= 0) r.state += "B none ";
                if (r.c <= 0) r.state += "C none ";
                if (r.a > 0 && 2 * r.a < r.c1) r.state += "A weak ";
                if (r.state.empty()) r.state = "ok"; else r.state.pop_back();
            }
        }
        std::error_code ec;
        std::filesystem::remove_all(tmpDir, ec);
        r.wall = std::chrono::duration<double>(Clock::now() - t0).count();
        const bool longer = secsNow < kTextSecs && r.err.empty() && (r.state == "lock only" || r.state == "nothing") && room > 2 * r.secs + r.gap + 4;
        if (longer) continue;
        fprintf(stderr, "[%s] %.4g Msps %.2f + %.2f s, %.0f dB: blocks A %lld B %lld C %lld (before the gap %lld), lock %s, %s%s (%.0f s, signal %.0f LSB)\n", r.id.c_str(), r.rate / 1e6, r.noise, r.secs, r.snr,
                r.a, r.b, r.c, r.c1, r.locks.c_str(), r.state.c_str(), r.err.c_str(), r.wall, genNum("SIGLSB "));
        rows.push_back(r);
        break;
    }
    printf("\n| mode | name | Msps | noise s | signal s | gap s | SNR dB | A noise, signal | B with impulses | C after the gap | C before it | lock | state |\n|---|---|--:|--:|--:|--:|--:|--:|--:|--:|--:|---|---|\n");
    auto num = [](long long v) { return v < 0 ? std::string("-") : std::to_string(v); };
    std::map<std::string, int> states;
    for (auto& r : rows) {
        states[r.state]++;
        printf("| %s | %s | %.4g | %.2f | %.2f | %.2f | %.0f | %s | %s | %s | %s | %s | %s%s |\n", r.id.c_str(), md(r.name).c_str(), r.rate / 1e6, r.noise, r.secs, r.gap, r.snr, num(r.a).c_str(), num(r.b).c_str(), num(r.c).c_str(),
               num(r.c1).c_str(), r.locks.c_str(), r.state.c_str(), r.err.c_str());
    }
    printf("\n%zu modes:", rows.size());
    const char* sep = " ";
    for (auto& [k, n] : states) { printf("%s%d %s", sep, n, k.c_str()); sep = ", "; }
    printf("\n");
    if (!outPrefix.empty())
        if (FILE* f = fopen((outPrefix + ".tsv").c_str(), "w")) {
            fprintf(f, "id\tname\tstd\trate\tnoise\tsecs\tgap\tsnr\tblocks_a\tblocks_b\tblocks_c\tblocks_c1\tlocks\tstate\twall\terr\tmeasure\n");
            for (auto& r : rows)
                fprintf(f, "%s\t%s\t%d\t%.0f\t%.3f\t%.3f\t%.3f\t%.0f\t%lld\t%lld\t%lld\t%lld\t%s\t%s\t%.0f\t%s\t%s\n", r.id.c_str(), md(r.name).c_str(), r.stdMode, r.rate, r.noise, r.secs, r.gap, r.snr, r.a, r.b, r.c, r.c1,
                        r.locks.c_str(), r.state.c_str(), r.wall, r.err.c_str(), r.text ? "text" : "blocks");
            fclose(f);
        }
    return 0;
}

#include "qa_hostile.inc"

} // namespace

int main(int argc, char** argv) {
    std::string self = argv[0];
    { std::error_code ec; const auto c = std::filesystem::canonical(self, ec); if (!ec) self = c.string(); }
    // ctest runs the short sweep (3 s of signal, one longer retry); ONAIR_TEST_LONG=1 (or --long) runs 8 s with retries up to 120 s
    bool longRun = getenv("ONAIR_TEST_LONG") && atoi(getenv("ONAIR_TEST_LONG")) > 0;
    for (int i = 1; i < argc; i++) if (!strcmp(argv[i], "--long")) longRun = true;
    double secs = longRun ? 8 : 3, snrDb = 12, maxSamples = 70e6;   // 70e6: 35 s at 2 Msps, 280 MB per file
    int shardK = 1, shardN = 1;
    std::string modes, outPrefix, stage, stId, stFile, stCond;
    double stRate = 0, stSecs = 0;
    bool list = false, strict = false, doSwitch = false, doCpu = false, doHostile = false, doWake = false, noisy = false, secsSet = false, maxSet = false, snrSet = false;
    int hKind = 0;
    for (int i = 1; i < argc; i++) {
        const std::string a = argv[i];
        auto next = [&]() -> std::string { return i + 1 < argc ? argv[++i] : ""; };
        if (a == "--list") list = true;
        else if (a == "--long") {}
        else if (a == "--strict") strict = true;
        else if (a == "--switch") doSwitch = true;
        else if (a == "--cpu") doCpu = true;
        else if (a == "--noisy") noisy = true;
        else if (a == "--wake") doWake = true;
        else if (a == "--hostile") doHostile = true;
        else if (a == "--hostile-run") { stage = a; stId = next(); stRate = atof(next().c_str()); hKind = atoi(next().c_str()); stFile = next(); }
        else if (a == "--sel") { if (!getenv("QA_MODES")) { printf("qa_sweep_sel: set QA_MODES to the mode ids to run\n"); return 0; } }
        else if (a == "--mode") modes = next();
        else if (a == "--seconds") { secs = atof(next().c_str()); secsSet = true; }
        else if (a == "--snr") { snrDb = atof(next().c_str()); snrSet = true; }
        else if (a == "--max-samples") { maxSamples = atof(next().c_str()); maxSet = true; }
        else if (a == "--out") outPrefix = next();
        else if (a == "--shard") { const std::string s = next(); sscanf(s.c_str(), "%d/%d", &shardK, &shardN); }
        else if (a == "--gen") { stage = a; stId = next(); stRate = atof(next().c_str()); stSecs = atof(next().c_str()); snrDb = atof(next().c_str()); stFile = next(); }
        else if (a == "--gentx") { stage = a; stId = next(); stSecs = atof(next().c_str()); stFile = next(); }
        else if (a == "--run") { stage = a; stId = next(); stRate = atof(next().c_str()); stSecs = atof(next().c_str()); stFile = next(); stCond = next(); }
        else { fprintf(stderr, "unknown option %s\n", a.c_str()); return 2; }
    }
    if (modes.empty() && getenv("QA_MODES")) modes = getenv("QA_MODES");   // ctest qa_sweep_sel: the modes to run, set in the environment
    const std::vector<Entry> all = allEntries();
    auto find = [&](const std::string& id) -> const Entry* { for (auto& e : all) if (e.id == id) return &e; return nullptr; };
    if (!stage.empty()) {
        const Entry* en = find(stId);
        if (!en) return 2;
        if (stage == "--gen" && stRate <= 0) stRate = en->rate;   // 0: the mode's default rate
        if (stage == "--hostile-run") return hKind >= 0 && hKind < kNHostile ? hostileChild(*en, stRate, hKind, stFile) : 2;
        if (stage == "--gentx") { printf("TXRATE %.4f\n", writeTx(*en, stSecs, stFile)); fflush(stdout); _exit(0); }
        return stage == "--gen" ? genChild(*en, stRate, stSecs, snrDb, stFile) : runChild(*en, stRate, stSecs, stFile, stCond == "clean", stCond == "rate" || stCond == "rpos" || stCond == "rnoise");
    }
    std::vector<const Entry*> sel;
    if (modes.empty()) { for (size_t i = 0; i < all.size(); i++) if ((int)(i % (size_t)shardN) == shardK - 1) sel.push_back(&all[i]); }
    else {
        size_t p = 0;
        while (p < modes.size()) {
            size_t q = modes.find(',', p);
            if (q == std::string::npos) q = modes.size();
            const std::string id = modes.substr(p, q - p);
            const Entry* byStd = nullptr;   // "#732": the first mode with that engine standard (for rows whose id is not known to the caller)
            if (!id.empty() && id[0] == '#') for (auto& x : all) if (x.stdMode == atoi(id.c_str() + 1)) { byStd = &x; break; }
            if (const Entry* e = byStd ? byStd : find(id)) sel.push_back(e); else { fprintf(stderr, "no mode '%s' (--list shows them)\n", id.c_str()); return 2; }
            p = q + 1;
        }
    }
    if (list) {
        for (auto* e : sel) printf("%-16s %-36s std %3d  %.4g Msps  %.4f MHz  bw %.6g MHz\n", e->id.c_str(), e->name.c_str(), e->stdMode, e->rate / 1e6, e->defMhz, e->bwMhz);
        printf("%zu modes\n", sel.size());
        return 0;
    }
    if (doSwitch) return switchTest(sel);
    if (doHostile) return hostileSweep(self, sel);
    if (doWake) return wakeSweep(self, sel, secsSet ? secs : 6, maxSet ? maxSamples : 150e6, snrDb, snrSet, outPrefix);
    if (doCpu) return cpuSweep(self, sel, secsSet ? secs : 6, maxSet ? maxSamples : 160e6, outPrefix, noisy);
    const std::string tmpDir = (std::filesystem::temp_directory_path() / ("qa_sweep_" + std::to_string(getpid()))).string();
    std::filesystem::create_directories(tmpDir);
    // QA_JOBS modes side by side (the children of a mode mostly wait). A mode that decodes only at the radio's speed, and any mode from its
    // real-time try on, has no other mode beside it: a loaded processor would change its verdict. With QA_SWEEP_VERBOSE the children write to
    // the terminal themselves: one mode at a time
    const int jobs = getenv("QA_SWEEP_VERBOSE") ? 1 : std::max(1, (int)envNum("QA_JOBS", 1));
    if (jobs > 1) gSlots.cap = jobs;
    std::shared_mutex beside;
    std::vector<Row> rows(sel.size());
    ModeLog order(sel.size());
    std::mutex timingMu;
    auto runMode = [&](size_t mi) {
        const Entry* e = sel[mi];
        std::shared_lock<std::shared_mutex> shared(beside, std::defer_lock);
        std::unique_lock<std::shared_mutex> alone(beside, std::defer_lock);
        auto goAlone = [&] { if (!alone.owns_lock()) { if (shared.owns_lock()) shared.unlock(); alone.lock(); } };
        if (kRealTime.count(e->id)) goAlone(); else shared.lock();
        const std::function<void(const std::string&)> say = [&](const std::string& s) { order.say(mi, s); };
        const std::string dir = tmpDir + "/" + std::to_string(mi);   // the mode's own files
        std::filesystem::create_directories(dir);
        // QA_T0 and QA_PACE go to each child (an empty one is taken away): the modes side by side share the parent's environment
        auto envOf = [](const std::string& pace, const std::string& t0) { return EnvSet{{"QA_PACE", pace}, {"QA_T0", t0}}; };
        auto child = [&](const std::vector<std::string>& args, double cpuLim, double wallLim, const EnvSet& env) { return spawn(args, cpuLim, wallLim, env, say); };
        const auto modeT0 = Clock::now();
        int tries = 0;   // signal lengths tried (QA_TIMING_LOG)
        // attempt 0 starts a wideband mode on a short signal (kFirstSamples); a mode with an unexpected failure after that runs again at its full
        // length (attempt 1), so the short start never fails a mode that passes at the full length
        for (int attempt = 0; attempt < 2; attempt++) {
        Row r; r.id = e->id; r.name = e->name; r.stdMode = e->stdMode; r.rate = e->rate;
        bool firstShort = false;
        say("[" + e->id + "] ");
        // the signal length: --seconds, longer (x4, then 120 s) when the clean run decoded nothing, within --max-samples per file
        // (32 s holds two 15 s FT8 slots and a NAVTEX message; the long run reaches the 2 min WSPR slot). The engine reads the file as fast as
        // it can; the last try plays it at the radio's speed, for the decoders that work on their own threads and skip what they cannot keep
        // up with (FT8 / WSPR slots: in the app a file plays at its own speed)
        std::string t0, txT0;   // the children's QA_T0: the test signal's and the transmitter's
        std::vector<double> lens = longRun ? std::vector<double>{secs, secs * 4, 120, 32} : std::vector<double>{secs, 8, 32, 32};
        if (e->id == "time") lens = {secs, 8, 150, 32};   // a minute code takes more than a minute: the second marker, then a whole frame
        // (docs/CI-FAST.md, 5.4; measured in the long run 50271176249, where the sweep took 249 min)
        // a mode that only decodes at the radio's speed goes straight to the real-time try: its faster tries never passed
        const bool realTime = kRealTime.count(e->id) > 0;
        if (realTime) lens = {lens.back()};
        // a known failure of the clean signal is a "too short" one: the short run tries only the first length (the rest never passed it), the
        // long run only its longest length read as fast as it goes (qrss and dfcw pass there; the real-time 32 s never passed one)
        const bool knownClean = !realTime && knownWhy(e->id, "clean") != nullptr;
        if (knownClean) lens = {longRun ? lens[lens.size() - 2] : lens.front()};
        double actual = e->rate;
        bool done = false;
        double sized = 0;   // > 0: the next length, from the block rate the last try measured (below the ladder's next step)
        bool txDone = false, genOk = false;   // genOk: the last generator run made the test signal (its transmitter file is made here, once)
        auto txRun = [&]() {
            txDone = true;
            const std::string pace = r.paced ? "1" : "", genT0 = t0;
            if (genOk) {   // the transmitter's file at the length of the last try: the generator used to write it on every try, also those thrown away
                char ss0[64]; snprintf(ss0, sizeof ss0, "%.3f", r.secs > 0 ? r.secs : secs);
                const ChildResult gt = child({self, "--gentx", e->id, ss0, dir}, 600, 900, envOf(pace, genT0));
                const size_t p0 = gt.out.find("TXRATE "), p1 = gt.out.find("TXT0 ");
                r.txRate = p0 == std::string::npos ? 0 : atof(gt.out.c_str() + p0 + 7);
                txT0 = p1 == std::string::npos ? "" : std::to_string(atof(gt.out.c_str() + p1 + 5));
            }
            // the transmitter (tx.ci16 from the last generator run), with its own silence as the baseline; when it decodes nothing in a short run,
            // once more with 32 s (a keyboard mode's preamble and text take longer than a test signal's first frames)
            for (int txTry = 0; txTry < 2 && r.txRate > 0; txTry++) {
                const double s = txTry == 0 ? (r.secs > 0 ? r.secs : secs) : std::min(32.0, maxSamples / r.txRate);
                if (txTry == 1) {
                    if (r.tx.verdict != "FAIL" || s <= (r.secs > 0 ? r.secs : secs) + 0.5) break;
                    char ss0[64]; snprintf(ss0, sizeof ss0, "%.3f", s);
                    const ChildResult gt = child({self, "--gentx", e->id, ss0, dir}, 600, 900, envOf(pace, txT0));
                    const size_t p1 = gt.out.find("TXT0 ");
                    if (p1 != std::string::npos) txT0 = std::to_string(atof(gt.out.c_str() + p1 + 5));
                }
                char rs[64], ss[64];
                snprintf(rs, sizeof rs, "%.4f", r.txRate); snprintf(ss, sizeof ss, "%.3f", s);
                // the transmitter's own silence is read only when the transmitter run decoded no block, as fast as it goes and with the
                // generator's start time
                auto txSilence = [&]() -> uint64_t {
                    const ChildResult zr = child({self, "--run", e->id, rs, ss, dir + "/txzero.ci16", "zero"}, std::max(300.0, s * 20), std::max(600.0, s * 30), envOf("", genT0));
                    const size_t zp = zr.out.rfind('{');
                    return zp == std::string::npos ? 0 : (uint64_t)jnum(zr.out.substr(zp), "res");
                };
                const ChildResult cr = child({self, "--run", e->id, rs, ss, dir + "/tx.ci16", "tx"}, std::max(300.0, s * 20), std::max(600.0, s * 30), envOf(pace, txT0));
                const size_t jp = cr.out.rfind('{');
                if (cr.out.find("HANG ") != std::string::npos || cr.timedOut) r.tx.verdict = "HANG";
                else if (cr.status != 0 || jp == std::string::npos) r.tx.verdict = cr.out.find("STARTFAIL") != std::string::npos ? "NOSTART" : "CRASH(" + std::to_string(cr.status) + ")";
                else {
                    const std::string j = cr.out.substr(jp);
                    r.tx.good = (uint64_t)jnum(j, "good"); r.tx.res = (uint64_t)jnum(j, "res"); r.tx.locked = jnum(j, "locked") > 0;
                    const uint64_t z = r.tx.good > 0 ? 0 : txSilence();
                    r.tx.verdict = r.tx.good > 0 || r.tx.res > z + 16 ? "pass" : r.tx.locked && !needsDecode(r.id, r.stdMode) ? "lock" : "FAIL";
                }
            }
        };
        for (size_t li = 0; li < lens.size(); li++) {
            const double want = lens[li];
            if (done) break;
            tries++;
            const bool paced = li + 1 == lens.size() && !knownClean;
            if (paced) goAlone();
            const std::string pace = paced ? "1" : "";
            r.paced = paced;
            const double rr = e->rate > 0 ? e->rate : 9.142857e6;
            double s = std::min(want, maxSamples / rr);
            if (sized > 0 && attempt == 0 && !paced && sized < s) { s = sized; firstShort = true; }   // an unexpected failure at it runs the mode again on the plain ladder
            sized = 0;
            if (li == 0 && attempt == 0 && !paced && !knownClean && s * rr > kFirstSamples) { s = kFirstSamples / rr; firstShort = true; }
            if (!paced && want > secs && s <= r.secs + 0.5) continue;   // no longer run possible
            r.secs = s;
            char rs[64], ss[64], sn[32];
            snprintf(rs, sizeof rs, "%.4f", e->rate); snprintf(ss, sizeof ss, "%.3f", s); snprintf(sn, sizeof sn, "%.2f", snrDb);
            EnvSet genEnv = envOf(pace, t0);
            genEnv.push_back({"QA_NOTX", "1"});   // the transmitter: txRun
            const ChildResult g = child({self, "--gen", e->id, rs, ss, sn, dir}, 600, 900, genEnv);
            {   // the wall-clock starts of the test signal and of the transmitter's file (JS8 needs them: see runChild)
                const size_t p0 = g.out.find("T0 ");
                if (p0 != std::string::npos && (p0 == 0 || g.out[p0 - 1] == '\n')) t0 = std::to_string(atof(g.out.c_str() + p0 + 3));
                const size_t p1 = g.out.find("TXT0 ");
                txT0 = p1 == std::string::npos ? "" : std::to_string(atof(g.out.c_str() + p1 + 5));
            }
            if (g.out.find("NOGEN") != std::string::npos) {
                r.gen = false; r.note = "no test signal"; done = true;
                const size_t tp = g.out.find("TXRATE ");
                if (tp != std::string::npos) r.txRate = atof(g.out.c_str() + tp + 7);
                const size_t np = g.out.find("NOISERATE ");
                if (np != std::string::npos) {   // noise alone through the engine
                    const double nr = atof(g.out.c_str() + np + 10);
                    char nrs[64], nss[64];
                    snprintf(nrs, sizeof nrs, "%.4f", nr); snprintf(nss, sizeof nss, "%.3f", s);
                    const ChildResult cr = child({self, "--run", e->id, nrs, nss, dir + "/noise.ci16", "noise"}, std::max(300.0, s * 20), std::max(600.0, s * 30), envOf(pace, t0));
                    const size_t jq = cr.out.rfind('{');
                    CondRes& cc = r.c[4];
                    if (cr.out.find("HANG ") != std::string::npos || cr.timedOut) cc.verdict = "HANG";
                    else if (cr.status != 0 || jq == std::string::npos) cc.verdict = cr.out.find("STARTFAIL") != std::string::npos ? "NOSTART" : "CRASH(" + std::to_string(cr.status) + ")";
                    else { const std::string j = cr.out.substr(jq); cc.good = (uint64_t)jnum(j, "good"); r.life = jstrv(j, "life"); cc.verdict = cc.good == 0 ? "pass" : "FALSE"; }
                    r.note = "no test signal (noise only)";
                }
                break;
            }
            const size_t rp = g.out.find("RATE ");
            if (g.status != 0 || rp == std::string::npos) { r.note = g.timedOut ? "generator hang" : "generator failed (" + std::to_string(g.status) + ")"; r.c[0].verdict = "FAIL"; done = true; break; }
            double psig = 0, obw = 0, active = 0; unsigned long long clip = 0;
            sscanf(g.out.c_str() + rp, "RATE %lf PSIG %lf OBW %lf ACTIVE %lf CLIP %llu", &actual, &psig, &obw, &active, &clip);
            r.rate = actual; r.obw = obw; r.active = active;
            genOk = true;
            if (getenv("QA_SWEEP_VERBOSE")) say(strf("  signal: rate %.0f psig %.4g obw %.0f Hz active %.3f\n", actual, psig, obw, active));
            if (psig <= 0) r.note = "generator sends silence";
            snprintf(rs, sizeof rs, "%.4f", actual);
            // silence: what the receiver saves with nothing to decode (read as fast as it goes, also on the real-time try). Only a clean run
            // with no checked block reads it (byRes, m()), so it runs only then: one child less per try for every mode that decodes blocks
            // (docs/CI-FAST.md (4.7)); QA_T0 is not changed between the generator and here, as before
            auto silence = [&]() {
                const ChildResult zr = child({self, "--run", e->id, rs, ss, dir + "/zero.ci16", "zero"}, std::max(300.0, s * 20), std::max(600.0, s * 30), envOf("", t0));
                const size_t jp = zr.out.rfind('{');
                r.resZero = jp == std::string::npos ? 0 : (uint64_t)jnum(zr.out.substr(jp), "res");
            };
            r.resZero = 0;
            const double cpuLim = std::max(300.0, s * 20), wallLim = std::max(600.0, s * 30);
            auto take = [&](int c, const ChildResult& cr) {   // what a child printed, into its condition
                CondRes& cc = r.c[c];
                const size_t jp = cr.out.rfind('{');
                if (cr.out.find("HANG ") != std::string::npos || cr.timedOut) { cc.verdict = "HANG"; return; }
                if (cr.status != 0 || jp == std::string::npos) { cc.verdict = cr.out.find("STARTFAIL") != std::string::npos ? "NOSTART" : "CRASH(" + std::to_string(cr.status) + ")"; return; }
                const std::string j = cr.out.substr(jp);
                cc.good = (uint64_t)jnum(j, "good"); cc.bad = (uint64_t)jnum(j, "bad"); cc.locked = jnum(j, "locked") > 0; cc.first = jnum(j, "first", -1); cc.proc = jnum(j, "processed"); cc.res = (uint64_t)jnum(j, "res");
                if (c == 0) { r.cost = jnum(j, "cost"); r.life = jstrv(j, "life"); }
            };
            const ChildResult clean = child({self, "--run", e->id, rs, ss, dir + "/clean.ci16", kConds[0]}, cpuLim, wallLim, envOf(pace, t0));
            take(0, clean);
            { const size_t hp = clean.out.find("HANG "); if (hp != std::string::npos) r.life = "hang: " + clean.out.substr(hp + 5, clean.out.find('\n', hp) - hp - 5); }
            if (r.c[0].good == 0) silence();
            r.byRes = r.c[0].good == 0 && r.c[0].res > r.resZero + 16;
            // Whether this length will do depends on the clean run alone, so it is settled before the other conditions run: they used to run at
            // every length and were thrown away with it.
            // a clean run with only a few blocks is too short to judge the other conditions by: the next length (unless this was the last)
            // (a lock with a few blocks is not enough either: PMR446's calls end after its 3 s, so +-2 kHz was judged on calls cut by the file end)
            // or one whose first block came late (in the last quarter of the signal): an offset or noise delays the lock and the other conditions
            // fail by time, not by the condition (Inmarsat: the first SU at 7.6 s of 8 s clean, 9.4 s with the offset)
            // (a wideband file that is already as long as it may be: no longer one comes, and the real-time try would read the same samples again)
            const bool few = !r.byRes && r.c[0].good > 0 && (r.c[0].good < 8 || r.c[0].first > 0.75 * s) && li + 2 < lens.size() && maxSamples / rr > s + 0.5;
            // a lock without a block in a 3 s file may only be a track that has not reached its minimum length (the satellite carrier trackers want 2.5 s of line): the 8 s try
            const bool lockShort = !r.byRes && r.c[0].good == 0 && r.c[0].locked && r.secs < 7.5 && li + 2 < lens.size() && maxSamples / rr >= 7.5;
            // a mode that must decode: a lock without a checked block does not end the tries while a longer one is left
            const bool lockNoDecode = needsDecode(e->id, e->stdMode) && r.c[0].good == 0 && r.c[0].locked && li + 2 < lens.size() && maxSamples / rr > s + 0.5;
            if (((r.c[0].good > 0 && !few) || r.byRes || (r.c[0].locked && r.c[0].good == 0) || r.c[0].verdict != "-") && !lockShort && !lockNoDecode) done = true;   // a lock alone ends it only for a mode that counts no blocks
            // some blocks, but too few or too late: long enough for 12 of them (8 are needed), with the first in the first half
            if (few && !lockNoDecode && r.c[0].first >= 0) sized = std::max({s * 1.5, r.c[0].first + 12.0 * (s - r.c[0].first) / (double)r.c[0].good, 2.0 * r.c[0].first});
            if (!done && !paced) { for (auto& c : r.c) c = CondRes(); continue; }   // the next try starts afresh
            // The other conditions side by side, on the two processors the test has (PROCESSORS 2): as many at once as the clean run left room
            // for. One that keeps its processors busy runs alone or in twos; a real-time try mostly waits for its samples.
            const double load = clean.wall > 0 ? std::max(0.05, clean.cpu / clean.wall) : 2.0;
            const int width = std::max(1, std::min(6, (int)(2.0 / load)));
            JobPool pool;
            double newRate = 0; std::string newT0;
            const std::string rateDir = dir + "/rate";
            if (r.m(0) > 0 || r.c[0].locked) {   // else nothing in the clean run: the others say nothing more
                for (int c = 1; c < kCRate; c++)
                    pool.add([&, c] { take(c, child({self, "--run", e->id, rs, ss, dir + "/" + kConds[c] + ".ci16", kConds[c]}, cpuLim, wallLim, envOf(pace, t0))); });
                pool.add([&] {   // a non-default sample rate: the generator again at 1.37 x the rate, the radio's own noise over the whole new band
                    std::filesystem::create_directories(rateDir);
                    char rq[64]; snprintf(rq, sizeof rq, "%.4f", actual * kRateMul);
                    EnvSet env2 = envOf(pace, t0);
                    env2.push_back({"QA_NOTX", "1"});
                    const ChildResult g2 = child({self, "--gen", e->id, rq, ss, sn, rateDir}, 600, 900, env2);
                    const size_t rp2 = g2.out.find("RATE ");
                    if (g2.status != 0 || rp2 == std::string::npos) { r.c[kCRate].verdict = g2.timedOut ? "HANG" : "NOGEN2"; return; }
                    newRate = atof(g2.out.c_str() + rp2 + 5);
                    if (newRate <= 0) return;
                    const size_t p0 = g2.out.find("T0 ");
                    newT0 = (p0 != std::string::npos && (p0 == 0 || g2.out[p0 - 1] == '\n')) ? std::to_string(atof(g2.out.c_str() + p0 + 3)) : "";
                    for (int c = kCRate; c < kNC; c++)   // the clean file of the new rate, +2 kHz / +50 ppm, noise only
                        pool.add([&, c] {
                            char rsc[64]; snprintf(rsc, sizeof rsc, "%.4f", newRate);
                            take(c, child({self, "--run", e->id, rsc, ss, rateDir + "/" + (c == kCRate ? "clean" : c == 6 ? "pos" : "noise") + ".ci16", kConds[c]}, cpuLim, wallLim, envOf(pace, newT0.empty() ? t0 : newT0)));
                        });
                });
            }
            pool.add(txRun);
            pool.run(width);
            { std::error_code ec2; std::filesystem::remove_all(rateDir, ec2); }
        }
        if (!txDone) txRun();   // no test signal, or nothing decoded: the transmitter alone
        for (const char* c : kConds) std::filesystem::remove(dir + "/" + c + ".ci16");
        for (const char* c : {"zero", "tx", "txzero"}) std::filesystem::remove(dir + "/" + std::string(c) + ".ci16");
        // verdicts
        if (r.gen && r.c[0].verdict == "-") {
            const bool blocks = r.m(0) > 0;
            for (int c = 0; c < kNC; c++) {
                CondRes& cc = r.c[c];
                if (cc.verdict != "-") continue;
                // noise: a decoded block is a false decode; a mode that only locks (audio, spectrum tools) may well lock on noise: shown, not a failure
                if (isNoiseCond(c)) cc.verdict = blocks ? (r.m(c) == 0 ? "pass" : "FALSE") : (cc.locked ? "lock" : "pass");
                else if (c > 0 && !blocks && !r.c[0].locked) cc.verdict = "-";
                else if (blocks) cc.verdict = r.m(c) > 0 ? (c > 0 && r.m(c) * 2 < r.m(0) ? "weak" : "pass") : "FAIL";
                else cc.verdict = cc.locked && !needsDecode(r.id, r.stdMode) ? "lock" : "FAIL";   // a mode that must decode fails on a lock alone
            }
            if (!blocks && (!r.c[0].locked || needsDecode(r.id, r.stdMode))) r.c[0].verdict = "FAIL";
        }
        if (!r.gen) {
            const std::string& v = r.c[4].verdict;
            if ((v == "FALSE" || v == "HANG" || v == "NOSTART" || v.rfind("CRASH", 0) == 0) && !knownWhy(r.id, "noise")) r.unexpected.push_back("noise " + v);
        }
        if (r.gen && r.life != "ok" && r.life != "-") r.unexpected.push_back("lifecycle: " + r.life);
        if (r.gen) for (int c = 0; c < kNC; c++) {
            const std::string& v = r.c[c].verdict;
            const bool bad = v == "FAIL" || v == "FALSE" || v == "HANG" || v == "NOGEN2" || v == "NOSTART" || v.rfind("CRASH", 0) == 0;
            const char* why = knownWhy(r.id, kConds[c]);
            if (!why && c == 6) why = knownWhy(r.id, "pos");     // the variants at the new rate share their parent's known failure
            if (!why && c == 7) why = knownWhy(r.id, "noise");
            if (!why && c > kCRate) why = knownWhy(r.id, "rate");   // and a failure of the new rate itself
            if (bad && !why) r.unexpected.push_back(std::string(kConds[c]) + " " + v);
            if (!bad && why && v != "-" && strict && c <= kCRate) r.unexpected.push_back(std::string(kConds[c]) + " passes now: drop it from qa_known.inc");
        }
        {
            const std::string& v = r.tx.verdict;
            const bool bad = v == "FAIL" || v == "HANG" || v == "NOSTART" || v.rfind("CRASH", 0) == 0;
            const char* why = knownWhy(r.id, "tx");
            if (bad && !why) r.unexpected.push_back("tx " + v);
            if (!bad && why && v != "-" && strict) r.unexpected.push_back("tx passes now: drop it from qa_known.inc");
        }
        if (firstShort && !r.unexpected.empty()) {   // the short first signal was not enough: the whole mode again at its full length
            say(strf("(%zu unexpected at %.2f s: again at the full length) ", r.unexpected.size(), r.secs));
            continue;
        }
        say(strf("%s %s %s %s %s rate %s %s %s tx %s cpu %.4f %s%s\n", r.c[0].verdict.c_str(), r.c[1].verdict.c_str(), r.c[2].verdict.c_str(), r.c[3].verdict.c_str(), r.c[4].verdict.c_str(), r.c[5].verdict.c_str(), r.c[6].verdict.c_str(), r.c[7].verdict.c_str(), r.tx.verdict.c_str(), r.cost,
                r.note.c_str(), r.unexpected.empty() ? "" : "  <-- UNEXPECTED"));
        if (const char* tl = getenv("QA_TIMING_LOG")) {   // CI: wall seconds per mode, to find where a shard's time goes (docs/CI-FAST.md (4.7))
            std::lock_guard<std::mutex> lk(timingMu);
            if (FILE* f = fopen(tl, "a")) {
                fprintf(f, "%s\t%.1f\t%d\t%.1f\t%d\t%s\n", r.id.c_str(), std::chrono::duration<double>(Clock::now() - modeT0).count(), tries, r.secs,
                        r.paced ? 1 : 0, r.c[0].verdict.c_str());
                fclose(f);
            }
        }
        rows[mi] = r;
        break;
        }
        { std::error_code ec2; std::filesystem::remove_all(dir, ec2); }
        order.end(mi);
    };
    std::atomic<size_t> next{0};
    auto work = [&] { for (size_t mi; (mi = next++) < sel.size();) runMode(mi); };
    std::vector<std::thread> side;
    for (int i = 1; i < jobs; i++) side.emplace_back(work);
    work();
    for (auto& t : side) t.join();
    int unexpected = 0;
    for (const Row& r : rows) unexpected += (int)r.unexpected.size();
    std::error_code ec;
    std::filesystem::remove_all(tmpDir, ec);
    printf("\n%-16s %4s %9s %6s | %-6s %-6s %-6s %-6s %-6s %-6s %-6s %-6s %-6s | %8s %9s %s\n", "mode", "std", "rate Msps", "secs", "clean", "pos", "neg", "snr", "noise", "rate", "rpos", "rnoise", "tx", "cpu", "clean blk", "notes");
    for (auto& r : rows) {
        printf("%-16s %4d %9.4g %6.1f | %-6s %-6s %-6s %-6s %-6s %-6s %-6s %-6s %-6s | %8.4f %9llu %s%s", r.id.c_str(), r.stdMode, r.rate / 1e6, r.secs, r.c[0].verdict.c_str(), r.c[1].verdict.c_str(), r.c[2].verdict.c_str(),
               r.c[3].verdict.c_str(), r.c[4].verdict.c_str(), r.c[5].verdict.c_str(), r.c[6].verdict.c_str(), r.c[7].verdict.c_str(), r.tx.verdict.c_str(), r.cost, (unsigned long long)r.m(0), ((r.byRes ? "(saved bytes) " : "") + std::string(r.paced ? "(real time) " : "") + r.note).c_str(), r.life != "ok" && r.life != "-" ? (" life:" + r.life).c_str() : "");
        for (auto& u : r.unexpected) printf("  [UNEXPECTED %s]", u.c_str());
        printf("\n");
    }
    if (!outPrefix.empty()) {
        if (FILE* f = fopen((outPrefix + ".tsv").c_str(), "w")) {
            fprintf(f, "id\tname\tstd\trate\tsecs\tobw\tactive\tcpu\tlife\tnote");
            for (const char* c : kConds) fprintf(f, "\t%s\t%s_good\t%s_bad\t%s_first", c, c, c, c);
            fprintf(f, "\ttx\ttx_rate\tunexpected\n");
            for (auto& r : rows) {
                fprintf(f, "%s\t%s\t%d\t%.0f\t%.2f\t%.0f\t%.3f\t%.6f\t%s\t%s", r.id.c_str(), md(r.name).c_str(), r.stdMode, r.rate, r.secs, r.obw, r.active, r.cost, r.life.c_str(), r.note.c_str());
                for (auto& c : r.c) fprintf(f, "\t%s\t%llu\t%llu\t%.2f", c.verdict.c_str(), (unsigned long long)(r.byRes ? c.res : c.good), (unsigned long long)c.bad, c.first);
                std::string u; for (auto& x : r.unexpected) u += (u.empty() ? "" : "; ") + x;
                fprintf(f, "\t%s\t%.0f\t%s\n", r.tx.verdict.c_str(), r.txRate, u.c_str());
            }
            fclose(f);
        }
    }
    printf("%zu modes, %d unexpected failures\n", rows.size(), unexpected);
    return unexpected ? 1 : 0;
}
