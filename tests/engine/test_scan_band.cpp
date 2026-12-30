// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The channel scan over a whole UHF band on a simulated radio: strong and weak DVB-T and DVB-T2, channels beside strong neighbours, a mode that
// both standards have, a service without a name, signals that are no television, and empty channels. Every television channel must be found
// with its standard and its service, and nothing else. It prints how long the scan took.
// The radio works like a HackRF: blocks of 131072 samples in real time, and a retune changes the samples from that moment on, so the block
// that is under way still starts with the old channel.
// Short bands follow, with what real radios do: they are unplugged (for good, or for a moment), their link delays every sample, they have a
// DC spike; a network name that comes late; an ATSC scan with bare carriers; and a scan that is cancelled. An argument runs only the cases whose name starts with it.
#include "dect2/atsc/atsc_gen.h"
#include "dect2/dsp/exact_resampler.h"
#include "dect2/dvbt/dvbt_gen.h"
#include "dect2/engine/scanner.h"
#include "dect2/source/source.h"
#include "dect2/t2/t2gen.h"
#include "dect2/tv/ts.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <limits>
#include <mutex>
#include <random>
#include <set>
#include <string>
#include <thread>
#include <vector>

using namespace dect2;
using Clock = std::chrono::steady_clock;
using B = std::vector<uint8_t>;

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

static constexpr double kRate = 10e6, kNative = 64e6 / 7;

// ---- the transport stream: one loop of `len` packets that can be repeated without a continuity error. PAT and PMT come 16 times in a loop
// (about every 70 ms), the name table and the network table once (about every second, as real multiplexes send them)
static B section(int tid, int ext, const B& body) {
    B s = {(uint8_t)tid, 0, 0, (uint8_t)(ext >> 8), (uint8_t)ext, 0xC1, 0, 0};
    s.insert(s.end(), body.begin(), body.end());
    const int len = (int)s.size() - 3 + 4;
    s[1] = (uint8_t)(0xB0 | len >> 8); s[2] = (uint8_t)len;
    const uint32_t c = mpegCrc32(s.data(), (int)s.size());
    for (int k = 24; k >= 0; k -= 8) s.push_back((uint8_t)(c >> k));
    return s;
}
// name "-": the name table never comes. namesOften: it comes as often as the PMT, long before the network table
static std::function<void(uint8_t*)> stream(int id, const std::string& name, bool network, unsigned len, bool namesOften = false) {
    B d;
    if (!name.empty()) { d = {0x48, (uint8_t)(3 + name.size()), 1, 0, (uint8_t)name.size()}; d.insert(d.end(), name.begin(), name.end()); }
    B sdt = {0x00, 0x09, 0xFF, 0, (uint8_t)id, 0xFC, 0x80, (uint8_t)d.size()};
    sdt.insert(sdt.end(), d.begin(), d.end());
    const std::string net = "Net";
    B nit = {0xF0, (uint8_t)(2 + net.size()), 0x40, (uint8_t)net.size()};
    nit.insert(nit.end(), net.begin(), net.end());
    nit.insert(nit.end(), {0xF0, 0x00});
    const B other = section(0x72, 0, B(20, 0xFF));   // stuffing sections keep the continuity counters of the two rare tables running
    struct Slot { int pid; B first, rest; };
    std::vector<Slot> slot(4);
    const B pat = section(0x00, id, {0, (uint8_t)id, 0xE1, 0x00}), pmt = section(0x02, id, {0xE1, 0x01, 0xF0, 0x00, 0x1B, 0xE1, 0x01, 0xF0, 0x00});
    slot[0] = {0x000, pat, pat};
    slot[1] = {0x100, pmt, pmt};
    slot[2] = {0x011, name == "-" ? other : section(0x42, id, sdt), other};
    slot[3] = {0x010, network ? section(0x40, 9, nit) : other, other};
    auto n = std::make_shared<unsigned>(0);
    return [=](uint8_t* p) {
        const unsigned i = (*n)++ % len, step = len / 16, k = i / step, at = i % step;
        std::fill(p, p + 188, (uint8_t)0xFF);
        p[0] = 0x47; p[1] = 0x1F; p[2] = 0xFF; p[3] = 0x10;
        if (at >= 4 || k >= 16) return;
        const Slot& s = slot[at];
        const B& x = k == 7 || (namesOften && at == 2) ? s.first : s.rest;
        p[1] = (uint8_t)(0x40 | s.pid >> 8); p[2] = (uint8_t)s.pid; p[3] = (uint8_t)(0x10 | k); p[4] = 0;
        std::copy(x.begin(), x.end(), p + 5);
    };
}

// ---- the signals: one loop of each at the radio's rate, eight bits a part. The edges have sixteen: a guard interval is a copy to the
// sample here, so its rounding is a copy too, and spreads over the neighbour's whole capture: 8 bits put a signal of the same standard into the
// empty channel beside a strong one
struct Wave {
    std::vector<int8_t> own;              // the channel itself
    std::vector<int16_t> above, below;    // what of it reaches into a capture 8 MHz lower / higher
};
template <class T> constexpr float kScale = sizeof(T) == 1 ? 32.0f : 8192.0f;
template <class T> static std::vector<T> pack(const std::vector<cf32>& x) {
    const long top = std::numeric_limits<T>::max();
    std::vector<T> o(x.size() * 2);
    for (size_t i = 0; i < x.size(); i++) {
        o[2 * i] = (T)std::clamp(std::lround(x[i].real() * kScale<T>), -top, top);
        o[2 * i + 1] = (T)std::clamp(std::lround(x[i].imag() * kScale<T>), -top, top);
    }
    return o;
}
// the part of x between lo and hi (Hz), shifted by `shift`
static std::vector<cf32> band(const cf32* x, size_t n, double lo, double hi, double shift) {
    const int T = 255;
    std::vector<cf32> h(T), y(n - T);
    for (int i = 0; i < T; i++) {
        const double t = i - T / 2, w = 0.42 + 0.5 * std::cos(2 * M_PI * t / T) + 0.08 * std::cos(4 * M_PI * t / T), bw = (hi - lo) / kRate;
        h[(size_t)i] = cf32(w * (t == 0 ? bw : std::sin(M_PI * bw * t) / (M_PI * t)) * std::polar(1.0, 2 * M_PI * (lo + hi) / 2 / kRate * t));
    }
    for (size_t o = 0; o < y.size(); o++) {
        cf32 s(0, 0);
        for (int i = 0; i < T; i++) s += x[o + (size_t)i] * h[(size_t)(T - 1 - i)];
        y[o] = s * cf32(std::polar(1.0, 2 * M_PI * std::fmod(shift / kRate * (double)o, 1.0)));
    }
    return y;
}
static Wave edges(const std::vector<cf32>& x, std::vector<int8_t> own) {
    Wave w;
    w.own = std::move(own);
    const size_t n = std::min<size_t>(x.size(), 1000000);
    w.above = pack<int16_t>(band(x.data(), n, -3.9e6, -3.05e6, 8e6));
    w.below = pack<int16_t>(band(x.data(), n, 3.05e6, 3.9e6, -8e6));
    return w;
}
static Wave wave(std::vector<cf32> x) {   // x: one loop at the radio's rate
    double p = 0;
    for (const cf32& v : x) p += std::norm(v);
    const float k = (float)(1 / std::sqrt(p / (double)x.size()));
    for (cf32& v : x) v *= k;
    return edges(x, pack<int8_t>(x));
}
// the second of two loops: the first one fills the interleavers and the resampler
template <class G> static Wave looped(G&& next, size_t nativeLen) {
    ExactResampler r;
    if (!r.configure(kNative, kRate)) { printf("no resampler\n"); exit(1); }
    const size_t n = (size_t)std::llround((double)nativeLen * kRate / kNative);
    std::vector<cf32> s, y, head;
    std::vector<int8_t> own;
    own.reserve(2 * n);
    float k = 0;
    for (size_t at = 0; own.size() < 2 * n;) {
        s.clear(); next(s);
        y.clear(); r.process(s.data(), s.size(), y);
        if (at + y.size() > n) {
            if (k == 0) { double p = 0; for (const cf32& v : y) p += std::norm(v); k = (float)(1 / std::sqrt(p / (double)y.size())); }
            const size_t skip = at < n ? n - at : 0, take = std::min(y.size() - skip, n - own.size() / 2);
            std::vector<cf32> part(y.begin() + (long)skip, y.begin() + (long)(skip + take));
            for (cf32& v : part) v *= k;
            if (head.size() < 1000000) head.insert(head.end(), part.begin(), part.end());
            const std::vector<int8_t> q = pack<int8_t>(part);
            own.insert(own.end(), q.begin(), q.end());
        }
        at += y.size();
    }
    return edges(head, std::move(own));
}
static Wave terrestrial(int guard, bool qam64, int id, const std::string& name, bool network, bool namesOften = false) {
    dvbt::Params p; p.mode = dvbt::k8K; p.guard = guard; p.mod = qam64 ? dvbt::k64Qam : 0; p.crHp = p.crLp = qam64 ? dvbt::kR23 : 0;
    dvbt::Generator g(p, stream(id, name, network, qam64 ? 16128 : 4032, namesOften));   // packets in four super-frames
    return looped([&](std::vector<cf32>& s) { g.nextSymbol(s); }, 4 * 272 * (size_t)(8192 + (8192 >> (5 - guard))));
}
static Wave second(bool k32, int mod, int id, const std::string& name) {
    TxParams p;
    p.s2field1 = k32 ? 5 : 1; p.giIdx = k32 ? 2 : 0; p.ext = k32; p.pp = k32 ? 1 : 3; p.dataSymbols = k32 ? 40 : 120;
    p.payload = true; p.plpMod = mod; p.plpCod = mod ? 2 : 0; p.plpTi = 1;
    const T2Generator probe(p);
    const int frames = (int)std::lround(1.1 * kNative / (double)probe.frameLength());
    const double sec = frames * (double)probe.frameLength() / kNative;
    p.tsSource = stream(id, name, true, (unsigned)(probe.tsBitrate(kNative) / 1504 * sec));
    T2Generator g(p);
    return looped([&](std::vector<cf32>& s) { g.nextFrame(s); }, (size_t)frames * g.frameLength());
}
static constexpr double kAtscRate = 8e6;   // the rate of an ATSC scan
static Wave eightVsb(int id, const std::string& name) {
    const int fields = 42;
    const size_t n = (size_t)std::llround(fields * 313 * 832 / atsc::kSymbolRate * kAtscRate);
    atsc::Generator g(stream(id, name, false, 312 * fields), atsc::ChannelConfig(), kAtscRate);
    std::vector<cf32> x;
    g.generate(2 * n, x);   // the second loop, as above
    return wave(std::vector<cf32>(x.begin() + (long)n, x.begin() + (long)(2 * n)));
}
static Wave plain(double widthHz, bool carrier, double cycles = 0.031) {   // not television: a mobile network's flat signal, or one carrier
    std::mt19937 g(3);
    std::normal_distribution<float> d(0, 1);
    std::vector<cf32> x(2000000);
    for (size_t i = 0; i < x.size(); i++) x[i] = carrier ? cf32(std::polar(1.0, 2 * M_PI * cycles * (double)i)) : cf32(d(g), d(g));
    return wave(carrier ? x : band(x.data(), x.size(), -widthHz / 2, widthHz / 2, 0));
}

struct Station { double mhz; const Wave* w; double snrDb; const char* std; std::string service; const char* what; };   // std null: no television

static std::vector<Station> stations;
static std::vector<cf32> noiseTab;

// What the simulated radio does besides receiving
static struct Rig {
    double delay = 0;                   // seconds from the antenna to the program (a network link)
    float dc = 0;                       // the DC spike, against a full scale of 1
    double rate = kRate;                // what the scan has to ask for
    bool native = false;                // as the native drivers: a retune while the radio is away is accepted, and the radio opens itself again
    std::atomic<bool> away{false};      // unplugged
    double lateStart = 0;               // seconds the first blocks after a reopening come late (a busy computer), while the radio is away or was
    std::atomic<int> starts{0};
    std::atomic<bool> burst{false};     // `brief` is on the air
} rig;

static std::vector<Station> brief;      // set before the scan starts

class BandRadio : public IqSource {
public:
    ~BandRadio() override { stop(); }
    bool start(const TuneSettings& s, IqRing& ring, std::string& err) override {
        if (rig.away) { err = "the simulated radio is not there"; return false; }
        std::lock_guard<std::mutex> lk(mu_);
        rate_ = s.sampleRate;
        if (std::fabs(rate_ - rig.rate) > 1) { printf("FAIL: the scan asks for %.3f Msps\n", rate_ / 1e6); fails++; }
        moves_.assign(1, {-1e9, s.centerHz});
        t0_ = Clock::now();
        run_ = true;
        late_ = rig.starts++ ? rig.lateStart : 0;
        th_ = std::thread([this, &ring] { loop(ring); });
        return true;
    }
    void stop() override { run_ = false; if (th_.joinable()) th_.join(); }
    bool retune(const TuneSettings& s, std::string& err) override {
        std::this_thread::sleep_for(std::chrono::microseconds(500));   // the USB command
        if (rig.away && !rig.native) { err = "the simulated radio is not there"; return false; }
        std::lock_guard<std::mutex> lk(mu_);
        if (moves_.back().second != s.centerHz) moves_.push_back({std::chrono::duration<double>(Clock::now() - t0_).count(), s.centerHz});
        return true;
    }
    double sampleRate() const override { return rate_; }
    bool realtimeHardware() const override { return true; }
private:
    template <class T> static void add(std::vector<cf32>& b, size_t from, size_t to, const std::vector<T>& w, double at, double amp, double cfo, double rate) {
        const size_t n = w.size() / 2;
        size_t p = ((size_t)at + from) % n;
        cf32 ph(std::polar(amp / kScale<T>, 2 * M_PI * std::fmod(cfo / rate * (at + (double)from), 1.0)));
        const cf32 st(std::polar(1.0, 2 * M_PI * cfo / rate));
        for (size_t i = from; i < to; i++) { b[i] += ph * cf32(w[2 * p], w[2 * p + 1]); ph *= st; if (++p == n) p = 0; }
    }
    void loop(IqRing& ring) {
        const size_t N = 131072;
        const double noiseRms = 0.004;   // -48 dBFS over the whole capture
        std::vector<cf32> b(N);
        std::mt19937 g(11);
        for (uint64_t k = 0; run_; k++) {
            const double start = (double)(k * N), end = start + (double)N;
            std::this_thread::sleep_until(t0_ + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(end / rate_ + rig.delay + (end / rate_ < 0.4 ? late_ : 0))));
            std::vector<std::pair<double, double>> mv;
            { std::lock_guard<std::mutex> lk(mu_); mv = moves_; if (moves_.size() > 64) moves_.erase(moves_.begin(), moves_.end() - 32); }
            size_t o = g() % (noiseTab.size() - N);
            for (size_t i = 0; i < N; i++) b[i] = noiseTab[o + i] * (float)noiseRms + rig.dc;
            for (size_t m = 0; m < mv.size(); m++) {
                const double a = mv[m].first * rate_ - start, z = m + 1 < mv.size() ? mv[m + 1].first * rate_ - start : 1e18;
                const size_t from = (size_t)std::clamp(a, 0.0, (double)N), to = (size_t)std::clamp(z, 0.0, (double)N);
                if (from >= to) continue;
                std::vector<Station> on = stations;
                if (rig.burst) on.insert(on.end(), brief.begin(), brief.end());
                for (const Station& s : on) {
                    const double off = s.mhz - mv[m].second / 1e6, amp = noiseRms * std::sqrt(std::pow(10, s.snrDb / 10) * 7.61e6 / rate_);
                    const double cfo = 1.5e-6 * s.mhz * 1e6;   // the radio's crystal
                    if (std::fabs(off) < 0.01) add(b, from, to, s.w->own, start, amp, cfo, rate_);
                    else if (std::fabs(off - 8) < 0.01) add(b, from, to, s.w->above, start, amp, cfo, rate_);
                    else if (std::fabs(off + 8) < 0.01) add(b, from, to, s.w->below, start, amp, cfo, rate_);
                }
            }
            if (!rig.away) ring.write(b.data(), N);
        }
    }
    double rate_ = kRate, late_ = 0;
    std::mutex mu_;
    std::vector<std::pair<double, double>> moves_;   // from when (seconds) the radio is on which frequency
    Clock::time_point t0_;
    std::atomic<bool> run_{false};
    std::thread th_;
};

// ---- the whole band
static void wholeBand(const Wave& t64, const Wave& tq) {
    const Wave tn = terrestrial(dvbt::kGi8, true, 3, "", false);
    const Wave u64 = second(true, 2, 4, "Delta"), uq = second(true, 0, 5, "Echo"), us = second(false, 0, 6, "Foxtrot");
    const Wave lte = plain(4.5e6, false), cw = plain(0, true);
    stations = {
        {482, &t64, 28, "DVB-T", "Alpha", "strong"},
        {490, &u64, 28, "DVB-T2", "Delta", "strong, beside it"},
        {514, &tq, 6, "DVB-T", "Bravo", "weak"},
        {530, &uq, 4, "DVB-T2", "Echo", "weak"},
        {546, &us, 25, "DVB-T2", "Foxtrot", "8K 1/32, also a DVB-T mode"},
        {562, &t64, 36, "DVB-T", "Alpha", "very strong"},
        {570, &u64, 22, "DVB-T2", "Delta", "between two very strong ones"},
        {578, &t64, 36, "DVB-T", "Alpha", "very strong"},
        {602, &tq, 4.5, "DVB-T", "Bravo", "near the limit"},
        {618, &lte, 25, nullptr, "", "a mobile network"},
        {634, &cw, 25, nullptr, "", "a carrier"},
        {650, &tn, 24, "DVB-T", "service 3", "a service without a name, no network table"},
        {666, &us, 5, "DVB-T2", "Foxtrot", "weak, 8K 1/32"},
        {674, &uq, 2.5, "DVB-T2", "Echo", "near the limit"},
        {690, &t64, 19, "DVB-T", "Alpha", "64-QAM near the limit"},
    };
    DeviceInfo dev; dev.kind = DeviceInfo::HackRF; dev.name = "simulated HackRF";
    ScanConfig cfg; cfg.startMHz = 474; cfg.stopMHz = 690;   // channels 21 to 48, all other settings as the scan tab has them
    {
        Scanner s;
        std::string err;
        const auto t0 = Clock::now();
        auto sec = [&] { return std::chrono::duration<double>(Clock::now() - t0).count(); };
        CHECK(s.start(dev, cfg, err), "the scan does not start: %s", err.c_str());
        double lastFound = 0;
        size_t had = 0;
        std::set<double> falseNames;
        while (s.progress().running && sec() < 400) {
            size_t n = 0;
            for (const ScanResult& r : s.results()) n += r.t2;
            if (n != had) { had = n; lastFound = sec(); }
            for (const ScanRow& w : s.rows()) {   // what the user sees while the scan runs
                const double f = w.result.freqMHz;
                // the short mode of Foxtrot may be called DVB-T first: only the visit can tell
                if (w.state == ScanState::Named && std::none_of(stations.begin(), stations.end(), [&](const Station& x) { return x.std && std::fabs(x.mhz - f) < 0.01 && (w.result.standard == x.std || x.service == "Foxtrot"); })) falseNames.insert(f);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        const double took = sec();
        CHECK(s.progress().phase == "finished", "the scan ends with \"%s\"", s.progress().phase.c_str());
        const auto res = s.results();
        CHECK(res.size() == 28, "%zu results for 28 channels", res.size());
        int found = 0, wanted = 0;
        for (const ScanResult& r : res) {
            const Station* st = nullptr;
            for (const Station& x : stations) if (std::fabs(x.mhz - r.freqMHz) < 0.01) st = &x;
            const std::string sv = r.services.empty() ? "" : r.services[0];
            const bool ok = st && st->std && r.t2 && r.standard == st->std && sv.rfind(st->service, 0) == 0;
            wanted += st && st->std;
            found += ok;
            if (st || r.t2 || r.note != "empty") printf("  %.0f MHz %-7s %4.1f dB, %-44s -> %-7s snr %4.1f  %s | %s\n", r.freqMHz, st && st->std ? st->std : "-", st ? st->snrDb : 0, st ? st->what : "empty", r.t2 ? r.standard.c_str() : "-", r.snrDb, sv.c_str(), r.note.c_str());
            if (st && st->std) CHECK(ok, "%.0f MHz (%s, %s) is not found as it is", r.freqMHz, st->std, st->what);
            CHECK(!falseNames.count(r.freqMHz), "%.0f MHz got the name of a standard it does not have", r.freqMHz);
            if (!st || !st->std) {
                CHECK(!r.t2 && !r.seen, "%.0f MHz has no television, but the scan lists it", r.freqMHz);
            }
        }
        for (size_t i = 1; i < res.size(); i++) CHECK(res[i - 1].freqMHz < res[i].freqMHz, "the results are not in the order of frequency");
        CHECK(took < 90, "the scan of the band took %.0f s", took);   // about 33 s; the scanner that visited every channel took 60
        printf("scan band: %d of %d channels found in %.1f s, the last one after %.1f s\n", found, wanted, took, lastFound);
    }
}

// ---- short bands: channels of 8 MHz from 474 MHz on
struct Short {
    std::vector<ScanResult> res;
    std::set<double> falseNames;
    std::string phase;
    double took = 0;
    const ScanResult* at(double mhz) const { for (const ScanResult& r : res) if (std::fabs(r.freqMHz - mhz) < 0.01) return &r; return nullptr; }
    int noted(const char* what) const { int n = 0; for (const ScanResult& r : res) n += r.note.find(what) != std::string::npos; return n; }
};
static DeviceInfo device(bool native, bool network) {
    rig.native = native;
    rig.away = false;
    rig.delay = rig.dc = rig.lateStart = 0;
    rig.starts = 0;
    rig.burst = false;
    rig.rate = kRate;
    DeviceInfo d;
    d.kind = native ? DeviceInfo::Native : DeviceInfo::HackRF;
    d.name = network ? "simulated server (network)" : native ? "simulated Airspy" : "simulated HackRF";
    if (native && !network) d.board = "airspy";
    if (native) d.maxRateHz = kRate;
    return d;
}
static bool anyRow(const Scanner& s, ScanState st) {
    for (const ScanRow& w : s.rows()) if (w.state == st) return true;
    return false;
}
// tick is called every few milliseconds with the seconds since the start; false: the scan is stopped
static Short shortScan(const char* name, const DeviceInfo& dev, int channels, const std::function<bool(const Scanner&, double)>& tick = nullptr, bool atsc = false) {
    ScanConfig cfg; cfg.startMHz = 474; cfg.stopMHz = 474 + 8 * (channels - 1);
    if (atsc) { cfg.atsc = true; cfg.bwMhz = cfg.stepMHz = 6; cfg.stopMHz = 474 + 6 * (channels - 1); }
    Short o;
    Scanner s;
    std::string err;
    const auto t0 = Clock::now();
    auto sec = [&] { return std::chrono::duration<double>(Clock::now() - t0).count(); };
    CHECK(s.start(dev, cfg, err), "%s: the scan does not start: %s", name, err.c_str());
    while (s.progress().running && sec() < 100 && (!tick || tick(s, sec()))) {
        for (const ScanRow& w : s.rows()) {
            const double f = w.result.freqMHz;
            if (w.state == ScanState::Named && std::none_of(stations.begin(), stations.end(), [&](const Station& x) { return std::fabs(x.mhz - f) < 0.01; })) o.falseNames.insert(f);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    CHECK(sec() < 100, "%s: the scan does not end", name);
    const double t1 = sec();
    s.stop();
    o.took = tick && !s.progress().running && s.progress().phase == "stopped" ? sec() - t1 : t1;   // a cancelled scan: how long that took
    o.phase = s.progress().phase;
    o.res = s.results();
    printf("%s: \"%s\", %.1f s\n", name, o.phase.c_str(), o.took);
    for (const ScanResult& r : o.res) printf("  %.0f MHz %-7s %s | %s\n", r.freqMHz, r.t2 ? r.standard.c_str() : "-", r.services.empty() ? "" : r.services[0].c_str(), r.note.c_str());
    return o;
}
// every station is found as it is, and every other channel is empty
static void complete(const char* name, const Short& o, int channels) {
    CHECK(o.phase == "finished", "%s: the scan ends with \"%s\"", name, o.phase.c_str());
    CHECK((int)o.res.size() == channels, "%s: %zu results for %d channels", name, o.res.size(), channels);
    CHECK(o.falseNames.empty(), "%s: an empty channel got the name of a standard", name);
    for (const ScanResult& r : o.res) {
        const Station* st = nullptr;
        for (const Station& x : stations) if (std::fabs(x.mhz - r.freqMHz) < 0.01) st = &x;
        if (st) CHECK(r.t2 && r.standard == st->std && !r.services.empty() && r.services[0].rfind(st->service, 0) == 0, "%s: %.0f MHz is not found as it is", name, r.freqMHz);
        else CHECK(!r.t2 && r.note == "empty", "%s: the empty channel %.0f MHz reads \"%s\"", name, r.freqMHz, r.note.c_str());
    }
}
// the radio did not come back: the scan says so, and no channel got a verdict without a radio
static void gone(const char* name, const Short& o, double known) {
    CHECK(o.phase.find("sends no samples") != std::string::npos, "%s: the scan ends with \"%s\"", name, o.phase.c_str());
    CHECK(o.noted("could not tune") + o.noted("signal present") + o.noted("empty") == 0, "%s: channels got a verdict while the radio was away", name);
    const ScanResult* r = o.at(known);
    CHECK(r && r->t2 && !r->services.empty(), "%s: the multiplex that was read before is lost", name);
}

int main(int argc, char** argv) {
    {
        std::mt19937 g(58);
        std::normal_distribution<float> d(0, (float)std::sqrt(0.5));
        noiseTab.resize(1 << 22);
        for (cf32& v : noiseTab) v = cf32(d(g), d(g));
    }
    const std::string only = argc > 1 ? argv[1] : "";
    auto wanted = [&](const char* name) { return std::string(name).rfind(only, 0) == 0; };
    const Wave alpha = terrestrial(dvbt::kGi8, true, 1, "Alpha", true), bravo = terrestrial(0, false, 2, "Bravo", true);
    setTestSourceFactory([](const DeviceInfo&) { return std::unique_ptr<IqSource>(new BandRadio); });
    if (wanted("band")) wholeBand(alpha, bravo);
    if (wanted("unplug")) {   // a HackRF, pulled while the names of a multiplex are pending
        const Wave late = terrestrial(0, false, 7, "-", false);
        stations = {{482, &late, 25, "DVB-T", "service 7", ""}, {498, &bravo, 12, "DVB-T", "Bravo", ""}};
        gone("unplug", shortScan("unplug", device(false, false), 5, [](const Scanner& s, double) { if (anyRow(s, ScanState::NamesPending)) rig.away = true; return true; }), 482);
    }
    stations = {{482, &alpha, 25, "DVB-T", "Alpha", ""}, {498, &bravo, 12, "DVB-T", "Bravo", ""}};
    if (wanted("drop")) {   // away for 4 s in the first sweep
        double at = -1;
        complete("drop", shortScan("drop", device(false, false), 5, [&](const Scanner& s, double t) {
            if (at < 0 && s.progress().currentMHz > 475) { at = t; rig.away = true; }
            if (at >= 0 && t > at + 4) rig.away = false;
            return true;
        }), 5);
        CHECK(at >= 0, "drop: the radio was never away");
    }
    if (wanted("late")) {   // the same, and the first blocks of the reopened radio come late: they are of the channel before, whatever the time says
        double at = -1;
        const DeviceInfo d = device(false, false);
        rig.lateStart = 0.03;
        complete("late", shortScan("late", d, 5, [&](const Scanner& s, double t) {
            if (at < 0 && s.progress().currentMHz > 475) { at = t; rig.away = true; }
            if (at >= 0 && t > at + 4) rig.away = false;
            return true;
        }), 5);
        CHECK(at >= 0, "late: the radio was never away");
    }
    if (wanted("burst")) {   // interference on an empty channel during the first sweep, and never again
        const Wave w = plain(4.5e6, false);
        brief = {{490, &w, 25, nullptr, "", ""}};
        const DeviceInfo d = device(false, false);
        rig.burst = true;
        bool seen = false;
        complete("burst", shortScan("burst", d, 5, [&](const Scanner& s, double) {
            for (const ScanRow& r : s.rows()) if (r.result.freqMHz == 490 && r.state == ScanState::Signal) { seen = true; rig.burst = false; }
            return true;
        }), 5);
        CHECK(seen, "burst: the first look did not see it");
        brief.clear();
    }
    if (wanted("native")) {   // a radio that takes every retune while it is away; every channel has a name
        stations = {{474, &bravo, 12, "DVB-T", "Bravo", ""}, {482, &alpha, 25, "DVB-T", "Alpha", ""}, {490, &bravo, 12, "DVB-T", "Bravo", ""}};
        gone("native", shortScan("native", device(true, false), 3, [](const Scanner& s, double) {
            bool read = false;   // 482 MHz, the strongest, is visited first: pulled during the visit after it
            for (const auto& r : s.rows()) read |= r.result.freqMHz == 482 && r.result.t2 && !r.result.services.empty();
            if (read && anyRow(s, ScanState::Decoding)) rig.away = true;
            return true;
        }), 482);
        stations = {{482, &alpha, 25, "DVB-T", "Alpha", ""}, {498, &bravo, 12, "DVB-T", "Bravo", ""}};
    }
    for (double d : {0.1, 0.25}) if (wanted("delay")) {
        const DeviceInfo dev = device(true, true);
        rig.delay = d;
        const std::string name = "delay of " + std::to_string((int)std::lround(d * 1000)) + " ms";
        complete(name.c_str(), shortScan(name.c_str(), dev, 5), 5);
    }
    if (wanted("dc")) {
        const DeviceInfo dev = device(false, false);
        rig.dc = 0.015f;   // 11 dB over all the noise of the capture
        stations = {{498, &bravo, 6, "DVB-T", "Bravo", ""}};
        complete("dc spike", shortScan("dc spike", dev, 5), 5);
        stations = {{482, &alpha, 25, "DVB-T", "Alpha", ""}, {498, &bravo, 12, "DVB-T", "Bravo", ""}};
    }
    if (wanted("network")) {   // the names of the services come at once, the name of the network once in 1.2 s
        const Wave late = terrestrial(0, false, 8, "Hotel", true, true);
        stations = {{474, &late, 20, "DVB-T", "Hotel", ""}, {490, &late, 20, "DVB-T", "Hotel", ""}, {506, &late, 20, "DVB-T", "Hotel", ""}};
        const Short o = shortScan("network name", device(false, false), 5);
        complete("network name", o, 5);
        for (const ScanResult& r : o.res) if (r.t2) CHECK(r.networkName == "Net", "network name: %.0f MHz has the network \"%s\"", r.freqMHz, r.networkName.c_str());
        stations = {{482, &alpha, 25, "DVB-T", "Alpha", ""}, {498, &bravo, 12, "DVB-T", "Bravo", ""}};
    }
    if (wanted("atsc")) {   // a station, a carrier, and a carrier where an ATSC station has its pilot: only the station is ATSC, at any moment
        const Wave vsb = eightVsb(9, "India"), cw = plain(0, true), pilot = plain(0, true, -2.690559e6 / kAtscRate);
        stations = {{480, &vsb, 25, "ATSC", "India", ""}, {492, &cw, 25, nullptr, "", ""}, {504, &pilot, 25, nullptr, "", ""}};
        const DeviceInfo dev = device(false, false);
        rig.rate = kAtscRate;
        std::set<double> called, listed;
        const Short o = shortScan("atsc", dev, 7, [&](const Scanner& s, double) {
            for (const ScanRow& w : s.rows()) {
                if (w.state == ScanState::Named || w.result.standard == "ATSC") called.insert(w.result.freqMHz);
                if (w.state == ScanState::Signal) listed.insert(w.result.freqMHz);
            }
            return true;
        }, true);
        CHECK(o.phase == "finished" && o.res.size() == 7, "atsc: \"%s\", %zu results", o.phase.c_str(), o.res.size());
        const ScanResult* st = o.at(480);
        CHECK(st && st->t2 && st->standard == "ATSC" && !st->services.empty() && st->services[0].rfind("India", 0) == 0, "atsc: the station is not found as it is");
        for (double f : {492.0, 504.0}) {
            const ScanResult* r = o.at(f);
            CHECK(!called.count(f) && r && r->standard != "ATSC", "atsc: the carrier on %.0f MHz is called ATSC", f);
            CHECK(listed.count(f) && r && !r->t2 && !r->seen && r->note.rfind("signal present", 0) == 0, "atsc: the carrier on %.0f MHz is not a plain signal", f);
        }
        rig.rate = kRate;
        stations = {{482, &alpha, 25, "DVB-T", "Alpha", ""}, {498, &bravo, 12, "DVB-T", "Bravo", ""}};
    }
    if (wanted("cancel")) {
        auto cancelled = [](const char* name, const Short& o) { CHECK(o.phase == "stopped" && o.took < 1.5, "%s: \"%s\" after %.1f s", name, o.phase.c_str(), o.took); };
        cancelled("cancel in the sweep", shortScan("cancel in the sweep", device(false, false), 5, [](const Scanner& s, double) { return s.progress().currentMHz < 475; }));
        cancelled("cancel in a visit", shortScan("cancel in a visit", device(false, false), 5, [](const Scanner& s, double) { return !anyRow(s, ScanState::Decoding); }));
        cancelled("cancel without a radio", shortScan("cancel without a radio", device(false, false), 5, [](const Scanner& s, double) {
            const ScanProgress p = s.progress();
            if (p.currentMHz > 475) rig.away = true;
            return p.phase.find("sends nothing") == std::string::npos;
        }));
    }
    setTestSourceFactory(nullptr);
    printf(fails ? "scan band: FAILED\n" : "scan band: ok\n");
    return fails ? 1 : 0;
}
