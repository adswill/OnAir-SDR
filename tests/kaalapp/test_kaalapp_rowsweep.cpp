// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Every row of the Transmit page's rate list (profileList, 72 .. 1 kbit/s x 1..8 stations x strong / weak) through the receive chain of the app: the signal is made
// at the profile rate (Generator) or through the real transmit path (KaalmTxController at a link rate of 96 / 192 kHz), taken to the 250 kHz tuner rate with a 30 ppm
// clock error, shifted by 1.2 kHz, mixed with noise at (the row's measured threshold + a margin) in the SNR the receiver reports, and quantised to 8 bits.
// Two receivers: "kx" = KaalmRx on the row's own profile (core + rate path, no detector), "auto" = the AutoReceiver exactly as the app wires it.
// Without arguments a small default set runs as the ctest check. Arguments (key=value): mode=kx|auto|both, n=1..8 (comma list), rate=72,32,... (kbit/s, comma list),
// var=s|w|both, margin=4 (dB over the reported-SNR threshold; the input SNR is 3.5 dB higher), sf=superframes, link=0|96000|192000 (0: no transmit path), table=1 prints the rows only.
#include "auto_rx.h"
#include "dect2/dsp/resampler.h"
#include "dect2/kaalm/generator.h"
#include "kaalm_rx.h"
#include "kaalm_tx.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <random>
#include <set>
#include <string>
#include <thread>
#include <vector>

using namespace dect2;
using namespace dect2::kaalm;
static int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL %s:%d ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); g_fail++; } } while (0)

namespace {
constexpr double kRtl = 250000;

class SineSrc : public kaalapp::IAudioSource {
public:
    SineSrc(double hz, int ch) : hz_(hz), ch_(ch) {}
    size_t read(float* x, size_t frames) override {
        for (size_t i = 0; i < frames; i++, n_++)
            for (int c = 0; c < ch_; c++) x[i * ch_ + c] = (float)(0.3 * std::sin(2 * M_PI * hz_ * (double)n_ / 48000) + 0.1 * std::sin(2 * M_PI * 3.1 * hz_ * (double)n_ / 48000));
        return frames;
    }
    int sampleRate() const override { return 48000; }
    int channels() const override { return ch_; }
private:
    double hz_; int ch_; uint64_t n_ = 0;
};
struct Capture { double rate = 0; std::vector<cf32> iq; };
class CaptureSink : public TxSink {
public:
    explicit CaptureSink(std::shared_ptr<Capture> c) : c_(std::move(c)) {}
    bool open(const TxTune& t, std::string&) override { c_->rate = t.sampleRate; return true; }
    bool write(const cf32* x, size_t n, std::string&) override { c_->iq.insert(c_->iq.end(), x, x + n); return true; }
    void close() override {}
    double sampleRate() const override { return c_->rate; }
    bool realtime() const override { return false; }
private:
    std::shared_ptr<Capture> c_;
};

std::string slotName(int i) { return std::string("Sta") + (char)('A' + i); }

// The clean signal at the tuner rate (before the clock error), power-normalised by the caller. rateOut is the rate of the returned samples.
std::vector<cf32> cleanSignal(ProfileId id, int superframes, int link, double& rateOut, std::string& err) {
    const BroadcastProfile& p = profileById(id);
    if (link > 0) {
        auto cs = std::make_shared<Capture>();
        kaalapp::KaalmTxConfig c;
        c.profile = id;
        for (int i = 0; i < p.slots && i < 8; i++) {
            c.slot[i].source = std::make_shared<SineSrc>(440.0 * (1 + i), p.stereo ? 2 : 1);
            c.slot[i].name = slotName(i); c.slot[i].callsign = std::string("CALL") + (char)('A' + i);
        }
        c.meta.stationName = slotName(0); c.meta.callsign = "CALLA"; c.meta.nowPlaying = "Test tone";
        c.segmentSuperframes = 4;
        c.seconds = 2.4 * 4 * ((superframes + 3) / 4);
        c.sampleRateHz = link;
        c.sinkFactory = [cs] { return std::unique_ptr<TxSink>(new CaptureSink(cs)); };
        kaalapp::KaalmTxController ctl;
        if (!ctl.start(c, err)) return {};
        for (int i = 0; i < 60000 && ctl.running(); i++) std::this_thread::sleep_for(std::chrono::milliseconds(10));
        if (cs->iq.empty()) { err = "transmit gave nothing: " + ctl.lastError(); return {}; }
        rateOut = cs->rate;
        return cs->iq;
    }
    Generator g;
    g.setProfile(id);
    const double sec = superframes * 2.4;
    for (int s = 0; s < p.slots; s++) {
        SlotInput in;
        in.channels = p.stereo ? 2 : 1;
        in.pcm.resize((size_t)(sec * 48000) * (size_t)in.channels);
        SineSrc src(440.0 * (1 + s), in.channels);
        src.read(in.pcm.data(), in.pcm.size() / (size_t)in.channels);
        in.name = slotName(s); in.callsign = std::string("CALL") + (char)('A' + s);
        g.setSlot(s, in);
    }
    StationMetadata md; md.stationName = slotName(0); md.callsign = "CALLA"; md.nowPlaying = "Test tone";
    g.setMetadata(md);
    rateOut = p.sampleRate;
    return g.renderBaseband();
}

// to the 250 kHz tuner rate + impairments: input SNR in the signal's own width
std::vector<cf32> toTuner(const std::vector<cf32>& bb, double rateIn, const BroadcastProfile& p, double snrDb, double cfoHz, double ppm, bool normTotal) {
    RationalResampler rs;
    rs.configure(rateIn, kRtl * (1.0 + ppm * 1e-6));
    std::vector<cf32> iq;
    rs.process(bb.data(), bb.size(), iq);
    double pw = 0;
    for (auto& v : iq) pw += std::norm(v);
    pw /= (double)iq.size();
    const double nPow = pw / std::pow(10.0, snrDb / 10.0) * (kRtl / p.widthHz());
    const double sigma = std::sqrt(nPow / 2);
    std::mt19937 rng(11);
    std::normal_distribution<double> nd(0, 1);
    const double gain = 0.25 / std::sqrt(normTotal ? pw + nPow : pw);   // the tuner's gain control keeps the whole input (mostly noise for a narrow signal) at a quarter of the range
    double ph = 0;
    std::vector<cf32> q(iq.size());
    auto quant = [&](double v) { const double x = std::max(-1.0, std::min(1.0, v)); return (float)((std::lround(127.5 + 127.5 * x) - 127.5) / 127.5); };
    for (size_t i = 0; i < iq.size(); i++) {
        const cf32 s = iq[i] * cf32((float)std::cos(ph), (float)std::sin(ph));
        ph += 2 * M_PI * cfoHz / kRtl;
        q[i] = cf32(quant(gain * (s.real() + sigma * nd(rng))), quant(gain * (s.imag() + sigma * nd(rng))));
    }
    return q;
}

struct Out {
    bool locked = false;
    double lockSec = -1;
    float snr = 0, level = 0;
    int slotsOk = 0, slots = 0, layersOk = 0, layers = 0;
    std::string quality, station, text, cands;
    bool detOwn = true;
};

Out runKx(ProfileId id, const std::vector<cf32>& q) {
    kaalapp::KaalmRx rx(id);
    rx.setSilent(true);
    rx.configure(kRtl);
    Out o;
    for (size_t k = 0; k < q.size(); k += 16384) {
        rx.feed(q.data() + k, std::min<size_t>(16384, q.size() - k));
        float s;
        if (o.lockSec < 0 && rx.lockInfo(s)) o.lockSec = (double)k / kRtl;
    }
    const kaalapp::KaalmRxView v = rx.view();
    o.locked = v.locked; o.snr = v.snrDb; o.level = v.level; o.quality = v.quality; o.station = v.stationName; o.text = v.profileText;
    o.slots = v.slots; o.layers = v.audioLayersTotal; o.layersOk = v.audioLayersOk;
    for (const auto& s : v.slotInfo) o.slotsOk += s.controlOk ? 1 : 0;
    return o;
}
Out runAuto(ProfileId id, const std::vector<cf32>& q) {
    kaalapp::AutoReceiver rx;
    rx.setSilent(true);
    rx.configure(kRtl);
    Out o;
    for (size_t k = 0; k < q.size(); k += 16384) {
        rx.feed(q.data() + k, std::min<size_t>(16384, q.size() - k));
        if (o.lockSec < 0 && rx.view().kind == kaalapp::AutoKind::Music) o.lockSec = (double)k / kRtl;
    }
    const kaalapp::AutoView v = rx.view();
    o.locked = v.kind == kaalapp::AutoKind::Music; o.snr = v.snrDb; o.level = v.level; o.quality = v.quality; o.station = v.stationName; o.text = v.profileText;
    o.slots = (int)v.stations.size();
    for (const auto& s : v.stations) o.slotsOk += s.live ? 1 : 0;
    for (ProfileId c : rx.detectorCandidates()) { char b[16]; std::snprintf(b, sizeof b, "%d ", (int)c); o.cands += b; o.detOwn = false; if (c == id) { o.detOwn = true; } }
    if (rx.detectorCandidates().empty()) o.detOwn = false;
    return o;
}

std::set<int> parseList(const char* s) {
    std::set<int> r;
    for (const char* p = s; *p;) { r.insert(std::atoi(p)); while (*p && *p != ',') p++; if (*p == ',') p++; }
    return r;
}
}  // namespace

int main(int argc, char** argv) {
    std::string mode = "kx", var = "both";
    std::set<int> ns, rates;
    double margin = 4;
    int sf = 12, link = 0;
    double cfo = 1200;
    bool norm = true;
    bool tableOnly = false, deflt = argc <= 1;
    for (int i = 1; i < argc; i++) {
        const char* a = argv[i];
        if (!std::strncmp(a, "mode=", 5)) mode = a + 5;
        else if (!std::strncmp(a, "n=", 2)) ns = parseList(a + 2);
        else if (!std::strncmp(a, "rate=", 5)) rates = parseList(a + 5);
        else if (!std::strncmp(a, "var=", 4)) var = a + 4;
        else if (!std::strncmp(a, "margin=", 7)) margin = std::atof(a + 7);
        else if (!std::strncmp(a, "sf=", 3)) sf = std::atoi(a + 3);
        else if (!std::strncmp(a, "link=", 5)) link = std::atoi(a + 5);
        else if (!std::strncmp(a, "cfo=", 4)) cfo = std::atof(a + 4);
        else if (!std::strncmp(a, "norm=", 5)) norm = std::atoi(a + 5) != 0;
        else if (!std::strncmp(a, "table=", 6)) tableOnly = std::atoi(a + 6) != 0;
    }
    if (deflt) { mode = "both"; ns = {1, 3, 5}; rates = {16, 2}; var = "s"; }
    int rows = 0, lockedKx = 0, lockedAuto = 0, skipped = 0;
    for (int n = 1; n <= kMaxVariantStations; n++) {
        if (!ns.empty() && !ns.count(n)) continue;
        for (ProfileId id : profileList(n)) {
            const BroadcastProfile& p = profileById(id);
            if (!rates.empty() && !rates.count(p.netKbps)) continue;
            const bool strong = p.variant == SignalVariant::Strong;
            if ((var == "s" && !strong) || (var == "w" && strong)) continue;
            const double need = kaalapp::kaalmNeedDb(p);
            const double inSnr = need + margin + 3.5;
            rows++;
            if (!p.available || p.sampleRate > 192000) {
                printf("ROW id %3d  N=%d %2d kbit/s %-6s %6.2f kHz %6d Hz: UNAVAILABLE (%s)\n", (int)id, n, p.netKbps, strong ? "strong" : "weak", p.widthHz() / 1e3, p.sampleRate, p.unavailableReason);
                skipped++;
                if (p.available) CHECK(false, "row %d: available but beyond the 192 kHz class", (int)id);   // the cap worker's classes are handled by the span rule below
                else CHECK(false, "row %d is unavailable: %s", (int)id, p.unavailableReason);
                continue;
            }
            if (tableOnly) { printf("ROW id %3d  N=%d %2d kbit/s %-6s %6.2f kHz %6d Hz need %.0f dB\n", (int)id, n, p.netKbps, strong ? "strong" : "weak", p.widthHz() / 1e3, p.sampleRate, need); continue; }
            if (p.widthHz() > 0.9 * kRtl) { printf("ROW id %3d: wider than the 250 kHz rtl_tcp span: not receivable by the app\n", (int)id); skipped++; continue; }
            double rate = 0;
            std::string err;
            const std::vector<cf32> bb = cleanSignal(id, sf, link, rate, err);
            if (bb.empty()) { CHECK(false, "row %d: %s", (int)id, err.c_str()); continue; }
            const std::vector<cf32> q = toTuner(bb, rate, p, inSnr, cfo, 30, norm);
            for (int m = 0; m < 2; m++) {
                if ((m == 0 && mode == "auto") || (m == 1 && mode == "kx")) continue;
                const Out o = m == 0 ? runKx(id, q) : runAuto(id, q);
                const bool ok = o.locked && o.level > 0.001f && (o.slots == 0 || o.slotsOk >= std::min(p.slots, 8));
                printf("ROW id %3d  N=%d %2d kbit/s %-6s %6.2f kHz %6d Hz need %2.0f in %.1f dB link %d %s: %s lock %.1f s snr %.1f slots %d/%d level %.3f quality '%s' station '%s' %s%s\n",
                       (int)id, n, p.netKbps, strong ? "strong" : "weak", p.widthHz() / 1e3, p.sampleRate, need, inSnr, link, m == 0 ? "kx  " : "auto", ok ? "LOCK" : "FAIL",
                       o.lockSec, (double)o.snr, o.slotsOk, p.slots, (double)o.level, o.quality.c_str(), o.station.c_str(), m == 1 ? "cands " : "", o.cands.c_str());
                fflush(stdout);
                if (m == 0) lockedKx += ok; else lockedAuto += ok;
                if (deflt || mode != "both") CHECK(ok, "row %d (%s): no lock", (int)id, m == 0 ? "kx" : "auto");
            }
        }
    }
    printf("rows %d, kx locked %d, auto locked %d, skipped %d\n", rows, lockedKx, lockedAuto, skipped);
    if (g_fail && deflt) { printf("kaalapp_rowsweep: %d FAILED\n", g_fail); return 1; }
    printf("kaalapp_rowsweep: done\n");
    return deflt && g_fail ? 1 : 0;
}
