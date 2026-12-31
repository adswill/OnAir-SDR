// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DVB-SH in the engine: see dvbsh_engine.h.
#include "dect2/dvbsh/dvbsh_engine.h"
#include "dvbsh_look.h"
#include "dect2/dvbsh/dvbsh_gen.h"
#include "dect2/dvbsh/dvbsh_rx.h"
#include "dect2/dsp/exact_resampler.h"
#include "dect2/engine/mode_synth.h"
#include "dect2/engine/mode_tuning.h"
#include "dect2/source/source.h"
#include "dect2/tv/demo_ts.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <mutex>
#include <random>
#include <utility>

namespace dect2 {

namespace {
const double kWidths[] = {5, 8, 7, 6, 1.7};
constexpr double kTwoPi = 6.283185307179586;
constexpr double kLookSeconds = 0.096;      // from one look for a signal to the next
constexpr double kOfdmPatience = 0.3;       // without OFDM symbols, after the window a look answered in, the receiver rests
constexpr double kTpsPatience = 1360.0 * 10240;   // samples with symbols and without a complete TPS super-frame: 20 TPS frames of the longest symbols
constexpr double kRetryFirst = 0.1, kRetryMost = 1.0;   // seconds until what answered a look and gave its receiver nothing is tried again: twice as long each time
constexpr double kHoldAlone = 2.0;          // seconds without pilots that TDM slots are held whatever else is on the air, and shown as locked
constexpr size_t kPiece = 16384;            // the receivers get the samples in pieces of this size, whatever the size of the blocks fed
constexpr size_t kTake = 65536;             // a block fed is taken over in parts, so that what is kept stays bounded
}

struct DvbshEngineReceiver::Impl {
    std::recursive_mutex mu;                // (recursive: a callback may call the receiver)
    bool feeding = false;
    std::vector<std::function<void()>> later;   // the calls made from a callback: done after the piece in work
    DvbshTelemetry tel;
    std::atomic<double> inRate{0};
    double fixedBw = 0;      // 0 automatic
    double bw = 5;
    bool lp = false;
    double offsetHz = 0, ph = 0;            // ph: the phase of the carrier at the next sample, in cycles
    ExactResampler rs;
    dvbsh::Receiver rx;
    dvbsh::TdmReceiver tdm;
    int waveform = 0;        // 0 automatic, 1 OFDM, 2 TDM
    bool useTdm = false;     // which one is listening, or was last
    int goldN = 0;
    std::vector<cf32> mixed, res;
    std::function<void(const uint8_t*, size_t, double)> cb;
    uint64_t seq = 0;

    // Without a signal the input is only kept. Every 96 ms a short window of it is looked at for the guard intervals of SH-A and the pilot
    // fields of SH-B in every channel width (look). When one answers, its receiver gets what was kept since the look before, so that a signal
    // that began in between loses nothing. Samples are counted from the first one after configure().
    struct Width { double mhz = 0, fs = 0; size_t window = 0, halvings = 0; std::vector<double> rates, periods; };
    struct Found { int width = -1, row = -1; double metric = 0; bool operator==(const Found& o) const { return width == o.width && row == o.row; } };   // row -1: OFDM
    std::vector<Width> widths;
    size_t longest = 0;                     // the longest window, in input samples
    std::vector<cf32> raw;                  // the samples from rawBase on
    int64_t rawBase = 0, arrived = 0, pos = 0;   // pos: up to where a receiver has read, or the end of the last look
    int64_t oldest = 0;                     // the first sample a look may use
    int64_t listenBack = 0;                 // what is kept while a receiver listens: for OFDM a window of its channel width, for TDM the longest (hold)
    bool resting = true;
    int64_t lookAt = 0;                     // where the window of the next look ends
    int64_t awakeTo = 0, lastSign = 0, lastLock = 0;   // the end of the window that answered; the last sample with symbols, with a lock
    int64_t secsFrom = 0;                   // the signal time of the packets is counted from here
    Found current, failed;                  // what is listened to; what was last given up without a lock
    int64_t retryAt = 0; double retryWait = 0;   // a signal of another scrambling code, or one too weak, answers every look: `failed` is let be until here
    dvbsh::SignalLook looker;
    std::vector<ExactResampler> lookRs;
    std::vector<std::vector<cf32>> halved;

    bool usable(double w) const { return inRate <= 0 || dvbsh::sampleRate(w) <= inRate * 1.02; }
    void packets(const uint8_t* pk, size_t n) { if (cb) cb(pk, n, (double)std::max<int64_t>(0, pos - secsFrom) / inRate); secsFrom = std::max(secsFrom, pos); }

    void setup() {
        widths.clear(); lookRs.clear(); longest = 0;
        std::vector<double> tried;
        if (fixedBw > 0) tried.push_back(fixedBw); else for (double w : kWidths) if (usable(w)) tried.push_back(w);
        for (double w : tried) {
            Width d; d.mhz = w; d.fs = dvbsh::sampleRate(w);
            if (inRate <= 0 || !(d.fs > 0)) break;
            const double r = inRate / d.fs;
            d.window = (size_t)std::ceil((double)(dvbsh::kLookSamples + 64) * r + 40 * std::max(1.0, r)) + 16;
            tdm.configure(inRate, d.mhz);
            for (const auto& c : tdm.symbolRates()) { d.rates.push_back(c.first); d.periods.push_back(dvbsh::kSlotSymbols / c.first * d.fs); }
            longest = std::max(longest, d.window);
            while (inRate / (double)(2 << d.halvings) >= 1.5 * d.fs) d.halvings++;
            lookRs.emplace_back(); lookRs.back().configure(inRate / (double)(1 << d.halvings), d.fs, 8);
            widths.push_back(std::move(d));
        }
        if (!widths.empty()) bw = widths[0].mhz;
        rx.setPacketCallback([this](const uint8_t* pk, size_t n) { packets(pk, n); });
        tdm.setPacketCallback([this](const uint8_t* pk, size_t n) { packets(pk, n); });
        tdm.setGoldCode(goldN);
        if (waveform != 0) useTdm = waveform == 2;
        raw.clear(); rawBase = oldest = pos = arrived;
        resting = true; lookAt = arrived + (int64_t)longest; current = failed = Found{}; retryWait = 0;
    }
    // The next n input samples with the signal in the centre
    const cf32* centred(size_t n) {
        const cf32* x = &raw[(size_t)(pos - rawBase)];
        if (offsetHz == 0) return x;
        const double turns = offsetHz / inRate;
        dvbsh::centre(x, n, turns, mixed, ph);
        ph += turns * (double)n; ph -= std::floor(ph);
        return mixed.data();
    }

    // A look at the samples before `end`: the best answer, but not the one that was just given up when there is another
    Found look(int64_t end) {
        std::vector<Found> all;
        const size_t have = (size_t)std::min<int64_t>((int64_t)longest, end - oldest);
        if (have == 0) return {};
        const cf32* x = &raw[(size_t)(end - (int64_t)have - rawBase)];
        if (offsetHz != 0) { dvbsh::centre(x, have, offsetHz / inRate, mixed); x = mixed.data(); }
        double wide = 0;
        size_t made = 0;   // halved[k]: the samples at 1 / 2^k of the rate, for k up to here
        for (size_t w = 0; w < widths.size(); w++) {
            const Width& d = widths[w];
            if (halved.size() <= d.halvings) halved.resize(d.halvings + 1);
            for (; made < d.halvings; made++) dvbsh::halve(made ? halved[made].data() : x, made ? halved[made].size() : have, halved[made + 1]);
            const cf32* from = d.halvings ? halved[d.halvings].data() : x; const size_t in = d.halvings ? halved[d.halvings].size() : have, n = std::min(in, d.window >> d.halvings);
            res.clear(); lookRs[w].reset(); lookRs[w].process(from + (in - n), n, res);
            looker.load(res.data(), std::min(res.size(), dvbsh::kLookSamples));
            if (waveform != 2) {   // (OFDM first)
                // Five symbols of 4K in a 5 MHz channel last as long as one of 8K at 1.7 MHz, and the pilots correlate over them; the narrow window also
                // has less noise in it. So the 1.7 MHz channel, the last, has to be clearly better than a wide one.
                const dvbsh::GuardFind g = looker.guards(dvbsh::kLookGuard);
                if (g.mode >= 0 && !(d.mhz < 3 && g.metric < 1.5 * wide)) all.push_back({(int)w, -1, 1 + g.metric});
                wide = std::max(wide, g.metric);
            }
            if (waveform != 1) { const dvbsh::SlotFind s = looker.slots(d.periods); if (s.row >= 0) all.push_back({(int)w, s.row, s.metric}); }
        }
        if (all.empty()) { retryWait = 0; retryAt = std::min(retryAt, end); }   // it is gone: what comes next is another signal
        Found best;
        for (const Found& f : all) if (f == failed && end < retryAt) continue; else if (best.width < 0 || best == failed || (f.metric > best.metric && !(f == failed))) best = f;
        return best;
    }
    // false: more input is needed
    bool rest(bool last) {
        if (arrived < lookAt) { if (!last || arrived <= pos) return false; lookAt = arrived; }
        const int64_t end = lookAt; const Found f = look(end);
        if (f.width < 0) { pos = end; lookAt = end + std::max<int64_t>(1, (int64_t)(kLookSeconds * inRate)); return true; }
        start(f, end);
        return true;
    }
    // f answered in the window that ends at `end`: its receiver listens from there
    void start(const Found& f, int64_t end) {
        const Width& d = widths[(size_t)f.width];
        current = f; bw = d.mhz; useTdm = f.row >= 0;
        // a signal that began after the look before: not all of that window, or too little of it for an answer
        pos = std::max(oldest, std::min(pos, end) - (int64_t)d.window); listenBack = (int64_t)(useTdm ? longest : d.window);
        resting = false; awakeTo = lastSign = lastLock = end;
        if (useTdm) { tdm.configure(inRate, bw); tdm.listen(f.row, (double)(end - pos) / inRate); }
        else { rs = ExactResampler(); rs.configure(inRate, d.fs); rx.configure(d.fs); rx.setLowPriority(lp); }
    }
    // The TDM receiver holds its slots through a blockage, for up to ten seconds with a long interleaver, and looks for them where they were.
    // Another signal may come meanwhile. So there are looks here, too, once a whole window had no pilots of the old one: slots of the same
    // symbol rate are then in another place and followed at once; anything else (perhaps a neighbour) only after kHoldAlone.
    void hold(double seconds) {
        if (seconds * inRate < (double)longest || pos < lookAt) return;
        lookAt = pos + std::max<int64_t>(1, (int64_t)(kLookSeconds * inRate));
        const Found f = look(pos);
        if (f.width >= 0 && (f == current || seconds > kHoldAlone)) start(f, pos);
    }
    void giveUp() {
        const bool nothing = lastSign <= awakeTo && lastLock <= awakeTo;
        retryWait = !nothing ? 0 : failed == current && retryWait > 0 ? std::min(kRetryMost, 2 * retryWait) : kRetryFirst;
        resting = true; lookAt = pos; oldest = std::max(oldest, pos - listenBack); failed = lastLock > awakeTo ? Found{} : current; retryAt = pos + (int64_t)(retryWait * inRate);
    }

    void listen(size_t n) {
        const cf32* in = centred(n);
        pos += (int64_t)n;
        if (useTdm) {   // SH-B: works at the input rate (its front end resamples to two samples per symbol itself)
            tdm.feed(in, n);
            const dvbsh::TdmStatus s = tdm.status();
            if (s.level >= 1) lastSign = pos;
            if (s.level >= 2) lastLock = pos;
            show(s);
            if (s.level == 0 && s.rateMoves > 0) giveUp();   // no slots at this symbol rate, or they are gone
            else if (s.heldSeconds > 0) hold(s.heldSeconds);
            return;
        }
        res.clear();
        rs.process(in, n, res);
        rx.feed(res.data(), res.size());
        const dvbsh::RxStatus s = rx.status();
        if (s.level >= 1) lastSign = std::max(lastSign, pos);
        if (s.level >= 2) lastLock = std::max(lastLock, pos);
        show(s);
        if (s.level == 0 ? (double)(pos - lastSign) > kOfdmPatience * inRate : (double)(pos - lastLock) > std::max(3 * inRate, kTpsPatience * inRate / dvbsh::sampleRate(bw))) giveUp();
    }
    void pump(bool last) {
        for (;;) {
            if (resting) { if (!rest(last)) break; }
            else {
                const size_t n = (size_t)std::min<int64_t>((int64_t)kPiece, arrived - pos);
                if (n == 0 || (n < kPiece && !last)) break;
                feeding = true; listen(n); feeding = false;
                for (auto& f : std::exchange(later, {})) f();
            }
        }
        // kept: enough for a look back from here (moved to the front once per that many samples, so that it costs one copy of each)
        const int64_t back = resting ? (int64_t)longest : listenBack, keep = pos - back;
        if (keep - rawBase > std::max<int64_t>((int64_t)kTake, back)) { raw.erase(raw.begin(), raw.begin() + (keep - rawBase)); rawBase = keep; }
    }
    template <class F> void call(F f) {
        std::lock_guard<std::recursive_mutex> l(mu);
        if (feeding) later.push_back(std::move(f)); else f();
    }
    void show(const dvbsh::TdmStatus& s);
    void show(const dvbsh::RxStatus& s);
};

DvbshEngineReceiver::DvbshEngineReceiver() : p_(std::make_unique<Impl>()) { p_->setup(); }
DvbshEngineReceiver::~DvbshEngineReceiver() = default;

void DvbshEngineReceiver::configure(double r) {
    p_->call([m = p_.get(), r] {
        m->inRate = r;
        m->secsFrom = m->arrived;   // (the samples before had another length)
        m->setup();
        m->tel = DvbshTelemetry{};
        m->tel.inputRate = r;
    });
}
bool DvbshEngineReceiver::ready() const { return p_->inRate <= 0 || p_->inRate >= dvbsh::sampleRate(1.7) * 0.98; }
void DvbshEngineReceiver::reset() { p_->call([m = p_.get()] { m->setup(); }); }
void DvbshEngineReceiver::setBandwidth(double mhz) { p_->call([m = p_.get(), mhz] { m->fixedBw = mhz; m->setup(); }); }
void DvbshEngineReceiver::setLowPriority(bool lp) { p_->call([m = p_.get(), lp] { m->lp = lp; m->rx.setLowPriority(lp); }); }
void DvbshEngineReceiver::setWaveform(int w) { p_->call([m = p_.get(), w] { if (w != m->waveform) { m->waveform = w < 0 || w > 2 ? 0 : w; m->setup(); } }); }
void DvbshEngineReceiver::setTdmGoldCode(int n) { p_->call([m = p_.get(), n] { if (n != m->goldN) { m->goldN = std::max(0, n); m->setup(); } }); }
void DvbshEngineReceiver::setSignalOffset(double hz) { p_->call([m = p_.get(), hz] { m->offsetHz = hz; }); }
void DvbshEngineReceiver::setPacketCallback(std::function<void(const uint8_t*, size_t, double)> cb) { p_->call([m = p_.get(), cb = std::move(cb)] { m->cb = cb; }); }

void DvbshEngineReceiver::feed(const cf32* x, size_t n) {
    std::lock_guard<std::recursive_mutex> l(p_->mu);
    Impl& m = *p_;
    if (m.inRate <= 0 || !ready() || m.feeding || m.widths.empty()) return;
    for (size_t at = 0; at < n; at += kTake) {
        const size_t c = std::min(kTake, n - at), o = m.raw.size();
        m.raw.resize(o + c);
        // what is not a number, or far too large for one from a radio, counts as zero
        const auto fine = [](float v) { return std::fabs(v) <= 1e9f ? v : 0.f; };
        for (size_t i = 0; i < c; i++) m.raw[o + i] = cf32(fine(x[at + i].real()), fine(x[at + i].imag()));
        m.arrived += (int64_t)c;
        m.pump(false);
    }
    if (m.resting) { m.tel.state = 1; m.tel.bwMhz = m.bw; m.tel.locked = m.tel.dataValid = false; m.tel.inputRate = m.inRate; }
    m.tel.seq = ++m.seq;
}

void DvbshEngineReceiver::flush() {
    std::lock_guard<std::recursive_mutex> l(p_->mu);
    if (p_->inRate <= 0 || !ready() || p_->feeding || p_->widths.empty()) return;
    p_->pump(true);
    p_->tel.seq = ++p_->seq;
}

void DvbshEngineReceiver::Impl::show(const dvbsh::TdmStatus& s) {
    DvbshTelemetry& t = tel;
    t.tdm = true;
    const bool gone = s.heldSeconds > kHoldAlone;
    t.state = s.level == 0 || gone ? 1 : s.level == 1 ? 2 : s.level + 1 > 4 ? 4 : s.level + 1;   // 2 slots found, 3 frames / signalling, 4 transport stream
    t.cfoHz = s.cfoHz; t.snrDb = (float)s.snrDb;
    t.locked = s.level >= 3 && !gone; t.dataValid = s.level >= 4 && !gone;
    t.blocksOk = (uint64_t)s.codewordsOk; t.blocksBad = (uint64_t)s.codewordsBad;
    t.packetsOk = (uint64_t)s.packetsOk; t.packetsBad = (uint64_t)s.packetsBad; t.tpsFrames = 0;
    t.bwMhz = bw;
    t.tdmMod = s.mod; t.symbolRate = s.symbolRate; t.clockPpm = s.clockPpm; t.sf = s.sf; t.tdmFrames = (uint64_t)s.frames;
    t.tiLmax = s.tiLmax;
    if (s.level >= 3 && s.symbolRate > 0 && s.mod >= 0) t.tiSeconds = s.tiLmax * 48.0 * dvbsh::kIuBits / (s.symbolRate * dvbsh::tdmBitsPerSymbol(s.mod) * dvbsh::kSlotData / dvbsh::kSlotSymbols);
    t.tiTooLarge = s.tiTooLarge;
    t.avgIterations = s.avgIterations;
    t.inputRate = inRate;
    t.lowPriority = false;
}

void DvbshEngineReceiver::Impl::show(const dvbsh::RxStatus& s) {
    DvbshTelemetry& t = tel;
    t.tdm = false;
    t.state = s.level + 1;
    t.cfoHz = s.cfoHz;
    t.snrDb = (float)s.snrDb;
    t.locked = s.level >= 2;
    t.dataValid = s.level >= 3;
    t.blocksOk = (uint64_t)s.codewordsOk; t.blocksBad = (uint64_t)s.codewordsBad;
    t.packetsOk = (uint64_t)s.packetsOk; t.packetsBad = (uint64_t)s.packetsBad; t.tpsFrames = (uint64_t)s.tpsFrames;
    t.bwMhz = bw;
    t.params = s.p;
    t.tiLmax = s.tiLmax;
    const double fs = dvbsh::sampleRate(bw);
    if (s.level >= 2) {
        const double symSec = (dvbsh::fftN(s.p.mode) + dvbsh::guardSamples(s.p.mode, s.p.guard)) / fs;
        const double iuSec = symSec / (dvbsh::streamBitsPerSymbol(s.p) / (double)dvbsh::kIuBits);
        t.tiSeconds = s.tiLmax * 48.0 * iuSec;
    }
    t.tiTooLarge = s.tiTooLarge;
    t.avgIterations = s.avgIterations;
    t.inputRate = inRate;
    t.lowPriority = lp;
}

bool DvbshEngineReceiver::telemetry(DvbshTelemetry& out, uint64_t lastSeq) {
    std::lock_guard<std::recursive_mutex> l(p_->mu);
    if (p_->tel.seq == lastSeq) return false;
    out = p_->tel;
    return true;
}

ModeTuning dvbshTuning() {
    ModeTuning t;
    t.stdMode = 748;   // family 746
    t.id = "dvbsh";
    t.name = "DVB-SH";
    t.minMhz = 400; t.maxMhz = 3000; t.defMhz = 2177.5;   // S band 2170 - 2200 MHz (5 MHz channels); also UHF and L band
    t.sampleRate = 8e6;
    t.bandwidthMhz = 5;
    t.minSampleRate = dvbsh::sampleRate(1.7);
    return t;
}

std::string dvbshSummary(const DvbshTelemetry& t) {
    char b[240];
    if (t.state <= 1) return "DVB-SH: no input";
    if (t.tdm) {
        if (t.state == 2) { snprintf(b, sizeof b, "DVB-SH TDM: PL slots found (%.4f Msym/s), waiting for a frame", t.symbolRate / 1e6); return b; }
        if (!t.locked) { snprintf(b, sizeof b, "DVB-SH TDM %s: frames found, waiting for the signalling field", t.tdmMod >= 0 ? dvbsh::tdmModName(t.tdmMod) : "?"); return b; }
        snprintf(b, sizeof b, "DVB-SH TDM %s %.4f Msym/s rate %s, %d CU frames, interleaver %.2f s%s, codewords %llu ok %llu bad, Es/N0 %.1f dB", dvbsh::tdmModName(t.tdmMod),
                 t.symbolRate / 1e6, dvbsh::rateName(t.sf.pat), t.sf.frameWidthCu, t.tiSeconds, t.tiTooLarge ? " (too long for this receiver)" : "", (unsigned long long)t.blocksOk,
                 (unsigned long long)t.blocksBad, t.snrDb);
        return b;
    }
    if (t.state == 2) { snprintf(b, sizeof b, "DVB-SH: searching (%.1f MHz channel)", t.bwMhz); return b; }
    if (t.state == 3 && !t.locked) return "DVB-SH: OFDM symbols found, waiting for the TPS";
    const auto& p = t.params;
    snprintf(b, sizeof b, "DVB-SH %s %s%s GI 1/%d rate %s, interleaver %.2f s%s, codewords %llu ok %llu bad, SNR %.1f dB", dvbsh::modeName(p.mode),
             p.mod ? "16-QAM" : "QPSK", p.hier ? " hierarchical" : "", 32 >> p.guard, dvbsh::rateName(t.lowPriority && p.hier ? p.patLp : p.patHp), t.tiSeconds,
             t.tiTooLarge ? " (too long for this receiver)" : "", (unsigned long long)t.blocksOk, (unsigned long long)t.blocksBad, t.snrDb);
    return b;
}

// ---------------------------------------------------------------------------- test signal
namespace {
class DvbshSynth : public ModeSynth {
public:
    using TsAtRate = std::function<std::function<void(uint8_t*)>(double)>;
    DvbshSynth(const SynthConfig& c, double rate, const TsAtRate& tsAtRate = nullptr) : rate_(rate), noise_(7) {
        auto ts = [&](double bps) { return tsAtRate ? tsAtRate(bps) : demoTsSource(bps); };
        static const double widths[5] = {5, 8, 7, 6, 1.7};
        dvbsh::Params p;
        p.bwMhz = widths[c.modeOpt[0] >= 0 && c.modeOpt[0] < 5 ? c.modeOpt[0] : 0];
        p.mode = c.modeOpt[1] >= 0 && c.modeOpt[1] < 4 ? c.modeOpt[1] : dvbsh::k2K;
        if (p.bwMhz < 3) p.mode = dvbsh::k1K;   // the 1.7 MHz channel is defined for the 1K mode only (table 5.25)
        p.mod = c.modeOpt[2] == 1 ? dvbsh::k16Qam : dvbsh::kQpsk;
        p.patHp = c.modeOpt[3] >= 1 && c.modeOpt[3] <= dvbsh::kNumPatterns ? c.modeOpt[3] - 1 : 4;
        p.guard = c.modeOpt[4] >= 1 && c.modeOpt[4] <= 4 ? c.modeOpt[4] - 1 : 2;
        p.ti = dvbsh::TiConfig{4, 48, 1, 0, 0};
        if (c.modeOpt[5] >= 1 && c.modeOpt[5] <= 3) {   // SH-B (TDM)
            dvbsh::TdmSignalConfig tc;
            tc.p.mod = c.modeOpt[5] - 1; tc.p.pat = p.patHp; tc.p.bwMhz = p.bwMhz; tc.p.ofdmGuard = p.guard; tc.p.rollIdx = 1; tc.p.ti = p.ti;
            tc.sampleRate = rate; tc.snrDb = c.snrDb; tc.cfoHz = c.cfoHz; tc.clockPpm = c.sroPpm; tc.level = 0.22;
            const double cu = tc.p.frameCuOrTable(), sec = cu / dvbsh::tdmCuPerSlot(tc.p.mod) * dvbsh::kSlotSymbols / tc.p.symbolRate();
            const double net = dvbsh::tdmCodewords((int)cu, tc.p.pat) * 8.0 * 188 * 8 / sec;
            tdm_ = std::make_unique<dvbsh::TdmSignal>(tc, ts(net * 0.95));
            return;
        }
        const double fs = dvbsh::sampleRate(p.bwMhz);
        gen_ = std::make_unique<dvbsh::Generator>(p, ts(dvbsh::netBitrate(p, fs) * 0.95));
        rs_.configure(fs, rate * (1.0 + c.sroPpm * 1e-6));
        sigma_ = (float)(0.22 * std::sqrt(std::pow(10.0, -c.snrDb / 10.0) / 2.0));
        dph_ = kTwoPi * c.cfoHz / rate;
    }
    double sampleRate() const override { return rate_; }
    void generate(cf32* out, size_t n) override {
        if (tdm_) { tdm_->generate(out, n); return; }
        std::normal_distribution<float> g(0.f, 1.f);
        while (q_.size() - head_ < n) {
            gen_->nextSymbol(sym_);
            if (head_ > 0) { q_.erase(q_.begin(), q_.begin() + (long)head_); head_ = 0; }
            rs_.process(sym_.data(), sym_.size(), q_);
        }
        for (size_t i = 0; i < n; i++) {
            out[i] = q_[head_ + i] * 0.22f * cf32((float)std::cos(ph_), (float)std::sin(ph_)) + cf32(sigma_ * g(noise_), sigma_ * g(noise_));
            ph_ = std::remainder(ph_ + dph_, kTwoPi);
        }
        head_ += n;
    }
private:
    double rate_;
    std::unique_ptr<dvbsh::Generator> gen_;
    std::unique_ptr<dvbsh::TdmSignal> tdm_;
    ExactResampler rs_;
    std::vector<cf32> sym_, q_;
    size_t head_ = 0;
    float sigma_ = 0;
    double ph_ = 0, dph_ = 0;
    std::mt19937 noise_;
};
}

std::unique_ptr<ModeSynth> makeDvbshSynth(const SynthConfig& cfg, double sampleRate) {
    if (sampleRate < dvbsh::sampleRate(1.7) * 0.98) return nullptr;
    return std::make_unique<DvbshSynth>(cfg, sampleRate);
}
std::unique_ptr<ModeSynth> makeDvbshSynth(const SynthConfig& cfg, double sampleRate, const std::function<std::function<void(uint8_t*)>(double)>& tsAtRate) {
    if (sampleRate < dvbsh::sampleRate(1.7) * 0.98) return nullptr;
    return std::make_unique<DvbshSynth>(cfg, sampleRate, tsAtRate);
}

} // namespace dect2
