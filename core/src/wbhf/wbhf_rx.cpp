// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2027 Kristijonas Adomaitis and OnAir contributors

#include "dect2/wbhf/wbhf_rx.h"
#include "dect2/common/diag.h"
#include "dect2/dsp/rrc.h"
#include "dect2/dsp/strobe_bank.h"
#include "dect2/results/results_io.h"
#include "dect2/wbhf/wbhf_eq.h"
#include "dect2/wbhf/wbhf_walsh.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <deque>
#include <mutex>

namespace dect2 {
using namespace wbhf;
namespace {

constexpr double kStepSec = 0.01;     // the stream is worked on in steps of this length, so the input blocks do not matter
constexpr double kSettleSec = 0.065;  // a better report of the same preamble comes at most this long after its end
constexpr double kHistorySec = 0.4;     // WID 0 is measured on the last 0.24 s of the preamble
constexpr double kPatienceSec = 1;    // without a probe that fits: the transmission is over
constexpr int kPulse = 12;            // symbols on each side of the matched filter

const char* modulationName(Mod m) {
    switch (m) {
        case Mod::Walsh: return "Walsh";
        case Mod::Bpsk: return "BPSK";
        case Mod::Qpsk: return "QPSK";
        case Mod::Psk8: return "8PSK";
        case Mod::Qam16: return "16QAM";
        case Mod::Qam32: return "32QAM";
        case Mod::Qam64: return "64QAM";
        case Mod::Qam256: return "256QAM";
    }
    return "";
}
WbhfMode describe(const Mode& m) {
    static constexpr const char* kIntl[] = {"ultra short", "short", "medium", "long"};
    WbhfMode d;
    d.bandwidthKHz = m.kHz; d.wid = m.wid; d.constraintLength = m.k;
    d.interleaver = kIntl[(int)m.len & 3];
    if (const Waveform* w = waveform(m.kHz, m.wid)) {
        d.modulation = modulationName(w->mod); d.bitRate = w->dataRate;
        if (m.wid) d.codeRate = std::to_string(w->rate.num) + "/" + std::to_string(w->rate.den);
    }
    return d;
}

// The share of channel errors that the decoder "finds" in pure noise, measured for all code rates; a received block at the limit of the waveform has less than half.
double noiseShare(Ratio r) {
    const double c = (double)r.num / r.den;
    return c < 0.5 ? 0.42 - 0.5 * c : (1 - c) / 3;
}

// Is the mini-probe there? The cyclic correlation with the base sequence keeps the energy, so the share of it at the delays of the paths tells.
class ProbeCheck {
public:
    void configure(int length) {
        const Probe& p = *probe(length);
        k_ = length; base_ = p.base;
        for (int m = 0; m < 2; m++) {
            const auto s = miniProbe(length, m == 1);
            // twice, backwards and conjugated, so that every delay is one stretch of it
            for (auto* v : {&re_[m], &im_[m]}) v->assign((size_t)(2 * base_), 0.f);
            for (int i = 0; i < 2 * base_; i++) {
                const cf32 q = s[(size_t)((k_ - base_ + i) % base_)];   // the probe repeats itself with the base
                re_[m][(size_t)i] = q.real(); im_[m][(size_t)i] = -q.imag();
            }
        }
        prof_.assign((size_t)base_, 0.f); now_ = prof_;
        seen_ = false;
    }
    bool fits(const cf32* y, bool marked) {   // 2 K samples
        correlate(y + 2 * (k_ - base_), marked);
        if (!seen_) { seen_ = true; prof_ = now_; choose(); want_ = share(); return true; }
        const double s = share(), none = (double)active_.size() / base_;
        if (s < none + 0.45 * (want_ - none)) return false;
        for (size_t i = 0; i < prof_.size(); i++) prof_[i] += 0.25f * (now_[i] - prof_[i]);
        want_ += 0.25 * (s - want_);
        choose();
        return true;
    }
private:
    void correlate(const cf32* y, bool marked) {
        const float *pr = re_[marked].data(), *pi = im_[marked].data();
        double e = 0;
        for (int t = 0; t < 2 * base_; t++) e += std::norm(y[t]);
        const float g = e > 0 ? (float)(1 / (e * base_)) : 0;
        for (int l = 0; l < base_; l++) {
            const float *a = pr + (base_ - l), *b = pi + (base_ - l);   // symbol t - l
            float s[4] = {};
            for (int t = 0; t < base_; t++) {
                const float r0 = y[2 * t].real(), i0 = y[2 * t].imag(), r1 = y[2 * t + 1].real(), i1 = y[2 * t + 1].imag();
                s[0] += r0 * a[t] - i0 * b[t]; s[1] += r0 * b[t] + i0 * a[t];
                s[2] += r1 * a[t] - i1 * b[t]; s[3] += r1 * b[t] + i1 * a[t];
            }
            now_[(size_t)l] = g * (s[0] * s[0] + s[1] * s[1] + s[2] * s[2] + s[3] * s[3]);
        }
    }
    void choose() {
        auto s = prof_;
        std::nth_element(s.begin(), s.begin() + base_ / 2, s.end());
        const float top = *std::max_element(prof_.begin(), prof_.end()), limit = std::max(0.15f * top, 3 * s[(size_t)(base_ / 2)]);
        active_.clear();
        for (int l = 0; l < base_; l++) if (prof_[(size_t)l] >= std::min(limit, top)) active_.push_back(l);
    }
    double share() const { double s = 0; for (int l : active_) s += now_[(size_t)l]; return s; }

    int k_ = 0, base_ = 1;
    bool seen_ = false;
    double want_ = 1;
    std::vector<float> re_[2], im_[2], prof_, now_;
    std::vector<int> active_;
};

}   // namespace

std::string wbhfModeText(const WbhfMode& m) {
    if (!m.bandwidthKHz) return "";
    char b[200];
    std::snprintf(b, sizeof b, "%d kHz WID %d, %s%s%s, %d bit/s, %s interleaver, K %d", m.bandwidthKHz, m.wid, m.modulation.c_str(), m.codeRate.empty() ? "" : " ", m.codeRate.c_str(),
                  m.bitRate, m.interleaver.c_str(), m.constraintLength);
    return b;
}
ModeTuning wbhfTuning() {
    ModeTuning t;
    t.stdMode = 921; t.id = "wbhf"; t.name = "Wideband HF data (110D)";
    t.minMhz = 1.5; t.maxMhz = 30; t.defMhz = 8;
    t.sampleRate = 2000000; t.basebandHz = 1750000; t.bandwidthMhz = 0.048;
    t.minSampleRate = 12000;   // for 3 and 6 kHz; 48 kHz needs about 70 kS/s
    t.tuneOffsetHz = 60000;    // the radio's DC spike is beside the widest signal, also with the dial of a sideband radio tuned
    return t;
}

std::string wbhfSummary(const WbhfTelemetry& t) {
    if (t.state == 2) return "Wideband HF data: " + wbhfModeText(t.mode) + ", " + std::to_string(t.messageBytes) + " bytes";
    if (t.state == 1) return "Wideband HF data: preamble, " + wbhfModeText(t.mode);
    if (!t.messages.empty()) {
        const WbhfMessage& m = *t.messages.front();
        return "Wideband HF data: message of " + std::to_string(m.size) + " bytes" + (m.complete ? "" : ", cut off") + ", " + wbhfModeText(m.mode);
    }
    return "Wideband HF data: listening";
}

struct WbhfReceiver::Impl {
    mutable std::mutex mu;
    WbhfTelemetry tel;
    std::function<void(const std::string&)> log;
    Front::Config cfg;
    Front front;
    Watch watch;
    bool ready = false, news = false;
    double rate = 0, start = 0, lastPublish = 0, lastGood = -1e9;   // rate: of the stream; start: the time at which it began
    uint64_t ids = 0;
    std::vector<cf32> fresh;                 // from the front, not yet worked on
    std::vector<cf32> hist;                  // the newest 0.4 s of the stream
    int64_t histBase = 0;
    std::vector<Found> found;

    struct Held { std::vector<cf32> y; bool marked, fits; };
    struct Run {                             // one transmission
        Found f;
        bool begun = false, complete = false;
        int band = 0;
        double at = 0;                       // next symbol, samples of the stream
        int64_t frames = 0, units = 0;       // frames sampled, frames back from the equaliser
        std::deque<Held> held;               // since a probe was missing; at most a second
        std::deque<uint8_t> fits;            // of the frames in the equaliser
        std::deque<std::pair<double, bool>> probes;   // when, and was it there: the last second
        int missing = 0;                     // frames of this block that were not there
        uint32_t tailMissing = 0;            // blocks at the end that were mostly not there
        double snr = 0;
        int snrs = 0;
        WbhfMessage msg;
        std::vector<uint8_t> bytes;
    };
    std::unique_ptr<Run> run;
    Equalizer eq;                            // WID 1 - 13
    WalshReceiver walsh;                     // WID 0
    BlockCodec codec;
    EomFinder eom;
    ProbeCheck check;
    dsp::StrobeBank bank;
    int bankKHz = 0;
    dsp::BlockMixer mixer;
    std::vector<cf32> mixed, y, plain, plot; // mixed: the stream of this transmission with its carrier at 0
    int64_t mixedBase = 0;
    float gain = 1;
    std::vector<float> soft;
    std::vector<uint8_t> block;
    int period = 0;

    double now() const { return start + (rate > 0 ? (double)(histBase + (int64_t)hist.size()) / rate : 0); }
    bool walshRun() const { return run && run->f.mode.wid == 0; }
    const Tracking& tracking() const { return walshRun() ? walsh.tracking() : eq.tracking(); }
    DelayProfile delayProfile() const { return walshRun() ? walsh.delayProfile() : eq.delayProfile(); }
    int stretch() const { return walshRun() ? walsh.groupChips() : eq.frameSymbols(); }   // what is sampled at a time, symbols
    double symbolRate() const { return codec.bandwidthRow().symbolRate; }
    double sign() const { return cfg.place == Front::Place::Lower ? -1 : 1; }

    void build() {
        end();
        start = now();
        ready = std::isfinite(cfg.rate) && cfg.rate > 0 && std::isfinite(cfg.offsetHz) && front.configure(cfg);
        rate = ready ? front.rate() : 0;
        if (ready) watch.configure(rate, front.bands());
        fresh.clear(); hist.clear(); found.clear();
        histBase = 0; bankKHz = 0;
        tel.inputRate = cfg.rate;
        publish();
    }

    void work(const cf32* x, size_t n) {     // one step
        hist.insert(hist.end(), x, x + n);
        found.clear();
        watch.feed(x, n, found);
        for (const Found& f : found) preamble(f);
        if (run) {
            const double taken = (double)(histBase + (int64_t)hist.size());
            if (run->begun) { mix(x, n); receive(); }
            else if (taken >= run->f.dataStart + kSettleSec * rate) begin();
        }
        const size_t keep = (size_t)(kHistorySec * rate);
        if (hist.size() > 2 * keep) { const size_t cut = hist.size() - keep; hist.erase(hist.begin(), hist.begin() + (std::ptrdiff_t)cut); histBase += (int64_t)cut; }
        if (news || now() - lastPublish >= 0.25) publish();
    }

    void preamble(const Found& f) {
        const double symbol = kSymbolMs * 1e-3 * rate;
        if (run && run->f.mode.kHz == f.mode.kHz && std::fabs(run->f.dataStart - f.dataStart) < symbol / 2) {   // the same one, closer to the data
            if (!run->begun) { run->f = f; news = true; }
            return;
        }
        const double last = f.dataStart - f.count * 18 * symbol, first = last - (f.shortFixed ? 10 : 18) * symbol;
        if (run && run->begun) {             // data that look like a preamble: then the probes of the running transmission go on through it
            int there = 0, all = 0;
            for (const auto& [at, fits] : run->probes) if (at > first && at < last) { all++; there += fits; }
            if (2 * there > all) return;
        }
        if (run && !run->begun) {
            const double end = run->f.dataStart - run->f.count * 18 * symbol;
            if (first < end - symbol && f.score <= run->f.score) return;   // at the same time: the stronger one
        }
        end();
        run = std::make_unique<Run>();
        run->f = f;
        tel.preambles++;
        news = true;
        if (log) log("Wideband HF data: preamble, " + wbhfModeText(describe(f.mode)));
    }

    void begin() {
        Run& r = *run;
        r.begun = true;
        r.msg.mode = describe(r.f.mode);
        r.msg.timeSec = start + r.f.dataStart / rate;
        r.msg.wallTime = (int64_t)std::time(nullptr);
        news = true;
        const bool isWalsh = r.f.mode.wid == 0;
        const SearchBand* b = nullptr;
        for (const SearchBand& s : front.bands()) if (s.bw->kHz == r.f.mode.kHz) b = &s;
        if (!b || !codec.configure(r.f.mode) || !(isWalsh ? walsh.configure(r.f.mode) : eq.configure(r.f.mode))) { run.reset(); return; }
        const double over = rate / symbolRate();
        if (bankKHz != b->bw->kHz) {
            bankKHz = b->bw->kHz;
            bank.design(((int)std::ceil(kPulse * over) + 1) & ~1, [&](double t) { return std::fabs(t) < kPulse * over ? dsp::rrc(t / over, kRollOff) : 0.0; });
        }
        if (isWalsh) { soft.clear(); gain = 1; }
        else {
            check.configure(eq.probeSymbols());
            period = interleaver(r.f.mode.kHz, r.f.mode.wid, Intl::Long)->frames;   // the boundary of the long one, whatever is used
            soft.assign(codec.codedBits(), 0.f);
        }
        r.msg.blockBytes = (uint32_t)codec.inputBytes();
        eom.reset();
        plain.clear(); plot.clear();
        DataScrambler scr;                   // PSK without its scrambling, for the plot
        const bool psk = !isWalsh && bitsPerSymbol(codec.waveformRow().mod) <= 3;
        for (int i = 0; psk && i < (int)std::min<size_t>(kWbhfPoints, (size_t)eq.dataSymbols()); i++) plain.push_back(std::conj(constellation(Mod::Psk8)[(size_t)scr.next(3)]));
        r.at = r.f.dataStart - (isWalsh ? walsh.startChips(r.f.shortFixed) * over : 0);
        mixedBase = std::max<int64_t>(histBase, (int64_t)std::floor(r.at) - bank.half - 2);
        mixed.clear();
        mixer.set(-2 * math::kPi * (b->centreHz + r.f.hz) / rate);
        mixer.ph = 0;
        const size_t from = (size_t)(mixedBase - histBase);
        mix(&hist[from], hist.size() - from);
        receive();
    }

    void mix(const cf32* x, size_t n) {
        const size_t at = mixed.size();
        mixed.resize(at + n);
        mixer.mix(x, n, &mixed[at]);
    }

    // n symbols from r.at on into y; false: not all there yet
    bool sample(Run& r, int n, double step) {
        const double half = 0.5 * step * rate / symbolRate(), from = r.at - (double)mixedBase;
        if (from + 2 * n * half + bank.half + 2 > (double)mixed.size()) return false;
        y.resize((size_t)(2 * n));
        for (int i = 0; i < 2 * n; i += 2) {
            float v[4];
            const double p = from + i * half;
            bank.at2(mixed.data(), (int64_t)std::floor(p * 128 + 0.5), (int64_t)std::floor((p + half) * 128 + 0.5), &v[0], &v[1], &v[2], &v[3]);
            y[(size_t)i] = cf32(v[0], v[1]) * gain; y[(size_t)i + 1] = cf32(v[2], v[3]) * gain;
        }
        r.at += 2 * n * half;
        const int64_t done = (int64_t)(r.at - (double)mixedBase) - bank.half - 2;
        if (done > 65536) { mixed.erase(mixed.begin(), mixed.begin() + (std::ptrdiff_t)done); mixedBase += done; }
        return true;
    }

    void level() {
        double e = 0;
        for (const cf32& v : y) e += std::norm(v);
        gain = e > 0 ? (float)std::sqrt((double)y.size() / e) : 1.f;
        for (cf32& v : y) v *= gain;
    }

    void receiveWalsh() {
        Run& r = *run;
        if (!r.frames) {
            if (!sample(r, walsh.startChips(r.f.shortFixed), 1)) return;
            level();
            walsh.start(y.data(), r.f.shortFixed);
            r.frames = 1;
        }
        const int n = walsh.groupChips();
        while (sample(r, n, 1 + walsh.tracking().advance / n)) {
            r.frames++;
            walsh.push(y.data());
            takeWalsh(r);
            if (r.complete || walsh.gone()) { end(); return; }
        }
    }
    void takeWalsh(Run& r) {
        WalshReceiver::Unit u;
        while (!r.complete && walsh.next(u)) {
            soft.insert(soft.end(), u.soft.begin(), u.soft.end());
            r.units++;
            const size_t n = std::min<size_t>(u.chips.size(), kWbhfPoints);
            if (plot.size() + n > kWbhfPoints) plot.erase(plot.begin(), plot.begin() + (std::ptrdiff_t)(plot.size() + n - kWbhfPoints));
            plot.insert(plot.end(), u.chips.begin(), u.chips.begin() + (std::ptrdiff_t)n);
            if (!u.last) continue;
            if (u.len != codec.mode().len) {   // the preamble was misread
                Mode m = codec.mode();
                m.len = u.len;
                if (!codec.configure(m)) { soft.clear(); continue; }
                r.f.mode = m;
                r.msg.mode = describe(m);
                r.msg.blockBytes = (uint32_t)codec.inputBytes();
            }
            soft.resize(codec.codedBits(), 0.f);
            blockDone(r);
            soft.clear();
        }
    }

    void receive() {
        if (walshRun()) { receiveWalsh(); return; }
        Run& r = *run;
        const int k = eq.probeSymbols(), n = eq.frameSymbols();
        if (!r.frames) {
            gain = 1;
            if (!sample(r, k, 1)) return;
            level();
            check.fits(y.data(), false);
            eq.start(y.data());
            r.frames = 1;
        }
        while (sample(r, n, 1 + eq.tracking().advance / n)) {
            const bool marked = (r.frames - 1) % period == period - 2;
            r.frames++;
            const bool fits = check.fits(&y[(size_t)(2 * eq.dataSymbols())], marked);
            r.probes.emplace_back(r.at, fits);
            while (r.probes.front().first < r.at - rate) r.probes.pop_front();
            // A frame without its probe waits: when the transmission is over it must not spoil the channel estimates of the last good ones.
            const bool resume = fits && (r.held.size() < 2 || r.held.back().fits);
            if (!resume) {
                r.held.push_back({y, marked, fits});
                if (r.held.size() >= 4 && (double)r.held.size() * n / symbolRate() >= kPatienceSec) { end(); return; }
                continue;
            }
            for (const Held& h : r.held) { push(r, h.y.data(), h.marked, h.fits); if (r.complete) break; }
            r.held.clear();
            if (!r.complete) push(r, y.data(), marked, true);
            if (r.complete) { end(); return; }
        }
    }
    void push(Run& r, const cf32* x, bool marked, bool fits) {
        r.fits.push_back(fits);
        eq.push(x, marked);
        take(r);
    }

    void take(Run& r) {
        Equalizer::Frame f;
        while (!r.complete && eq.next(f)) {
            const int u = eq.dataSymbols(), unit = (int)(r.units++ % codec.units()), bits = codec.unitBits() / u;
            float* s = &soft[(size_t)(unit * codec.unitBits())];
            for (size_t p = 0; p < f.noise.size(); p++) {
                const int first = (int)p * f.piece;
                codec.demap(&f.symbols[(size_t)first], first, std::min(f.piece, u - first), f.noise[p], s + first * bits);
            }
            r.missing += !r.fits.front();
            r.fits.pop_front();
            plot.assign(f.symbols.begin(), f.symbols.begin() + (std::ptrdiff_t)std::min<size_t>(kWbhfPoints, f.symbols.size()));
            for (size_t i = 0; i < plain.size(); i++) plot[i] *= plain[i];
            if (unit == codec.units() - 1) blockDone(r);
        }
    }

    void blockDone(Run& r) {
        const auto q = codec.decode(soft.data(), block);
        const Ratio c = codec.waveformRow().rate;
        const double gone = (double)r.missing / codec.units(), left = 1 - (double)c.num / c.den;
        const bool good = q.counted > 0 && q.errors < 0.6 * noiseShare(c) * q.counted && gone < 0.6 * left;
        r.missing = 0;
        r.tailMissing = !good && (gone > 0.5 || !r.f.mode.wid) ? r.tailMissing + 1 : 0;
        WbhfMessage& m = r.msg;
        if (!good) { m.blocksBad++; if (m.badBlocks.size() < kWbhfBadListed) m.badBlocks.push_back(m.blocks); }
        m.blocks++;
        m.channelErrors += (uint64_t)q.errors; m.channelBits += (uint64_t)q.counted;
        (good ? tel.blocksOk : tel.blocksBad)++;
        tel.channelErrors += (uint64_t)q.errors; tel.channelBits += (uint64_t)q.counted;
        if (good) lastGood = now();
        r.snr += tracking().snrDb; r.snrs++;
        m.size += block.size();
        if (r.bytes.size() < kWbhfMessageBytes) r.bytes.insert(r.bytes.end(), block.begin(), block.begin() + (std::ptrdiff_t)std::min(block.size(), kWbhfMessageBytes - r.bytes.size()));
        if (const int64_t bitsBefore = eom.push(block.data(), block.size()); bitsBefore >= 0) {
            r.complete = true;
            m.size = (uint64_t)(bitsBefore + 7) / 8;
            r.bytes.resize((size_t)std::min<uint64_t>(r.bytes.size(), m.size));
            if (bitsBefore % 8 && r.bytes.size() == m.size) r.bytes.back() &= (uint8_t)(0xFF00 >> (bitsBefore % 8));
        }
        news = true;
    }

    // The message as it stands
    std::shared_ptr<const WbhfMessage> message(const Run& r, uint64_t id) const {
        auto p = std::make_shared<WbhfMessage>(r.msg);
        WbhfMessage& m = *p;
        m.id = id;
        m.complete = r.complete;
        m.snrDb = r.snrs ? (float)(r.snr / r.snrs) : r.f.snrDb;
        m.cfoHz = sign() * (r.f.hz + (r.snrs ? tracking().frequency : 0));
        m.durationSec = (double)r.units * (r.f.mode.wid ? eq.frameSymbols() : codec.unitSymbols()) / symbolRate();
        m.bytes = r.bytes;
        return p;
    }

    void end() {
        if (!run) return;
        Run& r = *run;
        if (r.begun && !r.f.mode.wid) {
            if (!r.complete) { walsh.finish(); takeWalsh(r); }
            if (!r.complete && !walsh.gone() && 2 * soft.size() >= codec.codedBits()) { soft.resize(codec.codedBits(), 0.f); blockDone(r); }
        } else if (r.begun) {
            r.held.clear();
            if (!r.complete) { eq.finish(); take(r); }
            const int over = (int)(r.units % codec.units());
            if (!r.complete && 2 * over >= codec.units()) {   // the last block is there for the most part
                std::fill(soft.begin() + over * codec.unitBits(), soft.end(), 0.f);
                r.missing += codec.units() - over;
                blockDone(r);
            }
        }
        if (!r.complete && r.tailMissing) {
            WbhfMessage& m = r.msg;
            m.blocks -= r.tailMissing; m.blocksBad -= r.tailMissing;
            while (!m.badBlocks.empty() && m.badBlocks.back() >= m.blocks) m.badBlocks.pop_back();
            m.size = (uint64_t)m.blocks * m.blockBytes;
            r.bytes.resize((size_t)std::min<uint64_t>(r.bytes.size(), m.size));
        }
        if (r.begun && r.msg.blocks > r.msg.blocksBad) {
            tel.messages.insert(tel.messages.begin(), message(r, ++ids));
            trim();
            if (log) {
                const WbhfMessage& m = *tel.messages.front();
                log("Wideband HF data: message of " + std::to_string(m.size) + " bytes" + (m.complete ? "" : ", cut off") + (m.blocksBad ? ", " + std::to_string(m.blocksBad) + " of " + std::to_string(m.blocks) + " blocks doubtful" : ""));
            }
        }
        news = true;
        tel.mode = describe(r.f.mode);
        run.reset();
    }
    void trim() {
        size_t all = 0, n = 0;
        for (; n < tel.messages.size() && n < kWbhfMessages; n++) { all += tel.messages[n]->bytes.size(); if (n && all > kWbhfAllBytes) break; }
        tel.messages.resize(n);
    }

    void publish() {
        tel.timeSec = lastPublish = now();
        tel.state = !run ? 0 : run->begun ? 2 : 1;
        tel.dataValid = tel.timeSec - lastGood < 5;
        tel.messageBytes = 0; tel.messageTail.clear(); tel.dataInSec = 0;
        if (run) {
            const Run& r = *run;
            tel.mode = describe(r.f.mode);
            tel.snrDb = r.f.snrDb; tel.cfoHz = sign() * r.f.hz;
            if (!r.begun) { tel.dataInSec = std::max(0.0, start + r.f.dataStart / rate - tel.timeSec); tel.clockPpm = tel.timingMs = 0; tel.constellation.clear(); tel.delayProfile.clear(); }
            else {
                const Tracking& t = tracking();
                if (r.units) tel.snrDb = t.snrDb;
                tel.cfoHz += sign() * t.frequency;
                tel.clockPpm = -t.advance / stretch() * 1e6;
                tel.timingMs = 1e3 * t.timing / symbolRate();
                const DelayProfile d = delayProfile();
                tel.delayProfile.assign(d.power.begin(), d.power.end());
                tel.delayFirstMs = 1e3 * d.firstSymbols / symbolRate();
                tel.delayStepMs = 500 / symbolRate();
                tel.constellation = plot;
                tel.messageBytes = r.msg.size;
                tel.messageTail.assign(r.bytes.end() - (std::ptrdiff_t)std::min<size_t>(4096, r.bytes.size()), r.bytes.end());
            }
        }
        news = false;
        tel.seq++;
    }
};

WbhfReceiver::WbhfReceiver() : p_(std::make_unique<Impl>()) {}
WbhfReceiver::~WbhfReceiver() = default;

void WbhfReceiver::configure(double rate) {
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->cfg.rate = rate;
    p_->build();
    if (!p_->ready) DIAG(731846, "The wideband HF data signal does not fit into the sample rate of %.0f Hz, so nothing is received.", rate);
}
void WbhfReceiver::setSignalOffset(double hz) {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (p_->cfg.offsetHz == hz) return;
    p_->cfg.offsetHz = hz;
    p_->build();
}
void WbhfReceiver::setBandwidthKhz(int kHz) {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (p_->cfg.kHz == kHz) return;
    p_->cfg.kHz = kHz;
    p_->build();
}
void WbhfReceiver::setPlacement(Place p) {
    std::lock_guard<std::mutex> lk(p_->mu);
    const Front::Place to = p == Place::Upper ? Front::Place::Upper : p == Place::Lower ? Front::Place::Lower : Front::Place::Centred;
    if (p_->cfg.place == to) return;
    p_->end();   // with the sign of the old place
    p_->cfg.place = to;
    p_->build();
}
bool WbhfReceiver::ready() const {
    std::lock_guard<std::mutex> lk(p_->mu);
    return p_->ready;
}
void WbhfReceiver::reset() {
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->build();
}
void WbhfReceiver::clearResults() {
    std::lock_guard<std::mutex> lk(p_->mu);
    WbhfTelemetry& t = p_->tel;
    t.messages.clear();
    t.preambles = t.blocksOk = t.blocksBad = t.channelErrors = t.channelBits = 0;
    p_->lastGood = -1e9;
    t.dataValid = false;
    t.seq++;
}
std::string WbhfReceiver::saveResults() const {
    std::lock_guard<std::mutex> lk(p_->mu);
    auto list = p_->tel.messages;
    if (const Impl::Run* r = p_->run.get(); r && r->msg.blocks > r->msg.blocksBad) list.insert(list.begin(), p_->message(*r, p_->ids + 1));
    return list.empty() ? std::string() : results::pack(list);
}
bool WbhfReceiver::loadResults(const std::string& blob) {
    std::lock_guard<std::mutex> lk(p_->mu);
    Impl& m = *p_;
    decltype(m.tel.messages) list;
    if (!results::unpack(blob, list)) return false;
    std::erase(list, nullptr);
    for (const auto& l : list) {   // numbers and times go on after the loaded ones
        m.ids = std::max(m.ids, l->id);
        m.start = std::max(m.start, l->timeSec + l->durationSec);
    }
    m.tel.messages = std::move(list);
    m.trim();
    m.publish();
    return true;
}
void WbhfReceiver::feed(const cf32* iq, size_t n) {
    if (!iq || !n) return;
    std::lock_guard<std::mutex> lk(p_->mu);
    Impl& m = *p_;
    if (!m.ready) return;
    const size_t step = (size_t)std::lround(m.rate * kStepSec);
    for (size_t k = 0; n > 0; iq += k, n -= k) {
        k = std::min<size_t>(n, 65536);
        m.front.process(iq, k, m.fresh);
        size_t at = 0;
        for (; at + step <= m.fresh.size(); at += step) m.work(&m.fresh[at], step);
        m.fresh.erase(m.fresh.begin(), m.fresh.begin() + (std::ptrdiff_t)at);
    }
}
bool WbhfReceiver::telemetry(WbhfTelemetry& out, uint64_t lastSeq) {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (p_->tel.seq <= lastSeq) return false;
    out = p_->tel;
    return true;
}
void WbhfReceiver::setLogCallback(std::function<void(const std::string&)> cb) {
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->log = std::move(cb);
}

}   // namespace dect2
