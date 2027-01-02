// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Unknown signal reader, the live receiver (see sigreader_rx.h).
#include "dect2/sigreader/sigreader_rx.h"
#include "dect2/common/mathconst.h"
#include "dect2/dsp/fftutil.h"
#include "dect2/dsp/fir_dot.h"
#include "dect2/dsp/spin.h"
#include "dect2/sigreader/sigreader_demod.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <deque>
#include <memory>
#include <mutex>

namespace dect2::sigreader {
namespace {

constexpr double kStep = 0.2;        // seconds between looks
constexpr double kHistSec = 10;      // of channel samples kept, at most
constexpr size_t kHistMax = 1200000, kMeasureMax = 200000;
constexpr size_t kTrial = 6000;      // bits a candidate stream gets to show something
constexpr double kRetrySec = 15;     // and again after this long with nothing
constexpr size_t kTail = 16384;
constexpr double kFitMin = 200;      // the narrowest band to read in
// A 4-FSK out of data that repeats, or out of two signals in one look, has a low confidence (about 0.4): below this a short look is
// asked too, and such a verdict does not take over from a reading at once.
constexpr double kClear = 0.5;

struct Candidate {
    std::string name;
    std::unique_ptr<BitReader> reader = std::make_unique<BitReader>();
    Bits head, tail;                 // the first kShownBits, the last kTail
    size_t fed = 0;
    std::vector<TextFound> texts;
    bool hasResult() const { return !texts.empty() || !reader->frames().empty(); }
};

bool agrees(const Measurement& a, const Measurement& b) {
    if (a.family != b.family) return false;
    if (a.family == Family::Unknown) return true;
    if (std::fabs(a.symbolRate - b.symbolRate) > 0.01 * a.symbolRate) return false;
    return (a.family != Family::Fsk2 && a.family != Family::Fsk4) || std::fabs(a.shiftHz - b.shiftHz) <= 0.15 * a.shiftHz;
}

std::string hexOf(const std::vector<uint8_t>& d) {
    static const char* const h = "0123456789ABCDEF";
    std::string s;
    for (size_t i = 0; i < d.size() && i < 512; i++) { if (i) s += ' '; s += h[d[i] >> 4]; s += h[d[i] & 15]; }
    return s;
}

// One channel: its band moved to 0 Hz, at a rate that suits its width
struct Channel {
    double fs = 0, centre = 0, width = 0;             // centre from the input's
    double reach = 0;                                 // the signal is looked for this far to both sides
    double origin = 0;                                // signal time of sample 0
    std::vector<cf32> hist;                           // its last samples
    uint64_t base = 0;                                // index of hist[0]

    static int divider(double rate, double w) { return std::max(1, (int)(rate / std::max(1000.0, 3.2 * w))); }   // a narrow signal is measured badly with much noise around it
    void tune(double rate, double centreHz, double widthHz) {
        centre = centreHz; width = reach = widthHz;
        D = divider(rate, std::max(50.0, std::min(width, rate)));
        fs = rate / D; step = -2 * math::kPi * centre / rate;
        L = 1; taps2.clear();
        if (D > 1) {
            // only against aliases, flat up to 0.42 fs: the measuring part needs the noise around the signal as it was
            L = (int)std::min(16383.0, std::ceil(3.3 * rate / (0.16 * fs))) | 1;
            std::vector<float> h((size_t)L);
            const double fc = 0.5 * fs / rate;
            double sum = 0;
            for (int k = 0; k < L; k++) {
                const double t = k - L / 2, s = t == 0 ? 2 * fc : std::sin(2 * math::kPi * fc * t) / (math::kPi * t);
                h[(size_t)k] = (float)(s * (0.54 - 0.46 * std::cos(2 * math::kPi * k / (L - 1))));
                sum += h[(size_t)k];
            }
            for (float& v : h) v = (float)(v / sum);
            taps2 = firDoubleTaps(h.data(), L);
        }
    }
    void restart(double at) { pend.clear(); hist.clear(); base = 0; origin = at; phase = 0; }
    void input(const cf32* x, size_t n) {
        const size_t at = pend.size();
        pend.resize(at + n);
        dsp::spin(x, pend.data() + at, n, phase, step);
        phase = std::fmod(phase + step * (double)n, 2 * math::kPi);
        size_t i = 0;
        if (D == 1) { hist.insert(hist.end(), pend.begin(), pend.end()); pend.clear(); return; }
        for (; i + (size_t)L <= pend.size(); i += (size_t)D) hist.push_back(firDot(taps2.data(), &pend[i], L));
        pend.erase(pend.begin(), pend.begin() + (long)std::min(i, pend.size()));
    }
    void trim() {
        const size_t keep = std::min<size_t>(kHistMax, (size_t)secs(kHistSec));
        if (hist.size() <= keep + keep / 4) return;
        const size_t cut = hist.size() - keep;
        hist.erase(hist.begin(), hist.begin() + (long)cut);
        base += cut;
    }
    uint64_t end() const { return base + hist.size(); }
    uint64_t secs(double s) const { return (uint64_t)(s * fs); }
    double timeAt(uint64_t i) const { return origin + (double)i / fs; }
    uint64_t indexAt(double t) const { return t > origin ? (uint64_t)((t - origin) * fs + 0.5) : 0; }
    size_t bytes() const { return (hist.capacity() + pend.capacity()) * sizeof(cf32); }

private:
    int D = 1, L = 1;
    double phase = 0, step = 0;
    std::vector<float> taps2;
    std::vector<cf32> pend;                           // input waiting for the filter
};

// The averaged spectrum of the user's channel, about 1 s of it, and the strongest signal's band in it
class BandFinder {
public:
    struct Band { double centre = 0, width = 0; bool alone = true; };   // width 0: nothing there; alone: no second signal
    void clear() { std::fill(S_.begin(), S_.end(), 0.f); looks_ = 0; }
    int looks() const { return looks_; }
    void add(const cf32* x, size_t n, double fs, bool fine) {   // fine: a smoother average, at a higher cost
        size_t N = 32;
        while (N < 4096 && 2 * N <= 0.064 * fs && 2 * N <= n) N *= 2;
        if (S_.size() != N) {
            S_.assign(N, 0.f); win_.resize(N); buf_.resize(N); looks_ = 0;
            for (size_t i = 0; i < N; i++) win_[i] = (float)(0.5 - 0.5 * std::cos(2 * math::kPi * ((double)i + 0.5) / (double)N));
            fft_ = std::make_unique<Fft>((int)N);
        }
        fs_ = fs;
        for (float& v : S_) v *= 0.8f;
        for (size_t at = 0; at + N <= n; at += fine ? N / 2 : N / 4 * 3) {
            for (size_t i = 0; i < N; i++) buf_[i] = x[at + i] * win_[i];
            fft_->forward(buf_.data());
            for (size_t i = 0; i < N; i++) S_[i] += std::norm(buf_[i]);
        }
        looks_++;
    }
    // Its middle lies in +-width/2, its edges may lie outside. pairs: lines of like strength are one signal's (the two tones of a
    // frequency keying); without it they are taken for neighbours.
    Band find(double width, bool pairs) const {
        const int N = (int)S_.size();
        if (N == 0) return {};
        const double bin = fs_ / N;
        const int edge = std::min(N / 2 - 2, (int)(std::max(0.42 * fs_, std::min(0.5 * fs_, 0.5 * width)) / bin));
        const int reach = std::min(edge, (int)(width / bin));
        std::vector<float> all, A;
        for (int k = -edge; k <= edge; k++) all.push_back(S_[(size_t)((k + N) % N)]);
        for (int k = -reach; k <= reach; k++) A.push_back((S_[(size_t)((k - 1 + N) % N)] + S_[(size_t)((k + N) % N)] + S_[(size_t)((k + 1 + N) % N)]) / 3);
        std::nth_element(all.begin(), all.begin() + (long)all.size() / 4, all.end());
        const float floor = std::max(1e-30f, all[all.size() / 4]);
        const float top = *std::max_element(A.begin(), A.end());
        if (!(top > kStands * floor)) return {};
        const float on = std::max(2.f * floor, 0.004f * top);
        struct Part { int a, b; double power; float peak; int lines; };
        std::vector<Part> parts;
        for (int i = 0; i < (int)A.size(); i++) {
            if (A[(size_t)i] <= on) continue;
            Part p{i, i, 0, 0, 1};
            for (; i < (int)A.size() && A[(size_t)i] > on; i++) { p.b = i; p.power += A[(size_t)i] - floor; p.peak = std::max(p.peak, A[(size_t)i]); }
            parts.push_back(p);
        }
        for (bool more = true; more;) {
            more = false;
            for (size_t i = 0; i + 1 < parts.size(); i++) {
                Part &p = parts[i], &q = parts[i + 1];
                const int gap = q.a - p.b - 1, wp = p.b - p.a + 1, wq = q.b - q.a + 1;
                const bool like = std::max(p.peak, q.peak) < 4 * std::min(p.peak, q.peak) && std::max(p.power, q.power) < 4 * std::min(p.power, q.power);
                if (gap > std::max(2, like ? (wp + wq) / 4 : std::min(wp, wq) / 2) && !(pairs && like && gap <= 12 * std::min(wp, wq))) continue;
                p = {p.a, q.b, p.power + q.power, std::max(p.peak, q.peak), p.lines + q.lines};
                parts.erase(parts.begin() + (long)i + 1);
                more = true;
                break;
            }
        }
        const Part* best = nullptr;
        for (const Part& p : parts)
            if (std::fabs(0.5 * (p.a + p.b) - reach) * bin <= 0.5 * width + bin && p.peak > kStands * floor && (!best || p.power > best->power)) best = &p;
        if (!best) return {};
        bool alone = true;
        for (const Part& p : parts) alone &= &p == best || p.peak <= kStands * floor || p.power < 0.02 * best->power;
        return {(0.5 * (best->a + best->b) - reach) * bin, std::max(1, best->b - best->a - 1) * bin, alone};   // less the two bins the averaging adds
    }

private:
    static constexpr float kStands = 3;               // over the floor: noise alone stays under 2
    std::vector<float> S_, win_;
    std::vector<cf32> buf_;
    std::unique_ptr<Fft> fft_;
    double fs_ = 0;
    int looks_ = 0;
};

}  // namespace

struct SigReaderRx::Impl {
    mutable std::mutex lock;
    Telemetry pub;                                    // under lock
    std::atomic<bool> wantReset{false}, wantClear{false};
    double wantCentre = 0, wantWidth = 12500;         // under lock
    std::atomic<size_t> bytes{0};

    double rate = 0;
    Channel wide, fit;                                // the user's width; the signal's own band inside it, made from wide's samples
    Channel* ch = &wide;                              // the one read in; every index below counts its samples
    uint64_t inCount = 0;

    // the search for the signal's own band
    BandFinder finder;
    uint64_t searched = 0;                            // index in wide
    int attempt = 0;
    double nextFit = 0;                               // signal time

    // the look for a signal
    uint64_t looked = 0;
    bool active = false;
    uint64_t start = 0, fresh = 0, lastOn = 0;        // channel indices: first heard, after the last quiet, last heard

    // measuring
    Measurement cur, pendM;
    bool reading = false;
    int wins = 0, against = 0, blanks = 0, unknowns = 0;   // for the pending verdict: looks that agree, disagree, show nothing
    uint64_t nextMeasure = 0, pendFrom = 0, pendAt = 0, heldTo = 0;   // heldTo: the last look that fitted a reading

    // reading
    uint64_t readFrom = 0, nextDemod = 0, lastReset = 0;
    double lastT = -1;
    std::deque<std::pair<double, cf32>> syms;         // the last accepted: time and symbol
    std::vector<Candidate> cand;
    size_t chosen = 0;
    int challenger = 0, repeatSeen = 0, repeatLen = 0, lastRepeat = 0;
    uint64_t frameNext = 0;
    double quality = 0;
    std::deque<FrameRead> frames;
    std::vector<ReadItem> list;

    double now() const { return inCount / std::max(1.0, rate); }
    double inBand() const { return ch == &fit ? fit.centre : 0; }   // of ch, from the user's centre
    double timeAt(uint64_t i) const { return ch->timeAt(i); }
    uint64_t secs(double s) const { return ch->secs(s); }

    void tune() {
        double centre, width;
        { std::lock_guard<std::mutex> g(lock); centre = wantCentre; width = wantWidth; }
        if (rate <= 0) return;
        wide.tune(rate, centre, width);
        wide.restart(now());                          // a new band or a reset counts from 0 again
        ch = &wide; fit = Channel();
        finder.clear(); searched = 0; attempt = 0; nextFit = 0;
        looked = 0; active = false; start = fresh = lastOn = heldTo = 0;
        drop();
    }
    // go on in the other channel: every index keeps its time
    void use(Channel& to) {
        if (ch == &to) return;
        const Channel& from = *ch;
        for (uint64_t* i : {&looked, &start, &fresh, &lastOn, &heldTo, &nextMeasure}) *i = std::min(to.end(), to.indexAt(from.timeAt(*i)));
        ch = &to;
    }
    // The signal's own band: the reader goes on there, from where the signal was first heard. Nothing read after some seconds: twice as
    // wide, then the user's width, then a new look at the spectrum, where every second time two lines count as two signals.
    void refit(double t) {
        const int step = attempt % 3;
        const BandFinder::Band b = step < 2 ? finder.find(wide.width, attempt % 6 < 3) : BandFinder::Band();
        const double w = std::max(kFitMin, (step ? 2.2 : 1.1) * b.width);
        attempt++;
        if (b.width > 0 && (Channel::divider(wide.fs, w) > 1 || !b.alone)) {   // else the user's channel suits it
            const double from = std::max(wide.timeAt(wide.base), timeAt(fresh) - kStep);
            use(wide);
            fit = Channel();
            fit.tune(wide.fs, b.centre, w);
            if (!b.alone) fit.reach = std::max(0.5 * kFitMin, 0.55 * w);   // the neighbour stays out
            fit.restart(from);
            const size_t at = (size_t)(wide.indexAt(from) - wide.base);
            fit.input(wide.hist.data() + at, wide.hist.size() - at);
            use(fit);
        } else use(wide);
        drop();
        nextFit = t + 4200 / ch->fs + 4;
    }
    void search() {
        const size_t n = (size_t)wide.secs(kStep);
        if (reading) { searched = wide.end(); if (finder.looks()) finder.clear(); return; }
        for (; searched + n <= wide.end(); searched += n)
            if (searched >= wide.base) finder.add(wide.hist.data() + (searched - wide.base), n, wide.fs, active);
    }
    void drop() {   // forget what is being read
        reading = false; wins = 0; unknowns = 0; cand.clear(); syms.clear(); frames.clear(); cur = Measurement(); lastT = -1;
        chosen = 0; challenger = 0; repeatSeen = repeatLen = lastRepeat = 0; frameNext = 0; quality = 0; nextMeasure = 0;
    }
    void toList() {
        if (!reading) return;
        ReadItem it;
        it.timeSec = timeAt(readFrom); it.lengthSec = std::max(0.0, (double)(lastOn - std::min(lastOn, readFrom)) / ch->fs);
        it.family = cur.family; it.symbolRate = cur.symbolRate; it.shiftHz = cur.shiftHz; it.carrierHz = inBand() + cur.carrierHz;
        if (chosen < cand.size() && !cand[chosen].texts.empty()) {
            const TextFound& t = cand[chosen].texts[0];
            it.codeName = t.how(); it.text = t.text.substr(0, 400);
        }
        it.frames = (int)frames.size(); it.frameBits = repeatLen;
        list.push_back(std::move(it));
        if (list.size() > kListMax) list.erase(list.begin());
    }

    // Is there anything above the noise? The floor is the lower fifth of the spectrum's bins, so it follows neither the signal nor a level
    // of the whole window.
    bool present(const cf32* x, size_t n) const {
        int N = 256;
        while ((size_t)N > n) N /= 2;
        Fft fft(N);
        cf32 b[256];
        float P[256] = {};
        for (size_t at = 0; at + N <= n; at += N / 2) {
            for (int i = 0; i < N; i++) b[i] = x[at + (size_t)i] * (float)(0.5 - 0.5 * std::cos(2 * math::kPi * (i + 0.5) / N));
            fft.forward(b);
            for (int i = 0; i < N; i++) P[i] += std::norm(b[i]);
        }
        const int half = std::max(2, std::min(N / 2 - 2, (int)(ch->reach / ch->fs * N)));
        std::vector<float> in;
        for (int k = -half; k <= half; k++) in.push_back(P[(k + N) % N]);
        std::nth_element(P, P + N / 5, P + N);
        const float floor = std::max(1e-30f, P[N / 5]);
        float peak = 0;
        for (size_t i = 1; i + 1 < in.size(); i++) peak = std::max(peak, (in[i - 1] + in[i] + in[i + 1]) / 3);
        return peak > 4.5f * floor;
    }

    void look() {
        const size_t n = (size_t)secs(kStep);
        const uint64_t from = looked;
        looked += n;
        search();
        if (from < ch->base) return;
        // a narrow signal in a wide channel shows only in the finer spectrum; one look of noise alone can pass there
        const bool own = present(ch->hist.data() + (from - ch->base), n), fine = !own && !reading && ch == &wide && finder.looks() >= 3 && finder.find(wide.width, true).width > 0;
        if (own || fine) {
            if (!active) { active = true; start = fresh = own ? from : from - std::min<uint64_t>(from, 3 * n);   // that spectrum is slow
                nextMeasure = from + secs(1.0); nextFit = timeAt(from) + 1.0; attempt = 0; }
            else if (from > lastOn + secs(0.5)) fresh = from;
            lastOn = from + n;
        } else if (active && from + n > lastOn + secs(std::max(1.5, 3 * cur.burstPeriodSec))) {
            toList(); drop(); active = false; use(wide); finder.clear();
        }
        if (!active) return;
        if (reading) nextFit = timeAt(looked) + 1.0;   // for when it is lost
        else if (timeAt(looked) >= nextFit && !wins && finder.looks() >= 5) { refit(timeAt(looked)); nextMeasure = looked; }
        const uint64_t t = looked;
        if (t >= nextMeasure && t <= lastOn + secs(0.5)) measure(t);
        if (reading && t >= nextDemod) demod(t);
    }

    void measure(uint64_t t) {
        const double need = cur.symbolRate > 0 ? 200 / cur.symbolRate : 0;
        const double win = std::max(4200 / ch->fs, reading ? std::max(2.0, std::min(6.0, need)) : 4.0);   // the measuring part wants 4096 samples
        uint64_t from = std::max(fresh, t > secs(win) ? t - secs(win) : 0);
        if (t - from > kMeasureMax && (double)kMeasureMax / ch->fs >= 2) from = t - kMeasureMax;
        from = std::max(from, ch->base);
        if (t - from < std::max<uint64_t>(4096, secs(0.9))) { nextMeasure = t + secs(0.4); return; }
        Measurement m = measureSignal(ch->hist.data() + (from - ch->base), (size_t)(t - from), ch->fs, 0, ch->reach);
        // data that goes round and round turns a long look's spectrum into lines, which reads as nothing or as levels that are not
        // there, and so does a look with two signals in it: a short look then
        const uint64_t brief = std::max<uint64_t>(4096, secs(0.5));
        const bool none = m.family == Family::Unknown;
        if ((none || m.confidence < kClear) && t - from > brief + brief / 2) {   // only of use from 400 baud up: 200 symbols
            const Measurement q = measureSignal(ch->hist.data() + (t - brief - ch->base), (size_t)brief, ch->fs, 0, ch->reach);
            if (q.family != Family::Unknown && (none || q.confidence >= kClear) && q.symbolRate * (double)brief / ch->fs >= 200) {
                m = q; from = t - brief;
            }
        }
        const double age = (double)(t - fresh) / ch->fs;
        nextMeasure = t + secs(reading ? 1.6 : age < 5 ? 0.6 : 1.5);
        if (reading && agrees(cur, m)) { cur = m; wins = 0; unknowns = 0; heldTo = t; return; }
        if (m.family == Family::Unknown) {
            if (wins && ++blanks >= 4) wins = 0;   // a look every 0.4 s while one is pending
            if (wins) nextMeasure = t + secs(0.4);
            if (reading && !wins && ++unknowns >= 3) { toList(); drop(); nextMeasure = t + secs(1.5); }
            return;
        }
        blanks = 0;
        nextMeasure = t + secs(0.4);
        if (!wins || !agrees(pendM, m)) {
            // one look that says something else does not take the pending verdict's place, two do (a sure one beats an unsure one at once)
            if (!wins || ++against >= 2 || (m.confidence >= kClear && pendM.confidence < kClear)) { pendM = m; pendFrom = from; pendAt = t; wins = 1; against = 0; }
            return;
        }
        against = 0;
        ++wins;
        // two looks that lie almost on each other are one piece of evidence: an unsure verdict has to hold for some seconds
        if (!reading || std::max(m.confidence, pendM.confidence) >= kClear || t >= pendAt + secs(2.0)) {
            toList();
            // a new signal is read from where it was first heard, not from the look that knew it: its first words are kept
            const uint64_t first = reading ? pendFrom : std::min(pendFrom, std::max(fresh, heldTo));
            drop();
            cur = m; reading = true;
            readFrom = first; nextDemod = t; lastReset = t;
            nextMeasure = t + secs(1.6);
        }
    }

    void demod(uint64_t t) {
        nextDemod = t + secs(0.8);
        const double rs = cur.symbolRate;
        const double want = std::max(1.4, std::min(6.0, 0.8 + 600 / rs));
        const uint64_t lo = std::max(readFrom, ch->base);
        uint64_t from = t > secs(want) ? std::max(lo, t - secs(want)) : lo;
        if (lastT < 0) from = lo;
        if (t <= from) return;
        Demodulated d = demodulate(ch->hist.data() + (from - ch->base), (size_t)(t - from), ch->fs, cur);
        const double t0 = (double)from / ch->fs, limit = (double)t / ch->fs - 8 / rs;
        const bool psk = cur.family == Family::Bpsk || cur.family == Family::Qpsk || cur.family == Family::Psk8;
        const int M = cur.family == Family::Bpsk ? 2 : cur.family == Family::Qpsk ? 4 : 8;
        std::vector<Bits> add;
        for (Burst& b : d.bursts) {
            // the carrier's phase sits on any of M places: take the one that matches the symbols already read
            if (psk && !syms.empty()) {
                cf32 sum(0, 0);
                size_t j = 0;
                for (size_t i = 0; i < b.symbols.size(); i++) {
                    const double at = t0 + b.time[i];
                    while (j < syms.size() && syms[j].first < at - 0.4 / rs) j++;
                    if (j < syms.size() && syms[j].first < at + 0.4 / rs) sum += b.symbols[i] * std::conj(syms[j].second);
                }
                if (math::mag(sum) > 0) {
                    const double turn = std::round(std::arg(sum) * M / (2 * math::kPi)) * 2 * math::kPi / M;
                    const cf32 back((float)std::cos(turn), (float)-std::sin(turn));
                    for (cf32& z : b.symbols) z *= back;
                }
            }
            Burst part;
            if (!syms.empty()) part.symbols.push_back(syms.back().second);   // for the streams of phase changes
            const size_t lead = part.symbols.size();
            for (size_t i = 0; i < b.symbols.size(); i++) {
                const double at = t0 + b.time[i];
                if (at <= lastT + 0.5 / rs || at > limit) continue;
                part.symbols.push_back(b.symbols[i]);
                syms.push_back({at, b.symbols[i]});
                lastT = at;
            }
            const size_t fresh_ = part.symbols.size() - lead;
            if (!fresh_) continue;
            sliceSymbols(cur.family, part);
            quality = std::max(0.0, std::min(1.0, 1 - part.evm));
            const size_t bitsPer = cur.family == Family::Psk8 ? 3 : cur.family == Family::Qpsk || cur.family == Family::Fsk4 ? 2 : 1;
            if (cand.size() < part.streams.size()) {
                cand.resize(part.streams.size());
                for (size_t k = 0; k < cand.size(); k++) cand[k].name = part.streams[k].name;
            }
            add.resize(cand.size());
            for (size_t k = 0; k < part.streams.size(); k++) {
                const Bits& s = part.streams[k].bits;
                const size_t take = std::min(s.size(), fresh_ * bitsPer);   // the lead symbol gives none of its own
                add[k].insert(add[k].end(), s.end() - (long)take, s.end());
            }
        }
        while (syms.size() > 2048) syms.pop_front();
        read(add, t);
    }

    void read(const std::vector<Bits>& add, uint64_t t) {
        bool any = false;
        for (const Candidate& c : cand) any |= c.hasResult();
        if (!any && t > lastReset + secs(kRetrySec)) {
            lastReset = t;
            for (Candidate& c : cand) { c.reader->reset(); c.fed = 0; }
        }
        for (size_t k = 0; k < add.size() && k < cand.size(); k++) {
            Candidate& c = cand[k];
            const Bits& b = add[k];
            if (b.empty()) continue;
            if (c.head.size() < kShownBits) c.head.insert(c.head.end(), b.begin(), b.begin() + (long)std::min(b.size(), kShownBits - c.head.size()));
            c.tail.insert(c.tail.end(), b.begin(), b.end());
            if (c.tail.size() > kTail) c.tail.erase(c.tail.begin(), c.tail.end() - (long)kTail);
            if (c.fed >= kTrial && !c.hasResult()) continue;
            const size_t n = std::min<size_t>(b.size(), 16000);
            c.reader->push(b.data(), n);
            c.fed += n;
            c.texts = c.reader->texts();
        }
        // which stream to show: a new one has to be clearly better, twice
        auto worth = [&](const Candidate& c) { return (c.texts.empty() ? 0 : c.texts[0].score) + 100.0 * std::min<size_t>(20, c.reader->frames().size()); };
        size_t best = chosen < cand.size() ? chosen : 0;
        for (size_t k = 0; k < cand.size(); k++) if (worth(cand[k]) > worth(cand[best])) best = k;
        if (best != chosen && chosen < cand.size() && worth(cand[best]) > worth(cand[chosen]) + 10) {
            if (worth(cand[chosen]) == 0 || ++challenger >= 2) { chosen = best; challenger = 0; frames.clear(); frameNext = 0; }
        } else challenger = 0;
        if (chosen >= cand.size()) return;
        for (const HdlcFrame& f : cand[chosen].reader->frames()) {
            if (f.firstBit < frameNext) continue;
            frameNext = f.firstBit + 1;
            frames.push_back({timeAt(t), f.checkBits, hexOf(f.data)});
            if (frames.size() > kFramesMax) frames.pop_front();
        }
        // the repeating frame: the same length twice before it is shown
        Repeat r = findRepeat(cand[chosen].tail);
        for (size_t k = 0; !r.length && k < cand.size(); k++) r = findRepeat(cand[k].tail);
        if (r.length) {
            repeatSeen = r.length == lastRepeat ? repeatSeen + 1 : 1;
            lastRepeat = r.length;
            if (repeatSeen >= 2) repeatLen = r.length;
        }
    }

    void publish() {
        Telemetry t;
        t.timeSec = now();
        t.state = reading ? Telemetry::State::Reading : active ? Telemetry::State::Found : Telemetry::State::Listening;
        if (active) { t.bandOffsetHz = inBand(); t.bandWidthHz = std::min(ch->width, rate); }
        if (reading) {
            t.family = cur.family; t.confidence = cur.confidence; t.symbolRate = cur.symbolRate; t.shiftHz = cur.shiftHz;
            t.carrierHz = inBand() + cur.carrierHz; t.bandwidthHz = cur.bandwidthHz; t.snrDb = cur.snrDb; t.why = cur.why;
            t.burstLengthSec = cur.burstLengthSec; t.burstPeriodSec = cur.burstPeriodSec; t.quality = quality;
            t.levels = cur.family == Family::Fsk2 || cur.family == Family::Fsk4 || cur.family == Family::Ook;
            for (size_t i = syms.size() > kPicturePoints ? syms.size() - kPicturePoints : 0; i < syms.size(); i++) t.points.push_back(syms[i].second);
            t.frameBits = repeatLen;
            if (chosen < cand.size()) {
                const Candidate& c = cand[chosen];
                t.streamName = c.name;
                const size_t row = repeatLen > 0 ? (size_t)repeatLen : 64;
                for (size_t i = 0; i < c.head.size(); i += row) {
                    std::string s;
                    for (size_t j = i; j < std::min(c.head.size(), i + row); j++) s += (char)('0' + c.head[j]);
                    t.bitRows.push_back(std::move(s));
                }
                if (!c.texts.empty()) {
                    const TextFound& f = c.texts[0];
                    t.text = f.text.size() > 4000 ? f.text.substr(f.text.size() - 4000) : f.text;
                    while (!t.text.empty() && (t.text[0] & 0xC0) == 0x80) t.text.erase(0, 1);
                    t.codeName = f.how(); t.textScore = f.score;
                    t.textSure = std::min(1.0, f.score / (2 * kMinTextScore));
                }
            }
            t.frames.assign(frames.begin(), frames.end());
        }
        t.list = list;
        size_t b = wide.bytes() + fit.bytes() + syms.size() * sizeof(syms[0]);
        for (const Candidate& c : cand) b += c.head.capacity() + c.tail.capacity() + c.fed / 8;
        bytes = b;
        std::lock_guard<std::mutex> g(lock);
        t.seq = pub.seq + 1;
        pub = std::move(t);
    }

    void push(const cf32* x, size_t n) {
        if (wantClear.exchange(false)) list.clear();
        if (wantReset.exchange(false)) tune();
        if (rate <= 0 || !x) return;
        bool looks = false;
        // in pieces, so that a long block is handled like short ones
        const size_t piece = std::max<size_t>(1024, (size_t)(0.1 * rate));
        for (size_t o = 0; o < n; o += piece) {
            const size_t m = std::min(piece, n - o), had = wide.hist.size();
            inCount += m;
            wide.input(x + o, m);
            if (ch == &fit) fit.input(wide.hist.data() + had, wide.hist.size() - had);
            while (looked + secs(kStep) <= ch->end()) { look(); looks = true; }
            wide.trim(); fit.trim();
        }
        if (looks) publish();
    }
};

SigReaderRx::SigReaderRx() : p_(std::make_unique<Impl>()) {}
SigReaderRx::~SigReaderRx() = default;
void SigReaderRx::configure(double inputRateHz) { p_->rate = inputRateHz; p_->inCount = 0; p_->wantReset = false; p_->tune(); p_->publish(); }
void SigReaderRx::setBand(double centreHz, double widthHz) {
    std::lock_guard<std::mutex> g(p_->lock);
    if (centreHz == p_->wantCentre && widthHz == p_->wantWidth) return;
    p_->wantCentre = centreHz; p_->wantWidth = widthHz; p_->wantReset = true;
}
void SigReaderRx::push(const cf32* x, size_t n) { p_->push(x, n); }
void SigReaderRx::reset() { p_->wantReset = true; }
void SigReaderRx::clearResults() { p_->wantClear = true; }
size_t SigReaderRx::memoryBytes() const { return p_->bytes; }
bool SigReaderRx::telemetry(Telemetry& out, uint64_t lastSeq) const {
    std::lock_guard<std::mutex> g(p_->lock);
    if (p_->pub.seq == lastSeq) return false;
    out = p_->pub;
    return true;
}

}  // namespace dect2::sigreader
