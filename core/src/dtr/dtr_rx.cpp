// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Motorola DTR hop follower (see dtr_rx.h). Sine-window FFT frames with 50% overlap (the window squared sums to one, so the energy of a burst adds up linearly
// over frames); every FFT bin belongs to the nearest grid channel; a channel's power is the mean of its bins. Floor: follows down fast, up slowly, only while
// the channel is quiet. A burst starts 10 dB over the floor and ends below 6 dB for two frames. Burst length = energy / plateau power (corrects the edge frames).
#include "dect2/dtr/dtr_rx.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstring>
#include <deque>
#include <numeric>

namespace dect2 {

namespace {
constexpr double kOnDb = 10.0, kOffDb = 6.0;
constexpr int kHang = 2, kKeep = 300, kMapKeep = 600, kMinBursts = 6, kMinChannels = 3;
constexpr double kMaxBurstSec = 2.0, kActiveSec = 3.0;

struct Burst { double t0 = 0, dur = 0, db = 0, offHz = 0, rmsHz = 0; int ch = 0; };

void fft(std::vector<std::complex<float>>& a) {
    const size_t n = a.size();
    for (size_t i = 1, j = 0; i < n; i++) {
        size_t bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) std::swap(a[i], a[j]);
    }
    for (size_t len = 2; len <= n; len <<= 1) {
        const double ang = -2.0 * M_PI / (double)len;
        const std::complex<float> wl((float)std::cos(ang), (float)std::sin(ang));
        for (size_t i = 0; i < n; i += len) {
            std::complex<float> w(1.f, 0.f);
            for (size_t k = 0; k < len / 2; k++) {
                const std::complex<float> u = a[i + k], v = a[i + k + len / 2] * w;
                a[i + k] = u + v; a[i + k + len / 2] = u - v;
                w *= wl;
            }
        }
    }
}

double median(std::vector<double> v) {
    if (v.empty()) return 0;
    std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
    return v[v.size() / 2];
}
} // namespace

struct DtrReceiver::Impl {
    struct Chan {
        bool inSpan = false, on = false;
        double floor = 0;
        int hang = 0;
        double t0 = 0;                 // start of the first frame's owned interval
        std::vector<float> pw;         // frame powers over the floor during the burst
        double sumP = 0, sumPf = 0, sumPf2 = 0;
        int lastOn = 0;
    };
    double fs = 0, dial = 915e6, offset = 0, hopSec = 0;
    size_t N = 0;
    bool isReady = false;
    std::vector<float> win;
    std::vector<std::complex<float>> buf, fr;
    size_t pos = 0, since = 0;
    uint64_t samples = 0, frames = 0;
    std::vector<int> binCh;            // bin -> channel (-1: none)
    std::vector<float> binOff;         // bin -> frequency from its channel's nominal centre
    std::vector<Chan> ch;
    std::deque<Burst> hs[kDtrHopsets];
    uint64_t nBursts[kDtrHopsets] = {}, ok = 0, bad = 0;
    std::vector<std::vector<int>> order = std::vector<std::vector<int>>(kDtrHopsets);
    std::vector<std::vector<bool>> seenCh = std::vector<std::vector<bool>>(kDtrHopsets, std::vector<bool>(kDtrPerHopset, false));
    std::deque<DtrBurstPt> map;
    std::deque<double> offs;
    double lastEndT[kDtrHopsets];
    double noiseAcc = 0; uint64_t noiseN = 0;
    // cached period scan
    double cPeriod[kDtrHopsets] = {}, cCoh[kDtrHopsets] = {};
    uint64_t cAt[kDtrHopsets] = {}; double cAtT[kDtrHopsets] = {};
    bool cDone[kDtrHopsets] = {};
    int covered = 0;
    double covLo = 0, covHi = 0;
    std::function<void(const std::string&)> log;

    Impl() { for (double& d : lastEndT) d = -1e9; }

    void configure(double rate) {
        fs = rate; isReady = false;
        if (fs < dtrTuning().minSampleRate - 1) return;
        N = 64; while ((double)N < fs / 5000.0 && N < 8192) N <<= 1;
        hopSec = (double)(N / 2) / fs;
        win.resize(N);
        for (size_t i = 0; i < N; i++) win[i] = (float)std::sin(M_PI * ((double)i + 0.5) / (double)N);
        buf.assign(N, std::complex<float>(0, 0)); fr.assign(N, std::complex<float>(0, 0));
        isReady = true;
        rebuild();
        resetState();
    }
    void rebuild() {
        if (!isReady) return;
        const double base = dial - offset;                  // the frequency of 0 Hz of the input
        ch.assign(kDtrChannels, Chan());
        covered = 0; covLo = 1e18; covHi = 0;
        for (int m = 0; m < kDtrChannels; m++) {
            const double rel = dtrChannelHz(m) - base;
            if (std::fabs(rel) + 25e3 <= 0.45 * fs) {
                ch[m].inSpan = true; covered++;
                covLo = std::min(covLo, dtrChannelHz(m) - 25e3); covHi = std::max(covHi, dtrChannelHz(m) + 25e3);
            }
        }
        if (!covered) covLo = covHi = 0;
        binCh.assign(N, -1); binOff.assign(N, 0.f);
        const double binHz = fs / (double)N;
        for (size_t k = 0; k < N; k++) {
            const double f = (k < N / 2 ? (double)k : (double)k - (double)N) * binHz + base;
            const int m = (int)std::lround((f - kDtrFirstHz) / kDtrStepHz);
            if (m < 0 || m >= kDtrChannels || !ch[m].inSpan) continue;
            binCh[k] = m; binOff[k] = (float)(f - dtrChannelHz(m));
        }
    }
    void resetState() {
        pos = 0; since = 0; samples = 0; frames = 0;
        std::fill(buf.begin(), buf.end(), std::complex<float>(0, 0));
        for (Chan& c : ch) { c.on = false; c.floor = 0; c.hang = 0; c.pw.clear(); }
        clearAll();
    }
    void clearAll() {
        for (int h = 0; h < kDtrHopsets; h++) {
            hs[h].clear(); nBursts[h] = 0; order[h].clear(); seenCh[h].assign(kDtrPerHopset, false);
            lastEndT[h] = -1e9; cDone[h] = false; cPeriod[h] = cCoh[h] = 0; cAt[h] = 0; cAtT[h] = 0;
        }
        ok = bad = 0; map.clear(); offs.clear(); noiseAcc = 0; noiseN = 0;
    }

    void feed(const cf32* x, size_t n) {
        if (!isReady) return;
        for (size_t i = 0; i < n; i++) {
            buf[pos] = std::complex<float>(x[i].real(), x[i].imag());
            pos = (pos + 1) % N; samples++;
            if (++since >= N / 2) { since = 0; if (samples >= N) frame(); }
        }
    }

    void frame() {
        for (size_t i = 0; i < N; i++) fr[i] = buf[(pos + i) % N] * win[i];
        fft(fr);
        frames++;
        const double tEnd = (double)samples / fs;
        const double owned0 = tEnd - 0.5 * (double)N / fs - 0.5 * hopSec;     // the interval this frame stands for
        std::vector<double> sum(kDtrChannels, 0.0), cnt(kDtrChannels, 0.0), s1(kDtrChannels, 0.0), s2(kDtrChannels, 0.0);
        for (size_t k = 0; k < N; k++) {
            const int m = binCh[k]; if (m < 0) continue;
            const double p = std::norm(fr[k]);
            sum[m] += p; cnt[m] += 1; s1[m] += p * binOff[k]; s2[m] += p * (double)binOff[k] * binOff[k];
        }
        for (int m = 0; m < kDtrChannels; m++) {
            Chan& c = ch[m];
            if (!c.inSpan || cnt[m] < 2) continue;
            const double P = sum[m] / cnt[m];
            if (c.floor <= 0) c.floor = std::max(P, 1e-20);
            const double f = std::max(c.floor, 1e-20);
            // spill from a much stronger neighbour channel (an off-grid transmitter leaks into the next 50 kHz) is not a burst of this channel
            const bool spill = (m > 0 && cnt[m - 1] > 0 && sum[m - 1] / cnt[m - 1] > 4.0 * P) || (m + 1 < kDtrChannels && cnt[m + 1] > 0 && sum[m + 1] / cnt[m + 1] > 4.0 * P);
            const double db = spill ? -100.0 : 10 * std::log10(std::max(P, 1e-20) / f);
            if (!c.on) {
                if (db >= kOnDb) {
                    c.on = true; c.hang = 0; c.t0 = owned0; c.lastOn = 0;
                    c.pw.assign(1, (float)(P - f)); c.sumP = sum[m]; c.sumPf = s1[m]; c.sumPf2 = s2[m];
                } else {
                    c.floor += (P < c.floor ? 0.3 : 0.002) * (P - c.floor);
                    noiseAcc += 10 * std::log10(std::max(c.floor, 1e-20)); noiseN++;
                }
            } else {
                c.pw.push_back((float)std::max(P - f, 0.0));
                if (db >= kOffDb) { c.hang = 0; c.lastOn = (int)c.pw.size() - 1; c.sumP += sum[m]; c.sumPf += s1[m]; c.sumPf2 += s2[m]; }
                else if (++c.hang >= kHang) { endBurst(m, c.floor); }
                else if ((double)c.pw.size() * hopSec > kMaxBurstSec) { c.on = false; c.pw.clear(); bad++; }   // a steady carrier, not a hop
            }
        }
    }

    void endBurst(int m, double floor) {
        Chan& c = ch[m];
        c.on = false;
        const int nf = c.lastOn + 1;
        std::vector<float> p(c.pw.begin(), c.pw.begin() + nf);
        c.pw.clear();
        if (nf < 2) { bad++; return; }
        std::vector<double> sorted(p.begin(), p.end());
        const double plateau = std::max(nf >= 3 ? median(sorted) : *std::max_element(p.begin(), p.end()), 1e-20);
        double e = 0; for (float v : p) e += v;
        double dur = std::min((double)nf, e / plateau) * hopSec;
        if (dur > kMaxBurstSec) { bad++; return; }
        Burst b;
        b.ch = m; b.dur = dur;
        const double firstFrac = std::clamp((double)p[0] / plateau, 0.0, 1.0);
        b.t0 = c.t0 + hopSec * (1.0 - firstFrac);
        b.db = 10 * std::log10(std::max(plateau, 1e-20) / std::max(floor, 1e-20) + 1.0);
        const double cen = c.sumPf / std::max(c.sumP, 1e-30);
        b.offHz = cen;
        b.rmsHz = std::sqrt(std::max(c.sumPf2 / std::max(c.sumP, 1e-30) - cen * cen, 0.0));
        const int h = dtrHopsetOf(m) - 1;
        hs[h].push_back(b); if ((int)hs[h].size() > kKeep) hs[h].pop_front();
        nBursts[h]++; ok++;
        order[h].push_back(dtrIndexInHopset(m)); if (order[h].size() > 64) order[h].erase(order[h].begin());
        seenCh[h][dtrIndexInHopset(m)] = true;
        lastEndT[h] = b.t0 + b.dur;
        offs.push_back(b.offHz); if (offs.size() > 400) offs.pop_front();
        DtrBurstPt pt; pt.tSec = (float)b.t0; pt.durMs = (float)(b.dur * 1e3); pt.db = (float)b.db; pt.ch = m;
        map.push_back(pt); if ((int)map.size() > kMapKeep) map.pop_front();
    }

    // the period the burst starts of one hopset fit: scan, take the longest period that scores near the best (shorter ones are its fractions), refine
    void scanPeriod(int h) {
        const size_t n = std::min<size_t>(hs[h].size(), 120);
        std::vector<double> t; for (size_t i = hs[h].size() - n; i < hs[h].size(); i++) t.push_back(hs[h][i].t0);
        cPeriod[h] = cCoh[h] = 0;
        if (n < 8) return;
        auto score = [&](double p) {
            double sc = 0, ss = 0;
            for (double v : t) { const double a = 2 * M_PI * v / p; sc += std::cos(a); ss += std::sin(a); }
            return std::sqrt(sc * sc + ss * ss) / (double)t.size();
        };
        const double pmin = std::max(3 * hopSec, 5e-4), pmax = 0.5;
        std::vector<double> ps, sc;
        for (double p = pmin; p <= pmax; p *= 1.0015) { ps.push_back(p); sc.push_back(score(p)); }
        const double best = *std::max_element(sc.begin(), sc.end());
        if (best < 0.5) return;
        int pick = -1;
        for (int i = (int)ps.size() - 2; i >= 1; i--)
            if (sc[i] >= 0.9 * best && sc[i] >= sc[i - 1] && sc[i] >= sc[i + 1]) { pick = i; break; }
        if (pick < 0) return;
        double bp = ps[pick], bs = sc[pick];
        for (double d = -0.003; d <= 0.003; d += 0.00005) { const double p = ps[pick] * (1 + d), s = score(p); if (s > bs) { bs = s; bp = p; } }
        cPeriod[h] = bp; cCoh[h] = bs;
    }

    bool telemetry(DtrTelemetry& o, uint64_t lastSeq) {
        const double now = (double)samples / std::max(fs, 1.0);
        o = DtrTelemetry();
        o.seq = frames + 1;
        o.timeSec = now; o.inputRate = fs; o.centreHz = dial;
        o.coverLoMhz = covLo / 1e6; o.coverHiMhz = covHi / 1e6; o.channelsCovered = covered;
        o.noiseDb = noiseN ? (float)(noiseAcc / (double)noiseN) : -120;
        o.blocksOk = ok; o.blocksBad = bad;
        {   std::vector<double> v(offs.begin(), offs.end()); o.freqOffsetHz = median(v); o.cfoHz = o.freqOffsetHz; }
        std::vector<int> act;
        for (int h = 0; h < kDtrHopsets; h++) {
            DtrHopsetInfo& r = o.hop[h];
            r.hopset = h + 1; r.bursts = nBursts[h];
            r.channelsSeen = (int)std::count(seenCh[h].begin(), seenCh[h].end(), true);
            r.order.assign(order[h].begin(), order[h].end());
            if (hs[h].empty()) continue;
            std::vector<double> d, l, w;
            for (const Burst& b : hs[h]) { d.push_back(b.dur); l.push_back(b.db); w.push_back(b.rmsHz); }
            r.dwellMs = median(d) * 1e3; r.levelDb = median(l);
            r.devEstHz = median(w) / std::sqrt(5.25);          // 8 equal-step levels (+-0.5 ... +-3.5 steps): rms = step x sqrt(5.25). An estimate.
            r.lastHeardAgoSec = std::max(0.0, now - lastEndT[h]);
            r.active = nBursts[h] >= (uint64_t)kMinBursts && r.channelsSeen >= kMinChannels && r.lastHeardAgoSec < kActiveSec;
            if (!r.active) continue;
            if (!cDone[h] || (nBursts[h] >= cAt[h] + 16 && now - cAtT[h] >= 1.0)) { scanPeriod(h); cDone[h] = true; cAt[h] = nBursts[h]; cAtT[h] = now; }
            if (cCoh[h] >= 0.6 && cPeriod[h] > 0) { r.hopRate = 1.0 / cPeriod[h]; r.coherence = cCoh[h]; }
            act.push_back(h);
        }
        for (size_t i = 0; i < act.size(); i++) {
            DtrHopsetInfo& r = o.hop[act[i]]; r.group = (int)i + 1;
            for (size_t j = 0; j < act.size(); j++) {
                if (i == j) continue;
                for (size_t a = hs[act[i]].size() > 40 ? hs[act[i]].size() - 40 : 0; a < hs[act[i]].size() && !r.overlapsOther; a++)
                    for (size_t b = hs[act[j]].size() > 40 ? hs[act[j]].size() - 40 : 0; b < hs[act[j]].size(); b++) {
                        const Burst &x = hs[act[i]][a], &y = hs[act[j]][b];
                        if (x.t0 < y.t0 + y.dur && y.t0 < x.t0 + x.dur) { r.overlapsOther = true; break; }
                    }
            }
        }
        o.hopsetsActive = (int)act.size();
        o.state = !act.empty() ? 2 : (ok ? 1 : 0);
        o.dataValid = ok > 0;
        { std::vector<double> l; for (int h : act) l.push_back(o.hop[h].levelDb); o.snrDb = (float)median(l); }
        o.map.assign(map.begin(), map.end());
        return o.seq != lastSeq;
    }
};

DtrReceiver::DtrReceiver() : p_(new Impl) {}
DtrReceiver::~DtrReceiver() = default;
void DtrReceiver::configure(double r) { p_->configure(r); if (p_->isReady && p_->log) p_->log("DTR: following the 902 - 928 MHz hop channels"); }
void DtrReceiver::setSignalOffset(double hz) { p_->offset = hz; p_->rebuild(); }
void DtrReceiver::setDialFreqHz(double hz) { if (hz > 0) { p_->dial = hz; p_->rebuild(); } }
bool DtrReceiver::ready() const { return p_->isReady; }
void DtrReceiver::reset() { p_->resetState(); }
void DtrReceiver::feed(const cf32* x, size_t n) { p_->feed(x, n); }
bool DtrReceiver::telemetry(DtrTelemetry& o, uint64_t s) { return p_->telemetry(o, s); }
void DtrReceiver::clearResults() { p_->clearAll(); }
std::string DtrReceiver::saveResults() const { return std::string(); }
bool DtrReceiver::loadResults(const std::string&) { return false; }
void DtrReceiver::setLogCallback(std::function<void(const std::string&)> cb) { p_->log = std::move(cb); }

ModeTuning dtrTuning() {
    ModeTuning t;
    t.stdMode = 914; t.id = "dtr"; t.name = "Motorola DTR (900 MHz FHSS)";
    t.minMhz = 902; t.maxMhz = 928; t.defMhz = 915.0;
    t.sampleRate = 20000000;
    t.basebandHz = 0;
    t.bandwidthMhz = 20;
    t.minSampleRate = 1000000;
    t.tuneOffsetHz = 0;
    return t;
}

} // namespace dect2
