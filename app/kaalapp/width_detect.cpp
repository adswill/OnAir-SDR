// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "width_detect.h"
#include "dect2/dsp/resampler.h"
#include <algorithm>
#include <cmath>

namespace kaalapp {

using dect2::cf32;
using dect2::kaalm::ProfileId;

namespace {
constexpr double kBandEdgeDb = 6.0;
constexpr double kPi = 3.14159265358979323846;
constexpr int kClassRate[kClasses] = {48000, 96000, 192000, 384000, 768000, 1536000};
constexpr double kFillsSpan = 0.8;           // an occupied width this share of the input rate means the signal reaches past the edges
constexpr double kWindowSeconds = 0.5;       // one estimate per half second
constexpr float kCpThreshold = 0.08f;        // mean correlation at the symbol peak above the mean elsewhere
constexpr double kEdgeDb = 3.5;              // an occupied bin stands this far above the noise floor
constexpr double kMinPeakDb = 6.0;           // ... and the strongest part must stand this far above it, else there is no signal
constexpr double kMinWidthHz = 400;
constexpr double kWindowHalfHz = 40000;      // the detector looks this far either side of the tuned centre by default (an 80 kHz window)

// radix-2 FFT, in place
void fft(std::vector<cf32>& a) {
    const size_t n = a.size();
    for (size_t i = 1, j = 0; i < n; i++) {
        size_t bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) std::swap(a[i], a[j]);
    }
    for (size_t len = 2; len <= n; len <<= 1) {
        const double ang = -2 * kPi / (double)len;
        const cf32 wl((float)std::cos(ang), (float)std::sin(ang));
        for (size_t i = 0; i < n; i += len) {
            cf32 w(1, 0);
            for (size_t k = 0; k < len / 2; k++) {
                const cf32 u = a[i + k], v = a[i + k + len / 2] * w;
                a[i + k] = u + v; a[i + k + len / 2] = u - v;
                w *= wl;
            }
        }
    }
}

// Cyclic-prefix correlation at one class rate: |sum over the CP window of x[n] conj(x[n-N])| / energy, folded modulo the symbol length.
struct CpStage {
    int fs = 48000, N = 2048, L = 256, T = 2304;
    bool on = false;
    dect2::RationalResampler rs;
    std::vector<cf32> x;                 // resampled samples, the last N + L of the previous call kept in front
    std::vector<cf32> tmp;
    std::vector<double> acc;             // per symbol phase: sum of the correlation coefficient
    std::vector<uint32_t> cnt;
    uint64_t pos = 0;                    // absolute index of x[0]
    std::complex<double> S{0, 0};
    double E = 0;

    void init(int rate, double inRate) {
        fs = rate; N = (int)(2048LL * rate / 48000); L = (int)(256LL * rate / 48000); T = N + L;
        on = (inRate >= rate * 0.999 || rate <= 400000) && rs.configure(inRate, (double)rate);   // a class above the input rate (up to 384 kHz) is tested on the up-sampled signal: a signal clipped by a narrow radio still shows its cyclic prefix
        rs.reset();
        x.assign((size_t)(N + L), cf32(0, 0));
        pos = 0; S = {0, 0}; E = 0;
        acc.assign((size_t)T, 0.0); cnt.assign((size_t)T, 0);
    }
    void clearFold() { std::fill(acc.begin(), acc.end(), 0.0); std::fill(cnt.begin(), cnt.end(), 0u); }
    void feed(const cf32* iq, size_t n) {
        if (!on) return;
        tmp.clear();
        rs.process(iq, n, tmp);
        const size_t keep = (size_t)(N + L), old = x.size();
        x.insert(x.end(), tmp.begin(), tmp.end());
        for (size_t i = old; i < x.size(); i++) {
            if (i < (size_t)N) continue;
            const cf32 p = x[i] * std::conj(x[i - (size_t)N]);
            const double e = 0.5 * (std::norm(x[i]) + std::norm(x[i - (size_t)N]));
            S += std::complex<double>(p); E += e;
            if (i >= (size_t)(N + L)) {   // leave the window: the sample L back
                const size_t j = i - (size_t)L;
                S -= std::complex<double>(x[j] * std::conj(x[j - (size_t)N]));
                E -= 0.5 * (std::norm(x[j]) + std::norm(x[j - (size_t)N]));
            }
            if (E > 1e-12) {
                const size_t ph = (size_t)((pos + i) % (uint64_t)T);
                acc[ph] += std::min(1.0, (double)std::abs(S) / E);
                cnt[ph]++;
            }
        }
        if (x.size() > keep) {
            pos += x.size() - keep;
            x.erase(x.begin(), x.end() - (long)keep);
        }
    }
    // peak minus mean of the folded coefficient
    float score() const {
        double peak = 0, sum = 0;
        size_t m = 0;
        for (int k = 0; k < T; k++) {
            if (!cnt[(size_t)k]) continue;
            const double a = acc[(size_t)k] / cnt[(size_t)k];
            peak = std::max(peak, a); sum += a; m++;
        }
        return m ? (float)(peak - sum / (double)m) : 0.f;
    }
};
}  // namespace

struct WidthDetector::Impl {
    double inRate = 250000;
    CpStage st[kClasses];
    int nf = 4096;                       // spectrum FFT size
    std::vector<float> win;
    std::vector<double> psd;             // summed periodograms
    int frames = 0;
    std::vector<cf32> pend, fb;
    double sinceEst = 0;
    WidthResult res;

    void configure(double r) {
        inRate = r;
        nf = 1024;
        while (nf < 32768 && r / nf > 70.0) nf <<= 1;
        win.resize((size_t)nf);
        for (int i = 0; i < nf; i++) win[(size_t)i] = (float)(0.5 - 0.5 * std::cos(2 * kPi * i / nf));
        for (int c = 0; c < kClasses; c++) st[c].init(kClassRate[c], r);
        reset();
    }
    void reset() {
        psd.assign((size_t)nf, 0.0); frames = 0; pend.clear(); sinceEst = 0;
        for (auto& s : st) { s.rs.reset(); s.clearFold(); }
        const uint64_t seq = res.seq;
        res = WidthResult();
        res.seq = seq + 1;
    }
    void addFrames() {
        // up to a few frames per call keep the cost low at high input rates: the average only needs a few dozen frames
        while (pend.size() >= (size_t)nf) {
            if (frames < 48) {
                fb.assign(pend.begin(), pend.begin() + nf);
                for (int i = 0; i < nf; i++) fb[(size_t)i] *= win[(size_t)i];
                fft(fb);
                for (int i = 0; i < nf; i++) psd[(size_t)i] += (double)std::norm(fb[(size_t)i]);
                frames++;
            }
            pend.erase(pend.begin(), pend.begin() + nf);
        }
    }
    struct Run { double lo, hi, energy; };
    // Splits one occupied run where it looks like two signals: the deepest notch (a gap too narrow or too shallow to have split the run already) or the biggest
    // level step between the two sides, judged on the median level of 1 kHz blocks. false: it looks like one signal.
    bool splitRun(const std::vector<double>& db, const std::vector<double>& lin, double bin, const Run& r, Run& a, Run& b) const {
        constexpr double kNotchDb = 5.0, kStepDb = 6.0;
        const int k0 = (int)std::lround(r.lo / bin) + nf / 2, k1 = (int)std::lround(r.hi / bin) + nf / 2;
        const int blk = std::max(1, (int)std::lround(1000.0 / bin));
        const int m = (k1 - k0) / blk;
        if (m < 6 || k0 < 0 || k1 > nf) return false;
        std::vector<double> bl((size_t)m);
        for (int i = 0; i < m; i++) {
            double e = 0;
            for (int j = 0; j < blk; j++) e += lin[(size_t)(k0 + i * blk + j)];
            bl[(size_t)i] = 10 * std::log10(e / blk + 1e-30);
        }
        auto median = [&](int from, int to) {   // blocks [from, to)
            std::vector<double> v(bl.begin() + from, bl.begin() + to);
            std::sort(v.begin(), v.end());
            return v[v.size() / 2];
        };
        double best = 0;
        int cutLo = -1, cutHi = -1;   // the blocks of the left part end at cutLo, the right part starts at cutHi
        for (int s = 2; s <= m - 2; s++) {
            const double step = std::fabs(median(0, s) - median(s, m));
            if (step >= kStepDb && step > best) { best = step; cutLo = cutHi = s; }
        }
        for (int j = 2; j <= m - 3; j++) {
            const double depth = std::min(median(0, j), median(j + 1, m)) - bl[(size_t)j];
            if (depth >= kNotchDb && depth > best) { best = depth; cutLo = j; cutHi = j + 1; }
        }
        if (cutLo < 0) return false;
        auto part = [&](int from, int to, Run& o) {
            o.lo = ((double)(k0 + from * blk) - nf / 2) * bin; o.hi = ((double)(k0 + to * blk) - nf / 2) * bin; o.energy = 0;
            for (int k = k0 + from * blk; k < k0 + to * blk; k++) o.energy += lin[(size_t)k];
        };
        part(0, cutLo, a);
        part(cutHi, m, b);
        return true;
    }
    // occupied runs of the averaged spectrum, strongest first (frequencies relative to the tuned centre); `subs` (optional) gets the two parts of every run that
    // looks like two signals side by side, strongest first
    std::vector<Run> runs(std::vector<Run>* subs = nullptr) const {
        std::vector<Run> out;
        if (frames <= 0) return out;
        const double bin = inRate / nf;
        const int sw = std::max(1, (int)std::lround(300.0 / bin)) | 1;   // moving average of about 300 Hz
        std::vector<double> lin((size_t)nf), sm((size_t)nf), db((size_t)nf);
        for (int k = 0; k < nf; k++) lin[(size_t)k] = psd[(size_t)((k + nf / 2) % nf)] / frames;   // index 0 = -rate/2
        for (int k = 0; k < nf; k++) {
            double s = 0; int c = 0;
            for (int d = -sw / 2; d <= sw / 2; d++) { const int j = k + d; if (j >= 0 && j < nf) { s += lin[(size_t)j]; c++; } }
            sm[(size_t)k] = s / c;
            db[(size_t)k] = 10 * std::log10(sm[(size_t)k] + 1e-30);
        }
        std::vector<double> sorted(db);
        std::sort(sorted.begin(), sorted.end());
        const double floorDb = sorted[(size_t)(0.15 * nf)];
        if (sorted.back() - floorDb < kMinPeakDb) return out;
        // Only signals that reach into the default window around the tuned centre count (a neighbouring station further out is ignored); a signal that
        // starts inside the window and runs past its edge is measured to its real end, up to the whole span.
        const double winLo = -kWindowHalfHz, winHi = kWindowHalfHz;
        const int gap = std::max(1, (int)std::lround(1500.0 / bin));   // holes up to 1.5 kHz stay inside one signal
        // 1. coarse runs: everything a few dB above the noise floor
        const double thr0 = floorDb + kEdgeDb;
        struct Coarse { int lo, hi; };
        std::vector<Coarse> coarse;
        for (int k = 0; k < nf;) {
            if (db[(size_t)k] <= thr0) { k++; continue; }
            int hi = k, miss = 0;
            for (int j = k; j < nf && miss <= gap; j++) { if (db[(size_t)j] > thr0) { hi = j; miss = 0; } else miss++; }
            coarse.push_back({k, hi});
            k = hi + 1;
        }
        // 2. each coarse run is judged against its OWN level (a robust high percentile, so a single spike such as the tuner's centre spike does not count):
        // a strong narrow neighbour must not hide a weaker wide signal, and the edge is a fixed step below the in-band level, not far down the skirts.
        for (const Coarse& c : coarse) {
            const double cLo = ((double)c.lo - nf / 2) * bin, cHi = ((double)c.hi + 1 - nf / 2) * bin;
            if (cHi < winLo || cLo > winHi) continue;
            std::vector<double> v(db.begin() + c.lo, db.begin() + c.hi + 1);
            std::sort(v.begin(), v.end());
            const double ref = v[(size_t)(0.8 * (double)(v.size() - 1))];
            if (ref - floorDb < kMinPeakDb) continue;   // a weak bump in the noise is not a signal
            const double thr = std::max(thr0, ref - kBandEdgeDb);
            for (int k = c.lo; k <= c.hi;) {
                if (db[(size_t)k] <= thr) { k++; continue; }
                int lo = k, hi = k, miss = 0;
                double en = 0;
                for (int j = k; j <= c.hi && miss <= gap; j++) {
                    if (db[(size_t)j] > thr) { hi = j; miss = 0; en += lin[(size_t)j]; } else miss++;
                }
                Run r;
                r.lo = ((double)lo - nf / 2) * bin; r.hi = ((double)hi + 1 - nf / 2) * bin; r.energy = en;
                if (r.hi - r.lo >= kMinWidthHz && r.hi >= winLo && r.lo <= winHi) out.push_back(r);
                k = hi + 1;
            }
        }
        std::sort(out.begin(), out.end(), [](const Run& a, const Run& b) { return a.energy > b.energy; });
        if (out.size() > 2) out.resize(2);
        if (subs)
            for (const Run& r : out) {
                Run a, b;
                if (!splitRun(db, lin, bin, r, a, b)) continue;
                subs->push_back(a); subs->push_back(b);
            }
        if (subs) std::sort(subs->begin(), subs->end(), [](const Run& x, const Run& y) { return x.energy > y.energy; });
        return out;
    }
    void estimate() {
        WidthResult r;
        r.seq = res.seq + 1;
        for (int c = 0; c < kClasses; c++) {
            r.cpScore[c] = st[c].on ? st[c].score() : 0.f;
            r.classFound[c] = r.cpScore[c] >= kCpThreshold;
            st[c].clearFold();
        }
        std::vector<Run> subs;
        const std::vector<Run> rs = runs(&subs);
        if (!rs.empty()) { r.widthHz = rs[0].hi - rs[0].lo; r.centreHz = 0.5 * (rs[0].hi + rs[0].lo); r.fillsSpan = r.widthHz >= kFillsSpan * inRate; }
        const bool anyClass = std::any_of(r.classFound, r.classFound + kClasses, [](bool b) { return b; });
        // a signal that fills the span leaves no noise floor to measure its edges against: the cyclic prefix still shows it, and no band can be bounded
        if (anyClass && rs.empty()) r.fillsSpan = true;
        if (anyClass && !rs.empty()) {
            auto add = [&](double widthHz, size_t cap) {
                for (ProfileId id : WidthDetector::match(widthHz, r.classFound, cap))
                    if (std::find(r.candidates.begin(), r.candidates.end(), id) == r.candidates.end()) r.candidates.push_back(id);
            };
            add(rs[0].hi - rs[0].lo, 8);   // the strongest signal in the window first
            // A strong neighbour inside the window, or two signals the spectrum merges into one wide run, must not hide the wanted one: the parts of a run that
            // looks like two signals and the second run come next (a receiver for a neighbour that is not on the tuned centre simply never locks and is dropped).
            for (const Run& sb : subs) if (sb.hi - sb.lo >= kMinWidthHz) add(sb.hi - sb.lo, 4);
            if (rs.size() > 1) add(rs[1].hi - rs[1].lo, 4);
        }
        std::fill(psd.begin(), psd.end(), 0.0); frames = 0;
        res = std::move(r);
    }
};

WidthDetector::WidthDetector() : p_(new Impl) { p_->configure(250000); }
WidthDetector::~WidthDetector() = default;
void WidthDetector::configure(double r) { p_->configure(r > 1000 ? r : 250000); }
void WidthDetector::reset() { p_->reset(); }
const WidthResult& WidthDetector::result() const { return p_->res; }

void WidthDetector::feed(const cf32* iq, size_t n) {
    Impl& m = *p_;
    for (auto& s : m.st) s.feed(iq, n);
    // the spectrum: keep only what the next frames need
    if (m.frames < 48) {
        m.pend.insert(m.pend.end(), iq, iq + n);
        m.addFrames();
    } else {
        m.pend.clear();
    }
    m.sinceEst += (double)n / m.inRate;
    if (m.sinceEst >= kWindowSeconds) { m.sinceEst = 0; m.estimate(); }
}

int WidthDetector::classOf(int sampleRate) {
    int c = 0;
    while (c < kClasses - 1 && kClassRate[c] < sampleRate) c++;
    return c;
}

std::vector<ProfileId> WidthDetector::match(double widthHz, const bool classFound[kClasses], size_t maxCount) {
    struct C { ProfileId id; double d; };
    std::vector<C> c;
    if (!(widthHz > 0)) return {};   // no width measured: no candidate
    for (int stations = 1; stations <= dect2::kaalm::kMaxVariantStations; stations++)
        for (ProfileId id : dect2::kaalm::profileList(stations)) {
            const auto& p = dect2::kaalm::profileById(id);
            if (!p.available || !classFound[classOf(p.sampleRate)]) continue;
            const double d = std::fabs(p.widthHz() - widthHz);
            if (d <= std::max(1500.0, 0.10 * p.widthHz())) c.push_back({id, d});
        }
    std::sort(c.begin(), c.end(), [](const C& a, const C& b) { return a.d < b.d; });
    std::vector<ProfileId> out;
    for (size_t i = 0; i < c.size() && i < maxCount; i++) out.push_back(c[i].id);
    return out;
}

}  // namespace kaalapp
