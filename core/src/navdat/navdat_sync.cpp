// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// NAVDAT front end and detector (see navdat_sync.h).
#include "dect2/navdat/navdat_sync.h"
#include "dect2/common/mathconst.h"
#include "dect2/drm/drm_fft.h"
#include "dect2/dsp/decim_fir.h"
#include "dect2/dsp/exact_resampler.h"
#include "dect2/dsp/fftutil.h"
#include "dect2/dsp/strobe_bank.h"
#include <algorithm>
#include <array>
#include <cmath>

namespace dect2::navdat {

namespace {
// Low pass for taking every second sample, with the edge at a quarter of the input rate. a: of the window 1 - a - b + a cos + b cos 2: 0.46, 0 is steep (-50 dB), 0.5, 0.08 clean (-75 dB)
std::vector<float> halfTaps(int half, double a, double b) {
    std::vector<float> h;
    for (int i = -half; i <= half; i++) {
        const double x = math::kPi * i / 2, c = math::kPi * i / (half + 1), w = 1 - a - b + a * std::cos(c) + b * std::cos(2 * c);
        h.push_back((float)(w * (i ? std::sin(x) / x : 1.0) / 2));
    }
    return h;
}
}

// ---------------------------------------------------------------- front end
struct FrontEnd::Impl {
    double rate = kRate, offset = 0;
    std::vector<cf32> step, mid;       // the step being gathered
    size_t have = 0;
    dsp::BlockMixer mixer;
    bool useCoarse = false, useFine = false, useHalf = false;
    dsp::DecimFir coarse, fine, half;
    ExactResampler resamp;

    void configure(double r) {
        rate = r;
        step.assign((size_t)std::max(1.0, std::round(r / 100)), cf32(0, 0));
        have = 0;
        mixer.ph = 0;
        setOffset(offset);
        // the boxcars have their zeros where other signals would fold onto this one: below -100 dB in the first filter, -70 dB in the second
        const int d1 = (int)(r / 300e3);
        if ((useCoarse = d1 > 1)) { coarse.configure(dsp::cicTaps(3, d1), d1); r /= d1; }
        const int d2 = (int)(r / 48e3);
        if ((useFine = d2 > 1)) { fine.configure(dsp::cicTaps(4, d2), d2); r /= d2; }
        if ((useHalf = r >= 48e3)) { half.configure(halfTaps(11, 0.5, 0.08), 2); r /= 2; }   // halves the work of the resampler
        resamp = ExactResampler();
        resamp.configure(r, kRate, 32);
    }
    void setOffset(double hz) { offset = hz; mixer.set(-2 * math::kPi * hz / rate); }

    void run(std::vector<cf32>& out) {
        const cf32* x = step.data();
        size_t n = step.size();
        dsp::cleanPower(x, n, step.data(), 16.f);
        if (mixer.step != 0 || mixer.ph != 0) mixer.mix(x, n, step.data());
        if (useCoarse) { const auto& y = coarse.process(x, n); x = y.data(); n = y.size(); }
        if (useFine) { const auto& y = fine.process(x, n); x = y.data(); n = y.size(); }
        if (useHalf) { const auto& y = half.process(x, n); x = y.data(); n = y.size(); }
        resamp.process(x, n, out);
    }
};

FrontEnd::FrontEnd() : p_(std::make_unique<Impl>()) { p_->configure(kRate); }
FrontEnd::~FrontEnd() = default;
void FrontEnd::configure(double rate) { p_->configure(rate); }
void FrontEnd::setSignalOffset(double hz) { p_->setOffset(hz); }
void FrontEnd::feed(const cf32* x, size_t n, std::vector<cf32>& out) {
    while (n > 0) {
        const size_t k = std::min(n, p_->step.size() - p_->have);
        std::copy_n(x, k, p_->step.begin() + (ptrdiff_t)p_->have);
        x += k; n -= k;
        if ((p_->have += k) == p_->step.size()) { p_->run(out); p_->have = 0; }
    }
}

// ---------------------------------------------------------------- detector
namespace {
constexpr int kModes = 3, kWidths = 4, kStreams = 3;
constexpr float kDecay = 0.75f;        // of the guard interval correlation, per frame
constexpr float kGuardMin = 11.f;      // nats from which the symbols are looked at
constexpr float kSyncTry = 7.f;        // a synchronisation symbol that is worth a look at the pilots behind it
// What makes a hit. The pilots come back every third (mode C: second) symbol, so they say little about where the frame starts: the synchronisation symbol
// alone must do, with the strength and the delay that the pilots have. And steady carriers are in step with themselves, which is why the pilots also have to agree
// carrier against carrier.
constexpr float kSyncMin = 9.f, kPilotMin = 5.f, kSumMin = 22.f, kAllMin = 30.f;
constexpr float kSyncShare = 0.5f;     // of the score that the strength of the pilots promises: the pilots of another width or place look a little like a sequence too
constexpr float kPilotShare = 0.15f;   // the same the other way round; low because several paths share the carriers. The sequences of 5 and 10 kHz have a middle in common
constexpr float kSyncClear = 20.f;     // a synchronisation symbol without doubt
constexpr int64_t kHintLen = 10 * (int64_t)kRate;
constexpr double kMaxOffset = 410;     // Hz
constexpr int kFade = 16;              // neighbouring symbols may overlap in the first samples of the guard interval

// n values hold a share m of their power in one direction: the chance that noise does as well is e^-score
float score(double m, double n) { return (float)(-(n - 1) * std::log(1 - std::clamp(m, 0.0, 1 - 1e-6))); }

constexpr int kHalf1 = 23, kHalf2 = 11;

// What a sample has in common with the one a useful part earlier, folded over the length of a symbol
struct Fold {
    int nu = 0, ng = 0, len = 0, syms = 0;                 // in samples of the stream
    std::vector<float> re, im, e0, e1;
    std::vector<double> sr, si, s0, s1;                    // running sums
    float w = 0, w2 = 0;
    void configure(const ModeParams& p, int dec) {
        nu = p.nu / dec; ng = p.ng / dec; len = p.symLen() / dec; syms = p.ns;
        reset();
    }
    void reset() { for (auto* v : {&re, &im, &e0, &e1}) v->assign((size_t)len, 0.f); w = w2 = 0; }
    void add(const cf32* x) {                              // a frame; x[-nu] must be there
        for (auto* v : {&re, &im, &e0, &e1}) for (float& a : *v) a *= kDecay;
        w = w * kDecay + 1; w2 = w2 * kDecay * kDecay + 1;
        float *r = re.data(), *i = im.data(), *a = e0.data(), *b = e1.data();
        for (int s = 0; s < syms; s++, x += len) {
            const float* p = reinterpret_cast<const float*>(x);
            const float* q = reinterpret_cast<const float*>(x - nu);
            for (int k = 0; k < len; k++) {
                const float pr = p[2 * k], pi = p[2 * k + 1], qr = q[2 * k], qi = q[2 * k + 1];
                r[k] += pr * qr + pi * qi; i[k] += pi * qr - pr * qi;
                a[k] += pr * pr + pi * pi; b[k] += qr * qr + qi * qi;
            }
        }
    }
    // The best place of the guard interval's copy (its first sample) and the turn over a useful part
    float best(int& at, double& turn) {
        auto sums = [&](const std::vector<float>& v, std::vector<double>& s) {
            s.resize((size_t)(2 * len + 1));
            s[0] = 0;
            for (int k = 0; k < 2 * len; k++) s[(size_t)k + 1] = s[(size_t)k] + v[(size_t)(k < len ? k : k - len)];
        };
        sums(re, sr); sums(im, si); sums(e0, s0); sums(e1, s1);
        const int h = ng / 2, rest = len - 2 * ng;
        double top = 0;
        for (int k = 0; k < len; k++) {
            auto win = [&](const std::vector<double>& s, int from, int n) { from = (from + len) % len; return s[(size_t)(from + n)] - s[(size_t)from]; };
            // a steady carrier gives the same everywhere: what is found away from the place is taken off
            const double mr = (sr[(size_t)len] - win(sr, k - h, 2 * ng)) / rest, mi = (si[(size_t)len] - win(si, k - h, 2 * ng)) / rest;
            const double cr = win(sr, k, ng) - ng * mr, ci = win(si, k, ng) - ng * mi;
            const double e = win(s0, k, ng) * win(s1, k, ng), m = e > 0 ? (cr * cr + ci * ci) / e : 0;
            if (m > top) { top = m; at = k; turn = std::atan2(ci, cr); }
        }
        // what is taken off has noise of its own
        return score(top * rest / (rest + ng), (double)ng * syms * w * w / w2);
    }
};
}

struct Detector::Impl {
    struct PerWidth {
        int K = 0;
        std::vector<int8_t> sync;
        struct Pilot { int k, row; float sign; };
        std::vector<Pilot> pilots;     // the carriers that have pilots; the sign of one does not change with time
        int fft = 0;                   // index of its Fft
    };
    struct PerMode {
        ModeParams p;
        PerWidth w[kWidths];
        std::unique_ptr<drm::DrmFft> fft;
        Fold fold[kStreams];
        int64_t searched = 0;          // symbols that start before this have been looked at
    };
    PerMode mode[kModes];
    std::vector<Fft> ffts;             // 32 .. 512
    dsp::DecimFir half1, half2;
    std::vector<cf32> buf, str[kStreams];      // the last kHistory samples and the frame being gathered; the streams: history and a frame
    int64_t total = 0;                 // samples up to the end of the last complete frame
    size_t have = 0;
    int64_t clearAt = -1;              // the last clear synchronisation symbol without pilots
    dsp::BlockMixer mixer;
    std::vector<cf32> sym, spec, z, sum;
    std::vector<double> pw;
    std::vector<Hit> hits, found;      // found: in this frame, in every mode
    Hit last;                          // the last one reported

    explicit Impl(const Assumptions& a) {
        for (int n = 32; n <= 512; n *= 2) ffts.emplace_back(n);
        for (int m = 0; m < kModes; m++) {
            PerMode& pm = mode[m];
            pm.p = modeParams((Mode)m);
            pm.fft = std::make_unique<drm::DrmFft>(pm.p.nu);
            for (int s = 0; s < kStreams; s++) pm.fold[s].configure(pm.p, 1 << s);
            for (int w = 0; w < kWidths; w++) {
                PerWidth& pw1 = pm.w[w];
                pw1.K = edgeCarrier((Mode)m, (Width)w);
                pw1.sync = syncSequence((Mode)m, (Width)w);
                while (ffts[(size_t)pw1.fft].size() < 2 * (2 * pw1.K + 1)) pw1.fft++;
                for (int k = -pw1.K; k <= pw1.K; k++) for (int r = 0; r < pm.p.pilotRows; r++)
                    if (isPilot((Mode)m, 2 + r, k)) pw1.pilots.push_back({k, r, (float)pilotSign((Mode)m, pw1.K, 2 + r, k, a)});
            }
        }
        half1.configure(halfTaps(kHalf1, 0.46, 0), 2);
        half2.configure(halfTaps(kHalf2, 0.46, 0), 2);
        reset();
    }

    void reset() {
        buf.assign((size_t)(kHistory + kFrameLen), cf32(0, 0));
        for (int s = 0; s < kStreams; s++) str[s].assign((size_t)((kFrameLen + 320) >> s), cf32(0, 0));
        for (PerMode& m : mode) { m.searched = -m.p.ng; for (Fold& f : m.fold) f.reset(); }
        half1.reset(); half2.reset();
        total = 0; have = 0; clearAt = -1;
        hits.clear(); last = Hit();
    }

    // The carriers of the useful part that starts at sample t (-nu/2 .. nu/2 - 1 around spec[nu / 2]), with hz taken off. Phases hold from one symbol to the next.
    void carriers(const PerMode& m, int64_t t, double hz) {
        const size_t nu = (size_t)m.p.nu;
        sym.resize(nu); spec.resize(nu);
        const double step = -2 * math::kPi * hz / kRate;
        if (mixer.step != step) mixer.set(step);
        mixer.ph = std::remainder(step * (double)t, 2 * math::kPi);
        mixer.mix(&buf[(size_t)(t - (total - kHistory))], nu, sym.data());
        m.fft->forward(sym.data());
        std::rotate_copy(sym.begin(), sym.begin() + (ptrdiff_t)(nu / 2), sym.end(), spec.begin());
    }

    // z holds a value for each carrier -K .. K (from z[0]): the delay in samples, within +- half a guard interval, at which they add up best. Returns the power of the sum.
    double strongestPath(const PerMode& m, const PerWidth& w, double& delay) {
        Fft& f = ffts[(size_t)w.fft];
        const int n = f.size(), r = n * m.p.ng / (2 * m.p.nu);
        std::fill(z.begin() + (2 * w.K + 1), z.begin() + n, cf32(0, 0));
        f.inverse(z.data());
        int at = 0;
        float top = -1;
        for (int i = -r; i <= r; i++) { const float v = std::norm(z[(size_t)(i & (n - 1))]); if (v > top) { top = v; at = i; } }
        const double a = std::norm(z[(size_t)((at - 1) & (n - 1))]), b = std::norm(z[(size_t)((at + 1) & (n - 1))]), c = a + b - 2.0 * top;
        delay = (at + (c < 0 ? std::clamp(0.5 * (a - b) / c, -0.5, 0.5) : 0.0)) * m.p.nu / n;
        return top;
    }

    struct Pilots { float score = 0, all = 0; double amp = 0, snr = 0; };   // carrier against carrier, all cells together; of a cell of 1: amplitude, power to noise
    // The pilots of the frame whose first useful part starts at t. hz and delay are made better.
    Pilots pilots(const PerMode& m, const PerWidth& w, int64_t t, double& hz, double& delay) {
        const int L = m.p.symLen(), c0 = m.p.nu / 2;
        constexpr int kTries = 5;      // +- 5 Hz in steps of 1
        const size_t np = w.pilots.size();
        sum.assign((2 * kTries + 1) * np, cf32(0, 0));
        double power = 0;
        int cells = 0;
        for (int s = 2; s <= m.p.ns; s++) {
            carriers(m, t + (s - 1) * (int64_t)L, hz);
            const int row = (s - 2) % m.p.pilotRows;
            for (const auto& c : w.pilots) if (c.row == row) { power += std::norm(spec[(size_t)(c0 + c.k)]); cells++; }
            for (int i = -kTries; i <= kTries; i++) {
                const cf32 turn = std::polar(1.f, (float)(-2 * math::kPi * i * (s - 1) * L / kRate));
                cf32* o = &sum[(size_t)(i + kTries) * np];
                for (size_t j = 0; j < np; j++) if (w.pilots[j].row == row) o[j] += spec[(size_t)(c0 + w.pilots[j].k)] * turn;
            }
        }
        double top[2 * kTries + 1], d, share = 0;
        int at = 0;
        for (int i = 0; i <= 2 * kTries; i++) {
            std::fill_n(z.begin(), 2 * w.K + 1, cf32(0, 0));
            double e = 0;
            for (size_t j = 0; j < np; j++) { const cf32 v = sum[(size_t)i * np + j]; z[(size_t)(w.pilots[j].k + w.K)] = v * w.pilots[j].sign; e += std::norm(v); }
            top[i] = strongestPath(m, w, d);
            if (i == 0 || top[i] > top[at]) { at = i; delay = d; share = e > 0 ? top[i] / (e * (double)np) : 0; }
        }
        double f = at - kTries;
        if (at > 0 && at < 2 * kTries) { const double a = top[at - 1], b = top[at + 1], c = a + b - 2 * top[at]; if (c < 0) f += 0.5 * (a - b) / c; }
        hz += f;
        const double all = power > 0 ? std::min(top[at] / (power * cells), 0.999) : 0;
        return {score(share, (double)np), score(all, cells), std::sqrt(top[at] / 2) / cells, all / (1 - all) / 2};
    }

    // How well the symbol whose useful part starts at t is the synchronisation symbol with the delay and the amplitude that the pilots have
    float syncLikePilots(const PerMode& m, const PerWidth& w, int64_t t, double hz, double delay, double amp) {
        carriers(m, t, hz);
        const int n = 2 * w.K;
        const cf32* y = &spec[(size_t)(m.p.nu / 2 - w.K)];
        cf32 s(0, 0);
        double e = 0;
        for (int k = 0; k <= n; k++) if (k != w.K) {
            s += y[k] * (float)w.sync[(size_t)k] * std::polar(1.f, (float)(2 * math::kPi * (k - w.K) * delay / m.p.nu));
            e += std::norm(y[k]);
        }
        // the share of the power that goes away when the sequence is taken off
        const double off = e > 0 ? amp * (2.0 * std::abs(s) - amp * n) / e : 0;
        return (float)(-n * std::log(std::max(1 - off, 1e-6)));
    }

    void symbol(int mi, int64_t t, double hz) {            // t: start of the useful part, as the guard interval has it
        const PerMode& m = mode[mi];
        const int nu = m.p.nu, c0 = nu / 2, back = (m.p.ng - kFade) / 2;
        carriers(m, t - back, hz);
        pw.resize((size_t)nu + 1);
        pw[0] = 0;
        for (int i = 0; i < nu; i++) pw[(size_t)i + 1] = pw[(size_t)i] + std::norm(spec[(size_t)i]);
        const int lo = (int)std::ceil((-kMaxOffset - hz) / m.p.spacingHz()), hi = (int)std::floor((kMaxOffset - hz) / m.p.spacingHz());
        struct { float s = 0; int shift = 0; double delay = 0; } best[kWidths];
        for (int wi = 0; wi < kWidths; wi++) {
            const PerWidth& w = m.w[wi];
            for (int q = lo; q <= hi; q++) {
                const int from = c0 + q - w.K, n = 2 * w.K + 1;
                if (from < 0 || from + n > nu) continue;
                const double e = pw[(size_t)(from + n)] - pw[(size_t)from] - std::norm(spec[(size_t)(c0 + q)]);
                if (e <= 0) continue;
                for (int k = 0; k < n; k++) z[(size_t)k] = spec[(size_t)(from + k)] * (float)w.sync[(size_t)k];
                double d;
                const float s = score(strongestPath(m, w, d) / (e * (n - 1)), n - 1);
                if (s > best[wi].s) best[wi] = {s, q, d};
            }
        }
        Hit h;
        for (int wi = 0; wi < kWidths; wi++) {
            const auto& b = best[wi];
            const double n = 2 * m.w[wi].K;
            if (b.s < kSyncTry) continue;
            double f = hz + b.shift * m.p.spacingHz(), d = 0;
            const int64_t at = t - back + (int64_t)std::lround(b.delay);
            const Pilots p = pilots(m, m.w[wi], at, f, d);
            if (b.s >= kSyncClear) clearAt = t;
            if (p.all < kAllMin) continue;
            const float ss = syncLikePilots(m, m.w[wi], at, f, d, p.amp);
            if (ss < std::max<double>(kSyncMin, kSyncShare * n * std::log1p(p.snr)) || ss + p.score < kSumMin) continue;
            const double perCarrier = 2.0 * (m.p.ns - 1) / m.p.pilotRows * std::expm1(ss / n), np = (double)m.w[wi].pilots.size();   // power to noise of a carrier's pilots
            if (p.score < std::max<double>(kPilotMin, kPilotShare * (np - 1) * std::log1p(perCarrier))) continue;
            if (ss + p.score > h.syncScore + h.pilotScore) h = {(Mode)mi, (Width)wi, (double)at + d - m.p.ng, f, ss, p.score};
        }
        if (h.syncScore > 0) { found.push_back(h); clearAt = -1; }
    }

    void analyse() {                   // another kFrameLen samples are complete at the end of buf
        total += kFrameLen;
        for (int s = 0; s < kStreams; s++) {
            const size_t n = (size_t)(kFrameLen >> s), keep = str[s].size() - n;
            std::copy(str[s].end() - (ptrdiff_t)keep, str[s].end(), str[s].begin());
            if (s == 0) std::copy_n(buf.end() - (ptrdiff_t)n, n, str[s].begin() + (ptrdiff_t)keep);
            else {
                const std::vector<cf32>& y = (s == 1 ? half1 : half2).process(&str[s - 1][str[s - 1].size() - 2 * n], 2 * n);
                std::copy_n(y.begin(), n, str[s].begin() + (ptrdiff_t)keep);
            }
        }
        // output i of a stream stands for the input sample dec * i + shift
        static constexpr int shift[kStreams] = {0, 1 - kHalf1, 1 - kHalf1 + 2 * (1 - kHalf2)};
        std::copy(buf.begin() + kFrameLen, buf.end(), buf.begin());
        z.resize(512);
        found.clear();
        for (int mi = 0; mi < kModes; mi++) {
            PerMode& m = mode[mi];
            float top = 0;
            int at = 0;
            double turn = 0;
            for (int s = 0; s < kStreams; s++) {
                m.fold[s].add(&str[s][str[s].size() - (size_t)(kFrameLen >> s)]);
                int a = 0;
                double b = 0;
                const float v = m.fold[s].best(a, b);
                if (v > top) { top = v; at = a * (1 << s) + shift[s]; turn = b; }
            }
            if (top < kGuardMin) continue;
            const int L = m.p.symLen();
            const double hz = turn / (2 * math::kPi * m.p.nu) * kRate;
            at += m.p.ng;              // behind the copy of the guard interval the next symbol starts
            int64_t t = std::max(m.searched, total - kHistory + L);
            t += (((at - t) % L) + L) % L;
            for (; t + kFrameLen + m.p.ng / 2 <= total; t += L) {
                symbol(mi, t + m.p.ng, hz);
                m.searched = t + L / 2;
            }
        }
        // the symbols after a head look a little like one too (1 kHz): of those within a frame only the best counts
        auto beaten = [](const Hit& h, const Hit& by) { return std::abs(h.start - by.start) < kFrameLen - 200 && by.syncScore + by.pilotScore > h.syncScore + h.pilotScore; };
        for (const Hit& h : found)
            if (!beaten(h, last) && std::none_of(found.begin(), found.end(), [&](const Hit& o) { return beaten(h, o); })) hits.push_back(h);
        if (!hits.empty()) last = hits.back();
    }
};

Detector::Detector(const Assumptions& a) : p_(std::make_unique<Impl>(a)) {}
Detector::~Detector() = default;
void Detector::reset() { p_->reset(); }
bool Detector::syncButNoPilots() const { return p_->clearAt >= 0 && p_->total - p_->clearAt < kHintLen; }
const std::vector<Hit>& Detector::push(const cf32* x, size_t n) {
    p_->hits.clear();
    while (n > 0) {
        const size_t k = std::min(n, (size_t)kFrameLen - p_->have);
        std::copy_n(x, k, p_->buf.begin() + (ptrdiff_t)((size_t)kHistory + p_->have));
        x += k; n -= k;
        if ((p_->have += k) == (size_t)kFrameLen) { p_->analyse(); p_->have = 0; }
    }
    return p_->hits;
}

} // namespace dect2::navdat
