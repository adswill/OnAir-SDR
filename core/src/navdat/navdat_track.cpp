// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// NAVDAT: tracker and equaliser. Each frame is worked on together with the frame before it and the first symbols of the next one, all with one
// frequency and one timing, so nothing has to be carried over from frame to frame but the loops and the averages.
#include "dect2/navdat/navdat_track.h"
#include "dect2/common/mathconst.h"
#include "dect2/drm/drm_fft.h"
#include "dect2/dsp/strobe_bank.h"
#include <algorithm>
#include <cmath>
#include <complex>

namespace dect2::navdat {

namespace {
using cd = std::complex<double>;
constexpr int kFade = 16;              // neighbouring symbols fade into each other over this many samples of the guard interval
constexpr int kTaps = 16;              // of the filter over the carriers
constexpr int kLostFrames = 25;        // 10 s
constexpr int kCheckFrames = 12;       // the first symbol must be clear by then
constexpr double kSure = 25;           // nats between the best place for the first symbol and the next best
constexpr size_t kKeep = (size_t)Detector::kHistory + 4 * kFrameLen;

double sq(double x) { return x * x; }
cf32 polar(double a) { return {(float)std::cos(a), (float)std::sin(a)}; }
double conjOf(double x) { return x; }
cd conjOf(cd x) { return std::conj(x); }

// A = L L^H in place (lower half, n * n by rows); then A x = b
template <class T> void cholesky(std::vector<T>& a, int n) {
    for (int j = 0; j < n; j++) for (int i = j; i < n; i++) {
        T s = a[(size_t)(i * n + j)];
        for (int k = 0; k < j; k++) s -= a[(size_t)(i * n + k)] * conjOf(a[(size_t)(j * n + k)]);
        if (i == j) a[(size_t)(j * n + j)] = std::sqrt(std::max(std::real(s), 1e-9));
        else a[(size_t)(i * n + j)] = s / std::real(a[(size_t)(j * n + j)]);
    }
}
template <class T> void solve(const std::vector<T>& l, int n, T* x) {
    for (int i = 0; i < n; i++) {
        for (int k = 0; k < i; k++) x[i] -= l[(size_t)(i * n + k)] * x[k];
        x[i] /= std::real(l[(size_t)(i * n + i)]);
    }
    for (int i = n - 1; i >= 0; i--) {
        for (int k = i + 1; k < n; k++) x[i] -= conjOf(l[(size_t)(k * n + i)]) * x[k];
        x[i] /= std::real(l[(size_t)(i * n + i)]);
    }
}
} // namespace

void TrackedFrame::pick(const std::vector<Cell>& cells, std::vector<EqCell>& out) const {
    out.resize(cells.size());
    for (size_t i = 0; i < cells.size(); i++) out[i] = at(cells[i]);
}

struct Tracker::Impl {
    explicit Impl(const Assumptions& a) : assume(a) {}

    Assumptions assume;
    std::vector<cf32> buf;             // samples, the first one has the number base
    int64_t base = 0;
    std::vector<TrackedFrame> out;

    // the signal
    bool running = false, locked = false, lost = false;
    Mode mode = Mode::A;
    std::shared_ptr<const Layout> lay;
    int nu = 0, ng = 0, ns = 0, rows = 0, L = 0, K = 0, nc = 0;   // nc: the odd carriers; each has a pilot in every rows-th symbol
    drm::DrmFft fft, fftHalf;
    std::vector<int> row;              // of each odd carrier: pilots in the symbols 2 + row + i * rows
    std::vector<float> sign;           // rows * nc: 1 / the pilot, 0 where there is none
    std::vector<cd> root;              // e^{-j 2 pi i / nu}

    // the loops: all for the next frame
    double at = 0;                     // its start
    double eps = 0;                    // a symbol lasts L * (1 + eps) samples
    double freq = 0, drift = 0;        // Hz in its middle, Hz per frame
    int age = 0;                       // frames the loops have seen
    int64_t number = 0, missing = 0;
    int missingNow = 0;
    bool prevThere = false;
    // averages
    int seen = 0;
    double uNum = 0, uDen = 0, noise = 0;   // noise: of a pilot after division by its value
    std::vector<cd> lag;               // correlation of the channel over the odd carriers
    int lagSeen = 0;
    // the search for the first symbol
    int checked = 0, scored = 0;
    double firstFreq = 0;
    std::vector<double> score;

    // one frame: symbols lo .. hi, where 1 .. ns are the frame itself
    int lo = 0, hi = 0;
    std::vector<cf32> work, pil;       // pil: (hi - lo + 1) * nc
    std::vector<cf32> cells;           // ns * (2 K + 1)
    std::vector<cf32> chanT;           // ns * nc, filtered over time
    std::vector<double> lagErr, noiseGain;       // ns
    std::vector<cf32> chan;            // ns * (2 K + 1)
    std::vector<float> chanErr;        // the same: mean square error over the power of the channel
    std::vector<cd> corr;              // of the channel over d carriers, d = 0 ..
    int taps = 0;
    std::vector<float> wr, wi;         // (2 taps + 1) filters of `taps`
    std::vector<double> wBias, wNoise;
    dsp::BlockMixer mixer;

    void start(const Hit& h);
    void clearAverages() {
        seen = lagSeen = 0; uNum = uDen = noise = 0;
        lag.assign((size_t)nc, cd(0, 0));
        prevThere = false; missingNow = 0; number = missing = 0;
    }
    void run();
    void step();
    void readSymbols();
    void rotate(double hz, double hzPerFrame);
    cf32* pilot(int s) { return &pil[(size_t)((s - lo) * nc)]; }
    bool hasPilot(int s, int c) const { return (((s - 2 - row[(size_t)c]) % rows) + rows) % rows == 0; }
    double time(int s) const { return (s - 0.5 * (ns + 1)) * L / kRate; }
    bool continues(bool next);
    void filterTime(double u, double ratio, bool prev, bool next);
    double delays();
    void designCarriers(double v);
    void filterCarriers(const cf32* in, cf32* o) const;
    void findFirst(double power);
};

void Tracker::Impl::start(const Hit& h) {
    const ModeParams& p = modeParams(h.mode);
    mode = h.mode;
    lay = makeLayout(h.mode, h.width, assume);
    nu = p.nu; ng = p.ng; ns = p.ns; rows = p.pilotRows; L = p.symLen(); K = lay->K;
    fft = drm::DrmFft(nu); fftHalf = drm::DrmFft(nu / 2);
    nc = (K + 1) / 2 * 2;
    row.assign((size_t)nc, 0);
    sign.assign((size_t)(rows * nc), 0.f);
    for (int r = 0; r < rows; r++) for (int c = 0; c < nc; c++) {
        const int k = 2 * c - nc + 1;
        if (!isPilot(mode, 2 + r, k)) continue;
        row[(size_t)c] = r;
        sign[(size_t)(r * nc + c)] = (float)(pilotSign(mode, K, 2 + r, k, assume) * std::sqrt(0.5));
    }
    root.resize((size_t)nu);
    for (int i = 0; i < nu; i++) root[(size_t)i] = std::polar(1.0, -2 * math::kPi * i / nu);
    lo = 1 - ns; hi = ns + 1 + rows;
    pil.resize((size_t)((hi - lo + 1) * nc));
    cells.resize((size_t)(ns * (2 * K + 1))); chan.resize(cells.size()); chanErr.resize(cells.size());
    chanT.resize((size_t)(ns * nc));
    lagErr.resize((size_t)ns); noiseGain.resize((size_t)ns);
    work.resize((size_t)nu);
    taps = std::min(kTaps, nc);
    at = h.start; freq = h.freqHz; eps = drift = 0; age = 0;
    running = true; locked = lost = false;
    checked = scored = 0;
    score.assign((size_t)(ns / rows), 0.0);
    clearAverages();
}

void Tracker::Impl::run() {
    while (running) {
        const double end = at + hi * L * (1 + eps) + 2;
        if ((double)(base + (int64_t)buf.size()) < end) break;
        step();
    }
    if (buf.size() > 2 * kKeep) {
        const size_t cut = buf.size() - kKeep;
        buf.erase(buf.begin(), buf.begin() + (ptrdiff_t)cut);
        base += (int64_t)cut;
    }
}

// FFT of every symbol, in the middle of what the echoes leave clean of the guard interval. The window starts on a whole sample, the rest is a phase ramp.
void Tracker::Impl::readSymbols() {
    const int early = (ng - kFade) / 2;
    const double turn = -2 * math::kPi * freq / kRate;
    mixer.set(turn);
    for (int s = lo; s <= hi; s++) {
        const double want = at + (s - 1) * L * (1 + eps) + ng - early;
        const double whole = std::floor(want + 0.5);
        const int64_t i = (int64_t)whole - base;
        cf32* p = pilot(s);
        if (i < 0 || i + nu > (int64_t)buf.size()) {
            std::fill(p, p + nc, cf32(0, 0));
            if (s >= 1 && s <= ns) std::fill_n(&cells[(size_t)((s - 1) * (2 * K + 1))], 2 * K + 1, cf32(0, 0));
            continue;
        }
        mixer.ph = std::remainder(turn * (whole - at), 2 * math::kPi);
        mixer.mix(&buf[(size_t)i], (size_t)nu, work.data());
        fft.forward(work.data());
        const double a = 2 * math::kPi * (early - (whole - want)) / nu;
        const cd one = std::polar(1.0, a);
        cd w = std::polar(1.0, -a * K);
        for (int k = -K; k <= K; k++) { work[(size_t)(k < 0 ? k + nu : k)] *= cf32((float)w.real(), (float)w.imag()); w *= one; }
        const float* sg = &sign[(size_t)((((s - 2) % rows + rows) % rows) * nc)];
        for (int c = 0; c < nc; c++) { const int k = 2 * c - nc + 1; p[c] = work[(size_t)(k < 0 ? k + nu : k)] * sg[c]; }
        if (s >= 1 && s <= ns) {
            cf32* o = &cells[(size_t)((s - 1) * (2 * K + 1))];
            for (int k = -K; k <= K; k++) o[k + K] = work[(size_t)(k < 0 ? k + nu : k)];
        }
    }
}

// Takes out a frequency and its drift symbol by symbol, around the middle of the frame
void Tracker::Impl::rotate(double hz, double hzPerFrame) {
    const double perSec = hzPerFrame * kRate / kFrameLen;
    for (int s = lo; s <= hi; s++) {
        const double t = time(s);
        const cf32 w = polar(-2 * math::kPi * t * (hz + 0.5 * perSec * t));
        cf32* p = pilot(s);
        for (int c = 0; c < nc; c++) p[c] *= w;
        if (s < 1 || s > ns) continue;
        cf32* o = &cells[(size_t)((s - 1) * (2 * K + 1))];
        for (int k = 0; k <= 2 * K; k++) o[k] *= w;
    }
}

// Do the pilots of the neighbouring frame belong to the same signal?
bool Tracker::Impl::continues(bool next) {
    double x = 0, mine = 0, theirs = 0;
    for (int c = 0; c < nc; c++) {
        const int first = 2 + row[(size_t)c], last = first + (ns - first) / rows * rows;
        const cf32 m = pilot(next ? last : first)[c], t = pilot(next ? first + ns : last - ns)[c];
        x += (double)(m.real() * t.real() + m.imag() * t.imag()); mine += std::norm(m); theirs += std::norm(t);
    }
    return x > 0.4 * std::max(mine, theirs) && mine > 0;
}

// Wiener filter over the pilots of each odd carrier. u: loss of correlation from one pilot to the next, ratio: noise over power of a pilot.
void Tracker::Impl::filterTime(double u, double ratio, bool prev, bool next) {
    const double lq = std::log(1 - u);
    auto rho = [&](int d) { return std::exp(lq * sq((double)d / rows)); };
    std::vector<double> table((size_t)(hi - lo + 1));
    for (size_t d = 0; d < table.size(); d++) table[d] = rho((int)d);
    std::fill(lagErr.begin(), lagErr.end(), 0.0); std::fill(noiseGain.begin(), noiseGain.end(), 0.0);
    std::vector<int> where;
    std::vector<double> m, l, w;
    for (int r = 0; r < rows; r++) {
        where.clear();
        for (int s = lo; s <= hi; s++) {
            if ((s - 2 - r - lo * rows) % rows || s == 1 || s == 1 + ns || s == 1 - ns) continue;   // symbol 1 has no pilots
            if ((s < 1 && !prev) || (s > ns && !next)) continue;
            where.push_back(s);
        }
        const int n = (int)where.size();
        m.assign((size_t)(n * n), 0.0);
        for (int i = 0; i < n; i++) for (int j = 0; j < n; j++) m[(size_t)(i * n + j)] = table[(size_t)std::abs(where[(size_t)i] - where[(size_t)j])];
        l = m;
        for (int i = 0; i < n; i++) l[(size_t)(i * n + i)] += ratio;
        cholesky(l, n);
        w.resize((size_t)n);
        for (int s = 1; s <= ns; s++) {
            for (int i = 0; i < n; i++) w[(size_t)i] = table[(size_t)std::abs(where[(size_t)i] - s)];
            solve(l, n, w.data());
            double g = 0, q = 0, e = 0;
            for (int i = 0; i < n; i++) g += w[(size_t)i] * table[(size_t)std::abs(where[(size_t)i] - s)];
            for (double& x : w) { x /= g; e += x * x; }
            for (int i = 0; i < n; i++) for (int j = 0; j < n; j++) q += w[(size_t)i] * w[(size_t)j] * m[(size_t)(i * n + j)];
            lagErr[(size_t)s - 1] += std::max(0.0, q - 1) / rows;      // 1 - 2 * 1 + q
            noiseGain[(size_t)s - 1] += e / rows;
            cf32* o = &chanT[(size_t)((s - 1) * nc)];
            for (int c = 0; c < nc; c++) if (row[(size_t)c] == r) o[c] = cf32(0, 0);
            for (int i = 0; i < n; i++) {
                const cf32* p = pilot(where[(size_t)i]);
                const float f = (float)w[(size_t)i];
                for (int c = 0; c < nc; c++) if (row[(size_t)c] == r) o[c] += p[c] * f;
            }
        }
    }
}

// The delay profile, averaged over some seconds: gives corr and returns how late the echoes lie, in samples.
double Tracker::Impl::delays() {
    const double keep = 1 - std::max(1.0 / ++lagSeen, 0.15);
    for (cd& x : lag) x *= keep;
    for (int i = 0; i < 3; i++) {
        const int s = (2 * i + 1) * ns / 6;
        const cf32* h = &chanT[(size_t)(s * nc)];
        for (int d = 0; d < nc; d++) {
            double re = 0, im = 0;
            for (int c = 0; c + d < nc; c++) {
                const cf32 a = h[c + d], b = h[c];
                re += (double)(a.real() * b.real() + a.imag() * b.imag()); im += (double)(a.imag() * b.real() - a.real() * b.imag());
            }
            lag[(size_t)d] += (1 - keep) * cd(re, im);
        }
        lag[0] -= (1 - keep) * nc * noiseGain[(size_t)s] * noise;
    }
    const int M = nu / 2, lim = std::min(ng, M / 2 - 1), half = (ng - kFade) / 2;
    std::vector<cf32> x((size_t)M, cf32(0, 0));
    const double scale = 1 / std::max(lag[0].real(), 1e-30);
    for (int d = 0; d < nc; d++) {
        const cf32 v((float)(lag[(size_t)d].real() * scale), (float)(lag[(size_t)d].imag() * scale));
        x[(size_t)(d % M)] += v;
        if (d) x[(size_t)((2 * M - d) % M)] += std::conj(v);
    }
    fftHalf.inverse(x.data());
    std::vector<double> p((size_t)(2 * lim + 1));
    std::vector<float> order((size_t)M);
    for (int i = 0; i < M; i++) order[(size_t)i] = x[(size_t)i].real();
    std::nth_element(order.begin(), order.begin() + M / 2, order.end());
    const double floor = std::max(0.f, order[(size_t)M / 2]) + 0.01 * *std::max_element(order.begin(), order.end());
    double sum = 0;
    for (int t = -lim; t <= lim; t++) sum += p[(size_t)(t + lim)] = std::max(0.0, (double)x[(size_t)((t + M) % M)].real() - floor);
    if (!(sum > 0)) { p[(size_t)lim] = sum = 1; }

    // Echoes outside the clean part hurt; inside it the middle is best
    std::vector<double> cost(p.size());
    for (int t = -lim; t <= lim; t++) {
        double e = 0;
        for (int d = -lim; d <= lim; d++) e += p[(size_t)(d + lim)] * (sq(std::max(0, std::abs(d - t) - half)) + 0.1 * sq(d - t));
        cost[(size_t)(t + lim)] = e;
    }
    const int b = std::clamp((int)(std::min_element(cost.begin(), cost.end()) - cost.begin()), 1, 2 * lim - 1);
    const double l = cost[(size_t)b - 1], m = cost[(size_t)b], r = cost[(size_t)b + 1], bend = l - 2 * m + r;
    const double late = b - lim + (bend > 0 ? std::clamp(0.5 * (l - r) / bend, -1.0, 1.0) : 0.0);

    for (int t = -half; t <= half; t++) p[(size_t)(t + lim)] += 0.002 * sum / (2 * half + 1);   // never rule out a new echo altogether
    corr.assign((size_t)(2 * taps + 2), cd(0, 0));
    for (size_t d = 0; d < corr.size(); d++)
        for (int t = -lim; t <= lim; t++) corr[d] += p[(size_t)(t + lim)] * root[(size_t)(((int)d * t % nu + nu) % nu)];
    const double whole = corr[0].real();
    for (cd& c : corr) c /= whole;
    return late;
}

// Wiener filters from `taps` odd carriers in a row to a carrier d - 1 above the first of them, d = 0 .. 2 taps. v: noise over power of their values.
void Tracker::Impl::designCarriers(double v) {
    auto r = [&](int d) { return d >= 0 ? corr[(size_t)d] : std::conj(corr[(size_t)-d]); };
    std::vector<cd> m((size_t)(taps * taps)), w((size_t)taps);
    for (int i = 0; i < taps; i++) for (int j = 0; j < taps; j++) m[(size_t)(i * taps + j)] = r(2 * (j - i)) + (i == j ? v : 0.0);
    cholesky(m, taps);
    wr.resize((size_t)((2 * taps + 1) * taps)); wi.resize(wr.size());
    wBias.resize((size_t)(2 * taps + 1)); wNoise.resize(wBias.size());
    for (int d = 0; d <= 2 * taps; d++) {
        for (int j = 0; j < taps; j++) w[(size_t)j] = r(d - 1 - 2 * j);
        solve(m, taps, w.data());
        double g = 0, e = 0;
        for (int j = 0; j < taps; j++) {
            const cd b = r(d - 1 - 2 * j), x = w[(size_t)j];
            g += x.real() * b.real() + x.imag() * b.imag(); e += std::norm(x);
            wr[(size_t)(d * taps + j)] = (float)x.real(); wi[(size_t)(d * taps + j)] = (float)x.imag();
        }
        wNoise[(size_t)d] = e; wBias[(size_t)d] = std::max(0.0, 1 - g - v * e);
    }
}

void Tracker::Impl::filterCarriers(const cf32* in, cf32* o) const {
    float re[128], im[128];
    for (int c = 0; c < nc; c++) { re[c] = in[c].real(); im[c] = in[c].imag(); }
    for (int k = -K; k <= K; k++) {
        const int from = std::clamp((k + nc - 1) / 2 - taps / 2 + 1, 0, nc - taps), d = k - (2 * from - nc + 1) + 1;
        const float *a = &wr[(size_t)(d * taps)], *b = &wi[(size_t)(d * taps)], *x = re + from, *y = im + from;
        float p = 0, q = 0;
        for (int j = 0; j < taps; j++) { p += a[j] * x[j] - b[j] * y[j]; q += a[j] * y[j] + b[j] * x[j]; }
        o[k + K] = cf32(p, q);
    }
}

// The pilots look the same after `rows` symbols. Symbol 1 is the one without them: silent, or the synchronisation symbol.
void Tracker::Impl::findFirst(double power) {
    std::vector<cf32> t((size_t)nc), h((size_t)(2 * K + 1));
    const double var = 2 * noise + 0.1 * power;
    for (int j = 0; j < ns / rows; j++) {
        const int s = 1 + j * rows;
        for (int c = 0; c < nc; c++) {       // from the pilots around it, without its own
            int d = 1;
            while (!hasPilot(s - d, c)) d++;
            const float f = (float)d / (float)(d == rows ? 2 * rows : rows);
            t[(size_t)c] = pilot(s - d)[c] * (1 - f) + pilot(d == rows ? s + rows : s + rows - d)[c] * f;
        }
        filterCarriers(t.data(), h.data());
        const cf32* y = &cells[(size_t)((s - 1) * (2 * K + 1))];
        const float* sg = &sign[(size_t)((rows - 1) * nc)];      // symbol 1 would have the last row
        double normal = 0, silent = 0, sync = 0;
        for (int k = -K; k <= K; k++) {
            if (!k) continue;
            const cf32 x = y[k + K], g = h[(size_t)(k + K)];
            const double none = -std::norm(x) / var, pw = std::norm(g);
            silent += none;
            sync -= std::norm(x - g * (float)lay->sync[(size_t)(k + K)]) / var;
            const float pi = (k & 1) ? sg[(k + nc - 1) / 2] : 0.f;
            normal += pi != 0 ? -std::norm(x - g * (2 * pi)) / var : std::max(none, -std::norm(x) / (pw + var) - std::log1p(pw / var));
        }
        score[(size_t)j] += std::clamp(std::max(silent, sync) - normal, -40.0, 40.0);
    }
    scored++;
}

void Tracker::Impl::step() {
    readSymbols();
    if (drift != 0) rotate(0, drift);

    // Frequency: from one pilot to the next, then over more of them
    double own = 0, off = 0, coherence = 0;
    int pairs = 0;
    {
        const int far = ns / rows > 5 ? 4 : 3;
        cd near(0, 0), wide(0, 0);
        double both = 0;
        int nWide = 0, nOwn = 0;
        for (int s = 2; s <= ns; s++) {
            const cf32* a = pilot(s);
            for (int c = 0; c < nc; c++) if (hasPilot(s, c)) { own += std::norm(a[c]); nOwn++; }
            if (s + rows <= ns) {
                const cf32* b = pilot(s + rows);
                for (int c = 0; c < nc; c++) if (hasPilot(s, c)) {
                    const cf32 x = a[c], y = b[c];
                    near += cd(y.real() * x.real() + y.imag() * x.imag(), y.imag() * x.real() - y.real() * x.imag());
                    both += 0.5 * (std::norm(x) + std::norm(y)); pairs++;
                }
            }
            if (s + far * rows <= ns) {
                const cf32* b = pilot(s + far * rows);
                for (int c = 0; c < nc; c++) if (hasPilot(s, c)) {
                    const cf32 x = a[c], y = b[c];
                    wide += cd(y.real() * x.real() + y.imag() * x.imag(), y.imag() * x.real() - y.real() * x.imag()); nWide++;
                }
            }
        }
        own /= std::max(nOwn, 1);
        coherence = both > 0 ? std::abs(near) / both : 0;
        double a = std::arg(near);
        if (std::abs(wide) / nWide > 0.5 * std::abs(near) / pairs) a += std::arg(wide * std::polar(1.0, -a * far)) / far;
        off = a / (2 * math::kPi * rows * L) * kRate;
    }
    // Noise gets this far once in some thousand frames
    const bool there = coherence > std::min(0.6, 4.2 / std::sqrt(2.0 * pairs));
    bool done = false;
    TrackedFrame f;
    double late = 0;
    if (there) {
        rotate(off, 0);
        // First and second differences of the pilots: noise and how fast the channel changes
        double d1 = 0, d2 = 0;
        int n1 = 0, n2 = 0;
        for (int s = 2; s + rows <= ns; s++) {
            const cf32 *a = pilot(s), *b = pilot(s + rows), *e = s + 2 * rows <= ns ? pilot(s + 2 * rows) : nullptr;
            for (int c = 0; c < nc; c++) if (hasPilot(s, c)) {
                d1 += std::norm(b[c] - a[c]); n1++;
                if (e) { d2 += std::norm(e[c] - b[c] * 2.f + a[c]); n2++; }
            }
        }
        d1 /= n1; d2 /= n2;
        seen++;
        const double ku = std::max(1.0 / seen, 0.06), kn = std::max(1.0 / seen, 0.2);
        uNum += ku * (3 * d1 - d2 - uNum); uDen += ku * (6 * std::max(own - d2 / 6, 0.1 * own) - uDen);
        const double u = std::clamp(uNum / uDen, 2e-4, 0.4), q = 1 - u, bend = 6 - 8 * q + 2 * q * q * q * q;
        const double now = std::max((d2 - own * bend) / (6 - bend), 1e-5 * own);     // own = power + noise
        noise += kn * (now - noise);
        const double power = std::max(own - noise, 0.05 * own), ratio = noise / power;

        const bool prev = (prevThere || seen == 1) && continues(false), next = continues(true);
        filterTime(u, ratio, prev, next);
        late = delays();
        double v = 0;
        for (double g : noiseGain) v += g * ratio / ns;
        designCarriers(std::max(v, 1e-5));
        if (!locked) {
            if (prev) findFirst(power);
        } else {
            const int n = 2 * K + 1;
            f.K = K; f.ns = ns;
            f.grid.resize((size_t)(ns * n));
            double sig = 0, bad = 0;
            for (int s = 1; s <= ns; s++) {
                cf32* h = &chan[(size_t)((s - 1) * n)];
                const cf32* y = &cells[(size_t)((s - 1) * n)];
                EqCell* o = &f.grid[(size_t)((s - 1) * n)];
                filterCarriers(&chanT[(size_t)((s - 1) * nc)], h);
                for (int k = -K; k <= K; k++) {
                    const int from = std::clamp((k + nc - 1) / 2 - taps / 2 + 1, 0, nc - taps), d = k - (2 * from - nc + 1) + 1;
                    const double err = power * (lagErr[(size_t)s - 1] + wBias[(size_t)d] + wNoise[(size_t)d] * noiseGain[(size_t)s - 1] * ratio);
                    const float pw = std::max(std::norm(h[k + K]), (float)(1e-6 * power)), e = (float)(2 * noise + err);
                    o[k + K] = {y[k + K] * std::conj(h[k + K]) / pw, e / pw};
                    sig += pw; bad += e;
                }
            }
            double match = 0, all = 0;
            for (int k = 0; k < n; k++) if (k != K) {
                match += (double)lay->sync[(size_t)k] * (cells[(size_t)k].real() * chan[(size_t)k].real() + cells[(size_t)k].imag() * chan[(size_t)k].imag());
                all += std::norm(chan[(size_t)k]);
            }
            f.syncMatch = (float)(match / std::max(all, 1e-30));
            f.head = f.syncMatch > 0.5f;
            f.pick(lay->mis, f.mis); f.pick(lay->tis, f.tis); f.pick(f.head ? lay->data : lay->dataStd, f.data);
            f.snrDb = (float)(10 * std::log10(power / (2 * noise)));
            f.merDb = (float)(10 * std::log10(sig / bad));
            f.number = number; f.freqHz = freq + off; f.clockPpm = eps * 1e6; f.start = at;
            done = true;
        }
    } else missing++;
    prevThere = there;
    if (done) out.push_back(std::move(f));

    // Loops
    missingNow = there ? 0 : missingNow + 1;
    if (!checked) firstFreq = freq + (there ? off : 0);
    double jump = 0;
    if (there) {
        const double kp = std::max(0.06, 1.0 / (1 + age)), ki = age < 2 ? 0 : 0.25 * kp * kp;
        jump = kp * late;
        eps = std::clamp(eps + ki * late / kFrameLen, -3e-4, 3e-4);
        freq += 0.5 * off; if (age) drift += 0.1 * off; else freq += 0.5 * off;
        age++;
        for (int d = 0; d < nc; d++) lag[(size_t)d] *= std::polar(1.0, 2 * math::kPi * 2 * d * jump / nu);
    } else drift *= 0.9;
    freq += drift;
    at += jump + kFrameLen * (1 + eps);
    number++;
    if (missingNow >= kLostFrames) { running = false; lost = true; }
    if (locked) return;

    checked++;
    int best = 0;
    for (int j = 1; j < (int)score.size(); j++) if (score[(size_t)j] > score[(size_t)best]) best = j;
    double second = -1e9;
    for (int j = 0; j < (int)score.size(); j++) if (j != best) second = std::max(second, score[(size_t)j]);
    if (scored >= 2 && score[(size_t)best] > 0 && score[(size_t)best] - second > kSure) {
        // Once more from the start, with what the loops know by now
        const int shift = best * rows > ns / 2 ? best * rows - ns : best * rows;
        locked = true;
        at = at - checked * kFrameLen * (1 + eps) + shift * L;
        freq = firstFreq;
        clearAverages();
    } else if (checked >= kCheckFrames) { running = false; lost = true; }
}

Tracker::Tracker(const Assumptions& a) : p_(std::make_unique<Impl>(a)) {}
Tracker::~Tracker() = default;
void Tracker::reset() { p_ = std::make_unique<Impl>(Assumptions(p_->assume)); }
void Tracker::start(const Hit& h) { p_->start(h); }
void Tracker::stop() { p_->running = p_->locked = p_->lost = false; }
const std::vector<TrackedFrame>& Tracker::push(const cf32* x, size_t n) {
    p_->out.clear();
    p_->buf.insert(p_->buf.end(), x, x + n);
    p_->run();
    return p_->out;
}
bool Tracker::running() const { return p_->running; }
bool Tracker::locked() const { return p_->running && p_->locked; }
bool Tracker::lost() const { return p_->lost; }
int64_t Tracker::missing() const { return p_->missing; }
int Tracker::missingNow() const { return p_->missingNow; }

} // namespace dect2::navdat
