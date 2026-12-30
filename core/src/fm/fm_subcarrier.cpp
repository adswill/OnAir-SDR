// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/fm/fm_subcarrier.h"
#include "dect2/fm/fm_rds.h"
#include "dect2/dsp/resampler.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <mutex>

namespace dect2 {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kScaDev = 6000;   // nominal SCA deviation, Hz
using cd = std::complex<float>;

// The real input against a pair of tap sets: the real and the imaginary part
DECT2_SIMD_BODY cd bandDotBody(const float* x, const float* hr, const float* hi, size_t n) {
    float a[8] = {}, b[8] = {}, re = 0, im = 0;
    size_t k = 0;
    for (; k + 8 <= n; k += 8) for (int l = 0; l < 8; l++) { a[l] += x[k + l] * hr[k + l]; b[l] += x[k + l] * hi[k + l]; }
    for (; k < n; k++) { re += x[k] * hr[k]; im += x[k] * hi[k]; }
    return cd(re + ((a[0] + a[1]) + (a[2] + a[3])) + ((a[4] + a[5]) + (a[6] + a[7])), im + ((b[0] + b[1]) + (b[2] + b[3])) + ((b[4] + b[5]) + (b[6] + b[7])));
}
DECT2_AVX2_DISPATCH(cd, bandDot, (const float* x, const float* hr, const float* hi, size_t n), (x, hr, hi, n))

// A band of the multiplex brought to 0 Hz: mixer, low-pass and decimation in one. The low-pass taps are turned up to the band, so the real input goes
// through them as it is, and only the samples that are kept are turned down to 0 Hz. The same result as an oscillator on every input sample, which
// (six of them) took more time than the filters.
struct BandTap {
    std::vector<float> hr, hi;
    std::complex<double> z{1, 0}, z0{1, 0}, r{1, 0};
    int dec = 1, cnt = 0, k = 0;
    size_t taps() const { return hr.size(); }
    void design(double w, double cut, int n, int decim) {   // w: the mixer, radians per input sample
        dec = decim; hr.resize((size_t)n); hi.resize((size_t)n);
        std::vector<double> h((size_t)n); double s = 0;
        for (int i = 0; i < n; i++) {
            const double t = i - (n - 1) / 2.0;
            h[(size_t)i] = (t == 0 ? 2 * cut : std::sin(2 * kPi * cut * t) / (kPi * t)) * (0.42 - 0.5 * std::cos(2 * kPi * i / (n - 1)) + 0.08 * std::cos(4 * kPi * i / (n - 1)));
            s += h[(size_t)i];
        }
        for (int i = 0; i < n; i++) {   // i = n - 1: the newest sample
            const std::complex<double> v = h[(size_t)i] / s * std::polar(1.0, -w * (n - 1 - i));   // (polar of a negative tap would be NaN)
            hr[(size_t)i] = (float)v.real(); hi[(size_t)i] = (float)v.imag();
        }
        z0 = std::polar(1.0, w * (dec - 1)); r = std::polar(1.0, w * dec);
        reset();
    }
    void reset() { z = z0; cnt = 0; k = 0; }
    // x[0 .. n): new samples, with taps() - 1 older ones before them; out(v) for each sample kept
    template <class F> void run(const float* x, size_t n, F out) {
        const size_t back = taps() - 1;
        for (size_t i = (size_t)(dec - 1 - cnt); i < n; i += (size_t)dec) {
            const cd y = bandDot(x + i - back, hr.data(), hi.data(), taps());
            const cd o((float)z.real(), (float)z.imag());
            out(cd(y.real() * o.real() - y.imag() * o.imag(), y.real() * o.imag() + y.imag() * o.real()));
            z = {z.real() * r.real() - z.imag() * r.imag(), z.real() * r.imag() + z.imag() * r.real()};
            if (++k >= 1024) { k = 0; z /= std::abs(z); }
        }
        cnt = (int)(((size_t)cnt + n) % (size_t)dec);
    }
};

struct Rds2Chan {
    double f = 0;
    BandTap lp; int dec = 1;
    RationalResampler rs; bool rsOk = false;
    std::vector<cf32> in, out;
    RdsDecoder rds;            // the bits and blocks of this subcarrier
    RdsDecoder text;           // the name and radio text in the groups that carry them
    Rds2Receiver* files = nullptr;
    int pi = 0;
    double costasPh = 0, costasFr = 0;
    cf32 mf[16]; int mfPos = 0, idx = 0, since = 0, best = 0;
    float energy[16] = {}, symAvg = 0.f;
    int prev = 0;
    std::vector<std::string> last;
    void configure(double fm, double fc) {
        f = fc;
        dec = std::max(1, (int)std::floor(fm / 38000.0));
        lp.design(-2 * kPi * fc / fm, 3200.0 / fm, 4 * dec * 8 + 1, dec);
        rsOk = rs.configure(fm / dec, 19000);
        rds.setGroupTap([this](const uint16_t b[4], const uint8_t e[4]) {
            last.push_back(rdsHexGroup(b, e));
            if (last.size() > 8) last.erase(last.begin());
            // An ordinary group has the station's PI in block A (a tunnelled one has 0); an RDS2 group has its function header there
            if (e[0] >= 2) return;
            const int fid = b[0] >> 14, fn = (b[0] >> 8) & 63;
            const bool header = (fid == 0 && (fn & 0x30) == 0x20) || fid == 1 || (fid == 2 && fn == 0);
            if (b[0] != 0 && b[0] != pi && (pi != 0 || header)) {
                if (files && !e[0] && !e[1] && !e[2] && !e[3]) files->group(b);
                return;
            }
            text.onGroup(b, e, 0);
        });
        reset();
    }
    void reset() {
        lp.reset(); if (rsOk) rs.reset(); in.clear(); out.clear(); rds.reset(); text.reset(); costasPh = costasFr = 0; mfPos = idx = since = best = 0; std::fill(energy, energy + 16, 0.f); symAvg = 0; prev = 0; for (auto& m : mf) m = 0; last.clear();
    }
    void sample(cf32 z) {
        // Costas loop, updated at the symbol rate: wide until blocks decode (a few Hz of clock error at 76 kHz)
        const cf32 r = z * cf32((float)std::cos(-costasPh), (float)std::sin(-costasPh));
        costasPh += costasFr;
        if (costasPh > kPi) costasPh -= 2 * kPi; else if (costasPh < -kPi) costasPh += 2 * kPi;
        mf[mfPos] = r; mfPos = (mfPos + 1) & 15;
        static float tpl[16]; static bool init = false;
        if (!init) { for (int k = 0; k < 16; k++) tpl[k] = (float)std::sin(2 * kPi * (k + 0.5) / 16); init = true; }
        cf32 y(0, 0);
        for (int k = 0; k < 16; k++) y += mf[(mfPos + k) & 15] * tpl[k];
        const int phN = idx & 15;
        energy[phN] += (std::norm(y) - energy[phN]) * 0.01f;
        int b = 0;
        for (int k = 1; k < 16; k++) if (energy[k] > energy[b]) b = k;
        if (energy[b] > 1.15f * energy[best]) best = b;
        idx++; since++;
        if (since < 8 || ((phN - best + 16) & 15) >= 3) return;
        since = 0;
        symAvg += (std::fabs(y.real()) - symAvg) * 0.02f;
        const int s = y.real() >= 0 ? 1 : 0;
        const double e = std::max(-1.0, std::min(1.0, (double)(s ? y.imag() : -y.imag()) / std::max(symAvg, 1e-9f)));
        const double bn = rds.synced ? 5.0 : 20.0, wn = 2 * bn / (0.707 + 1 / (4 * 0.707)), wT = wn / 1187.5;
        costasPh += 2 * 0.707 * wT * e;
        costasFr += wT * wT * e / 16;
        costasFr = std::max(-2 * kPi * 25 / 19000.0, std::min(2 * kPi * 25 / 19000.0, costasFr));
        rds.pushBit(s ^ prev, std::fabs(y.real()));
        prev = s;
    }
    void feed(const float* x, size_t n) {
        lp.run(x, n, [&](cd v) { in.push_back(cf32(v)); });
        if (rsOk && !in.empty()) { out.clear(); rs.process(in.data(), in.size(), out); in.clear(); for (const cf32& z : out) sample(z); }
    }
};

struct ScaChan {
    double f = 0, fm = 0;
    BandTap lp; int dec = 1;
    cd prev{1, 0};
    double powBand = 0, powRef = 0;
    double presT = 0; bool present = false; float snr = 0;
    double deem = 0, deemA = 0, outPos = 0, outStep = 1; float o1 = 0;
    std::vector<float> audio;
    void configure(double rate, double fc) {
        fm = rate; f = fc;
        dec = std::max(1, (int)std::round(rate / 48000.0));
        lp.design(-2 * kPi * fc / rate, 9000.0 / rate, dec * 16 + 1, dec);
        const double fa = rate / dec;
        deemA = 1.0 - std::exp(-1.0 / (150e-6 * fa));
        outStep = fa / 48000.0;
        reset();
    }
    void reset() { lp.reset(); prev = {1, 0}; powBand = powRef = 0; presT = 0; present = false; snr = 0; deem = 0; outPos = 0; o1 = 0; audio.clear(); }
    void feed(const float* x, size_t n, double refPow, bool listen) {
        const double fa = fm / dec;
        lp.run(x, n, [&](cd v) {
            powBand += 0.003 * (std::norm(v) - powBand);
            const float d = std::arg(v * std::conj(prev)) / (2 * (float)kPi) * (float)fa / (float)kScaDev; prev = v;
            deem += deemA * (d - deem);
            if (listen) {
                outPos += 1.0;
                while (outPos >= outStep) { outPos -= outStep; const float fr = (float)(1.0 - outPos); audio.push_back(o1 + fr * ((float)deem - o1)); }
                o1 = (float)deem;
            }
        });
        const double sn = 10 * std::log10(std::max(1e-12, powBand) / std::max(1e-12, refPow));
        snr = (float)sn;
        presT = std::clamp(presT + (sn > 12 ? 1 : -1) * (double)n / fm, 0.0, 1.0);
        if (presT > 0.5) present = true; else if (presT < 0.1) present = false;
    }
};
}   // namespace

struct FmSubcarriers::Impl {
    double fm = 0;
    Rds2Chan r[3]; ScaChan s[2];
    BandTap ref; double refPow = 1e-9;
    std::vector<float> hist; size_t back = 0;   // the newest `back` samples of the blocks before, then the block: what the filters look back on
    int listen = -1;
    mutable std::mutex mu;
    Rds2Receiver files;                    // decoder thread only
    uint64_t filesSeen = ~0ull;
    std::vector<Rds2File> filesSnap;
    std::vector<std::pair<int, int>> appsSnap;
    Rds2Stream rds2Snap[3];                // copy of the RDS2 state for status(), written only under mu by publishRds2()
    // Copies the decoder's RDS2 state into the snapshot status() reads. Called by the decoder thread once per block (and from configure/reset), so the
    // per-sample loops never take the lock. The live Rds2Chan fields are touched by the decoder thread only.
    void publishRds2() {
        std::lock_guard<std::mutex> lk(mu);
        for (int i = 0; i < 3; i++) {
            const Rds2Chan& c = r[i];
            Rds2Stream& d = rds2Snap[i];
            d.carrierHz = c.f; d.synced = c.rds.synced; d.okPct = c.rds.okPct; d.groups = c.rds.groups;
            d.lastGroups = c.last; d.ps = c.text.ps; d.rt = c.text.rt;
        }
        if (files.changes() != filesSeen) { filesSeen = files.changes(); filesSnap = files.files(); appsSnap = files.applications(); }
    }
};

FmSubcarriers::FmSubcarriers() : p_(new Impl) {}
FmSubcarriers::~FmSubcarriers() = default;
void FmSubcarriers::configure(double fm) {
    Impl& I = *p_; I.fm = fm;
    static const double rf[3] = {66500, 71250, 76000}; static const double sf[2] = {67000, 92000};
    I.files.reset();
    for (int i = 0; i < 3; i++) { I.r[i].files = &I.files; I.r[i].configure(fm, rf[i]); }
    I.publishRds2();
    for (int i = 0; i < 2; i++) I.s[i].configure(fm, sf[i]);
    // the noise reference: the band above everything a station sends (the discriminator noise rises with f^2, so it gives a floor to compare with)
    I.ref.design(-2 * kPi * 108000.0 / fm, 9000.0 / fm, I.s[0].dec * 16 + 1, I.s[0].dec);
    I.back = I.ref.taps();
    for (auto& c : I.r) I.back = std::max(I.back, c.lp.taps());
    for (auto& c : I.s) I.back = std::max(I.back, c.lp.taps());
    I.hist.assign(I.back, 0.f);
}
void FmSubcarriers::reset() { Impl& I = *p_; for (auto& c : I.r) { c.reset(); c.pi = 0; } I.files.reset(); I.publishRds2(); for (auto& c : I.s) c.reset(); I.ref.reset(); I.hist.assign(I.back, 0.f); I.refPow = 1e-9; }
void FmSubcarriers::setPi(int pi) { for (auto& c : p_->r) c.pi = pi; }
void FmSubcarriers::feed(const float* x, size_t n) {
    Impl& I = *p_;
    if (I.fm <= 0) return;
    I.hist.resize(I.back + n);
    std::copy(x, x + n, I.hist.begin() + (ptrdiff_t)I.back);
    x = I.hist.data() + I.back;
    I.ref.run(x, n, [&](cd v) { I.refPow += 0.003 * (std::norm(v) - I.refPow); });
    for (auto& c : I.r) c.feed(x, n);
    I.publishRds2();
    std::lock_guard<std::mutex> lk(I.mu);
    for (int i = 0; i < 2; i++) I.s[i].feed(x, n, I.refPow, I.listen == i);
    std::copy(I.hist.end() - (ptrdiff_t)I.back, I.hist.end(), I.hist.begin());
}
FmSubcarrierStatus FmSubcarriers::status() const {
    const Impl& I = *p_;
    FmSubcarrierStatus st;
    std::lock_guard<std::mutex> lk(I.mu);
    for (int i = 0; i < 3; i++) st.rds2[i] = I.rds2Snap[i];
    st.files = I.filesSnap; st.apps = I.appsSnap;
    for (int i = 0; i < 2; i++) { const ScaChan& c = I.s[i]; st.sca[i].carrierHz = c.f; st.sca[i].present = c.present; st.sca[i].snrDb = c.snr; }
    return st;
}
void FmSubcarriers::setScaListen(int ch) { std::lock_guard<std::mutex> lk(p_->mu); p_->listen = ch; }
int FmSubcarriers::scaListen() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->listen; }
void FmSubcarriers::takeScaAudio(std::vector<float>& out) {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (p_->listen >= 0 && p_->listen < 2) { auto& a = p_->s[p_->listen].audio; out.insert(out.end(), a.begin(), a.end()); a.clear(); }
}

} // namespace dect2
