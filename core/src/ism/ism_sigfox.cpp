// Sigfox uplink receiver. See ism_sigfox.h.
//
// Frame layer: sigfox/sigfox_proto.h, from the public Sigfox radio specification (EP-SPECS Rev. 1.3, 2019). The demodulator (narrow carrier
// tracks on a spectrogram, carrier frequency from the squared signal, symbol timing, differential bits) is this file's own.
// Not stated in the public text: which bit value is a phase change in the D-BPSK (both are tried; the frame type and the CRC decide).
// The authentication code is shown as received; the key is secret, so it is never checked.
#include "dect2/ism/ism_sigfox.h"
#include "dect2/dsp/fftutil.h"
#include "dect2/dsp/portable_rng.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <ctime>
#include <random>
#include "dect2/common/crc.h"
#include "dect2/common/mathconst.h"
#include "dect2/sigfox/sigfox_proto.h"
#include "ism_dsp.h"

namespace dect2 {

namespace {
constexpr double kBandHz = 98e3;         // the watched span: +-98 kHz around the dial
constexpr int kAvg = 8;                  // spectrogram frames averaged
constexpr double kThr = 3.1;             // carrier threshold over the median of the averaged spectrum
constexpr double kTrackHz = 350;         // peaks within this of a track belong to it
constexpr double kMinDurSec = 0.1;
constexpr double kMaxDurSec = 3.2;
constexpr double kGapSec = 0.15;     // an established track (kSureSec on the air) ends after this long without its peak
constexpr double kSureSec = 0.3;
constexpr double kRingSec = 3.8;
constexpr int kPreambleBits = sigfox::kPreambleBits;
using dect2::math::kPi;

std::string hexOf(uint64_t v, int digits) {
    char b[24];
    snprintf(b, sizeof b, "%0*llX", digits, (unsigned long long)v);
    return b;
}
}

// ------------------------------------------------------------------ test signal

void sigfoxAddBurst(cf32* x, size_t n, int64_t first, const SigfoxTx& t, double rate, double freqHz, double amp) {
    const std::vector<uint8_t> bits = sigfox::buildFrame(t.id, t.seq & 0xFFF, t.payload, t.rank, t.downlinkRequest, t.singleBit, t.bitValue);
    std::vector<int> s(bits.size() + 1, 1);   // one reference symbol, then a phase inversion for each 0 bit
    for (size_t i = 0; i < bits.size(); i++) s[i + 1] = bits[i] ? s[i] : -s[i];
    const int64_t i0 = (int64_t)std::llround(t.startSec * rate), cnt = (int64_t)((double)s.size() / t.baud * rate);
    const int64_t k0 = std::max<int64_t>(0, first - i0), k1 = std::min<int64_t>(cnt, first + (int64_t)n - i0);
    for (int64_t k = k0; k < k1; k++) {
        const double tt = (double)k / rate;
        const double pos = tt * t.baud;
        const size_t sy = std::min(s.size() - 1, (size_t)pos);
        const double fr = pos - (double)sy;
        double a = s[sy];
        if (sy > 0 && fr < 0.1) { const double q = 0.5 - 0.5 * std::cos(kPi * fr / 0.1); a = s[sy - 1] * (1 - q) + s[sy] * q; }
        const double ph = 2 * kPi * (freqHz * ((double)(i0 + k) / rate) + 0.5 * t.driftHzPerSec * tt * tt);
        x[i0 + k - first] += cf32((float)(amp * a * std::cos(ph)), (float)(amp * a * std::sin(ph)));
    }
}

std::vector<cf32> sigfoxSynth(double rate, double dialOff, double seconds, double snrDb, double cfoHz, const std::vector<SigfoxTx>& txs, uint32_t seed) {
    const size_t n = (size_t)(seconds * rate);
    std::vector<cf32> x(n);
    PortableRng rng(seed);   // the same noise on every platform
    for (auto& v : x) v = cf32((float)rng.gauss(0.1), (float)rng.gauss(0.1));
    const double n0 = 2 * 0.1 * 0.1 / rate;   // noise power per Hz
    for (const auto& t : txs) {
        const double amp = std::sqrt(std::pow(10.0, snrDb / 10.0) * 100.0 * n0) * std::pow(10.0, t.levelDb / 20.0);
        sigfoxAddBurst(x.data(), n, 0, t, rate, dialOff + t.offsetHz + cfoHz, amp);
    }
    return x;
}

// ------------------------------------------------------------------ receiver

struct SigfoxRx::Impl {
    double rate = 0, dialOff = 0, dialHz = 0;
    bool on = false;
    // front end
    int D1 = 1;
    double fs1 = 0;
    std::vector<float> taps;
    std::vector<cf32> pend;
    size_t pendPos = 0;
    ismdsp::ToneFir chan;                       // to 0 Hz and 400 kHz
    std::vector<cf32> cut, seg, part, line;     // work space, kept from call to call
    std::vector<size_t> edge;
    ismdsp::ToneTaps tone;
    std::vector<std::unique_ptr<Fft>> ffts;
    // 400 kHz ring and spectrogram
    std::vector<cf32> ring;
    uint64_t total1 = 0;
    int N = 4096, hop = 2048, nb = 0, kLo = 0;
    double binHz = 100;
    std::unique_ptr<Fft> fft;
    std::vector<float> win;
    std::vector<cf32> fb;
    std::vector<std::vector<float>> hist;
    std::vector<float> sum, E, srt;
    int hpos = 0;
    uint64_t nframes = 0;
    std::vector<float> wfAcc;
    std::vector<int> colOf;                     // the waterfall column of each bin
    int wfFrames = 0, rowFrames = 20;
    struct Track { double f = 0; uint64_t start = 0, last = 0; float peak = 0; bool dead = false; };
    std::vector<Track> tracks;
    SigfoxTelemetry tel;
    uint64_t seqNo = 0;
    struct Rep { double sec; };
    std::vector<std::vector<double>> repSecs;   // per message (parallel to tel.messages): the times of its repetitions (parallel to freqs)

    void configure(double r, double off, double dial, bool anyBand) {
        rate = r; dialOff = off; dialHz = dial;
        on = (anyBand || SigfoxRx::onSigfoxBand(dial)) && r >= 4e5;
        tel = SigfoxTelemetry();
        tel.active = on;
        repSecs.clear();
        tracks.clear();
        pend.clear(); pendPos = 0;
        total1 = 0; nframes = 0; hpos = 0; wfFrames = 0;
        if (!on) return;
        D1 = std::max(1, (int)std::floor(r / 400e3));
        fs1 = r / D1;
        const double fc = 108e3;
        const int nt = std::max(15, ((int)std::ceil(3.3 * r / std::max(50e3, fs1 - 2 * fc))) | 1);
        taps.resize(nt);
        double s = 0;
        for (int i = 0; i < nt; i++) {
            const double m = i - (nt - 1) / 2.0, f = fc / r;
            const double h = m == 0 ? 2 * f : std::sin(2 * kPi * f * m) / (kPi * m);
            taps[i] = (float)(h * (0.54 - 0.46 * std::cos(2 * kPi * i / (nt - 1))));
            s += taps[i];
        }
        for (auto& t : taps) t = (float)(t / s);
        chan.configure(taps, -2 * kPi * off / r, (size_t)D1);
        ring.assign((size_t)(kRingSec * fs1), cf32(0, 0));
        N = 256;
        while (N < 65536 && fs1 / (N * 2) >= 80.0) N *= 2;
        hop = N / 2;
        binHz = fs1 / N;
        fft = std::make_unique<Fft>(N);
        win.resize(N);
        for (int i = 0; i < N; i++) win[i] = (float)(0.5 - 0.5 * std::cos(2 * kPi * (i + 0.5) / N));
        fb.assign(N, cf32(0, 0));
        const int half = (int)(kBandHz / binHz);
        nb = 2 * half + 1;
        kLo = -half;
        hist.assign(kAvg, std::vector<float>(nb, 0.f));
        sum.assign(nb, 0.f); E.assign(nb, 0.f);
        wfAcc.assign(kSigfoxCols, 0.f);
        colOf.resize(nb);
        for (int j = 0; j < nb; j++) colOf[j] = (int)((int64_t)j * kSigfoxCols / nb);
        rowFrames = std::max(1, (int)std::lround(0.1 * fs1 / hop));
        tel.cols = kSigfoxCols;
    }

    void feed(const cf32* x, size_t n) {
        if (!on) return;
        const size_t nt = taps.size();
        while (n > 0) {
            const size_t m = std::min<size_t>(4096, n), had = pend.size();
            pend.resize(had + m);
            ismdsp::cleanCopy(x, pend.data() + had, m);
            x += m; n -= m;
            if (pend.size() < pendPos + nt) continue;
            const size_t k = (pend.size() - pendPos - nt) / (size_t)D1 + 1;
            cut.resize(k);
            chan.run(pend.data() + pendPos, cut.data(), k);
            pendPos += k * (size_t)D1;
            const size_t gone = std::min(pendPos, pend.size());
            pend.erase(pend.begin(), pend.begin() + (ptrdiff_t)gone);
            pendPos -= gone;
            push(cut.data(), k);
        }
    }

    void push(const cf32* v, size_t n) {   // to the ring, a spectrum every hop samples
        while (n > 0) {
            const size_t at = (size_t)(total1 % ring.size()), m = std::min({n, ring.size() - at, (size_t)hop - (size_t)(total1 % (uint64_t)hop)});
            std::copy(v, v + m, ring.begin() + (ptrdiff_t)at);
            v += m; n -= m; total1 += m;
            if (total1 % (uint64_t)hop == 0 && total1 >= (uint64_t)N) frame();
        }
    }

    double sec(uint64_t s1) const { return (double)s1 / fs1; }

    void frame() {
        const uint64_t base = total1 - N;
        {   // the last N samples of the ring, in two runs (no division per sample)
            const size_t R = ring.size(), b0 = (size_t)(base % R), n0 = std::min((size_t)N, R - b0);
            for (size_t i = 0; i < n0; i++) fb[i] = ring[b0 + i] * win[i];
            for (size_t i = n0; i < (size_t)N; i++) fb[i] = ring[i - n0] * win[i];
        }
        fft->forward(fb.data());
        std::vector<float>& h = hist[hpos];
        for (int j = 0; j < nb; j++) {
            const int k = kLo + j < 0 ? kLo + j + N : kLo + j;   // (kLo + j + N) % N, kLo > -N
            const float p = std::norm(fb[k]);
            sum[j] += p - h[j];
            h[j] = p;
        }
        hpos = (hpos + 1) % kAvg;
        nframes++;
        if (nframes < (uint64_t)kAvg + 1) return;
        for (int j = 0; j < nb; j++) E[j] = std::max(0.f, sum[j]) / kAvg;
        srt = E;
        std::nth_element(srt.begin(), srt.begin() + nb / 2, srt.end());
        const float noise = std::max(1e-20f, srt[nb / 2]);
        const float thr = (float)(kThr * noise);
        // waterfall
        for (int j = 0; j < nb; j++) {
            const int c = colOf[j];
            wfAcc[c] = std::max(wfAcc[c], E[j] / noise);
        }
        if (++wfFrames >= rowFrames) {
            wfFrames = 0;
            for (int c = 0; c < kSigfoxCols; c++) {
                const double db = 10 * std::log10(std::max(1e-3f, wfAcc[c]));
                tel.rows.push_back((uint8_t)std::max(0.0, std::min(255.0, db * 6.0)));
                wfAcc[c] = 0;
            }
            tel.rowCount++;
            if (tel.rows.size() > kSigfoxRowsMax * kSigfoxCols) tel.rows.erase(tel.rows.begin(), tel.rows.begin() + kSigfoxCols);
        }
        // narrow carriers
        std::vector<char> hit(tracks.size(), 0);
        for (int j = 1; j + 1 < nb; j++) {
            if (!(E[j] > thr && E[j] >= E[j - 1] && E[j] >= E[j + 1])) continue;
            const double a = std::log(E[j - 1] + 1e-30), b = std::log(E[j] + 1e-30), c = std::log(E[j + 1] + 1e-30);
            const double den = a - 2 * b + c;
            const double d = den < -1e-9 ? 0.5 * (a - c) / den : 0.0;
            const double f = (kLo + j + std::max(-1.0, std::min(1.0, d))) * binHz;
            int ti = -1;
            for (size_t t = 0; t < tracks.size(); t++) if (std::fabs(tracks[t].f - f) <= kTrackHz) { ti = (int)t; break; }
            if (ti < 0) {
                Track t;
                t.f = f; t.peak = E[j];
                t.last = total1;
                t.start = total1 > (uint64_t)(N + (kAvg + 2) * hop) ? total1 - (uint64_t)(N + (kAvg + 2) * hop) : 0;
                tracks.push_back(t);
                hit.push_back(1);
            } else {
                Track& t = tracks[ti];
                if (E[j] >= 0.7f * t.peak) t.f = 0.5 * t.f + 0.5 * f;
                t.peak = std::max(t.peak * 0.995f, E[j]);
                t.last = total1;
                hit[ti] = 1;
            }
        }
        for (size_t t = 0; t < tracks.size();) {
            Track& tr = tracks[t];
            if (sec(tr.last - tr.start) > kMaxDurSec) tr.dead = true;
            // a weak carrier drops under the threshold now and then (its spectrum moves with the bits): once it has been there a while only
            // a longer gap ends it; a young track (most often a noise peak) goes at once
            const double gap = sec(tr.last - tr.start) >= kSureSec ? std::max(4.0 * hop, kGapSec * fs1) : 4.0 * hop;
            if (total1 - tr.last > (uint64_t)gap) {
                if (!tr.dead && sec(tr.last - tr.start) >= kMinDurSec) finish(tr);
                tracks.erase(tracks.begin() + (ptrdiff_t)t);
            } else t++;
        }
    }

    // ---------------------------------------------------------------- one carrier

    void finish(const Track& tr) {
        tel.carriers++;
        const uint64_t pad = (uint64_t)(0.06 * fs1);
        uint64_t s0 = tr.start > pad ? tr.start - pad : 0, s1 = std::min(total1, tr.last + pad);
        if (total1 > ring.size() && s0 < total1 - ring.size()) s0 = total1 - ring.size();
        if (s1 <= s0 + 1000) return;
        const size_t L = (size_t)(s1 - s0), at = (size_t)(s0 % ring.size());
        const cf32* x = ring.data() + at;
        if (at + L > ring.size()) {
            seg.assign(ring.begin() + (ptrdiff_t)at, ring.end());
            seg.insert(seg.end(), ring.begin(), ring.begin() + (ptrdiff_t)(L - seg.size()));
            x = seg.data();
        }
        // no frame is shorter than minSymbols(): a carrier too short for one at a bit rate is not demodulated at it
        const auto fits = [&](int baud) { return (size_t)((double)L / (fs1 / (20.0 * baud))) / 20 >= (size_t)minSymbols(); };
        if (!fits(600)) return;
        std::vector<std::complex<double>> y6, y;
        cutTo12k(x, L, tr.f, y6);
        for (int baud : {100, 600}) {
            if (!fits(baud)) continue;
            if (baud == 100) {   // 20 samples per symbol at 100 bit/s: six of the 600 bit/s ones
                y.assign(std::min(y6.size() / 6, (size_t)((double)L / (fs1 / 2000.0))), {0, 0});
                for (size_t k = 0; k < y.size(); k++) { for (size_t i = 0; i < 6; i++) y[k] += y6[6 * k + i]; y[k] /= 6.0; }
            } else y.swap(y6);
            SigfoxMessage m;
            double f = 0;
            if (demod(y, tr.f, baud, m, f)) {
                m.sec = sec(s0);
                report(m, f);
                return;
            }
        }
    }

    // the symbols a burst needs to be taken for a frame: the preamble, the shortest frame of the specification, and one for the differential products
    static int minSymbols() {
        static const int v = [] {
            int n = 0, c = 1 << 20;
            const sigfox::FrameType* t = sigfox::frameTypes(n);
            for (int i = 0; i < n; i++) c = std::min(c, t[i].container);
            return kPreambleBits + sigfox::frameBitsAfterPreamble(c) + 1;
        }();
        return v;
    }

    // L samples mixed by the coarse frequency f0 and cut to 12 kHz with a moving average (fractional edges)
    void cutTo12k(const cf32* x, size_t L, double f0, std::vector<std::complex<double>>& y) {
        const double step = fs1 / 12000.0, w = -2 * kPi * f0 / fs1;
        const size_t nOut = (size_t)((double)L / step);
        edge.resize(nOut + 1); part.resize(nOut);
        for (size_t k = 0; k <= nOut; k++) edge[k] = std::min(L - 1, (size_t)((double)k * step));
        const size_t longest = (size_t)step + 2;
        tone.set(nullptr, longest, w);
        std::vector<std::complex<double>> turn(longest);
        for (size_t i = 0; i < longest; i++) turn[i] = std::polar(1.0, w * (double)i);
        ismdsp::blockSums(x, edge.data(), tone, part.data(), nOut);
        // the part of the sample at edge k that belongs to the output before it
        const auto over = [&](size_t k, const std::complex<double>& ph) {
            const cf32 v = x[edge[k]];
            return ph * std::complex<double>(v.real(), v.imag()) * ((double)k * step - (double)edge[k]);
        };
        y.resize(nOut);
        std::complex<double> ph(1, 0), a = over(0, ph);
        for (size_t k = 0; k < nOut; k++) {
            const std::complex<double> s = ph * std::complex<double>(part[k].real(), part[k].imag());
            ph *= turn[edge[k + 1] - edge[k]];
            if ((k & 255) == 255) ph /= std::abs(ph);
            const std::complex<double> b = over(k + 1, ph);
            y[k] = (s + b - a) / step;
            a = b;
        }
    }

    Fft& fftOf(int n) {
        for (auto& f : ffts) if (f->size() == n) return *f;
        ffts.push_back(std::make_unique<Fft>(n));
        return *ffts.back();
    }

    // y: the carrier mixed by f0, 20 samples per symbol
    bool demod(std::vector<std::complex<double>>& y, double f0, int baud, SigfoxMessage& msg, double& fCarrier) {
        const double R1 = 20.0 * baud;
        const size_t nOut = y.size();
        // fine frequency: the square of a BPSK signal is a line at twice the carrier
        int NF = 4096;
        while ((size_t)NF < nOut * 4) NF *= 2;
        std::vector<cf32>& z = line;
        z.assign((size_t)NF, cf32(0, 0));
        // f(k, e^(j (w0 + w k))) for k < nOut, the phasors from a table of 64 and one per block: no chain of products from sample to sample
        const auto turned = [nOut](double w0, double w, auto&& f) {
            double tr[64], ti[64];
            for (int i = 0; i < 64; i++) { tr[i] = std::cos(w * i); ti[i] = std::sin(w * i); }
            for (size_t k = 0; k < nOut; k += 64) {
                const double cr = std::cos(w0 + w * (double)k), ci = std::sin(w0 + w * (double)k);
                const size_t m = std::min<size_t>(64, nOut - k);
                for (size_t i = 0; i < m; i++) f(k + i, cr * tr[i] - ci * ti[i], cr * ti[i] + ci * tr[i]);
            }
        };
        turned(kPi / (double)nOut, 2 * kPi / (double)nOut, [&](size_t k, double c, double) {   // squared, under a Hann window
            const double a = y[k].real(), b = y[k].imag(), h = 0.5 - 0.5 * c;
            z[k] = cf32((float)((a * a - b * b) * h), (float)(2 * a * b * h));
        });
        fftOf(NF).forward(z.data());
        const double df = R1 / NF, range = 0.12 * R1 * 2;
        const int kMax = (int)(range / df);
        std::vector<float> mag(2 * kMax + 1);
        int kb = 0;
        for (int i = 0; i < kMax; i++) mag[i] = std::norm(z[NF - kMax + i]);
        for (int i = 0; i <= kMax; i++) mag[kMax + i] = std::norm(z[i]);
        for (int d = -kMax; d <= kMax; d++) if (mag[d + kMax] > mag[kb + kMax]) kb = d;
        double fr = 0;
        {
            // over 25 times the median: more than half of the bins, times 25, are under it
            const float top = mag[kb + kMax];
            int under = 0;
            for (const float v : mag) under += 25.f * v < top;
            if (under > kMax && kb > -kMax && kb < kMax) {
                const double a = std::log(mag[kb + kMax - 1] + 1e-30), b = std::log(mag[kb + kMax] + 1e-30), c = std::log(mag[kb + kMax + 1] + 1e-30);
                const double den = a - 2 * b + c;
                const double d = den < -1e-9 ? 0.5 * (a - c) / den : 0.0;
                fr = (kb + std::max(-1.0, std::min(1.0, d))) * df / 2;
            }
        }
        fCarrier = f0 + fr;
        // turned by the fine frequency, and summed up: sum[k + sps] - sum[k] is a symbol that starts at k
        std::vector<std::complex<double>> sum2(nOut + 1);
        double sr = 0, si = 0;
        turned(0, -2 * kPi * fr / R1, [&](size_t k, double c, double d) {
            const double a = y[k].real(), b = y[k].imag();
            sr += a * c - b * d; si += a * d + b * c;
            sum2[k + 1] = {sr, si};
        });
        // symbol timing: the alignment where the sums over a symbol are strongest
        const int sps = 20;
        int bp = 0;
        double bm = -1;
        for (int p = 0; p < sps; p++) {
            double m = 0;
            for (size_t k = (size_t)p; k + sps <= nOut; k += sps) m += std::norm(sum2[k + sps] - sum2[k]);
            if (m > bm) { bm = m; bp = p; }
        }
        std::vector<std::complex<double>> S;
        for (size_t k = (size_t)bp; k + sps <= nOut; k += sps) S.push_back((sum2[k + sps] - sum2[k]) / (double)sps);
        const int ns = (int)S.size();
        if (ns < 40) return false;
        std::vector<double> pw(ns);
        for (int i = 0; i < ns; i++) pw[i] = std::norm(S[i]);
        std::vector<double> sp = pw;
        std::nth_element(sp.begin(), sp.begin() + (ptrdiff_t)(sp.size() * 6 / 10), sp.end());
        const double ref = sp[sp.size() * 6 / 10], gate = 0.3 * ref;
        int n0 = -1, n1 = -1;
        for (int i = 0; i + 1 < ns; i++) if (pw[i] > gate && pw[i + 1] > gate) { n0 = i; break; }
        for (int i = ns - 1; i > 0; i--) if (pw[i] > gate && pw[i - 1] > gate) { n1 = i; break; }
        if (n0 < 0 || n1 <= n0 + kPreambleBits) return false;
        // differential products, turned back by the local phase step per symbol: a carrier that drifts during the burst (the specification allows
        // tens of Hz per second, and a residual offset adds to it) turns each product a little; the square of the products removes the
        // modulation, and its average over 31 symbols gives that turn (within +-90 degrees per symbol)
        std::vector<std::complex<double>> dp(ns - 1), d2(ns - 1);
        for (int i = 0; i + 1 < ns; i++) { dp[i] = S[i + 1] * std::conj(S[i]); d2[i] = dp[i] * dp[i] / (std::abs(dp[i]) + 1e-30); }
        std::vector<std::complex<double>> c2(ns);
        c2[0] = 0;
        for (int i = 0; i + 1 < ns; i++) c2[i + 1] = c2[i] + d2[i];
        std::vector<uint8_t> b(ns - 1);
        const auto decide = [&](int from, int to) { for (int i = std::max(0, from); i < std::min(ns - 1, to); i++) {
            const int lo = std::max(0, i - 15), hi = std::min(ns - 1, i + 16);
            const std::complex<double> w = c2[hi] - c2[lo];
            const double turn = 0.5 * std::arg(w);
            b[i] = (dp[i] * std::polar(1.0, -turn)).real() > 0 ? 1 : 0;   // 1: no phase change (or the other way: both tried)
        } };
        // the bits where a preamble can be; the rest only when one is there (17 of 19 alternate, in either polarity)
        const int p0 = n0 - 2, p1 = n0 + 5 + kPreambleBits;
        decide(p0, p1);
        bool pre = false;
        for (int st = std::max(0, p0); st <= n0 + 5 && st + kPreambleBits <= ns - 1; st++) {
            int ok = 0;
            for (int j = 0; j < kPreambleBits; j++) ok += b[st + j] == (uint8_t)(j % 2 == 0);
            pre = pre || ok >= 17 || ok <= kPreambleBits - 17;
        }
        if (!pre) return false;
        decide(p1, ns - 1);   // nothing reads the bits before p0
        // the preamble (alternating bits) starts at the power step, give or take a few symbols: as it repeats every two bits, more than one
        // start fits it, and the frame type and the CRC decide
        sigfox::Uplink u;
        bool found = false;
        for (int pol = 0; pol < 2 && !found; pol++) {
            std::vector<uint8_t> bb = b;
            if (pol) for (auto& v : bb) v ^= 1;
            for (int sh = -2; sh <= 5 && !found; sh++) {
                const int st = n0 + sh;
                if (st < 0 || st + kPreambleBits > (int)bb.size()) continue;
                int ok = 0;
                for (int j = 0; j < kPreambleBits; j++) ok += bb[st + j] == (uint8_t)(j % 2 == 0);
                if (ok < 17) continue;
                if (sigfox::parseFrame(bb, (size_t)st + kPreambleBits, u) && st + kPreambleBits + sigfox::frameBitsAfterPreamble(u.container) <= n1 + 4) found = true;
            }
        }
        if (!found) return false;
        msg = SigfoxMessage();
        msg.baud = baud;
        msg.len = (int)u.payload.size();
        msg.frameType = u.ft;
        msg.li = u.li;
        msg.repeatFlag = u.rep;
        msg.downlinkRequest = u.downlinkRequest;
        msg.singleBit = u.singleBit; msg.bitValue = u.bitValue;
        msg.control = u.control;
        msg.container = u.container;
        msg.rankMask = 1 << (u.rank - 1);
        msg.seq = u.mc;
        msg.id = sigfox::idHex(u.id);
        msg.payload = sigfox::hexOf(u.payload);
        msg.mac = sigfox::hexOf(u.auth);
        msg.crc = hexOf(u.crc, 4);
        double acc = 0;
        for (int i = n0; i <= n1; i++) acc += pw[i];
        msg.levelDb = (float)(10 * std::log10(std::max(1e-30, acc / (n1 - n0 + 1))));
        return true;
    }

    void report(SigfoxMessage m, double fRel) {
        const int64_t now = (int64_t)std::time(nullptr);
        const double fAbs = dialHz > 0 ? dialHz + fRel : fRel;
        tel.frames++;
        for (size_t i = 0; i < tel.messages.size(); i++) {
            SigfoxMessage& q = tel.messages[i];
            if (q.id != m.id || q.seq != m.seq || q.payload != m.payload) continue;
            // the repetitions come within a few seconds of each other, but not always decoded in time order: carriers on other
            // frequencies are finished at different moments
            std::vector<double>& ts = repSecs[i];
            bool nearBy = false, same = false;   // same: one transmission seen twice (a wide 600 bit/s signal gives two peaks)
            for (size_t j = 0; j < ts.size(); j++) {
                nearBy = nearBy || std::fabs(m.sec - ts[j]) <= 20.0;
                same = same || (std::fabs(q.freqs[j] - fAbs) < 2e3 && std::fabs(m.sec - ts[j]) < 0.5);
            }
            if (!nearBy) continue;
            if (!same) { q.reps++; q.freqs.push_back(fAbs); ts.push_back(m.sec); q.sec = std::min(q.sec, m.sec); }
            q.rankMask |= m.rankMask;
            q.wallTime = now;
            q.levelDb = std::max(q.levelDb, m.levelDb);
            seqNo++;
            std::rotate(tel.messages.begin(), tel.messages.begin() + (ptrdiff_t)i, tel.messages.begin() + (ptrdiff_t)i + 1);
            std::rotate(repSecs.begin(), repSecs.begin() + (ptrdiff_t)i, repSecs.begin() + (ptrdiff_t)i + 1);
            return;
        }
        m.wallTime = m.firstWall = now;
        m.reps = 1;
        m.freqs = {fAbs};
        tel.messages.insert(tel.messages.begin(), m);
        repSecs.insert(repSecs.begin(), std::vector<double>{m.sec});
        if (tel.messages.size() > kSigfoxMsgMax) { tel.messages.pop_back(); repSecs.pop_back(); }
        seqNo++;
    }
};

SigfoxRx::SigfoxRx() : p_(std::make_unique<Impl>()) {}
SigfoxRx::~SigfoxRx() = default;
void SigfoxRx::configure(double r, double off, double dial, bool anyBand) { p_->configure(r, off, dial, anyBand); }
void SigfoxRx::feed(const cf32* x, size_t n) { p_->feed(x, n); }
const SigfoxTelemetry& SigfoxRx::telemetry() const { return p_->tel; }
void SigfoxRx::clear() { p_->tel.messages.clear(); p_->repSecs.clear(); p_->tel.carriers = p_->tel.frames = 0; }

bool SigfoxRx::onSigfoxBand(double dialHz) {
    if (dialHz <= 0) return true;
    int nz = 0;
    const sigfox::Zone* z = sigfox::zones(nz);
    for (int i = 0; i < nz; i++) if (std::fabs(dialHz - z[i].ulMhz * 1e6) < 0.15e6) return true;
    return false;
}

} // namespace dect2
