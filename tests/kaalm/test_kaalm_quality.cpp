// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KAAL-M codec objective quality: SNR, segmental SNR and per-band log-spectral distortion per profile and layer prefix on
// synthetic music-like signals and a small wav from the repo; byte sizes, monotonic quality, dropped layers, stereo image.
// Objective numbers only. No listening test was done.
#include "dect2/kaalm/music_codec.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <fstream>

using namespace dect2::kaalm;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { fails++; std::printf("FAIL line %d: ", __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)
static unsigned rs = 7;
static double rnd() { rs = rs * 1664525u + 1013904223u; return (rs >> 8) / 8388608.0 - 1.0; }
typedef std::vector<float> Pcm;  // interleaved

static Pcm music(int rate, int ch, double sec) {  // decaying harmonic notes, a bass line, noise bursts, panned
    rs = 7;  // identical noise on every call
    const size_t N = (size_t)(rate * sec);
    Pcm p(N * ch, 0.f);
    const double notes[8] = {220, 277.2, 329.6, 440, 392, 523.3, 293.7, 349.2};
    for (size_t i = 0; i < N; i++) {
        const double t = (double)i / rate;
        const int ni = (int)(t / 0.25);
        const double nt = t - ni * 0.25, f = notes[ni % 8], env = std::exp(-nt * 6.0);
        double v = 0;
        for (int h = 1; h <= 6; h++) v += std::sin(2 * M_PI * f * h * t) / (h * h);
        v *= 0.3 * env;
        const double bass = 0.2 * std::sin(2 * M_PI * 55.0 * t) * (0.6 + 0.4 * std::sin(2 * M_PI * 2 * t));
        const double hit = (std::fmod(t, 0.5) < 0.01) ? 0.4 * rnd() : 0.0;
        const double pan = 0.5 + 0.4 * std::sin(2 * M_PI * 0.3 * t);
        const double mono = v + bass + hit;
        if (ch == 1) p[i] = (float)mono;
        else { p[2 * i] = (float)(mono * (1 - pan) * 1.4 + 0.02 * rnd()); p[2 * i + 1] = (float)(mono * pan * 1.4 + 0.02 * rnd()); }
    }
    return p;
}


static Pcm speech(int rate, double sec) {  // mono: voiced vowels (glottal pulses, drifting f0, 3 formants), fricative noise, pauses
    rs = 7;  // identical noise on every call
    const size_t N = (size_t)(rate * sec);
    Pcm p(N, 0.f);
    const double form[4][3] = {{700, 1200, 2600}, {300, 2200, 3000}, {500, 1500, 2500}, {350, 900, 2400}};
    double ph = 0, y1[3] = {0, 0, 0}, y2[3] = {0, 0, 0};
    for (size_t i = 0; i < N; i++) {
        const double t = (double)i / rate, syl = t / 0.22;
        const int si = (int)syl;
        const double sp = syl - si;
        const int kind = si % 5 == 4 ? 2 : (si % 7 == 6 ? 0 : 1);  // 2 fricative, 0 pause, 1 vowel
        const double env = std::sin(M_PI * sp) * (kind ? 1.0 : 0.0);
        const double f0 = 110 + 25 * std::sin(2 * M_PI * 0.7 * t) + 10 * std::sin(2 * M_PI * 5 * t);
        ph += f0 / rate;
        if (ph >= 1) ph -= 1;
        const double pulse = ph < 0.02 ? 1.0 : 0.0;
        double v = 0;
        if (kind == 1) {
            for (int f = 0; f < 3; f++) {
                const double fr = form[si % 4][f], r = 0.96 - 0.01 * f, w = 2 * M_PI * fr / rate;
                const double y = pulse + 2 * r * std::cos(w) * y1[f] - r * r * y2[f];
                y2[f] = y1[f]; y1[f] = y;
                v += y * (f == 0 ? 0.03 : 0.015);
            }
        } else if (kind == 2) {
            v = 0.25 * rnd();
        }
        p[i] = (float)(v * env * 3.0);
    }
    return p;
}

static void dec(const Config& c, const std::vector<std::vector<Packet>>& gr, int layers, size_t frames, Pcm& out, bool dropStereoOnly = false) {
    Decoder d(c, (long long)frames);
    out.clear();
    for (auto& g : gr) {
        std::vector<Packet> l(g.size());
        for (int k = 0; k < (int)g.size(); k++)
            if (k < layers && !(dropStereoOnly && k == 1 && c.channels == 2)) l[k] = g[k];
        d.decodeGroup(l, out);
    }
    d.finish(out);
}

struct Metrics { double snr, seg, lsd[6], bsnr, bsd; };
static Metrics measure(const Pcm& a, const Pcm& b, int ch, int rate) {
    Metrics m{};
    const size_t N = std::min(a.size(), b.size()) / ch;
    double s = 0, e = 0;
    for (size_t i = 0; i < N * ch; i++) { s += (double)a[i] * a[i]; e += ((double)a[i] - b[i]) * ((double)a[i] - b[i]); }
    m.snr = 10 * std::log10((s + 1e-20) / (e + 1e-20));
    const size_t seg = (size_t)rate / 50;
    double acc = 0; int cnt = 0;
    for (size_t o = 0; o + seg <= N; o += seg) {
        double ss = 0, ee = 0;
        for (size_t i = o; i < o + seg; i++) for (int c = 0; c < ch; c++) { const double x = a[i * ch + c], y = b[i * ch + c]; ss += x * x; ee += (x - y) * (x - y); }
        if (ss < 1e-6 * seg) continue;
        acc += std::max(-10.0, std::min(35.0, 10 * std::log10(ss / (ee + 1e-20)))); cnt++;
    }
    m.seg = cnt ? acc / cnt : 0;
    Fft f(1000);  // 1000-point frames: 5 bands by decade-ish edges (Hz)
    const double edges[7] = {0, 300, 800, 2000, 4000, 8000, 1e9};
    double lsd[6] = {0}; long long lc[6] = {0};
    std::vector<std::complex<double>> x(1000), X(1000), y(1000), Y(1000);
    for (size_t o = 0; o + 1000 <= N; o += 500) {
        for (int i = 0; i < 1000; i++) { const double w = 0.5 - 0.5 * std::cos(2 * M_PI * i / 1000); x[i] = a[(o + i) * ch] * w; y[i] = b[(o + i) * ch] * w; }
        f.transform(x.data(), X.data()); f.transform(y.data(), Y.data());
        for (int k = 1; k < 500; k++) {
            const double hz = (double)k * rate / 1000; int bi = 0;
            while (hz >= edges[bi + 1]) bi++;
            if (bi > 5) continue;
            const double pa = std::norm(X[k]) + 1e-9, pb = std::norm(Y[k]) + 1e-9;
            lsd[bi] += std::fabs(10 * std::log10(pa / pb)); lc[bi]++;
        }
    }
    for (int i = 0; i < 6; i++) m.lsd[i] = lc[i] ? lsd[i] / lc[i] : 0;
    {   // critical-band measures: per frame and Bark band, SNR (waveform, clipped -10..30 dB) and |log band power difference| (spectral)
        const double be[25] = {0, 100, 200, 300, 400, 510, 630, 770, 920, 1080, 1270, 1480, 1720, 2000, 2320, 2700, 3150, 3700, 4400, 5300, 6400, 7700, 9500, 12000, 15500};
        const int FN = 1000;
        Fft g(FN);
        double snrAcc = 0, sdAcc = 0; long long cnt = 0;
        std::vector<std::complex<double>> xa(FN), XA(FN), xb(FN), XB(FN), xe(FN), XE(FN);
        for (size_t o = 0; o + FN <= N; o += FN / 2) {
            for (int i = 0; i < FN; i++) {
                const double w = 0.5 - 0.5 * std::cos(2 * M_PI * i / FN), x = a[(o + i) * ch], y = b[(o + i) * ch];
                xa[i] = x * w; xb[i] = y * w; xe[i] = (x - y) * w;
            }
            g.transform(xa.data(), XA.data()); g.transform(xb.data(), XB.data()); g.transform(xe.data(), XE.data());
            for (int bi = 0; bi < 24; bi++) {
                if (be[bi + 1] > rate / 2.0 - 100) break;
                double pa = 0, pb = 0, pe = 0;
                for (int k = 1; k < FN / 2; k++) {
                    const double hz = (double)k * rate / FN;
                    if (hz < be[bi] || hz >= be[bi + 1]) continue;
                    pa += std::norm(XA[k]); pb += std::norm(XB[k]); pe += std::norm(XE[k]);
                }
                if (pa < 1e-6) continue;
                snrAcc += std::max(-10.0, std::min(30.0, 10 * std::log10(pa / (pe + 1e-12))));
                sdAcc += std::fabs(10 * std::log10((pa + 1e-9) / (pb + 1e-9)));
                cnt++;
            }
        }
        m.bsnr = cnt ? snrAcc / cnt : 0; m.bsd = cnt ? sdAcc / cnt : 0;
    }
    return m;
}

static bool loadWav(const char* path, Pcm& out, int& rate) {
    std::ifstream f(path, std::ios::binary);
    if (!f) return false;
    std::vector<char> d((std::istreambuf_iterator<char>(f)), {});
    if (d.size() < 44 || std::memcmp(d.data(), "RIFF", 4)) return false;
    rate = *(int*)&d[24];
    if (*(short*)&d[22] != 1 || *(short*)&d[34] != 16) return false;
    size_t o = 12;
    while (o + 8 < d.size() && std::memcmp(&d[o], "data", 4)) o += 8 + *(unsigned*)&d[o + 4];
    if (o + 8 >= d.size()) return false;
    const size_t n = std::min<size_t>(*(unsigned*)&d[o + 4], d.size() - o - 8) / 2;
    out.resize(n);
    for (size_t i = 0; i < n; i++) out[i] = *(short*)&d[o + 8 + 2 * i] / 32768.f;
    return true;
}

static void runCase(const char* name, const Config& c, const Pcm& in, bool strictMonotonic) {
    Encoder enc(c);
    const clock_t t0 = clock();
    auto gr = enc.encode(in);
    const double encMs = 1000.0 * (clock() - t0) / CLOCKS_PER_SEC / ((double)in.size() / c.channels / c.ioRate);
    const ProfileInfo& pi = enc.info();
    const size_t frames = in.size() / c.channels;
    for (auto& g : gr) for (int k = 0; k < pi.numLayers; k++) CHECK((int)g[k].size() == pi.layerBytes[k], "layer %d size %zu", k, g[k].size());
    double prevSnr = -1e9;
    for (int L = 1; L <= pi.numLayers; L++) {
        Pcm out;
        const clock_t t1 = clock();
        dec(c, gr, L, frames, out);
        if (L == pi.numLayers) std::printf("%-22s cpu: encode %.0f ms, decode %.0f ms per second of audio\n", name, encMs, 1000.0 * (clock() - t1) / CLOCKS_PER_SEC / ((double)frames / c.ioRate));
        CHECK(out.size() == in.size(), "length %zu vs %zu", out.size(), in.size());
        const Metrics m = measure(in, out, c.channels, c.ioRate);
        std::printf("%-22s %s layers=%d %5.1f kbit/s  SNR %6.2f  segSNR %6.2f  barkSNR %6.2f  barkSD %5.2f dB  LSD <300:%4.1f <800:%4.1f <2k:%4.1f <4k:%4.1f <8k:%4.1f\n", name,
                    c.profile == Profile::Std ? "Std" : "Hi ", L, pi.kbitPerSecond(L), m.snr, m.seg, m.bsnr, m.bsd, m.lsd[0], m.lsd[1], m.lsd[2], m.lsd[3], m.lsd[4]);
        if (strictMonotonic && L > 1) CHECK(m.snr > prevSnr - 0.05, "SNR dropped with more layers: %.2f -> %.2f", prevSnr, m.snr);
        prevSnr = m.snr;
    }
    std::printf("%-22s ops/group: fft butterflies %lld, range symbols %lld (%lld search passes, %lld quantiser evals)\n", name,
                enc.stats().fftButterflies / enc.stats().groups, enc.stats().rangeSymbols / enc.stats().groups,
                enc.stats().searchPasses / enc.stats().groups, enc.stats().quantised / enc.stats().groups);
}

// level of each channel (rms) of a decoded stereo signal
static void levels(const Pcm& p, double& l, double& r) {
    double a = 0, b = 0;
    for (size_t i = 0; i + 1 < p.size(); i += 2) { a += (double)p[i] * p[i]; b += (double)p[i + 1] * p[i + 1]; }
    l = std::sqrt(a / (p.size() / 2)); r = std::sqrt(b / (p.size() / 2));
}

// Stereo image: per band (Hz edges below) and 1000-point frame, inter-channel level difference error (dB) and inter-channel
// correlation (real part of the cross spectrum over sqrt of both powers) error, averaged over frames and bands with signal.
struct Image { double ild = 0, ic = 0; };
static Image stereoImage(const Pcm& a, const Pcm& b, int rate) {
    const int FN = 1000;
    const double be[7] = {0, 300, 800, 2000, 4000, 8000, 12000};
    Fft f(FN);
    std::vector<std::complex<double>> al(FN), ar(FN), bl(FN), br(FN), AL(FN), AR(FN), BL(FN), BR(FN);
    double ildAcc = 0, icAcc = 0; long long cnt = 0;
    const size_t N = std::min(a.size(), b.size()) / 2;
    for (size_t o = 0; o + FN <= N; o += FN / 2) {
        for (int i = 0; i < FN; i++) {
            const double w = 0.5 - 0.5 * std::cos(2 * M_PI * i / FN);
            al[i] = a[2 * (o + i)] * w; ar[i] = a[2 * (o + i) + 1] * w; bl[i] = b[2 * (o + i)] * w; br[i] = b[2 * (o + i) + 1] * w;
        }
        f.transform(al.data(), AL.data()); f.transform(ar.data(), AR.data()); f.transform(bl.data(), BL.data()); f.transform(br.data(), BR.data());
        for (int bi = 0; bi < 6; bi++) {
            if (be[bi + 1] > rate / 2.0 - 100) break;
            double pl = 0, pr = 0, x = 0, ql = 0, qr = 0, y = 0;
            for (int k = 1; k < FN / 2; k++) {
                const double hz = (double)k * rate / FN;
                if (hz < be[bi] || hz >= be[bi + 1]) continue;
                pl += std::norm(AL[k]); pr += std::norm(AR[k]); x += std::real(AL[k] * std::conj(AR[k]));
                ql += std::norm(BL[k]); qr += std::norm(BR[k]); y += std::real(BL[k] * std::conj(BR[k]));
            }
            if (pl + pr < 1e-5) continue;
            ildAcc += std::min(20.0, std::fabs(10 * std::log10((pl + 1e-9) / (pr + 1e-9)) - 10 * std::log10((ql + 1e-9) / (qr + 1e-9))));
            icAcc += std::fabs(x / std::sqrt(pl * pr + 1e-18) - y / std::sqrt(ql * qr + 1e-18));
            cnt++;
        }
    }
    Image m; m.ild = cnt ? ildAcc / cnt : 0; m.ic = cnt ? icAcc / cnt : 0;
    return m;
}

static Pcm ambience(int rate, double sec) {  // a panned tone chord, a shared noise floor, plus independent noise per channel
    rs = 7;  // identical noise on every call
    const size_t N = (size_t)(rate * sec);
    Pcm p(N * 2);
    double lp = 0, lp2 = 0, lp3 = 0;
    for (size_t i = 0; i < N; i++) {
        const double t = (double)i / rate;
        const double tone = 0.25 * std::sin(2 * M_PI * 330 * t) + 0.12 * std::sin(2 * M_PI * 990 * t);
        lp += 0.2 * (rnd() * 0.5 - lp); lp2 += 0.2 * (rnd() * 0.5 - lp2); lp3 += 0.2 * (rnd() * 0.5 - lp3);
        p[2 * i] = (float)(tone * 0.9 + lp * 0.6 + lp2 * 0.5);
        p[2 * i + 1] = (float)(tone * 0.4 + lp * 0.6 + lp3 * 0.5);
    }
    return p;
}
static Pcm bandPanned(int rate, double sec) {  // low part left, high part right, a little of each in the other channel
    rs = 7;  // identical noise on every call
    const size_t N = (size_t)(rate * sec);
    Pcm p(N * 2);
    double lo = 0;
    for (size_t i = 0; i < N; i++) {
        const double t = (double)i / rate, env = 0.6 + 0.4 * std::sin(2 * M_PI * 3 * t);
        const double bass = 0.3 * std::sin(2 * M_PI * 110 * t) + 0.2 * std::sin(2 * M_PI * 220 * t);
        const double hi = (0.2 * std::sin(2 * M_PI * 1500 * t) + 0.15 * std::sin(2 * M_PI * 2300 * t)) * env;
        lo += 0.3 * (rnd() * 0.3 - lo);
        p[2 * i] = (float)(bass * 1.0 + lo + hi * 0.15);
        p[2 * i + 1] = (float)(bass * 0.2 + lo * 0.4 + hi * 1.0);
    }
    return p;
}

// Stereo comparison table: total bytes per 40 ms (60 = 12, 120 = 24, 160 = 32, 360 = 72 kbit/s), three stereo signals.
static void stereoTable() {
    struct Sig { const char* name; Pcm p; } sigs[3] = {{"music panned", music(48000, 2, 3.0)}, {"ambience", ambience(48000, 3.0)}, {"band panned", bandPanned(48000, 3.0)}};
    for (int total : {60, 120, 160, 360}) {
        Config c; c.channels = 2; c.ioRate = 48000;
        if (total == 160) { c.profile = Profile::Std; c.internalRate = 24000; }
        else if (total == 360) { c.profile = Profile::Hi; c.internalRate = 24000; }
        else { c.internalRate = 32000; applyLayeredBase28(c, total); }
        Encoder enc(c);
        for (auto& s : sigs) {
            auto gr = enc.encode(s.p);
            Pcm out;
            dec(c, gr, enc.info().numLayers, s.p.size() / 2, out);
            const Metrics m = measure(s.p, out, 2, 48000);
            const Image im = stereoImage(s.p, out, 48000);
            std::printf("STEREO %3.0f kbit/s %-13s SNR %6.2f  barkSD %5.2f  ILD err %5.2f dB  IC err %5.3f\n", total * 0.2, s.name, m.snr, m.bsd, im.ild, im.ic);
        }
    }
}


// Castanet-like signal: a quiet noise floor and a sharp click with a damped 2.2 kHz / 5.5 kHz ring every 250 ms, optionally on a
// steady tone. Pre-echo: decoded energy in the 12 ms window that ends 1 ms before each attack, in dB re the 12 ms after the
// attack (the original is ~ -50 dB there: only the floor).
static Pcm castanets(int rate, double sec, bool tone) {
    rs = 7;  // identical noise on every call
    const size_t N = (size_t)(rate * sec);
    Pcm p(N, 0.f);
    for (size_t i = 0; i < N; i++) {
        const double t = (double)i / rate, tc = std::fmod(t, 0.25) - 0.1;  // attack at 100 ms into each period
        double v = 0.002 * rnd();
        if (tc >= 0) v += std::exp(-tc * 500.0) * (0.5 * std::sin(2 * M_PI * 2200 * tc) + 0.3 * std::sin(2 * M_PI * 5500 * tc) + 0.2 * rnd());
        if (tone) v += 0.05 * std::sin(2 * M_PI * 300 * t);
        p[i] = (float)v;
    }
    return p;
}
static double preEcho(const Pcm& a, int rate) {  // mean over attacks, dB
    const size_t w = (size_t)(rate * 0.012), gap = (size_t)(rate * 0.001);
    double acc = 0; int cnt = 0;
    for (size_t at = (size_t)(rate * 0.35); at + w < a.size(); at += rate / 4) {
        double pre = 0, post = 0;
        for (size_t i = 0; i < w; i++) { pre += (double)a[at - gap - w + i] * a[at - gap - w + i]; post += (double)a[at + i] * a[at + i]; }
        acc += 10 * std::log10((pre + 1e-12) / (post + 1e-12)); cnt++;
    }
    return cnt ? acc / cnt : 0;
}
static void transientTable() {
    for (bool tone : {false, true}) {
        const Pcm in = castanets(48000, 3.0, tone);
        std::printf("TRANSIENT %-12s original pre-echo %6.1f dB\n", tone ? "click+tone" : "click", preEcho(in, 48000));
        for (int total : {60, 120, 360}) {
            Config c; c.channels = 1; c.ioRate = 48000;
            if (total == 360) { c.profile = Profile::Hi; c.internalRate = 24000; }
            else { c.internalRate = 32000; applyLayeredBase28(c, total); }
            Encoder enc(c);
            auto gr = enc.encode(in);
            Pcm out;
            dec(c, gr, enc.info().numLayers, in.size(), out);
            const Metrics m = measure(in, out, 1, 48000);
            if (!tone && total == 120) CHECK(preEcho(out, 48000) < -22.0, "pre-echo before an attack %.1f dB", preEcho(out, 48000));
            std::printf("TRANSIENT %-12s %3.0f kbit/s pre-echo %6.1f dB  SNR %6.2f  barkSD %5.2f\n", tone ? "click+tone" : "click", total * 0.2, preEcho(out, 48000), m.snr, m.bsd);
        }
    }
}

// Rate sweep: SNR and Bark SNR of stereo and mono music at one total per 40 ms group (RATE lines: total bytes, kbit/s). The Std table
// (160 B = 32 kbit/s, 24 kHz internal) is the reference the lower layered totals are compared with.
static void rateSweep() {
    for (int ch = 2; ch >= 1; ch--) {
        const Pcm in = music(48000, ch, 4.0);
        for (int total : {80, 100, 120, 140, 160, 161}) {
            const int top = total == 80 ? 36 : total == 100 ? 38 : 40;  // as the layer tables
            Config c; c.channels = ch; c.ioRate = 48000;
            if (total == 161) { c.profile = Profile::Std; c.internalRate = 24000; }
            else { c.internalRate = 32000; applyLayeredBase28(c, total, top); }
            Encoder enc(c);
            auto gr = enc.encode(in);
            Pcm out;
            dec(c, gr, enc.info().numLayers, in.size() / ch, out);
            const Metrics m = measure(in, out, ch, 48000);
            std::printf("RATE %s %3d B (top band %2d) %5.1f kbit/s%s  SNR %6.2f  barkSNR %6.2f  barkSD %5.2f\n", ch == 2 ? "stereo" : "mono  ", total == 161 ? 160 : total,
                        top, (total == 161 ? 160 : total) * 0.2, total == 161 ? " (Std table)" : "", m.snr, m.bsnr, m.bsd);
        }
    }
}

// The reference of a table whose core runs below 24 kHz: the input band-limited by the same resampler pair the codec uses.
static Pcm bandLimited(const Pcm& in, int ioRate, int coreRate) {
    if (coreRate >= 24000) return in;
    std::vector<double> x(in.begin(), in.end()), mid, back;
    Resampler down(ioRate, coreRate);
    down.process(x.data(), x.size(), mid);
    down.flush(mid);
    Resampler up(coreRate, ioRate);
    up.process(mid.data(), mid.size(), back);
    up.flush(back);
    Pcm out(in.size(), 0.f);
    for (size_t i = 0; i < out.size() && i < back.size(); i++) out[i] = (float)back[i];
    return out;
}

// Per-table objective quality on music (mono) and speech-like material (TABLE lines). Every table must decode to finite,
// unclipped audio; the low-rate tables (6-11, band-limited core) must also beat an SNR floor against the band-limited input.
static void tableSweep() {
    const Pcm mus = music(48000, 1, 4.0), sp = speech(48000, 4.0);
    // SNR floors of tables 6-11 (index id - 6): measured minus about 1.5 dB. The 2 kbit/s speech table sits near the noise-fill level (-3 dB).
    const double floorMusic[6] = {10.0, 7.0, 4.5, 6.5, 4.5, 0.0}, floorSpeech[6] = {1.5, 0.0, -1.0, 0.5, -1.0, -3.0};
    double musicSnr[kNumTables + 1] = {};
    for (int id = kTable24; id <= kNumTables; id++) {
        Config c; c.channels = 1; c.ioRate = 48000;
        applyLayerTable(c, id);
        const int base = id > kTableLongOffset ? id - kTableLongOffset : id;  // the long variants share their table's reference and floor
        for (int w = 0; w < 2; w++) {
            const Pcm& in = w ? sp : mus;
            Encoder enc(c);
            auto gr = enc.encode(in);
            Pcm out;
            dec(c, gr, enc.info().numLayers, in.size(), out);
            const Pcm ref = base >= kTable6 ? bandLimited(in, 48000, c.internalRate) : in;
            const Metrics m = measure(ref, out, 1, 48000);
            float peak = 0, inPeak = 0; bool fin = out.size() == in.size();
            for (float v : in) inPeak = std::max(inPeak, std::fabs(v));
            for (float v : out) { fin = fin && std::isfinite(v); peak = std::max(peak, std::fabs(v)); }
            std::printf("TABLE %2d %4.1f kbit/s %s  SNR %6.2f  barkSNR %6.2f  barkSD %5.2f  peak %.2f\n", id, layerTableBytes(id) * 0.2, w ? "speech" : "music ", m.snr, m.bsnr, m.bsd, peak);
            CHECK(fin && peak <= 3.0f * inPeak, "table %d %s: finite and no blow-up (peak %.2f, input %.2f)", id, w ? "speech" : "music", peak, inPeak);
            if (!w) musicSnr[id] = m.snr;
            if (!w && id >= kTable6L)  // the long transform pays off on steady music at the narrow rates (6 kbit/s and below)
                CHECK(m.snr >= musicSnr[base] + 0.1, "table %d: long transform SNR %.2f dB not above table %d (%.2f dB)", id, m.snr, base, musicSnr[base]);
            if (base >= kTable6) {
                const double fl = w ? floorSpeech[base - kTable6] : floorMusic[base - kTable6];
                CHECK(m.snr >= fl, "table %d %s: SNR %.2f dB below the %.1f dB floor", id, w ? "speech" : "music", m.snr, fl);
            }
        }
    }
}

int main(int argc, char** argv) {
    if (argc > 1 && !std::strcmp(argv[1], "tables")) { tableSweep(); return fails ? 1 : 0; }  // quick run: the TABLE lines only
    const double sec = 4.0;
    for (Profile pr : {Profile::Std, Profile::Hi}) {
        Config c; c.profile = pr; c.channels = 2; c.internalRate = 24000; c.ioRate = 48000;
        runCase("music stereo 48k", c, music(48000, 2, sec), true);
        c.channels = 1;
        runCase("music mono 48k", c, music(48000, 1, sec), true);
    }
    {
        Config c; c.profile = Profile::Std; c.channels = 1; c.internalRate = 24000; c.ioRate = 48000;
        runCase("speech-like mono 48k", c, speech(48000, 4.0), true);
    }
    for (int total : {120, 96}) {  // layered table with a 28-byte base (2x24 profile), mono and stereo
        for (int ch = 1; ch <= 2; ch++) {
            Config c; c.profile = Profile::Std; c.channels = ch; c.internalRate = 32000; c.ioRate = 48000;
            applyLayeredBase28(c, total);
            CHECK(profileInfo(c).layerBytes[0] == 28 && profileInfo(c).groupBytes == total, "base28 table total %d", profileInfo(c).groupBytes);
            runCase(total == 120 ? "base28/120 B music" : "base28/96 B music", c, music(48000, ch, 3.0), false);
        }
    }
    for (int id = kTable24; id <= kNumTables; id++) {  // the low-budget tables: sizes, exact mono on layer drop (stereo), sane output
        Config c; c.channels = 2; c.ioRate = 48000;
        CHECK(applyLayerTable(c, id), "table id %d", id);
        CHECK(profileInfo(c).groupBytes == layerTableBytes(id) && profileInfo(c).layerBytes[0] >= 8, "table %d bytes %d", id, profileInfo(c).groupBytes);
        const Pcm in = music(48000, 2, 3.0);
        Encoder enc(c);
        auto gr = enc.encode(in);
        for (auto& g : gr) for (int k = 0; k < enc.info().numLayers; k++) CHECK((int)g[k].size() == enc.info().layerBytes[k], "table %d layer %d size", id, k);
        Pcm mono, full;
        dec(c, gr, enc.info().numLayers, in.size() / 2, mono, true);
        dec(c, gr, enc.info().numLayers, in.size() / 2, full);
        double ml, mr; levels(mono, ml, mr);
        bool fin = full.size() == in.size();
        for (float v : full) fin = fin && std::isfinite(v);
        CHECK(fin && std::fabs(20 * std::log10(ml / mr)) < 0.3, "table %d: stereo layer drop must give mono, finite output", id);
    }
    {
        Config bad; CHECK(!applyLayerTable(bad, 0) && !applyLayerTable(bad, kNumTables + 1) && bad.numLayersOverride == 0, "unknown table id leaves the config alone");
    }
    {
        Config c; c.profile = Profile::Std; c.channels = 1; c.internalRate = 32000; c.ioRate = 44100;
        runCase("music mono 44.1k/32k", c, music(44100, 1, 2.0), true);
    }
    for (const char* path : {"voice_listen/00_original.wav", "../voice_listen/00_original.wav", "../../voice_listen/00_original.wav", "../../../voice_listen/00_original.wav"}) {
        Pcm w; int rate = 0;
        if (!loadWav(path, w, rate)) continue;
        Config c; c.profile = Profile::Std; c.channels = 1; c.ioRate = rate;
        runCase("repo wav (speech)", c, w, true);
        break;
    }
    // stereo: image, dropped stereo layer, every prefix
    {
        const int rate = 48000; const size_t N = rate * 3;
        struct Sig { const char* name; Pcm p; } sigs[4];
        for (auto& s : sigs) s.p.assign(N * 2, 0.f);
        sigs[0].name = "L/R different tones"; sigs[1].name = "panned tone (0.8/0.3)"; sigs[2].name = "correlated LF noise"; sigs[3].name = "uncorrelated noise";
        rs = 7;
        double lp = 0;  // noise low-passed below ~2 kHz: the coded bands carry the stereo image (high bands are noise-filled)
        for (size_t i = 0; i < N; i++) {
            const double t = (double)i / rate, tone = std::sin(2 * M_PI * 440 * t) * 0.4, n1raw = rnd() * 0.2, n2 = rnd() * 0.2;
            lp += 0.15 * (n1raw - lp);
            const double n1 = sigs[3].p.empty() ? 0 : (sigs[2].name[0] == 'c' ? lp * 3 : n1raw);
            sigs[0].p[2 * i] = (float)(0.4 * std::sin(2 * M_PI * 440 * t)); sigs[0].p[2 * i + 1] = (float)(0.4 * std::sin(2 * M_PI * 660 * t));
            sigs[1].p[2 * i] = (float)(tone * 0.8); sigs[1].p[2 * i + 1] = (float)(tone * 0.3);
            sigs[2].p[2 * i] = (float)n1; sigs[2].p[2 * i + 1] = (float)(n1 * 0.5);
            sigs[3].p[2 * i] = (float)n1raw; sigs[3].p[2 * i + 1] = (float)n2;
        }
        Config c; c.profile = Profile::Std; c.channels = 2;
        Encoder enc(c);
        for (auto& s : sigs) {
            auto gr = enc.encode(s.p);
            double il, ir; levels(s.p, il, ir);
            Pcm full, mono, pre;
            dec(c, gr, enc.info().numLayers, N, full);
            dec(c, gr, enc.info().numLayers, N, mono, true);
            double fl, fr, ml, mr; levels(full, fl, fr); levels(mono, ml, mr);
            const double ild_in = 20 * std::log10(il / ir), ild_full = 20 * std::log10(fl / fr), ild_mono = 20 * std::log10(ml / mr);
            std::printf("stereo %-22s ILD in %5.2f dB, all layers %5.2f dB, stereo layer dropped %5.2f dB\n", s.name, ild_in, ild_full, ild_mono);
            CHECK(std::fabs(ild_mono) < 0.3, "%s: dropped stereo layer must be mono (ILD %.2f)", s.name, ild_mono);
            const bool noisy = s.name[0] == 'c';
            CHECK(std::fabs(ild_full - ild_in) < (noisy ? 2.5 : 1.5), "%s: ILD not preserved (%.2f vs %.2f)", s.name, ild_full, ild_in);
            for (int L = 0; L <= enc.info().numLayers; L++) {  // every prefix decodes, right length, finite
                dec(c, gr, L, N, pre);
                bool fin = pre.size() == s.p.size();
                for (float v : pre) fin = fin && std::isfinite(v);
                CHECK(fin, "%s: prefix %d bad output", s.name, L);
            }
        }
        // loss: drop whole groups and single layers at random, must not crash
        auto gr = enc.encode(sigs[1].p);
        Decoder d(c, (long long)N); Pcm out;
        for (auto& g : gr) { std::vector<Packet> l = g; for (auto& p : l) if (rnd() > 0.5) p.clear(); d.decodeGroup(l, out); }
        d.finish(out);
        CHECK(out.size() == sigs[1].p.size(), "lossy decode length");
        // stereo layer must matter for the image of the panned tone: full ILD within 1.5 dB while mono differs
    }
    stereoTable();
    rateSweep();
    tableSweep();
    transientTable();
    std::printf(fails ? "kaalm_quality FAILED\n" : "kaalm_quality OK\n");
    return fails ? 1 : 0;
}
