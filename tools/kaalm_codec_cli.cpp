// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KAAL-M music codec command line: encode a 16-bit PCM WAV (any rate) to layered bytes, decode back to a WAV, print the
// bytes per layer, bit rate, SNR, Bark spectral distance and encode / decode time per second of audio.
//   kaalm_codec_cli in.wav out.wav [--table std|hi|base28] [--total-bytes N] [--layers n] [--mono] [--bytes out.bin]
#include "dect2/kaalm/music_codec.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>

using namespace dect2::kaalm;
typedef std::vector<float> Pcm;

static bool loadWav(const char* path, Pcm& out, int& rate, int& ch) {
    std::ifstream f(path, std::ios::binary);
    if (!f) return false;
    std::vector<unsigned char> d((std::istreambuf_iterator<char>(f)), {});
    auto u16 = [&](size_t o) { return (unsigned)(d[o] | d[o + 1] << 8); };
    auto u32 = [&](size_t o) { return (unsigned)(d[o] | d[o + 1] << 8 | d[o + 2] << 16 | (unsigned)d[o + 3] << 24); };
    if (d.size() < 44 || std::memcmp(d.data(), "RIFF", 4) || std::memcmp(&d[8], "WAVE", 4)) return false;
    size_t o = 12;
    bool fmt = false;
    int bits = 0, tag = 0;
    while (o + 8 <= d.size()) {
        const size_t sz = u32(o + 4);
        if (!std::memcmp(&d[o], "fmt ", 4) && o + 8 + 16 <= d.size()) { tag = (int)u16(o + 8); ch = (int)u16(o + 10); rate = (int)u32(o + 12); bits = (int)u16(o + 22); fmt = true; }
        if (!std::memcmp(&d[o], "data", 4)) {
            if (!fmt || tag != 1 || bits != 16 || ch < 1 || ch > 2) return false;
            const size_t n = std::min(sz, d.size() - o - 8) / 2;
            out.resize(n / ch * ch);
            for (size_t i = 0; i < out.size(); i++) out[i] = (short)u16(o + 8 + 2 * i) / 32768.f;
            return true;
        }
        o += 8 + sz + (sz & 1);
    }
    return false;
}

static bool saveWav(const char* path, const Pcm& p, int rate, int ch) {
    std::ofstream f(path, std::ios::binary);
    if (!f) return false;
    const unsigned dataBytes = (unsigned)(p.size() * 2);
    auto w32 = [&](unsigned v) { f.write((const char*)&v, 4); };
    auto w16 = [&](unsigned short v) { f.write((const char*)&v, 2); };
    f.write("RIFF", 4); w32(36 + dataBytes); f.write("WAVEfmt ", 8); w32(16); w16(1); w16((unsigned short)ch); w32((unsigned)rate);
    w32((unsigned)(rate * ch * 2)); w16((unsigned short)(ch * 2)); w16(16); f.write("data", 4); w32(dataBytes);
    for (float v : p) { const short s = (short)std::lrint(std::max(-1.f, std::min(1.f, v)) * 32767.f); f.write((const char*)&s, 2); }
    return (bool)f;
}

// resample interleaved audio with the repo's windowed-sinc resampler
static Pcm resample(const Pcm& in, int ch, int from, int to) {
    if (from == to) return in;
    const size_t frames = in.size() / ch;
    std::vector<std::vector<double>> o(ch);
    for (int c = 0; c < ch; c++) {
        std::vector<double> x(frames);
        for (size_t i = 0; i < frames; i++) x[i] = in[i * ch + c];
        Resampler r(from, to);
        r.process(x.data(), x.size(), o[c]);
        r.flush(o[c]);
    }
    const size_t want = (size_t)((long long)frames * to / from), n = std::min(want, o[0].size());
    Pcm out(want * ch, 0.f);
    for (int c = 0; c < ch; c++) for (size_t i = 0; i < n; i++) out[i * ch + c] = (float)o[c][i];
    return out;
}

static double snrDb(const Pcm& a, const Pcm& b) {
    double s = 0, e = 0;
    const size_t n = std::min(a.size(), b.size());
    for (size_t i = 0; i < n; i++) { s += (double)a[i] * a[i]; e += ((double)a[i] - b[i]) * ((double)a[i] - b[i]); }
    return 10 * std::log10((s + 1e-20) / (e + 1e-20));
}

// mean |difference of log band power| over Bark bands and half-overlapped 1000-point frames (first channel), as in the quality test
static double barkDistance(const Pcm& a, const Pcm& b, int ch, int rate) {
    const double be[25] = {0, 100, 200, 300, 400, 510, 630, 770, 920, 1080, 1270, 1480, 1720, 2000, 2320, 2700, 3150, 3700, 4400, 5300, 6400, 7700, 9500, 12000, 15500};
    const int FN = 1000;
    const size_t N = std::min(a.size(), b.size()) / ch;
    Fft g(FN);
    std::vector<std::complex<double>> xa(FN), XA(FN), xb(FN), XB(FN);
    double acc = 0; long long cnt = 0;
    for (size_t o = 0; o + FN <= N; o += FN / 2) {
        for (int i = 0; i < FN; i++) { const double w = 0.5 - 0.5 * std::cos(2 * M_PI * i / FN); xa[i] = a[(o + i) * ch] * w; xb[i] = b[(o + i) * ch] * w; }
        g.transform(xa.data(), XA.data()); g.transform(xb.data(), XB.data());
        for (int bi = 0; bi < 24; bi++) {
            if (be[bi + 1] > rate / 2.0 - 100) break;
            double pa = 0, pb = 0;
            for (int k = 1; k < FN / 2; k++) {
                const double hz = (double)k * rate / FN;
                if (hz < be[bi] || hz >= be[bi + 1]) continue;
                pa += std::norm(XA[k]); pb += std::norm(XB[k]);
            }
            if (pa < 1e-6) continue;
            acc += std::fabs(10 * std::log10((pa + 1e-9) / (pb + 1e-9))); cnt++;
        }
    }
    return cnt ? acc / cnt : 0;
}

static double nowMs() { return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

int main(int argc, char** argv) {
    const char *inPath = nullptr, *outPath = nullptr, *binPath = nullptr;
    std::string table = "std";
    int totalBytes = 120, layers = 0;
    bool forceMono = false;
    for (int i = 1; i < argc; i++) {
        const std::string a = argv[i];
        if (a == "--table" && i + 1 < argc) table = argv[++i];
        else if (a == "--total-bytes" && i + 1 < argc) totalBytes = std::atoi(argv[++i]);
        else if (a == "--layers" && i + 1 < argc) layers = std::atoi(argv[++i]);
        else if (a == "--bytes" && i + 1 < argc) binPath = argv[++i];
        else if (a == "--mono") forceMono = true;
        else if (!inPath) inPath = argv[i];
        else if (!outPath) outPath = argv[i];
        else { std::fprintf(stderr, "unknown argument %s\n", argv[i]); return 2; }
    }
    if (!inPath || !outPath || (table != "std" && table != "hi" && table != "base28")) {
        std::fprintf(stderr, "usage: kaalm_codec_cli in.wav out.wav [--table std|hi|base28] [--total-bytes N] [--layers n] [--mono] [--bytes out.bin]\n");
        return 2;
    }
    Pcm wav; int rate = 0, ch = 0;
    if (!loadWav(inPath, wav, rate, ch)) { std::fprintf(stderr, "cannot read %s (need 16-bit PCM WAV, 1 or 2 channels)\n", inPath); return 1; }
    if (forceMono && ch == 2) {
        Pcm m(wav.size() / 2);
        for (size_t i = 0; i < m.size(); i++) m[i] = 0.5f * (wav[2 * i] + wav[2 * i + 1]);
        wav.swap(m); ch = 1;
    }
    Config c; c.channels = ch; c.ioRate = 48000;
    if (table == "std") { c.profile = Profile::Std; c.internalRate = 24000; }
    else if (table == "hi") { c.profile = Profile::Hi; c.internalRate = 24000; }
    else { c.profile = Profile::Std; c.internalRate = 32000; applyLayeredBase28(c, totalBytes); }
    if (!configValid(c)) { std::fprintf(stderr, "invalid configuration (total bytes %d)\n", totalBytes); return 1; }

    const Pcm ref = resample(wav, ch, rate, c.ioRate);
    const double sec = (double)ref.size() / ch / c.ioRate;
    Encoder enc(c);
    const double t0 = nowMs();
    const auto groups = enc.encode(ref);
    const double encMs = nowMs() - t0;
    const ProfileInfo& pi = enc.info();
    const int use = (layers > 0 && layers < pi.numLayers) ? layers : pi.numLayers;

    Decoder dec(c, (long long)(ref.size() / ch));
    Pcm out;
    const double t1 = nowMs();
    for (const auto& g : groups) {
        std::vector<Packet> l(g.size());
        for (int k = 0; k < use; k++) l[k] = g[k];
        dec.decodeGroup(l, out);
    }
    dec.finish(out);
    const double decMs = nowMs() - t1;

    if (binPath) {
        std::ofstream bf(binPath, std::ios::binary);
        for (const auto& g : groups) for (int k = 0; k < use; k++) bf.write((const char*)g[k].data(), (std::streamsize)g[k].size());
    }
    if (!saveWav(outPath, resample(out, ch, c.ioRate, rate), rate, ch)) { std::fprintf(stderr, "cannot write %s\n", outPath); return 1; }

    int bytes = 0;
    std::printf("table %s, %d channel(s), %.2f s at %d Hz (coded at %d Hz)\n", table.c_str(), ch, (double)wav.size() / ch / rate, rate, c.ioRate);
    for (int k = 0; k < pi.numLayers; k++) {
        std::printf("  layer %d: %3d bytes per 40 ms%s\n", k, pi.layerBytes[k], k < use ? "" : "  (not decoded)");
        if (k < use) bytes += pi.layerBytes[k];
    }
    std::printf("decoded %d of %d layers: %d bytes per 40 ms = %.1f kbit/s\n", use, pi.numLayers, bytes, pi.kbitPerSecond(use));
    std::printf("SNR %.2f dB, Bark distance %.2f dB\n", snrDb(ref, out), barkDistance(ref, out, ch, c.ioRate));
    std::printf("encode %.1f ms, decode %.1f ms per second of audio\n", encMs / sec, decMs / sec);
    return 0;
}
