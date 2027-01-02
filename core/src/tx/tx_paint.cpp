// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// RF painting: see tx_paint.h.
#include "dect2/tx/tx_paint.h"
#include "dect2/common/mathconst.h"
#include "dect2/common/u8file.h"
#include "dect2/dsp/fftutil.h"
#include "dect2/ham/ham_sstv.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace dect2 {

namespace {

constexpr double kFade = 0.15;          // of a row: the crossfade into it
constexpr double kMaxSeconds = 3600;    // one picture
constexpr int kMaxFft = 1 << 20;

int pow2Floor(double v) { int n = 1; while ((double)n * 2 <= v && n < kMaxFft) n *= 2; return n; }
int pow2Ceil(double v) { int n = 1; while ((double)n < v && n < kMaxFft) n *= 2; return n; }

// How the picture lies in the signal.
struct Geometry {
    int n = 0;            // the FFT: a carrier every rate / n
    size_t rowSamples = 0, fade = 0;
    int k0 = 0, k1 = 0;   // the first and the last carrier
};

bool geometry(const PaintImage& img, const PaintSettings& s, Geometry& g, std::string& err) {
    if (img.w < 1 || img.h < 1 || img.px.size() < (size_t)img.w * img.h) { err = "there is no picture"; return false; }
    if (!(s.rateHz >= 8000)) { err = "the sample rate is too low"; return false; }
    if (!(s.lowHz >= 0) || !(s.highHz > s.lowHz)) { err = "the picture's right edge must be above its left edge"; return false; }
    if (s.highHz > 0.45 * s.rateHz) { err = "the picture reaches beyond what this sample rate carries"; return false; }
    if (!(s.rowSec >= 0.001) || s.rowSec > 60) { err = "a row lasts from 1 ms to 60 s"; return false; }
    const double want = s.rateHz * s.rowSec;
    if (want < 16) { err = "a row is too short for this sample rate"; return false; }
    const int nMax = pow2Floor(want);
    const int nFine = pow2Ceil(4.0 * img.w * s.rateHz / (s.highHz - s.lowHz));   // four carriers for each point of the picture are plenty
    g.n = std::max(16, std::min(nMax, nFine));
    g.rowSamples = (size_t)std::llround(want);   // any length: the carriers run on through the rows (PaintGen::j_)
    g.fade = std::max<size_t>(1, (size_t)(g.rowSamples * kFade));
    g.k0 = (int)std::ceil(s.lowHz * g.n / s.rateHz - 1e-9);
    g.k1 = (int)std::floor(s.highHz * g.n / s.rateHz + 1e-9);
    if (s.kind == PaintKind::Audio && g.k0 < 1) g.k0 = 1;   // no DC into a microphone input
    if (g.k1 - g.k0 + 1 < 2) { err = "the band is too narrow for a row this short: make the row longer or the picture wider"; return false; }
    if ((double)g.rowSamples * img.h / s.rateHz > kMaxSeconds) { err = "the picture would take more than an hour"; return false; }
    return true;
}

// The amplitude of every carrier for one row of the picture: each carrier the mean of the picture's points it covers.
void rowAmplitudes(const PaintImage& img, const PaintSettings& s, const Geometry& g, int y, std::vector<float>& amp) {
    const int cols = g.k1 - g.k0 + 1;
    amp.assign(cols, 0.f);
    const double step = (double)img.w / cols;
    for (int c = 0; c < cols; c++) {
        const int cc = s.mirror ? cols - 1 - c : c;
        double a = cc * step, b = (cc + 1) * step, sum = 0, wsum = 0;
        for (int x = (int)a; x < img.w && x < b; x++) {
            const double w = std::min<double>(b, x + 1) - std::max<double>(a, x);
            if (w <= 0) continue;
            sum += w * img.at(x, y);
            wsum += w;
        }
        double v = wsum > 0 ? sum / wsum : 0;
        v = std::min(1.0, std::max(0.0, v));
        if (s.blackWhite) v = v > 0.5 ? 1 : 0;
        else if (s.gamma > 0 && s.gamma != 1.0) v = std::pow(v, s.gamma);
        amp[c] = (float)v;
    }
}

class PaintGen : public TxGenerator {
public:
    PaintGen(const PaintImage& img, const PaintSettings& s, const Geometry& g) : img_(img), s_(s), g_(g), fft_(g.n), cur_(g.n), prev_(g.n) {
        const int cols = g_.k1 - g_.k0 + 1;
        phase_.resize(cols);
        uint32_t r = s_.seed * 2654435761u + 12345u;
        for (int c = 0; c < cols; c++) {
            r = r * 1664525u + 1013904223u;
            // a sweep: carrier c comes c / cols of the FFT's time after the first, so the carriers of a row do not add up
            const double a = s_.sweep ? M_PI * std::fmod((double)c * c, 2.0 * cols) / cols : 2 * M_PI * (double)(r >> 8) / 16777216.0;
            phase_[c] = cf32((float)std::cos(a), (float)std::sin(a));
        }
        // the tallest sample of the whole picture, and its mean power: one pass over the rows
        double top = 0, pw = 0;
        for (int i = 0; i < img_.h; i++) {
            symbol(i, cur_);
            for (const cf32& v : cur_) { top = std::max(top, (double)math::mag(v)); pw += std::norm(v); }
        }
        scale_ = top > 0 ? (float)(s_.peak / top) : 0.f;
        meanPower_ = img_.h > 0 ? pw / ((double)g_.n * img_.h) * scale_ * scale_ : 0;
        pause_ = (size_t)std::max(0.0, s_.pauseSec * s_.rateHz);
        startPicture();
    }
    double sampleRate() const override { return s_.rateHz; }
    bool finished() const override { return done_; }
    double meanPower() const { return meanPower_; }
    size_t pictureSamples() const { return g_.rowSamples * img_.h + g_.fade; }

    void generate(cf32* out, size_t n) override {
        size_t i = 0;
        while (i < n) {
            if (done_) { std::fill(out + i, out + n, cf32(0, 0)); return; }
            if (inPause_) {
                const size_t k = std::min(n - i, pause_ - pos_);
                std::fill(out + i, out + i + k, cf32(0, 0));
                i += k; pos_ += k;
                if (pos_ >= pause_) startPicture();
                continue;
            }
            const size_t len = row_ < img_.h ? g_.rowSamples : g_.fade;   // after the last row: the fade to silence
            const size_t k = std::min(n - i, len - pos_);
            size_t j = j_;
            for (size_t m = 0; m < k; m++, j = j + 1 == (size_t)g_.n ? 0 : j + 1) {
                const size_t p = pos_ + m;
                cf32 v = cur_[j];
                if (p < g_.fade) {
                    const float w = 0.5f - 0.5f * std::cos((float)M_PI * ((float)p + 0.5f) / (float)g_.fade);
                    v = w * v + (1 - w) * prev_[j];
                }
                out[i + m] = v * scale_;
            }
            i += k; pos_ += k; j_ = j;
            if (pos_ >= len) nextRow();
        }
    }

private:
    // the samples of one FFT for the row sent as number i
    void symbol(int i, std::vector<cf32>& o) {
        const int y = s_.bottomFirst ? img_.h - 1 - i : i;
        rowAmplitudes(img_, s_, g_, y, amp_);
        std::fill(o.begin(), o.end(), cf32(0, 0));
        for (int c = 0; c < (int)amp_.size(); c++) o[g_.k0 + c] = amp_[c] * phase_[c];
        fft_.inverse(o.data());
        if (s_.kind == PaintKind::Audio) for (auto& v : o) v = cf32(v.real(), 0);
    }
    void startPicture() {
        inPause_ = false;
        row_ = 0; pos_ = 0; j_ = 0;
        std::fill(prev_.begin(), prev_.end(), cf32(0, 0));
        symbol(0, cur_);
    }
    void nextRow() {
        pos_ = 0;
        if (row_ >= img_.h) {   // the fade to silence is over: this picture is sent
            sent_++;
            if (s_.repeats > 0 && sent_ >= s_.repeats) { done_ = true; return; }
            if (pause_ > 0) inPause_ = true;
            else startPicture();
            return;
        }
        row_++;
        std::swap(prev_, cur_);
        if (row_ < img_.h) symbol(row_, cur_);
        else std::fill(cur_.begin(), cur_.end(), cf32(0, 0));
    }

    PaintImage img_;
    PaintSettings s_;
    Geometry g_;
    Fft fft_;
    std::vector<cf32> cur_, prev_, phase_;
    std::vector<float> amp_;
    float scale_ = 0;
    double meanPower_ = 0;
    size_t pause_ = 0, pos_ = 0, j_ = 0;   // j_: where in the FFT's samples the signal is; it runs on from row to row, so a carrier keeps its phase
    int row_ = 0, sent_ = 0;
    bool inPause_ = false, done_ = false;
};

void fillInfo(const PaintImage& img, const PaintSettings& s, const Geometry& g, PaintInfo& info) {
    info = PaintInfo();
    info.rows = img.h;
    info.carriers = g.k1 - g.k0 + 1;
    info.spacingHz = s.rateHz / g.n;
    info.rowSec = g.rowSamples / s.rateHz;
    info.columns = std::max(1, std::min({img.w, info.carriers, (int)((s.highHz - s.lowHz) * info.rowSec)}));
    info.seconds = (double)(g.rowSamples * img.h + g.fade) / s.rateHz;
}

bool writeWavMono16(const std::string& path, const std::vector<int16_t>& pcm, int rate, std::string& err) {
    FILE* f = u8fopen(path, "wb");
    if (!f) { err = "the file cannot be written: " + path; return false; }
    const uint32_t bytes = (uint32_t)(pcm.size() * 2);
    uint8_t h[44];
    auto u32 = [&](int at, uint32_t v) { for (int i = 0; i < 4; i++) h[at + i] = (uint8_t)(v >> (8 * i)); };
    auto u16 = [&](int at, uint32_t v) { h[at] = (uint8_t)v; h[at + 1] = (uint8_t)(v >> 8); };
    auto tag = [&](int at, const char* s) { for (int i = 0; s[i]; i++) h[at + i] = (uint8_t)s[i]; };
    tag(0, "RIFF"); u32(4, 36 + bytes); tag(8, "WAVEfmt "); u32(16, 16); u16(20, 1); u16(22, 1);
    u32(24, (uint32_t)rate); u32(28, (uint32_t)rate * 2); u16(32, 2); u16(34, 16); tag(36, "data"); u32(40, bytes);
    bool ok = fwrite(h, 1, 44, f) == 44;
    std::vector<uint8_t> le(pcm.size() * 2);
    for (size_t i = 0; i < pcm.size(); i++) { le[2 * i] = (uint8_t)(pcm[i] & 0xFF); le[2 * i + 1] = (uint8_t)((uint16_t)pcm[i] >> 8); }
    ok = ok && fwrite(le.data(), 1, le.size(), f) == le.size();
    ok = fclose(f) == 0 && ok;
    if (!ok) err = "the file could not be written to its end: " + path;
    return ok;
}

} // namespace

const std::vector<PaintProfile>& paintProfiles() {
    // The rates are what OnAir's drivers of these radios give for transmitting (hamlib_rig.cpp, hackrf_usb.cpp, source_plutosdr.cpp,
    // source_spectran.cpp for the V6 ECO, signalhound_api_min.h). An Iq picture starts 20 kHz above the tuned frequency unless moved.
    static const std::vector<PaintProfile> k = {
        {"ssb", "SSB transceiver (audio)", PaintKind::Audio, 48000, 48000, 500, 2700, 100, 6000, IqFileFormat::WavIq16},
        {"hackrf", "HackRF", PaintKind::Iq, 2e6, 20e6, 20e3, 500e3, 2e3, 8e6, IqFileFormat::SigmfCs8},
        {"pluto", "ADALM-Pluto", PaintKind::Iq, 2.1e6, 61.44e6, 20e3, 500e3, 2e3, 24.5e6, IqFileFormat::SigmfCi16},
        {"spectran", "Aaronia SPECTRAN V6 ECO", PaintKind::Iq, 48e3, 61.44e6, 20e3, 500e3, 2e3, 24.5e6, IqFileFormat::SigmfCi16},
        {"vsg", "Signal Hound VSG60", PaintKind::Iq, 48e3, 54e6, 20e3, 500e3, 2e3, 21.6e6, IqFileFormat::SigmfCi16},
        {"audio", "Other, audio", PaintKind::Audio, 8000, 192000, 500, 2700, 20, 86400, IqFileFormat::WavIq16},
        {"iq", "Other, IQ samples", PaintKind::Iq, 48e3, 250e6, 20e3, 500e3, 0, 100e6, IqFileFormat::SigmfCf32},
    };
    return k;
}

const PaintProfile* paintProfile(const std::string& id) {
    for (const auto& p : paintProfiles()) if (id == p.id) return &p;
    return nullptr;
}

double paintRateFor(const PaintProfile& p, double highHz) {
    static const double kR[] = {8000, 12000, 24000, 48000, 96000, 192000, 250e3, 500e3, 1e6, 2e6, 2.4e6, 4e6, 8e6, 10e6, 20e6, 40e6, 61.44e6, 100e6, 250e6};
    const double need = highHz / 0.4;
    for (double r : kR) if (r >= p.minRateHz && r <= p.maxRateHz && r >= need) return r;
    return p.maxRateHz;
}

bool paintPlan(const PaintImage& img, const PaintSettings& s, PaintInfo& info, std::string& err) {
    Geometry g;
    if (!geometry(img, s, g, err)) return false;
    fillInfo(img, s, g, info);
    PaintGen gen(img, s, g);
    const double pw = gen.meanPower();
    info.meanDb = pw > 0 ? 10 * std::log10(pw) : -200;
    info.peakToMeanDb = pw > 0 ? 10 * std::log10(s.peak * s.peak / pw) : 0;
    return true;
}

std::unique_ptr<TxGenerator> makePaintGenerator(const PaintImage& img, const PaintSettings& s, std::string& err) {
    Geometry g;
    if (!geometry(img, s, g, err)) return nullptr;
    return std::make_unique<PaintGen>(img, s, g);
}

bool paintExport(const PaintImage& img, const PaintSettings& s0, const std::string& path, IqFileFormat format, double centerHz, PaintInfo& info, std::string& err) {
    PaintSettings s = s0;
    s.repeats = 1;
    s.pauseSec = 0;
    Geometry g;
    if (!geometry(img, s, g, err)) return false;
    fillInfo(img, s, g, info);
    PaintGen gen(img, s, g);
    const double pw = gen.meanPower();
    info.meanDb = pw > 0 ? 10 * std::log10(pw) : -200;
    info.peakToMeanDb = pw > 0 ? 10 * std::log10(s.peak * s.peak / pw) : 0;
    const size_t total = gen.pictureSamples();
    std::vector<cf32> buf(65536);
    if (s.kind == PaintKind::Audio) {
        std::vector<int16_t> pcm;
        pcm.reserve(total);
        for (size_t done = 0; done < total;) {
            const size_t k = std::min(buf.size(), total - done);
            gen.generate(buf.data(), k);
            for (size_t i = 0; i < k; i++) pcm.push_back((int16_t)std::lround(std::min(1.f, std::max(-1.f, buf[i].real())) * 32767.f));
            done += k;
        }
        return writeWavMono16(path, pcm, (int)std::lround(s.rateHz), err);
    }
    IqFileTxConfig c;
    c.path = path;
    c.format = format;
    c.centerHz = centerHz;
    c.description = "paint";
    IqFileTxSink sink(c);
    TxTune t;
    t.centerHz = centerHz;
    t.sampleRate = s.rateHz;
    if (!sink.open(t, err)) return false;
    bool ok = true;
    for (size_t done = 0; ok && done < total;) {
        const size_t k = std::min(buf.size(), total - done);
        gen.generate(buf.data(), k);
        ok = sink.write(buf.data(), k, err);
        done += k;
    }
    sink.close();
    return ok;
}

bool paintLoadImage(const std::string& path, PaintImage& out, std::string& err) {
    ham::SstvPicture p;
    if (!ham::sstvLoadPicture(path, p, err)) return false;
    out.w = p.w; out.h = p.h;
    out.px.resize((size_t)p.w * p.h);
    for (size_t i = 0; i < out.px.size(); i++)
        out.px[i] = (0.299f * p.rgb[3 * i] + 0.587f * p.rgb[3 * i + 1] + 0.114f * p.rgb[3 * i + 2]) / 255.f;
    return true;
}

PaintImage paintResize(const PaintImage& in, int w, int h) {
    PaintImage o;
    if (in.w < 1 || in.h < 1 || w < 1 || h < 1) return o;
    o.w = w; o.h = h;
    o.px.assign((size_t)w * h, 0.f);
    const double sx = (double)in.w / w, sy = (double)in.h / h;
    for (int y = 0; y < h; y++) {
        const double ya = y * sy, yb = (y + 1) * sy;
        for (int x = 0; x < w; x++) {
            const double xa = x * sx, xb = (x + 1) * sx;
            double sum = 0, wsum = 0;
            for (int v = (int)ya; v < in.h && v < yb; v++) {
                const double wy = std::min<double>(yb, v + 1) - std::max<double>(ya, v);
                if (wy <= 0) continue;
                for (int u = (int)xa; u < in.w && u < xb; u++) {
                    const double wx = std::min<double>(xb, u + 1) - std::max<double>(xa, u);
                    if (wx <= 0) continue;
                    sum += wx * wy * in.at(u, v);
                    wsum += wx * wy;
                }
            }
            o.px[(size_t)y * w + x] = wsum > 0 ? (float)(sum / wsum) : 0.f;
        }
    }
    return o;
}

PaintSettings paintSettingsOf(const TxRequest& r, double rateHz) {
    PaintSettings s;
    s.kind = PaintKind::Iq;   // the picture's band above the tuned frequency; through a sound card or an SSB transmitter its real part is the audio
    s.rateHz = rateHz;
    s.lowHz = r.o("paint.lowKhz", 0.5) * 1e3;
    s.highHz = r.o("paint.highKhz", 2.7) * 1e3;
    s.rowSec = r.o("paint.rowMs", 100) * 1e-3;
    s.bottomFirst = r.o("paint.order", 0) < 0.5;
    s.mirror = r.o("paint.mirror", 0) > 0.5;
    s.blackWhite = r.o("paint.tone", 0) > 0.5;
    s.gamma = r.o("paint.gamma", 1);
    s.sweep = r.o("paint.phases", 0) > 0.5;
    s.repeats = (int)std::lround(std::max(0.0, r.o("paint.repeats", 1)));
    s.pauseSec = std::max(0.0, r.o("paint.pauseSec", 1));
    s.peak = 0.8 * std::pow(10.0, std::min(0.0, std::max(-60.0, r.o("paint.levelDb", 0))) / 20.0);
    return s;
}

double txPaintNeedRateHz(const TxRequest& r) { return std::max(48e3, r.o("paint.highKhz", 2.7) * 1e3 / 0.4); }

PaintImage paintTestCard(int w, int h) {
    PaintImage p;
    p.w = std::max(8, w); p.h = std::max(8, h);
    p.px.assign((size_t)p.w * p.h, 0.f);
    for (int y = 0; y < p.h; y++)
        for (int x = 0; x < p.w; x++) {
            float v = 0;
            const int d1 = std::abs(x * p.h - y * p.w), d2 = std::abs((p.w - 1 - x) * p.h - y * p.w);
            if (x < 2 || y < 2 || x >= p.w - 2 || y >= p.h - 2) v = 1;                 // the frame
            else if (d1 < p.w + p.h || d2 < p.w + p.h) v = 1;                           // the cross
            else if (y >= p.h * 3 / 4 && y < p.h - 4) v = (float)(x * 8 / p.w) / 7.f;   // the grey scale, dark at the left
            else if (y >= 4 && y < p.h / 6 && x >= p.w / 8 && x < p.w / 3) v = 1;       // a block top left: which way round it is
            p.px[(size_t)y * p.w + x] = v;
        }
    return p;
}

TxFileChoice txFileFor(const std::string& modeId, const std::string& shared, const std::string& painted, bool writeFailed) {
    if (modeId != "paint") return {shared, ""};
    return {painted, writeFailed ? "The picture could not be written to the data folder, so nothing was transmitted: is the disk full or the folder read-only?" : ""};
}

std::unique_ptr<TxGenerator> makePaintTxGenerator(const TxRequest& r, double rateHz, std::string& err) {
    PaintImage img;
    if (r.file.empty()) img = paintTestCard();
    else if (!paintLoadImage(r.file, img, err)) return nullptr;
    return makePaintGenerator(img, paintSettingsOf(r, rateHz), err);
}

PaintImage paintWaterfall(const cf32* x, size_t n, const PaintSettings& s, int cols, double rangeDb) {
    PaintImage o;
    PaintImage one;
    one.w = std::max(1, cols); one.h = 1; one.px.assign(one.w, 0.f);
    Geometry g;
    std::string err;
    if (!x || cols < 1 || !geometry(one, s, g, err)) return o;
    const size_t rowSamples = g.rowSamples;
    const int nfft = pow2Floor((double)rowSamples);   // the longest FFT inside a row
    const int rows = (int)(n / rowSamples);
    if (rows < 1) return o;
    const int k0 = (int)std::ceil(s.lowHz * nfft / s.rateHz), k1 = (int)std::floor(s.highHz * nfft / s.rateHz);
    if (k1 <= k0) return o;
    o.w = cols; o.h = rows;
    o.px.assign((size_t)cols * rows, 0.f);
    Fft fft(nfft);
    std::vector<cf32> b(nfft);
    float top = 0;
    for (int r = 0; r < rows; r++) {
        const size_t at = r * rowSamples + (rowSamples - nfft) / 2;
        for (int i = 0; i < nfft; i++) {
            const float w = 0.5f - 0.5f * std::cos(2 * (float)M_PI * (i + 0.5f) / nfft);
            b[i] = x[at + i] * w;
        }
        fft.forward(b.data());
        for (int c = 0; c < cols; c++) {
            const int a = k0 + (int)((long long)c * (k1 - k0 + 1) / cols), e = std::max(a + 1, k0 + (int)((long long)(c + 1) * (k1 - k0 + 1) / cols));
            double p = 0;
            for (int k = a; k < e && k <= k1; k++) p += std::norm(b[k]);
            const float m = (float)std::sqrt(p / (e - a));
            o.px[(size_t)r * cols + c] = m;
            top = std::max(top, m);
        }
    }
    for (auto& v : o.px) {
        const double db = top > 0 && v > 0 ? 20 * std::log10(v / top) : -200;
        v = (float)std::min(1.0, std::max(0.0, (db + rangeDb) / rangeDb));
    }
    return o;
}

PaintImage paintPreview(const PaintImage& img, const PaintSettings& s0, int cols, std::string& err) {
    Geometry g;
    if (!geometry(img, s0, g, err)) return PaintImage();   // refuse what the real signal refuses
    PaintSettings s = s0;
    s.repeats = 1;
    s.pauseSec = 0;
    // what counts is band x row time, the columns a receiver can tell apart: the same number (no more than four for each point shown)
    // with 50 ms rows and the band just above zero is the same picture
    const double product = std::min((s0.highHz - s0.lowHz) * s0.rowSec, 4.0 * std::max(img.w, cols));
    const double band = product / 0.05;
    s.rowSec = 0.05;
    s.lowHz = 0.1 * band;
    s.highHz = s.lowHz + band;
    s.rateHz = std::max(8000.0, s.highHz / 0.4);
    std::string unused;
    if (!geometry(img, s, g, unused)) {   // a picture of a few columns only: made as it is
        s = s0;
        s.repeats = 1;
        s.pauseSec = 0;
        if (!geometry(img, s, g, err)) return PaintImage();
    }
    PaintGen gen(img, s, g);
    std::vector<cf32> x(gen.pictureSamples());
    gen.generate(x.data(), x.size());
    return paintWaterfall(x.data(), x.size(), s, cols);
}

} // namespace dect2
