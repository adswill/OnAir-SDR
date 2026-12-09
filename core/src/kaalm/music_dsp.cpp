// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/kaalm/music_codec.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <mutex>
#include <stdexcept>

namespace dect2 {
namespace kaalm {
namespace {
typedef std::complex<double> cd;
const double kPi = 3.14159265358979323846;
}  // namespace

bool configValid(const Config& c) {
    if (!((c.channels == 1 || c.channels == 2) && (c.internalRate == 6000 || c.internalRate == 8000 || c.internalRate == 24000 || c.internalRate == 32000) && c.ioRate >= 8000 && c.ioRate <= 96000)) return false;
    if (c.numLayersOverride) {
        if (c.numLayersOverride < 1 || c.numLayersOverride > kMaxLayers) return false;
        for (int i = 0; i < c.numLayersOverride; i++)
            if (c.layerBytesOverride[i] < 3 || c.layerBytesOverride[i] > 400 || c.layerHiBandOverride[i] < 0 || c.layerHiBandOverride[i] > 48) return false;
    }
    if (c.bandLimit < 0 || c.bandLimit > 48) return false;
    return true;
}

void applyLayeredBase28(Config& c, int totalBytes, int topBand) {
    const int enh = totalBytes - 28, mid = (enh * 25 + 50) / 100;
    c.numLayersOverride = 3;
    c.layerBytesOverride[0] = 28; c.layerBytesOverride[1] = mid; c.layerBytesOverride[2] = enh - mid;
    c.layerHiBandOverride[0] = 12; c.layerHiBandOverride[1] = 24; c.layerHiBandOverride[2] = topBand;
    for (int i = 3; i < kMaxLayers; i++) c.layerBytesOverride[i] = c.layerHiBandOverride[i] = 0;
}

namespace {
struct TableDef { int rate, nl, bytes[3], hi[3]; bool lng; };
const TableDef kTables[kTableLongOffset + 1] = {
    {0, 0, {}, {}, false},
    {32000, 3, {28, 23, 69}, {12, 24, 40}},  {32000, 3, {28, 18, 54}, {12, 24, 38}}, {32000, 3, {28, 13, 39}, {12, 22, 36}},
    {32000, 3, {22, 10, 28}, {10, 18, 32}},  {24000, 3, {16, 8, 16}, {10, 16, 26}},
    // 6 kbit/s and below code a down-sampled core: 8 kHz (to 3.3 kHz) or 6 kHz (to 2.4 kHz), a band limit the decoder
    // replicates / noise-fills above, so the base layer fits its byte budget.
    {8000, 3, {12, 8, 10}, {8, 14, 19}},     {8000, 2, {12, 8, 0}, {8, 18, 0}},      {6000, 1, {15, 0, 0}, {16, 0, 0}},
    {8000, 1, {20, 0, 0}, {19, 0, 0}},       {6000, 1, {15, 0, 0}, {16, 0, 0}},      {6000, 1, {10, 0, 0}, {10, 0, 0}},
};
// the long-transform variants of tables 1-8 (ids 12-19): the same layout with TableDef::lng set
const TableDef& tableDef(int id) {
    static const std::vector<TableDef> all = [] {
        std::vector<TableDef> v(kTables, kTables + kTableLongOffset + 1);
        for (int i = 1; i <= kTable3; i++) { TableDef t = kTables[i]; t.lng = true; v.push_back(t); }
        return v;
    }();
    return all[id];
}
}  // namespace

int layerTableBytes(int tableId) {
    if (tableId < 1 || tableId > kNumTables) return 0;
    int t = 0;
    for (int i = 0; i < tableDef(tableId).nl; i++) t += tableDef(tableId).bytes[i];
    return t;
}

bool applyLayerTable(Config& c, int tableId) {
    if (tableId < 1 || tableId > kNumTables) return false;
    const TableDef& e = tableDef(tableId);
    c.internalRate = e.rate;
    c.numLayersOverride = e.nl;
    c.voiceCore = tableId == kSpeech4;
    c.longBlocks = e.lng;
    for (int i = 0; i < kMaxLayers; i++) { c.layerBytesOverride[i] = i < e.nl ? e.bytes[i] : 0; c.layerHiBandOverride[i] = i < e.nl ? e.hi[i] : 0; }
    return true;
}

const std::vector<int>& bandEdges() {
    static const std::vector<int> e = [] {
        std::vector<int> v{0};
        const int width[6] = {4, 8, 12, 16, 20, 20};  // 8 bands each: to 800 Hz, 2.4k, 4.8k, 8k, 12k, 16k
        for (int g = 0; g < 6; g++)
            for (int i = 0; i < 8; i++) v.push_back(v.back() + width[g]);
        return v;
    }();
    return e;
}

const std::vector<int>& bandEdgesFor(int blockN) {
    // the band layout cut at the block size (a band straddling it is clipped): 40 bands at 480 bins, 48 at 640, 22 at 160, 18 at 120
    static std::mutex mu;
    static std::map<int, std::vector<int>> cache;  // node-based: references stay valid
    std::lock_guard<std::mutex> lock(mu);
    auto it = cache.find(blockN);
    if (it != cache.end()) return it->second;
    std::vector<int> v;
    for (int e : bandEdges()) {
        if (e >= blockN) { v.push_back(blockN); break; }
        v.push_back(e);
    }
    return cache.emplace(blockN, v).first->second;
}

double ProfileInfo::kbitPerSecond(int layers) const {
    int b = 0;
    for (int i = 0; i < layers && i < numLayers; i++) b += layerBytes[i];
    return b * 0.2;
}

ProfileInfo profileInfo(const Config& c) {
    ProfileInfo p;
    p.blockN = c.internalRate / 50;  // 20 ms: 120, 160, 480 or 640
    p.numBands = (int)bandEdgesFor(p.blockN).size() - 1;
    if (c.bandLimit > 0 && c.bandLimit < p.numBands) p.numBands = c.bandLimit;
    p.shortN = p.blockN / 4;
    // 10 + 6 + 8 + 8 = 32 kbit/s (Std); Hi adds 2 x 20 kbit/s = 72 kbit/s
    static const int stdBytes[4] = {50, 30, 40, 40}, hiBytes[6] = {50, 30, 40, 40, 100, 100};
    static const int stdBand[4] = {21, 32, 40, 40}, hiBand[6] = {21, 32, 40, 44, 48, 48};
    p.numLayers = c.profile == Profile::Std ? 4 : 6;
    if (c.numLayersOverride > 0) p.numLayers = c.numLayersOverride;
    for (int i = 0; i < p.numLayers; i++) {
        p.layerBytes[i] = c.numLayersOverride > 0 ? c.layerBytesOverride[i] : c.profile == Profile::Std ? stdBytes[i] : hiBytes[i];
        const int hb = c.numLayersOverride > 0 && c.layerHiBandOverride[i] ? c.layerHiBandOverride[i] : c.profile == Profile::Std ? stdBand[std::min(i, 3)] : hiBand[std::min(i, 5)];
        p.layerHiBand[i] = hb < p.numBands ? hb : p.numBands;
        p.groupBytes += p.layerBytes[i];
    }
    return p;
}

Fft::Fft(int n) : n_(n) {
    if (n < 1) throw std::invalid_argument("fft size");
    int m = n;
    for (int p : {5, 3, 2})
        while (m % p == 0) { factors_.push_back(p); m /= p; }
    if (m != 1) throw std::invalid_argument("fft size must be 2^a 3^b 5^c");
    w_.resize(n);
    for (int j = 0; j < n; j++) w_[j] = std::polar(1.0, -2.0 * kPi * j / n);
}

void Fft::rec(const cd* in, size_t is, cd* out, int n, size_t fi) const {
    if (n == 1) { out[0] = in[0]; return; }
    const int p = factors_[fi], m = n / p, stepN = n_ / n;
    for (int r = 0; r < p; r++) rec(in + r * is, is * p, out + (size_t)r * m, m, fi + 1);
    cd t[5];
    for (int k = 0; k < m; k++) {
        for (int r = 0; r < p; r++) t[r] = out[(size_t)r * m + k] * w_[(size_t)r * k * stepN % n_];
        for (int q = 0; q < p; q++) {
            cd s = t[0];
            for (int r = 1; r < p; r++) s += t[r] * w_[(size_t)r * q * (n_ / p) % n_];
            out[(size_t)q * m + k] = s;
        }
        butterflies += p * (p - 1);
    }
}

void Fft::transform(const cd* in, cd* out) const { rec(in, 1, out, n_, 0); }

Mdct::Mdct(int n) : fft(n / 2), n_(n), tw_(n / 2) {
    for (int m = 0; m < n / 2; m++) tw_[m] = std::polar(1.0, -kPi * (m + 0.125) / n);
}

void Mdct::dct4(const double* v, double* out) const {
    const int h = n_ / 2;
    std::vector<cd> c(h), d(h);
    for (int m = 0; m < h; m++) c[m] = cd(v[2 * m], v[n_ - 1 - 2 * m]) * tw_[m];
    fft.transform(c.data(), d.data());
    const double s = std::sqrt(2.0 / n_);
    for (int m = 0; m < h; m++) {
        const cd y = d[m] * tw_[m];
        out[2 * m] = s * y.real();
        out[n_ - 1 - 2 * m] = -s * y.imag();
    }
}

void Mdct::forward(const double* x, double* spec) const {
    const int n = n_, h = n / 2;
    std::vector<double> v(n);
    for (int i = 0; i < h; i++) {  // quarters a b c d of the 2n input: v = (-c_r - d, a - b_r)
        v[i] = -x[3 * h - 1 - i] - x[3 * h + i];
        v[h + i] = x[i] - x[n - 1 - i];
    }
    dct4(v.data(), spec);
}

void Mdct::inverse(const double* spec, double* y) const {
    const int n = n_, h = n / 2;
    std::vector<double> v(n);
    dct4(spec, v.data());
    for (int i = 0; i < h; i++) {
        y[i] = v[h + i];            // a - b_r
        y[h + i] = -v[n - 1 - i];   // b - a_r
        y[n + i] = -v[h - 1 - i];   // c + d_r
        y[3 * h + i] = -v[i];       // d + c_r
    }
}

LappedTransform::LappedTransform(int n) : n_(n), ns_(n / 4), big_(n), small_(n / 4), wl_(2 * n), ws_(n / 2) {
    for (int i = 0; i < 2 * n; i++) wl_[i] = std::sin(kPi * (i + 0.5) / (2 * n));
    for (int i = 0; i < n / 2; i++) ws_[i] = std::sin(kPi * (i + 0.5) / (n / 2));
}

namespace {
void longWindow(const std::vector<double>& wl, const std::vector<double>& ws, int n, int ns, bool leftShort, bool rightShort, double* w) {
    const int o = (n - ns) / 2;
    for (int i = 0; i < n; i++) {
        const double sl = i < o ? 0.0 : (i < o + ns ? ws[i - o] : 1.0);
        w[i] = leftShort ? sl : wl[i];
        w[2 * n - 1 - i] = rightShort ? sl : wl[2 * n - 1 - i];
    }
}
}  // namespace

void LappedTransform::forward(const double* in, bool isShort, bool leftShort, bool rightShort, double* spec) const {
    if (!isShort) {
        std::vector<double> w(2 * n_), x(2 * n_);
        longWindow(wl_, ws_, n_, ns_, leftShort, rightShort, w.data());
        for (int i = 0; i < 2 * n_; i++) x[i] = in[i] * w[i];
        big_.forward(x.data(), spec);
        return;
    }
    const int o = (n_ - ns_) / 2;
    std::vector<double> x(2 * ns_), s(ns_);
    for (int j = 0; j < 4; j++) {
        for (int i = 0; i < 2 * ns_; i++) x[i] = in[o + j * ns_ + i] * ws_[i];
        small_.forward(x.data(), s.data());
        for (int k = 0; k < ns_; k++) spec[4 * k + j] = s[k];
    }
}

void LappedTransform::inverse(const double* spec, bool isShort, bool leftShort, bool rightShort, double* out) const {
    if (!isShort) {
        std::vector<double> w(2 * n_);
        longWindow(wl_, ws_, n_, ns_, leftShort, rightShort, w.data());
        big_.inverse(spec, out);
        for (int i = 0; i < 2 * n_; i++) out[i] *= w[i];
        return;
    }
    const int o = (n_ - ns_) / 2;
    for (int i = 0; i < 2 * n_; i++) out[i] = 0;
    std::vector<double> s(ns_), y(2 * ns_);
    for (int j = 0; j < 4; j++) {
        for (int k = 0; k < ns_; k++) s[k] = spec[4 * k + j];
        small_.inverse(s.data(), y.data());
        for (int i = 0; i < 2 * ns_; i++) out[o + j * ns_ + i] += y[i] * ws_[i];
    }
}

LongBlock::LongBlock(int n) : n_(n), m_(2 * n), w_(4 * n, 0.0) {
    for (int i = 0; i < n; i++) {
        const double r = std::sin(kPi / 2 * (i + 0.5) / n);
        w_[n / 2 + i] = r;
        w_[4 * n - 1 - n / 2 - i] = r;
    }
    for (int i = 3 * n / 2; i < 5 * n / 2; i++) w_[i] = 1.0;
}

void LongBlock::forward(const double* in, double* spec) const {
    std::vector<double> x(4 * n_);
    for (int i = 0; i < 4 * n_; i++) x[i] = in[i] * w_[i];
    m_.forward(x.data(), spec);
}

void LongBlock::inverse(const double* spec, double* out) const {
    m_.inverse(spec, out);
    for (int i = 0; i < 4 * n_; i++) out[i] *= w_[i];
}

Resampler::Resampler(int inRate, int outRate) : in_(inRate), out_(outRate) {
    fc_ = (outRate < inRate ? double(outRate) / inRate : 1.0) * 0.94;
    half_ = (int)std::ceil(14.0 / fc_);
    const int res = 128;
    table_.resize((size_t)2 * half_ * res + 2);
    for (size_t i = 0; i < table_.size(); i++) {
        const double d = (double)i / res - half_, x = d / half_;
        const double sinc = d == 0 ? 1.0 : std::sin(kPi * fc_ * d) / (kPi * fc_ * d);
        const double win = std::fabs(x) >= 1 ? 0.0 : 0.42 + 0.5 * std::cos(kPi * x) + 0.08 * std::cos(2 * kPi * x);
        table_[i] = fc_ * sinc * win;
    }
}

void Resampler::run(std::vector<double>& out, bool final) {
    const int res = 128;
    for (;;) {
        const long long num = m_ * in_, i0 = num / out_;
        if (final ? num >= total_ * out_ : i0 + half_ >= base_ + (long long)hist_.size()) break;
        const double frac = double(num % out_) / out_;
        double acc = 0;
        for (long long i = i0 - half_ + 1; i <= i0 + half_; i++) {
            const long long hi = i - base_;
            if (hi < 0 || hi >= (long long)hist_.size()) continue;
            const double pos = (i - i0 - frac + half_) * res;
            const size_t ip = (size_t)pos;
            const double f = pos - ip;
            acc += hist_[hi] * (table_[ip] * (1 - f) + table_[ip + 1] * f);
        }
        out.push_back(acc);
        m_++;
    }
    const long long keep = (m_ * in_) / out_ - half_ - 1;
    if (keep > base_ + 4096 && keep - base_ < (long long)hist_.size()) {
        hist_.erase(hist_.begin(), hist_.begin() + (keep - base_));
        base_ = keep;
    }
}

void Resampler::process(const double* in, size_t n, std::vector<double>& out) {
    hist_.insert(hist_.end(), in, in + n);
    total_ += (long long)n;
    run(out, false);
}

void Resampler::flush(std::vector<double>& out) {
    hist_.insert(hist_.end(), (size_t)half_ + 2, 0.0);
    run(out, true);
}

}  // namespace kaalm
}  // namespace dect2
