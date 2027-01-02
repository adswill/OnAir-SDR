// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2027 Kristijonas Adomaitis and OnAir contributors

#include "dect2/wbhf/wbhf_sync.h"
#include "dect2/common/mathconst.h"
#include "dect2/dsp/rrc.h"
#include <algorithm>
#include <cmath>
#include <complex>

namespace dect2::wbhf {
namespace {

using Cplx = std::complex<double>;
constexpr double kMaxErrorHz = 75;
constexpr double kShare = 0.45;    // mean over the symbols: energy of the right di-bit over that of all four; 0.25 when nothing fits
constexpr float kFirst = 22.f;      // score of the fixed symbols alone that is worth the rest
constexpr float kMinSnrDb = -12;   // the weakest waveform needs -6 dB; pieces of another, strong signal stay below this
constexpr double kSteady = 0.4;    // energy of the coherent sum over the most it could be; 1 / 18 when one strong symbol of a shifted preamble fits

double spanHz(int kHz) { return 800.0 * kHz * (1 + kRollOff) + 2 * kMaxErrorHz; }

int expected(int s) { return s < 9 ? kFixedDibits[(size_t)s] : countDibits(0)[(size_t)s - 9]; }

// The strongest steady tone in values one channel symbol apart
struct Tone { double hz; Cplx sum; };
Cplx toneSum(const Cplx* v, int n, double hz) {
    const Cplx w = std::polar(1.0, -2 * math::kPi * hz * kSymbolMs / 1000);
    Cplx sum = 0, turn = 1;
    for (int i = 0; i < n; i++, turn *= w) sum += v[i] * turn;
    return sum;
}
// Place of the top of a parabola through three values, -0.5 .. 0.5 from the middle one
double top(double a, double b, double c) {
    const double d = a - 2 * b + c;
    return d < 0 ? std::clamp(0.5 * (a - c) / d, -0.5, 0.5) : 0.0;
}
Tone findTone(const Cplx* v, int n, double range, double step) {
    const int m = (int)std::lround(range / step);
    int best = -m;
    double most = -1;
    for (int i = -m; i <= m; i++) {
        const double e = std::norm(toneSum(v, n, i * step));
        if (e > most) { most = e; best = i; }
    }
    const double hz = (best + top(std::abs(toneSum(v, n, (best - 1) * step)), std::sqrt(most), std::abs(toneSum(v, n, (best + 1) * step)))) * step;
    return {hz, toneSum(v, n, hz)};
}

}   // namespace

// ---- Front ----

bool Front::configure(const Config& c) {
    bands_.clear();
    c_ = c;
    const double side = c.place == Place::Lower ? -1 : 1, offset = side * c.offsetHz;   // the lower sideband is turned over first
    const bool dial = c.place != Place::Centred;
    for (const auto& b : bandwidths()) {
        const double at = offset + (dial ? b.subCarrierHz : 0);
        if ((c.kHz && b.kHz != c.kHz) || std::fabs(at) + spanHz(b.kHz) / 2 > c.rate / 2) continue;
        bands_.push_back({&b, at});
    }
    if (bands_.empty()) return false;
    mid_ = bands_.back().centreHz;   // the widest one covers the others
    span_ = spanHz(bands_.back().bw->kHz);
    for (auto& b : bands_) b.centreHz -= mid_;
    for (out_ = 9600; out_ < 1.3 * span_;) out_ *= 2;
    chunk_ = std::max<size_t>(64, (size_t)(c.rate / 100));
    reset();
    return true;
}

void Front::reset() {
    wait_.clear();
    const double ratio = c_.rate / out_;
    const int d = ratio == std::floor(ratio) ? (int)ratio : (int)(c_.rate / (1.5 * span_));
    dec_ = {};
    mix_ = {};
    if (!dec_.configure(c_.rate, mid_, span_ / 2, d, 0.25 * span_, 1 << 20)) mix_.set(-2 * math::kPi * mid_ / c_.rate);
    res_.configure(dec_.on() ? dec_.outRate() : c_.rate, out_);
}

void Front::process(const cf32* x, size_t n, std::vector<cf32>& out) {
    while (n) {
        const size_t m = std::min(n, chunk_ - wait_.size());
        wait_.insert(wait_.end(), x, x + m);
        x += m; n -= m;
        if (wait_.size() == chunk_) { step(out); wait_.clear(); }
    }
}

void Front::step(std::vector<cf32>& out) {
    if (c_.place == Place::Lower) for (auto& v : wait_) v = std::conj(v);
    if (dec_.on()) {
        const auto& y = dec_.process(wait_.data(), wait_.size());
        res_.process(y.data(), y.size(), out);
        return;
    }
    for (auto& v : wait_) if (!std::isfinite(v.real()) || !std::isfinite(v.imag())) v = {};
    mix_.mix(wait_.data(), wait_.size(), wait_.data());
    res_.process(wait_.data(), wait_.size(), out);
}

// ---- Watch ----

void Watch::configure(double rate, std::vector<SearchBand> bands) {
    rate_ = rate;
    symbol_ = rate * kSymbolMs / 1000;
    const std::array<uint8_t, 256>* pn[3] = {&fixedPn(), &countPn(), &widPn()};
    for (size_t p = 0; p < 3; p++) for (size_t i = 0; i < 256; i++) pn_[p][i] = cf32(std::polar(1.0, -math::kPi / 4 * (*pn[p])[i]));
    bands_.clear();
    for (const auto& s : bands) {
        Band b{s.bw, s.centreHz, rate / s.bw->symbolRate, 0, 0, {}, {}};
        b.half = (int)std::ceil(kSides * b.chip);
        b.stride = (2 * b.half + 7) & ~7;
        b.bank.assign((size_t)((kPhases + 1) * b.stride), 0.f);
        for (int p = 0; p <= kPhases; p++)
            for (int t = 0; t < 2 * b.half; t++) {
                const double at = (t - (b.half - 1) - (double)p / kPhases) / b.chip;
                if (std::fabs(at) <= kSides) b.bank[(size_t)(p * b.stride + t)] = (float)(dsp::rrc(at, kRollOff) / std::sqrt(b.chip));
            }
        for (int v = 0; v < 128; v++) if (interleaver(s.bw->kHz, v >> 3, (Intl)(v >> 1 & 3))) b.wids.push_back((uint8_t)v);
        bands_.push_back(std::move(b));
    }
    search_.configure(rate, std::move(bands));
    reset();
}

void Watch::reset() {
    search_.reset();
    hist_.clear(); pending_.clear(); last_.clear();
    base_ = next_ = 0;
}

void Watch::feed(const cf32* x, size_t n, std::vector<Found>& out) {
    hist_.insert(hist_.end(), x, x + n);
    const int len = search_.blockLen();
    for (; taken() >= next_ + len; next_ += search_.hop()) {
        hits_.clear();
        search_.block(hist_.data() + (next_ - base_), next_, hits_);
        if (hits_.size() > kMostHits) {   // no signal of this kind gives so many
            std::stable_sort(hits_.begin(), hits_.end(), [](const auto& a, const auto& b) { return a.score > b.score; });
            hits_.resize(kMostHits);
        }
        for (const auto& h : hits_) {
            const bool longer = bands_[(size_t)h.band].bw->preambleChips > 256;   // check() looks 256 chips further
            pending_.push_back({h, h.at + ((h.single ? 10.5 : 18.5) + longer) * symbol_});
        }
        const double now = (double)(next_ + len);
        size_t left = 0;
        for (const auto& p : pending_) {
            if (p.need > now) { pending_[left++] = p; continue; }
            Found f;
            if (check(p.hit, f)) report(p.hit.band, f, out);
        }
        pending_.resize(left);
    }
    const int64_t old = next_ - base_ - (int64_t)(24 * symbol_);   // a hit waits for 20 symbols at most
    if (old > (int64_t)(24 * symbol_)) { hist_.erase(hist_.begin(), hist_.begin() + (std::ptrdiff_t)old); base_ += old; }
}

void Watch::chips(const Band& b, double from, double hz, int n) {
    const double step = b.chip / 2;
    const int64_t first = (int64_t)std::floor(from) - b.half;
    const size_t len = (size_t)((n - 1) * step) + (size_t)(b.half + b.stride + 4);
    cut_.assign(len, cf32());
    const int64_t a = std::max(first, base_), z = std::min(first + (int64_t)len, taken());   // silence outside
    if (z > a) std::copy(hist_.begin() + (a - base_), hist_.begin() + (z - base_), cut_.begin() + (a - first));
    dsp::BlockMixer m;
    m.set(-2 * math::kPi * (b.centreHz + hz) / rate_);
    m.mix(cut_.data(), len, cut_.data());
    re_.resize(len); im_.resize(len);
    for (size_t i = 0; i < len; i++) { re_[i] = cut_[i].real(); im_[i] = cut_[i].imag(); }
    y_.resize((size_t)n + (size_t)((b.half + b.stride + 4) / step) + 2);   // the loop runs on to the end of the input
    double pos = from - (double)first;
    resampleLoop(re_.data(), im_.data(), b.bank.data(), b.stride, kPhases, b.half - 1, (long)len, pos, step, y_.data());
    y_.resize((size_t)n);
}

// The four di-bits of channel symbol s of a super-frame; y: its chips, in every second place
Watch::Dibits Watch::symbol(const Band& b, int s, const cf32* y) const {
    const cf32* pn = pn_[s < 9 ? 0 : s < 13 ? 1 : 2].data();
    float re[4] = {}, im[4] = {};
    for (int c = 0; c < b.bw->preambleChips; c += 4) {
        const cf32 *p = pn + (c & 255), *v = y + 2 * c;
        for (int j = 0; j < 4; j++) {
            re[j] += v[2 * j].real() * p[j].real() - v[2 * j].imag() * p[j].imag();
            im[j] += v[2 * j].real() * p[j].imag() + v[2 * j].imag() * p[j].real();
        }
    }
    Dibits d;
    for (size_t w = 0; w < 4; w++) {
        d[w] = 0;
        for (size_t j = 0; j < 4; j++) { const Cplx a(re[j], im[j]); d[w] += kPreambleWalsh[w][j] ? -a : a; }
    }
    return d;
}

// Above 24 kHz the scrambling starts again inside a channel symbol, so a weaker copy of the preamble shows 256 chips off, also with one turn a symbol more
// or less: the strongest of these places is the right one. For a single symbol there is no second look: the right place has a hit of its own.
bool Watch::check(const Search::Hit& h, Found& f) {
    if (!look(h, f)) return false;
    const Band& b = bands_[(size_t)h.band];
    if (b.bw->preambleChips <= 256) return true;
    const double away = 256 * b.chip, turnHz = 1000 / kSymbolMs;
    if (h.single) {
        const auto energy = [&](double from, double hz) {
            chips(b, from, hz, 2 * b.bw->preambleChips);
            return std::norm(symbol(b, 8, y_.data())[kFixedDibitSingle]);
        };
        const double from = f.dataStart - 10 * symbol_, mine = energy(from, f.hz);
        for (int i = -1; i <= 1; i += 2) for (int k = -1; k <= 1; k++) if (energy(from + i * away, f.hz + k * turnHz) > mine) return false;
        return true;
    }
    for (int i = -1; i <= 1; i++) for (int k = -1; k <= 1; k++) {
        if (!i && !k) continue;
        Search::Hit g = h;
        g.at += i * away; g.hz += k * turnHz;
        Found o;
        if (look(g, o) && o.score > f.score) f = o;
    }
    return true;
}

bool Watch::look(const Search::Hit& h, Found& f) {
    const Band& b = bands_[(size_t)h.band];
    const int chipsOf = b.bw->preambleChips, s0 = h.single ? 8 : 0, known = h.single ? 5 : 9;   // a single symbol counts with the count 0 behind it

    // 1. Place and frequency by the known symbols, added coherently
    const int side = (int)std::ceil(3 * search_.stepSamples(h.band) / b.chip) + 2;   // half chips
    const int n1 = 2 * known * chipsOf + 2 * side;
    chips(b, h.at - side * b.chip / 2, h.hz, n1);
    double power = 0;
    for (const auto& v : y_) power += std::norm(v);
    power /= n1;
    if (!(power > 0) || !std::isfinite(power)) return false;
    std::array<Cplx, 9> v;
    const auto at = [&](int lag) { for (int s = 0; s < known; s++) v[(size_t)s] = symbol(b, s0 + s, &y_[(size_t)(side + lag + 2 * s * chipsOf)])[(size_t)expected(s0 + s)]; };
    double most = 0;
    int lag = 0;
    Tone tone{};
    const double range = search_.stepHz(h.band) / 2 + 9;
    for (int l = -side; l <= side; l++) {
        at(l);
        const Tone t = findTone(v.data(), known, range, 3);
        if (std::norm(t.sum) > most) { most = std::norm(t.sum); lag = l; tone = t; }
    }
    if (most < kFirst * power * known * chipsOf) return false;
    double near[2] = {};
    for (int i = 0; i < 2; i++) if (const int l = lag + 2 * i - 1; std::abs(l) <= side) { at(l); near[i] = std::abs(toneSum(v.data(), known, tone.hz)); }
    const double start = h.at + (lag + top(near[0], std::sqrt(most), near[1])) * b.chip / 2, hz = h.hz + tone.hz;

    // 2. The whole super-frame there, and half a chip to each side
    const int syms = kSymbols - s0;
    chips(b, start - b.chip / 2, hz, 2 * syms * chipsOf + 2);
    std::array<std::array<Dibits, kSymbols>, 3> d;
    power = 0;
    for (size_t l = 0; l < 3; l++) for (int s = 0; s < syms; s++) d[l][(size_t)s] = symbol(b, s0 + s, &y_[l + (size_t)(2 * s * chipsOf)]);
    for (int i = 0; i < syms * chipsOf; i++) power += std::norm(y_[(size_t)(2 * i + 1)]);
    power /= syms * chipsOf;
    std::array<int, kSymbols> word{};
    std::array<Cplx, kSymbols> got;
    const auto take = [&](int s, int dibit) { word[(size_t)s] = dibit; got[(size_t)s] = d[1][(size_t)s][(size_t)dibit]; };
    for (int s = 0; s < known; s++) take(s, expected(s0 + s));
    int count = 0;
    const int c0 = 9 - s0, w0 = 13 - s0;   // places of the count and of the waveform
    if (h.single) {
        double best = -1;
        for (int c = 0; c < 32; c++) {
            const auto w = countDibits(c);
            double e = 0;
            for (int s = 0; s < 4; s++) e += std::norm(d[1][(size_t)(c0 + s)][w[(size_t)s]]);
            if (e > best) { best = e; count = c; }
        }
        if (count) return false;
    }
    // How well a word from symbol `from` on fits, with the phase and frequency of the symbols before it
    Cplx turn0, turnStep;
    const auto before = [&](int from) {
        const Tone t = findTone(got.data(), from, 6, 0.5);
        turnStep = std::polar(1.0, -2 * math::kPi * t.hz * kSymbolMs / 1000);
        turn0 = std::conj(t.sum) * std::pow(turnStep, from);
    };
    const auto fit = [&](int from, const auto& w) {
        Cplx turn = turn0;
        double e = 0;
        for (size_t s = 0; s < w.size(); s++, turn *= turnStep) e += (d[1][(size_t)from + s][w[s]] * turn).real();
        return e;
    };
    if (!h.single) {
        before(c0);
        double best = -1e300;
        for (int c = 0; c < 32; c++) if (const double e = fit(c0, countDibits(c)); e > best) { best = e; count = c; }
        const auto w = countDibits(count);
        for (int s = 0; s < 4; s++) take(c0 + s, w[(size_t)s]);
    }
    before(w0);
    double best = -1e300;
    int id = 0;
    const auto dibits = [](int i) { return widDibits(i >> 3, (Intl)(i >> 1 & 3), i & 1 ? 9 : 7); };
    for (const int i : b.wids) if (const double e = fit(w0, dibits(i)); e > best) { best = e; id = i; }
    const auto w = dibits(id);
    for (int s = 0; s < 5; s++) take(w0 + s, w[(size_t)s]);

    // 3. All of it must fit
    double share = 0, shareKnown = 0, energy = 0;
    for (int s = 0; s < syms; s++) {
        double all = 0;
        for (const auto& k : d[1][(size_t)s]) all += std::norm(k);
        const double mine = std::norm(got[(size_t)s]);
        energy += mine;
        share += mine / all;
        if (s < known) shareKnown += mine / all;
    }
    tone = findTone(got.data(), syms, 6, 0.5);
    const double n = syms * chipsOf, sum = std::norm(tone.sum), score = sum / (n * power);
    if (!(score >= kMinScore && share >= kShare * syms && shareKnown >= kShare * known && sum >= kSteady * syms * energy)) return false;
    const double part = std::clamp((score - 1) / n, 1e-6, 1 - 1e-6);   // of the power, in the signal
    f.snrDb = (float)(10 * std::log10(part / (1 - part) * b.bw->symbolRate / (1000.0 * b.bw->kHz)));
    if (f.snrDb < kMinSnrDb) return false;
    for (size_t i = 0; i < 2; i++) {
        for (int s = 0; s < syms; s++) got[(size_t)s] = d[2 * i][(size_t)s][(size_t)word[(size_t)s]];
        near[i] = std::abs(toneSum(got.data(), syms, tone.hz));
    }
    const double first = start + top(near[0], std::abs(tone.sum), near[1]) * b.chip / 2;
    f.mode = {b.bw->kHz, id >> 3, (Intl)(id >> 1 & 3), id & 1 ? 9 : 7};
    f.count = count;
    f.dataStart = first + (syms + count * kSymbols) * symbol_;
    f.hz = hz + tone.hz;
    f.score = (float)score;
    f.shortFixed = h.single;
    return true;
}

void Watch::report(int band, Found f, std::vector<Found>& out) {
    std::erase_if(last_, [&](const Last& l) { return l.dataStart < (double)next_ - 24 * symbol_; });
    for (auto& l : last_) {
        if (l.band != band || std::fabs(l.dataStart - f.dataStart) > symbol_ / 2) continue;   // echoes of one preamble lie closer
        if (f.count > l.count || (f.count == l.count && f.score <= 1.1f * l.score)) return;
        l = {band, f.dataStart, f.count, f.score};
        f.update = true;
        out.push_back(f);
        return;
    }
    last_.push_back({band, f.dataStart, f.count, f.score});
    out.push_back(f);
}

}   // namespace dect2::wbhf
