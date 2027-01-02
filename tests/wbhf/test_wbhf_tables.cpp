// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The tables of MIL-STD-188-110D Appendix D (wbhf/wbhf_tables.h) against the arithmetic of the standard: data rates, interleaver sizes and
// increments, mini-probes, constellations, scramblers, Walsh sequences, puncturing. The checksums of the tables without such a check were made
// from the values read off the standard, not from the output of this code.
#include "dect2/wbhf/wbhf_tables.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <iterator>
#include <numeric>
#include <string>
#include <utility>
#include <vector>
using namespace dect2;
using namespace dect2::wbhf;
#include "../common/test_util.h"

namespace {

const Intl kIntl[] = {Intl::UltraShort, Intl::Short, Intl::Medium, Intl::Long};

uint32_t fnv(const std::vector<int>& v) {   // FNV-1a over 32-bit little-endian words
    uint32_t h = 0x811c9dc5u;
    for (int x : v)
        for (int k = 0; k < 4; k++) h = (h ^ (((uint32_t)x >> (8 * k)) & 255)) * 0x01000193u;
    return h;
}
template <class C> std::vector<int> ints(const C& c) { return std::vector<int>(std::begin(c), std::end(c)); }
int micro(float v) { return (int)std::lround((double)v * 1e6); }
int tenths(float v) { return (int)std::lround((double)v * 10); }

void bandwidthsAndRates() {
    CHECK(bandwidths().size() == 12, "%zu bandwidths", bandwidths().size());
    for (const auto& b : bandwidths()) {
        CHECK(b.symbolRate == 800 * b.kHz && b.subCarrierHz == 300 + 500 * b.kHz, "%d kHz: %d Bd, %d Hz", b.kHz, b.symbolRate, b.subCarrierHz);
        CHECK(b.preambleChips * 2400 == 32 * b.symbolRate, "%d kHz: %d preamble chips", b.kHz, b.preambleChips);
        CHECK(b.preambleGuessed == (b.kHz > 24), "%d kHz", b.kHz);
        CHECK(b.walshBits == (b.kHz > 24 ? 4 : 2) && b.walshChips == (b.kHz > 24 ? 64 : 32), "%d kHz: Walsh %d in %d", b.kHz, b.walshBits, b.walshChips);
    }
    // 14 waveforms at 3 kHz, 12 at 9 and 18 kHz (no WID 4), 13 elsewhere
    CHECK(waveforms().size() == 14 + 2 * 12 + 9 * 13, "%zu waveforms", waveforms().size());
    CHECK(!waveform(9, 4) && !waveform(18, 4) && !waveform(6, 13) && waveform(3, 13) && !waveform(40, 1), "the undefined waveforms");
    for (const auto& w : waveforms()) {
        const Bandwidth& b = *bandwidth(w.kHz);
        const bool walsh = w.wid == 0;
        CHECK((w.mod == Mod::Walsh) == walsh && puncture(w.rate), "%d kHz WID %d", w.kHz, w.wid);
        // rate = symbols/s x bits x code rate x U / (U + K), exactly
        const long long num = (long long)b.symbolRate * (walsh ? b.walshBits : bitsPerSymbol(w.mod) * w.u) * w.rate.num;
        const long long den = (long long)(walsh ? b.walshChips : w.u + w.k) * w.rate.den;
        CHECK(num == den * w.dataRate, "%d kHz WID %d: %lld / %lld is not %d bit/s", w.kHz, w.wid, num, den, w.dataRate);
        CHECK(walsh || probe(w.k), "%d kHz WID %d: no probe of %d symbols", w.kHz, w.wid, w.k);
    }
}

void interleavers() {
    std::vector<int> all;
    for (const auto& w : waveforms()) {
        const Bandwidth& b = *bandwidth(w.kHz);
        const int perFrame = w.wid ? w.u * bitsPerSymbol(w.mod) : kWid0FrameBits;
        for (Intl len : kIntl) {
            const Interleaver* i = interleaver(w.kHz, w.wid, len);
            CHECK((i == nullptr) == (w.wid == 0 && len == Intl::UltraShort), "%d kHz WID %d length %d", w.kHz, w.wid, (int)len);
            if (!i) { all.insert(all.end(), 4, 0); continue; }
            all.insert(all.end(), {i->frames, i->bits, i->inputBits, i->increment});
            CHECK(i->bits == i->frames * perFrame, "%d kHz WID %d length %d: %d frames, %d bits", w.kHz, w.wid, (int)len, i->frames, i->bits);
            CHECK((long long)i->bits * w.rate.num == (long long)i->inputBits * w.rate.den, "%d kHz WID %d length %d: %d of %d bits", w.kHz, w.wid, (int)len, i->inputBits, i->bits);
            CHECK(i->inputBits % 8 == 0, "%d kHz WID %d length %d: %d input bits", w.kHz, w.wid, (int)len, i->inputBits);
            CHECK(std::gcd(i->bits, i->increment) == 1 && i->increment < i->bits, "%d kHz WID %d length %d: increment %d of %d", w.kHz, w.wid, (int)len, i->increment, i->bits);
            // the increment is 1 modulo the bits of a symbol, but for WID 9 to 24 kHz: long, and medium from 15 kHz on
            const int bits = w.wid ? bitsPerSymbol(w.mod) : 2;
            const bool odd = w.wid == 9 && w.kHz <= 24 && (len == Intl::Long || (len == Intl::Medium && w.kHz >= 15));
            CHECK((i->increment % bits == 1 % bits) != odd, "%d kHz WID %d length %d: increment %d", w.kHz, w.wid, (int)len, i->increment);
            if (w.wid) continue;
            // WID 0: a frame lasts 32 chips in every bandwidth, so the blocks last 0.533, 1.92 and 7.68 s, and hold whole channel symbols
            const int ms100 = len == Intl::Short ? 53333 : len == Intl::Medium ? 192000 : 768000;
            CHECK((int)(i->frames * 32LL * 100000 / b.symbolRate) == ms100 && i->bits % b.walshBits == 0, "%d kHz WID 0 length %d", w.kHz, (int)len);
        }
    }
    CHECK(!interleaver(9, 4, Intl::Long) && !interleaver(40, 1, Intl::Long), "the undefined interleavers");
    CHECK(all.size() == 2480 && fnv(all) == 0xfe7c8fc5u, "interleavers: %zu values, checksum %08x", all.size(), fnv(all));
}

// the periodic autocorrelation away from 0: 0 for the r x r sequences, +1 for 13, -1 for 19
double worstSide(const std::vector<cf32>& x) {
    const double want = x.size() == 13 ? 1 : x.size() == 19 ? -1 : 0;
    double worst = 0;
    for (size_t s = 1; s < x.size(); s++) {
        std::complex<double> a = 0;
        for (size_t n = 0; n < x.size(); n++) a += std::complex<double>(x[n]) * std::conj(std::complex<double>(x[(n + s) % x.size()]));
        worst = std::max(worst, std::abs(a - want));
    }
    return worst;
}
double worstAmplitude(const std::vector<cf32>& x) {
    double worst = 0;
    for (cf32 v : x) worst = std::max(worst, std::fabs((double)std::abs(v) - 1));
    return worst;
}

void miniProbes() {
    std::vector<int> all;
    for (const auto& p : probes()) {
        all.insert(all.end(), {p.length, p.base, p.shift});
        const auto base = probeBase(p.base), a = miniProbe(p.length, false), c = miniProbe(p.length, true);
        CHECK((int)base.size() == p.base && (int)a.size() == p.length && (int)c.size() == p.length, "probe %d", p.length);
        CHECK(worstAmplitude(base) < 1e-6 && worstSide(base) < 1e-4, "base %d: amplitude %g, autocorrelation %g", p.base, worstAmplitude(base), worstSide(base));
        bool ok = true;
        for (int n = 0; n < p.length; n++) ok = ok && a[(size_t)n] == base[(size_t)(n % p.base)] && c[(size_t)n] == base[(size_t)((n + p.shift) % p.base)];
        CHECK(ok, "probe %d is not its base repeated", p.length);
    }
    CHECK(fnv(all) == 0x72c2ef1au, "probe lengths: checksum %08x", fnv(all));
    CHECK(miniProbe(40, false).empty() && probeBase(225).empty() && probeBase(40).empty(), "the undefined probes");
    // printed values that fix the sign of the phase of each base
    const struct { int base, n; float i, q; } kPrinted[] = {
        {16, 5, 0, -1}, {25, 6, 0.309017f, -0.951057f}, {36, 10, -0.5f, 0.866025f}, {49, 25, -0.222521f, 0.974928f}, {64, 9, 0.707107f, -0.707107f},
        {81, 37, -0.939693f, -0.342020f}, {100, 34, 0.309017f, -0.951057f}, {121, 34, -0.142315f, -0.989821f}, {144, 37, 0, -1},
        {169, 34, 0.120537f, 0.992709f}, {196, 36, 0.623490f, 0.781831f}, {256, 34, 0, 1}, {289, 35, 0.739009f, 0.673696f}};
    for (const auto& v : kPrinted) CHECK(std::abs(probeBase(v.base)[(size_t)v.n] - cf32(v.i, v.q)) < 2e-6f, "base %d symbol %d", v.base, v.n);
    // Table D-XXII(c): the 24-symbol probe of the interleaver boundary
    const int kShifted[] = {-1, 1, 1, -1, 1, -1, 1, 1, 1, 1, 1, 1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1, 1};
    const auto s24 = miniProbe(24, true);
    for (size_t n = 0; n < 24; n++) CHECK(s24[n] == cf32((float)kShifted[n], 0), "shifted probe 24, symbol %zu", n);
    // the two readings of the base of 196: they differ in symbols 160 and 161 only, and the print is not a constant-amplitude sequence
    const auto closed = probeBase(196), print = probeBase(196, {.probe196AsPrinted = true});
    for (size_t n = 0; n < 196; n++) CHECK((closed[n] == print[n]) == (n != 160 && n != 161), "base 196 symbol %zu", n);
    CHECK(std::abs(closed[160] - cf32(-0.222521f, -0.974928f)) < 2e-6f && std::abs(closed[161] - cf32(-1, 0)) < 2e-6f, "base 196, closed form");
    CHECK(print[160] == cf32(-0.222521f, 0.974928f) && print[161] == cf32(-1, 0.974928f) && worstAmplitude(print) > 0.3 && worstSide(print) > 0.5, "base 196, as printed");
    CHECK(miniProbe(384, false, {.probe196AsPrinted = true})[196 + 161] == print[161], "probe 384, as printed");
}

void constellations() {
    const struct { Mod m; size_t n; double power; uint32_t sum; } kQam[] = {
        {Mod::Qam16, 16, 0.783493, 0x3b9dfd71u}, {Mod::Qam32, 32, 0.650365, 0x7570312du}, {Mod::Qam64, 64, 0.581490, 0x8a04f319u}, {Mod::Qam256, 256, 0.519503, 0x15b7c889u}};
    for (const auto& q : kQam) {
        const auto c = constellation(q.m);
        CHECK(c.size() == q.n && (size_t)1 << bitsPerSymbol(q.m) == q.n, "%zu points for %zu", c.size(), q.n);
        std::vector<std::pair<int, int>> pts;
        std::vector<int> all;
        double e = 0;
        for (cf32 p : c) {
            pts.emplace_back(micro(p.real()), micro(p.imag()));
            all.insert(all.end(), {pts.back().first, pts.back().second});
            e += std::norm(std::complex<double>(p));
        }
        std::sort(pts.begin(), pts.end());
        CHECK(std::adjacent_find(pts.begin(), pts.end()) == pts.end(), "%zu points: two are the same", q.n);
        for (const auto& [i, k] : pts)   // the same set mirrored in both axes
            CHECK(std::binary_search(pts.begin(), pts.end(), std::pair{-i, k}) && std::binary_search(pts.begin(), pts.end(), std::pair{i, -k}), "%zu points: (%d, %d) has no mirror", q.n, i, k);
        CHECK(std::fabs(e / (double)q.n - q.power) < 1e-6, "%zu points: mean power %.6f", q.n, e / (double)q.n);
        const double s = unitPowerScale(q.m);
        CHECK(std::fabs(e / (double)q.n * s * s - 1) < 1e-6, "%zu points: scale %f", q.n, s);
        CHECK(fnv(all) == q.sum, "%zu points: checksum %08x", q.n, fnv(all));
    }
    for (Mod m : {Mod::Bpsk, Mod::Qpsk, Mod::Psk8}) {
        const auto c = constellation(m);
        CHECK(c.size() == 8 && unitPowerScale(m) == 1, "PSK");
        for (size_t n = 0; n < c.size(); n++) CHECK(std::abs(c[n] - std::polar(1.0f, (float)n * 0.78539816f)) < 1e-6f, "8PSK symbol %zu", n);
    }
    CHECK(constellation(Mod::Walsh).empty(), "Walsh has no constellation");
    // QPSK and 8PSK are Gray coded: neighbours on the circle differ in one bit; the first entries fix the turn
    const auto gray = [](const auto& t) {
        std::vector<int> bits(t.size());
        for (size_t v = 0; v < t.size(); v++) bits[t[v] * t.size() / 8] = (int)v;
        for (size_t n = 0; n < t.size(); n++) {
            const int d = bits[n] ^ bits[(n + 1) % t.size()];
            if (d == 0 || (d & (d - 1))) return false;
        }
        return true;
    };
    CHECK(gray(kQpskSymbol) && gray(kPsk8Symbol), "the PSK mappings are Gray codes");
    CHECK(kBpskSymbol[1] == 4 && kQpskSymbol[1] == 2 && kPsk8Symbol[0] == 1 && kPsk8Symbol[1] == 0, "the PSK mappings");
}

void scramblers() {
    // the sequence printed in D.5.1.4
    const int kPublished[32] = {5, 6, 2, 1, 7, 3, 1, 1, 6, 0, 5, 4, 0, 7, 7, 0, 5, 3, 1, 3, 3, 2, 2, 5, 5, 4, 7, 3, 5, 4, 3, 0};
    const auto& s = wid0Scrambling();
    CHECK(std::equal(std::begin(kPublished), std::end(kPublished), s.begin()), "WID 0 scrambling");
    CHECK(fnv(ints(s)) == 0x60801ce5u, "WID 0 scrambling: checksum %08x", fnv(ints(s)));
    // the register of Figure D-6: period 511, the first values are from a separate model of the drawing
    DataScrambler d;
    int period = 0;
    do { d.next(1); period++; } while (d.reg != 1 && period < 1000);
    CHECK(period == 511, "data scrambler: period %d", period);
    const int kPsk[16] = {1, 0, 0, 1, 4, 0, 3, 0, 1, 7, 4, 2, 5, 1, 4, 5}, k256[8] = {1, 66, 12, 57, 213, 176, 151, 157};
    DataScrambler a, b;
    for (int v : kPsk) { const int got = a.next(3); CHECK(got == v, "PSK scrambling %d, not %d", got, v); }
    for (int v : k256) { const int got = b.next(8); CHECK(got == v, "256QAM scrambling %d, not %d", got, v); }
}

void walsh() {
    for (int bits : {2, 4}) {
        const int count = 1 << bits, n = bits == 2 ? 32 : 64, half = bits == 2 ? 4 : 16;
        for (int v = 0; v < count; v++) {
            const auto x = walshSymbol(bits, v, false), alt = walshSymbol(bits, v, true);
            CHECK((int)x.size() == n && (int)alt.size() == n, "%d bits: %zu chips", bits, x.size());
            bool two = true, inv = true;   // values 0 - 3 are the two-bit sequences repeated; the alternates are the sequence, then its inverse
            for (size_t i = 0; i < x.size(); i++) {
                two = two && (v >= 4 || x[i] == kPreambleWalsh[v][i % 4]);
                inv = inv && alt[i] == (x[i] ^ ((int)i / half % 2 ? 4 : 0));
            }
            CHECK(two && inv, "%d bits, value %d", bits, v);
            for (int w = 0; w < v; w++)
                for (bool last : {false, true}) {
                    const auto y = walshSymbol(bits, w, last);
                    int c = 0;
                    for (size_t i = 0; i < x.size(); i++) c += (x[i] == y[i]) ? 1 : -1;
                    CHECK(c == 0, "%d bits: values %d and %d are not orthogonal", bits, v, w);
                }
        }
    }
    // printed: di-bit 01 and quad-bits 0101 and 1110, the last symbol of a block
    const auto digits = [](const std::vector<uint8_t>& v, size_t n) { std::string s; for (size_t i = 0; i < n; i++) s += (char)('0' + v[i]); return s; };
    CHECK(digits(walshSymbol(2, 1, true), 8) == "04044040", "alternate 01");
    CHECK(digits(walshSymbol(4, 5, true), 32) == "04044040040440404040040440400404", "alternate 0101");
    CHECK(digits(walshSymbol(4, 14, true), 32) == "00444400440000444400004400444400", "alternate 1110");
}

void coding() {
    std::vector<Puncture> p(punctures().begin(), punctures().end());
    std::sort(p.begin(), p.end(), [](const Puncture& a, const Puncture& b) { return a.rate.num * b.rate.den < b.rate.num * a.rate.den; });
    std::vector<int> all;
    for (const auto& q : p) {
        all.insert(all.end(), {q.rate.num, q.rate.den, q.repeat});
        for (auto s : {q.t1K7, q.t2K7, q.t1K9, q.t2K9}) {
            int v = 1;   // the row as a binary number behind a leading 1
            for (char c : s) v = v << 1 | (c - '0');
            all.push_back(v);
        }
        for (const auto& [t1, t2] : {std::pair{q.t1K7, q.t2K7}, std::pair{q.t1K9, q.t2K9}}) {
            const auto sent = std::count(t1.begin(), t1.end(), '1') + std::count(t2.begin(), t2.end(), '1');
            CHECK(t1.size() == t2.size() && sent * q.repeat * q.rate.num == (long)t1.size() * q.rate.den, "rate %d/%d: %ld of %zu pairs", q.rate.num, q.rate.den, (long)sent, t1.size());
        }
    }
    CHECK(p.size() == 17 && fnv(all) == 0xd99d15f9u, "puncturing: %zu rates, checksum %08x", p.size(), fnv(all));
    // x^6+x^4+x^3+x+1, x^6+x^5+x^4+x^3+1; x^8+x^6+x^5+x^4+1, x^8+x^7+x^6+x^5+x^3+x+1
    CHECK(kCodeK7.k == 7 && kCodeK7.t1 == 0x5B && kCodeK7.t2 == 0x79 && kCodeK9.k == 9 && kCodeK9.t1 == 0x171 && kCodeK9.t2 == 0x1EB, "the polynomials");
}

void preamble() {
    CHECK(fnv(ints(fixedPn())) == 0xacdf03b4u, "fixed section: checksum %08x", fnv(ints(fixedPn())));
    CHECK(fnv(ints(countPn())) == 0x35786841u, "count section: checksum %08x", fnv(ints(countPn())));
    CHECK(fnv(ints(widPn())) == 0x82d357b6u, "WID section: checksum %08x", fnv(ints(widPn())));
    const auto psk = constellation(Mod::Psk8);
    for (int i = 0; i < 256; i++) CHECK(std::abs(psk[tlcSymbol(i)] - std::conj(psk[fixedPn()[(size_t)i]])) < 1e-6f, "TLC symbol %d", i);
    CHECK(ints(kFixedDibits) == (std::vector<int>{0, 0, 2, 1, 2, 1, 0, 2, 3}) && kFixedDibitSingle == 3, "the fixed di-bits");
    // count 19 = 10011: b7 = 1^0^0, b6 = 0^0^1, b5 = 1^1^0
    CHECK(countDibits(19) == (std::array<uint8_t, 4>{3, 1, 0, 3}), "downcount 19");
    CHECK(countDibits(0) == (std::array<uint8_t, 4>{0, 0, 0, 0}), "downcount 0");
    // WID 10 = 1010, long = 11, K = 9: d2 = 1^0^1, d1 = 1^0^1, d0 = 1^1^1
    CHECK(widDibits(10, Intl::Long, 9) == (std::array<uint8_t, 5>{2, 2, 3, 2, 1}), "WID 10, long, K = 9");
    // WID 1 = 0001, ultra short = 00, K = 7: only d1 = d7^d6^d5 is set
    CHECK(widDibits(1, Intl::UltraShort, 7) == (std::array<uint8_t, 5>{0, 1, 0, 0, 2}), "WID 1, ultra short, K = 7");
}

void targets() {
    std::vector<int> all;
    for (int wid = 0; wid <= 13; wid++) {   // 3 kHz has every waveform and no exception
        const auto t = snrTarget(3, wid);
        all.insert(all.end(), {(int)t.awgnDb, std::isnan(t.poorDb) ? -99 : (int)t.poorDb});
        CHECK(t.poorBer == 1e-5, "WID %d", wid);
    }
    CHECK(fnv(all) == 0x25aee631u, "SNR targets: checksum %08x", fnv(all));
    const auto a = snrTarget(9, 0), b = snrTarget(9, 3), c = snrTarget(24, 10);
    CHECK(a.awgnDb == -6 && a.poorDb == 0 && b.awgnDb == 4 && b.poorDb == 8 && c.awgnDb == 21 && c.poorDb == 33 && c.poorBer == 1e-4, "the exceptions");
    CHECK(std::isnan(snrTarget(9, 4).awgnDb) && std::isnan(snrTarget(12, 13).awgnDb), "the undefined waveforms");
    all.clear();
    for (const auto& s : staticChannels()) {
        all.insert(all.end(), {s.kHz, s.wid, s.paths});
        for (float d : s.delayMs) all.push_back(tenths(d));
        CHECK(waveform(s.kHz, s.wid), "%d kHz WID %d", s.kHz, s.wid);
    }
    CHECK(fnv(all) == 0xd9e36121u, "static channels: checksum %08x", fnv(all));
}

}   // namespace

int main() {
    bandwidthsAndRates();
    interleavers();
    miniProbes();
    constellations();
    scramblers();
    walsh();
    coding();
    preamble();
    targets();
    return testSummary("wbhf_tables");
}
