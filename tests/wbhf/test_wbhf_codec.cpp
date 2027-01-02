// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Coding chain and modulator of wideband HF data (wbhf/wbhf_codec.h, wbhf/wbhf_gen.h): every mode there and back, the chain against a second one
// written word by word after the standard, noise at the targets of Table D-LXIV, the order of the symbols, the samples.
#include "dect2/dsp/gen_util.h"
#include "dect2/dsp/rrc.h"
#include "dect2/wbhf/wbhf_gen.h"
#include <algorithm>
#include <bit>
#include <cmath>
#include <complex>
#include <random>
#include <vector>
using namespace dect2;
using namespace dect2::wbhf;
#include "../common/test_util.h"

namespace {

using Bytes = std::vector<uint8_t>;
const Intl kIntl[] = {Intl::UltraShort, Intl::Short, Intl::Medium, Intl::Long};

Bytes randomBytes(size_t n, uint32_t seed) {
    std::mt19937 rng(seed);
    Bytes b(n);
    for (auto& x : b) x = (uint8_t)(rng() >> 24);
    return b;
}
int bitErrors(const Bytes& a, const Bytes& b) {
    if (a.size() != b.size()) return 1 << 30;
    int e = 0;
    for (size_t i = 0; i < a.size(); i++) e += std::popcount((unsigned)(a[i] ^ b[i]));
    return e;
}
// the symbols of a block to soft bits
std::vector<float> demapBlock(const BlockCodec& c, const cf32* y, float noise) {
    std::vector<float> soft(c.codedBits());
    for (int u = 0; u < c.units(); u++, y += c.unitSymbols()) {
        float* s = &soft[(size_t)(u * c.unitBits())];
        if (c.mode().wid == 0) c.demapWalsh(y, u, u == c.units() - 1, noise, s);
        else c.demap(y, 0, c.unitSymbols(), noise, s);
    }
    return soft;
}
double power(const std::vector<cf32>& v) {
    double p = 0;
    for (const auto& x : v) p += std::norm(x);
    return p / (double)v.size();
}

void everyMode() {
    int modes = 0;
    for (const auto& b : bandwidths())
        for (int wid = 0; wid <= 13; wid++)
            for (Intl len : kIntl)
                for (int k : {7, 9}) {
                    BlockCodec c;
                    const bool exists = waveform(b.kHz, wid) && interleaver(b.kHz, wid, len);
                    const bool ok = c.configure({b.kHz, wid, len, k});
                    CHECK(ok == exists, "%d kHz WID %d interleaver %d: configure %d", b.kHz, wid, (int)len, ok);
                    if (!ok || (len == Intl::Long && (b.kHz / 3 + wid) % 2 != (k == 9))) continue;   // the long blocks: one of the two codes each
                    modes++;
                    const Bytes in = randomBytes(c.inputBytes(), (uint32_t)(b.kHz * 1000 + wid * 10 + k));
                    std::vector<cf32> sym;
                    Bytes out;
                    c.encode(in.data(), sym);
                    CHECK(sym.size() == (size_t)(c.units() * c.unitSymbols()), "%d kHz WID %d interleaver %d: %zu symbols", b.kHz, wid, (int)len, sym.size());
                    const auto q = c.decode(demapBlock(c, sym.data(), 0.1f).data(), out);
                    CHECK(in == out && q.errors == 0 && q.counted == (int)c.codedBits(), "%d kHz WID %d interleaver %d K %d: %d wrong bits, quality %d of %d", b.kHz, wid,
                          (int)len, k, bitErrors(in, out), q.errors, q.counted);
                }
    BlockCodec c;
    CHECK(!c.configure({3, 6, Intl::Short, 8}) && !c.configure({9, 4, Intl::Short, 7}) && !c.configure({10, 6, Intl::Short, 7}), "modes that do not exist");
    CHECK(modes == 12 * 14 * 7 - 13 * 7 - 12 * 2, "%d modes", modes);   // WID 4 at 9 and 18 kHz and WID 13 above 3 kHz are missing, and WID 0 ultra short
}

// D.5.3.2 and D.5.3.3 step by step, every intermediate result in full
std::vector<int> referenceCoded(const Mode& m, const Bytes& bytes) {
    std::vector<int> in, pairs, sent;
    for (uint8_t b : bytes) for (int i = 7; i >= 0; i--) in.push_back(b >> i & 1);
    for (int i = 0; i < m.k - 1; i++) in.push_back(in[(size_t)i]);
    const std::vector<int> t1 = m.k == 7 ? std::vector<int>{6, 4, 3, 1, 0} : std::vector<int>{8, 6, 5, 4, 0};           // the exponents of D.5.3.2.1 and D.5.3.2.2
    const std::vector<int> t2 = m.k == 7 ? std::vector<int>{6, 5, 4, 3, 0} : std::vector<int>{8, 7, 6, 5, 3, 1, 0};
    const Puncture& p = *puncture(waveform(m.kHz, m.wid)->rate);
    for (size_t i = (size_t)m.k - 1; i < in.size(); i++) {
        int a = 0, b = 0;   // x^(K-1) is the bit that has just come in, x^0 the oldest
        for (int e : t1) a ^= in[i - (size_t)(m.k - 1 - e)];
        for (int e : t2) b ^= in[i - (size_t)(m.k - 1 - e)];
        for (int r = 0; r < p.repeat; r++) pairs.insert(pairs.end(), {a, b});
    }
    const auto p1 = m.k == 7 ? p.t1K7 : p.t1K9, p2 = m.k == 7 ? p.t2K7 : p.t2K9;
    for (size_t i = 0; i < pairs.size(); i++) if ((i % 2 ? p2 : p1)[i / 2 % p1.size()] == '1') sent.push_back(pairs[i]);
    const Interleaver& il = *interleaver(m.kHz, m.wid, m.len);
    std::vector<int> out((size_t)il.bits, -1);
    for (size_t n = 0; n < sent.size(); n++) out[(size_t)((uint64_t)n * (uint64_t)il.increment % (uint64_t)il.bits)] = sent[n];
    return out;
}

void chain() {
    for (const auto& w : waveforms())
        for (int k : {7, 9}) {
            const Mode m{w.kHz, w.wid, Intl::Short, k};
            BlockCodec c;
            if (!c.configure(m)) { CHECK(false, "%d kHz WID %d", w.kHz, w.wid); continue; }
            const Bytes in = randomBytes(c.inputBytes(), (uint32_t)(w.wid + 77));
            Bytes coded;
            c.encodeBits(in.data(), coded);
            const auto ref = referenceCoded(m, in);
            CHECK(std::equal(coded.begin(), coded.end(), ref.begin(), ref.end()), "%d kHz WID %d K %d: the coded bits", w.kHz, w.wid, k);
            // symbols: the first data frame, or the first and the last Walsh symbol
            std::vector<cf32> sym;
            c.encode(in.data(), sym);
            const auto psk = constellation(Mod::Psk8);
            const int bits = w.wid ? bitsPerSymbol(w.mod) : c.unitBits();
            const auto value = [&](size_t at) { int v = 0; for (int i = 0; i < bits; i++) v = 2 * v + ref[at + (size_t)i]; return v; };
            float worst = 0;
            if (w.wid == 0) {
                for (int u : {0, c.units() - 1}) {
                    const auto chips = walshSymbol(bits, value((size_t)(u * bits)), u > 0);
                    for (size_t i = 0; i < chips.size(); i++) {
                        const size_t n = (size_t)u * chips.size() + i;
                        worst = std::max(worst, std::abs(sym[n] - psk[(size_t)(chips[i] + wid0Scrambling()[n % 2048]) % 8]));
                    }
                }
            } else {
                for (int f : {0, c.units() - 1}) {
                    DataScrambler s;
                    for (int i = 0; i < w.u; i++) {
                        const int v = value((size_t)((f * w.u + i) * bits));
                        cf32 want;
                        if (w.mod == Mod::Bpsk) want = psk[(size_t)(kBpskSymbol[(size_t)v] + s.next(3)) % 8];
                        else if (w.mod == Mod::Qpsk) want = psk[(size_t)(kQpskSymbol[(size_t)v] + s.next(3)) % 8];
                        else if (w.mod == Mod::Psk8) want = psk[(size_t)(kPsk8Symbol[(size_t)v] + s.next(3)) % 8];
                        else want = constellation(w.mod)[(size_t)(v ^ s.next(bits))] * unitPowerScale(w.mod);
                        worst = std::max(worst, std::abs(sym[(size_t)(f * w.u + i)] - want));
                    }
                }
            }
            CHECK(worst < 1e-5f, "%d kHz WID %d: a symbol is off by %g", w.kHz, w.wid, (double)worst);
        }
}

// Table D-LXIV: BER 1e-5 or less at the target. The SNR is that of the whole bandwidth, which is 1.25 times the symbol rate.
void noiseAtTargets() {
    struct Case { int kHz, wid; Intl len; int k; };
    for (const Case& t : {Case{3, 0, Intl::Long, 7}, {48, 0, Intl::Long, 9}, {3, 1, Intl::Long, 7}, {9, 3, Intl::Long, 9}, {3, 6, Intl::Long, 7}, {21, 7, Intl::Medium, 9}, {6, 8, Intl::Long, 7},
                          {30, 9, Intl::Medium, 7}, {12, 10, Intl::Medium, 9}, {48, 11, Intl::Medium, 7}, {24, 12, Intl::Medium, 9}, {3, 13, Intl::Long, 7}}) {
        BlockCodec c;
        c.configure({t.kHz, t.wid, t.len, t.k});
        const float noise = 0.8f * std::pow(10.f, -snrTarget(t.kHz, t.wid).awgnDb / 10);
        genutil::NoiseSource ns((uint32_t)(t.kHz + 100 * t.wid));
        int errors = 0, raw = 0, n = 0;
        for (int b = 0; b < 3; b++) {
            const Bytes in = randomBytes(c.inputBytes(), (uint32_t)(b + 5));
            std::vector<cf32> sym;
            Bytes out;
            c.encode(in.data(), sym);
            ns.add(sym.data(), sym.size(), std::sqrt(noise / 2));
            const auto q = c.decode(demapBlock(c, sym.data(), noise).data(), out);
            errors += bitErrors(in, out); raw += q.errors; n += q.counted;
        }
        CHECK(errors == 0, "%d kHz WID %d: %d wrong bits (%.2f %% before the decoder)", t.kHz, t.wid, errors, 100.0 * raw / n);
        CHECK(raw > 0, "%d kHz WID %d: no error before the decoder, so this tested nothing", t.kHz, t.wid);
    }
}

// The scaling of the soft bits: of the bits with a ratio near L, one in 1 + e^L is wrong
void softScale() {
    for (int wid : {1, 6, 7, 8, 9, 10, 12}) {
        BlockCodec c;
        c.configure({24, wid, Intl::Medium, 7});
        const float noise = std::pow(10.f, -(snrTarget(24, wid).awgnDb - 4) / 10);   // enough doubtful bits to count
        const Bytes in = randomBytes(c.inputBytes(), 9);
        std::vector<cf32> sym;
        Bytes coded;
        c.encodeBits(in.data(), coded);
        c.encode(in.data(), sym);
        genutil::NoiseSource ns((uint32_t)wid);
        ns.add(sym.data(), sym.size(), std::sqrt(noise / 2));
        const auto soft = demapBlock(c, sym.data(), noise);
        int near = 0, wrong = 0;
        double expected = 0;
        for (size_t i = 0; i < soft.size(); i++) {
            const float a = std::fabs(soft[i]);
            if (a < 0.5f || a > 3) continue;
            near++; wrong += (soft[i] > 0) != (coded[i] != 0); expected += 1 / (1 + std::exp((double)a));
        }
        CHECK(near > 200 && std::fabs(wrong - expected) < 0.15 * expected + 4 * std::sqrt(expected), "WID %d: %d of %d wrong, %.0f expected", wid, wrong, near, expected);
    }
}

bool same(const cf32* a, const std::vector<cf32>& b) {
    for (size_t i = 0; i < b.size(); i++) if (std::abs(a[i] - b[i]) > 1e-5f) return false;
    return true;
}

void structure() {
    // a mode with known numbers: 3 kHz, WID 6: U 256, K 32, a long period of 64 frames, short blocks of 4 frames of 256 QPSK symbols at rate 3/4 = 192 bytes
    GenConfig g;
    g.mode = {3, 6, Intl::Short, 7};
    g.tlcBlocks = 2; g.superFrames = 3;
    CHECK(preambleSymbols(g) == (2 + 3 * 18) * 32, "%zu preamble symbols", preambleSymbols(g));
    CHECK(symbols(g, randomBytes(188, 1)).size() == 56 * 32 + 32 + 4 * 288, "188 bytes and the EOM fill one block");
    CHECK(symbols(g, randomBytes(189, 1)).size() == 56 * 32 + 32 + 8 * 288, "189 bytes and the EOM take two");
    g.eom = false;
    CHECK(symbols(g, randomBytes(192, 1)).size() == 56 * 32 + 32 + 4 * 288, "192 bytes without an EOM fill one");
    g.superFrames = 1; g.shortFixed = true;
    CHECK(preambleSymbols(g) == (2 + 10) * 32 && symbols(g, {}).size() == 12 * 32 + 32, "the short preamble");
    g.superFrames = 2;
    CHECK(symbols(g, {}).empty() && preambleSymbols(g) == 0, "the short fixed section goes with one super-frame only");
    g.shortFixed = false; g.superFrames = 33;
    CHECK(symbols(g, {}).empty(), "33 super-frames");

    for (int kHz : {3, 21, 24, 30, 48})
        for (int wid : {1, 3, 6, 9, 12})
            for (Intl len : kIntl) {
                GenConfig c;
                c.mode = {kHz, wid, len, 9};
                const Waveform& w = *waveform(kHz, wid);
                const size_t period = (size_t)interleaver(kHz, wid, Intl::Long)->frames, per = (size_t)interleaver(kHz, wid, len)->frames;
                BlockCodec codec;
                codec.configure(c.mode);
                const size_t blocks = (period + 1 + per - 1) / per + 1;   // past the end of the long period
                const Bytes msg = randomBytes(blocks * codec.inputBytes() - 4, 3);
                const auto s = symbols(c, msg);
                size_t at = preambleSymbols(c), bad = 0;
                const size_t u = (size_t)w.u, k = (size_t)w.k, frames = blocks * per;
                CHECK(s.size() == at + k + frames * (u + k), "%d kHz WID %d interleaver %d: %zu symbols", kHz, wid, (int)len, s.size());
                if (s.size() != at + k + frames * (u + k)) continue;
                const auto plain = miniProbe(w.k, false), marked = miniProbe(w.k, true);
                CHECK(same(&s[at], plain), "%d kHz WID %d: the probe of the preamble", kHz, wid);
                at += k;
                std::vector<size_t> shifted;
                for (size_t f = 0; f < frames; f++, at += u + k) {
                    if (same(&s[at + u], marked)) shifted.push_back(f);
                    else bad += !same(&s[at + u], plain);
                }
                CHECK(bad == 0, "%d kHz WID %d interleaver %d: %zu probes wrong", kHz, wid, (int)len, bad);
                std::vector<size_t> want;
                for (size_t f = period - 2; f < frames; f += period) want.push_back(f);
                CHECK(shifted == want && !want.empty(), "%d kHz WID %d interleaver %d: %zu shifted probes, the first after block %zu", kHz, wid, (int)len, shifted.size(),
                      shifted.empty() ? 0 : shifted[0]);
            }
}

// the preamble read back: the di-bit of each channel symbol by correlation
void preambleContent() {
    for (const auto& b : bandwidths()) {
        GenConfig c;
        c.mode = {b.kHz, 10, Intl::Long, 9};
        c.tlcBlocks = 1; c.superFrames = 20;
        std::vector<uint8_t> p;
        preamble(c, p);
        CHECK(p.size() == preambleSymbols(c) && p.size() == (size_t)((1 + 20 * 18) * b.preambleChips), "%d kHz: %zu symbols", b.kHz, p.size());
        const auto psk = constellation(Mod::Psk8);
        cf32 tlc = 0;
        for (int i = 0; i < b.preambleChips; i++) tlc += psk[p[(size_t)i]] * psk[fixedPn()[(size_t)i & 255]];
        CHECK(std::abs(tlc - cf32((float)b.preambleChips, 0)) < 1e-2f, "%d kHz: the TLC block is not the conjugate", b.kHz);
        for (int f : {0, 19}) {   // the counts 19 and 0
            std::vector<int> got, want = {0, 0, 2, 1, 2, 1, 0, 2, 3};
            for (int s = 0; s < 18; s++) {
                const auto& pn = s < 9 ? fixedPn() : s < 13 ? countPn() : widPn();
                const uint8_t* x = &p[(size_t)((1 + f * 18 + s) * b.preambleChips)];
                for (int d = 0; d < 4; d++) {
                    int hits = 0;
                    // in fours: as one loop over i with [i % 4] and [i & 255], Apple clang 21 at -O2 vectorises it into wrong sums
                    for (int i = 0; i < b.preambleChips; i += 4)
                        for (int j = 0; j < 4; j++) hits += x[i + j] == ((pn[(size_t)(i + j) & 255] + kPreambleWalsh[d][j]) & 7);
                    if (hits == b.preambleChips) got.push_back(d);
                }
            }
            const std::vector<int> count = f ? std::vector<int>{0, 0, 0, 0} : std::vector<int>{3, 1, 0, 3};
            want.insert(want.end(), count.begin(), count.end());
            want.insert(want.end(), {2, 2, 3, 2, 1});   // WID 10, long, K = 9
            CHECK(got == want, "%d kHz super-frame %d", b.kHz, f);
        }
    }
}

// a message over several blocks, back from the symbol stream, up to its end mark
void message() {
    for (const Mode& m : {Mode{3, 6, Intl::UltraShort, 7}, Mode{12, 8, Intl::Short, 9}, Mode{24, 0, Intl::Short, 7}, Mode{48, 0, Intl::Medium, 9}}) {
        GenConfig g;
        g.mode = m;
        BlockCodec c;
        c.configure(m);
        const Bytes msg = randomBytes(c.inputBytes() * 3 - 2, 21);   // the EOM runs over the end of the third block
        const auto s = symbols(g, msg);
        const Waveform& w = c.waveformRow();
        size_t at = preambleSymbols(g) + (size_t)w.k;
        EomFinder eom;
        Bytes all, out;
        int64_t end = -1;
        while (at < s.size() && end < 0) {
            std::vector<cf32> block;
            for (int u = 0; u < c.units(); u++, at += (size_t)(c.unitSymbols() + w.k)) block.insert(block.end(), &s[at], &s[at] + c.unitSymbols());
            c.decode(demapBlock(c, block.data(), 0.1f).data(), out);
            all.insert(all.end(), out.begin(), out.end());
            end = eom.push(out.data(), out.size());
        }
        CHECK(end == (int64_t)msg.size() * 8 && at == s.size(), "%d kHz WID %d: EOM after %lld bits", m.kHz, m.wid, (long long)end);
        CHECK(all.size() == 4 * c.inputBytes() && std::equal(msg.begin(), msg.end(), all.begin()), "%d kHz WID %d: the message", m.kHz, m.wid);
        CHECK(std::all_of(all.begin() + (std::ptrdiff_t)msg.size() + 4, all.end(), [](uint8_t b) { return b == 0; }), "%d kHz WID %d: the filling", m.kHz, m.wid);
    }
    // not on a byte boundary, and split between two calls
    Bytes b(8, 0);
    for (int i = 0; i < 32; i++) if (kEom >> (31 - i) & 1) b[(size_t)(13 + i) / 8] |= (uint8_t)(0x80 >> ((13 + i) % 8));
    EomFinder e;
    CHECK(e.push(b.data(), 3) == -1 && e.push(b.data() + 3, 5) == 13, "an EOM after 13 bits");
    e.reset();
    CHECK(e.push(b.data(), 8) == 13, "again after reset");
}

// An alternate Walsh symbol is told from a plain one, so that a receiver can find the end of a block
void walshEnd() {
    for (int kHz : {3, 48}) {
        BlockCodec c;
        c.configure({kHz, 0, Intl::Short, 7});
        const Bytes in = randomBytes(c.inputBytes(), 2);
        std::vector<cf32> sym;
        c.encode(in.data(), sym);
        const int n = c.unitSymbols(), last = c.units() - 1;
        float soft[4];
        for (int u : {0, 5, last}) {
            const float plain = c.demapWalsh(&sym[(size_t)(u * n)], u, false, 1, soft), alt = c.demapWalsh(&sym[(size_t)(u * n)], u, true, 1, soft);
            CHECK(std::fabs((u == last ? alt : plain) - (float)n) < 1e-2f && std::fabs(u == last ? plain : alt) < 0.6f * (float)n, "%d kHz symbol %d: %.1f and %.1f", kHz, u, (double)plain, (double)alt);
        }
    }
}

// symbols back from the samples through the matched filter
void sampleStream() {
    struct Case { int kHz; double rate; std::optional<double> centre; double where; };
    for (const Case& t : {Case{3, 48000, {}, 1800}, {3, 44100, 0.0, 0}, {24, 96000, {}, 12300}, {48, 2.5 * 51840, 0.0, 0}, {48, 192000, {}, 24300}}) {
        GenConfig g;
        g.mode = {t.kHz, 12, Intl::UltraShort, 7};
        g.superFrames = 1;
        const Bytes msg = randomBytes(100, 4);
        const auto sym = symbols(g, msg);
        auto iq = samples(g, msg, t.rate, t.centre);
        const double sps = t.rate / (800.0 * t.kHz);
        CHECK(std::fabs((double)iq.size() - ((double)sym.size() + 2 * Modulator::kDelay) * sps) <= sps + 1, "%d kHz: %zu samples", t.kHz, iq.size());
        CHECK(std::fabs(power(iq) * ((double)iq.size() / sps) / (double)sym.size() - 1) < 0.03, "%d kHz: power %.3f", t.kHz, power(iq));
        dsp::BlockMixer down;
        down.set(-2 * math::kPi * t.where / t.rate);
        down.mix(iq.data(), iq.size(), iq.data());
        double err = 0, sig = 0;
        for (size_t k = 0; k < sym.size(); k += 7) {
            const double mid = ((double)k + Modulator::kDelay) * sps;
            std::complex<double> y = 0;
            for (int64_t n = (int64_t)std::ceil(mid - 16 * sps); n <= (int64_t)(mid + 16 * sps); n++)
                if (n >= 0 && n < (int64_t)iq.size()) y += std::complex<double>(iq[(size_t)n]) * dsp::rrc(((double)n - mid) / sps, 0.35) / sps;
            err += std::norm(y - std::complex<double>(sym[k])); sig += std::norm(sym[k]);
        }
        CHECK(10 * std::log10(err / sig) < -50, "%d kHz at %.0f: error %.1f dB", t.kHz, t.rate, 10 * std::log10(err / sig));

        Modulator m;   // the same in pieces
        std::vector<cf32> parts;
        const auto whole = samples(g, msg, t.rate, t.centre);
        m.configure(t.kHz, t.rate, t.centre);
        for (size_t i = 0; i < sym.size(); i += 37) m.process(&sym[i], std::min<size_t>(37, sym.size() - i), parts);
        m.flush(parts);
        float worst = parts.size() == whole.size() ? 0.f : 9.f;
        for (size_t i = 0; i < std::min(parts.size(), whole.size()); i++) worst = std::max(worst, std::abs(parts[i] - whole[i]));
        CHECK(worst < 1e-4f, "%d kHz: in pieces it differs by %g", t.kHz, (double)worst);
    }
    Modulator m;
    CHECK(!m.configure(48, 96000) && !m.configure(5, 48000) && !m.configure(3, 3000, 0.0) && m.configure(3, 8000), "what fits into the sample rate");
}

}   // namespace

int main() {
    everyMode();
    chain();
    noiseAtTargets();
    softScale();
    structure();
    preambleContent();
    message();
    walshEnd();
    sampleStream();
    return testSummary("wbhf_codec");
}
