// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KAAL-M layered music codec: encoder and decoder (original code).
// Per 40 ms group: two MDCT blocks (long, or four short ones), M/S for stereo, 3 dB band energies, uniform quantizer
// whose step is searched per layer so the range-coded packet fills its byte budget, residual refinement across layers.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>

#include "dect2/kaalm/music_codec.h"

namespace dect2 {
namespace kaalm {
namespace {

const int kMaxBands = 48;
const double kRound = 0.35;  // quantiser rounding offset (dead zone)

const double kInvSqrt2 = 0.70710678118654752440;

struct Layout {
    int n = 0, ns = 0, nb = 0, C = 1;
    ProfileInfo pi;
    const std::vector<int>* edge = nullptr;
};

Layout makeLayout(const Config& c) {
    Layout L;
    L.pi = profileInfo(c);
    L.n = L.pi.blockN;
    L.ns = L.pi.shortN;
    L.nb = L.pi.numBands;
    L.C = c.channels;
    L.edge = &bandEdges();
    return L;
}

double stepOf(int q) { return std::pow(2.0, q / 4.0 - 10.0); }
double energyRms(int e) { return std::pow(2.0, (e - 36) / 2.0); }

struct GroupParams {
    int shortF[2] = {0, 0};
    int energy[2][kMaxBands] = {};
    int q[kMaxLayers] = {};
    int alpha[kMaxBands] = {};  // stereo layer: S ~ alpha/8 * (layer-0 M), per band below layer 0's top band
    std::vector<int> qv[kMaxLayers];  // [ch][blk][n] flattened
};

// One traversal for both directions: with an encoder it writes the values, with a decoder it reads them.
struct Io {
    RangeEncoder* e = nullptr;
    RangeDecoder* d = nullptr;
    int sym(AdaptiveModel& m, int v) {
        if (e) { m.encode(*e, v); return v; }
        return m.decode(*d);
    }
    int bits(int v, int n) {
        if (e) { e->encodeBits((uint32_t)v, n); return v; }
        return (int)d->decodeBits(n);
    }
};

// Band energies as steps from the previous band; with ref (the M energies, for S) the steps are taken on the difference
// to ref, which is flat for a panned source. The first value is 6 raw bits (offset by 32 against ref).
void codeEnergies(Io& io, int nb, int* en, const int* ref = nullptr) {
    AdaptiveModel m[3];
    for (auto& x : m) x = AdaptiveModel(21, 0.55, 10);
    int v[kMaxBands];
    for (int b = 0; b < nb; b++) v[b] = en[b] - (ref ? ref[b] - 0 : 0);
    v[0] = io.bits(v[0] + (ref ? 32 : 0), 6) - (ref ? 32 : 0);
    int ctx = 1;
    for (int b = 1; b < nb; b++) {
        const int s = io.sym(m[ctx], v[b] - v[b - 1] + 10);
        v[b] = v[b - 1] + s - 10;
        ctx = s < 10 ? 0 : s == 10 ? 1 : 2;
    }
    for (int b = 0; b < nb; b++) en[b] = v[b] + (ref ? ref[b] : 0);
}

const int kCueGroup = 4;  // high bands share one correlation cue per this many bands
void codePred(Io& io, int nb0, int* alpha) {
    AdaptiveModel m[3];
    for (auto& x : m) x = AdaptiveModel(17, 0.5, 8);
    int ctx = 1;
    for (int b = 0; b < nb0; b++) {
        const int s = io.sym(m[ctx], alpha[b] + 8);
        alpha[b] = s - 8;
        ctx = s < 8 ? 0 : s == 8 ? 1 : 2;
    }
}

// Layer of the same channel that this layer refines (-1: none).
int refinesLayer(const Layout& L, int k, int ch) {
    if (L.C == 1) return k - 1;
    if (ch == 0) return k <= 2 ? (k == 2 ? 0 : -1) : k - 1;
    return k <= 1 ? -1 : k - 1;
}

const int kEnergyCtx = 8;
void codeCoefs(Io& io, const Layout& L, int k, int ch, const GroupParams& g, int* qv) {
    const std::vector<int>& edge = *L.edge;
    AdaptiveModel mag[kEnergyCtx][6], nz[kEnergyCtx][2];
    bool ready[kEnergyCtx] = {};
    const double step = stepOf(g.q[k]);
    const int pl = refinesLayer(L, k, ch);
    const double prevStep = pl >= 0 ? stepOf(g.q[pl]) : 1e30;
    const int hi = L.pi.layerHiBand[k];
    for (int blk = 0; blk < 2; blk++) {
        int* v = qv + (size_t)blk * L.n;
        int a = 0, b = 0, prev = 0;
        for (int band = 0; band < hi; band++) {
            const int lo = edge[band], up = edge[band + 1];
            // expected coefficient size in steps: the band rms, or the leftover of the layer this one refines
            const double sigma = std::min(energyRms(g.energy[ch][band]), 0.35 * prevStep);
            const int ec = std::max(0, std::min(kEnergyCtx - 1, (int)std::floor(2.0 * std::log2(sigma / step + 1e-9)) + 5));
            if (!ready[ec]) {
                ready[ec] = true;
                const double r = std::max(0.04, std::min(0.9, std::exp(-1.0 / (0.9 * std::pow(2.0, (ec - 5) / 2.0 + 0.25)))));
                for (int c = 0; c < 6; c++) mag[ec][c] = AdaptiveModel(16, std::max(0.04, std::min(0.9, r * (0.55 + 0.15 * c))));
                const double pnz = std::min(0.97, 1.0 - std::pow(1.0 - 0.5 * r, up - lo));
                const double p1 = std::min(0.98, pnz + 0.2);
                nz[ec][0] = AdaptiveModel(2, pnz / (1.0 - pnz), 0);
                nz[ec][1] = AdaptiveModel(2, (1.0 - p1) / p1, 1);
            }
            int any = 0;
            if (io.e)
                for (int i = lo; i < up; i++) any |= v[i] != 0;
            any = io.sym(nz[ec][prev], any);
            prev = any;
            if (!any) {
                for (int i = lo; i < up; i++) v[i] = 0;
                a = b = 0;
                continue;
            }
            for (int i = lo; i < up; i++) {
                const int ctx = std::min(5, (2 * a + b + 1) / 2);
                int m = std::abs(v[i]);
                const int s = io.sym(mag[ec][ctx], std::min(m, 15));
                if (s == 15) {  // escape: Elias-gamma style, length in 4 raw bits then the low bits
                    int u = m - 15 + 1, len = 0;
                    if (io.e)
                        while ((u >> (len + 1)) != 0) len++;
                    len = io.bits(len, 4);
                    const int low = io.bits(io.e ? (u & ((1 << len) - 1)) : 0, len);
                    u = (1 << len) | low;
                    m = 15 + u - 1;
                } else {
                    m = s;
                }
                int val = m;
                if (m) {
                    const int neg = io.bits(v[i] < 0 ? 1 : 0, 1);
                    if (neg) val = -m;
                }
                v[i] = val;
                b = a;
                a = std::min(m, 15);
            }
        }
        for (int i = edge[hi]; i < L.n; i++) v[i] = 0;
    }
}

void codeLayer(Io& io, const Layout& L, int k, GroupParams& g) {
    if (k == 0) {
        g.shortF[0] = io.bits(g.shortF[0], 1);
        g.shortF[1] = io.bits(g.shortF[1], 1);
        codeEnergies(io, L.nb, g.energy[0]);
    } else if (k == 1 && L.C == 2) {  // the stereo layer: S energies, M/S prediction, S residual only
        codeEnergies(io, L.nb, g.energy[1], g.energy[0]);
        codePred(io, L.pi.layerHiBand[0] + (L.nb - L.pi.layerHiBand[0] + kCueGroup - 1) / kCueGroup, g.alpha);
    }
    g.q[k] = io.bits(g.q[k], 6);
    const int chmin = (k == 1 && L.C == 2) ? 1 : 0, chmax = k == 0 ? 1 : L.C;
    for (int ch = chmin; ch < chmax; ch++) codeCoefs(io, L, k, ch, g, g.qv[k].data() + (size_t)ch * 2 * L.n);
}

}  // namespace

// ---------------------------------------------------------------- encoder

Encoder::Encoder(const Config& c) : cfg_(c) {
    if (!configValid(c)) throw std::invalid_argument("kaalm: bad config");
    pi_ = profileInfo(c);
}

std::vector<std::vector<Packet>> Encoder::encode(const std::vector<float>& pcm) {
    const Layout L = makeLayout(cfg_);
    const int n = L.n, C = L.C;
    const std::vector<int>& edge = *L.edge;
    stats_ = EncodeStats();

    // resample to the internal rate, M/S
    const size_t frames = pcm.size() / C;
    std::vector<std::vector<double>> sig(C);
    for (int c = 0; c < C; c++) {
        std::vector<double> in(frames);
        for (size_t i = 0; i < frames; i++) in[i] = pcm[i * C + c];
        if (cfg_.ioRate == cfg_.internalRate) {
            sig[c] = in;
        } else {
            Resampler r(cfg_.ioRate, cfg_.internalRate);
            r.process(in.data(), in.size(), sig[c]);
            r.flush(sig[c]);
        }
    }
    const size_t N = sig[0].size();
    if (C == 2)
        for (size_t i = 0; i < N; i++) {
            const double l = sig[0][i], r = sig[1][i];
            sig[0][i] = (l + r) * kInvSqrt2;
            sig[1][i] = (l - r) * kInvSqrt2;
        }
    const int realBlocks = (int)((N + n - 1) / n) + 1;
    const int G = (realBlocks + 1) / 2, B = 2 * G;
    std::vector<std::vector<double>> buf(C, std::vector<double>((size_t)(B + 2) * n, 0.0));
    for (int c = 0; c < C; c++) std::copy(sig[c].begin(), sig[c].end(), buf[c].begin() + n);

    // block types from a transient detector on M
    std::vector<char> shortF(B + 2, 0);
    for (int t = 0; t < B; t++) {
        const int seg = n / 8;
        const double* x = &buf[0][(size_t)t * n + n / 2];
        double e[8], past = 0;
        for (int s = 0; s < 8; s++) {
            e[s] = 0;
            for (int i = 0; i < seg; i++) {
                const double d = x[s * seg + i] - (s * seg + i ? x[s * seg + i - 1] : 0.0);
                e[s] += d * d;
            }
            if (s > 0 && e[s] > 12.0 * (past / s) + 2e-4 * seg) shortF[t] = 1;
            past += e[s];
        }
    }

    // FFT cost of one block of each kind (counted once, scaled below)
    Mdct bigM(n), smallM(L.ns);
    std::vector<double> tmpIn(2 * n, 0.0), tmpOut(n);
    bigM.forward(tmpIn.data(), tmpOut.data());
    smallM.forward(tmpIn.data(), tmpOut.data());
    const long long longCost = bigM.fft.butterflies, shortCost = 4 * smallM.fft.butterflies;

    LappedTransform lt(n);
    std::vector<std::vector<Packet>> groups(G);
    std::vector<double> spec((size_t)C * 2 * n), recon((size_t)C * 2 * n), res((size_t)C * 2 * n);
    for (int g = 0; g < G; g++) {
        GroupParams gp;
        for (int blk = 0; blk < 2; blk++) {
            const int t = 2 * g + blk;
            const bool s = shortF[t], l = t > 0 && shortF[t - 1], r = shortF[t + 1];
            gp.shortF[blk] = s;
            for (int c = 0; c < C; c++) lt.forward(&buf[c][(size_t)t * n], s, l, r, &spec[((size_t)c * 2 + blk) * n]);
            stats_.fftButterflies += C * (s ? shortCost : longCost);
        }
        // band energies over the group, 3 dB steps, delta limited to +-10
        for (int c = 0; c < C; c++) {
            for (int b = 0; b < L.nb; b++) {
                double sum = 0;
                for (int blk = 0; blk < 2; blk++)
                    for (int i = edge[b]; i < edge[b + 1]; i++) {
                        const double v = spec[((size_t)c * 2 + blk) * n + i];
                        sum += v * v;
                    }
                const double rms = std::sqrt(sum / (2.0 * (edge[b + 1] - edge[b])));
                int e = (int)std::lround(2.0 * std::log2(rms + 1e-9)) + 36;
                e = std::max(0, std::min(40, e));
                if (b > 0) e = std::max(gp.energy[c][b - 1] - 10, std::min(gp.energy[c][b - 1] + 10, e));
                gp.energy[c][b] = e;
            }
        }
        std::fill(recon.begin(), recon.end(), 0.0);
        res = spec;
        groups[g].resize(L.pi.numLayers);
        for (int k = 0; k < L.pi.numLayers; k++) {
            const int chmin = (k == 1 && C == 2) ? 1 : 0, chmax = k == 0 ? 1 : C, hi = L.pi.layerHiBand[k], budget = L.pi.layerBytes[k];
            gp.qv[k].assign((size_t)C * 2 * n, 0);
            if (k == 1 && C == 2) {  // adaptive M/S prediction from the layer-0 M reconstruction
                const int hb0 = L.pi.layerHiBand[0];
                for (int b = 0; b < hb0; b++) {
                    double sm = 0, mm = 0;
                    for (int blk = 0; blk < 2; blk++)
                        for (int i = edge[b]; i < edge[b + 1]; i++) {
                            const double m0 = recon[(size_t)blk * n + i];
                            sm += spec[((size_t)1 * 2 + blk) * n + i] * m0;
                            mm += m0 * m0;
                        }
                    gp.alpha[b] = mm > 0 ? std::max(-8, std::min(8, (int)std::lround(8.0 * sm / mm))) : 0;
                }
                for (int j = 0; hb0 + j * kCueGroup < L.nb; j++) {  // above layer 0: a correlation cue (-4..4 = -1..1) per group of bands
                    double sm = 0, mm = 0, ss = 0;
                    for (int b = hb0 + j * kCueGroup; b < std::min(L.nb, hb0 + (j + 1) * kCueGroup); b++)
                        for (int blk = 0; blk < 2; blk++)
                            for (int i = edge[b]; i < edge[b + 1]; i++) {
                                const double m0 = spec[(size_t)blk * n + i], s0 = spec[((size_t)1 * 2 + blk) * n + i];
                                sm += s0 * m0; mm += m0 * m0; ss += s0 * s0;
                            }
                    gp.alpha[hb0 + j] = mm > 0 && ss > 0 ? std::max(-4, std::min(4, (int)std::lround(4.0 * sm / std::sqrt(mm * ss)))) : 0;
                }
                // the side information alone must fit the layer: give up detail until it does
                int fullE[kMaxBands];  // S energies as differences to M, steps limited to +-10
                for (int b = 0; b < L.nb; b++) {
                    int v = gp.energy[1][b] - gp.energy[0][b];
                    if (b > 0) v = std::max(fullE[b - 1] - 10, std::min(fullE[b - 1] + 10, v));
                    fullE[b] = v;
                }
                for (int b = 0; b < L.nb; b++) gp.energy[1][b] = gp.energy[0][b] + fullE[b];
                for (int lvl = 0; lvl < 4; lvl++) {
                    if (lvl >= 1) std::fill(gp.alpha, gp.alpha + kMaxBands, 0);
                    if (lvl >= 2) {  // smoother S energies: delta limited to +-2 (lvl 2) or none (lvl 3)
                        const int lim = lvl == 2 ? 2 : 0;
                        int v = fullE[0];
                        gp.energy[1][0] = gp.energy[0][0] + v;
                        for (int b = 1; b < L.nb; b++) {
                            v = std::max(v - lim, std::min(v + lim, fullE[b]));
                            gp.energy[1][b] = gp.energy[0][b] + v;
                        }
                    }
                    gp.q[1] = 63;
                    RangeEncoder re;
                    Io io;
                    io.e = &re;
                    codeLayer(io, L, 1, gp);
                    if ((int)re.finish().size() <= budget) break;
                }
                for (int b = 0; b < hb0; b++)
                    for (int blk = 0; blk < 2; blk++)
                        for (int i = edge[b]; i < edge[b + 1]; i++) {
                            const double pr = gp.alpha[b] / 8.0 * recon[(size_t)blk * n + i];
                            res[((size_t)1 * 2 + blk) * n + i] -= pr;
                            recon[((size_t)1 * 2 + blk) * n + i] += pr;
                        }
            }
            auto build = [&](int q) {
                const double step = stepOf(q);
                for (int c = chmin; c < chmax; c++)
                    for (int blk = 0; blk < 2; blk++) {
                        const size_t o = ((size_t)c * 2 + blk) * n;
                        for (int i = 0; i < edge[hi]; i++) {
                            const double rv = res[o + i];
                            const int m = (int)std::min(30000.0, std::fabs(rv) / step + kRound);
                            gp.qv[k][o + i] = rv < 0 ? -m : m;
                            stats_.quantised++;
                        }
                    }
                gp.q[k] = q;
                RangeEncoder re;
                Io io;
                io.e = &re;
                codeLayer(io, L, k, gp);
                stats_.rangeSymbols += re.symbols;
                stats_.searchPasses++;
                return re.finish();
            };
            int lo = 0, up = 63;
            while (lo < up) {
                const int mid = (lo + up) / 2;
                if ((int)build(mid).size() <= budget) up = mid; else lo = mid + 1;
            }
            Packet p = build(lo);
            if ((int)p.size() > budget) p.resize(budget);  // cannot happen: the coarsest step codes (almost) nothing
            p.resize(budget, 0);
            groups[g][k] = p;
            const double step = stepOf(lo);
            for (int c = chmin; c < chmax; c++)
                for (int blk = 0; blk < 2; blk++) {
                    const size_t o = ((size_t)c * 2 + blk) * n;
                    for (int i = 0; i < edge[hi]; i++) {
                        const double d = gp.qv[k][o + i] * step;
                        recon[o + i] += d;
                        res[o + i] -= d;
                    }
                }
        }
        stats_.groups++;
    }
    return groups;
}

// ---------------------------------------------------------------- decoder

struct Decoder::Impl {
    Layout L;
    int io = 0;
    LappedTransform lt;
    std::vector<Resampler> rs;
    std::vector<std::vector<double>> ola, pend, last;
    std::vector<double> y;
    bool havePending = false, pendShort = false, prevShort = false, skipFirst = true;
    long long emitted = 0, limit = -1;
    int lostRun = 0;
    uint32_t rng = 1;
    Impl(const Config& c, long long lim)
        : L(makeLayout(c)), io(c.ioRate), lt(L.n), ola(c.channels, std::vector<double>(L.n, 0.0)),
          pend(c.channels, std::vector<double>(L.n, 0.0)), last(c.channels, std::vector<double>(L.n, 0.0)), y(2 * L.n), limit(lim) {
        for (int i = 0; i < c.channels; i++) rs.emplace_back(c.internalRate, c.ioRate);
    }
    double noise() {  // uniform, unit rms
        rng = rng * 1664525u + 1013904223u;
        return ((rng >> 8) / 8388608.0 - 1.0) * 1.7320508;
    }
    void emit(std::vector<std::vector<double>>& chs, std::vector<float>& out) {
        const size_t cnt = chs[0].size();
        for (size_t i = 0; i < cnt; i++) {
            if (limit >= 0 && emitted >= limit) break;
            if (L.C == 1) {
                out.push_back((float)chs[0][i]);
            } else {
                out.push_back((float)((chs[0][i] + chs[1][i]) * kInvSqrt2));
                out.push_back((float)((chs[0][i] - chs[1][i]) * kInvSqrt2));
            }
            emitted++;
        }
    }
    void finalize(bool rightShort, std::vector<float>& out) {
        std::vector<std::vector<double>> region(L.C, std::vector<double>(L.n));
        for (int c = 0; c < L.C; c++) {
            lt.inverse(pend[c].data(), pendShort, prevShort, rightShort, y.data());
            for (int i = 0; i < L.n; i++) {
                region[c][i] = ola[c][i] + y[i];
                ola[c][i] = y[L.n + i];
            }
        }
        prevShort = pendShort;
        if (skipFirst) { skipFirst = false; return; }  // first half of block 0 covers the zero lead-in
        std::vector<std::vector<double>> res(L.C);
        for (int c = 0; c < L.C; c++) rs[c].process(region[c].data(), region[c].size(), res[c]);
        emit(res, out);
    }
    void push(const std::vector<std::vector<double>>& spec, bool isShort, std::vector<float>& out) {
        if (havePending) finalize(isShort, out);
        pend = spec;
        pendShort = isShort;
        havePending = true;
    }
};

Decoder::Decoder(const Config& c, long long numSamples) : p_(std::make_shared<Impl>(c, numSamples)), cfg_(c) {
    if (!configValid(c)) throw std::invalid_argument("kaalm: bad config");
    pi_ = profileInfo(c);
}

void Decoder::decodeGroup(const std::vector<Packet>& layers, std::vector<float>& out) {
    Impl& d = *p_;
    const Layout& L = d.L;
    const int n = L.n, C = L.C;
    const std::vector<int>& edge = *L.edge;
    // usable layers: 0 is needed; the stereo layer (1, stereo only) is optional; the others chain on each other
    std::vector<char> present(pi_.numLayers, 0);
    auto has = [&](int k) { return k < (int)layers.size() && !layers[k].empty(); };
    present[0] = has(0);
    for (int k = 1; k < pi_.numLayers && present[0]; k++) {
        const int dep = (k == 1 && C == 2) ? 0 : (k == 2 && C == 2) ? 0 : k - 1;
        present[k] = has(k) && present[dep];
    }
    const int cnt = present[0] ? pi_.numLayers : 0;
    if (cnt == 0) {  // concealment: previous spectrum with random signs, fading 3 dB per block
        d.lostRun++;
        const double fade = std::pow(0.7, d.lostRun);
        for (int blk = 0; blk < 2; blk++) {
            std::vector<std::vector<double>> spec(C, std::vector<double>(n));
            for (int c = 0; c < C; c++)
                for (int i = 0; i < n; i++) spec[c][i] = std::fabs(d.last[c][i]) * fade * (d.noise() > 0 ? 1.0 : -1.0) * 0.8;
            d.push(spec, false, out);
        }
        return;
    }
    d.lostRun = 0;
    GroupParams g;
    for (int k = 0; k < cnt; k++) {
        g.qv[k].assign((size_t)C * 2 * n, 0);
        if (!present[k]) continue;
        RangeDecoder rd(layers[k].data(), layers[k].size());
        Io io;
        io.d = &rd;
        codeLayer(io, L, k, g);
    }
    std::vector<std::vector<std::vector<double>>> spec(2, std::vector<std::vector<double>>(C, std::vector<double>(n, 0.0)));
    // M chain: layer 0, then the refinement layers (layer 1 only when mono) up to the first missing one
    std::vector<char> mUse(pi_.numLayers, 0), sUse(pi_.numLayers, 0);
    for (int k = 0; k < cnt; k++)
        if (present[k] && !(k == 1 && C == 2)) mUse[k] = 1;
    const bool haveS = C == 2 && present[1];
    if (haveS)
        for (int k = 1; k < cnt; k++) sUse[k] = present[k];
    std::vector<std::vector<double>> mUnit(2, std::vector<double>(n, 0.0));  // unit noise M was filled with, for S to correlate with
    for (int c = 0; c < C; c++) {
        if (c == 1 && !haveS) continue;  // stereo layer missing: output is mono
        const std::vector<char>& use = c == 0 ? mUse : sUse;
        for (int b = 0; b < L.nb; b++) {
            const int lo = edge[b], up = edge[b + 1];
            int lastLayer = -1;
            for (int k = 0; k < cnt; k++)
                if (use[k] && L.pi.layerHiBand[k] > b) lastLayer = k;
            for (int blk = 0; blk < 2; blk++) {
                if (c == 1 && b < L.pi.layerHiBand[0])  // prediction from the layer-0 M coefficients
                    for (int i = lo; i < up; i++)
                        spec[blk][1][i] += g.alpha[b] / 8.0 * spec[blk][0][i];  // from the final M, noise fill included
                for (int k = 0; k < cnt; k++) {
                    if (!use[k] || L.pi.layerHiBand[k] <= b) continue;
                    const double step = stepOf(g.q[k]);
                    for (int i = lo; i < up; i++) spec[blk][c][i] += g.qv[k][((size_t)c * 2 + blk) * n + i] * step;
                }
            }
            const double rms = energyRms(g.energy[c][b]), width = up - lo;
            // correlation of the S noise with the M noise: sent above layer 0, implied by the predictor below it
            double beta = 0;
            if (c == 1) {
                const int hb0 = L.pi.layerHiBand[0];
                if (b < hb0) beta = g.alpha[b] / 8.0 * energyRms(g.energy[0][b]) / rms;
                else beta = g.alpha[hb0 + (b - hb0) / kCueGroup] / 4.0;
                beta = std::max(-1.0, std::min(1.0, beta));
            }
            const double beta2 = std::sqrt(1.0 - beta * beta);
            auto fillNoise = [&](int blk, int i) {
                const double u = d.noise();
                if (c == 0) { mUnit[blk][i] = u; return u; }
                return beta * mUnit[blk][i] + beta2 * u;
            };
            if (lastLayer < 0) {  // high band: noise at the coded energy
                for (int blk = 0; blk < 2; blk++)
                    for (int i = lo; i < up; i++) spec[blk][c][i] = fillNoise(blk, i) * rms * noiseGain;
                continue;
            }
            double coded = 0;
            int zeros = 0;
            for (int blk = 0; blk < 2; blk++)
                for (int i = lo; i < up; i++) {
                    coded += spec[blk][c][i] * spec[blk][c][i];
                    zeros += spec[blk][c][i] == 0.0;
                }
            if (!zeros) continue;
            const double target = rms * rms * 2.0 * width;
            const double a = std::min(std::sqrt(std::max(0.0, target - coded) / zeros), 0.3 * stepOf(g.q[lastLayer]));
            for (int blk = 0; blk < 2; blk++)
                for (int i = lo; i < up; i++)
                    if (spec[blk][c][i] == 0.0) spec[blk][c][i] = fillNoise(blk, i) * a;
        }
    }
    for (int c = 0; c < C; c++) d.last[c] = spec[1][c];
    for (int blk = 0; blk < 2; blk++) d.push(spec[blk], g.shortF[blk] != 0, out);
}

void Decoder::finish(std::vector<float>& out) {
    Impl& d = *p_;
    if (d.havePending) {
        d.finalize(false, out);
        d.havePending = false;
    }
    std::vector<std::vector<double>> tail(d.L.C);
    for (int c = 0; c < d.L.C; c++) d.rs[c].flush(tail[c]);
    d.emit(tail, out);
}

}  // namespace kaalm
}  // namespace dect2
