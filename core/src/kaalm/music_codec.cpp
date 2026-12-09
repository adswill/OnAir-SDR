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
#include "dect2/kaalvoice/kaal_voice.h"

namespace dect2 {
namespace kaalm {
namespace {

const int kMaxBands = 48;
const double kInvSqrt2 = 0.70710678118654752440;

struct Layout {
    int n = 0, ns = 0, nb = 0, C = 1;
    bool lb = false;  // long-transform stream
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
    L.lb = c.longBlocks;
    L.edge = &bandEdgesFor(L.n);
    return L;
}

const double kGainAlpha = 0.5;   // fraction of the envelope contrast that is flattened (0 = gain control off)
const double kGainRatio = 30.0;  // a span is controlled when its loudest segment (or the next span's start) is this much above its quietest
const int kGainLook = 4;         // segments of the next span that count

double stepOf(int q) { return std::pow(2.0, q / 8.0 - 10.0); }  // 0.75 dB per step, q in 0..127
double energyRms(int e) { return std::pow(2.0, (e - 36) / 2.0); }

// Temporal gain control: before the transform the encoder divides a span by a smooth gain that is low in the quiet part before
// an attack, the decoder multiplies it back after the inverse transform, so the quantisation noise follows the signal envelope
// and the pre-echo drops. One flag per block span (adaptive, nearly free when unused), then kGainSeg attenuation steps.
const int kGainSeg = 8, kGainMax = 10;
void gainCurve(const int* gq, int n, double* out) {
    const int seg = n / kGainSeg;
    for (int i = 0; i < n; i++) {
        const double x = (i + 0.5) / seg - 0.5;
        int j = (int)std::floor(x);
        double f = x - j, q;
        if (j < 0) q = gq[0];
        else if (j >= kGainSeg - 1) q = gq[kGainSeg - 1];
        else q = gq[j] * (1 - f) + gq[j + 1] * f;
        out[i] = std::pow(2.0, -0.5 * q);
    }
}

struct GroupParams {
    int lng = 0;                    // long transform stream: this group is one block of hop 2n (even / odd bins in blocks 0 / 1)
    int shortF[2] = {0, 0};
    int gOn[2] = {0, 0};            // temporal gain control of the block's span (an attack in quiet material)
    int gq[2][kGainSeg] = {};       // per 1/kGainSeg of the span: attenuation in 3 dB steps (0 = none)
    int energy[2][kMaxBands] = {};
    int q[kMaxLayers] = {};
    int alpha[kMaxBands] = {};  // stereo layer: S ~ alpha/8 * (layer-0 M), per band below layer 0's top band
    int psMode = 0;             // stereo layer: parameter groups of 1 << psMode bands
    int dS[kMaxBands] = {};     // per group: S band energy minus M band energy (3 dB units)
    int aG[kMaxBands] = {};     // per group: prediction coefficient (alpha) for the bands below layer 0's top band
    std::vector<int> qv[kMaxLayers];  // [ch][blk][n] flattened
};

// Noise shaping: the quantiser step of band b is the layer step times (band level / mean level)^kShape, so loud bands carry
// more noise (a crude masking curve). Both sides derive it from the coded band energies: no side information.
const double kShape = 0.0;  // measured: 0.15-0.3 gave no gain on Bark-band SNR / spectral distance (speech lost 0.5-1 dB), so off
void bandWeights(const Layout& L, const GroupParams& g, int ch, double* w) {
    const int hb0 = std::max(1, L.pi.layerHiBand[0]);
    double ref = 0;
    for (int b = 0; b < hb0; b++) ref += (g.energy[ch][b] - 36) * 0.5;
    ref /= hb0;
    for (int b = 0; b < L.nb; b++) w[b] = std::max(0.5, std::min(3.0, std::pow(2.0, kShape * ((g.energy[ch][b] - 36) * 0.5 - ref))));
}
// The layer of channel ch that layer k refines (-1 = none): M: k-1 (stereo: layer 2 refines layer 0); S: k-1 from layer 2 on.
int prevLayer(int C, int ch, int k) {
    if (ch == 0) return k == 0 ? -1 : (C == 2 && k == 2) ? 0 : k - 1;
    return k <= 1 ? -1 : k - 1;
}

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

// Bands below hb0 (the base layer's range) carry their own energy; above it the envelope is coarser: one value per pair of bands.
// A base layer coding fewer than 12 bands (the narrowest tables) shares one value per group of four bands above its range.
int envGroup(int hb0) { return hb0 < 12 ? 4 : 2; }
void codeEnergies(Io& io, int nb, int hb0, int* en) {
    AdaptiveModel m[6];
    for (int i = 0; i < 6; i++) m[i] = AdaptiveModel(21, i < 3 ? 0.55 : 0.45, 10);
    en[0] = io.bits(en[0], 6);
    int ctx = 1;
    for (int b = 1; b < nb; b++) {
        const bool high = b >= hb0;
        if (high && ((b - hb0) % envGroup(hb0))) { en[b] = en[b - 1]; continue; }
        const int s = io.sym(m[ctx + (high ? 3 : 0)], en[b] - en[b - 1] + 10);
        en[b] = en[b - 1] + s - 10;
        ctx = s < 10 ? 0 : s == 10 ? 1 : 2;
    }
}

// Stereo parameters (the inter-channel level difference and prediction), one set per group of 1 << psMode bands, coded as
// deltas to the previous group; the S band energies follow from the M energies and the level difference.
const int kMaxPsMode = 4;
// rate-distortion rounding of the quantiser: threshold for 0 -> 1 by neighbourhood activity (none / some / busy), bias for higher levels
const double kRdoIso = 0.8, kRdoMid = 0.7, kRdoBusy = 0.6, kRdoOff = 0.4;
const double kEnvFill = 0.6;  // narrow base layers: fraction of the byte budget the band envelope may take
const double kPsFill = 0.7;  // fraction of the stereo layer the parameters may take before a coarser grouping is used
void expandStereo(const Layout& L, GroupParams& g) {
    const int hb0 = L.pi.layerHiBand[0];
    for (int b = 0; b < L.nb; b++) {
        const int gi = b >> g.psMode;
        g.energy[1][b] = std::max(0, std::min(40, g.energy[0][b] + g.dS[gi]));
        g.alpha[b] = b < hb0 ? g.aG[gi] : 0;
    }
}
void codeStereoParams(Io& io, const Layout& L, GroupParams& g) {
    const int hb0 = L.pi.layerHiBand[0];
    g.psMode = std::min(kMaxPsMode, io.bits(g.psMode, 3));
    const int ng = (L.nb + (1 << g.psMode) - 1) >> g.psMode;
    AdaptiveModel md(81, 0.6, 40), ma(33, 0.5, 16);
    int pd = 0, pa = 0;
    for (int gi = 0; gi < ng; gi++) {
        g.dS[gi] = pd + io.sym(md, g.dS[gi] - pd + 40) - 40;
        pd = g.dS[gi];
        if ((gi << g.psMode) < hb0) {
            g.aG[gi] = pa + io.sym(ma, g.aG[gi] - pa + 16) - 16;
            pa = g.aG[gi];
        } else {
            g.aG[gi] = 0;
        }
    }
    expandStereo(L, g);
}

// Context coding of the quantised coefficients. A coefficient's magnitude is coded with a model chosen by (a) the expected
// magnitude from the band energy and the layer step, (b) the magnitudes already coded around it: the two lower neighbours and,
// for the second block of the group, the three nearest bins of the first block. Priors are geometric with a mean that blends
// (a) and (b); the models adapt within the packet (packets stay independently decodable).
const int kE = 12;   // classes of the band-energy estimate (half octaves)
const int kN = 7;    // classes of the neighbourhood estimate
const int kMagSyms = 16;
const double kNbrMean[kN] = {0.05, 0.25, 0.6, 1.1, 1.9, 3.5, 7.0};

int nbrClass(int sum, int weight) {  // sum of weighted neighbour magnitudes over the total weight
    const double e = (double)sum / weight;
    return e < 0.1 ? 0 : e < 0.4 ? 1 : e < 0.8 ? 2 : e < 1.4 ? 3 : e < 2.5 ? 4 : e < 5.0 ? 5 : 6;
}

const std::vector<uint16_t>& magPrior(int cls, int nc, int set) {
    static const std::vector<std::vector<uint16_t>> table = [] {
        std::vector<std::vector<uint16_t>> t((size_t)2 * kE * kN);
        for (int s = 0; s < 2; s++)
            for (int e = 0; e < kE; e++)
                for (int n = 0; n < kN; n++) {
                    const double me = std::pow(2.0, (e - 8 + 0.5) / 2.0) * 0.8;
                    const double wn = s ? 0.5 : 0.4;
                    const double mu = std::max(0.02, (1.0 - wn) * me + wn * kNbrMean[n]);
                    const double r = std::max(0.03, std::min(0.92, mu / (1.0 + mu)));
                    std::vector<uint16_t>& f = t[((size_t)s * kE + e) * kN + n];
                    f.resize(kMagSyms);
                    for (int i = 0; i < kMagSyms; i++) f[i] = (uint16_t)(1 + (int)std::lround(512.0 * std::pow(r, i)));
                }
        return t;
    }();
    return table[((size_t)set * kE + cls) * kN + nc];
}

void codeCoefs(Io& io, const Layout& L, int k, const GroupParams& g, int ch, int* qv) {
    const std::vector<int>& edge = *L.edge;
    const int hi = L.pi.layerHiBand[k];
    double w[kMaxBands], eb[kMaxBands];  // eb: expected |coefficient| in units of the layer step, per band
    bandWeights(L, g, ch, w);
    const int pk = prevLayer(L.C, ch, k);
    const double step = stepOf(g.q[k]);
    for (int b = 0; b < hi; b++) {
        double rms = energyRms(g.energy[ch][b]);
        if (pk >= 0 && L.pi.layerHiBand[pk] > b) rms = std::min(rms, 0.29 * stepOf(g.q[pk]) * w[b]);
        eb[b] = rms / (step * w[b]);
    }
    std::vector<AdaptiveModel> mag((size_t)2 * kE * kN), nz((size_t)kE * 6), esc(1);
    const int n = L.n;
    for (int blk = 0; blk < 2; blk++) {
        int* v = qv + (size_t)blk * n;
        const int* v0 = qv;  // the group's first block
        int a = 0, b2 = 0, prev = 0;
        for (int band = 0; band < hi; band++) {
            const int lo = edge[band], up = edge[band + 1];
            const int cls = std::max(0, std::min(kE - 1, (int)std::floor(2.0 * std::log2(eb[band] + 1e-9)) + 8));
            int any = 0, any0 = 0;
            if (io.e)
                for (int i = lo; i < up; i++) any |= v[i] != 0;
            if (blk)
                for (int i = lo; i < up; i++) any0 |= v0[i] != 0;
            const int nzc = blk ? 2 + 2 * any0 + prev : prev;
            AdaptiveModel& mn = nz[(size_t)cls * 6 + nzc];
            if (mn.empty()) {
                const double m = std::pow(2.0, (cls - 8 + 0.5) / 2.0) * 0.8;
                const double pnz = std::min(0.97, std::max(0.03, 1.0 - std::exp(-4.0 * m)));  // ~4 coefficients per band at least
                const double q = std::min(0.97, std::max(0.03, prev ? std::min(0.97, pnz * 1.3) : pnz * 0.8));
                double qq = q;
                if (blk) qq = any0 ? std::min(0.97, q * 1.25) : q * 0.6;
                qq = std::min(0.97, std::max(0.03, qq));
                mn = qq >= 0.5 ? AdaptiveModel(2, (1 - qq) / qq, 1) : AdaptiveModel(2, qq / (1 - qq), 0);
            }
            any = io.sym(mn, any);
            prev = any;
            if (!any) {
                for (int i = lo; i < up; i++) v[i] = 0;
                a = b2 = 0;
                continue;
            }
            for (int i = lo; i < up; i++) {
                int nc;
                if (blk) {
                    const int p0 = std::min(15, std::abs(v0[i])), pl = i > 0 ? std::min(15, std::abs(v0[i - 1])) : p0,
                              pr = i + 1 < n ? std::min(15, std::abs(v0[i + 1])) : p0;
                    nc = nbrClass(2 * a + b2 + pl + 2 * p0 + pr, 7);
                } else {
                    nc = nbrClass(2 * a + b2, 3);
                }
                AdaptiveModel& mm = mag[((size_t)blk * kE + cls) * kN + nc];
                if (mm.empty()) mm = AdaptiveModel(magPrior(cls, nc, blk).data(), kMagSyms);
                int m = std::abs(v[i]);
                const int sy = io.sym(mm, std::min(m, 15));
                if (sy == 15) {  // escape: Elias-gamma style, length from an adaptive model then the low bits
                    int u = m - 15 + 1, len = 0;
                    if (io.e)
                        while ((u >> (len + 1)) != 0) len++;
                    if (esc[0].empty()) esc[0] = AdaptiveModel(15, 0.55, 0);
                    len = io.sym(esc[0], len);
                    const int low = io.bits(io.e ? (u & ((1 << len) - 1)) : 0, len);
                    u = (1 << len) | low;
                    m = 15 + u - 1;
                } else {
                    m = sy;
                }
                int val = m;
                if (m) {
                    const int neg = io.bits(v[i] < 0 ? 1 : 0, 1);
                    if (neg) val = -m;
                }
                v[i] = val;
                b2 = a;
                a = std::min(m, 15);
            }
        }
        for (int i = edge[hi]; i < n; i++) v[i] = 0;
    }
}

void codeLayer(Io& io, const Layout& L, int k, GroupParams& g) {
    if (k == 0) {
        if (L.lb) g.lng = io.bits(g.lng, 1);
        if (!g.lng) {
            g.shortF[0] = io.bits(g.shortF[0], 1);
            g.shortF[1] = io.bits(g.shortF[1], 1);
        }
        AdaptiveModel mOn(2, 0.04, 0), mFirst(kGainMax + 1, 0.8, 0), mDelta(2 * kGainMax + 1, 0.45, kGainMax);
        for (int blk = 0; blk < 2; blk++) {
            g.gOn[blk] = io.sym(mOn, g.gOn[blk]);
            if (!g.gOn[blk]) continue;
            g.gq[blk][0] = io.sym(mFirst, g.gq[blk][0]);
            for (int j = 1; j < kGainSeg; j++) g.gq[blk][j] = g.gq[blk][j - 1] + io.sym(mDelta, g.gq[blk][j] - g.gq[blk][j - 1] + kGainMax) - kGainMax;
        }
        codeEnergies(io, L.nb, L.pi.layerHiBand[0], g.energy[0]);
    } else if (k == 1 && L.C == 2) {  // the stereo layer: S energies, M/S prediction, S residual only
        codeStereoParams(io, L, g);
    }
    g.q[k] = io.bits(g.q[k], 7);
    const int chmin = (k == 1 && L.C == 2) ? 1 : 0, chmax = k == 0 ? 1 : L.C;
    for (int ch = chmin; ch < chmax; ch++) codeCoefs(io, L, k, g, ch, g.qv[k].data() + (size_t)ch * 2 * L.n);
}

}  // namespace


// ---------------------------------------------------------------- voice core (table 9)

namespace {
kaalvoice::Config voiceConfig(const Config& c) {
    kaalvoice::Config k;
    k.sampleRate = 8000;
    k.frameMs = 40;
    k.profile = kaalvoice::Profile::K3_2;
    k.payloadBits = c.layerBytesOverride[0] * 8;  // the frame fills the layer exactly
    k.dtx = false;
    k.inBandType = false;
    return k;
}
const int kVoiceFrame = 320;  // 40 ms at 8 kHz
}  // namespace

// ---------------------------------------------------------------- encoder

Encoder::Encoder(const Config& c) : cfg_(c) {
    if (!configValid(c)) throw std::invalid_argument("kaalm: bad config");
    pi_ = profileInfo(c);
}

std::vector<std::vector<Packet>> Encoder::encode(const std::vector<float>& pcm) {
    if (cfg_.voiceCore) {  // mono mix at 8 kHz -> one voice frame per group; trailing zero frames cover the decoder delay
        const int C = cfg_.channels;
        const size_t frames = pcm.size() / C;
        std::vector<double> in(frames), x;
        for (size_t i = 0; i < frames; i++) {
            double v = 0;
            for (int c = 0; c < C; c++) v += pcm[i * C + c];
            in[i] = v / C;
        }
        Resampler r(cfg_.ioRate, 8000);
        r.process(in.data(), in.size(), x);
        r.flush(x);
        kaalvoice::Encoder enc(voiceConfig(cfg_));
        const size_t G = (x.size() + enc.info().delaySamples + kVoiceFrame - 1) / kVoiceFrame;
        x.resize(G * kVoiceFrame, 0.0);
        std::vector<int16_t> s(x.size());
        for (size_t i = 0; i < x.size(); i++) s[i] = (int16_t)std::lround(std::max(-32768.0, std::min(32767.0, x[i] * 32768.0)));
        std::vector<std::vector<Packet>> groups(G);
        std::vector<uint8_t> f;
        for (size_t g = 0; g < G; g++) {
            enc.encode(&s[g * kVoiceFrame], f);
            f.resize(pi_.layerBytes[0], 0);
            groups[g].push_back(f);
        }
        stats_ = EncodeStats();
        stats_.groups = (long long)G;
        return groups;
    }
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

    // temporal gain control: per span, from the first-difference energy of M in kGainSeg segments (this span and the start of the next)
    std::vector<char> gOn(B + 2, 0);
    std::vector<int> gQ((size_t)(B + 2) * kGainSeg, 0);
    if (kGainAlpha > 0 && n >= 480) {  // off for the 8 / 6 kHz cores: the eight attenuation steps would take most of a 10-20 byte base layer
        const int seg = n / kGainSeg;
        const size_t NS = (size_t)(B + 2) * kGainSeg;
        std::vector<double> ed(NS);
        const double floorE = 2e-4 * seg;
        for (size_t j = 0; j < NS; j++) {
            double e = 0;
            for (int i = 0; i < seg; i++) {
                const size_t k = j * seg + i;
                const double d = buf[0][k] - (k ? buf[0][k - 1] : 0.0);
                e += d * d;
            }
            ed[j] = std::max(e, floorE);
        }
        for (int t = 0; t < B; t++) {
            double mx = 0, mn = 1e30;
            for (int j = 0; j < kGainSeg; j++) { mx = std::max(mx, ed[(size_t)t * kGainSeg + j]); mn = std::min(mn, ed[(size_t)t * kGainSeg + j]); }
            double ref = mx;
            for (int j = kGainSeg; j < kGainSeg + kGainLook && (size_t)t * kGainSeg + j < NS; j++) ref = std::max(ref, ed[(size_t)t * kGainSeg + j]);
            if (ref < kGainRatio * mn) continue;
            gOn[t] = 1;
            for (int j = 0; j < kGainSeg; j++)
                gQ[(size_t)t * kGainSeg + j] = std::max(0, std::min(kGainMax, (int)std::lround(-kGainAlpha * std::log2(ed[(size_t)t * kGainSeg + j] / ref))));
        }
        std::vector<double> cv(n);
        for (int t = 0; t < B; t++) {
            if (!gOn[t]) continue;
            gainCurve(&gQ[(size_t)t * kGainSeg], n, cv.data());
            for (int c = 0; c < C; c++)
                for (int i = 0; i < n; i++) buf[c][(size_t)t * n + i] /= cv[i];
        }
    }

    // FFT cost of one block of each kind (counted once, scaled below)
    Mdct bigM(n), smallM(L.ns);
    std::vector<double> tmpIn(2 * n, 0.0), tmpOut(n);
    bigM.forward(tmpIn.data(), tmpOut.data());
    smallM.forward(tmpIn.data(), tmpOut.data());
    const long long longCost = bigM.fft.butterflies, shortCost = 4 * smallM.fft.butterflies;

    LappedTransform lt(n);
    LongBlock lbk(n);
    std::vector<std::vector<Packet>> groups(G);
    std::vector<double> spec((size_t)C * 2 * n), recon((size_t)C * 2 * n), res((size_t)C * 2 * n);
    for (int g = 0; g < G; g++) {
        GroupParams gp;
        // long transform: a quiet group (no attack in it or beside it, no gain-controlled span) is one block of hop 2n
        const int t0 = 2 * g;
        const bool useLong = L.lb && !(t0 > 0 && shortF[t0 - 1]) && !shortF[t0] && !shortF[t0 + 1] && !shortF[t0 + 2] && !gOn[t0] && !gOn[t0 + 1];
        gp.lng = useLong;
        for (int blk = 0; blk < 2; blk++) {
            const int t = t0 + blk;
            const bool s = shortF[t] && !useLong, l = t > 0 && shortF[t - 1], r = shortF[t + 1];
            gp.shortF[blk] = s;
            gp.gOn[blk] = gOn[t];
            std::copy(&gQ[(size_t)t * kGainSeg], &gQ[(size_t)t * kGainSeg] + kGainSeg, gp.gq[blk]);
            if (!useLong) {
                for (int c = 0; c < C; c++) lt.forward(&buf[c][(size_t)t * n], s, l, r, &spec[((size_t)c * 2 + blk) * n]);
                stats_.fftButterflies += C * (s ? shortCost : longCost);
            }
        }
        if (useLong) {
            std::vector<double> in(4 * n), x2(2 * n);
            for (int c = 0; c < C; c++) {
                for (int i = 0; i < 4 * n; i++) {
                    const long long p = (long long)t0 * n - n / 2 + i;
                    in[i] = p >= 0 ? buf[c][(size_t)p] : 0.0;
                }
                lbk.forward(in.data(), x2.data());
                for (int i = 0; i < n; i++) {
                    spec[((size_t)c * 2 + 0) * n + i] = x2[2 * i];
                    spec[((size_t)c * 2 + 1) * n + i] = x2[2 * i + 1];
                }
                stats_.fftButterflies += 2 * longCost;
            }
        }
        // band energies over the group, 3 dB steps, delta between neighbouring bands limited to +-maxDelta (10 unless the base layer is
        // too small to carry the envelope: see the fit below)
        auto measureEnergies = [&](int maxDelta) {
            for (int c = 0; c < C; c++) {
                const int hb0 = L.pi.layerHiBand[0], md = c == 0 ? maxDelta : 10;
                for (int b = 0; b < L.nb; b++) {
                    if (b > hb0 && ((b - hb0) % envGroup(hb0))) { gp.energy[c][b] = gp.energy[c][b - 1]; continue; }
                    const int bEnd = b >= hb0 ? std::min(L.nb, b + envGroup(hb0)) : b + 1;  // a group above the base range
                    double sum = 0;
                    for (int blk = 0; blk < 2; blk++)
                        for (int i = edge[b]; i < edge[bEnd]; i++) {
                            const double v = spec[((size_t)c * 2 + blk) * n + i];
                            sum += v * v;
                        }
                    const double rms = std::sqrt(sum / (2.0 * (edge[bEnd] - edge[b])));
                    int e = (int)std::lround(2.0 * std::log2(rms + 1e-9)) + 36;
                    e = std::max(0, std::min(40, e));
                    if (b > 0) e = std::max(gp.energy[c][b - 1] - md, std::min(gp.energy[c][b - 1] + md, e));
                    gp.energy[c][b] = e;
                }
            }
        };
        measureEnergies(10);
        std::fill(recon.begin(), recon.end(), 0.0);
        res = spec;
        groups[g].resize(L.pi.numLayers);
        for (int k = 0; k < L.pi.numLayers; k++) {
            const int chmin = (k == 1 && C == 2) ? 1 : 0, chmax = k == 0 ? 1 : C, hi = L.pi.layerHiBand[k], budget = L.pi.layerBytes[k];
            gp.qv[k].assign((size_t)C * 2 * n, 0);
            if (k == 1 && C == 2) {  // stereo parameters: the finest grouping whose side information leaves room for S coefficients
                const int hb0 = L.pi.layerHiBand[0];
                int trueE[kMaxBands];
                std::copy(gp.energy[1], gp.energy[1] + kMaxBands, trueE);
                for (int mode = 0; mode <= kMaxPsMode; mode++) {
                    gp.psMode = mode;
                    const int w = 1 << mode, ng = (L.nb + w - 1) / w;
                    for (int gi = 0; gi < ng; gi++) {
                        double dsum = 0, wsum = 0, sm = 0, mm = 0;
                        for (int b = gi * w; b < std::min(L.nb, (gi + 1) * w); b++) {
                            const double wd = edge[b + 1] - edge[b];
                            dsum += wd * (trueE[b] - gp.energy[0][b]);
                            wsum += wd;
                            if (b < hb0)
                                for (int blk = 0; blk < 2; blk++)
                                    for (int i = edge[b]; i < edge[b + 1]; i++) {
                                        const double m0 = recon[(size_t)blk * n + i];
                                        sm += spec[((size_t)1 * 2 + blk) * n + i] * m0;
                                        mm += m0 * m0;
                                    }
                        }
                        gp.dS[gi] = std::max(-20, std::min(20, (int)std::lround(dsum / wsum)));
                        gp.aG[gi] = (gi * w < hb0 && mm > 0) ? std::max(-8, std::min(8, (int)std::lround(8.0 * sm / mm))) : 0;
                    }
                    expandStereo(L, gp);
                    gp.q[1] = 127;
                    RangeEncoder re;
                    Io io;
                    io.e = &re;
                    codeLayer(io, L, 1, gp);
                    if ((int)re.finish().size() <= budget * kPsFill) break;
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
                for (int c = chmin; c < chmax; c++) {
                    double w[kMaxBands];
                    bandWeights(L, gp, c, w);
                    for (int b = 0; b < hi; b++)
                        for (int blk = 0; blk < 2; blk++) {
                            const size_t o = ((size_t)c * 2 + blk) * n;
                            for (int i = edge[b]; i < edge[b + 1]; i++) {
                                const double rv = res[o + i];
                                const double x = std::fabs(rv) / (step * w[b]);
                                // rate-distortion rounding: the 0 -> 1 threshold rises where the coder sees a quiet neighbourhood (a lone +-1 costs
                                // many bits there), the higher levels round with a small bias towards the cheaper value
                                const int* q = &gp.qv[k][o];
                                const int nb = (i > 0 ? std::abs(q[i - 1]) : 0) + (i > 1 ? std::abs(q[i - 2]) : 0) + (blk ? std::abs(gp.qv[k][o - n + i]) + (i > 0 ? std::abs(gp.qv[k][o - n + i - 1]) : 0) : 0);
                                const double t1 = nb == 0 ? kRdoIso : nb < 3 ? kRdoMid : kRdoBusy;
                                int m = x < t1 ? 0 : (int)std::min(30000.0, std::max(1.0, x + kRdoOff));
                                gp.qv[k][o + i] = rv < 0 ? -m : m;
                                stats_.quantised++;
                            }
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
            if (k == 0) {
                // The envelope must leave room for coefficients: a narrow base layer (the 8 / 6 kHz cores) takes at most kEnvFill of its
                // budget at the coarsest step (no coefficients), else the neighbour-band deltas are limited further (the decoder just
                // reads whatever deltas arrive, so nothing is signalled). Wider base layers only need the packet to fit.
                const double lim = L.n < 480 ? kEnvFill * budget : budget;
                for (int md : {10, 6, 4, 3, 2, 1, 0}) {
                    measureEnergies(md);
                    if ((int)build(127).size() <= lim) break;
                }
            }
            int lo = 0, up = 127;
            while (lo < up) {
                const int mid = (lo + up) / 2;
                if ((int)build(mid).size() <= budget) up = mid; else lo = mid + 1;
            }
            Packet p = build(lo);
            if ((int)p.size() > budget) p.resize(budget);  // only a budget the base layer cannot meet at all
            p.resize(budget, 0);
            groups[g][k] = p;
            const double step = stepOf(lo);
            for (int c = chmin; c < chmax; c++) {
                double w[kMaxBands];
                bandWeights(L, gp, c, w);
                for (int b = 0; b < hi; b++)
                    for (int blk = 0; blk < 2; blk++) {
                        const size_t o = ((size_t)c * 2 + blk) * n;
                        for (int i = edge[b]; i < edge[b + 1]; i++) {
                            const double d = gp.qv[k][o + i] * step * w[b];
                            recon[o + i] += d;
                            res[o + i] -= d;
                        }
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
    LongBlock lbk;
    std::vector<Resampler> rs;
    std::vector<std::vector<double>> ola, pend, last;
    std::vector<double> y;
    bool pendGainOn = false;
    int pendGq[kGainSeg] = {};
    bool havePending = false, pendShort = false, prevShort = false, skipFirst = true;
    long long emitted = 0, limit = -1;
    std::unique_ptr<kaalvoice::Decoder> voice;  // table 9
    int voiceSkip = 0;                          // samples of codec delay still to drop (8 kHz)
    int lostRun = 0;
    uint32_t rng = 1;
    Impl(const Config& c, long long lim)
        : L(makeLayout(c)), io(c.ioRate), lt(L.n), lbk(L.n), ola(c.channels, std::vector<double>(L.n, 0.0)),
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
        emitRegion(region, pendGainOn, pendGq, out);
    }
    // gain control undone on a block span, then to the output rate
    void emitRegion(std::vector<std::vector<double>>& region, bool gainOn, const int* gq, std::vector<float>& out) {
        if (gainOn) {
            std::vector<double> cv(L.n);
            gainCurve(gq, L.n, cv.data());
            for (int c = 0; c < L.C; c++)
                for (int i = 0; i < L.n; i++) region[c][i] *= cv[i];
        }
        if (skipFirst) { skipFirst = false; return; }  // first half of block 0 covers the zero lead-in
        std::vector<std::vector<double>> res(L.C);
        for (int c = 0; c < L.C; c++) rs[c].process(region[c].data(), region[c].size(), res[c]);
        emit(res, out);
    }
    // a long group: both of its block regions are final at once; its falling slope waits in ola for the next block
    void pushLong(const std::vector<std::vector<std::vector<double>>>& spec, const int* gOn, const int (*gq)[kGainSeg], std::vector<float>& out) {
        if (havePending) { finalize(false, out); havePending = false; }
        const int n = L.n;
        std::vector<std::vector<double>> r0(L.C, std::vector<double>(n)), r1(L.C, std::vector<double>(n));
        std::vector<double> x(2 * n), yl(4 * n);
        for (int c = 0; c < L.C; c++) {
            for (int i = 0; i < n; i++) { x[2 * i] = spec[0][c][i]; x[2 * i + 1] = spec[1][c][i]; }
            lbk.inverse(x.data(), yl.data());
            for (int i = 0; i < n; i++) {
                r0[c][i] = ola[c][i] + yl[n / 2 + i];
                r1[c][i] = yl[3 * n / 2 + i];
                ola[c][i] = yl[5 * n / 2 + i];
            }
        }
        prevShort = false;
        emitRegion(r0, gOn[0] != 0, gq[0], out);
        emitRegion(r1, gOn[1] != 0, gq[1], out);
    }
    void push(const std::vector<std::vector<double>>& spec, bool isShort, std::vector<float>& out, const int* gq = nullptr) {
        if (havePending) finalize(isShort, out);
        pendGainOn = gq != nullptr;
        if (gq) std::copy(gq, gq + kGainSeg, pendGq);
        pend = spec;
        pendShort = isShort;
        havePending = true;
    }
};

Decoder::Decoder(const Config& c, long long numSamples) : p_(std::make_shared<Impl>(c, numSamples)), cfg_(c) {
    if (!configValid(c)) throw std::invalid_argument("kaalm: bad config");
    pi_ = profileInfo(c);
    if (c.voiceCore) {
        p_->voice = std::make_unique<kaalvoice::Decoder>(voiceConfig(c));
        p_->voiceSkip = p_->voice->info().delaySamples;
    }
}

namespace {
// resampled mono frame -> the output channels (a stereo config repeats it on both channels)
void emitVoice(std::vector<double>& y, int C, std::vector<std::vector<double>>& res) {
    res.assign(C, std::vector<double>());
    if (C == 2) {
        for (double& v : y) v *= 1.4142135623730951;
        res[1].assign(y.size(), 0.0);
    }
    res[0].swap(y);
}
}  // namespace

void Decoder::decodeGroup(const std::vector<Packet>& layers, std::vector<float>& out) {
    Impl& d = *p_;
    if (d.voice) {
        std::vector<int16_t> pcm(kVoiceFrame);
        if (layers.empty() || layers[0].empty()) d.voice->erasure(pcm.data());
        else d.voice->decode(kaalvoice::FrameType::Speech, layers[0].data(), layers[0].size(), pcm.data());
        std::vector<double> x;
        for (int i = d.voiceSkip; i < kVoiceFrame; i++) x.push_back(pcm[i] / 32768.0);
        d.voiceSkip = std::max(0, d.voiceSkip - kVoiceFrame);
        std::vector<double> y;
        d.rs[0].process(x.data(), x.size(), y);
        std::vector<std::vector<double>> res;
        emitVoice(y, d.L.C, res);
        d.emit(res, out);
        return;
    }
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
    for (int c = 0; c < C; c++) {
        if (c == 1 && !haveS) continue;  // stereo layer missing: output is mono
        const std::vector<char>& use = c == 0 ? mUse : sUse;
        double wt[kMaxBands];
        bandWeights(L, g, c, wt);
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
                    const double step = stepOf(g.q[k]) * wt[b];
                    for (int i = lo; i < up; i++) spec[blk][c][i] += g.qv[k][((size_t)c * 2 + blk) * n + i] * step;
                }
            }
            const double rms = energyRms(g.energy[c][b]), width = up - lo;
            if (lastLayer < 0) {  // above the coded range: band replication, the lower spectrum copied up at the coded envelope
                int topBand = 0;
                for (int k = 0; k < cnt; k++)
                    if (use[k]) topBand = std::max(topBand, L.pi.layerHiBand[k]);
                const int T = edge[topBand], S0 = std::max(8, T / 3), span = T - S0;
                for (int blk = 0; blk < 2; blk++) {
                    double sp = 0;
                    if (span > 0)
                        for (int i = lo; i < up; i++) { const double v = spec[blk][c][S0 + (i - T) % span]; sp += v * v; }
                    const double srcRms = std::sqrt(sp / width);
                    const bool patch = span > 0 && srcRms > 1e-7;
                    const double ga = patch ? patchGain * rms / srcRms : 0.0, gn = patch ? patchNoise * rms : noiseGain * rms;
                    for (int i = lo; i < up; i++) spec[blk][c][i] = (patch ? ga * spec[blk][c][S0 + (i - T) % span] : 0.0) + d.noise() * gn;
                }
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
            const double a = std::min(std::sqrt(std::max(0.0, target - coded) / zeros), 0.3 * stepOf(g.q[lastLayer]) * wt[b]);
            for (int blk = 0; blk < 2; blk++)
                for (int i = lo; i < up; i++)
                    if (spec[blk][c][i] == 0.0) spec[blk][c][i] = d.noise() * a;
        }
    }
    for (int c = 0; c < C; c++) d.last[c] = spec[1][c];
    if (g.lng) { d.pushLong(spec, g.gOn, g.gq, out); return; }
    for (int blk = 0; blk < 2; blk++) d.push(spec[blk], g.shortF[blk] != 0, out, g.gOn[blk] ? g.gq[blk] : nullptr);
}

void Decoder::finish(std::vector<float>& out) {
    Impl& d = *p_;
    if (d.voice) {
        std::vector<double> y;
        d.rs[0].flush(y);
        std::vector<std::vector<double>> res;
        emitVoice(y, d.L.C, res);
        d.emit(res, out);
        return;
    }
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
