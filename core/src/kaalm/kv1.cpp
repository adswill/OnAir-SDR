// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/kaalm/kv1.h"

#include "dect2/kaalm/kv1_dsp.h"
#include "kv1_tables.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace dect2::kaalm {
namespace {
using namespace kv1;
const double kPi = 3.14159265358979323846;

struct Layout { int nl, dpBits, dgBits, lsfBits[3], bytes; };
const Layout& layoutOf(Kv1Rate r) {
    static const Layout L[3] = {{1, 3, 3, {7, 7, 6}, 5}, {1, 4, 4, {9, 9, 8}, 6}, {2, 5, 5, {9, 9, 9}, 10}};
    return L[(int)r];
}
const int kPartStart[3] = {0, 3, 6}, kPartDim[3] = {3, 3, 4};
const float kCutHz[4] = {0.f, 1000.f, 2400.f, 4000.f};
const float kBandLo[3] = {0.f, 1000.f, 2400.f}, kBandHi[3] = {1000.f, 2400.f, 4000.f};

struct BitW {
    uint8_t* b; int pos = 0;
    void put(unsigned v, int n) { for (int i = n - 1; i >= 0; i--, pos++) { if ((v >> i) & 1u) b[pos >> 3] |= (uint8_t)(0x80u >> (pos & 7)); } }
};
struct BitR {
    const uint8_t* b; int pos = 0;
    unsigned get(int n) { unsigned v = 0; for (int i = 0; i < n; i++, pos++) v = (v << 1) | ((b[pos >> 3] >> (7 - (pos & 7))) & 1u); return v; }
};

struct Params {
    int cut[2] = {0, 0};
    float f0[2] = {120.f, 120.f}, g[2] = {-10.f, -10.f};
    float lsf[2][kOrder];
    Params() { for (int s = 0; s < 2; s++) for (int i = 0; i < kOrder; i++) lsf[s][i] = (float)(kPi * (i + 1) / (kOrder + 1)); }
};

inline float f0Of(int idx) { return 50.f * std::exp2(idx * 3.f / 128.f); }
inline float dbOfGain(int gi) { return gi ? 10.f + 2.5f * (gi - 1) : -10.f; }
inline float dgStep(int bits) { return bits >= 5 ? 2.5f : bits == 4 ? 3.5f : 5.f; }

struct Biquad {
    float b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1 = 0, z2 = 0;
    void lp(double fc, double q) { des(fc, q, false); }
    void hp(double fc, double q) { des(fc, q, true); }
    void des(double fc, double q, bool high) {
        const double w = 2 * kPi * fc / 8000.0, c = std::cos(w), al = std::sin(w) / (2 * q), a0 = 1 + al;
        const double k = high ? (1 + c) / 2 : (1 - c) / 2;
        b0 = (float)(k / a0); b1 = (float)((high ? -(1 + c) : (1 - c)) / a0); b2 = b0; a1 = (float)(-2 * c / a0); a2 = (float)((1 - al) / a0);
    }
    float run(float x) { const float y = b0 * x + z1; z1 = b1 * x - a1 * y + z2; z2 = b2 * x - a2 * y; return y; }
    void clear() { z1 = z2 = 0; }
};
// three bands 0-1 kHz, 1-2.4 kHz, 2.4-4 kHz: two 2nd-order sections each
struct Bands {
    Biquad s[3][2];
    Bands() {
        s[0][0].lp(1000, 0.5412); s[0][1].lp(1000, 1.3066);
        s[1][0].hp(1000, 0.7071); s[1][1].lp(2400, 0.7071);
        s[2][0].hp(2400, 0.5412); s[2][1].hp(2400, 1.3066);
    }
    float run(int b, float x) { return s[b][1].run(s[b][0].run(x)); }
    void clear() { for (auto& a : s) for (auto& q : a) q.clear(); }
};

float nccfAt(const float* s, int end, int n, int lag) {
    double num = 0, e0 = 0, el = 0;
    for (int i = end - n; i < end; i++) { num += (double)s[i] * s[i - lag]; e0 += (double)s[i] * s[i]; el += (double)s[i - lag] * s[i - lag]; }
    return (float)(num / std::sqrt(e0 * el + 1e-3));
}

}  // namespace

int kv1FrameBytes(Kv1Rate r) { return layoutOf(r).bytes; }

// ---------------------------------------------------------------- encoder
struct Kv1Encoder::Impl {
    static const int H = 1024, N = 192;
    Kv1Rate rate; const Layout& L;
    float xs[H], xb[3][H];
    float hpx = 0, hpy = 0;
    Bands bands;
    float lastLsf[kOrder];
    explicit Impl(Kv1Rate r) : rate(r), L(layoutOf(r)) { reset(); }
    void reset() {
        std::memset(xs, 0, sizeof xs); std::memset(xb, 0, sizeof xb); hpx = hpy = 0; bands.clear();
        for (int i = 0; i < kOrder; i++) lastLsf[i] = (float)(kPi * (i + 1) / (kOrder + 1));
    }
    struct Win { float lsf[kOrder], g, f0; int cut; };
    Win analyse(int e) {
        Win w;
        float a[kOrder + 1];
        const float* x = xs + e - 256;
        lpcFromFrame(x, 256, a);
        if (lpcToLsf(a, w.lsf)) std::memcpy(lastLsf, w.lsf, sizeof lastLsf); else std::memcpy(w.lsf, lastLsf, sizeof lastLsf);
        double sw = 0, se = 0;
        for (int i = 0; i < 256; i++) { const double h = 0.54 - 0.46 * std::cos(2 * kPi * i / 255.0); sw += h; se += h * x[i] * x[i]; }
        w.g = 10.f * (float)std::log10(se / sw + 1e-6);
        // pitch on the LPC residual
        float r[H] = {0};
        for (int i = e - N - 160; i < e; i++) { double v = 0; for (int j = 0; j <= kOrder; j++) v += (double)a[j] * xs[i - j]; r[i] = (float)v; }
        float nc[170] = {0};
        int best = 20;
        for (int l = 18; l <= 160; l++) { nc[l] = nccfAt(r, e, N, l); }
        for (int l = 19; l < 160; l++) if (nc[l] >= nc[l - 1] && nc[l] >= nc[l + 1] && nc[l] > nc[best]) best = l;
        for (int d = 4; d >= 2; d--) {
            const int c = (int)std::lround((double)best / d);
            if (c < 19) continue;
            int m = c;
            for (int l = c - 2; l <= c + 2; l++) if (l >= 19 && l < 160 && nc[l] > nc[m]) m = l;
            if (nc[m] > 0.85f * nc[best] && nc[m] > 0.3f) { best = m; break; }
        }
        double lag = best;
        if (best > 18 && best < 160) {
            const double ym = nc[best - 1], y0 = nc[best], yp = nc[best + 1], den = ym - 2 * y0 + yp;
            if (den < 0) lag += std::max(-1.0, std::min(1.0, 0.5 * (ym - yp) / den));
        }
        w.f0 = (float)std::max(50.0, std::min(400.0, 8000.0 / lag));
        float v[3];
        for (int b = 0; b < 3; b++) {
            v[b] = 0;
            for (int l = best - 2; l <= best + 2; l++) if (l >= 18 && l <= 160) v[b] = std::max(v[b], nccfAt(xb[b], e, N, l));
        }
        w.cut = 0;
        if (w.g > 22.f && nc[best] > 0.35f && v[0] > 0.5f) { w.cut = 1; if (v[1] > 0.5f) { w.cut = 2; if (v[2] > 0.45f) w.cut = 3; } }
        return w;
    }
    int vq(int part, int bits, const float* lsf, const float* wt) {
        const uint16_t* cb = lsfCodebook(part, bits);
        const int d = kPartDim[part], s0 = kPartStart[part];
        int best = 0; float bd = 1e30f;
        for (int e = 0; e < (1 << bits); e++) {
            float dist = 0;
            for (int k = 0; k < d; k++) { const float df = lsf[s0 + k] - cb[e * d + k] * (float)(kPi / 65535.0); dist += wt[s0 + k] * df * df; }
            if (dist < bd) { bd = dist; best = e; }
        }
        return best;
    }
    void encode(const int16_t* pcm, uint8_t* out) {
        std::memmove(xs, xs + 320, (H - 320) * sizeof(float));
        for (int b = 0; b < 3; b++) std::memmove(xb[b], xb[b] + 320, (H - 320) * sizeof(float));
        for (int n = 0; n < 320; n++) {
            const float x = (float)pcm[n], y = x - hpx + 0.98f * hpy;
            hpx = x; hpy = y;
            xs[H - 320 + n] = y;
            for (int b = 0; b < 3; b++) xb[b][H - 320 + n] = bands.run(b, y);
        }
        const int e1 = H - 320 + 160, e2 = H;   // windows ending at n = 160 and n = 320
        const Win w1 = analyse(e1), w2 = analyse(e2);
        std::memset(out, 0, (size_t)L.bytes);
        BitW bw{out};
        if (L.nl == 2) { bw.put((unsigned)w1.cut, 2); bw.put((unsigned)w2.cut, 2); }
        else bw.put((unsigned)((w1.cut + w2.cut + 1) / 2), 2);
        const int i1 = std::max(0, std::min(127, (int)std::lround(std::log2(w1.f0 / 50.0) * 128.0 / 3.0)));
        const int i2 = std::max(0, std::min(127, (int)std::lround(std::log2(w2.f0 / 50.0) * 128.0 / 3.0)));
        const int hd = 1 << (L.dpBits - 1);
        bw.put((unsigned)i1, 7);
        bw.put((unsigned)(std::max(-hd, std::min(hd - 1, i2 - i1)) + hd), L.dpBits);
        const int g1 = std::max(0, std::min(31, (int)std::lround((w1.g - 10.f) / 2.5f) + 1));
        const int gd = 1 << (L.dgBits - 1);
        const int d2 = (int)std::lround((w2.g - dbOfGain(g1)) / dgStep(L.dgBits));
        bw.put((unsigned)g1, 5);
        bw.put((unsigned)(std::max(-gd, std::min(gd - 1, d2)) + gd), L.dgBits);
        for (int s = (L.nl == 2 ? 0 : 1); s < 2; s++) {
            const Win& w = s ? w2 : w1;
            float wt[kOrder];
            lsfWeights(w.lsf, wt);
            for (int p = 0; p < 3; p++) bw.put((unsigned)vq(p, L.lsfBits[p], w.lsf, wt), L.lsfBits[p]);
        }
    }
};

Kv1Encoder::Kv1Encoder(Kv1Rate r) : p_(new Impl(r)) {}
Kv1Encoder::~Kv1Encoder() = default;
void Kv1Encoder::reset() { p_->reset(); }
void Kv1Encoder::encode(const int16_t* pcm, uint8_t* out) { p_->encode(pcm, out); }

// ---------------------------------------------------------------- decoder
struct Kv1Decoder::Impl {
    Kv1Rate rate; const Layout& L;
    Params prev;
    int lostRun = 0;
    uint32_t ph32 = 0, rng = 12345;
    Bands noise; float nscale[3];
    float ysyn[kOrder] = {0};
    float pfx[kOrder] = {0}, pfy[kOrder] = {0}, tiltPrev = 0, agc = 1.f, invPrev = 1.f;
    bool post = true;
    float sinTab[4096];
    explicit Impl(Kv1Rate r) : rate(r), L(layoutOf(r)) {
        for (int i = 0; i < 4096; i++) sinTab[i] = (float)std::sin(2 * kPi * i / 4096.0);
        reset();
    }
    float urand() { rng = rng * 1664525u + 1013904223u; return (float)(rng >> 8) / 16777216.f - 0.5f; }
    float gnoise() { return (urand() + urand() + urand()) * 2.0f; }   // unit variance (3 uniforms of variance 1/12, scaled by 2)
    void reset() {
        prev = Params(); lostRun = 0; ph32 = 0; noise.clear();
        std::memset(ysyn, 0, sizeof ysyn); std::memset(pfx, 0, sizeof pfx); std::memset(pfy, 0, sizeof pfy);
        tiltPrev = 0; agc = 1.f; invPrev = 1.f;
        double var[3] = {0, 0, 0};
        for (int i = 0; i < 20000; i++) { const float n = gnoise(); for (int b = 0; b < 3; b++) { const float y = noise.run(b, n); if (i >= 1000) var[b] += (double)y * y; } }
        for (int b = 0; b < 3; b++) nscale[b] = (float)std::sqrt((kBandHi[b] - kBandLo[b]) / 4000.0 / (var[b] / 19000.0 + 1e-12));
        noise.clear();
    }
    void parse(const uint8_t* in, Params& p) {
        BitR br{in};
        if (L.nl == 2) { p.cut[0] = (int)br.get(2); p.cut[1] = (int)br.get(2); }
        else p.cut[0] = p.cut[1] = (int)br.get(2);
        const int i1 = (int)br.get(7), hd = 1 << (L.dpBits - 1);
        const int i2 = std::max(0, std::min(127, i1 + (int)br.get(L.dpBits) - hd));
        p.f0[0] = f0Of(i1); p.f0[1] = f0Of(i2);
        const int g1 = (int)br.get(5), gd = 1 << (L.dgBits - 1);
        p.g[0] = dbOfGain(g1);
        p.g[1] = std::max(-10.f, std::min(100.f, p.g[0] + ((int)br.get(L.dgBits) - gd) * dgStep(L.dgBits)));
        for (int s = (L.nl == 2 ? 0 : 1); s < 2; s++) {
            for (int part = 0; part < 3; part++) {
                const int idx = (int)br.get(L.lsfBits[part]);
                const uint16_t* cb = lsfCodebook(part, L.lsfBits[part]);
                for (int k = 0; k < kPartDim[part]; k++) p.lsf[s][kPartStart[part] + k] = cb[idx * kPartDim[part] + k] * (float)(kPi / 65535.0);
            }
            stabilizeLsf(p.lsf[s]);
        }
        if (L.nl == 1) std::memcpy(p.lsf[0], p.lsf[1], sizeof p.lsf[0]);
    }
    void decode(const uint8_t* in, int16_t* pcm) {
        Params cur;
        if (in) { parse(in, cur); lostRun = 0; }
        else {   // lost frame: repeat the last parameters, fade out, drift to unvoiced
            lostRun++;
            for (int h = 0; h < 2; h++) {
                cur.cut[h] = lostRun > 2 ? std::max(0, prev.cut[1] - (lostRun - 2)) : prev.cut[1];
                cur.f0[h] = prev.f0[1];
                cur.g[h] = std::max(-10.f, prev.g[1] - 5.f * lostRun);
                std::memcpy(cur.lsf[h], prev.lsf[1], sizeof cur.lsf[h]);
            }
        }
        // time points of the synthesis interval [-128, 192): -128 previous second point, 32 first, 192 second
        float pl[3][kOrder], pf0[3], pg[3], pcut[3];
        std::memcpy(pl[0], prev.lsf[1], sizeof pl[0]);
        std::memcpy(pl[2], cur.lsf[1], sizeof pl[2]);
        if (L.nl == 2 || !in) std::memcpy(pl[1], cur.lsf[0], sizeof pl[1]);
        else for (int i = 0; i < kOrder; i++) pl[1][i] = 0.5f * (pl[0][i] + pl[2][i]);
        const Params* src[3] = {&prev, &cur, &cur};
        const int idx[3] = {1, 0, 1};
        for (int k = 0; k < 3; k++) { pf0[k] = src[k]->f0[idx[k]]; pg[k] = src[k]->g[idx[k]]; pcut[k] = kCutHz[src[k]->cut[idx[k]]]; }
        for (int k = 0; k < 3; k++) if (pcut[k] <= 0.f) { const int o = (k == 0) ? 1 : k - 1; if (pcut[o] > 0.f) pf0[k] = pf0[o]; else if (k == 0 && pcut[2] > 0.f) pf0[k] = pf0[2]; }
        auto at = [&](const float* v, float t) -> float {   // piecewise linear at time t
            return (t < 32.f) ? v[0] + (v[1] - v[0]) * (t + 128.f) / 160.f : v[1] + (v[2] - v[1]) * (std::min(t, 192.f) - 32.f) / 160.f;
        };
        float out[320];
        for (int sf = 0; sf < 4; sf++) {
            const float t0 = -128.f + 80.f * sf, tc = t0 + 40.f;
            float lsf[kOrder], a[kOrder + 1];
            for (int i = 0; i < kOrder; i++) { const float v[3] = {pl[0][i], pl[1][i], pl[2][i]}; lsf[i] = at(v, tc); }
            stabilizeLsf(lsf);
            lsfToLpc(lsf, a);
            const float inv = (float)(1.0 / std::sqrt(lpcPowerGain(a) + 1e-9));
            const float fcC = at(pcut, tc), f0C = std::max(50.f, std::min(400.f, at(pf0, tc)));
            float hw[3], amp[80];
            for (int b = 0; b < 3; b++) hw[b] = std::max(0.f, std::min(1.f, (fcC - kBandLo[b]) / (kBandHi[b] - kBandLo[b])));
            const float a0 = std::sqrt(f0C / 2000.f);
            int K = 0;
            for (int k = 1; k * f0C < 3950.f && K < 79; k++) {
                const float f = k * f0C;
                const int b = f < kBandHi[0] ? 0 : f < kBandHi[1] ? 1 : 2;
                amp[K++] = a0 * hw[b];
            }
            for (int i = 0; i < 80; i++) {
                const float t = t0 + (float)i;
                const float f0 = std::max(50.f, std::min(400.f, at(pf0, t)));
                ph32 += (uint32_t)(f0 / 8000.0 * 4294967296.0);
                float e = 0;
                for (int k = 0; k < K; k++) e += amp[k] * sinTab[((uint32_t)(ph32 * (uint32_t)(k + 1))) >> 20];
                const float n = gnoise();
                for (int b = 0; b < 3; b++) e += (1.f - hw[b]) * nscale[b] * noise.run(b, n);
                float z = e;
                for (int j = 1; j <= kOrder; j++) z -= a[j] * ysyn[j - 1];
                for (int j = kOrder - 1; j > 0; j--) ysyn[j] = ysyn[j - 1];
                ysyn[0] = z;
                const float gdb = std::max(-30.f, std::min(100.f, at(pg, t)));
                const float gn = invPrev + (inv - invPrev) * (float)(i + 1) / 80.f;
                out[sf * 80 + i] = z * std::pow(10.f, gdb / 20.f) * gn;
            }
            invPrev = inv;
            if (post) {   // formant post-filter A(z/0.55)/A(z/0.8) with a light tilt, power restored per sub-frame
                float an[kOrder + 1], ad[kOrder + 1];
                float gn = 1.f, gd = 1.f;
                for (int j = 1; j <= kOrder; j++) { gn *= 0.55f; gd *= 0.8f; an[j] = a[j] * gn; ad[j] = a[j] * gd; }
                double ein = 0, eout = 0;
                float res[80];
                for (int i = 0; i < 80; i++) {
                    const float x = out[sf * 80 + i];
                    float y = x;
                    for (int j = 1; j <= kOrder; j++) y += an[j] * pfx[j - 1] - ad[j] * pfy[j - 1];
                    for (int j = kOrder - 1; j > 0; j--) { pfx[j] = pfx[j - 1]; pfy[j] = pfy[j - 1]; }
                    pfx[0] = x; pfy[0] = y;
                    res[i] = y - 0.2f * tiltPrev; tiltPrev = y;
                    ein += (double)x * x; eout += (double)res[i] * res[i];
                }
                const float want = (float)std::max(0.3, std::min(3.0, std::sqrt((ein + 1e-3) / (eout + 1e-3))));
                const float prevAgc = agc;
                agc = 0.5f * agc + 0.5f * want;
                for (int i = 0; i < 80; i++) out[sf * 80 + i] = res[i] * (prevAgc + (agc - prevAgc) * (float)(i + 1) / 80.f);
            }
        }
        for (int i = 0; i < 320; i++) {
            const float v = std::isfinite(out[i]) ? out[i] : 0.f;
            pcm[i] = (int16_t)std::lround(std::max(-32768.f, std::min(32767.f, v)));
        }
        prev = cur;
        for (int h = 0; h < 2; h++) if (!(prev.f0[h] >= 50.f)) prev.f0[h] = 120.f;
    }
};

Kv1Decoder::Kv1Decoder(Kv1Rate r) : p_(new Impl(r)) {}
Kv1Decoder::~Kv1Decoder() = default;
void Kv1Decoder::reset() { p_->reset(); }
void Kv1Decoder::setPostfilter(bool on) { p_->post = on; }
void Kv1Decoder::decode(const uint8_t* in, int16_t* pcm) { p_->decode(in, pcm); }

}  // namespace dect2::kaalm
