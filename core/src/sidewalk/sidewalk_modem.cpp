// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Sidewalk GFSK modem (50 kbit/s, +-25 kHz, BT 1): the burst search runs on the discriminator, all symbol phases, with a local slicer level.
#include "dect2/sidewalk/sidewalk.h"
#include <algorithm>
#include <cmath>

namespace dect2 {
namespace sidewalk {
using cf = std::complex<float>;

std::vector<cf> modulate(const std::vector<uint8_t>& bytes, double fs, double offsetHz) {
    const int sps = (int)std::lround(fs / kBitRate);
    std::vector<float> nrz;   // Gaussian shaping (BT 1) of the +-1 stream, 3 bit spans
    std::vector<float> g;
    for (int i = -sps * 3 / 2; i <= sps * 3 / 2; i++) { const double t = (double)i / sps; g.push_back((float)std::exp(-2 * M_PI * M_PI * 1.0 * 1.0 * t * t / std::log(2.0))); }
    float gs = 0; for (float x : g) gs += x;
    for (auto& x : g) x /= gs;
    std::vector<float> raw;
    for (size_t b = 0; b < bytes.size() * 8; b++) { const float v = ((bytes[b / 8] >> (7 - b % 8)) & 1) ? 1.f : -1.f; for (int s = 0; s < sps; s++) raw.push_back(v); }
    for (int s = 0; s < 4 * sps; s++) raw.push_back(raw.back() > 0 ? 1.f : -1.f);
    std::vector<cf> iq; double ph = 0;
    const int h = (int)g.size() / 2;
    for (size_t i = 0; i < raw.size(); i++) {
        float f = 0;
        for (size_t k = 0; k < g.size(); k++) { const long j = (long)i + (long)k - h; if (j >= 0 && j < (long)raw.size()) f += g[k] * raw[j]; else f += g[k] * raw[j < 0 ? 0 : raw.size() - 1]; }
        ph += 2 * M_PI * (offsetHz + f * kDeviationHz) / fs;
        iq.emplace_back((float)std::cos(ph), (float)std::sin(ph));
    }
    for (int s = 0; s < 4 * sps; s++) iq.emplace_back(0.f, 0.f);
    return iq;
}

namespace {
// K channels in one pass over the samples: the rotators run side by side, so the loop is no longer held up by one of them waiting on itself
template <int K>
void channelizeGroup(const std::vector<cf>& iq, double fs, const double* offsetHz, int r, std::vector<cf>* o) {
    double rr[K], ri[K], sr[K], si[K], ar[K], ai[K];
    for (int c = 0; c < K; c++) {
        const auto st = std::polar(1.0, -2.0 * M_PI * offsetHz[c] / fs);
        rr[c] = 1; ri[c] = 0; sr[c] = st.real(); si[c] = st.imag(); ar[c] = 0; ai[c] = 0;
        o[c].resize(iq.size() / r);
    }
    int n = 0; size_t m = 0;
    for (size_t i = 0; i < iq.size(); i++) {
        const double xr = iq[i].real(), xi = iq[i].imag();
        for (int c = 0; c < K; c++) {
            const std::complex<double> rot(rr[c], ri[c]), st(sr[c], si[c]);
            const std::complex<double> v = std::complex<double>(xr, xi) * rot, nx = rot * st;
            ar[c] += v.real(); ai[c] += v.imag(); rr[c] = nx.real(); ri[c] = nx.imag();
        }
        if ((i & 1023) == 0) for (int c = 0; c < K; c++) { const double a = std::abs(std::complex<double>(rr[c], ri[c])); rr[c] /= a; ri[c] /= a; }
        if (++n == r) {
            for (int c = 0; c < K; c++) { o[c][m] = cf((float)(ar[c] / r), (float)(ai[c] / r)); ar[c] = 0; ai[c] = 0; }
            m++; n = 0;
        }
    }
}
}

void channelizeMany(const std::vector<cf>& iq, double fs, const double* offsetHz, size_t count, double outRate, std::vector<cf>* out) {
    const int r = (int)std::lround(fs / outRate);
    using Fn = void (*)(const std::vector<cf>&, double, const double*, int, std::vector<cf>*);
    static constexpr Fn fn[kChannelizeGroup] = {channelizeGroup<1>, channelizeGroup<2>, channelizeGroup<3>, channelizeGroup<4>, channelizeGroup<5>,
        channelizeGroup<6>, channelizeGroup<7>, channelizeGroup<8>, channelizeGroup<9>, channelizeGroup<10>, channelizeGroup<11>, channelizeGroup<12>};
    for (size_t c = 0; c < count; c += kChannelizeGroup) fn[std::min(count - c, kChannelizeGroup) - 1](iq, fs, offsetHz + c, r, out + c);
}

std::vector<cf> channelize(const std::vector<cf>& iq, double fs, double offsetHz, double outRate) {
    std::vector<cf> o;
    channelizeMany(iq, fs, &offsetHz, 1, outRate, &o);
    return o;
}

std::vector<Rx> demodulate(const std::vector<cf>& iq, double fs) {
    std::vector<Rx> res;
    const int sps = (int)std::lround(fs / kBitRate);
    if (sps < 4 || iq.size() < (size_t)sps * 200) return res;
    std::vector<double> acc(iq.size() + 1, 0.0);
    for (size_t i = 1; i < iq.size(); i++) acc[i + 1] = acc[i] + std::arg(iq[i] * std::conj(iq[i - 1]));
    acc[1] = 0;
    const uint32_t pat = 0x55904E;
    for (int off = 0; off < sps; off++) {
        const size_t nsym = (iq.size() - off) / sps;
        std::vector<double> s(nsym), ps(nsym + 1, 0.0);
        for (size_t k = 0; k < nsym; k++) { s[k] = acc[off + (k + 1) * sps] - acc[off + k * sps]; ps[k + 1] = ps[k] + s[k]; }
        uint32_t reg = 0;
        for (size_t k = 0; k < nsym; k++) {
            const size_t a = k >= 16 ? k - 16 : 0;
            const double thr = k > a ? (ps[k] - ps[a]) / (double)(k - a) : 0.0;
            reg = ((reg << 1) | (s[k] > thr ? 1u : 0u)) & 0xFFFFFF;
            if (reg != pat || k < 40 || k + 17 >= nsym) continue;
            const double t2 = (ps[k - 24] - ps[k - 40]) / 16.0;   // preamble only: the carrier offset
            auto bit = [&](size_t q) { return s[q] > t2 ? 1 : 0; };
            size_t p = k + 1; uint16_t phr = 0;
            for (int i = 0; i < 16; i++) phr = (uint16_t)((phr << 1) | bit(p + i));
            p += 16;
            const size_t L = phr & 0x7FF;
            if ((phr >> 13) != 0 || L < 3 || L > kMaxPsdu + 2 || p + L * 8 > nsym) continue;
            std::vector<uint8_t> raw(L);
            for (size_t i = 0; i < L; i++) { uint8_t b = 0; for (int j = 0; j < 8; j++) b = (uint8_t)((b << 1) | bit(p + i * 8 + j)); raw[i] = b; }
            const bool wh = (phr >> 11) & 1;
            for (uint16_t seed : {(uint16_t)0x1FF, (uint16_t)0x00F}) {
                std::vector<uint8_t> d = raw; if (wh) whiten(d, seed); else if (seed != 0x1FF) continue;
                for (int v = 0; v < kCrcVariants; v++) {
                    const uint16_t c = crc16(d.data(), L - 2, v);
                    const uint16_t f = v == 0 ? (uint16_t)(d[L - 2] | (d[L - 1] << 8)) : (uint16_t)((d[L - 2] << 8) | d[L - 1]);
                    if (c != f) continue;
                    Rx r; r.phy.psdu.assign(d.begin(), d.end() - 2); r.phy.whitened = wh; r.phy.crcVariant = v; r.phy.seed = seed;
                    r.mac = parseMac(r.phy.psdu); r.crcVariant = v; r.seed = seed; r.sample = (size_t)off + k * sps;
                    r.cfoHz = (float)(t2 / sps * fs / (2 * M_PI));
                    bool dup = false;
                    for (auto& u : res) if ((r.sample > u.sample ? r.sample - u.sample : u.sample - r.sample) < (size_t)sps * 16 && u.phy.psdu == r.phy.psdu) dup = true;
                    if (!dup) res.push_back(r);
                    goto next;
                }
            }
            next:;
        }
    }
    std::sort(res.begin(), res.end(), [](const Rx& a, const Rx& b) { return a.sample < b.sample; });
    return res;
}

}  // namespace sidewalk
}  // namespace dect2
