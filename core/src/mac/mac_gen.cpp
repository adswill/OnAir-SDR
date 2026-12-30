// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// MAC television signal (see mac_gen.h).
#include "dect2/mac/mac_gen.h"
#include "dect2/mac/mac_proto.h"
#include "dect2/atv/atv_card.h"
#include "dect2/atv/atv_std.h"
#include "dect2/dsp/gen_util.h"
#include "dect2/atv/atv_aspect.h"
#include "dect2/atv/atv_vbi.h"
#include "../atv/atv_dsp.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstring>
#include "dect2/common/mathconst.h"
#include "dect2/dsp/scalar_math.h"

namespace dect2 {

using namespace mac;

namespace {
using dect2::math::kPi;
constexpr double kFm = 2 * kClockHz;   // the FM grid: 40.5 Msps

double kaiserW(double x, double beta) {   // x in [-1, 1]
    if (std::fabs(x) >= 1) return 0;
    return atvdsp::besselI0(beta * std::sqrt(1 - x * x)) / atvdsp::besselI0(beta);
}

// raised-cosine weight 0..1 over n steps
float rc(int i, int n) { return 0.5f - 0.5f * (float)std::cos(kPi * (i + 0.5) / n); }
} // namespace

// ---------------------------------------------------------------- the sound as packets
namespace {
class SoundTx {
public:
    SoundTx(const MacGenConfig& c, const SoundFormat& f) : c_(c), f_(f) {
        for (auto& p : pre_) p = j17Pre(f.rateHz());
        // 48 kHz to the format's rate: the step is 1.5 or 3 input samples, so two phases; the cut-off is the edge of the sound
        const double fc = (f.high ? 15000.0 : 7200.0) / 48000.0;
        h_.assign(2 * kTaps, 0.f);
        for (int p = 0; p < 2; p++) {
            double s = 0;
            for (int t = 0; t < kTaps; t++) {
                const double tau = t - (kTaps / 2 - 1) - 0.5 * p, v = 2 * fc * dsp::sinc(2 * fc * tau) * kaiserW(tau / (kTaps / 2 + 0.5), 7.0);
                h_[(size_t)(p * kTaps + t)] = (float)v; s += v;
            }
            for (int t = 0; t < kTaps; t++) h_[(size_t)(p * kTaps + t)] = (float)(h_[(size_t)(p * kTaps + t)] / s);
        }
        in_.assign(2 * kTaps, 0.f);
        for (int i = 0; i < 4000 && !c.pullAudio; i++) { float l, r; next(l, r); }   // the pre-emphasis settles before the first sample
        if (!c.pullAudio) { double w; phase_ = std::modf(phase_ - 4000.0 * c.toneHz / f.rateHz(), &w); }
    }
    // the next packet of the sound (address and data; the continuity index is part of the block alignment)
    Packet packet() {
        Packet p;
        p.address = f_.address(); p.ci = ci_++ & 3;
        p.data[0] = kPtBc1;
        while (bytes_.size() < 90) {
            int16_t x[64];
            for (int i = 0; i < f_.samples(); i++) {
                float l, r;
                if (f_.stereo && (i & 1)) { x[i] = right_; continue; }
                next(l, r);
                auto q = [](float v) { return (int16_t)std::lround(std::max(-8192.f, std::min(8191.f, v * 8192.f))); };
                x[i] = q(f_.stereo ? l : 0.5f * (l + r)); right_ = q(r);
            }
            const size_t at = bytes_.size();
            bytes_.resize(at + (size_t)f_.blockBytes());
            soundEncode(x, f_, bytes_.data() + at);
        }
        std::copy(bytes_.begin(), bytes_.begin() + 90, p.data + 1);
        bytes_.erase(bytes_.begin(), bytes_.begin() + 90);
        return p;
    }
private:
    static constexpr int kTaps = 64;
    void next(float& l, float& r) {   // one sample at the format's rate, pre-emphasised
        if (!c_.pullAudio) {
            const float v = (float)(std::pow(10.0, c_.toneDbfs / 20.0) * std::sin(2 * kPi * phase_));
            phase_ += c_.toneHz / f_.rateHz(); phase_ -= std::floor(phase_);
            l = pre_[0].run(v); r = pre_[1].run(f_.stereo && c_.toneLeftOnly ? 0.f : v);
            return;
        }
        pos_ += f_.high ? 3 : 6;               // half samples of the input
        while (pos_ >= 2) {
            if (used_ >= got_) {
                got_ = std::max(0, c_.pullAudio(buf_, 256)); used_ = 0;
                if (!got_) { buf_[0] = buf_[1] = 0; got_ = 1; }
            }
            in_.push_back(buf_[2 * used_]); in_.push_back(buf_[2 * used_ + 1]); used_++;
            pos_ -= 2;
        }
        if (in_.size() > 8192) in_.erase(in_.begin(), in_.end() - 2 * kTaps);
        const float* x = in_.data() + in_.size() - 2 * kTaps;
        const float* w = &h_[(size_t)pos_ * kTaps];
        float a = 0, b = 0;
        for (int t = 0; t < kTaps; t++) { a += w[t] * x[2 * t]; b += w[t] * x[2 * t + 1]; }
        l = pre_[0].run(a); r = pre_[1].run(b);
    }
    const MacGenConfig& c_;
    SoundFormat f_;
    Iir1 pre_[2];
    std::vector<float> h_, in_;
    float buf_[512] = {};
    int got_ = 0, used_ = 0, pos_ = 0, ci_ = 0;
    int16_t right_ = 0;
    double phase_ = 0;
    std::vector<uint8_t> bytes_;
};
} // namespace

struct MacGenerator::Impl {
    MacGenConfig c;
    std::unique_ptr<AtvCard> card;
    std::unique_ptr<SoundTx> sound;
    AtvTtxPager pager;
    bool streaming = false;
    std::vector<float> bb;              // the loop at 20.25 MHz, 0..1 V
    std::vector<cf32> loop;             // the loop at the output rate (unit power)
    std::complex<double> loopRot{1, 0};   // the FM phase over one loop
    size_t pos = 0;
    cf32 rot{1, 0};
    uint32_t nrm = 0;
    std::unique_ptr<atvdsp::NoiseSource> noise;
    float sigma = 0;

    explicit Impl(const MacGenConfig& cfg) : c(cfg) {
        c.loopFrames = std::max(1, c.loopFrames);
        c.variant = c.variant == kD ? kD : kD2;
        AtvFormat f;
        atvMakeFormat(kAtvG, kAtvPal, f);
        card = std::make_unique<AtvCard>(f, c.pattern);
        if (!c.sound.fits()) c.sound.level2 = false;
        wide = c.wide;
        streaming = c.stream || c.pullVideo || c.pullAudio || c.teletext || c.clockUtc >= 0 || !(c.sound == SoundFormat());
        sound = std::make_unique<SoundTx>(c, c.sound);
        if (c.teletext) pager = AtvTtxPager(c.text, c.name);
        if (streaming) initStream();
        else {
            const size_t frameN = (size_t)kLineSamples * kLines;
            bb.assign(frameN * (size_t)c.loopFrames, 0.5f);
            for (int k = 0; k < c.loopFrames; k++) buildFrame((uint64_t)k, bb.data(), (size_t)k * frameN, bb.size());
            buildRf();
        }
        noise = std::make_unique<atvdsp::NoiseSource>(c.seed);
        sigma = c.snrDb >= 99 ? 0.f : (float)noiseSigma(c);
    }

    // ------------------------------------------------------------ packets of one frame (82 per subframe)
    struct Counters { int bi = 0, si[2] = {}, ecm = 0, dummy = 0, dg[16] = {}; } ct;
    int64_t soundAcc = 0;               // sound packets owed, in units of 1 / (packets per second x 82 x 25) (exact, so sound and picture never drift apart)
    bool wide = false;                  // the frame being sent is 16:9

    std::vector<SiCommand> networkCmds() const {
        SiCommand n; n.ci = kCiNetwork;
        SiParam nwo; nwo.pi = kPiNwo;
        nwo.field = {0x12, 0x80 | 0x01, 0x91};   // channel 12, +19 deg (position digits), right-hand circular; then the country
        for (char ch : c.country) nwo.field.push_back((uint8_t)ch);
        SiParam nm; nm.pi = kPiNwname;
        for (char ch : c.network) nm.field.push_back((uint8_t)ch);
        SiParam lx; lx.pi = kPiListx;
        lx.field = {0x01, 0x01};                 // a TV service, number 1: its data group, in the subframe, the packet address of its sound
        putSi16(lx.field, kTgTv << 12 | 1 << 10 | c.sound.address());
        n.params = {nwo, nm, lx};
        return {n};
    }
    std::vector<SiCommand> tvCmds() const {
        SiCommand t; t.ci = kCiTv;
        SiParam sref; sref.pi = kPiSref;
        sref.field.push_back(0x01);
        for (char ch : c.name) sref.field.push_back((uint8_t)ch);
        SiParam vconf; vconf.pi = kPiVconf;
        const int vsam = c.scrambled ? 0x6 : 0x1;   // controlled access, single-cut line rotation / free access, unscrambled
        vconf.field = {(uint8_t)((wide ? 0x30 : 0x20) | vsam)};
        SiParam snd; snd.pi = kPiTvSound;
        snd.field = {(uint8_t)c.language};       // language, access coordinates
        putSi16(snd.field, 1 << 10 | c.sound.address());
        if (c.scrambled) {
            SiParam pg; pg.pi = kPiPg;
            SiParam accm; accm.pi = kPiAccm;
            putSi16(accm.field, 0x8000 | 1 << 10 | kEcmAddress);
            accm.field.push_back(kCaEuroCrypt);
            pg.group = {accm, vconf, snd};
            t.params = {sref, pg};
        } else t.params = {sref, vconf, snd};
        return {t};
    }

    void framePackets(uint64_t k, std::vector<Packet> pk[2]) {
        for (int s = 0; s < 2; s++) {
            pk[s].assign(kPacketsPerFrame, Packet());
            for (auto& p : pk[s]) { p.address = 1023; p.ci = ct.dummy++ & 3; for (int i = 0; i < kPacketBytes; i++) p.data[i] = (uint8_t)(i * 37 + (int)(k & 255)); }
        }
        // service identification: the network data group and the TV service description, every frame (D-MAC: the network's in both subframes)
        std::vector<bool> used(kPacketsPerFrame, false);
        auto put = [&](int s, size_t slot, const std::vector<Packet>& g) {
            for (size_t i = 0; i < g.size() && slot + 4 * i < kPacketsPerFrame; i++) {
                Packet p = g[i]; p.ci = ct.si[s]++ & 3; pk[s][slot + 4 * i] = p;
                if (s == 0) used[slot + 4 * i] = true;
            }
        };
        const auto net = siDataGroup(kTgNetwork, ct.dg[0]++ & 15, networkCmds());
        put(0, 2, net);
        if (c.variant == kD) put(1, 2, net);
        put(0, 42, siDataGroup(kTgTv, ct.dg[1]++ & 15, tvCmds()));
        uint32_t prs = 0x5A5A1234u ^ (uint32_t)k;
        if (k % 8 == 0) {                        // the sound's interpretation block, three times a second
            Packet& p = pk[0][0];
            p.address = c.sound.address(); p.ci = ct.bi++ & 3;
            soundInterpretation(c.sound, c.scrambled, p.data);
            used[0] = true;
        }
        if (c.scrambled)
            for (size_t slot : {22, 62}) {
                Packet& p = pk[0][slot];
                p.address = kEcmAddress; p.ci = ct.ecm++ & 3;
                for (int j = 0; j < kPacketBytes; j++) { prs = prs * 1103515245u + 12345u; p.data[j] = (uint8_t)(prs >> 16); }
                used[slot] = true;
            }
        // sound: spread over the frame; 82 packets of 25 frames are 2050 places a second
        const SoundFormat& f = c.sound;
        const int64_t num = (int64_t)f.rateHz() * f.channels() * f.blockBytes(), den = (int64_t)f.samples() * 90 * 25 * kPacketsPerFrame;
        for (int i = 0; i < kPacketsPerFrame; i++) {
            soundAcc += num;
            if (soundAcc < den || used[(size_t)i]) continue;
            soundAcc -= den;
            Packet& p = pk[0][(size_t)i];
            p = sound->packet();
            if (c.scrambled) for (int j = 1; j < kPacketBytes; j++) { prs = prs * 1103515245u + 12345u; p.data[j] ^= (uint8_t)(prs >> 16); }
        }
    }

    // ------------------------------------------------------------ the picture of frame k: two fields of the card's size
    std::vector<float> fy[2], fu[2], fv[2], lY, lU, lV, tY, tU, tV;
    void picture(uint64_t k) {
        const int W = card->width(), H = 2 * kFieldRows;
        const size_t n = (size_t)W * kFieldRows;
        const double t = (double)k / 25.0;
        for (int fl = 0; fl < 2; fl++) { fy[fl].assign(n, 0.f); fu[fl].assign(n, 0.f); fv[fl].assign(n, 0.f); }
        bool live = false;
        if (c.pullVideo) {
            lY.resize(2 * n); lU.resize(2 * n); lV.resize(2 * n);
            live = c.pullVideo(t, W, H, lY.data(), lU.data(), lV.data());
            if (live)
                for (int r = 0; r < H; r++) {
                    const size_t to = (size_t)(r / 2) * W, from = (size_t)r * W;
                    std::copy_n(&lY[from], W, &fy[r & 1][to]); std::copy_n(&lU[from], W, &fu[r & 1][to]); std::copy_n(&lV[from], W, &fv[r & 1][to]);
                }
        }
        if (!live) for (int fl = 0; fl < 2; fl++) card->renderField(fl, t + fl * 0.02, k, fy[fl].data(), fu[fl].data(), fv[fl].data());
        double src = 4.0 / 3;
        if (live && c.pullAspect) { const double a = c.pullAspect(); if (a > 0.1 && a < 10) src = a; }
        wide = c.autoWide ? src > 1.5 : c.wide;
        if (!c.fit) return;
        const AtvFit fit = atvFitSource(src, wide ? kAtvAspectValue169 : kAtvAspectValue43);
        if (fit.identity()) return;
        tY.resize(n); tU.resize(n); tV.resize(n);
        for (int fl = 0; fl < 2; fl++) {
            atvFitPlanes(fy[fl].data(), fu[fl].data(), fv[fl].data(), W, kFieldRows, fit, tY.data(), tU.data(), tV.data());
            fy[fl].swap(tY); fu[fl].swap(tU); fv[fl].swap(tV);
        }
    }

    // ------------------------------------------------------------ the baseband
    // Where the columns of the two components lie in the picture's rows (linear interpolation)
    struct Tap { int x; float a; };
    std::vector<Tap> tapY, tapC;
    void columnTaps() {
        const int W = card->width();
        auto tap = [W](double lum) {
            const double x = (lum + 0.5) * W / (double)kLumaN - 0.5;
            const int x0 = std::max(0, std::min(W - 2, (int)std::floor(x)));
            return Tap{x0, (float)std::max(0.0, std::min(1.0, x - x0))};
        };
        tapY.resize(kLumaN); tapC.resize(kChromaN);
        for (int j = 0; j < kLumaN; j++) tapY[(size_t)j] = tap(j);
        for (int n = 0; n < kChromaN; n++) tapC[(size_t)n] = tap(2.0 * n - 4);   // the luminance sample it is co-sited with
    }

    // Frame k into dst from sample `base` on. The first bits of line 1 lie a few samples before that: they wrap round when `total` is the length of a loop, else
    // dst has room before base.
    uint32_t cut = 0;
    std::vector<uint8_t> sub[2];
    std::vector<float> lineBuf, dbuf;
    std::vector<uint8_t> A;
    void buildFrame(uint64_t k, float* dst, size_t base, size_t total) {
        const int V = c.variant;
        const size_t lineN = kLineSamples;
        const std::vector<uint8_t>& prbs = prbsFrame(V);
        const int per = line625Bits(V), W = card->width(), d1 = dataBit1(V);
        if (k == 0) cut = 0x1234567u ^ c.seed;
        if (tapY.empty()) columnTaps();
        picture(k);
        auto at = [&](int line, int s) -> float& {   // sample s (may be <= 0: the previous line) of line (1 based)
            const int64_t i = (int64_t)base + (int64_t)(line - 1) * (int64_t)lineN + s - 1;
            return dst[(size_t)(i < 0 ? i + (int64_t)total : i)];
        };
        std::vector<Packet> pk[2];
        framePackets(k, pk);
        for (int s = 0; s < subframes(V); s++) {
            sub[s].assign((size_t)kDataLines * kSubframeBits, 0);
            for (int n = 0; n < kPacketsPerFrame; n++) packetBits(pk[s][(size_t)n], sub[s].data() + (size_t)n * kPacketBits);
        }
        const int fcnt = (int)((k + 1) & 255);       // the first frame has counter 1
        const double clock = c.clockUtc >= 0 ? c.clockUtc + (double)k / 25 : 0;
        for (int L = 1; L <= kLines; L++) {
            // ---- vision and the fixed levels (samples 1..1296 of this line)
            lineBuf.assign(lineN, 0.5f);
            const bool f1 = L >= kField1First && L <= 310, f2 = L >= kField2First && L <= 622;
            if (f1 || f2) {
                const int fl = f1 ? 0 : 1, first = f1 ? kField1First : kField2First;
                const int r = L - first;                    // luminance row of this line (0 = the black reference line)
                const int rc_ = r + 1;                      // the colour difference of this line belongs to the next line's row
                float* Y = &lineBuf[kLumaFirst - 1];
                float* C = &lineBuf[kChromaFirst - 1];
                if (r == 0) std::fill_n(Y, kLumaN, 0.f);
                else {
                    const float* row = &fy[fl][(size_t)r * W];
                    for (int j = 0; j < kLumaN; j++) { const Tap& q = tapY[(size_t)j]; Y[j] = std::max(0.f, std::min(1.f, row[q.x] + (row[q.x + 1] - row[q.x]) * q.a)); }
                }
                if (rc_ < kFieldRows) {
                    const bool isU = chromaIsU(L);
                    const float* row = isU ? &fu[fl][(size_t)rc_ * W] : &fv[fl][(size_t)rc_ * W];
                    const float g = isU ? kUScale / 0.493f : kVScale / 0.877f;   // from BT.470 E'U or E'V
                    for (int n = 0; n < kChromaN; n++) { const Tap& q = tapC[(size_t)n]; C[n] = 0.5f + std::max(-0.5f, std::min(0.5f, g * (row[q.x] + (row[q.x + 1] - row[q.x]) * q.a))); }
                }
                // transitions: clamp -> colour difference, colour difference -> luminance, luminance -> grey
                for (int i = 0; i < 10; i++) lineBuf[(size_t)(225 + i)] = 0.5f + (C[0] - 0.5f) * rc(i, 10);
                for (int i = 0; i < 5; i++) lineBuf[(size_t)(584 + i)] = C[kChromaN - 1] + (Y[0] - C[kChromaN - 1]) * rc(i, 5);
                for (int i = 0; i < 6; i++) lineBuf[(size_t)(1286 + i)] = Y[kLumaN - 1] + (0.5f - Y[kLumaN - 1]) * rc(i, 6);
                if (c.scrambled) {   // single-cut line rotation of the active part (236 .. 1286)
                    cut = cut * 1664525u + 1013904223u;
                    const int cp = 53 + (int)((cut >> 8) % 254);
                    const int n = 1286 - 236 + 1;
                    std::vector<float> tmp(lineBuf.begin() + 235, lineBuf.begin() + 235 + n);
                    for (int i = 0; i < n; i++) lineBuf[(size_t)(235 + i)] = tmp[(size_t)((i + cp) % n)];
                }
            } else if (L == 624) {   // grey, white, black references with 1/8, 1/2, 7/8 transitions
                auto seg = [&](int s0, int s1, float lv) { for (int s = s0; s <= s1; s++) lineBuf[(size_t)(s - 1)] = lv; };
                seg(210, 372, 0.5f); seg(372, 534, 1.f); seg(534, 696, 0.f);
                const float tw[3] = {0.125f, 0.5f, 0.875f};
                for (int i = 0; i < 3; i++) {
                    lineBuf[(size_t)(370 + i)] = 0.5f + 0.5f * tw[i];
                    lineBuf[(size_t)(532 + i)] = 1.f - tw[i];
                    lineBuf[(size_t)(694 + i)] = 0.5f * tw[i];
                }
            }
            if (L != 625) std::copy(lineBuf.begin(), lineBuf.end(), &at(L, 1));
            // ---- the data burst
            std::vector<uint8_t> ttx;
            if (c.teletext && ((L >= 7 && L <= 22) || (L >= 320 && L <= 334))) ttx = pager.next(clock > 0 ? clock + c.clockOffset : (double)k / 25);
            const int ttxFirst = V == kD ? 231 : 117, ttxGap = V == kD ? 2 : 1;
            const int nb = L == 625 ? per : !ttx.empty() ? ttxFirst + ((int)ttx.size() - 1) * ttxGap : burstBits(V);
            A.assign((size_t)nb + 1, 0);
            if (V == kD) { A[1] = 1; if (L != 625) A[206] = 1; }   // the run-in bit and the spare bit
            for (int i = 0; i < 6; i++) A[(size_t)(lswBit1(V) + i)] = (uint8_t)lswBit(lswIsW1(fcnt, L), i);
            const uint8_t* disp = &prbs[(size_t)(L - 1) * per];     // the line's energy dispersal, from its first data bit on
            if (L <= kDataLines) {
                for (int s = 0; s < subframes(V); s++)
                    for (int i = 0; i < kSubframeBits; i++) A[(size_t)(d1 + s * kSubframeBits + i)] = sub[s][(size_t)(L - 1) * kSubframeBits + i] ^ disp[s * kSubframeBits + i];
                for (size_t i = 0; i < ttx.size(); i++) {
                    A[(size_t)(ttxFirst + (int)i * ttxGap)] = ttx[i];
                    if (V == kD && i + 1 < ttx.size()) A[(size_t)(ttxFirst + (int)i * 2 + 1)] = disp[i];
                }
            } else if (L == 624) {
                const int cm0 = d1 + kSubframeBits * subframes(V) - 32;   // spare bits 1010..., then the clamp marker
                for (int i = d1; i < cm0; i++) A[(size_t)i] = (uint8_t)(~(i - d1) & 1);
                for (int i = 0; i < 32; i++) A[(size_t)(cm0 + i)] = (uint8_t)((kClampMarker >> (31 - i)) & 1);
            } else {   // line 625
                for (int i = 0; i < 96; i++) A[(size_t)(d1 + i)] = (uint8_t)(fsdBit(i) ^ (fcnt & 1 ? 0 : 1));
                Sdf sdf;
                sdf.chid = c.chid;
                sdf.mvscg = (uint8_t)(0x1 | 0x2 | 0x4 | (wide ? 0 : 0x8) | 0x10 | ((c.scrambled ? 0x6 : 0x1) << 5));
                sdf.cafcnt = (uint32_t)((k + 1) >> 8) & 0xFFFFF;
                // one multiplex component per frame, sent five times
                const bool lk = (k / 8 & 1) != 0;
                Rdf all[5] = {{0x01, fcnt, false, 0, 622, 1023, 1023, V == kD ? 6 : 9, V == kD ? 104 : 205, lk}, {0x10, fcnt, false, 22, 309, 334, 621, 235, 583, lk},
                              {0x11, fcnt, false, 22, 309, 334, 621, 589, 1285, lk}};
                int n = 3;
                if (V == kD) all[n++] = {0x02, fcnt, false, 0, 622, 1023, 1023, 105, 203, lk};
                if (c.teletext) all[n++] = {0x20, fcnt, false, 0, 21, 312, 333, 229, 1292, lk};
                Rdf r[5];
                std::fill_n(r, 5, all[k % (uint64_t)n]);
                uint8_t sp[546];
                const int f25 = (int)(k % 25);
                const uint8_t udt = c.clockUtc >= 0 ? udtGroup((int64_t)std::floor(c.clockUtc + (double)(k - (uint64_t)f25) / 25 + 0.5), (int)std::lround(c.clockOffset / 1800), f25) : 0x1F;
                line625Encode(sdf, r, udt, sp);
                const int g = V == kD ? 2 : 1;
                if (V == kD) for (int i = d1 + 96; i <= nb; i++) A[(size_t)i] = disp[i - d1];   // every other bit, and the rest of the line
                for (int i = 0; i < 546; i++) A[(size_t)(d1 + 96 + i * g)] = sp[i];
            }
            // duobinary: B = ~A xor B(prev), C = 2B - 1, d = (C + C(prev)) / 2; extreme levels = logic 1
            dbuf.assign((size_t)nb + 4, 0.f);                // d[i + 1] for bit i (1 based), zero around
            float* d = dbuf.data() + 1;
            int B = 0;
            for (int i = 1; i <= nb; i++) {
                const int Bn = (A[(size_t)i] ? 0 : 1) ^ B;
                d[i] = 0.5f * (float)((2 * Bn - 1) + (2 * B - 1));
                B = Bn;
            }
            for (int i = 1; i <= nb; i++) at(L, bitSample(V, i)) = 0.5f + kDataAmp * d[i];
            if (bitSpacing(V) == 2)   // the transition samples between bits (Part 1 4.4.2), and one either side
                for (int i = 0; i <= nb; i++) {
                    const float m = 9.f / 16 * (d[i] + d[i + 1]) - 1.f / 16 * (d[i - 1] + d[i + 2]);
                    at(L, bitSample(V, i) + 1) = 0.5f + kDataAmp * m;
                }
        }
    }

    // ------------------------------------------------------------ FM frame by frame
    static constexpr int kHead = 16;    // the samples of line 1 that lie before the frame, held back until it is built
    static constexpr int kUpH = 16, kRsT = 48, kRsP = 256;
    std::vector<float> frameBuf;        // kHead + a frame
    std::vector<float> xs;              // pre-emphasised, with the interpolator's history
    std::vector<float> upH, rsTab, fmRe, fmIm, sinT;
    double rsPos = 0, rsStep = 1;       // the resampler's place in fmRe
    uint32_t fmPh = 0;
    uint64_t nextFrame = 0, dispAt = 0;
    Iir1 preSt;
    float gain = 1;
    void initStream() {
        frameBuf.assign((size_t)kHead + (size_t)kLineSamples * kLines, 0.5f);
        xs.assign(2 * kUpH, 0.f);
        preSt = preEmphasis(kClockHz);
        upH = halfBandTaps();
        sinT.resize(4096 + 1024);
        for (size_t i = 0; i < sinT.size(); i++) sinT[i] = (float)std::sin(2 * kPi * (double)i / 4096);
        rsTab = radioTaps(kRsT / 2, kRsP);
        rsStep = kFm / c.rate;
        fmRe.assign(kRsT, 0.f); fmIm.assign(kRsT, 0.f);
        std::vector<cf32> z(1 << 16);   // the first samples give the power, then they are made again
        pull(z.data(), z.size());
        double p = 0;
        for (size_t i = 256; i < z.size(); i++) p += std::norm(z[i]);
        gain = (float)(1.0 / std::sqrt(p / (double)(z.size() - 256) + 1e-20));
        rsPos = 0;
    }
    void addFrame() {
        const size_t N = (size_t)kLineSamples * kLines;
        std::copy(frameBuf.end() - kHead, frameBuf.end(), frameBuf.begin());
        buildFrame(nextFrame++, frameBuf.data(), kHead, 0);
        // pre-emphasis and the 25 Hz dispersal triangle, then twice the rate and FM
        const size_t old = xs.size();
        xs.resize(old + N);
        const float a = c.dispersal ? (float)(0.5 * kDispersalHzPp / kDevHzPerV) : 0.f;
        for (size_t i = 0; i < N; i++) {
            const float v = frameBuf[i] - 0.5f, ph = (float)dispAt / (float)N;
            if (++dispAt == N) dispAt = 0;
            xs[old + i] = (c.preEmphasis ? preSt.run(v) : v) + a * (ph < 0.5f ? 4 * ph - 1 : 3 - 4 * ph);
        }
        const size_t from = kUpH - 1, n = xs.size() - 2 * kUpH + 1;   // x[from + i] has kUpH - 1 samples before it and kUpH after it
        const size_t o = fmRe.size();
        fmRe.resize(o + 2 * n); fmIm.resize(o + 2 * n);
        const float turns = (float)(kDevHzPerV / kFm * 4294967296.0) * (c.invert ? -1.f : 1.f), rad = (float)(2 * kPi / 4294967296.0);
        auto put = [&](size_t at, float v) {
            const uint32_t q = fmPh >> 20;
            const float e = (float)(fmPh & 0xFFFFF) * rad, s0 = sinT[q], c0 = sinT[q + 1024];
            fmRe[at] = c0 - s0 * e; fmIm[at] = s0 + c0 * e;
            fmPh += (uint32_t)(int64_t)std::llrint(v * turns);
        };
        float mid[1024];
        for (size_t i = 0; i < n; i += 1024) {
            const float* x = &xs[from + i];
            const size_t m = std::min<size_t>(1024, n - i);
            std::fill_n(mid, m, 0.f);
            for (int k = 0; k < kUpH; k++) {
                const float h = upH[(size_t)k]; const float* a1 = x - k; const float* b1 = x + k + 1;
                for (size_t q = 0; q < m; q++) mid[q] += h * (a1[q] + b1[q]);
            }
            for (size_t q = 0; q < m; q++) { put(o + 2 * (i + q), x[q]); put(o + 2 * (i + q) + 1, mid[q]); }
        }
        xs.erase(xs.begin(), xs.begin() + (std::ptrdiff_t)n);
    }
    void pull(cf32* out, size_t n) {
        for (size_t i = 0; i < n; i++) {
            while ((size_t)rsPos + kRsT + 1 > fmRe.size()) {
                const size_t drop = (size_t)rsPos;
                fmRe.erase(fmRe.begin(), fmRe.begin() + (std::ptrdiff_t)drop); fmIm.erase(fmIm.begin(), fmIm.begin() + (std::ptrdiff_t)drop);
                rsPos -= (double)drop;
                addFrame();
            }
            const size_t j = (size_t)rsPos;
            int p = (int)((rsPos - (double)j) * kRsP + 0.5);
            const size_t j2 = p == kRsP ? j + 1 : j;
            if (p == kRsP) p = 0;
            const float* w = &rsTab[(size_t)p * kRsT];
            float z[2];
            genutil::dot2(w, &fmRe[j2], &fmIm[j2], kRsT, z);
            out[i] = cf32(z[0], z[1]);
            rsPos += rsStep;
        }
    }

    std::vector<float> halfBandTaps() const {   // the sample half way between two (windowed sinc, one side)
        std::vector<float> h(kUpH);
        double s = 0;
        for (int k = 0; k < kUpH; k++) { const double tau = k + 0.5; h[(size_t)k] = (float)(dsp::sinc(tau * 0.92) * 0.92 * kaiserW(tau / (kUpH + 0.5), 6.0)); s += 2 * h[(size_t)k]; }
        for (float& v : h) v = (float)(v / s);
        return h;
    }
    std::vector<float> radioTaps(int L, int P) const {   // the radio's filter and the output rate: P phases of 2 L taps
        const double bw = c.radioBwHz > 0 ? c.radioBwHz : std::min(0.96 * c.rate, 36e6), fcN = 0.5 * bw / kFm;   // cut-off in cycles per input sample
        std::vector<float> tab((size_t)P * 2 * L);
        for (int p = 0; p < P; p++) {
            const double fr = (double)p / P;
            double s = 0;
            for (int t = 0; t < 2 * L; t++) {
                const double tau = (t - (L - 1)) - fr, v = 2 * fcN * dsp::sinc(2 * fcN * tau) * kaiserW(tau / L, 7.0);
                tab[(size_t)p * 2 * L + t] = (float)v; s += v;
            }
            for (int t = 0; t < 2 * L; t++) tab[(size_t)p * 2 * L + t] = (float)(tab[(size_t)p * 2 * L + t] / s);
        }
        return tab;
    }

    // ------------------------------------------------------------ FM and the radio
    void buildRf() {
        const size_t N = bb.size();
        // pre-emphasis around the clamp level, settled by a first pass round the loop
        std::vector<float> x(N);
        Iir1 pre = preEmphasis(kClockHz);
        for (int pass = 0; pass < 2; pass++)
            for (size_t i = 0; i < N; i++) { const float y = c.preEmphasis ? pre.run(bb[i] - 0.5f) : bb[i] - 0.5f; if (pass) x[i] = y; }
        if (c.dispersal) {   // 25 Hz triangle, frame synchronous
            const double a = 0.5 * kDispersalHzPp / kDevHzPerV;
            const size_t fr = (size_t)kLineSamples * kLines;
            for (size_t i = 0; i < N; i++) {
                const double ph = (double)(i % fr) / (double)fr;
                x[i] += (float)(a * (ph < 0.5 ? 4 * ph - 1 : 3 - 4 * ph));
            }
        }
        // x2 up to 40.5 Msps (windowed sinc, cyclic)
        const int H = kUpH;
        const std::vector<float> h = halfBandTaps();
        const size_t N2 = 2 * N;
        std::vector<cf32> fm(N2);
        double ph = 0;
        const double kph = 2 * kPi * kDevHzPerV / kFm;
        for (size_t n = 0; n < N; n++) {
            for (int half = 0; half < 2; half++) {
                double v;
                if (!half) v = x[n];
                else {
                    double s = 0;
                    for (int k = 0; k < H; k++) s += h[(size_t)k] * (x[(n + N - (size_t)k) % N] + x[(n + 1 + (size_t)k) % N]);
                    v = s;
                }
                fm[2 * n + (size_t)half] = cf32((float)std::cos(ph), (float)std::sin(ph));
                ph += kph * v;
            }
            if (ph > 1e4 || ph < -1e4) { /* keep precision: fold whole turns */ const double t = std::floor(ph / (2 * kPi)) * 2 * kPi; ph -= t; }
        }
        loopRot = std::polar(1.0, ph);   // the phase the loop leaves behind (mod 2 pi)
        if (c.invert) { for (auto& z : fm) z = std::conj(z); loopRot = std::conj(loopRot); }
        // the radio's filter and the output rate (cyclic, the FM phase carried across the wrap)
        const int L = 24, P = 256;
        const std::vector<float> tab = radioTaps(L, P);
        const double loopSec = (double)N / kClockHz;
        const size_t M = (size_t)std::llround(loopSec * c.rate);
        loop.assign(M, cf32(0, 0));
        const double ratio = kFm / c.rate;
        const std::complex<float> rotF((float)loopRot.real(), (float)loopRot.imag()), rotB = std::conj(rotF);
        double pw = 0;
        for (size_t m = 0; m < M; m++) {
            const double u = (double)m * ratio;
            const long j0 = (long)std::floor(u);
            const int p = std::min(P - 1, (int)((u - j0) * P + 0.5));
            const float* w = &tab[(size_t)p * 2 * L];
            cf32 acc(0, 0);
            for (int t = 0; t < 2 * L; t++) {
                long j = j0 - (L - 1) + t;
                cf32 z;
                if (j < 0) z = fm[(size_t)(j + (long)N2)] * rotB;
                else if (j >= (long)N2) z = fm[(size_t)(j - (long)N2)] * rotF;
                else z = fm[(size_t)j];
                acc += w[t] * z;
            }
            loop[m] = acc;
            pw += std::norm(acc);
        }
        const float g = (float)(1.0 / std::sqrt(pw / (double)M + 1e-20));
        for (auto& z : loop) z *= g;
    }

    void generate(cf32* out, size_t n) {
        // the carrier offset and the phase the loop leaves behind, as one float rotator (renormalised now and then)
        const cf32 w((float)std::cos(2 * kPi * c.cfoHz / c.rate), (float)std::sin(2 * kPi * c.cfoHz / c.rate));
        const cf32 lr((float)loopRot.real(), (float)loopRot.imag());
        cf32 r = rot;
        const float a = (float)c.amp;
        if (streaming) {
            pull(out, n);
            const float g = a * gain;
            if (c.cfoHz == 0) for (size_t i = 0; i < n; i++) out[i] *= g;
            else for (size_t i = 0; i < n; i++) { out[i] *= r * g; r *= w; if ((++nrm & 1023) == 0) r /= std::abs(r); }
        } else for (size_t i = 0; i < n; i++) {
            out[i] = loop[pos] * r * a;
            r *= w;
            if (++pos == loop.size()) { pos = 0; r *= lr; }
            if ((++nrm & 1023) == 0) r /= std::abs(r);
        }
        rot = r;
        if (sigma > 0) noise->add(out, n, sigma);
    }
};

MacGenerator::MacGenerator(const MacGenConfig& c) : p_(std::make_unique<Impl>(c)) {}
MacGenerator::~MacGenerator() = default;
void MacGenerator::generate(cf32* out, size_t n) { p_->generate(out, n); }
const std::vector<float>& MacGenerator::baseband() const { return p_->bb; }
int MacGenerator::loopFrames() const { return p_->c.loopFrames; }
void MacGenerator::referenceFrame(int k, std::vector<uint8_t>& rgba) const { p_->card->referenceFrame(k / 25.0, (uint64_t)k, rgba); }
double MacGenerator::noiseSigma(const MacGenConfig& c) {
    // carrier power amp^2 against the noise in 27 MHz; white over the output rate
    return c.amp * std::sqrt(c.rate / 27e6 / std::pow(10.0, c.snrDb / 10.0));
}

namespace {
class MacSynth : public ModeSynth {
public:
    MacSynth(const SynthConfig& cfg, double fs) {
        MacGenConfig c;
        c.rate = fs;
        c.variant = cfg.modeOpt[0] == 1 ? kD : kD2;
        c.scrambled = cfg.modeOpt[1] != 0;
        c.wide = cfg.modeOpt[2] != 0;
        c.pattern = std::max(0, std::min(2, cfg.modeOpt[3]));
        if (cfg.modeVal[0] > 0) c.toneHz = cfg.modeVal[0];
        c.snrDb = cfg.snrDb;
        c.cfoHz = cfg.cfoHz;
        c.sound.stereo = cfg.modeOpt[4] & 1; c.sound.high = !(cfg.modeOpt[4] & 2); c.sound.linear = cfg.modeOpt[4] & 4; c.sound.level2 = cfg.modeOpt[4] & 8;
        c.teletext = cfg.modeOpt[5] != 0;
        gen_ = std::make_unique<MacGenerator>(c);
        fs_ = fs;
    }
    explicit MacSynth(const MacGenConfig& c) : gen_(std::make_unique<MacGenerator>(c)), fs_(c.rate) {}
    double sampleRate() const override { return fs_; }
    void generate(cf32* out, size_t n) override { gen_->generate(out, n); }
private:
    std::unique_ptr<MacGenerator> gen_;
    double fs_;
};
} // namespace

std::unique_ptr<ModeSynth> makeMacTxSynth(const MacGenConfig& c) {
    if (c.rate < 8e6) return nullptr;
    return std::make_unique<MacSynth>(c);
}

std::unique_ptr<ModeSynth> makeMacSynth(const SynthConfig& cfg, double sampleRate) {
    if (sampleRate < 8e6) return nullptr;
    return std::make_unique<MacSynth>(cfg, sampleRate);
}

} // namespace dect2
