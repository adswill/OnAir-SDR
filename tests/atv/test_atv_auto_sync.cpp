// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Analog TV, the picture sync without any setting, on signals as real equipment sends them: a line rate that is off, a field sync without
// serrations, the pictures of game consoles and home computers whose fields all begin alike (240p, 288p), 525 lines at nearly the line period
// of 625. The composite video is written here (the generator only makes standard timing), modulated on a vision carrier with a vestigial
// sideband and a sound carrier beside it. The picture: colour bars above, dark grey below. Where the grey begins says whether the picture rolls.
#include "dect2/atv/atv_testkit.h"
#include <cstdio>
#include <cstring>
using namespace dect2;
using namespace dect2::atvkit;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)

struct Source {
    const char* name;
    int lines = 625;               // the raster: 625 or 525
    double lineUs = 64;
    bool serrated = true;          // broad and equalising pulses; false: one long pulse
    bool alike = false;            // 312 or 262 whole lines a field
    double alikeUntil = 1e9;       // from this second on the fields are interlaced
    int skip = 0;                  // every so many fields one begins without its field sync
};
constexpr double kRate = 10e6, kSecs = 2.5, kWatch = 1.5;      // the pictures after kWatch seconds are judged
constexpr double kGreyFrom = 0.7;                              // the share of the picture's height where the grey begins

static float smoothStep(double x, double rise) {               // 0 to 1 around x = 0
    const double t = x / (1.7 * rise) + 0.5;
    return t <= 0 ? 0.f : t >= 1 ? 1.f : (float)(0.5 - 0.5 * std::cos(M_PI * t));
}
static float window(double x, double w, double rise) { return smoothStep(x, rise) - smoothStep(x - w, rise); }

// the composite video, sample by sample: blanking 0, white 1
struct Writer {
    const Source& s;
    AtvFormat f;
    double fsc, half;
    int64_t g = -1, fieldStart = 0;      // the half line of the last sample, and the one the field began with (its field sync)
    int fieldHalves = 0, fields = 0;
    uint64_t n = 0;
    float yuv[8][3];
    explicit Writer(const Source& src) : s(src) {
        atvMakeFormat(s.lines == 625 ? kAtvG : kAtvM, s.lines == 625 ? kAtvPal : kAtvNtsc, f);
        half = 0.5 * s.lineUs;
        fsc = f.fscHz;                   // the subcarrier crystal is right in all of them, whatever the line rate
        for (int i = 0; i < 8; i++) { float c[3]; atvEbuBar(i, c); atvRgbToYuv(c[0], c[1], c[2], yuv[i][0], yuv[i][1], yuv[i][2]); }
        newField(0);
    }
    void newField(int64_t at) { fieldStart = at; fields++; fieldHalves = s.alike && (double)n / kRate < s.alikeUntil ? s.lines - 1 : s.lines; }
    // the width of the pulse that starts half line h of the field, us (0: none)
    double pulse(int64_t h) const {
        if (h >= fieldHalves) h -= fieldHalves;
        const bool line = ((fieldStart + h) & 1) == 0;
        if (s.skip && fields % s.skip == 0 && h < fieldHalves - f.eqPulses) return line ? f.syncUs : 0;
        if (!s.serrated) return h < f.broadPulses || !line ? 0 : f.syncUs;     // the long pulse is added by itself
        if (h < f.broadPulses) return f.broadUs;
        if (h < f.broadPulses + f.eqPulses || h >= fieldHalves - f.eqPulses) return f.eqUs;
        return line ? f.syncUs : 0;
    }
    float next() {
        const double t = (double)n / kRate * 1e6;
        const int64_t gg = (int64_t)(t / half);
        if (gg != g) { g = gg; if (g - fieldStart >= fieldHalves) newField(g); }
        const double u = t - (double)g * half;
        const int64_t h = g - fieldStart;
        n++;
        double sync = 0;
        if (const double w = pulse(h)) sync += window(u, w, f.syncRiseUs);
        if (!s.serrated && h <= f.broadPulses) sync += window(u + (double)h * half, f.broadPulses * half, f.syncRiseUs);
        if (u > half - 1 && (pulse(h + 1) > 0 || (!s.serrated && h + 1 == fieldHalves))) sync += smoothStep(u - half, f.syncRiseUs);
        float v = (float)(f.syncLevel * std::min(1.0, sync));
        // the line this sample belongs to
        const int64_t lineG = g & ~(int64_t)1, lh = lineG - fieldStart;
        const double x = u + (double)(g - lineG) * half;
        if (lh < 16 || lh > fieldHalves - 8) return v;         // no burst and no picture around the field sync
        const double ph = 2 * M_PI * std::fmod(fsc * 1e-6 * t, 1.0);
        const float vs = f.vSwitch && ((lineG >> 1) & 1) ? -1.f : 1.f;
        if (x > f.burstStartUs - 0.5 && x < f.burstStartUs + 4) {
            const double th = f.pal ? vs * 0.75 * M_PI : M_PI;
            v += (float)f.burstAmp * window(x - f.burstStartUs, f.burstCycles / f.fscHz * 1e6, 0.3) * (float)std::sin(ph + th);
        }
        const int fld = (int)(fieldStart & 1);
        const int64_t k2 = lh - (f.visibleStartH(fld) - f.broadStart[fld]);
        if (k2 < 0 || k2 / 2 >= f.fieldRows) return v;
        // the active part keeps its share of the line
        const double sc = s.lineUs / f.lineUs, xa = x - f.blankEndUs, len = f.activeUs * sc;
        if (xa < -1 || xa > len + 1) return v;
        float y = 0.2f, c = 0;
        if (k2 / 2 < kGreyFrom * f.fieldRows) {
            const int b = std::min(7, std::max(0, (int)(xa / len * 8)));
            y = yuv[b][0];
            c = yuv[b][1] * (float)std::sin(ph) + vs * yuv[b][2] * (float)std::cos(ph);
        }
        return v + window(xa, len, 0.3) * (float)(f.setup + (1 - f.setup) * (y + c));
    }
};

// amplitude modulation, the vestigial sideband filter, the sound carrier, some noise
struct Modulator {
    std::vector<float> hr, hi, x, re, im;
    double vision, sound;
    uint64_t n = 0;
    uint32_t rnd = 1;
    explicit Modulator(const AtvFormat& f) {
        const double lo = -f.vestigialMhz - 0.2, up = std::min(5.0, f.soundSpacingMhz - 0.2), mid = 0.5 * (lo + up), bw = 0.5 * (up - lo);
        const int T = 95;
        for (int i = 0; i < T; i++) {
            const double d = i - T / 2, a = 2 * bw / 10 * d, w = 0.54 + 0.46 * std::cos(2 * M_PI * d / T);
            const double h = 2 * bw / 10 * (d == 0 ? 1 : std::sin(M_PI * a) / (M_PI * a)) * w, p = 2 * M_PI * mid / 10 * d;
            hr.push_back((float)(h * std::cos(p))); hi.push_back((float)(h * std::sin(p)));
        }
        x.assign((size_t)T - 1, 0.f);
        vision = atvVisionOffsetHz(f); sound = atvSoundOffsetHz(f);
    }
    void run(Writer& w, cf32* out, size_t cnt) {
        const size_t T = hr.size();
        const AtvFormat& f = w.f;
        const double m = 1 - f.whitePct / 100;
        x.resize(T - 1 + cnt);
        for (size_t i = 0; i < cnt; i++) x[T - 1 + i] = (float)(0.5 * (1 - m * (w.next() - f.syncLevel) / (1 - f.syncLevel)));
        re.assign(cnt, 0.f); im.assign(cnt, 0.f);
        for (size_t t = 0; t < T; t++) {
            const float a = hr[t], b = hi[t];
            const float* p = &x[T - 1 - t];
            for (size_t i = 0; i < cnt; i++) { re[i] += a * p[i]; im[i] += b * p[i]; }
        }
        for (size_t i = 0; i < cnt; i++, n++) {
            const double pv = 2 * M_PI * std::fmod(vision * (double)n / kRate, 1.0), ps = 2 * M_PI * std::fmod(sound * (double)n / kRate, 1.0);
            const auto noise = [&] { rnd = rnd * 1664525u + 1013904223u; return ((float)(rnd >> 8) / 16777216.f - 0.5f) * 0.01f; };
            const float nr = noise(), ni = noise();
            out[i] = cf32(re[i], im[i]) * cf32((float)std::cos(pv), (float)std::sin(pv)) + 0.1f * cf32((float)std::cos(ps), (float)std::sin(ps)) + cf32(nr, ni);
        }
        std::memmove(x.data(), x.data() + cnt, (T - 1) * sizeof(float));
    }
};

static void check(const Source& s) {
    Writer w(s);
    Modulator mod(w.f);
    AtvReceiver rx;
    rx.setSilent(true);
    rx.configure(kRate);
    std::vector<cf32> buf(65536);
    uint64_t seq = 0, fseq = 0;
    AtvTelemetry tel;
    int pictures = 0, unlocked = 0, lo = 1 << 20, hi = -1;
    double worst = 0, moved = 0;                                // the bars' colours, and the change from picture to picture, of 255
    std::shared_ptr<const AtvFrame> prev;
    for (uint64_t done = 0; done < (uint64_t)(kSecs * kRate);) {
        mod.run(w, buf.data(), buf.size());
        quant8(buf.data(), buf.size());
        rx.feed(buf.data(), buf.size());
        done += buf.size();
        const bool watch = (double)done > kWatch * kRate;
        AtvTelemetry t;
        if (rx.telemetry(t, seq)) { seq = t.seq; tel = t; if (watch && t.state != 2) unlocked++; }
        while (auto p = rx.frame(fseq)) {
            if (!watch) continue;
            pictures++;
            const int W = p->width, H = p->height;
            // where the grey begins below the white bar, on the even and on the odd rows
            for (int odd = 0; odd < 2; odd++) {
                int y = H / 8 * 2 + odd;
                for (double c[3]; y < H; y += 2) { meanRgb(*p, W / 32, y, W * 3 / 32, y + 1, c); if (c[1] < 0.6) break; }
                lo = std::min(lo, y); hi = std::max(hi, y);
            }
            double e = 0;
            for (int i = 0; i < 8; i++) {
                double c[3]; float want[3];
                meanRgb(*p, W * (4 * i + 1) / 32, H / 10, W * (4 * i + 3) / 32, H * 6 / 10, c);
                atvEbuBar(i, want);
                for (int k = 0; k < 3; k++) e += std::fabs(c[k] - want[k]) * 255 / 24;
            }
            worst = std::max(worst, e);
            if (prev && prev->width == W && prev->height == H) {
                double d = 0; size_t c = 0;
                for (int y = H / 20; y < H * 9 / 10; y++) for (int x = W / 20; x < W * 19 / 20; x += 7) { const size_t o = ((size_t)y * W + x) * 4 + 1; d += std::abs((int)p->rgba[o] - (int)prev->rgba[o]); c++; }
                moved = std::max(moved, d / (double)c);
            }
            prev = p;
        }
    }
    const int H = w.f.picH, want = (int)(kGreyFrom * H);
    printf("%-46s state %d, %s, %d lines, %.3f us, %2d pictures, grey from row %d to %d (%d), colour error %.1f, change %.1f\n", s.name, tel.state,
           tel.system.c_str(), tel.lines, tel.lineHz > 0 ? 1e6 / tel.lineHz : 0.0, pictures, lo, hi, want, worst, moved);
    CHECK(tel.state == 2 && !unlocked, "%s: not locked (state %d, %d reports without lock)", s.name, tel.state, unlocked);
    CHECK(tel.lines == s.lines, "%s: %d lines, want %d", s.name, tel.lines, s.lines);
    const bool whole = s.alike && s.alikeUntil > kSecs;         // each field is a picture of its own
    CHECK(pictures >= (whole ? 44 : 22), "%s: only %d pictures in a second", s.name, pictures);
    CHECK(pictures == 0 || (lo >= want - 4 && hi <= want + 4), "%s: the picture is not steady: the grey begins between rows %d and %d, want %d", s.name, lo, hi, want);
    CHECK(pictures == 0 || worst < 12, "%s: the bars are %.1f of 255 off", s.name, worst);
    CHECK(moved < 4, "%s: the picture changes by %.1f of 255 from one to the next", s.name, moved);
}

int main(int argc, char** argv) {
    const double pal = 64, ntsc = 1e6 / (4.5e6 / 286);
    // consoles and home computers count the line in cycles of the subcarrier crystal: 283.5 and 227 1/3 of them, not 283.75 and 227.5
    const double pal283 = 283.5 / 4.43361875, ntsc227 = (227 + 1 / 3.) / (315 / 88.);
    const Source list[] = {
        {"PAL, standard timing", 625, pal},
        {"NTSC, standard timing", 525, ntsc},
        {"PAL, line rate 2 % high", 625, pal / 1.02},
        {"PAL, line rate 2 % low", 625, pal / 0.98},
        {"NTSC, line rate 2 % high", 525, ntsc / 1.02},
        {"NTSC, line rate 2 % low", 525, ntsc / 0.98},
        {"525 lines at 63.9 us", 525, 63.9},
        {"625 lines at 63.6 us", 625, 63.6},
        {"PAL, field sync without serrations", 625, pal, false},
        {"NTSC, field sync without serrations", 525, ntsc, false},
        {"288p, 312 lines", 625, pal283, true, true},
        {"240p, 262 lines", 525, ntsc227, true, true},
        {"288p, field sync without serrations", 625, pal283, false, true},
        {"240p, field sync without serrations", 525, ntsc, false, true},
        {"240p, 525 interlaced lines after 1 s", 525, ntsc, true, true, 1.0},
        {"240p, every 8th field sync missing", 525, ntsc227, true, true, 1e9, 8},
        {"camera: 2 % low, no serrations, 288p", 625, pal / 0.98, false, true},
    };
    int k = 0;
    for (const Source& s : list) { if (argc < 2 || atoi(argv[1]) == k) check(s); k++; }
    printf(fails ? "%d checks failed\n" : "all good\n", fails);
    return fails != 0;
}
