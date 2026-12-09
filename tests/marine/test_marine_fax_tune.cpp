// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Weather fax anywhere in the channel: the signal at 15 dB SNR in 3 kHz moved by a sweep of offsets up to 4 kHz either way (and
// drifting while the picture comes in) decodes as well as at the exact tuning; noise alone and a steady carrier give no picture.
#include "dect2/marine/marine_rx.h"
#include "dect2/common/stable_random.h"
#include "../data/marine/fax/fax_util.h"
#include <cmath>
#include <complex>
#include <cstdio>
#include <random>
#include <vector>
#include "dect2/common/mathconst.h"
using namespace dect2;

#include "../common/test_util.h"

namespace {
using dect2::math::kPi;
constexpr double kAudio = 12000, kRate = 250000;
constexpr double kOffset = -20000;           // the channel sits tuneOffsetHz below the radio's centre, as in the engine

// The station's audio, `skip` seconds into the transmission, `secs` long, its clock `ppm` fast
std::vector<float> stationAudio(double skip, double secs, double ppm, int ioc = 576) {
    FaxAudioSource src(kAudio * (1.0 + ppm * 1e-6), ioc, 120, 800, 5);
    src.setTiming(5, 12, 5, 10);
    std::vector<float> a((size_t)((skip + secs) * kAudio));
    src.generate(a.data(), a.size());
    a.erase(a.begin(), a.begin() + (long)(skip * kAudio));
    return a;
}

// Real USB audio -> the complex signal of the sideband (positive frequencies only): mix the 1900 Hz centre to 0, low-pass, mix back
std::vector<std::complex<float>> analytic(const std::vector<float>& a) {
    const int N = 161, h = N / 2;
    std::vector<double> t(N);
    double sum = 0;
    for (int i = 0; i < N; i++) {
        const double m = i - h, fc = 1300.0 / kAudio;
        const double s = m == 0 ? 2 * fc : std::sin(2 * kPi * fc * m) / (kPi * m);
        t[i] = s * (0.42 - 0.5 * std::cos(2 * kPi * i / (N - 1)) + 0.08 * std::cos(4 * kPi * i / (N - 1)));
        sum += t[i];
    }
    for (double& v : t) v /= sum;
    std::vector<std::complex<double>> b(a.size());
    for (size_t n = 0; n < a.size(); n++) b[n] = std::polar(1.0, -2 * kPi * 1900.0 * n / kAudio) * (double)a[n];
    std::vector<std::complex<float>> out(a.size());
    for (size_t n = 0; n < a.size(); n++) {
        std::complex<double> y = 0;
        for (int i = 0; i < N; i++) { const long k = (long)n - i + h; if (k >= 0 && k < (long)a.size()) y += t[i] * b[(size_t)k]; }
        out[n] = std::complex<float>(std::polar(2.0, 2 * kPi * 1900.0 * n / kAudio) * y);
    }
    return out;
}

struct Result { FaxStatus st; FaxImage img; MarineTelemetry tel; };

// The sideband at the radio's rate: the dial at kOffset, the signal `mistuneHz` above where it should be, white noise for `snrDb` in 3 kHz
Result receive(const std::vector<std::complex<float>>& u, double dialHz, int service, double mistuneHz, double snrDb, double driftHz = 0, bool noiseOnly = false, double toneHz = 0) {
    MarineReceiver rx;
    rx.configure(kRate);
    rx.setSignalOffset(kOffset);
    rx.setService(service);
    rx.setFrequencyHz(dialHz);
    std::mt19937 rng(11);
    dect2::normal_distribution<float> g(0.f, 1.f);
    double pw = 0;
    for (size_t i = 0; i < u.size(); i += 7) pw += std::norm(u[i]);
    pw /= (double)(u.size() / 7);
    const float amp = (float)(0.2 / std::sqrt(pw));
    const double noisePow = 0.04 * kRate / 3000.0 / std::pow(10.0, snrDb / 10.0);
    const float sigma = (float)std::sqrt(noisePow / 2);
    const double step = kAudio / kRate;
    const size_t total = (size_t)((double)(u.size() - 3) / step);
    std::vector<cf32> buf(65536);
    double ph = 0;
    const double driftPerSample = driftHz / (double)total;
    size_t done = 0;
    while (done < total) {
        const size_t n = std::min(buf.size(), total - done);
        for (size_t i = 0; i < n; i++) {
            const double pos = (double)(done + i) * step;
            const size_t k = (size_t)pos;
            const float fr = (float)(pos - (double)k);
            const std::complex<float> v = u[k] + fr * (u[k + 1] - u[k]);
            const std::complex<float> lo((float)std::cos(ph), (float)std::sin(ph));
            ph += 2 * kPi * (kOffset + mistuneHz + driftPerSample * (double)(done + i)) / kRate; if (ph > kPi) ph -= 2 * kPi; else if (ph < -kPi) ph += 2 * kPi;
            cf32 sig = amp * v * lo;
            if (noiseOnly) sig = cf32{0.f, 0.f};
            if (toneHz != 0) {
                const double tp = 2 * kPi * (kOffset + toneHz) * (double)(done + i) / kRate;
                sig = 0.2f * cf32{(float)std::cos(tp), (float)std::sin(tp)};
            }
            buf[i] = sig + cf32{sigma * g(rng), sigma * g(rng)};
        }
        rx.feed(buf.data(), n);
        done += n;
    }
    Result r;
    r.st = rx.faxStatus();
    uint64_t seq = 0;
    rx.latestImage(r.img, seq);
    rx.telemetry(r.tel, 0);
    return r;
}

// Where the decoded picture belongs in the chart: the chart row of decoded row 0 and the sideways shift (the line start is not known
// without the phasing). Then the quality of the whole picture, rolled into place.
faxt::Quality locate(const FaxImage& img, int rowGuess, int& row0, int& shift) {
    const int W = img.width;
    const FaxImage ref = faxTestChart(W, 800, 5);
    double best = -1;
    row0 = rowGuess; shift = 0;
    const int probe = std::min(img.height - 1, 40);
    for (int r0 = rowGuess - 12; r0 <= rowGuess + 12; r0++) {
        if (r0 + probe >= 800 || r0 < 0) continue;
        // a cyclic correlation of a few rows over every shift
        for (int s = 0; s < W; s += 1) {
            double acc = 0;
            for (int pr : {probe / 4, probe / 2, probe}) {
                const uint8_t* d = &img.pix[(size_t)pr * W];
                const uint8_t* q = &ref.pix[(size_t)(r0 + pr) * W];
                for (int x = 0; x < W; x += 3) acc += (d[(x + s) % W] - 128.0) * (q[x] - 128.0);
            }
            if (acc > best) { best = acc; row0 = r0; shift = s; }
        }
    }
    FaxImage rolled = img;
    for (int r = 0; r < img.height; r++)
        for (int x = 0; x < W; x++) rolled.pix[(size_t)r * W + x] = img.pix[(size_t)r * W + (x + shift) % W];
    const int rows = std::min(img.height - 2, 800 - row0);
    FaxImage cut; cut.width = W; cut.height = rows;
    cut.pix.assign(ref.pix.begin() + (long)row0 * W, ref.pix.begin() + (long)(row0 + rows) * W);
    return faxt::compare(rolled, cut, 0);
}


// Picture quality of one run; the first row after the phasing is a white line.
struct Q { bool locked = false; double corr = 0; int lines = 0, state = 0, width = 0, ioc = 0, lpm = 0; };
Q quality(Result r) {
    Q q;
    q.state = r.st.state; q.lines = r.st.lines; q.width = r.img.width; q.ioc = r.st.ioc; q.lpm = r.st.lpm;
    q.locked = r.st.state == 2;
    if (r.img.height > 1) {
        r.img.pix.erase(r.img.pix.begin(), r.img.pix.begin() + r.img.width);
        r.img.height--;
    }
    int row0 = 0, shift = 0;
    if (r.img.width > 0 && r.img.height > 40) q.corr = locate(r.img, 0, row0, shift).meanCorr;
    return q;
}
} // namespace

int main() {
    const double dial = 7880e3 - 1900.0;
    const auto u = analytic(stationAudio(0, 70, 0));
    const Q q0 = quality(receive(u, dial, 3, 0, 15.0));
    printf("exact tuning: state %d lines %d width %d correlation %.3f\n", q0.state, q0.lines, q0.width, q0.corr);
    CHECK(q0.locked && q0.width == 1809 && q0.lines >= 60 && q0.corr > 0.7, "exact tuning: state %d width %d lines %d corr %.3f", q0.state, q0.width, q0.lines, q0.corr);
    // The signal anywhere in the 10 kHz channel (the carrier moved by up to 4 kHz either way), awkward offsets included.
    const double offs[] = {-3900, -2777, -1500, -777, -333, -173, -90, 90, 157, 400, 1000, 1777, 2345, 3600, 4000};
    for (double m : offs) {
        const Q q = quality(receive(u, dial, 3, m, 15.0));
        printf("offset %+6.0f Hz: state %d lines %d width %d ioc %d lpm %d correlation %.3f\n", m, q.state, q.lines, q.width, q.ioc, q.lpm, q.corr);
        CHECK(q.locked && q.width == 1809 && q.lpm == 120, "offset %+.0f: state %d width %d lpm %d", m, q.state, q.width, q.lpm);
        CHECK(q.lines >= 55, "offset %+.0f: %d lines", m, q.lines);
        CHECK(q.corr > 0.7 && q.corr > q0.corr - 0.1, "offset %+.0f: correlation %.3f (exact %.3f)", m, q.corr, q0.corr);
    }
    // The carrier drifts while the picture comes in (total change over the run), starting off tune.
    for (double d : {30.0, -150.0, 150.0}) {
        const Q q = quality(receive(u, dial, 3, -1200, 15.0, d));
        printf("drift %+5.0f Hz from -1200: state %d lines %d correlation %.3f\n", d, q.state, q.lines, q.corr);
        CHECK(q.locked && q.lines >= 55 && q.corr > 0.7 && q.corr > q0.corr - 0.1, "drift %+.0f: state %d lines %d corr %.3f", d, q.state, q.lines, q.corr);
    }
    {   // IOC 288
        const auto u2 = analytic(stationAudio(0, 70, 0, 288));
        for (double m : {0.0, -2111.0, 1333.0}) {
            const Q q = quality(receive(u2, dial, 3, m, 15.0));
            printf("IOC 288 offset %+6.0f Hz: state %d lines %d width %d ioc %d correlation %.3f\n", m, q.state, q.lines, q.width, q.ioc, q.corr);
            CHECK(q.locked && q.ioc == 288 && q.lines >= 55, "IOC 288 offset %+.0f: state %d ioc %d lines %d", m, q.state, q.ioc, q.lines);
            CHECK(q.corr > 0.6, "IOC 288 offset %+.0f: correlation %.3f", m, q.corr);
        }
    }
    {   // negative controls: noise alone, and noise with a steady carrier, give no picture
        const Q a = quality(receive(u, dial, 3, 0, 15.0, 0, true));
        printf("noise only: state %d lines %d\n", a.state, a.lines);
        CHECK(!a.locked && a.lines == 0, "noise only: state %d lines %d", a.state, a.lines);
        for (double t : {1900.0, -2600.0, 3300.0}) {
            const Q c = quality(receive(u, dial, 3, 0, 15.0, 0, true, t));
            printf("steady carrier at %+.0f Hz: state %d lines %d\n", t, c.state, c.lines);
            CHECK(!c.locked && c.lines == 0, "steady carrier %+.0f: state %d lines %d", t, c.state, c.lines);
        }
    }
    if (fails || faxt::fails) { printf("%d FAILED\n", fails + faxt::fails); return 1; }
    printf("ok\n");
    return 0;
}
