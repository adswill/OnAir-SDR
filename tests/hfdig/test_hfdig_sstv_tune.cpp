// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// SSTV anywhere in the box: the decoder finds the leader tone in the audio and moves its mixer to it, so a picture comes out wherever the
// signal sits in the audio, not only at the nominal 1900 Hz leader. Robot 36 with the leader at 1900 Hz plus -1000 .. +1250 Hz (the whole
// signal stays inside the 8 kHz audio: the leader plus 400 Hz is the top tone); a second picture at another place after the first, with
// the same decoder; and controls: noise only and a steady carrier give no picture.
#include "dect2/hfdig/hfdig_gen.h"
#include "dect2/hfdig/hfdig_sstv.h"
#include "dect2/engine/modes.h"
#include "../../core/src/hfdig/hfdig_sstv_modes.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

namespace {

struct Noise {
    uint64_t s = 777;
    double u() { s = s * 6364136223846793005ULL + 1442695040888963407ULL; return ((s >> 11) + 0.5) / 9007199254740992.0; }
    double g() { return std::sqrt(-2 * std::log(u())) * std::cos(6.283185307179586 * u()); }
};

int robot36() {
    for (int m = 0; m < sstvModeCount(); m++) if (std::string(sstvModeInfo(m).name) == "Robot 36") return m;
    return 0;
}

// feeds one picture of the test signal at `off` Hz into `dec` until the picture count reaches `want` (or the time is up)
HfdigSstvTelemetry feed(HfdigSstv& dec, double off, uint64_t want, double maxSec, Noise& nz) {
    SynthConfig cfg;
    cfg.modeOpt[1] = robot36();
    cfg.modeVal[0] = off;
    auto gen = makeSstvTestAudio(cfg);
    const double sigma = std::sqrt(0.125 / std::pow(10.0, 25.0 / 10.0) * 4000.0 / 3000.0);
    std::vector<float> buf(800);
    HfdigSstvTelemetry t;
    for (int blk = 0; blk < (int)(maxSec * 10); blk++) {
        gen->generate(buf.data(), buf.size());
        for (float& v : buf) v += (float)(sigma * nz.g());
        dec.feedAudio(buf.data(), buf.size());
        if (blk % 10 == 0) { dec.telemetry(t); if (t.picturesDone >= want) break; }
    }
    dec.telemetry(t);
    return t;
}

double mae(const HfdigSstvTelemetry& t) {
    const SstvModeInfo& mi = sstvModeInfo(robot36());
    std::vector<uint8_t> ref;
    sstvTestPicture(mi.width, mi.height, ref);
    if (!t.image || t.image->rgb.size() != ref.size()) return 255;
    double s = 0;
    for (size_t i = 0; i < ref.size(); i++) s += std::abs((int)t.image->rgb[i] - (int)ref[i]);
    return s / (double)ref.size();
}

} // namespace

int main() {
    const SstvModeInfo& mi = sstvModeInfo(robot36());
    const double sec = 0.4 + 0.91 + mi.lineMs * mi.height / 1000.0 + 5;
    for (double off : {0.0, -500.0, 500.0, -1000.0, 1000.0, 1250.0, -250.0, 250.0}) {
        auto dec = makeSstvDecoder();
        Noise nz;
        const HfdigSstvTelemetry t = feed(*dec, off, 1, sec, nz);
        const double e = mae(t);
        printf("offset %+6.0f Hz: pictures %llu VIS %d mean error %.2f\n", off, (unsigned long long)t.picturesDone, t.visCode, e);
        CHECK(t.picturesDone >= 1 && t.visCode == mi.vis, "offset %+.0f Hz: %llu pictures, VIS %d", off, (unsigned long long)t.picturesDone, t.visCode);
        CHECK(e < 14, "offset %+.0f Hz: mean error %.2f", off, e);
    }
    {   // the same decoder, a second signal at another place
        auto dec = makeSstvDecoder();
        Noise nz;
        feed(*dec, 600, 1, sec, nz);
        const HfdigSstvTelemetry t = feed(*dec, -700, 2, sec, nz);
        printf("second picture at -700 Hz after one at +600 Hz: pictures %llu\n", (unsigned long long)t.picturesDone);
        CHECK(t.picturesDone >= 2, "second picture: %llu pictures", (unsigned long long)t.picturesDone);
    }
    {   // controls: noise only, and a steady carrier (no header), give no picture
        for (int kind = 0; kind < 2; kind++) {
            auto dec = makeSstvDecoder();
            Noise nz;
            std::vector<float> buf(800);
            double ph = 0;
            for (int blk = 0; blk < 600; blk++) {
                for (float& v : buf) {
                    ph += 2 * 3.141592653589793 * 2600.0 / 8000.0;
                    v = (float)(0.05 * nz.g()) + (kind ? 0.4f * (float)std::sin(ph) : 0.f);
                }
                dec->feedAudio(buf.data(), buf.size());
            }
            HfdigSstvTelemetry t;
            dec->telemetry(t);
            CHECK(t.picturesDone == 0 && !t.image, "%s: %llu pictures", kind ? "steady carrier" : "noise", (unsigned long long)t.picturesDone);
        }
    }
    return testSummary("hfdig_sstv_tune");
}
