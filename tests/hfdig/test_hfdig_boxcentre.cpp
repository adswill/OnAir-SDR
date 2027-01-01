// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Where the blue channel box sits relative to the dial (boxCentreOffsetMhz, hf_demod.h): the sideband modes listen 200 .. 3800 Hz above the dial
// in USB (below in LSB), so their box lies on that side; every other mode, and NFM / AM, keeps the box centred on the dial.
#include "dect2/audio/hf_demod.h"
#include "dect2/hfdig/hfdig_rx.h"
#include <cmath>
#include "../common/test_util.h"
using namespace dect2;

int main() {
    const double bw = hfdigTuning().bandwidthMhz;   // 3 kHz
    const int hf = hfdigTuning().stdMode;
    CHECK(hf == 27 && std::fabs(bw - 0.003) < 1e-12, "hfdig tuning: std %d, width %g", hf, bw);
    // USB: the box covers dial .. dial + width, so the whole audio band 0 .. 3 kHz is inside it
    const double c = boxCentreOffsetMhz(hf, HfDemodUsb, bw);
    CHECK(std::fabs(c - bw / 2) < 1e-12, "USB centre %g", c);
    CHECK(std::fabs(c - bw / 2) < 1e-12 && std::fabs((c + bw / 2) - bw) < 1e-12, "USB box edges %g .. %g", c - bw / 2, c + bw / 2);
    // LSB: the mirror image
    CHECK(std::fabs(boxCentreOffsetMhz(hf, HfDemodLsb, bw) + bw / 2) < 1e-12, "LSB centre");
    // NFM and AM listen on both sides of the dial
    CHECK(boxCentreOffsetMhz(hf, HfDemodNfm, bw) == 0, "NFM centred");
    CHECK(boxCentreOffsetMhz(hf, HfDemodAm, bw) == 0, "AM centred");
    // every receiver on the sideband front end: USB above, LSB below
    for (int m : {27, 51, 142, 205, 207, 239, 240, 241}) {
        CHECK(sidebandBoxMode(m), "mode %d is a sideband box", m);
        CHECK(boxCentreOffsetMhz(m, HfDemodUsb, 0.004) > 0 && boxCentreOffsetMhz(m, HfDemodLsb, 0.004) < 0, "mode %d sides", m);
    }
    // modes whose box is truly centred are unchanged: DVB-T/T2, ATSC, DAB, DRM (12), airband (28), DVB-C (42), the general receiver (57) ...
    for (int m : {2, 3, 8, 9, 10, 11, 12, 13, 28, 42, 44, 57}) {
        CHECK(!sidebandBoxMode(m), "mode %d must stay centred", m);
        CHECK(boxCentreOffsetMhz(m, HfDemodUsb, 8.0) == 0 && boxCentreOffsetMhz(m, HfDemodLsb, 8.0) == 0, "mode %d moved", m);
    }
    // no width, no box
    CHECK(boxCentreOffsetMhz(hf, HfDemodUsb, 0) == 0, "zero width");
    CHECK(boxWidthMhz(hf, HfDemodUsb, bw) == bw && boxWidthMhz(hf, HfDemodLsb, bw) == bw, "sideband width");
    CHECK(boxWidthMhz(hf, HfDemodNfm, bw) == 0.0125 && boxWidthMhz(hf, HfDemodAm, bw) == 0.006, "FM and AM width");
    CHECK(boxWidthMhz(13, HfDemodNfm, 8.0) == 8.0, "another mode keeps its width");
    printf("%s\n", fails ? "FAILED" : "all passed");
    return fails ? 1 : 0;
}
