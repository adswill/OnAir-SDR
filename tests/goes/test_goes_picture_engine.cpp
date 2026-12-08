// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What picking GOES HRIT with its test signal shows: the engine runs with the test signal as the app sets it up (the mode's sample
// rate, default test signal settings), and the pictures of the products must be the ones sent. Prints when the first picture is there.
#include "dect2/goes/goes_rx.h"
#include "dect2/goes/goes_gen.h"
#include "dect2/hdr/hdr_maps.h"
#include "dect2/engine/engine.h"
#include <chrono>
#include <cstdio>
#include <thread>
using namespace dect2;
#include "../common/test_util.h"

int main() {
    const ModeTuning mt = goesTuning();
    Engine e;
    DeviceInfo dev;
    TuneSettings t;
    t.centerHz = mt.defMhz * 1e6;
    t.bandwidthMhz = mt.bandwidthMhz;
    t.sampleRate = mt.sampleRate;
    t.synth.mode = mt.stdMode;
    FileOptions fo;
    e.setStandard(mt.stdMode);
    CHECK(e.start(dev, t, fo), "engine start");
    int fw = 0, fh = 0, mw = 0, mh = 0;
    const std::vector<uint8_t> full = goesTestFullDisk(fw, fh), meso = goesTestMeso(mw, mh);
    RxTelemetry rx;
    uint64_t seq = 0;
    double first = -1;
    bool fullOk = false, mesoOk = false, jpegOk = false;
    const auto t0 = std::chrono::steady_clock::now();
    auto elapsed = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };
    while (elapsed() < 30.0 && !(fullOk && mesoOk && jpegOk)) {
        if (e.latestRx(rx, seq)) {
            seq = rx.seq;
            for (const auto& p : rx.goes.products) {
                std::lock_guard<std::mutex> lk(p->mu);
                if (!p->complete) continue;
                if (p->w == fw && p->h == fh && p->pix == full) fullOk = true;
                else if (p->w == mw && p->h == mh && p->pix == meso) mesoOk = true;
                else if (p->w == 0 && p->hdr.noaaCompression == 2) {   // the relayed JPEG, decoded as the picture panel does on Linux and Windows
                    int w = 0, h = 0;
                    std::vector<uint8_t> px;
                    jpegOk = hdr::decodePicture(p->data.data(), p->data.size(), w, h, px) && w > 0 && h > 0;
                } else continue;
                if (first < 0) first = elapsed();
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    e.stop();
    printf("  first picture after %.2f s, all after at most %.2f s\n", first, elapsed());
    CHECK(fullOk, "full disk picture");
    CHECK(mesoOk, "mesoscale picture");
    CHECK(jpegOk, "relayed JPEG picture");
    CHECK(first >= 0 && first < 5.0, "first picture after %.2f s", first);
    printf(fails ? "goes picture engine: %d FAILED\n" : "goes picture engine: all passed\n", fails);
    return fails ? 1 : 0;
}
