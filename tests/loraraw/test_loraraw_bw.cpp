// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// LoRa (raw): every standard bandwidth (7.8 ... 500 kHz and the 2.4 GHz 203 / 406 / 812 kHz set), fixed and in the automatic search.
#include "dect2/loraraw/loraraw_gen.h"
#include "dect2/loraraw/loraraw_rx.h"
#include "dect2/loraraw/loraraw_tel.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

static LoraRawGenFrame frame(int sf, double bw, const char* text) {
    LoraRawGenFrame f;
    f.p.sf = sf; f.p.bwHz = bw; f.p.cr = 5; f.p.crc = true; f.p.syncWord = 0x12; f.p.preamble = 8;
    f.p.ldro = lora::autoLdro(sf, bw);
    f.payload.assign(text, text + std::strlen(text));
    return f;
}

static LoraRawTelemetry run(const LoraRawGenFrame& f, const LoraRawSettings& s, double rate) {
    LoraRawGenConfig c;
    c.rate = rate; c.snrDb = 30; c.loop = false; c.frames = {f};
    LoraRawGenerator g(c);
    LoraRawReceiver r;
    r.configure(rate);
    r.setSignalOffset(0);
    r.setSettings(s);
    const double secs = lora::airSeconds(f.p, f.payload.size()) + 0.4;
    std::vector<cf32> buf(16384);
    const size_t total = (size_t)(secs * rate);
    for (size_t done = 0; done < total; done += buf.size()) { g.generate(buf.data(), buf.size()); r.feed(buf.data(), buf.size()); }
    LoraRawTelemetry t;
    r.telemetry(t, 0);
    return t;
}

int main() {
    // the code table: exact bandwidths, snapping, indexes
    CHECK(std::fabs(loraRawBwHz(8) - 7812.5) < 1e-6 && std::fabs(loraRawBwHz(41) - 125e3 / 3) < 1e-6 && loraRawBwHz(62) == 62500.0 && loraRawBwHz(500) == 500e3, "bandwidth table");
    CHECK(loraRawBwCode(7) == 8 && loraRawBwCode(10) == 10 && loraRawBwCode(100) == 125 && (loraRawBwCode(1000) == 812 || loraRawBwCode(1000) == 1625), "snap");
    CHECK(loraRawBwCode(200) == 203 && loraRawBwCode(400) == 406, "2.4 GHz snap");
    CHECK(loraRawBwIndex(7812.5) == 0 && loraRawBwIndex(125e3) == 7 && loraRawBwIndex(1625e3) == 13, "index");
    {   // every bandwidth fixed
        for (int code : {8, 10, 15, 20, 31, 41, 62, 125, 250, 500, 203, 406, 812}) {
            const double bw = loraRawBwHz(code);
            const int sf = bw < 20e3 ? 7 : 8;
            LoraRawSettings s;
            s.autoSf = false; s.sf = sf; s.autoBw = false; s.bwKhz = code;
            const double rate = std::max(1e6, 4.0 * bw);
            const LoraRawTelemetry t = run(frame(sf, bw, "OnAir bw test"), s, rate);
            bool ok = false;
            for (const auto& f : t.log) if (f.ascii.find("OnAir bw test") != std::string::npos && std::fabs(f.bwHz - bw) < 1) ok = true;
            CHECK(ok && t.blocksOk == 1, "fixed %.1f kHz: %llu good", bw / 1e3, (unsigned long long)t.blocksOk);
        }
    }
    {   // automatic search: 62.5 kHz is searched by default, the narrower ones only on request
        const LoraRawGenFrame f62 = frame(7, 62500, "auto 62.5");
        LoraRawSettings s;
        s.autoSf = false; s.sf = 7;
        const LoraRawTelemetry t = run(f62, s, 1e6);
        CHECK(t.blocksOk == 1, "auto 62.5 kHz: %llu good", (unsigned long long)t.blocksOk);
        const LoraRawGenFrame f31 = frame(7, 31250, "auto 31.25");
        const LoraRawTelemetry n0 = run(f31, s, 1e6);
        CHECK(n0.blocksOk == 0, "31.25 kHz must not be searched without autoNarrow");
        s.autoNarrow = true;
        const LoraRawTelemetry n1 = run(f31, s, 1e6);
        CHECK(n1.blocksOk == 1, "auto narrow 31.25 kHz: %llu good", (unsigned long long)n1.blocksOk);
    }
    return testSummary("loraraw_bw");
}
