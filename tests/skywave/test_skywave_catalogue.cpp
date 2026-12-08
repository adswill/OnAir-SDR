// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Every station of the Skywave catalogue, made by the Skywave source's mixer: at its listed frequency, and read by OnAir's decoder.
#include "dect2/engine/mode_tuning.h"
#include "dect2/hfdig/hfdig_tel.h"   // HfdigTelemetry, and the FT8 and RTTY decoders
#include "dect2/hfdig/hfdig_rx.h"
#include "dect2/mcp/mcp.h"
#include "dect2/packet/packet_rx.h"
#include "dect2/skywave/skywave_source.h"
#include "dect2/tx/tx.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
#include <sstream>

using namespace dect2;
using namespace dect2::skywave;

static int failed = 0;
#define CHECK(c, ...) do { if (!(c)) { failed++; printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } } while (0)

// The station's signal alone, with the dial on it: the radio is the mode's offset above, as in the app
static void run(const WideSignal& w, const TxModeSpec& m, double secs, double& rate, const std::function<void(const std::vector<cf32>&)>& use) {
    const double centre = w.freqHz + txModeTuneOffsetHz(m);
    rate = std::max(kSourceRateHz, wideRateNeeded(w, centre));
    SignalMixer mixer(1);
    std::vector<cf32> out;
    for (double t = 0; t < secs; t += (double)out.size() / rate) {
        out.assign(1 << 14, cf32(0, 0));
        mixer.mix({w}, centre, rate, 1.0, out, 0);
        use(out);
    }
}

int main() {
    std::ifstream f(ONAIR_SRC "/skywave-engine/engine-host/catalogue.json");
    std::stringstream text;
    text << f.rdbuf();
    mcp::Json list;
    std::string err;
    if (!mcp::parseJson(text.str(), list, err) || !list.isArr() || list.arr.empty()) { printf("FAIL: catalogue.json: %s\n", err.c_str()); return 1; }

    for (const mcp::Json& e : list.arr) {
        const std::string id = e.strOr("id"), modeId = e.strOr("modeId");
        const mcp::Json* params = e.get("params");
        const WideSignal w{id, "", modeId, params ? params->dump() : "{}", e.numOr("freqHz", 0), e.numOr("bandwidthHz", 0), -20};
        const TxModeSpec* m = txModeById(modeId);
        CHECK(m, "%s: no mode %s", id.c_str(), modeId.c_str());
        if (!m) continue;
        CHECK(nearSignals({w}, w.freqHz).size() == 1 && nearSignals({w}, w.freqHz + 5e6).empty(), "%s: made only near the dial", id.c_str());

        // at the listed frequency: the strongest bin of three seconds is within the station's own width of it
        double rate = 0;
        std::vector<cf32> all;
        run(w, *m, 3, rate, [&](const std::vector<cf32>& x) { all.insert(all.end(), x.begin(), x.end()); });
        std::vector<float> db;
        txSpectrumDb(all.data(), all.size(), 8192, db);
        const size_t peak = (size_t)(std::max_element(db.begin(), db.end()) - db.begin());
        const double at = (peak < db.size() / 2 ? (double)peak : (double)peak - (double)db.size()) * rate / db.size();
        const double want = -txModeTuneOffsetHz(*m);
        CHECK(txMeasure(all.data(), all.size()).rms > 0.01f && std::fabs(at - want) <= w.bandwidthHz / 2 + rate / db.size(),
              "%s: peak at %.0f Hz, listed %.0f Hz", id.c_str(), at, want);
        printf("%s: peak %.0f Hz from the dial\n", id.c_str(), at - want);

        if (modeId == "ft8" || modeId == "rtty") {
            HfdigReceiver rx;
            bool first = true;
            run(w, *m, modeId == "ft8" ? 16 : 20, rate, [&](const std::vector<cf32>& x) {
                if (first) {
                    first = false;
                    rx.configure(rate);
                    rx.setSignalOffset(want);
                    rx.setSilent(true);
                    rx.setDecoders(1 | 8);
                    if (modeId == "ft8") {
                        rx.ftx().setEnabled(0, true);
                        for (int k = 1; k < kFtxModes; k++) rx.ftx().setEnabled(k, false);
                        rx.ftx().setStartTime(0);
                    }
                    rx.reset();
                }
                rx.feed(x.data(), x.size());
            });
            if (modeId == "ft8") {
                rx.ftx().waitIdle();
                HfdigFtxTelemetry t;
                rx.ftx().telemetry(t);
                CHECK(std::any_of(t.decodes.begin(), t.decodes.end(), [](const auto& d) { return d.msg.find("Q0SIM") != std::string::npos; }),
                      "%s: not decoded", id.c_str());
            } else {
                HfdigTelemetry t;
                rx.telemetry(t, 0);
                CHECK(t.rtty.text.find("SIMULATED STATION") != std::string::npos, "%s: read '%s'", id.c_str(), t.rtty.text.c_str());
            }
        }
        if (modeId == "packet") {
            PacketReceiver rx;
            int heard = 0;
            bool first = true;
            run(w, *m, 15, rate, [&](const std::vector<cf32>& x) {
                if (first) {
                    first = false;
                    rx.configure(rate);
                    rx.setSignalOffset(want);
                    rx.setFrameTap([&](const ax25::Frame& fr, int) { if (fr.from.call == "Q0APR") heard++; });
                    rx.reset();
                }
                rx.feed(x.data(), x.size());
            });
            CHECK(heard > 0, "%s: no frame from Q0APR", id.c_str());
        }
    }
    printf("%s\n", failed ? "FAILED" : "all passed");
    return failed ? 1 : 0;
}
