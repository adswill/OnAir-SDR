// DTR hop follower: simulated hopper (an assumption, see dtr_gen.h) -> detector loopback.
#include "dect2/dtr/dtr_gen.h"
#include "dect2/dtr/dtr_rx.h"
#include "dect2/source/source.h"
#include <cmath>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

static DtrTelemetry run(double fs, double centre, double secs, const std::vector<DtrTx>& txs, double snr, unsigned seed = 7) {
    DtrGenerator g(fs, centre, txs, snr, seed);
    DtrReceiver rx; rx.configure(fs); rx.setDialFreqHz(centre);
    std::vector<cf32> b(65536);
    for (size_t n = 0; n < (size_t)(secs * fs); n += b.size()) { g.generate(b.data(), b.size()); rx.feed(b.data(), b.size()); }
    DtrTelemetry t; rx.telemetry(t, 0); return t;
}

int main() {
    CHECK(dtrHopsetOf(0) == 1 && dtrHopsetOf(9) == 10 && dtrHopsetOf(10) == 1 && dtrIndexInHopset(499) == 49, "grid helpers");
    CHECK(std::fabs(dtrChannelHz(dtrChannelOf(3, 7)) - (902.525e6 + 0.05e6 * 2 + 0.5e6 * 7)) < 1.0, "hopset formula");
    {   // one hopset in a 20 MHz capture centred 915 MHz
        DtrTx a; a.hopset = 4; a.dwellMs = 10; a.guardMs = 0.5;
        const DtrTelemetry t = run(20e6, 915e6, 1.5, {a}, 25);
        CHECK(t.hopsetsActive == 1 && t.hop[3].active, "one hopset active: %d", t.hopsetsActive);
        for (int h = 0; h < kDtrHopsets; h++) if (h != 3) CHECK(!t.hop[h].active, "hopset %d must not be active", h + 1);
        CHECK(std::fabs(t.hop[3].dwellMs - 10.0) < 1.0, "dwell %.2f ms", t.hop[3].dwellMs);
        CHECK(std::fabs(t.hop[3].hopRate - 1000.0 / 10.5) < 3.0, "hop rate %.2f", t.hop[3].hopRate);
        CHECK(t.hop[3].channelsSeen >= 30, "channels seen %d of 50", t.hop[3].channelsSeen);
        CHECK(t.channelsCovered > 300 && t.coverLoMhz > 904.9 && t.coverLoMhz < 906.0 && t.coverHiMhz > 924.0 && t.coverHiMhz < 925.1, "coverage %.3f - %.3f MHz, %d channels", t.coverLoMhz, t.coverHiMhz, t.channelsCovered);
        CHECK(t.hop[3].devEstHz > 1000 && t.hop[3].devEstHz < 6000, "level step estimate %.0f Hz", t.hop[3].devEstHz);
    }
    {   // two simultaneous hopsets, different dwell
        DtrTx a; a.hopset = 2; a.dwellMs = 10; a.guardMs = 0.5; a.seed = 1;
        DtrTx b; b.hopset = 7; b.dwellMs = 7; b.guardMs = 0.5; b.seed = 2; b.startSec = 0.0071;
        const DtrTelemetry t = run(20e6, 915e6, 2.0, {a, b}, 25);
        CHECK(t.hopsetsActive == 2 && t.hop[1].active && t.hop[6].active, "two hopsets: %d", t.hopsetsActive);
        CHECK(t.hop[1].group != t.hop[6].group && t.hop[1].overlapsOther && t.hop[6].overlapsOther, "separate groups, overlapping in time");
        CHECK(std::fabs(t.hop[1].dwellMs - 10.0) < 1.0 && std::fabs(t.hop[6].dwellMs - 7.0) < 0.7, "dwells %.2f and %.2f", t.hop[1].dwellMs, t.hop[6].dwellMs);
    }
    for (double cfo : {-10000.0, 10000.0}) {   // frequency offset
        DtrTx a; a.hopset = 6; a.dwellMs = 10; a.guardMs = 0.5; a.cfoHz = cfo;
        const DtrTelemetry t = run(20e6, 915e6, 1.5, {a}, 25);
        CHECK(t.hopsetsActive == 1 && t.hop[5].active && std::fabs(t.hop[5].dwellMs - 10.0) < 1.0, "cfo %.0f: %d active, dwell %.2f", cfo, t.hopsetsActive, t.hop[5].dwellMs);
        CHECK(std::fabs(t.freqOffsetHz - cfo) < 4000.0, "cfo %.0f: offset estimate %.0f", cfo, t.freqOffsetHz);
    }
    {   // a 4 Msps capture off-centre sees only part of the band
        DtrTx a; a.hopset = 1; a.dwellMs = 10; a.guardMs = 0.5;
        const DtrTelemetry t = run(4e6, 910e6, 6.0, {a}, 25);
        CHECK(t.coverLoMhz > 908.0 && t.coverLoMhz < 908.4 && t.coverHiMhz > 911.6 && t.coverHiMhz < 912.0, "coverage %.3f - %.3f MHz", t.coverLoMhz, t.coverHiMhz);
        CHECK(t.hop[0].active && t.hop[0].channelsSeen >= 5 && t.hop[0].channelsSeen <= 8, "partial band: active %d, channels %d", (int)t.hop[0].active, t.hop[0].channelsSeen);
        CHECK(std::fabs(t.hop[0].dwellMs - 10.0) < 1.0, "partial band dwell %.2f", t.hop[0].dwellMs);
    }
    {   // noise only
        const DtrTelemetry t = run(20e6, 915e6, 1.5, {}, 25);
        CHECK(t.hopsetsActive == 0 && t.blocksOk == 0, "noise: %d hopsets, %llu bursts", t.hopsetsActive, (unsigned long long)t.blocksOk);
    }
    { DtrReceiver rx; rx.configure(100000.0); CHECK(!rx.ready(), "too low a rate is refused"); }
    return testSummary("dtr_rx");
}
