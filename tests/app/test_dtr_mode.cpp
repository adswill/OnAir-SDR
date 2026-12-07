// Motorola DTR hop follower: tuning, mode row, engine / panel wiring.
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include "dect2/engine/mode_tuning.h"
#include "dect2/dtr/dtr_rx.h"

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL line %d: ", __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); fails++; } } while (0)

static std::string readFile(const std::string& rel) {
    std::ifstream in(std::string(DECT2_SOURCE_DIR) + "/" + rel);
    std::stringstream ss;
    ss << in.rdbuf();
    return ss.str();
}
static bool has(const std::string& s, const char* t) { return s.find(t) != std::string::npos; }

int main() {
    const dect2::ModeTuning mt = dect2::dtrTuning();
    CHECK(mt.stdMode == 914 && dect2::modeTuningById("dtr") && dect2::modeTuningById("dtr")->stdMode == 914 && dect2::modeTuning(914), "tuning table");
    CHECK(mt.minMhz <= 902.0 && mt.maxMhz >= 928.0, "band");
    CHECK(has(readFile("app/ui/mode_table.cpp"), "{912, \"Motorola DTR (900 MHz FHSS)\", 20,"), "mode row");
    CHECK(has(readFile("app/panels/modeui.cpp"), "case 912: return &kDtrUi;"), "panel hook");
    { const std::string a = readFile("app/app.h"); const size_t q = a.find("constexpr int kNumFamilies = "); CHECK(q != std::string::npos && atoi(a.c_str() + q + 29) >= 913, "kNumFamilies"); }
    { const std::string e = readFile("core/include/dect2/engine/engine.h"); const size_t q = e.find("kPollSeqSlots = "); CHECK(q != std::string::npos && atoi(e.c_str() + q + 16) >= 913, "kPollSeqSlots"); }
    CHECK(has(readFile("core/src/engine/engine_telemetry.cpp"), "case 913: return pollStd(rxDtr_, 913, t, seqs[912]"), "telemetry case");
    const std::string modes = readFile("core/src/engine/modes.cpp");
    CHECK(has(modes, "dtrTuning()") && has(modes, "case 914: return makeDtrSynth") && has(modes, "case 913: return dtrSummary"), "modes.cpp wiring");
    const std::string eng = readFile("core/src/engine/engine.cpp");
    CHECK(has(eng, "if (a == 913) { rxDtr_.feed(x, n); return; }") && has(eng, "case 913: rxDtr_.reset(); break;"), "engine feed and reset");
    CHECK(has(readFile("core/src/results/engine_results.cpp"), "DECT2_RESULT_SLOT(\"dtr\", 913, rxDtr_)"), "results slot");
    CHECK(has(readFile("docs/MODE-NUMBERS.md"), "| Motorola DTR (900 MHz FHSS) | 912 | 914 | 913 | 912 |"), "numbers table");
    std::printf(fails ? "dtr mode: %d FAILED\n" : "dtr mode: all passed\n", fails);
    return fails ? 1 : 0;
}
