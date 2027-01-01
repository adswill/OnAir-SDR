// The DRM channel box in the spectrum follows the Channel filter choice (app/drm/drm_filter_logic.h); the picked audio service goes to the receiver
// of the station on show (app/drm/drm_service_pick.h).
#include "../../app/drm/drm_filter_logic.h"
#include "../../app/drm/drm_service_pick.h"
#include <cmath>
#include <cstdio>
#include <map>

static int bad = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL line %d: %s\n", __LINE__, #c); bad++; } } while (0)

int main() {
    CHECK(std::fabs(drmfilter::boxWidthMhz(1, 0) - 0.010) < 1e-12);      // manual 10 kHz gives a 10 kHz box, also before anything is found
    CHECK(std::fabs(drmfilter::boxWidthMhz(1, 20) - 0.010) < 1e-12);     // and whatever the receiver found
    CHECK(std::fabs(drmfilter::boxWidthMhz(2, 9) - 0.020) < 1e-12);
    CHECK(std::fabs(drmfilter::boxWidthMhz(0, 0) - 0.020) < 1e-12);      // off, nothing found: the nominal width
    CHECK(std::fabs(drmfilter::boxWidthMhz(0, 10) - 0.010) < 1e-12);     // off: the detected occupancy
    CHECK(std::fabs(drmfilter::boxWidthMhz(0, 4.5) - 0.0045) < 1e-12);
    CHECK(drmfilter::passHz(0) == 0 && drmfilter::passHz(1) == 7000 && drmfilter::passHz(2) == 12000);
    {   // two stations of the span, carriers 5 and 7, with two services each; 0 is the single receiver
        std::map<int, int> rx; int calls = 0, sel = -1, shown = 0;
        bool there = true;
        drmpick::ServicePick p;
        const double f5 = 6.095e6, f7 = 7.375e6;
        const auto frame = [&](int carrier, double hz) { shown = carrier; return p.step(carrier, hz, sel, [&](int v) { if (!there) return false; calls++; rx[shown] = v; return true; }); };
        there = false; frame(0, 0); there = true;       // Whole span on, no carrier found yet
        frame(5, f5); CHECK(rx.at(5) == -1 && !rx.count(0));
        sel = 2; frame(5, f5); frame(5, f5 + 300); CHECK(rx.at(5) == 2 && calls == 2);   // the second service, told once
        CHECK(frame(7, f7) && sel == -1 && rx.at(7) == -1);            // another station starts with its own first service
        sel = 1; frame(7, f7);
        CHECK(frame(5, f5) && sel == 2 && rx.at(5) == 2 && rx.at(7) == 1);     // and back
        there = false; sel = 0; frame(5, f5); there = true; frame(5, f5); CHECK(rx.at(5) == 0);   // a receiver that was not there is told later
        sel = 2; frame(5, f5); frame(7, f7);
        CHECK(frame(9, f5 - 400) && sel == 2 && rx.at(9) == 2);        // the first station faded and came back as a new carrier
        CHECK(!frame(12, f5) && sel == 2 && rx.at(12) == 2);           // and again while on show
        CHECK(!frame(12, f5 + 50e3) && sel == 2);      // a retune: for a moment the same carrier is reported a step away
        CHECK(!frame(12, f5) && sel == 2);
        CHECK(!frame(0, 0) && rx.at(0) == 2);           // Whole span off: the single receiver gets it
    }
    {   // two receivers, both ticked in every frame, whose stations carry the same carrier id
        drmpick::Receiver one, two;
        int told1 = -2, told2 = -2, calls = 0;
        const auto frames = [&](bool second) {
            for (int i = 0; i < 3; i++) {
                one.frame(true, 1, 6.095e6, [&](int v) { told1 = v; calls++; return true; });
                two.frame(second, 1, 7.375e6, [&](int v) { told2 = v; calls++; return true; });
            }
        };
        frames(true);
        one.dataSel = 3; two.sel = 2; frames(true);
        CHECK(one.sel == -1 && one.dataSel == 3 && told1 == -1 && two.sel == 2 && told2 == 2 && calls == 3);
        one.sel = 1; frames(false);                    // the second receiver stopped: the running one keeps its memory
        CHECK(one.sel == 1 && one.dataSel == 3 && told1 == 1 && calls == 4);
    }
    std::printf(bad ? "FAILED\n" : "ok\n");
    return bad ? 1 : 0;
}
