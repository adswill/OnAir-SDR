// The DRM channel box in the spectrum follows the Channel filter choice (app/drm/drm_filter_logic.h); the picked audio service goes to the receiver
// of the station on show (app/drm/drm_service_pick.h).
#include "../../app/drm/drm_filter_logic.h"
#include "../../app/drm/drm_service_pick.h"
#include <cmath>
#include <cstdio>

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
    {   // two stations of the span, 5 and 7, with two services each; 0 is the single receiver
        std::map<int, int> rx; int calls = 0, sel = -1, shown = 0;
        bool there = true;
        drmpick::ServicePick p;
        const auto frame = [&](int carrier) { shown = carrier; return p.step(carrier, sel, [&](int v) { if (!there) return false; calls++; rx[shown] = v; return true; }); };
        there = false; frame(0); there = true;       // Whole span on, no carrier found yet
        frame(5); CHECK(rx.at(5) == -1 && !rx.count(0));
        sel = 2; frame(5); frame(5); CHECK(rx.at(5) == 2 && calls == 2);   // the second service, told once
        CHECK(frame(7) && sel == -1 && rx.at(7) == -1);                    // another station starts with its own first service
        sel = 1; frame(7);
        CHECK(frame(5) && sel == 2 && rx.at(5) == 2 && rx.at(7) == 1);     // and back
        there = false; sel = 0; frame(5); there = true; frame(5); CHECK(rx.at(5) == 0);   // a receiver that was not there is told later
        CHECK(!frame(0) && rx.at(0) == 0);           // Whole span off: the single receiver gets it
    }
    std::printf(bad ? "FAILED\n" : "ok\n");
    return bad ? 1 : 0;
}
