// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Auto gain state per receiver (#450): two receivers never see each other's object.
#include "../../app/state/per_receiver.h"
#include "../../app/state/per_rx.h"
#include <cstdio>
#include <string>
#include "../common/test_util.h"

namespace plat { int gPrefRx = 1; }

struct Thing { int v = 0; };
static Thing& rx(int id) { return perReceiver<Thing, 4>(id); }

int main() {
    rx(1).v = 11;
    rx(2).v = 22;
    CHECK(rx(1).v == 11, "RX 1 lost its state");
    CHECK(rx(2).v == 22, "RX 2 lost its state");
    CHECK(&rx(1) != &rx(2), "RX 1 and RX 2 share one object");
    CHECK(&rx(4) != &rx(1), "RX 4 shares RX 1's object");
    CHECK(&rx(0) == &rx(5), "out of range ids share the spare slot");
    CHECK(&rx(0) != &rx(1), "the spare slot is a real receiver's");
    {   // PerRx: a panel's tick gives a setting to every receiver once, again after a change, and to a receiver opened afresh
        struct Panel { int thr = 7; std::string keys = "a"; PerRx<int> pushedThr{-1}; PerRx<std::string> pushedKeys{"\x01"}; PerRx<bool> sent{false}; } s;
        int got[5] = {}, flag[5] = {};
        std::string keys[5];
        auto frame = [&] {
            for (int id = 1; id <= 4; id++) {
                plat::gPrefRx = id;
                if (s.pushedThr != s.thr) { got[id]++; s.pushedThr = s.thr; }
                if (s.pushedKeys != s.keys) { keys[id] += s.keys; s.pushedKeys = s.keys; }
                if (!s.sent) { flag[id]++; s.sent = true; }
            }
            plat::gPrefRx = 1;
        };
        for (int k = 0; k < 3; k++) frame();
        for (int id = 1; id <= 4; id++) CHECK(got[id] == 1 && keys[id] == "a" && flag[id] == 1, "RX %d got the settings %d / %zu / %d times, not once", id, got[id], keys[id].size(), flag[id]);
        s.thr = 9; s.keys = "b"; s.sent.reset();
        for (int k = 0; k < 3; k++) frame();
        for (int id = 1; id <= 4; id++) CHECK(got[id] == 2 && keys[id] == "ab" && flag[id] == 2, "RX %d did not get the change", id);
        perRxRenew(3);   // closed and opened again
        frame(); frame();
        for (int id = 1; id <= 4; id++) CHECK(got[id] == (id == 3 ? 3 : 2) && flag[id] == (id == 3 ? 3 : 2), "after RX 3 was opened again: RX %d has %d", id, got[id]);
    }
    printf("ok\n");
    return fails ? 1 : 0;
}
