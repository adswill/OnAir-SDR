// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The settings of the whole program follow the receiver that is drawn, also one drawn inside another's turn (app/state/window_scope.h).
#include "state/window_scope.h"
#include <cstdio>
#include <string>

namespace {
struct Rx { std::string favs; std::string saved; };
bool copyFavs(const Rx& from, Rx& to) { if (to.favs == from.favs) return false; to.favs = from.favs; return true; }
void save(const Rx& r) { const_cast<Rx&>(r).saved = r.favs; }
using Scope = WindowScope<Rx, copyFavs, save>;
int fails = 0;
void check(bool ok, const char* what) { if (!ok) { fails++; printf("FAIL: %s\n", what); } }
}

int main() {
    {   // a menu of RX 2 in its own turn
        Rx a{"old", "old"}, b{"stale", ""};
        { Scope s(b, &a); check(b.favs == "old", "RX 2 sees receiver 1's"); b.favs = "new"; }
        check(a.favs == "new" && a.saved == "new", "a change in RX 2 reaches receiver 1 and is saved");
    }
    {   // RX 2's turn draws a block of RX 1
        Rx a{"old", "old"}, b{"old", ""};
        { Scope outer(b, &a); { Scope inner(a, &a); a.favs = "star"; } check(b.favs == "star", "the outer turn gets it"); }
        check(a.favs == "star" && a.saved == "star", "a change in a block of RX 1 stays");
    }
    {   // changed in RX 2's turn before the block of RX 1
        Rx a{"old", "old"}, b{"old", ""};
        { Scope outer(b, &a); b.favs = "early"; { Scope inner(a, &a); check(a.favs == "early", "the block sees it"); } }
        check(a.favs == "early" && a.saved == "early", "it is still saved");
    }
    {   // receiver 1's turn draws a block of RX 2
        Rx a{"old", "old"}, b{"stale", ""};
        { Scope outer(a, &a); { Scope inner(b, &a); check(b.favs == "old", "the block sees the present list"); b.favs = "star"; } check(a.favs == "star", "receiver 1 gets it"); }
        check(a.favs == "star" && a.saved == "star", "a change in a block of RX 2 stays");
    }
    {   // two others: RX 2's turn draws a block of RX 3
        Rx a{"old", "old"}, b{"x", ""}, c{"y", ""};
        { Scope outer(b, &a); { Scope inner(c, &a); c.favs = "star"; } check(b.favs == "star", "RX 2 gets RX 3's change"); }
        check(a.favs == "star" && a.saved == "star", "and then receiver 1");
    }
    {   // the same receiver drawn again keeps what it has changed so far; outside any turn receiver 1's are given
        Rx a{"old", "old"}, b{"x", ""};
        { Scope outer(b, &a); b.favs = "mine"; { Scope inner(b, &a); check(b.favs == "mine", "nothing is taken back"); } }
        check(a.favs == "mine" && Scope::turn == nullptr, "and it arrives");
    }
    printf(fails ? "window scope: %d failed\n" : "window scope: all passed\n", fails);
    return fails;
}
