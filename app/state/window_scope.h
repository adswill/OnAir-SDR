// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Several receivers: the settings of the whole program (look, mode lists ...) live in receiver 1, but the menus write to the receiver they are
// drawn for. While one receiver is drawn it holds them; another drawn inside that turn takes them over and hands them back. A is App; Copy is
// windowPrefsCopy and Save is savePrefsSoon. Tests: tests/app/test_window_scope.cpp.
#pragma once

template <class A, bool (*Copy)(const A&, A&), void (*Save)(const A&)>
struct WindowScope {
    static inline A* turn = nullptr;   // the receiver that holds them now (none: receiver 1)
    A& r;
    A* const first;
    A* const before = turn;
    WindowScope(A& x, A* rx1) : r(x), first(rx1) {
        A* h = holder();
        if (h && h != &r && Copy(*h, r) && &r == first) Save(*first);
        turn = &r;
    }
    ~WindowScope() {
        turn = before;
        A* h = holder();
        if (h && h != &r && Copy(r, *h) && (h == first || &r == first)) Save(*first);   // between two others: the outer turn brings it on
    }
    A* holder() const { return before ? before : first; }
    WindowScope(const WindowScope&) = delete;
    WindowScope& operator=(const WindowScope&) = delete;
};
