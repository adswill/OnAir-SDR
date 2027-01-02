// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Kept: settings of a screen that stay after a restart, in one line of the screen's tick():
//     static Kept kept; kept.sync({{"edacsEa", &S.ea}, {"edacsEsk", &S.esk}});
// The first call reads them (the value the member has is the default), every later call saves the ones that changed. True when they were just read:
// the screen gives them to its receiver. A bookmark or preset carries them like any setting read under a modeset::Load (state/mode_settings.h).
// Tested by tests/state/test_kept.cpp.
#pragma once
#include <algorithm>
#include <cstdio>
#include <initializer_list>
#include <string>
#include <vector>

#include "platform/platform.h"
#include "state/mode_settings.h"

struct KeptItem {
    const char* key;
    bool* b = nullptr; int* i = nullptr; float* f = nullptr; double* d = nullptr; char* s = nullptr;
    double lo = 0, hi = 0;   // numbers are held in this range when read
    size_t size = 0;
    KeptItem(const char* k, bool* v) : key(k), b(v) {}
    KeptItem(const char* k, int* v, int from, int to) : key(k), i(v), lo(from), hi(to) {}
    KeptItem(const char* k, float* v, double from, double to) : key(k), f(v), lo(from), hi(to) {}
    KeptItem(const char* k, double* v, double from, double to) : key(k), d(v), lo(from), hi(to) {}
    KeptItem(const char* k, char* v, size_t n) : key(k), s(v), size(n) {}

    void read(plat::Prefs& p) const {
        if (b) *b = p.getB(key, *b);
        if (i) *i = (int)std::clamp((double)p.getI(key, *i), lo, hi);
        if (f) *f = (float)number(p.getD(key, *f));
        if (d) *d = number(p.getD(key, *d));
        if (s) std::snprintf(s, size, "%s", p.getS(key, s).c_str());
    }
    void write(plat::Prefs& p) const {
        if (b) p.setB(key, *b);
        if (i) p.setI(key, *i);
        if (f) p.setD(key, *f);
        if (d) p.setD(key, *d);
        if (s) p.setS(key, s);
    }
    double value() const { return b ? (double)*b : i ? (double)*i : f ? (double)*f : d ? *d : 0.0; }
    std::string text() const { return s ? std::string(s) : std::string(); }

private:
    double number(double v) const { return v >= lo ? std::min(v, hi) : lo; }   // a damaged value (not a number) becomes the lowest
};

class Kept {
public:
    bool sync(std::initializer_list<KeptItem> items) {
        plat::Prefs& p = plat::prefs();
        {
            modeset::Load once(loaded_);
            if (once) {
                seen_.clear(); text_.clear();
                for (const KeptItem& k : items) { k.read(p); seen_.push_back(k.value()); text_.push_back(k.text()); }
                return true;
            }
        }
        bool changed = false;
        size_t n = 0;
        for (const KeptItem& k : items) {
            const double v = k.value();
            if (v != seen_[n] || (k.s && text_[n] != k.s)) { k.write(p); seen_[n] = v; text_[n] = k.text(); changed = true; }
            n++;
        }
        if (changed) p.flush();
        return false;
    }

private:
    bool loaded_ = false;
    std::vector<double> seen_;
    std::vector<std::string> text_;
};
