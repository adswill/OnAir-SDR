// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The settings every receiver keeps for itself (colours, averaging, FM sound ...): receiver N >= 2 writes them as "rx<N>_<key>" and, until it has
// one of its own, reads receiver 1's. Receiver 1 keeps the plain names. Tests: tests/app/test_radio_place.cpp.
#pragma once
#include "../platform/platform.h"
#include <string>

struct RxOwnPrefs : plat::Prefs {
    plat::Prefs& b;
    std::string pre;
    RxOwnPrefs(plat::Prefs& store, int rx) : b(store), pre(rx > 1 ? "rx" + std::to_string(rx) + "_" : std::string()) {}
    std::string own(const char* k) const { return pre + k; }
    std::string at(const char* k) { const std::string o = own(k); return pre.empty() || b.has(o.c_str()) ? o : std::string(k); }
    bool has(const char* k) override { return b.has(at(k).c_str()); }
    double getD(const char* k, double d) override { return b.getD(at(k).c_str(), d); }
    long getI(const char* k, long d) override { return b.getI(at(k).c_str(), d); }
    bool getB(const char* k, bool d) override { return b.getB(at(k).c_str(), d); }
    std::string getS(const char* k, const std::string& d) override { return b.getS(at(k).c_str(), d); }
    void setD(const char* k, double v) override { b.setD(own(k).c_str(), v); }
    void setI(const char* k, long v) override { b.setI(own(k).c_str(), v); }
    void setB(const char* k, bool v) override { b.setB(own(k).c_str(), v); }
    void setS(const char* k, const std::string& v) override { b.setS(own(k).c_str(), v); }
    std::vector<plat::Channel> getChannels() override { return b.getChannels(); }
    void setChannels(const std::vector<plat::Channel>& c) override { b.setChannels(c); }
    std::string setAside() override { return b.setAside(); }
};
