// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The Signal Hound driver with none of the vendor's libraries installed.
#include "signalhound_test_common.h"

using namespace dect2;

int main() {
    libraryFolder("signalhound_none");
    CHECK(!native::signalHoundApiInstalled(), "no library, yet installed");
    std::vector<DeviceInfo> list;
    native::listSignalHound(list);
    CHECK(list.empty(), "%zu devices without a library", list.size());

    for (const char* args : {"bb|BB60C|1", "sp|SP145|2", "sm|SM200B|3"}) {
        auto src = native::makeSignalHound(device(args));
        CHECK(src != nullptr, "%s: no source", args);
        if (!src) continue;
        IqRing ring(1 << 16);
        std::string err;
        CHECK(!src->start(TuneSettings(), ring, err), "%s started", args);
        for (const char* part : {"Signal Hound API is not installed", "bb_api", "sp_api", "sm_api", "signalhound.com", "docs/SIGNAL-HOUND.md"})
            CHECK(has(err, part), "%s: '%s' lacks %s", args, err.c_str(), part);
    }
    {
        auto tx = native::makeSignalHoundTx(device("vsg|VSG60A|4"));
        CHECK(tx != nullptr, "no sink");
        std::string err;
        CHECK(tx && !tx->open(TxTune(), err) && has(err, "Signal Hound API is not installed") && has(err, "vsg_api"), "generator: %s", err.c_str());
        auto src = native::makeSignalHound(device("vsg|VSG60A|4"));
        IqRing ring(1 << 16);
        CHECK(src && !src->start(TuneSettings(), ring, err) && has(err, "only transmits"), "generator as receiver: %s", err.c_str());
    }
    for (const char* bad : {"", "bb|BB60C", "xx|BB60C|1", "bb||1", "bb|BB60C|", "bb|BB60C|12a", "bb|BB60C|1234567890"})
        CHECK(!native::makeSignalHound(device(bad)), "'%s' accepted", bad);
    CHECK(!native::makeSignalHoundTx(device("bb|BB60C|1")), "a receiver has no transmit path");

    printf(failures ? "%d failures\n" : "ok\n", failures);
    return failures ? 1 : 0;
}
