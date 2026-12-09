// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "seen.h"
#include "dect2/ext/extension.h"
#include <cstring>

std::map<std::string, int>& extSeen() { static std::map<std::string, int> s; return s; }
std::string& extLast() { static std::string s; return s; }

void onairExtensionRegister(onair_ext::Extension& e) {
    e.start = [](const onair_ext::Host&) { extSeen()["start"]++; };
    e.tick = [] { extSeen()["tick"]++; };
    e.shutdown = [] { extSeen()["shutdown"]++; };
    e.topBar = [] { extSeen()["topBar"]++; };
    e.topBarShown = [] { return extSeen()["hideTopBar"] == 0; };
    e.settingsTitle = "Test extension";
    e.settingsPanel = [] { extSeen()["settingsPanel"]++; };
    e.pictureSaved = [](const onair_ext::FileInfo& f) { extSeen()["pictureSaved"]++; extLast() = f.kind; };
    e.exportWritten = [](const onair_ext::FileInfo& f) { extSeen()["exportWritten"]++; extLast() = f.kind; };
    e.fileCompleted = [](const onair_ext::FileInfo& f) { extSeen()["fileCompleted"]++; extLast() = f.kind + " " + f.path; };
    e.event = [](const onair_ext::EventNote& n) { extSeen()["event"]++; extLast() = n.label; };
    e.updateNotice = [](onair_ext::UpdateNotice& n) { extSeen()["updateNotice"]++; n.text = "test notice"; return true; };
    e.command = [](int argc, char** argv, const onair_ext::Host&) {
        if (argc < 2 || std::strcmp(argv[1], "ext-test")) return -1;
        extSeen()["command"]++;
        return 0;
    };
    e.serverStart = [](const onair_ext::Host& h) {
        extSeen()["serverStart"]++;
        std::string v;
        if (h.https && h.secretSet && h.secretSet("probe", "value") && h.secretGet("probe", v) && v == "value" && h.secretDel("probe") && !h.secretGet("probe", v)) extSeen()["host"]++;
    };
    e.serverStop = [] { extSeen()["serverStop"]++; };
    e.limitedWanted = [](const onair_ext::Host& h) { extSeen()["limitedWanted"]++; return !h.dataDir.empty(); };
    e.limitedReady = [](int port, const std::string& pass) { extSeen()["limitedReady"]++; extLast() = std::to_string(port) + " " + pass; };
}
