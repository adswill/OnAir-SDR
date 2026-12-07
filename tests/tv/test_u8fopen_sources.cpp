// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Recording and dump files named by the file dialogs (UTF-8 paths) must be opened with u8fopen, or they fail on Windows for
// non-ASCII names. The sources that create them must not call plain fopen.
#include <fstream>
#include <sstream>
#include <string>
#include "../common/test_util.h"
int main(int argc, char** argv) {
    if (argc < 2) { printf("usage: test_u8fopen_sources <repo root>\n"); return 2; }
    const char* files[] = {"core/src/dab/dab_audio.cpp", "core/src/tv/es_save.cpp", "core/src/dvbs/dvbs_ip.cpp", "core/src/dvbs/dvbs_rx.cpp"};
    for (const char* f : files) {
        std::ifstream in(std::string(argv[1]) + "/" + f);
        CHECK(in.good(), "cannot open %s", f);
        std::stringstream ss; ss << in.rdbuf();
        const std::string s = ss.str();
        bool plain = false;
        for (size_t p = s.find("fopen("); p != std::string::npos; p = s.find("fopen(", p + 1)) {
            const char prev = p ? s[p - 1] : ' ';
            if (!(prev == '8')) plain = true;   // u8fopen( is the only accepted spelling
        }
        CHECK(!plain, "%s calls plain fopen", f);
        CHECK(s.find("u8fopen(") != std::string::npos, "%s does not use u8fopen", f);
    }
    return testSummary("u8fopen_sources");
}
