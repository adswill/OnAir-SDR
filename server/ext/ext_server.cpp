// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Compiled only with an extension module (CMake adds it when ONAIR_EXT_DIR is set).
#include "ext_server.h"
#include "dect2/common/file_done.h"
#include "dect2/ext/extension.h"

namespace serverext {

namespace {

const onair_ext::Host& host(const std::string& configDir, const std::string& version) {
    static onair_ext::Host h;
    h.dataDir = configDir.empty() ? std::string(".") : configDir;
    h.version = version;
    const std::string dir = h.dataDir + "/ext";
    h.https = [](const std::string& m, const std::string& u, const std::string& b, const std::string& t, const std::vector<std::string>& hd, const std::string& ua, int s, size_t n) {
        return onair_ext::httpsRequest(m, u, b, t, hd, ua, s, n);
    };
    onair_ext::bindSecrets(h, dir);
    return h;
}

// no audio: the server cannot tell what a recording holds
void fileDone(const std::string& path, const char* kind) {
    if (std::string(kind) != "audio") onair_ext::extension().fileCompleted({path, "", kind});
}

}  // namespace

int command(int argc, char** argv, const std::string& configDir, const std::string& version) {
    auto& e = onair_ext::extension();
    return e.command && argc > 1 ? e.command(argc, argv, host(configDir, version)) : -1;
}

void start(const std::string& configDir, const std::string& version) {
    auto& e = onair_ext::extension();
    if (e.fileCompleted) dect2::filedone::listener = fileDone;
    if (e.serverStart) e.serverStart(host(configDir, version));
}

void stop() {
    auto& e = onair_ext::extension();
    dect2::filedone::listener = nullptr;
    if (e.serverStop) e.serverStop();
}

bool limitedWanted(const std::string& configDir, const std::string& version) {
    auto& e = onair_ext::extension();
    return e.limitedWanted && e.limitedWanted(host(configDir, version));
}

void limitedReady(int port, const std::string& pass) {
    auto& e = onair_ext::extension();
    if (e.limitedReady) e.limitedReady(port, pass);
}

}  // namespace serverext
