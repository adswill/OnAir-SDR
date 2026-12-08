// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Compiled only with an extension module (CMake adds it when ONAIR_EXT_DIR is set).
#include "ext_server.h"
#include "dect2/engine/updater.h"
#include "dect2/ext/extension.h"
#include <atomic>
#include <chrono>
#include <cstdlib>

namespace serverext {

namespace {

// HTTPS through the curl program, as the rest of the server does. Headers and body go through owner-only files, not the command line.
onair_ext::HttpReply https(const std::string& dir, const std::string& method, const std::string& url, const std::string& body, const std::string& type,
                           const std::vector<std::string>& headers, const std::string& agent, int timeoutSec, size_t maxReply) {
    static std::atomic<unsigned> seq{0};
    static const std::atomic<bool> cancel{false};
    onair_ext::HttpReply r;
    const std::string base = dir + "/req-" + std::to_string((long long)std::chrono::steady_clock::now().time_since_epoch().count()) + "-" + std::to_string(seq++);
    std::string head;
    if (!type.empty()) head += "Content-Type: " + type + "\n";
    for (const std::string& h : headers) if (h.find_first_of("\r\n") == std::string::npos) head += h + "\n";
    if (!dect2::sess::makeOwnerOnlyDir(dir) || !dect2::sess::writeOwnerOnlyFile(base + ".h", head) || (!body.empty() && !dect2::sess::writeOwnerOnlyFile(base + ".b", body))) {
        r.net = 4; r.detail = "cannot write a temporary file"; return r;
    }
    std::vector<std::string> a = {"-sS", "--max-time", std::to_string(timeoutSec), "--proto", "=https", "--max-filesize", std::to_string(maxReply), "-A", agent,
                                  "-H", "@" + base + ".h", "-w", "\n%{http_code}"};
    if (method == "HEAD") a.push_back("-I"); else { a.push_back("-X"); a.push_back(method); }
    if (!body.empty()) { a.push_back("--data-binary"); a.push_back("@" + base + ".b"); }
    a.push_back("--url"); a.push_back(url);
    std::string out;
    const int rc = dect2::curlRun(a, &out, cancel);
    std::error_code ec;
    dect2::saveRemove(std::filesystem::u8path(base + ".h"), ec);
    dect2::saveRemove(std::filesystem::u8path(base + ".b"), ec);
    const size_t nl = out.rfind('\n');
    if (rc != 0 || nl == std::string::npos) { r.net = rc == 6 ? 1 : rc == 7 ? 2 : rc == 28 ? 3 : 4; r.detail = "curl error " + std::to_string(rc); return r; }
    r.status = std::atoi(out.c_str() + nl + 1);
    r.body = out.substr(0, std::min(nl, maxReply));
    return r;
}

const onair_ext::Host& host(const std::string& configDir, const std::string& version) {
    static onair_ext::Host h;
    h.dataDir = configDir.empty() ? std::string(".") : configDir;
    h.version = version;
    const std::string dir = h.dataDir + "/ext";
    h.https = [dir](const std::string& m, const std::string& u, const std::string& b, const std::string& t, const std::vector<std::string>& hd, const std::string& ua, int s, size_t n) {
        return https(dir, m, u, b, t, hd, ua, s, n);
    };
    onair_ext::bindSecrets(h, dir);
    return h;
}

}  // namespace

int command(int argc, char** argv, const std::string& configDir, const std::string& version) {
    auto& e = onair_ext::extension();
    return e.command && argc > 1 ? e.command(argc, argv, host(configDir, version)) : -1;
}

void start(const std::string& configDir, const std::string& version) {
    auto& e = onair_ext::extension();
    if (e.serverStart) e.serverStart(host(configDir, version));
}

void stop() {
    auto& e = onair_ext::extension();
    if (e.serverStop) e.serverStop();
}

}  // namespace serverext
