// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/net/https_once.h"
#include "dect2/net/netgate.h"
#include <algorithm>
#include <cctype>
#include <cstdlib>

#if defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <winhttp.h>
#elif !defined(__EMSCRIPTEN__) && !defined(DECT2_IOS)
#include <cerrno>
#include <chrono>
#include <csignal>
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>
extern char** environ;
#endif

namespace dect2 {
namespace {

HttpsOnceReply failed(int net, const std::string& why) {
    HttpsOnceReply r;
    r.net = net;
    r.detail = why;
    return r;
}

bool oneLine(const std::string& s) { return s.find_first_of(std::string("\r\n\0", 3)) == std::string::npos; }

#if defined(_WIN32)

std::wstring wide(const std::string& s) {
    if (s.empty()) return {};
    const int n = MultiByteToWideChar(CP_UTF8, 0, s.c_str(), (int)s.size(), nullptr, 0);
    std::wstring w((size_t)(n > 0 ? n : 0), L'\0');
    if (n > 0) MultiByteToWideChar(CP_UTF8, 0, s.c_str(), (int)s.size(), &w[0], n);
    return w;
}

std::string narrow(const std::wstring& w) {
    if (w.empty()) return {};
    const int n = WideCharToMultiByte(CP_UTF8, 0, w.c_str(), (int)w.size(), nullptr, 0, nullptr, nullptr);
    std::string s((size_t)(n > 0 ? n : 0), '\0');
    if (n > 0) WideCharToMultiByte(CP_UTF8, 0, w.c_str(), (int)w.size(), &s[0], n, nullptr, nullptr);
    return s;
}

struct Handle {
    HINTERNET h = nullptr;
    ~Handle() { if (h) WinHttpCloseHandle(h); }
};

HttpsOnceReply winFail() {
    const DWORD e = GetLastError();
    const int net = e == ERROR_WINHTTP_NAME_NOT_RESOLVED ? 1 : e == ERROR_WINHTTP_CANNOT_CONNECT ? 2 : e == ERROR_WINHTTP_TIMEOUT ? 3 : 4;
    return failed(net, "WinHTTP error " + std::to_string((unsigned long)e));
}

HttpsOnceReply send(const HttpsOnceRequest& q, const std::string& head, bool secure) {
    const std::wstring url = wide(q.url);
    URL_COMPONENTS u{};
    u.dwStructSize = sizeof u;
    u.dwHostNameLength = u.dwUrlPathLength = u.dwExtraInfoLength = (DWORD)-1;
    if (!WinHttpCrackUrl(url.c_str(), 0, 0, &u)) return failed(4, "bad URL");
    const std::wstring host(u.lpszHostName, u.dwHostNameLength);
    std::wstring path(u.lpszUrlPath, u.dwUrlPathLength);
    path.append(u.lpszExtraInfo, u.dwExtraInfoLength);
    if (path.empty()) path = L"/";
    Handle session, connection, request;
    session.h = WinHttpOpen(wide(q.userAgent).c_str(), secure ? WINHTTP_ACCESS_TYPE_DEFAULT_PROXY : WINHTTP_ACCESS_TYPE_NO_PROXY, WINHTTP_NO_PROXY_NAME, WINHTTP_NO_PROXY_BYPASS, 0);
    if (!session.h) return winFail();
    const int ms = std::max(1, q.timeoutSec) * 1000;
    WinHttpSetTimeouts(session.h, ms, ms, ms, ms);
    connection.h = WinHttpConnect(session.h, host.c_str(), u.nPort, 0);
    if (!connection.h) return winFail();
    request.h = WinHttpOpenRequest(connection.h, wide(q.method).c_str(), path.c_str(), nullptr, WINHTTP_NO_REFERER, WINHTTP_DEFAULT_ACCEPT_TYPES, secure ? WINHTTP_FLAG_SECURE : 0);
    if (!request.h) return winFail();
    DWORD off = WINHTTP_DISABLE_REDIRECTS;
    if (!WinHttpSetOption(request.h, WINHTTP_OPTION_DISABLE_FEATURE, &off, sizeof off)) return winFail();
    const std::wstring h = wide(head);
    if (!h.empty() && !WinHttpAddRequestHeaders(request.h, h.c_str(), (DWORD)h.size(), WINHTTP_ADDREQ_FLAG_ADD | WINHTTP_ADDREQ_FLAG_REPLACE)) return winFail();
    const DWORD n = (DWORD)q.body.size();
    if (!WinHttpSendRequest(request.h, WINHTTP_NO_ADDITIONAL_HEADERS, 0, n ? (LPVOID)q.body.data() : WINHTTP_NO_REQUEST_DATA, n, n, 0)) return winFail();
    if (!WinHttpReceiveResponse(request.h, nullptr)) return winFail();
    HttpsOnceReply r;
    DWORD status = 0, size = sizeof status;
    if (!WinHttpQueryHeaders(request.h, WINHTTP_QUERY_STATUS_CODE | WINHTTP_QUERY_FLAG_NUMBER, WINHTTP_HEADER_NAME_BY_INDEX, &status, &size, WINHTTP_NO_HEADER_INDEX)) return winFail();
    r.status = (int)status;
    wchar_t loc[4096];
    size = sizeof loc;
    if (WinHttpQueryHeaders(request.h, WINHTTP_QUERY_LOCATION, WINHTTP_HEADER_NAME_BY_INDEX, loc, &size, WINHTTP_NO_HEADER_INDEX)) r.location = narrow(std::wstring(loc, size / sizeof(wchar_t)));
    char b[16384];
    DWORD got = 0;
    while (r.body.size() <= q.maxReply) {
        if (!WinHttpReadData(request.h, b, sizeof b, &got)) return winFail();
        if (!got) break;
        r.body.append(b, got);
    }
    if (r.body.size() > q.maxReply) r.body.resize(q.maxReply + 1);
    return r;
}

#elif defined(__EMSCRIPTEN__) || defined(DECT2_IOS)

HttpsOnceReply send(const HttpsOnceRequest&, const std::string&, bool) { return failed(4, "not available in this build"); }

#else

// A pipe with both ends above the descriptors the child is given, closed on exec.
bool makePipe(int (&p)[2]) {
    int raw[2];
    if (pipe(raw) != 0) return false;
    for (int i = 0; i < 2; i++) { p[i] = fcntl(raw[i], F_DUPFD_CLOEXEC, 10); close(raw[i]); }
    return p[0] >= 0 && p[1] >= 0;
}

void shut(int& fd) {
    if (fd >= 0) close(fd);
    fd = -1;
}

// The final header block of a curl -i answer, past any "100 Continue".
bool parse(const std::string& out, size_t maxReply, HttpsOnceReply& r) {
    size_t at = 0;
    while (out.compare(at, 5, "HTTP/") == 0) {
        size_t end = out.find("\r\n\r\n", at);
        if (end == std::string::npos) return false;
        const size_t sp = out.find(' ', at);
        const int status = sp < end ? std::atoi(out.c_str() + sp + 1) : 0;
        if (status >= 100 && status < 200) { at = end + 4; continue; }
        r.status = status;
        for (size_t p = out.find("\r\n", at) + 2; p < end;) {
            const size_t e = out.find("\r\n", p);
            std::string name = out.substr(p, std::min<size_t>(9, e - p));
            for (char& c : name) c = (char)std::tolower((unsigned char)c);
            if (name == "location:") {
                size_t v = p + 9;
                while (v < e && out[v] == ' ') v++;
                r.location = out.substr(v, e - v);
            }
            p = e + 2;
        }
        r.body = out.substr(end + 4, maxReply + 1);
        return status > 0;
    }
    return false;
}

HttpsOnceReply send(const HttpsOnceRequest& q, const std::string& head, bool secure) {
    int in[2] = {-1, -1}, hd[2] = {-1, -1}, out[2] = {-1, -1};
    auto closeAll = [&] { for (int* p : {in, hd, out}) { shut(p[0]); shut(p[1]); } };
    if (!makePipe(in) || !makePipe(hd) || !makePipe(out)) { closeAll(); return failed(4, "no pipe"); }
    // -q first: a .curlrc must not add redirects, traces or output files
    std::vector<std::string> a = {"curl", "-q", "-sS", "-i", "--suppress-connect-headers", "--max-redirs", "0", "--proto", secure ? "=https" : "=http",
                                  "--max-time", std::to_string(std::max(1, q.timeoutSec)), "-A", q.userAgent, "-H", "@/dev/fd/3"};
    if (!secure) { a.push_back("--noproxy"); a.push_back("*"); }
    if (q.method == "HEAD") a.push_back("-I");
    else { a.push_back("-X"); a.push_back(q.method); }
    const bool hasBody = !q.body.empty() || q.method == "POST" || q.method == "PUT";
    if (hasBody) { a.push_back("--data-binary"); a.push_back("@-"); }
    a.push_back("--url");
    a.push_back(q.url);
    std::vector<char*> av;
    for (auto& s : a) av.push_back((char*)s.c_str());
    av.push_back(nullptr);
    posix_spawn_file_actions_t fa;
    posix_spawn_file_actions_init(&fa);
    posix_spawn_file_actions_adddup2(&fa, in[0], 0);
    posix_spawn_file_actions_adddup2(&fa, out[1], 1);
    posix_spawn_file_actions_addopen(&fa, 2, "/dev/null", O_WRONLY, 0);
    posix_spawn_file_actions_adddup2(&fa, hd[0], 3);
    // a child that ends before it has read everything must not raise SIGPIPE here
    sigset_t pipeSet, oldSet;
    sigemptyset(&pipeSet);
    sigaddset(&pipeSet, SIGPIPE);
    pthread_sigmask(SIG_BLOCK, &pipeSet, &oldSet);
    pid_t pid = -1;
    const int e = posix_spawnp(&pid, "curl", &fa, nullptr, av.data(), environ);
    posix_spawn_file_actions_destroy(&fa);
    shut(in[0]);
    shut(hd[0]);
    shut(out[1]);
    std::string got;
    if (e == 0) {
        for (int fd : {in[1], hd[1]}) fcntl(fd, F_SETFL, O_NONBLOCK);
        size_t sentBody = 0, sentHead = 0;
        const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(std::max(1, q.timeoutSec) + 3);
        auto feed = [](int& fd, const std::string& data, size_t& done) {
            if (done < data.size()) {
                const ssize_t n = write(fd, data.data() + done, data.size() - done);
                if (n > 0) done += (size_t)n;
                else if (errno != EAGAIN && errno != EINTR) done = data.size();
            }
            if (done >= data.size()) shut(fd);
        };
        char b[16384];
        while (out[0] >= 0) {
            pollfd p[3] = {{out[0], POLLIN, 0}, {in[1], POLLOUT, 0}, {hd[1], POLLOUT, 0}};
            poll(p, 3, 100);
            if (p[1].revents) feed(in[1], q.body, sentBody);
            if (p[2].revents) feed(hd[1], head, sentHead);
            if (p[0].revents) {
                const ssize_t n = read(out[0], b, sizeof b);
                if (n > 0) got.append(b, (size_t)n);
                else if (n == 0 || errno != EINTR) shut(out[0]);
            }
            if (got.size() > q.maxReply + 65536 || std::chrono::steady_clock::now() > until) { kill(pid, SIGKILL); break; }
        }
    }
    closeAll();
    int status = 0;
    if (e == 0) while (waitpid(pid, &status, 0) < 0 && errno == EINTR) {}
    sigset_t pending;
    if (sigpending(&pending) == 0 && sigismember(&pending, SIGPIPE) && !sigismember(&oldSet, SIGPIPE)) { int sig; sigwait(&pipeSet, &sig); }
    pthread_sigmask(SIG_SETMASK, &oldSet, nullptr);
    if (e != 0) return failed(4, "the curl program was not found");
    const int rc = WIFEXITED(status) ? WEXITSTATUS(status) : -1;
    HttpsOnceReply r;
    const bool tooLarge = got.size() > q.maxReply + 65536;
    if ((rc == 0 || tooLarge) && parse(got, q.maxReply, r)) return r;
    if (rc == 127) return failed(4, "the curl program was not found");
    return failed(rc == 5 || rc == 6 ? 1 : rc == 7 ? 2 : rc == 28 || rc < 0 ? 3 : 4, "curl error " + std::to_string(rc));
}

#endif

}  // namespace

HttpsOnceReply httpsOnce(const HttpsOnceRequest& q) {
    const bool secure = q.url.compare(0, 8, "https://") == 0;
    if (!secure && !(q.plainLoopback && q.url.compare(0, 17, "http://127.0.0.1:") == 0)) return failed(4, "only https:// addresses are used");
    if (!netgate::urlAllowed(q.url)) return failed(2, "incognito: nothing is sent");
    if (q.method.empty() || q.method.find_first_not_of("ABCDEFGHIJKLMNOPQRSTUVWXYZ") != std::string::npos) return failed(4, "bad method");
    if (!oneLine(q.url) || !oneLine(q.userAgent) || !oneLine(q.contentType)) return failed(4, "bad request");
    std::string head;
    if (!q.body.empty() || q.method == "POST" || q.method == "PUT") head += "Content-Type: " + (q.contentType.empty() ? std::string("application/json") : q.contentType) + "\r\n";
    for (const std::string& h : q.headers) {
        if (!oneLine(h)) return failed(4, "bad header");
        head += h + "\r\n";
    }
    return send(q, head, secure);
}

}  // namespace dect2
