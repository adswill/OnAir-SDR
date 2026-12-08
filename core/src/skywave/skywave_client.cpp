// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// The link to the Skywave engine helper (docs/SKYWAVE-ENGINE.md): OnAir listens on loopback, starts the helper, checks its token
// and exchanges frames with it. Web, Android and iOS cannot start processes: there the installation simply has no engine.
#include "dect2/skywave/skywave_client.h"
#if defined(__APPLE__)
#include <TargetConditionals.h>
#endif
#if defined(__EMSCRIPTEN__) || defined(__ANDROID__) || (defined(TARGET_OS_IPHONE) && TARGET_OS_IPHONE)
#define SKYWAVE_NO_ENGINE 1
#endif

#ifdef SKYWAVE_NO_ENGINE
namespace dect2::skywave {
Client& Client::instance() { static Client c; return c; }
std::string Client::enginePath() { return {}; }
bool Client::start(const Setup&, std::string& err) { err = "This installation has no Skywave engine."; return false; }
void Client::stop() {}
bool Client::running() const { return false; }
void Client::configure(const Setup&) {}
void Client::tune(double, double) {}
size_t Client::readIq(std::vector<std::complex<float>>&, double&, double&, int) { return 0; }
void Client::txStart(const TxStart&) {}
void Client::txIq(const std::complex<float>*, size_t) {}
void Client::txKey(bool) {}
void Client::txStop() {}
bool Client::txCut(std::string&) const { return false; }
std::vector<WideSignal> Client::wideSignals() const { return {}; }
void Client::sendChat(const std::string&, const std::string&) {}
Snapshot Client::snapshot() const { return {}; }
void Client::mute(const std::string&, bool) {}
std::vector<std::string> Client::muted() const { return {}; }
}  // namespace dect2::skywave
#else

#include "../net/netcompat.h"   // (winsock2.h before windows.h)
#include "dect2/mcp/mcp.h"
#include "dect2/common/incognito.h"
#include "dect2/net/netgate.h"
#include <algorithm>
#include <atomic>
#include <bit>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <filesystem>
#include <mutex>
#include <random>
#include <set>
#include <thread>
#ifdef _WIN32
#include <windows.h>
#else
#include <csignal>
#include <fcntl.h>
#include <spawn.h>
#include <sys/time.h>
#include <sys/wait.h>
#ifdef __APPLE__
#include <mach-o/dyld.h>
#endif
extern char** environ;
#endif

namespace dect2::skywave {
namespace {

using mcp::Json;
namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;

constexpr uint32_t kMaxPayload = 1u << 20;
constexpr int kJsonFrame = 0, kIqFrame = 1, kTxIqFrame = 3;
constexpr size_t kMaxQueuedSamples = 768000;   // one second of IQ at the default rate; older samples are dropped
constexpr size_t kMaxChat = 200;
constexpr size_t kMaxContacts = 200;
constexpr size_t kMaxReach = 64;
constexpr size_t kMaxTxText = 255;
constexpr int kTxStartMs = 2000;              // by then the engine reports a transmission it accepted
constexpr size_t kMaxWide = 32;                // other people's wide transmissions at once
constexpr int kHelloMs = 15000;
constexpr int kSendMs = 1000;                  // a send that makes no progress this long means the engine hangs

fs::path programDir() {
#ifdef _WIN32
    wchar_t b[32768];
    const DWORD n = GetModuleFileNameW(nullptr, b, 32768);
    return n > 0 && n < 32768 ? fs::path(std::wstring(b, n)).parent_path() : fs::path();
#elif defined(__APPLE__)
    char b[4096];
    uint32_t n = sizeof b;
    if (_NSGetExecutablePath(b, &n) != 0) return {};
    std::error_code ec;
    const fs::path p = fs::canonical(b, ec);
    return ec ? fs::path(b).parent_path() : p.parent_path();
#else
    std::error_code ec;
    const fs::path p = fs::read_symlink("/proc/self/exe", ec);
    return ec ? fs::path() : p.parent_path();
#endif
}

struct Process {
#ifdef _WIN32
    HANDLE h = nullptr;
    bool spawn(const std::string& path, const std::string& addr, const std::string& token) {
        const std::wstring exe = fs::u8path(path).wstring();
        std::wstring cmd = L"\"" + exe + L"\" --connect " + std::wstring(addr.begin(), addr.end());
        // this program's environment plus the token
        std::wstring env;
        if (wchar_t* all = GetEnvironmentStringsW()) {
            for (const wchar_t* p = all; *p; p += wcslen(p) + 1)
                if (_wcsnicmp(p, L"SKYWAVE_IPC_TOKEN=", 18) != 0) { env += p; env += L'\0'; }
            FreeEnvironmentStringsW(all);
        }
        env += L"SKYWAVE_IPC_TOKEN=" + std::wstring(token.begin(), token.end());
        env += L'\0';
        env += L'\0';
        STARTUPINFOW si{};
        si.cb = sizeof si;
        PROCESS_INFORMATION pi{};
        if (!CreateProcessW(exe.c_str(), cmd.data(), nullptr, nullptr, FALSE, CREATE_NO_WINDOW | CREATE_UNICODE_ENVIRONMENT, env.data(), nullptr, &si, &pi)) return false;
        CloseHandle(pi.hThread);
        h = pi.hProcess;
        return true;
    }
    bool exited() { return !h || WaitForSingleObject(h, 0) == WAIT_OBJECT_0; }
    void end(int graceMs) {
        if (!h) return;
        if (WaitForSingleObject(h, (DWORD)graceMs) != WAIT_OBJECT_0) { TerminateProcess(h, 1); WaitForSingleObject(h, 2000); }
        CloseHandle(h);
        h = nullptr;
    }
#else
    pid_t pid = -1;
    bool reaped = false;
    bool spawn(const std::string& path, const std::string& addr, const std::string& token) {
        std::vector<std::string> env;
        for (char** e = environ; *e; e++) if (strncmp(*e, "SKYWAVE_IPC_TOKEN=", 18) != 0) env.emplace_back(*e);
        env.push_back("SKYWAVE_IPC_TOKEN=" + token);
        std::vector<char*> envp;
        for (auto& e : env) envp.push_back(e.data());
        envp.push_back(nullptr);
        std::string a0 = path, a1 = "--connect", a2 = addr;
        char* argv[] = {a0.data(), a1.data(), a2.data(), nullptr};
        reaped = false;
        return posix_spawn(&pid, path.c_str(), nullptr, nullptr, argv, envp.data()) == 0;
    }
    bool exited() {
        if (pid <= 0 || reaped) return true;
        int st = 0;
        if (waitpid(pid, &st, WNOHANG) != 0) reaped = true;   // (-1: someone else collected it)
        return reaped;
    }
    void end(int graceMs) {
        const auto until = Clock::now() + std::chrono::milliseconds(graceMs);
        while (!exited() && Clock::now() < until) std::this_thread::sleep_for(std::chrono::milliseconds(10));
        if (!exited()) { kill(pid, SIGKILL); int st = 0; waitpid(pid, &st, 0); }
        pid = -1;
    }
#endif
};

void closeOnExec(sock_t s) {
#ifdef _WIN32
    SetHandleInformation((HANDLE)s, HANDLE_FLAG_INHERIT, 0);
#else
    fcntl(s, F_SETFD, FD_CLOEXEC);
#endif
}

bool sendAll(sock_t s, const void* d, size_t n) {
    const char* p = (const char*)d;
    while (n > 0) {
        const long long k = sockSend(s, p, n);
        if (k <= 0) return false;
        p += k;
        n -= (size_t)k;
    }
    return true;
}

// a field that may come as a text or as a number
std::string textOf(const Json& j, const char* key) {
    const Json* v = j.get(key);
    return !v ? std::string() : v->isStr() ? v->str : v->dump();
}
int64_t timeOf(const Json& j) {
    const double t = j.numOr("timeMs", 0);
    return t >= 0 && t < 9e15 ? (int64_t)t : 0;
}

// a wide signal's id: the relay numbers them, so a number or a text
std::string idOf(const Json& j) {
    return textOf(j, "id");
}

uint32_t le32(const unsigned char* p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }

struct Block {
    double centre = 0, rate = 0;
    std::vector<std::complex<float>> x;
};

// Everything behind Client (the header keeps no state, so there is one of these)
struct Link {
    std::mutex ctl;            // start and stop
    std::mutex mu;             // the snapshot, the setup, the queue
    std::mutex tx;             // the socket's writing side and its lifetime
    std::condition_variable cv;
    std::thread th;
    std::atomic<bool> stopping{false}, alive{false};
    sock_t listener = kBadSock, sock = kBadSock;
    Process proc;
    std::string token;
    Snapshot snap;
    Setup setup;
    double tuneCentre = 0, tuneRate = 768000;
    std::vector<WideSignal> wide;
    std::set<std::string> muted;   // callsigns; kept across restarts of the engine
    std::deque<Block> queue;
    size_t queued = 0;
    // the transmission asked for (under mu)
    bool txActive = false, txSeen = false, txWasCut = false;
    std::string txError, txWhy;   // an error since txStart; why it was cut
    Clock::time_point txAt;

    void notify(const std::string& text) {
        snap.notice = text;
        snap.noticeSeq++;
    }
    void cut() {
        txActive = false;
        txWasCut = true;
        txWhy = txError.empty() ? std::string("Skywave stopped the transmission.") : txError;
        if (txError.empty()) notify(txWhy);
        snap.onAir = false;
    }
    void freshSnapshot(uint64_t revision) {
        const uint64_t seq = snap.noticeSeq;
        snap = Snapshot{};
        snap.noticeSeq = seq;
        snap.revision = revision;
        txActive = txWasCut = false;
        queue.clear();
        queued = 0;
        wide.clear();
    }

    ~Link() { stop(); }

    void set(LinkState st, const std::string& reason) {
        std::lock_guard<std::mutex> lk(mu);
        snap.link = st;
        snap.reason = reason;
        snap.reasonCode.clear();
        snap.onAir = snap.onAir && st == LinkState::Online;
        snap.externalTx = snap.externalTx && st == LinkState::Online;
        snap.revision++;
    }

    bool send(int kind, const void* d, size_t n) {
        std::lock_guard<std::mutex> lk(tx);
        if (sock == kBadSock || n > kMaxPayload) return false;
        std::vector<unsigned char> f(5 + n);
        for (int i = 0; i < 4; i++) f[i] = (unsigned char)(n >> (8 * i));
        f[4] = (unsigned char)kind;
        if (n) memcpy(f.data() + 5, d, n);
        if (sendAll(sock, f.data(), f.size())) return true;
        sockShutdown(sock);   // half a frame may be out: the reader reports the failure
        return false;
    }
    void sendJson(const Json& j) { const std::string t = j.dump(); send(kJsonFrame, t.data(), t.size()); }

    void sendConfigure() {
        Setup s;
        { std::lock_guard<std::mutex> lk(mu); s = setup; }
        Json j = Json::object();
        j.setStr("type", "configure").setStr("callsign", s.callsign).setStr("grid", s.grid).setNum("lat", s.lat).setNum("lon", s.lon)
            .setStr("antenna", s.antenna).setNum("antennaHeightM", s.antennaHeightM).setNum("antennaAzimuthDeg", s.antennaAzimuthDeg)
            .setStr("noise", s.noise).setNum("powerW", s.powerW).setStr("rxSite", s.rxSite);
        sendJson(j);
    }
    void sendTune() {
        double c, r;
        { std::lock_guard<std::mutex> lk(mu); c = tuneCentre; r = tuneRate; }
        if (!(c > 0)) return;
        Json j = Json::object();
        j.setStr("type", "tune").setNum("centerHz", c).setNum("rateHz", r);
        sendJson(j);
    }

    void sendMute(const std::string& call, bool on) {
        Json j = Json::object();
        j.setStr("type", "mute").setStr("callsign", call).setBool("muted", on);
        sendJson(j);
    }
    void sendMuted() {
        std::set<std::string> m;
        { std::lock_guard<std::mutex> lk(mu); m = muted; }
        for (const auto& c : m) sendMute(c, true);
    }

    bool start(const Setup& s, std::string& err) {
        std::lock_guard<std::mutex> lk(ctl);
        // the engine is a program with its own internet connection, which the network gate cannot hold back
        if (netgate::active() || incognito::active()) { err = "Skywave is off in incognito."; return false; }
        if (alive) { { std::lock_guard<std::mutex> l2(mu); setup = s; } sendConfigure(); return true; }
        finish();   // what a failed run left behind
        const std::string path = Client::enginePath();
        if (path.empty()) { err = "This installation has no Skywave engine."; return false; }
        netInit();
        listener = socket(AF_INET, SOCK_STREAM, 0);
        sockaddr_in a{};
        a.sin_family = AF_INET;
        a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        socklen_t len = sizeof a;
        if (listener == kBadSock || netgate::bind(listener, (const sockaddr*)&a, sizeof a) != 0 || listen(listener, 4) != 0 || getsockname(listener, (sockaddr*)&a, &len) != 0) {
            err = "OnAir could not open a local connection for the Skywave engine.";
            finish();
            return false;
        }
        closeOnExec(listener);
        std::random_device rd;
        char hex[33];
        for (int i = 0; i < 4; i++) snprintf(hex + 8 * i, 9, "%08x", (unsigned)rd());
        token = hex;
        {
            std::lock_guard<std::mutex> l2(mu);
            freshSnapshot(snap.revision);
            setup = s;
        }
        set(LinkState::Starting, "");
        if (!proc.spawn(path, "127.0.0.1:" + std::to_string(ntohs(a.sin_port)), token)) {
            err = "The Skywave engine could not be started.";
            set(LinkState::Failed, err);
            finish();
            return false;
        }
        stopping = false;
        alive = true;
        th = std::thread([this] { run(); });
        return true;
    }

    // joins the reader and releases the process and the sockets (ctl held, or from the destructor)
    void finish() {
        if (th.joinable()) {
            stopping = true;
            th.join();
        }
        {
            std::lock_guard<std::mutex> lk(tx);
            if (sock != kBadSock) { sockShutdown(sock); sockClose(sock); sock = kBadSock; }
        }
        if (listener != kBadSock) { sockClose(listener); listener = kBadSock; }
        proc.end(2000);
        alive = false;
    }
    void stop() {
        std::lock_guard<std::mutex> lk(ctl);
        stopping = true;
        Json q = Json::object();
        q.setStr("type", "quit");
        sendJson(q);
        finish();
        {
            std::lock_guard<std::mutex> l2(mu);
            freshSnapshot(snap.revision + 1);
        }
        cv.notify_all();
    }

    void fail(const char* why) {
        {
            std::lock_guard<std::mutex> lk(mu);
            wide.clear();
            if (txActive && !stopping) { txError = why; notify(why); cut(); }
        }
        if (!stopping) set(LinkState::Failed, why);
        {
            std::lock_guard<std::mutex> lk(tx);
            if (sock != kBadSock) sockShutdown(sock);   // the engine exits when the connection closes
        }
        alive = false;
        cv.notify_all();
    }

    // n bytes from s; false when it closed, failed, the deadline passed or a stop was asked for
    bool recvAll(sock_t s, unsigned char* d, size_t n, Clock::time_point deadline = Clock::time_point::max()) {
        while (n > 0) {
            if (stopping || Clock::now() > deadline) return false;
            const int r = sockWait(s, false, 50);
            if (r < 0) return false;
            if (r == 0) continue;
            const long long k = sockRecv(s, d, n);
            if (k <= 0) return false;
            d += k;
            n -= (size_t)k;
        }
        return true;
    }

    // the connection whose first frame is a hello with our token; every other one is dropped
    bool greet() {
        const auto deadline = Clock::now() + std::chrono::milliseconds(kHelloMs);
        while (!stopping && Clock::now() < deadline) {
            if (sockWait(listener, false, 50) <= 0) {
                if (proc.exited() && sockWait(listener, false, 0) <= 0) return false;
                continue;
            }
            const sock_t s = accept(listener, nullptr, nullptr);
            if (s == kBadSock) continue;
            closeOnExec(s);
            unsigned char h[5];
            const auto helloBy = std::min(deadline, Clock::now() + std::chrono::seconds(3));
            bool ok = recvAll(s, h, 5, helloBy) && h[4] == kJsonFrame && le32(h) <= 4096;
            if (ok) {
                std::string t(le32(h), '\0');
                Json j;
                std::string e;
                ok = recvAll(s, (unsigned char*)t.data(), t.size(), helloBy) && mcp::parseJson(t, j, e) && j.strOr("type") == "hello" && j.strOr("token") == token;
            }
            if (!ok) { sockClose(s); continue; }
#ifdef _WIN32
            const DWORD to = kSendMs;
            setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, (const char*)&to, sizeof to);
#else
            const timeval to{kSendMs / 1000, (kSendMs % 1000) * 1000};
            setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, &to, sizeof to);
#ifdef SO_NOSIGPIPE
            const int on = 1;
            setsockopt(s, SOL_SOCKET, SO_NOSIGPIPE, &on, sizeof on);
#endif
#endif
            std::lock_guard<std::mutex> lk(tx);
            sock = s;
            return true;
        }
        return false;
    }

    void run() {
        if (!greet()) { fail("The Skywave engine did not connect. It may have stopped while starting."); return; }
        set(LinkState::Connecting, "");
        sendConfigure();
        sendTune();
        sendMuted();
        const sock_t s = sock;   // only this thread's owner closes it, after joining
        std::vector<unsigned char> p;
        for (;;) {
            unsigned char h[5];
            if (!recvAll(s, h, 5)) break;
            const uint32_t n = le32(h);
            if (n > kMaxPayload) { fail("The Skywave engine sent data OnAir cannot read, so it was stopped."); return; }
            p.resize(n);
            if (n && !recvAll(s, p.data(), n)) break;
            if (h[4] == kJsonFrame) onJson(p);
            else if (h[4] == kIqFrame) onIq(p);
        }
        fail("The Skywave engine stopped unexpectedly.");
    }

    void onIq(const std::vector<unsigned char>& p) {
        if (p.size() < 16) return;
        Block b;
        b.centre = std::bit_cast<double>((uint64_t)le32(p.data()) | ((uint64_t)le32(p.data() + 4) << 32));
        b.rate = le32(p.data() + 8);
        const size_t n = (p.size() - 12) / 4;
        b.x.resize(n);
        const unsigned char* d = p.data() + 12;
        for (size_t i = 0; i < n; i++, d += 4)
            b.x[i] = {(float)(int16_t)(d[0] | (d[1] << 8)) / 32768.f, (float)(int16_t)(d[2] | (d[3] << 8)) / 32768.f};
        {
            std::lock_guard<std::mutex> lk(mu);
            queued += n;
            queue.push_back(std::move(b));
            while (queued > kMaxQueuedSamples && queue.size() > 1) { queued -= queue.front().x.size(); queue.pop_front(); }
        }
        cv.notify_all();
    }

    void onJson(const std::vector<unsigned char>& p) {
        Json j;
        std::string e;
        if (!mcp::parseJson(std::string(p.begin(), p.end()), j, e) || !j.isObj()) return;
        const std::string type = j.strOr("type");
        const Json* list = j.get("list");
        std::lock_guard<std::mutex> lk(mu);
        if (type == "status") {
            const std::string l = j.strOr("link");
            if (l == "online") snap.link = LinkState::Online;
            else if (l == "offline") snap.link = LinkState::Offline;
            else if (l == "connecting") snap.link = LinkState::Connecting;
            snap.reason = j.strOr("reason");
            snap.reasonCode = j.strOr("reasonCode");
            snap.callsign = j.strOr("callsign", snap.callsign);
            snap.signedIn = j.boolOr("signedIn", snap.signedIn);
            snap.canTransmit = j.boolOr("canTransmit", snap.canTransmit);
            snap.onAir = j.boolOr("onAir", snap.onAir);
            snap.externalTx = j.boolOr("externalTx", snap.externalTx);
            snap.iqPort = (int)std::clamp(j.numOr("iqPort", snap.iqPort), 0.0, 65535.0);
            snap.playersOnline = (int)std::clamp(j.numOr("playersOnline", snap.playersOnline), 0.0, 1e9);
            snap.smeterDbm = j.numOr("smeterDbm", snap.smeterDbm);
            snap.rxSite = j.strOr("rxSite", snap.rxSite);
            if (txActive) {
                // off the air after it was on, after an error, or because it never came on
                if (snap.onAir) txSeen = true;
                else if (txSeen || !txError.empty() || Clock::now() - txAt > std::chrono::milliseconds(kTxStartMs)) cut();
            }
        } else if (type == "sites" && list && list->isArr()) {
            snap.sites.clear();
            for (const Json& o : list->arr)
                snap.sites.push_back({o.strOr("id"), o.strOr("name"), o.numOr("lat", 0), o.numOr("lon", 0), (int)std::clamp(o.numOr("rtlPort", 0), 0.0, 65535.0)});
        } else if (type == "wideBegin") {
            WideSignal w;
            w.id = idOf(j); w.from = j.strOr("from"); w.modeId = j.strOr("modeId");
            const Json* params = j.get("params");
            w.params = params && params->isObj() ? params->dump() : "{}";
            w.freqHz = j.numOr("freqHz", 0); w.bandwidthHz = j.numOr("bandwidthHz", 0); w.signalDbm = j.numOr("signalDbm", -200);
            std::erase_if(wide, [&](const WideSignal& o) { return o.id == w.id; });
            if (wide.size() < kMaxWide) wide.push_back(std::move(w));
        } else if (type == "wideEnd") {
            const std::string id = idOf(j);
            std::erase_if(wide, [&](const WideSignal& o) { return o.id == id; });
        } else if (type == "stations" && list && list->isArr()) {
            snap.stations.clear();
            for (const Json& o : list->arr) {
                Station s;
                s.id = o.strOr("id"); s.name = o.strOr("name"); s.kind = o.strOr("kind"); s.mode = o.strOr("mode");
                s.freqHz = o.numOr("freqHz", 0); s.lat = o.numOr("lat", 0); s.lon = o.numOr("lon", 0); s.powerW = o.numOr("powerW", 0);
                s.signalDbm = o.numOr("signalDbm", -200); s.snrDb = o.numOr("snrDb", -100);
                s.distanceKm = o.numOr("distanceKm", 0); s.bearingDeg = o.numOr("bearingDeg", 0);
                s.onAir = o.boolOr("onAir", false);
                s.uplinkHz = o.numOr("uplinkHz", 0); s.elevationDeg = o.numOr("elevationDeg", 0); s.upElevationDeg = o.numOr("upElevationDeg", 0);
                s.passStartUnix = o.numOr("passStartUnix", 0); s.passEndUnix = o.numOr("passEndUnix", 0);
                s.dopplerHz = o.numOr("dopplerHz", 0); s.maxElevationDeg = o.numOr("maxElevationDeg", 0); s.grid = o.strOr("grid");
                s.rangeKm = o.numOr("rangeKm", 0); s.upInRange = o.boolOr("upInRange", false); s.nextUnix = o.numOr("nextUnix", 0);
                snap.stations.push_back(std::move(s));
            }
        } else if (type == "players" && list && list->isArr()) {
            snap.players.clear();
            for (const Json& o : list->arr) {
                Player q;
                q.callsign = o.strOr("callsign"); q.grid = o.strOr("grid"); q.mode = o.strOr("mode");
                q.freqHz = o.numOr("freqHz", 0); q.snrDb = o.numOr("snrDb", -100); q.lat = o.numOr("lat", 0); q.lon = o.numOr("lon", 0);
                q.onAir = o.boolOr("onAir", false);
                snap.players.push_back(std::move(q));
            }
        } else if (type == "sky") {
            snap.sky = Sky{};
            snap.sky.sfi = j.numOr("sfi", 0); snap.sky.kIndex = j.numOr("kIndex", 0); snap.sky.aIndex = j.numOr("aIndex", 0);
            snap.sky.mufHz = j.numOr("mufHz", 0); snap.sky.xray = j.strOr("xray");
            if (const Json* bands = j.get("bands"); bands && bands->isArr())
                for (const Json& o : bands->arr)
                    snap.sky.bands.push_back({o.strOr("name"), o.numOr("lowHz", 0), o.numOr("highHz", 0), (int)std::clamp(o.numOr("state", 0), 0.0, 2.0)});
        } else if (type == "chat") {
            snap.chat.push_back({j.strOr("room"), j.strOr("from"), j.strOr("text"), timeOf(j)});
            if (snap.chat.size() > kMaxChat) snap.chat.erase(snap.chat.begin());
        } else if (type == "log") {
            snap.contacts.push_back({j.strOr("call"), j.strOr("mode"), textOf(j, "rstSent"), textOf(j, "rstRcvd"), j.strOr("grid"), j.numOr("freqHz", 0), timeOf(j)});
            if (snap.contacts.size() > kMaxContacts) snap.contacts.erase(snap.contacts.begin());
        } else if (type == "reach" && list && list->isArr()) {
            snap.reach = Reach{j.numOr("hz", 0), {}};
            for (const Json& o : list->arr)
                if (snap.reach.list.size() < kMaxReach) snap.reach.list.push_back({o.strOr("site"), o.numOr("snrDb", -100)});
        } else if (type == "error") {
            const std::string text = j.strOr("text");
            if (txActive) txError = text;
            notify(text);
        } else return;
        snap.revision++;
    }
};

Link& link() { static Link l; return l; }

}  // namespace

Client& Client::instance() { static Client c; return c; }

std::string Client::enginePath() {
    std::error_code ec;
    auto file = [&](const fs::path& p) { return fs::is_regular_file(p, ec); };
    if (const char* e = std::getenv("ONAIR_SKYWAVE_ENGINE"); e && *e) return file(fs::u8path(e)) ? std::string(e) : std::string();
#ifdef _WIN32
    const char* name = "skywave-engine.exe";
#else
    const char* name = "skywave-engine";
#endif
    const fs::path dir = programDir();   // inside a macOS bundle this is Contents/MacOS
    if (dir.empty()) return {};
    for (const fs::path& p : {dir / name, dir.parent_path() / "Helpers" / name})
        if (file(p)) { const auto u = p.u8string(); return std::string(u.begin(), u.end()); }
    return {};
}

bool Client::start(const Setup& setup, std::string& err) { return link().start(setup, err); }
void Client::stop() { link().stop(); }
bool Client::running() const { return link().alive.load(); }

void Client::configure(const Setup& setup) {
    Link& l = link();
    { std::lock_guard<std::mutex> lk(l.mu); l.setup = setup; }
    l.sendConfigure();
}

void Client::tune(double centerHz, double rateHz) {
    Link& l = link();
    { std::lock_guard<std::mutex> lk(l.mu); l.tuneCentre = centerHz; l.tuneRate = rateHz; }
    l.sendTune();
}

size_t Client::readIq(std::vector<std::complex<float>>& out, double& centerHz, double& rateHz, int timeoutMs) {
    Link& l = link();
    std::unique_lock<std::mutex> lk(l.mu);
    l.cv.wait_for(lk, std::chrono::milliseconds(timeoutMs), [&] { return !l.queue.empty(); });
    if (l.queue.empty()) return 0;
    centerHz = l.queue.front().centre;
    rateHz = l.queue.front().rate;
    size_t n = 0;
    while (!l.queue.empty() && l.queue.front().centre == centerHz && l.queue.front().rate == rateHz) {
        const std::vector<std::complex<float>>& x = l.queue.front().x;
        out.insert(out.end(), x.begin(), x.end());
        n += x.size();
        l.queued -= x.size();
        l.queue.pop_front();
    }
    return n;
}

void Client::txStart(const TxStart& t) {
    Json params;
    std::string e;
    if (!mcp::parseJson(t.params, params, e) || !params.isObj()) params = Json::object();
    Json j = Json::object();
    j.setStr("type", "txStart").setNum("freqHz", t.freqHz).setNum("bandwidthHz", t.bandwidthHz).setNum("sampleRate", t.sampleRate)
        .setNum("powerW", t.powerW).setStr("modeId", t.modeId).setBool("wide", t.wide).set("params", std::move(params));
    if (!t.text.empty()) {
        size_t n = std::min(t.text.size(), kMaxTxText);
        while (n > 0 && n < t.text.size() && ((unsigned char)t.text[n] & 0xC0) == 0x80) n--;   // not inside a UTF-8 character
        j.setStr("text", t.text.substr(0, n));
    }
    Link& l = link();
    {
        std::lock_guard<std::mutex> lk(l.mu);
        l.txActive = true;
        l.txSeen = l.txWasCut = false;
        l.txError.clear();
        l.txAt = Clock::now();
    }
    l.sendJson(j);
}

void Client::txIq(const std::complex<float>* samples, size_t n) {
    auto s16 = [](float v) { return (uint16_t)(int16_t)std::lrintf(std::isfinite(v) ? std::clamp(v, -1.f, 1.f) * 32767.f : 0.f); };
    std::vector<unsigned char> b;
    while (n > 0) {
        const size_t k = std::min<size_t>(n, kMaxPayload / 4);
        b.resize(4 * k);
        for (size_t i = 0; i < k; i++) {
            const uint16_t re = s16(samples[i].real()), im = s16(samples[i].imag());
            b[4 * i] = (unsigned char)re; b[4 * i + 1] = (unsigned char)(re >> 8);
            b[4 * i + 2] = (unsigned char)im; b[4 * i + 3] = (unsigned char)(im >> 8);
        }
        if (!link().send(kTxIqFrame, b.data(), b.size())) return;
        samples += k;
        n -= k;
    }
}

std::vector<WideSignal> Client::wideSignals() const {
    Link& l = link();
    std::lock_guard<std::mutex> lk(l.mu);
    return l.wide;
}

void Client::txKey(bool down) {
    Json j = Json::object();
    j.setStr("type", "txKey").setBool("down", down);
    link().sendJson(j);
}

void Client::txStop() {
    Json j = Json::object();
    j.setStr("type", "txStop");
    Link& l = link();
    { std::lock_guard<std::mutex> lk(l.mu); l.txActive = false; }   // our own stop is not a cut
    l.sendJson(j);
}

bool Client::txCut(std::string& why) const {
    Link& l = link();
    std::lock_guard<std::mutex> lk(l.mu);
    if (!l.txWasCut) return false;
    why = l.txWhy;
    return true;
}

void Client::sendChat(const std::string& room, const std::string& text) {
    Json j = Json::object();
    j.setStr("type", "chat").setStr("room", room).setStr("text", text);
    link().sendJson(j);
}

Snapshot Client::snapshot() const {
    Link& l = link();
    std::lock_guard<std::mutex> lk(l.mu);
    Snapshot s = l.snap;
    std::erase_if(s.chat, [&](const auto& c) { return l.muted.count(c.from) > 0; });
    return s;
}

void Client::mute(const std::string& callsign, bool on) {
    Link& l = link();
    {
        std::lock_guard<std::mutex> lk(l.mu);
        if (on) l.muted.insert(callsign); else l.muted.erase(callsign);
        l.snap.revision++;
    }
    l.sendMute(callsign, on);
}

std::vector<std::string> Client::muted() const {
    Link& l = link();
    std::lock_guard<std::mutex> lk(l.mu);
    return {l.muted.begin(), l.muted.end()};
}

}  // namespace dect2::skywave
#endif
