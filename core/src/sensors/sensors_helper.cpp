// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// See sensors_helper.h. A writer thread owns the program: it starts it, writes the queue to its stdin and restarts it; a reader
// thread per program collects its lines. The receive thread only touches the queue.
// The program is part of OnAir, opens no connection and writes no file, and gets fixed arguments, so incognito mode runs it too.
#include "sensors_helper.h"
#include "dect2/common/thread_name.h"
#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <mutex>
#include <thread>

#if defined(__EMSCRIPTEN__) || defined(DECT2_IOS)
#define ONAIR_NO_PROCESSES 1
#elif defined(_WIN32)
#include <windows.h>
#else
#include <cerrno>
#include <csignal>
#include <fcntl.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>
#if defined(__APPLE__)
#include <mach-o/dyld.h>
#endif
#if defined(__ANDROID__)
#include <dlfcn.h>
#endif
extern char** environ;
#endif

namespace dect2::sensors {

namespace {

const char* const kUnsupported = "This version of OnAir cannot run the sensor decoder program, so no sensors are decoded here.";
const char* const kMissing = "The sensor decoder program onair-rtl433 was not found next to OnAir, so no sensors are decoded. Reinstall OnAir.";
const char* const kNoStart = "The sensor decoder program onair-rtl433 could not be started, so no sensors are decoded.";
const char* const kEnded = "The sensor decoder program onair-rtl433 stopped; it is being started again.";

#if defined(ONAIR_NO_PROCESSES)

struct Proc {
    bool start(const std::string&, const std::vector<std::string>&) { return false; }
    bool write(const char*, size_t) { return false; }
    long read(char*, size_t) { return 0; }
    void closeIn() {}
    void kill() {}
    void close() {}
};

#elif defined(_WIN32)

std::wstring wide(const std::string& s) {
    const int n = MultiByteToWideChar(CP_UTF8, 0, s.data(), (int)s.size(), nullptr, 0);
    std::wstring w((size_t)n, L'\0');
    if (n) MultiByteToWideChar(CP_UTF8, 0, s.data(), (int)s.size(), w.data(), n);
    return w;
}
std::string narrow(const wchar_t* w, size_t len) {
    const int n = WideCharToMultiByte(CP_UTF8, 0, w, (int)len, nullptr, 0, nullptr, nullptr);
    std::string s((size_t)n, '\0');
    if (n) WideCharToMultiByte(CP_UTF8, 0, w, (int)len, s.data(), n, nullptr, nullptr);
    return s;
}

struct Proc {
    HANDLE process = nullptr, in = nullptr, out = nullptr;
    bool start(const std::string& path, const std::vector<std::string>& args) {
        SECURITY_ATTRIBUTES sa{sizeof sa, nullptr, TRUE};
        HANDLE childIn = nullptr, childOut = nullptr;
        if (!CreatePipe(&childIn, &in, &sa, 1 << 16)) return false;
        if (!CreatePipe(&out, &childOut, &sa, 1 << 16)) { CloseHandle(childIn); closeIn(); return false; }
        SetHandleInformation(in, HANDLE_FLAG_INHERIT, 0);
        SetHandleInformation(out, HANDLE_FLAG_INHERIT, 0);
        HANDLE nul = CreateFileW(L"NUL", GENERIC_WRITE, FILE_SHARE_WRITE, &sa, OPEN_EXISTING, 0, nullptr);
        std::wstring cmd = L"\"" + wide(path) + L"\"";
        for (const auto& a : args) cmd += L" " + wide(a);   // fixed words only (--pipe, --list)
        // the program gets these three handles and nothing else this process holds
        HANDLE keep[3] = {childIn, childOut, nul};
        SIZE_T size = 0;
        InitializeProcThreadAttributeList(nullptr, 1, 0, &size);
        std::vector<char> mem(size);
        STARTUPINFOEXW si{};
        si.StartupInfo.cb = sizeof si;
        si.StartupInfo.dwFlags = STARTF_USESTDHANDLES;
        si.StartupInfo.hStdInput = childIn;
        si.StartupInfo.hStdOutput = childOut;
        si.StartupInfo.hStdError = nul;
        si.lpAttributeList = (LPPROC_THREAD_ATTRIBUTE_LIST)mem.data();
        PROCESS_INFORMATION pi{};
        BOOL ok = InitializeProcThreadAttributeList(si.lpAttributeList, 1, 0, &size);
        if (ok) {
            ok = UpdateProcThreadAttribute(si.lpAttributeList, 0, PROC_THREAD_ATTRIBUTE_HANDLE_LIST, keep, sizeof keep, nullptr, nullptr) &&
                 CreateProcessW(nullptr, cmd.data(), nullptr, nullptr, TRUE, CREATE_NO_WINDOW | EXTENDED_STARTUPINFO_PRESENT, nullptr, nullptr, &si.StartupInfo, &pi);
            DeleteProcThreadAttributeList(si.lpAttributeList);
        }
        CloseHandle(childIn);
        CloseHandle(childOut);
        if (nul != INVALID_HANDLE_VALUE) CloseHandle(nul);
        if (!ok) { close(); return false; }
        CloseHandle(pi.hThread);
        process = pi.hProcess;
        return true;
    }
    bool write(const char* p, size_t n) {
        while (n) {
            DWORD w = 0;
            if (!in || !WriteFile(in, p, (DWORD)std::min<size_t>(n, 1 << 16), &w, nullptr) || !w) return false;
            p += w; n -= w;
        }
        return true;
    }
    long read(char* p, size_t n) {
        DWORD r = 0;
        return out && ReadFile(out, p, (DWORD)n, &r, nullptr) ? (long)r : 0;
    }
    void closeIn() { if (in) { CloseHandle(in); in = nullptr; } }
    void kill() { if (process) TerminateProcess(process, 1); }
    void close() {   // after the reader has ended
        closeIn();
        if (out) { CloseHandle(out); out = nullptr; }
        if (process) { WaitForSingleObject(process, 2000); CloseHandle(process); process = nullptr; }
    }
};

#else

struct Proc {
    pid_t pid = -1;
    int in = -1, out = -1;
    bool start(const std::string& path, const std::vector<std::string>& args) {
        signal(SIGPIPE, SIG_IGN);   // a write to a program that has ended returns an error instead of ending OnAir
        int a[2], b[2];
        if (pipe(a) != 0) return false;
        if (pipe(b) != 0) { ::close(a[0]); ::close(a[1]); return false; }
        for (int fd : {a[0], a[1], b[0], b[1]}) fcntl(fd, F_SETFD, FD_CLOEXEC);
        posix_spawn_file_actions_t fa;
        posix_spawn_file_actions_init(&fa);
        posix_spawn_file_actions_adddup2(&fa, a[0], 0);
        posix_spawn_file_actions_adddup2(&fa, b[1], 1);
        std::vector<char*> argv;
        argv.push_back(const_cast<char*>(path.c_str()));
        for (const auto& s : args) argv.push_back(const_cast<char*>(s.c_str()));
        argv.push_back(nullptr);
        const int rc = posix_spawn(&pid, path.c_str(), &fa, nullptr, argv.data(), environ);
        posix_spawn_file_actions_destroy(&fa);
        ::close(a[0]);
        ::close(b[1]);
        in = a[1]; out = b[0];
        if (rc != 0) { pid = -1; close(); return false; }
        return true;
    }
    bool write(const char* p, size_t n) {
        while (n) {
            const ssize_t w = ::write(in, p, n);
            if (w < 0) { if (errno == EINTR) continue; return false; }
            p += w; n -= (size_t)w;
        }
        return true;
    }
    long read(char* p, size_t n) {
        for (;;) {
            const ssize_t r = ::read(out, p, n);
            if (r < 0 && errno == EINTR) continue;
            return r > 0 ? (long)r : 0;
        }
    }
    void closeIn() { if (in >= 0) { ::close(in); in = -1; } }
    void kill() { if (pid > 0) ::kill(pid, SIGKILL); }
    void close() {   // after the reader has ended
        closeIn();
        if (out >= 0) { ::close(out); out = -1; }
        if (pid > 0) { int st = 0; waitpid(pid, &st, 0); pid = -1; }
    }
};

#endif

bool isFile(const std::string& p) {
#if defined(ONAIR_NO_PROCESSES)
    (void)p; return false;
#elif defined(_WIN32)
    const DWORD a = GetFileAttributesW(wide(p).c_str());
    return a != INVALID_FILE_ATTRIBUTES && !(a & FILE_ATTRIBUTE_DIRECTORY);
#else
    return access(p.c_str(), X_OK) == 0;
#endif
}

// the folder of this program (Android: of the native library, where the system unpacks what may be run)
std::string ownDir() {
    std::string p;
#if defined(ONAIR_NO_PROCESSES)
#elif defined(_WIN32)
    wchar_t b[4096];
    const DWORD n = GetModuleFileNameW(nullptr, b, 4096);
    p = narrow(b, n);
#elif defined(__ANDROID__)
    Dl_info info{};
    if (dladdr((const void*)&isFile, &info) && info.dli_fname) p = info.dli_fname;
#elif defined(__APPLE__)
    char b[4096]; uint32_t n = sizeof b;
    if (_NSGetExecutablePath(b, &n) == 0) { char r[4096]; p = realpath(b, r) ? r : b; }
#else
    char b[4096];
    const ssize_t n = readlink("/proc/self/exe", b, sizeof b - 1);
    if (n > 0) p.assign(b, (size_t)n);
#endif
    const size_t k = p.find_last_of("/\\");
    return k == std::string::npos ? std::string() : p.substr(0, k);
}

std::string notThere() {
#if defined(ONAIR_NO_PROCESSES)
    return kUnsupported;
#else
    return kMissing;
#endif
}

} // namespace

std::string helperPath() {
    if (const char* e = std::getenv("ONAIR_RTL433")) return isFile(e) ? std::string(e) : std::string();
    const std::string d = ownDir();
    if (d.empty()) return {};
#if defined(__ANDROID__)
    const char* names[] = {"/libonair_rtl433.so"};
#elif defined(_WIN32)
    const char* names[] = {"\\onair-rtl433.exe"};
#else
    const char* names[] = {"/onair-rtl433", "/../lib/onair/onair-rtl433"};
#endif
    for (const char* n : names) if (isFile(d + n)) return d + n;
    return {};
}

bool helperRun(const std::vector<std::string>& args, const std::string& input, std::string& output, std::string& err) {
    output.clear();
    const std::string path = helperPath();
    if (path.empty()) { err = notThere(); return false; }
    Proc pr;
    if (!pr.start(path, args)) { err = kNoStart; return false; }
    pr.write(input.data(), input.size());   // short: it fits in the pipe before the program reads it
    pr.closeIn();
    char b[4096];
    long n;
    while ((n = pr.read(b, sizeof b)) > 0 && output.size() < (1u << 20)) output.append(b, (size_t)n);
    pr.kill();
    pr.close();
    return true;
}

namespace {
constexpr size_t kQueueBytes = 8u << 20;   // about four seconds of samples
constexpr size_t kInboxLines = 20000;
using Clock = std::chrono::steady_clock;
}

struct HelperLink::Impl {
    std::mutex mu;
    std::condition_variable cv, doneCv;
    std::deque<std::string> q;
    size_t qBytes = 0;
    std::string settings;
    uint64_t gen = 0;
    std::deque<std::string> inbox;
    std::string problem;
    uint64_t syncSent = 0, syncSeen = 0, failures = 0;
    bool stop = false, running = false, dead = false;
    Clock::time_point progress = Clock::now(), startedAt, nextStart;
    int backoffSec = 0;
    Proc proc;   // started and closed by the writer only; kill() under mu
    std::thread writer, reader;

    void readerMain() {
        std::string acc;
        char b[8192];
        long n;
        while ((n = proc.read(b, sizeof b)) > 0) {
            acc.append(b, (size_t)n);
            size_t from = 0, nl;
            std::lock_guard<std::mutex> lk(mu);
            while ((nl = acc.find('\n', from)) != std::string::npos) {
                std::string line = acc.substr(from, nl - from);
                from = nl + 1;
                problem.clear();
                static const char kSync[] = "{\"type\":\"sync\",\"token\":\"";
                if (line.rfind(kSync, 0) == 0) {
                    const uint64_t t = std::strtoull(line.c_str() + sizeof kSync - 1, nullptr, 10);
                    if (t) syncSeen = t;
                    doneCv.notify_all();
                }
                if (inbox.size() >= kInboxLines) inbox.pop_front();
                inbox.push_back(std::move(line));
            }
            acc.erase(0, from);
            if (acc.size() > (1u << 20)) acc.clear();
        }
        std::lock_guard<std::mutex> lk(mu);
        dead = true;
        if (!stop) { problem = kEnded; failures++; }
        doneCv.notify_all();
    }

    // writer thread: ends the program and plans the next start
    void closeProc() {
        { std::lock_guard<std::mutex> lk(mu); if (!running) return; proc.kill(); }
        if (reader.joinable()) reader.join();
        std::lock_guard<std::mutex> lk(mu);
        proc.close();
        running = false;
        // a program that ran for a while comes back at once; one that keeps ending is given more and more time
        if (Clock::now() - startedAt > std::chrono::seconds(10)) backoffSec = 0;
        nextStart = Clock::now() + std::chrono::seconds(backoffSec);
        backoffSec = std::min(30, backoffSec ? backoffSec * 2 : 1);
    }

    bool startProc() {
        const std::string path = helperPath();
        std::lock_guard<std::mutex> lk(mu);
        if (stop) return false;
        if (path.empty() || !proc.start(path, {"--pipe"})) {
            problem = path.empty() ? notThere() : std::string(kNoStart);
            nextStart = Clock::now() + std::chrono::seconds(2);
            return false;
        }
        running = true;
        dead = false;
        startedAt = progress = Clock::now();
        reader = dect2::namedThread("onair-sens-rd", [this] { readerMain(); });
        return true;
    }

    void writerMain() {
        uint64_t sentGen = 0;
        for (;;) {
            std::string item;
            {
                std::unique_lock<std::mutex> lk(mu);
                cv.wait(lk, [&] { return stop || !q.empty(); });
                if (stop) break;
                item = std::move(q.front());
                q.pop_front();
                qBytes -= std::min(qBytes, item.size());
            }
            bool alive;
            { std::lock_guard<std::mutex> lk(mu); alive = running && !dead; }
            if (!alive) {
                closeProc();
                bool due;
                { std::lock_guard<std::mutex> lk(mu); due = Clock::now() >= nextStart; }
                if (!due || !startProc()) {
                    std::lock_guard<std::mutex> lk(mu);
                    failures++;
                    doneCv.notify_all();
                    continue;
                }
                sentGen = 0;
            }
            std::string cfg;
            { std::lock_guard<std::mutex> lk(mu); if (sentGen != gen) { cfg = settings; sentGen = gen; } }
            const bool ok = (cfg.empty() || proc.write(cfg.data(), cfg.size())) && proc.write(item.data(), item.size());
            std::lock_guard<std::mutex> lk(mu);
            progress = Clock::now();
            if (!ok) { dead = true; problem = kEnded; failures++; doneCv.notify_all(); }
        }
        closeProc();
    }

    // mu held
    void push(std::string bytes) {
        if (!writer.joinable()) writer = dect2::namedThread("onair-sens-wr", [this] { writerMain(); });
        qBytes += bytes.size();
        q.push_back(std::move(bytes));
        cv.notify_one();
    }
};

HelperLink::HelperLink() : p_(new Impl) {}

HelperLink::~HelperLink() {
    {
        std::lock_guard<std::mutex> lk(p_->mu);
        p_->stop = true;
        if (p_->running) p_->proc.kill();   // frees a writer that waits on the pipe
        p_->cv.notify_all();
    }
    if (p_->writer.joinable()) p_->writer.join();
}

void HelperLink::setSettings(const std::string& commands) {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (commands == p_->settings) return;
    p_->settings = commands;
    p_->gen++;
}

bool HelperLink::send(std::string bytes, bool mayDrop) {
#if defined(ONAIR_NO_PROCESSES)
    (void)bytes; (void)mayDrop;
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->problem = kUnsupported;
    return false;
#else
    std::lock_guard<std::mutex> lk(p_->mu);
    if (mayDrop && p_->qBytes + bytes.size() > kQueueBytes) {
        // nothing has moved for a long time: the program hangs, a new one takes over
        if (p_->running && Clock::now() - p_->progress > std::chrono::seconds(10)) p_->proc.kill();
        return false;
    }
    p_->push(std::move(bytes));
    return true;
#endif
}

void HelperLink::sendIfRunning(const std::string& commands) {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (p_->running) p_->push(commands);
}

bool HelperLink::sync(const std::string& commands, int timeoutMs) {
    uint64_t token, failed;
    {
        std::lock_guard<std::mutex> lk(p_->mu);
        token = ++p_->syncSent;
        failed = p_->failures;
    }
    if (!send(commands + "sync " + std::to_string(token) + "\n", false)) return false;
    std::unique_lock<std::mutex> lk(p_->mu);
    p_->doneCv.wait_for(lk, std::chrono::milliseconds(timeoutMs), [&] { return p_->syncSeen >= token || p_->failures != failed; });
    return p_->syncSeen >= token;
}

void HelperLink::take(std::vector<std::string>& lines) {
    std::lock_guard<std::mutex> lk(p_->mu);
    lines.assign(std::make_move_iterator(p_->inbox.begin()), std::make_move_iterator(p_->inbox.end()));
    p_->inbox.clear();
}

void HelperLink::clearQueue() {
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->q.clear();
    p_->qBytes = 0;
}

std::string HelperLink::problem() const {
    std::lock_guard<std::mutex> lk(p_->mu);
    return p_->problem;
}

void HelperLink::kill() {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (p_->running) p_->proc.kill();
}

} // namespace dect2::sensors
