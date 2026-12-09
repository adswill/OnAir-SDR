// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/engine/debug_dump.h"
#include "dect2/common/incognito.h"

#if defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <dbghelp.h>
#include <thread>
#elif defined(__linux__) && defined(__x86_64__) && !defined(__ANDROID__)
#define DECT2_LINUX_DUMP 1
#include <atomic>
#include <cerrno>
#include <cpuid.h>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <elf.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <sys/uio.h>
#include <sys/utsname.h>
#include <ucontext.h>
#include <unistd.h>
#endif

namespace dect2::dump {

#if defined(_WIN32)

bool supported() { return true; }
void prepare() {}

bool write(const std::string& utf8Path, std::string& err) {
    err.clear();
    const int n = MultiByteToWideChar(CP_UTF8, 0, utf8Path.c_str(), -1, nullptr, 0);
    std::wstring path(n > 0 ? n : 1, L'\0');
    if (n > 0) MultiByteToWideChar(CP_UTF8, 0, utf8Path.c_str(), -1, &path[0], n);
    HANDLE file = CreateFileW(path.c_str(), GENERIC_WRITE, 0, nullptr, CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
    if (file == INVALID_HANDLE_VALUE) {
        err = "cannot create " + utf8Path;
        return false;
    }
    using WriteFn = BOOL(WINAPI*)(HANDLE, DWORD, HANDLE, MINIDUMP_TYPE, PMINIDUMP_EXCEPTION_INFORMATION,
                                  PMINIDUMP_USER_STREAM_INFORMATION, PMINIDUMP_CALLBACK_INFORMATION);
    HMODULE lib = LoadLibraryW(L"dbghelp.dll");
    WriteFn fn = lib ? reinterpret_cast<WriteFn>(reinterpret_cast<void*>(GetProcAddress(lib, "MiniDumpWriteDump")))
                     : nullptr;
    BOOL ok = FALSE;
    if (fn) {
        // From another thread, so that the caller's own stack is recorded properly.
        std::thread([&] {
            ok = fn(GetCurrentProcess(), GetCurrentProcessId(), file,
                    static_cast<MINIDUMP_TYPE>(MiniDumpNormal | MiniDumpWithThreadInfo), nullptr, nullptr, nullptr);
        }).join();
    }
    CloseHandle(file);
    if (lib) FreeLibrary(lib);
    if (!ok) {
        dect2::saveDeleteW(path.c_str());
        err = "MiniDumpWriteDump failed";
        return false;
    }
    return true;
}

#elif defined(DECT2_LINUX_DUMP)

// Everything from here down may run inside a crash handler: no heap, no locks, system calls only,
// and no large objects on the (possibly small, alternate) stack.
namespace {

constexpr int kMaxThreads = 512;
constexpr int kMaxModules = 1024;
constexpr int kMaxMaps = 16384;
constexpr size_t kMapsText = 4u << 20;
constexpr uint64_t kStackPerThread = 512u << 10;
constexpr uint64_t kStackTotal = 48u << 20;
constexpr size_t kContextSize = 1232;
constexpr uint64_t kPage = 4096;

struct Thread {
    std::atomic<int> answered;
    int tid;
    greg_t regs[NGREG];
    unsigned char fx[512];
    char name[24];
    uint64_t stackStart;
    uint32_t stackSize, stackRva, contextRva;
};
struct Map {
    uint64_t start, end, offset;
    bool readable;
    const char* path;
    uint32_t pathLen;
};
struct Module {
    uint64_t base, end;
    const char* path;
    uint32_t pathLen, nameRva, cvRva, cvSize;
};
struct Buffers {
    Thread threads[kMaxThreads];
    Map maps[kMaxMaps];
    Module modules[kMaxModules];
    char mapsText[kMapsText];
    char scratch[16384];
    unsigned char context[kContextSize];
};

Buffers* g = nullptr;
std::atomic<bool> g_busy{false};
std::atomic<int> g_threadCount{0};
std::atomic<unsigned> g_generation{0};   // odd while threads are being collected
int dumpSignal() { return SIGRTMAX - 3; }

void sleepMs(long ms) {
    timespec t{ms / 1000, (ms % 1000) * 1000000L};
    nanosleep(&t, nullptr);
}

void saveRegisters(Thread& t, const ucontext_t* uc) {
    memcpy(t.regs, uc->uc_mcontext.gregs, sizeof t.regs);
    if (uc->uc_mcontext.fpregs) memcpy(t.fx, uc->uc_mcontext.fpregs, sizeof t.fx);
    else memset(t.fx, 0, sizeof t.fx);
}

// Runs in each interrupted thread: hand over the registers, then hold still while the stack is copied.
void onDumpSignal(int, siginfo_t*, void* context) {
    const int savedErrno = errno;
    const unsigned generation = g_generation.load();
    if (g && (generation & 1u)) {
        const int tid = (int)syscall(SYS_gettid);
        for (int i = 0, n = g_threadCount.load(); i < n; ++i) {
            Thread& t = g->threads[i];
            if (t.tid != tid) continue;
            saveRegisters(t, static_cast<const ucontext_t*>(context));
            t.answered.store(1);
            for (int ms = 0; ms < 10000 && g_generation.load() == generation; ms += 2) sleepMs(2);
            break;
        }
    }
    errno = savedErrno;
}

// Small string building without the C library's formatting.
struct Text {
    char* p;
    size_t cap, len = 0;
    Text(char* buffer, size_t size) : p(buffer), cap(size) { p[0] = 0; }
    Text& add(const char* s, size_t n) {
        if (n > cap - 1 - len) n = cap - 1 - len;
        memcpy(p + len, s, n);
        len += n;
        p[len] = 0;
        return *this;
    }
    Text& add(const char* s) { return add(s, strlen(s)); }
    Text& num(uint64_t v) {
        char d[24];
        int n = sizeof d;
        do d[--n] = (char)('0' + v % 10); while ((v /= 10) != 0);
        return add(d + n, sizeof d - n);
    }
};

size_t readFile(const char* path, char* out, size_t cap) {
    const int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return 0;
    size_t len = 0;
    while (len < cap) {
        const ssize_t n = ::read(fd, out + len, cap - len);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) break;
        len += (size_t)n;
    }
    close(fd);
    return len;
}

struct Out {
    int fd;
    uint64_t off = 0;
    bool ok = true;
    // One write() call per try, so that unreadable memory shows up as a failure and not as a crash.
    bool tryPut(const void* p, size_t n) {
        const char* c = static_cast<const char*>(p);
        size_t done = 0;
        while (done < n) {
            const ssize_t w = ::write(fd, c + done, n - done);
            if (w < 0 && errno == EINTR) continue;
            if (w <= 0) break;
            done += (size_t)w;
        }
        if (done == n) {
            off += n;
            return true;
        }
        lseek(fd, (off_t)off, SEEK_SET);
        return false;
    }
    void put(const void* p, size_t n) {
        if (!tryPut(p, n)) ok = false;
    }
    void u16(uint16_t v) { put(&v, 2); }
    void u32(uint32_t v) { put(&v, 4); }
    void u64(uint64_t v) { put(&v, 8); }
    void loc(uint32_t size, uint32_t rva) { u32(size); u32(rva); }
    void zero(size_t n) {
        static const char z[64] = {};
        for (; n > sizeof z; n -= sizeof z) put(z, sizeof z);
        put(z, n);
    }
    uint32_t align() {
        if (off % 8) zero(8 - off % 8);
        return (uint32_t)off;
    }
    // MINIDUMP_STRING: byte length, UTF-16, terminator. Takes UTF-8.
    uint32_t string(const char* s, size_t n) {
        const uint32_t rva = align();
        uint16_t units[256];
        uint32_t total = 0;
        u32(0);
        size_t used = 0;
        for (size_t i = 0; i < n;) {
            uint32_t c = (unsigned char)s[i++];
            int more = c >= 0xF0 ? 3 : c >= 0xE0 ? 2 : c >= 0xC0 ? 1 : 0;
            if (more) c &= 0x3Fu >> more;
            for (; more && i < n; --more) c = (c << 6) | ((unsigned char)s[i++] & 0x3F);
            if (c >= 0x10000) {
                c -= 0x10000;
                units[used++] = (uint16_t)(0xD800 | (c >> 10));
                units[used++] = (uint16_t)(0xDC00 | (c & 0x3FF));
            } else {
                units[used++] = (uint16_t)c;
            }
            if (used >= 254 || i >= n) {
                put(units, used * 2);
                total += (uint32_t)used * 2;
                used = 0;
            }
        }
        u16(0);
        const uint64_t end = off;
        lseek(fd, rva, SEEK_SET);
        if (::write(fd, &total, 4) != 4) ok = false;
        lseek(fd, (off_t)end, SEEK_SET);
        return rva;
    }
};

struct Stream {
    uint32_t type, size, rva;
};

bool readMemory(uint64_t address, void* out, size_t n) {
    iovec local{out, n}, remote{reinterpret_cast<void*>(address), n};
    const long got = syscall(SYS_process_vm_readv, getpid(), &local, 1, &remote, 1, 0);
    if (got == (long)n) return true;
    if (got < 0 && (errno == EPERM || errno == ENOSYS)) {   // forbidden by a sandbox
        memcpy(out, reinterpret_cast<const void*>(address), n);
        return true;
    }
    return false;
}

uint64_t hexAt(const char*& p) {
    uint64_t v = 0;
    for (;; ++p) {
        const char c = *p;
        if (c >= '0' && c <= '9') v = v * 16 + (c - '0');
        else if (c >= 'a' && c <= 'f') v = v * 16 + (c - 'a' + 10);
        else return v;
    }
}

int parseMaps(size_t len) {
    int count = 0;
    const char* p = g->mapsText;
    const char* const end = p + len;
    while (p < end && count < kMaxMaps) {
        const char* eol = static_cast<const char*>(memchr(p, '\n', (size_t)(end - p)));
        if (!eol) break;
        Map& m = g->maps[count++];
        m.start = hexAt(p);
        ++p;   // '-'
        m.end = hexAt(p);
        ++p;
        m.readable = *p == 'r';
        p += 5;   // permissions and a space
        m.offset = hexAt(p);
        // Skip the device and the inode.
        for (int field = 0; field < 2; ++field) {
            while (p < eol && *p == ' ') ++p;
            while (p < eol && *p != ' ') ++p;
        }
        while (p < eol && *p == ' ') ++p;
        m.path = p;
        m.pathLen = (uint32_t)(eol - p);
        p = eol + 1;
    }
    return count;
}

uint32_t buildId(uint64_t base, unsigned char* id, uint32_t cap) {
    Elf64_Ehdr eh;
    if (!readMemory(base, &eh, sizeof eh) || memcmp(eh.e_ident, ELFMAG, SELFMAG) != 0) return 0;
    uint64_t firstLoad = ~0ull;
    Elf64_Phdr ph;
    for (int i = 0; i < eh.e_phnum; ++i) {
        if (!readMemory(base + eh.e_phoff + i * sizeof ph, &ph, sizeof ph)) return 0;
        if (ph.p_type == PT_LOAD && ph.p_vaddr < firstLoad) firstLoad = ph.p_vaddr & ~(kPage - 1);
    }
    if (firstLoad == ~0ull) return 0;
    for (int i = 0; i < eh.e_phnum; ++i) {
        if (!readMemory(base + eh.e_phoff + i * sizeof ph, &ph, sizeof ph)) return 0;
        if (ph.p_type != PT_NOTE) continue;
        uint64_t at = base + ph.p_vaddr - firstLoad;
        const uint64_t stop = at + ph.p_memsz;
        const uint64_t a = ph.p_align == 8 ? 8 : 4;
        while (at + sizeof(Elf64_Nhdr) <= stop) {
            Elf64_Nhdr nh;
            if (!readMemory(at, &nh, sizeof nh)) break;
            const uint64_t name = at + sizeof nh;
            const uint64_t desc = at + ((sizeof nh + nh.n_namesz + a - 1) & ~(a - 1));
            char owner[4] = {};
            if (nh.n_type == NT_GNU_BUILD_ID && nh.n_namesz == 4 && readMemory(name, owner, 4) &&
                memcmp(owner, "GNU", 4) == 0 && nh.n_descsz <= cap && readMemory(desc, id, nh.n_descsz))
                return nh.n_descsz;
            at = desc + ((nh.n_descsz + a - 1) & ~(a - 1));
        }
    }
    return 0;
}

bool startsWith(const char* s, uint32_t n, const char* prefix) {
    const size_t m = strlen(prefix);
    return n >= m && memcmp(s, prefix, m) == 0;
}

int findModules(int maps) {
    int count = 0;
    for (int i = 0; i < maps && count < kMaxModules; ++i) {
        const Map& m = g->maps[i];
        if (m.offset != 0 || !m.readable || m.pathLen == 0 || m.path[0] != '/') continue;
        if (startsWith(m.path, m.pathLen, "/dev/") || startsWith(m.path, m.pathLen, "/memfd:") ||
            startsWith(m.path, m.pathLen, "/SYSV"))
            continue;
        char magic[4];
        if (!readMemory(m.start, magic, 4) || memcmp(magic, ELFMAG, 4) != 0) continue;
        auto same = [&](const char* path, uint32_t n) { return n == m.pathLen && memcmp(path, m.path, n) == 0; };
        bool known = false;
        for (int k = 0; k < count; ++k) known = known || same(g->modules[k].path, g->modules[k].pathLen);
        if (known) continue;
        Module& mod = g->modules[count++];
        mod = Module{m.start, m.end, m.path, m.pathLen, 0, 0, 0};
        for (int k = i + 1; k < maps; ++k)
            if (same(g->maps[k].path, g->maps[k].pathLen)) mod.end = g->maps[k].end;
    }
    return count;
}

void readThreadName(Thread& t) {
    char path[64];
    Text(path, sizeof path).add("/proc/self/task/").num((uint64_t)t.tid).add("/comm");
    size_t n = readFile(path, t.name, sizeof t.name - 1);
    while (n && t.name[n - 1] == '\n') --n;
    t.name[n] = 0;
}

// Slot 0 is the calling thread, so that its stack is written first.
void listThreads(int self) {
    auto add = [](int& n, int tid) {
        Thread& t = g->threads[n++];
        t.tid = tid;
        t.answered.store(0);
        t.stackStart = 0;
        t.stackSize = t.stackRva = t.contextRva = 0;
        readThreadName(t);
    };
    int n = 0;
    add(n, self);
    const int dir = open("/proc/self/task", O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (dir >= 0) {
        struct Entry {
            uint64_t ino;
            int64_t off;
            unsigned short reclen;
            unsigned char type;
            char name[1];
        };
        long got;
        while ((got = syscall(SYS_getdents64, dir, g->scratch, sizeof g->scratch)) > 0) {
            for (long at = 0; at < got;) {
                const Entry* e = reinterpret_cast<const Entry*>(g->scratch + at);
                int tid = 0;
                for (const char* c = e->name; *c >= '0' && *c <= '9'; ++c) tid = tid * 10 + (*c - '0');
                if (tid > 0 && tid != self && n < kMaxThreads) add(n, tid);
                at += e->reclen;
            }
        }
        close(dir);
    }
    g_threadCount.store(n);
}

void writeStack(Out& out, Thread& t, int maps, uint64_t& budget) {
    const uint64_t sp = (uint64_t)t.regs[REG_RSP];
    uint64_t at = sp - 128;
    const Map* m = nullptr;
    for (int i = 0; i < maps && !m; ++i) {
        const Map& c = g->maps[i];
        if (c.readable && c.end > at && c.start <= sp + 65536) m = &c;
    }
    if (!m) return;
    if (at < m->start) at = m->start;
    const uint32_t rva = out.align();
    uint64_t left = kStackPerThread < budget ? kStackPerThread : budget;
    uint64_t start = 0, size = 0;
    while (at < m->end && left) {
        uint64_t n = kPage - (at % kPage);
        if (n > m->end - at) n = m->end - at;
        if (n > left) n = left;
        if (out.tryPut(reinterpret_cast<const void*>(at), n)) {
            if (!size) start = at;
            size += n;
            left -= n;
        } else if (size || at > sp + 65536) {
            break;   // unreadable: the end of the stack
        }            // else: the stack pointer is in a guard page, look just above it
        at += n;
    }
    budget -= size;
    t.stackStart = start;
    t.stackSize = (uint32_t)size;
    t.stackRva = rva;
}

uint32_t writeContext(Out& out, const Thread& t) {
    unsigned char* c = g->context;
    memset(c, 0, kContextSize);
    auto put = [c](size_t at, const void* v, size_t n) { memcpy(c + at, v, n); };
    const uint32_t flags = 0x10000F;   // AMD64: control, integer, segments, floating point
    put(48, &flags, 4);
    put(52, t.fx + 24, 4);   // MxCsr
    const uint64_t seg = (uint64_t)t.regs[REG_CSGSFS];
    const uint16_t cs = (uint16_t)seg, gs = (uint16_t)(seg >> 16), fs = (uint16_t)(seg >> 32);
    uint16_t ss = (uint16_t)(seg >> 48);
    if (!ss) ss = 0x2b;
    put(56, &cs, 2);
    put(62, &fs, 2);
    put(64, &gs, 2);
    put(66, &ss, 2);
    put(68, &t.regs[REG_EFL], 4);
    static const int order[] = {REG_RAX, REG_RCX, REG_RDX, REG_RBX, REG_RSP, REG_RBP, REG_RSI, REG_RDI,
                                REG_R8,  REG_R9,  REG_R10, REG_R11, REG_R12, REG_R13, REG_R14, REG_R15,
                                REG_RIP};
    for (size_t i = 0; i < sizeof order / sizeof order[0]; ++i) put(120 + i * 8, &t.regs[order[i]], 8);
    put(256, t.fx, sizeof t.fx);
    const uint32_t rva = out.align();
    out.put(c, kContextSize);
    return rva;
}

// Copies a /proc file into the dump.
void copyFile(Out& out, const char* path, uint32_t type, Stream* streams, int& n) {
    const uint32_t rva = out.align();
    const int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return;
    ssize_t got;
    while ((got = ::read(fd, g->scratch, sizeof g->scratch)) > 0) out.put(g->scratch, (size_t)got);
    close(fd);
    streams[n++] = {type, (uint32_t)(out.off - rva), rva};
}

bool dumpTo(int fd, int sig, const siginfo_t* info, const ucontext_t* caller) {
    const bool crash = sig != 0;
    const int self = (int)syscall(SYS_gettid);

    g_threadCount.store(0);
    listThreads(self);
    const int threads = g_threadCount.load();
    saveRegisters(g->threads[0], caller);
    g->threads[0].answered.store(1);

    g_generation.fetch_add(1);   // odd: handlers answer
    const int pid = getpid();
    int waiting = 0;
    for (int i = 1; i < threads; ++i)
        if (syscall(SYS_tgkill, pid, g->threads[i].tid, dumpSignal()) == 0) ++waiting;
    for (int ms = 0; ms < (crash ? 500 : 1000); ms += 2) {
        int answered = 0;
        for (int i = 1; i < threads; ++i) answered += g->threads[i].answered.load();
        if (answered >= waiting) break;
        sleepMs(2);
    }

    const size_t mapsLen = readFile("/proc/self/maps", g->mapsText, kMapsText);
    const int maps = parseMaps(mapsLen);

    Out out{fd};
    lseek(fd, 0, SEEK_SET);
    constexpr int kStreams = 16;
    Stream streams[kStreams];
    int n = 0;
    out.zero(32 + kStreams * 12);   // header and directory, filled in at the end

    bool present[kMaxThreads];
    uint64_t budget = kStackTotal;
    int listed = 0;
    for (int i = 0; i < threads; ++i) {
        present[i] = g->threads[i].answered.load() != 0;
        if (!present[i]) continue;
        writeStack(out, g->threads[i], maps, budget);
        ++listed;
    }
    g_generation.fetch_add(1);   // even: the other threads may go on
    for (int i = 0; i < threads; ++i)
        if (present[i]) g->threads[i].contextRva = writeContext(out, g->threads[i]);

    // Threads
    uint32_t rva = out.align();
    out.u32((uint32_t)listed);
    for (int i = 0; i < threads; ++i) {
        if (!present[i]) continue;
        const Thread& t = g->threads[i];
        out.u32((uint32_t)t.tid);
        out.zero(12);   // suspend count, priorities
        out.u64(0);     // TEB
        out.u64(t.stackStart);
        out.loc(t.stackSize, t.stackRva);
        out.loc(kContextSize, t.contextRva);
    }
    streams[n++] = {3, (uint32_t)(out.off - rva), rva};

    // Memory: the stacks
    uint32_t ranges = 0;
    for (int i = 0; i < threads; ++i) ranges += present[i] && g->threads[i].stackSize;
    rva = out.align();
    out.u32(ranges);
    for (int i = 0; i < threads; ++i) {
        const Thread& t = g->threads[i];
        if (!present[i] || !t.stackSize) continue;
        out.u64(t.stackStart);
        out.loc(t.stackSize, t.stackRva);
    }
    streams[n++] = {5, (uint32_t)(out.off - rva), rva};

    // Thread names
    uint32_t nameRva[kMaxThreads];
    for (int i = 0; i < threads; ++i)
        nameRva[i] = out.string(g->threads[i].name, strlen(g->threads[i].name));
    rva = out.align();
    out.u32((uint32_t)listed);
    for (int i = 0; i < threads; ++i) {
        if (!present[i]) continue;
        out.u32((uint32_t)g->threads[i].tid);
        out.u64(nameRva[i]);
    }
    streams[n++] = {24, (uint32_t)(out.off - rva), rva};

    // Modules
    const int modules = findModules(maps);
    for (int i = 0; i < modules; ++i) {
        Module& m = g->modules[i];
        m.nameRva = out.string(m.path, m.pathLen);
        unsigned char id[64];
        const uint32_t len = buildId(m.base, id, sizeof id);
        if (len) {
            m.cvRva = out.align();
            out.u32(0x4270454c);   // Breakpad's ELF build id record, 'BpEL'
            out.put(id, len);
            m.cvSize = 4 + len;
        }
    }
    rva = out.align();
    out.u32((uint32_t)modules);
    for (int i = 0; i < modules; ++i) {
        const Module& m = g->modules[i];
        out.u64(m.base);
        out.u32((uint32_t)(m.end - m.base));
        out.zero(8);   // checksum, time stamp
        out.u32(m.nameRva);
        out.zero(52);   // version information
        out.loc(m.cvSize, m.cvRva);
        out.zero(8 + 16);   // misc record, reserved
    }
    streams[n++] = {4, (uint32_t)(out.off - rva), rva};

    // System
    utsname un{};
    uname(&un);
    char line[420];
    Text os(line, sizeof line);
    os.add(un.sysname).add(" ").add(un.release).add(" ").add(un.version).add(" ").add(un.machine);
    const uint32_t osRva = out.string(line, os.len);
    uint32_t version[3] = {0, 0, 0};
    const char* v = un.release;
    for (int i = 0; i < 3; ++i) {
        while (*v >= '0' && *v <= '9') version[i] = version[i] * 10 + (*v++ - '0');
        if (*v != '.') break;
        ++v;
    }
    unsigned a = 0, b = 0, c = 0, d = 0, vendor[3] = {0, 0, 0}, signature = 0, features = 0, extended = 0;
    if (__get_cpuid(0, &a, &b, &c, &d)) { vendor[0] = b; vendor[1] = d; vendor[2] = c; }
    if (__get_cpuid(1, &a, &b, &c, &d)) { signature = a; features = d; }
    if (__get_cpuid(0x80000001u, &a, &b, &c, &d)) extended = d;
    unsigned family = (signature >> 8) & 0xF, model = (signature >> 4) & 0xF;
    if (family == 6 || family == 15) model |= ((signature >> 16) & 0xF) << 4;
    if (family == 15) family += (signature >> 20) & 0xFF;
    const long cpus = sysconf(_SC_NPROCESSORS_ONLN);   // a plain read on Linux
    rva = out.align();
    out.u16(9);   // AMD64
    out.u16((uint16_t)family);
    out.u16((uint16_t)((model << 8) | (signature & 0xF)));
    const unsigned char counts[2] = {(unsigned char)(cpus > 255 ? 255 : cpus < 0 ? 0 : cpus), 0};
    out.put(counts, 2);
    for (uint32_t part : version) out.u32(part);
    out.u32(0x8201);   // Linux, as Breakpad numbers it
    out.u32(osRva);
    out.u32(0);
    for (unsigned word : vendor) out.u32(word);
    out.u32(signature);
    out.u32(features);
    out.u32(extended);
    streams[n++] = {7, (uint32_t)(out.off - rva), rva};

    rva = out.align();
    out.u32(24);
    out.u32(1);   // the process id is valid
    out.u32((uint32_t)pid);
    out.zero(12);
    streams[n++] = {15, 24, rva};

    if (crash) {
        rva = out.align();
        out.u32((uint32_t)self);
        out.u32(0);
        out.u32((uint32_t)sig);
        out.u32(info ? (uint32_t)info->si_code : 0);
        out.u64(0);
        out.u64(info ? (uint64_t)info->si_addr : 0);
        out.zero(8 + 15 * 8);
        out.loc(kContextSize, g->threads[0].contextRva);
        streams[n++] = {6, (uint32_t)(out.off - rva), rva};
    }

    rva = out.align();
    out.put(g->mapsText, mapsLen);
    streams[n++] = {0x47670009, (uint32_t)mapsLen, rva};
    copyFile(out, "/proc/self/status", 0x47670004, streams, n);
    copyFile(out, "/proc/self/auxv", 0x47670008, streams, n);

    rva = out.align();
    for (int i = 0; i < threads; ++i) {
        if (present[i]) continue;
        Text t(line, sizeof line);
        t.add("no answer: thread ").num((uint64_t)g->threads[i].tid).add(" ").add(g->threads[i].name).add("\n");
        out.put(line, t.len);
    }
    streams[n++] = {0x4F4E0001, (uint32_t)(out.off - rva), rva};

    lseek(fd, 0, SEEK_SET);
    out.off = 0;
    out.u32(0x504D444D);   // "MDMP"
    out.u32(0xA793);
    out.u32((uint32_t)n);
    out.u32(32);   // directory
    out.u32(0);
    timespec now{};
    clock_gettime(CLOCK_REALTIME, &now);
    out.u32((uint32_t)now.tv_sec);
    out.u64(0);
    for (int i = 0; i < n; ++i) {
        out.u32(streams[i].type);
        out.loc(streams[i].size, streams[i].rva);
    }
    return out.ok;
}

}  // namespace

bool supported() { return true; }

void prepare() {
    static std::atomic<bool> done{false};
    if (done.exchange(true)) return;
    void* p = mmap(nullptr, sizeof(Buffers), PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    if (p == MAP_FAILED) return;
    g = static_cast<Buffers*>(p);   // zeroed pages
    struct sigaction sa {};
    sa.sa_sigaction = onDumpSignal;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = SA_SIGINFO | SA_RESTART;
    sigaction(dumpSignal(), &sa, nullptr);
}

bool write(const std::string& utf8Path, std::string& err) {
    err.clear();
    prepare();
    if (!g) {
        err = "no memory for the dump";
        return false;
    }
    if (g_busy.exchange(true)) {
        err = "a dump is already being written";
        return false;
    }
    bool ok = false;
    const int fd = open(utf8Path.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0600);
    if (fd < 0) {
        err = "cannot create " + utf8Path + ": " + std::strerror(errno);
    } else {
        fchmod(fd, 0600);   // an existing file keeps its old mode otherwise
        ucontext_t here;
        getcontext(&here);
        ok = dumpTo(fd, 0, nullptr, &here);
        ok = close(fd) == 0 && ok;
        if (!ok) {
            dect2::saveRemoveC(utf8Path.c_str());
            err = "writing the dump failed (disk full?)";
        }
    }
    g_busy.store(false);
    return ok;
}

bool writeFromSignal(int fd, int sig, const void* siginfo, const void* ucontext) {
    if (!g || !ucontext || fd < 0 || g_busy.exchange(true)) return false;
    const bool ok = dumpTo(fd, sig, static_cast<const siginfo_t*>(siginfo),
                           static_cast<const ucontext_t*>(ucontext));
    g_busy.store(false);
    return ok;
}

#else

static const char* const kUnsupported =
    "a stack dump is not available on this system yet (Linux x86-64 and Windows only)";

bool supported() { return false; }
void prepare() {}
bool write(const std::string&, std::string& err) {
    err = kUnsupported;
    return false;
}
#ifndef _WIN32
bool writeFromSignal(int, int, const void*, const void*) { return false; }
#endif

#endif

}  // namespace dect2::dump
