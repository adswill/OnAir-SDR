// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Writes a dump of a program with a few named threads and reads it back.
// ONAIR_DUMP_TEST_KEEP=<path> keeps a copy of the dump.
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <string>
#include <thread>
#include <vector>

#include "dect2/engine/debug_dump.h"

#ifdef __linux__
#include <elf.h>
#include <pthread.h>
#endif

static int failures = 0;
#define CHECK(x) \
    do { if (!(x)) { std::fprintf(stderr, "line %d: %s\n", __LINE__, #x); ++failures; } } while (0)

static std::vector<unsigned char> slurp(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

struct Dump {
    std::vector<unsigned char> d;
    bool inside(uint64_t at, uint64_t n) const { return at <= d.size() && n <= d.size() - at; }
    template <class T> T at(uint64_t off) const {
        T v{};
        CHECK(inside(off, sizeof(T)));
        if (inside(off, sizeof(T))) std::memcpy(&v, d.data() + off, sizeof(T));
        return v;
    }
    uint32_t u32(uint64_t off) const { return at<uint32_t>(off); }
    uint64_t u64(uint64_t off) const { return at<uint64_t>(off); }
    uint32_t stream(uint32_t type) const {
        const uint32_t n = u32(8), dir = u32(12);
        for (uint32_t i = 0; i < n && i < 64; ++i)
            if (u32(dir + 12 * i) == type) return u32(dir + 12 * i + 8);
        return 0;
    }
    std::string str(uint32_t rva) const {   // enough for ASCII names
        std::string s;
        const uint32_t n = u32(rva);
        for (uint32_t i = 0; i < n / 2 && i < 4096; ++i) s += (char)at<uint16_t>(rva + 4 + 2 * i);
        return s;
    }
};

#if defined(__linux__) && defined(__x86_64__)
static std::string buildIdOnDisk() {
    const auto f = slurp("/proc/self/exe");
    Dump r{f};
    const auto eh = r.at<Elf64_Ehdr>(0);
    for (int i = 0; i < eh.e_phnum; ++i) {
        const auto ph = r.at<Elf64_Phdr>(eh.e_phoff + i * sizeof(Elf64_Phdr));
        if (ph.p_type != PT_NOTE) continue;
        const uint64_t a = ph.p_align == 8 ? 8 : 4;
        for (uint64_t at = ph.p_offset; at + sizeof(Elf64_Nhdr) <= ph.p_offset + ph.p_filesz;) {
            const auto nh = r.at<Elf64_Nhdr>(at);
            const uint64_t desc = at + ((sizeof nh + nh.n_namesz + a - 1) & ~(a - 1));
            if (nh.n_type == NT_GNU_BUILD_ID && r.inside(desc, nh.n_descsz))
                return std::string((const char*)f.data() + desc, nh.n_descsz);
            at = desc + ((nh.n_descsz + a - 1) & ~(a - 1));
        }
    }
    return {};
}
#endif

int main(int, char** argv) {
    std::atomic<bool> stop{false};
    std::atomic<int> up{0};
    const char* const names[3] = {"dumptest-one", "dumptest-two", "dumptest-three"};
    std::vector<std::thread> threads;
    for (const char* name : names)
        threads.emplace_back([&, name] {
#ifdef __linux__
            pthread_setname_np(pthread_self(), name);
#else
            (void)name;
#endif
            ++up;
            while (!stop) std::this_thread::sleep_for(std::chrono::milliseconds(5));
        });
    while (up < 3) std::this_thread::sleep_for(std::chrono::milliseconds(1));

    const std::string path = "test_debug_dump.dmp";
    std::string err;
    dect2::dump::prepare();
    const bool ok = dect2::dump::write(path, err);
    stop = true;
    for (auto& t : threads) t.join();

    if (!dect2::dump::supported()) {
        CHECK(!ok);
        CHECK(!err.empty());
        return failures ? 1 : 0;
    }
    CHECK(ok);
    if (!ok) {
        std::fprintf(stderr, "%s\n", err.c_str());
        return 1;
    }
    Dump d{slurp(path)};
    if (const char* keep = std::getenv("ONAIR_DUMP_TEST_KEEP"))
        std::ofstream(keep, std::ios::binary).write((const char*)d.d.data(), (std::streamsize)d.d.size());
    std::remove(path.c_str());

    CHECK(d.d.size() > 32 && std::memcmp(d.d.data(), "MDMP", 4) == 0);
    const uint32_t tl = d.stream(3), ml = d.stream(4), mem = d.stream(5);
    CHECK(tl && ml && mem);
    if (failures) return 1;

    const uint32_t count = d.u32(tl);
    CHECK(count >= 4);
    for (uint32_t i = 0; i < count && i < 4096; ++i) {
        const uint64_t e = tl + 4 + 48ull * i;
        const uint64_t start = d.u64(e + 24);
        const uint32_t size = d.u32(e + 32), rva = d.u32(e + 36);
        const uint32_t ctxSize = d.u32(e + 40), ctx = d.u32(e + 44);
        CHECK(size > 0 && d.inside(rva, size));
        CHECK(ctxSize > 0 && d.inside(ctx, ctxSize));
#if defined(__x86_64__) || defined(_M_X64)
        const uint64_t sp = d.u64(ctx + 152), ip = d.u64(ctx + 248);
        CHECK(sp >= start && sp < start + size);
        CHECK(ip != 0);
#else
        (void)start;
#endif
    }

#ifdef __linux__
    const uint32_t tn = d.stream(24);
    CHECK(tn != 0);
    for (const char* want : names) {
        bool found = false;
        for (uint32_t i = 0; tn && i < d.u32(tn) && i < 4096; ++i)
            found = found || d.str((uint32_t)d.u64(tn + 4 + 12ull * i + 4)) == std::string(want).substr(0, 15);
        CHECK(found);
    }
#endif

    std::string self = argv[0];
    const size_t slash = self.find_last_of("/\\");
    if (slash != std::string::npos) self.erase(0, slash + 1);
    const size_t dot = self.rfind(".exe");
    if (dot != std::string::npos) self.erase(dot);
    bool found = false;
    for (uint32_t i = 0; i < d.u32(ml) && i < 4096; ++i) {
        const uint64_t e = ml + 4 + 108ull * i;
        if (d.str(d.u32(e + 20)).find(self) == std::string::npos) continue;
        found = true;
#if defined(__linux__) && defined(__x86_64__)
        const std::string id = buildIdOnDisk();
        const uint32_t cvSize = d.u32(e + 76), cv = d.u32(e + 80);
        if (!id.empty()) {
            CHECK(cvSize == 4 + id.size() && d.inside(cv, cvSize));
            CHECK(d.u32(cv) == 0x4270454c);
            CHECK(d.inside(cv + 4, id.size()) && std::memcmp(d.d.data() + cv + 4, id.data(), id.size()) == 0);
        }
#endif
    }
    CHECK(found);
    if (!failures) std::puts("ok");
    return failures ? 1 : 0;
}
