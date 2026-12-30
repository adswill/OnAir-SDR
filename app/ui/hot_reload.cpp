// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "hot_reload.h"
#if defined(ONAIR_HOT_RELOAD) && defined(__APPLE__)
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dlfcn.h>
#include <filesystem>
#include <mach-o/dyld.h>
#include <mach-o/loader.h>
#include <mach-o/nlist.h>
#include <mach/mach.h>
#include <string>
#include <unordered_map>
#include <vector>

namespace hotreload {
namespace {

struct Sym { void* addr; bool code; };
using Table = std::unordered_map<std::string, Sym>;

struct Image {
    const mach_header_64* h = nullptr;
    intptr_t slide = 0;
    const char* link = nullptr;      // the __LINKEDIT data, so that file offsets can be added
    const symtab_command* st = nullptr;
    std::vector<const section_64*> sect;
};

bool openImage(uint32_t i, Image& m) {
    m.h = reinterpret_cast<const mach_header_64*>(_dyld_get_image_header(i));
    if (!m.h || m.h->magic != MH_MAGIC_64) return false;
    m.slide = _dyld_get_image_vmaddr_slide(i);
    const char* p = reinterpret_cast<const char*>(m.h + 1);
    for (uint32_t k = 0; k < m.h->ncmds; k++) {
        const auto* lc = reinterpret_cast<const load_command*>(p);
        if (lc->cmd == LC_SEGMENT_64) {
            const auto* seg = reinterpret_cast<const segment_command_64*>(lc);
            if (!std::strcmp(seg->segname, SEG_LINKEDIT)) m.link = reinterpret_cast<const char*>(seg->vmaddr + m.slide - seg->fileoff);
            const auto* s = reinterpret_cast<const section_64*>(seg + 1);
            for (uint32_t j = 0; j < seg->nsects; j++) m.sect.push_back(s + j);
        } else if (lc->cmd == LC_SYMTAB) m.st = reinterpret_cast<const symtab_command*>(lc);
        p += lc->cmdsize;
    }
    return m.link && m.st;
}

// the names an image defines for other files to use
Table defined(const Image& m) {
    Table t;
    const auto* n = reinterpret_cast<const nlist_64*>(m.link + m.st->symoff);
    const char* str = m.link + m.st->stroff;
    for (uint32_t i = 0; i < m.st->nsyms; i++) {
        if ((n[i].n_type & N_STAB) || (n[i].n_type & N_TYPE) != N_SECT || !(n[i].n_type & N_EXT)) continue;
        if (n[i].n_sect == 0 || n[i].n_sect > m.sect.size()) continue;
        const bool code = !std::strcmp(m.sect[n[i].n_sect - 1]->sectname, "__text");
        t[str + n[i].n_un.n_strx] = {reinterpret_cast<void*>(n[i].n_value + m.slide), code};
    }
    return t;
}

// every pointer in the data of an image that equals a key becomes the value: the linker's tables (-interposable keeps one for each name), and
// tables of functions in the program's own data
size_t repoint(const Image& m, const std::unordered_map<uintptr_t, uintptr_t>& to) {
    size_t n = 0;
    for (const section_64* s : m.sect) {
        if (std::strncmp(s->segname, "__DATA", 6) || (s->flags & SECTION_TYPE) == S_ZEROFILL || (s->flags & SECTION_TYPE) == S_THREAD_LOCAL_ZEROFILL) continue;
        auto* p = reinterpret_cast<uintptr_t*>(s->addr + m.slide);
        const size_t cnt = s->size / sizeof(uintptr_t);
        bool open = false;
        for (size_t i = 0; i < cnt; i++) {
            const auto it = to.find(p[i]);
            if (it == to.end()) continue;
            if (!open) { vm_protect(mach_task_self(), (vm_address_t)p, s->size, false, VM_PROT_READ | VM_PROT_WRITE | VM_PROT_COPY); open = true; }
            p[i] = it->second; n++;
        }
    }
    return n;
}

Table gNow;                     // name -> where it lives now
std::vector<uint32_t> gImages;  // the program (0) and the loaded patches

void load(const std::string& path) {
    const auto t0 = std::chrono::steady_clock::now();
    if (gImages.empty()) { Image m; if (!openImage(0, m)) return; gNow = defined(m); gImages.push_back(0); }
    void* lib = dlopen(path.c_str(), RTLD_NOW | RTLD_LOCAL);
    if (!lib) { std::fprintf(stderr, "hot reload: %s\n", dlerror()); return; }
    uint32_t at = 0;
    for (uint32_t i = _dyld_image_count(); i-- > 0;) if (const char* n = _dyld_get_image_name(i); n && std::filesystem::path(n).filename() == std::filesystem::path(path).filename()) { at = i; break; }
    Image fresh;
    if (!at || !openImage(at, fresh)) { std::fprintf(stderr, "hot reload: the new library was not found after loading\n"); return; }
    std::unordered_map<uintptr_t, uintptr_t> code, data;
    for (const auto& [name, s] : defined(fresh)) {
        const auto old = gNow.find(name);
        if (old == gNow.end()) { gNow[name] = s; continue; }
        if (s.code != old->second.code) continue;
        if (s.code) { code[(uintptr_t)old->second.addr] = (uintptr_t)s.addr; old->second = s; }
        else data[(uintptr_t)s.addr] = (uintptr_t)old->second.addr;   // the variable that already has a value
    }
    size_t n = repoint(fresh, data);
    gImages.push_back(at);
    for (uint32_t i : gImages) { Image m; if (openImage(i, m)) n += repoint(m, code); }
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    std::fprintf(stderr, "hot reload: %s, %zu functions, %zu places, %.0f ms\n", std::filesystem::path(path).filename().c_str(), code.size(), n, ms);
}

}  // namespace

void tick() {
    static const char* dir = std::getenv("ONAIR_HOT_DIR");
    if (!dir) return;
    static auto next = std::chrono::steady_clock::now();
    static std::string last;
    const auto now = std::chrono::steady_clock::now();
    if (now < next) return;
    next = now + std::chrono::milliseconds(100);
    std::error_code ec;
    std::vector<std::string> found;
    for (const auto& e : std::filesystem::directory_iterator(dir, ec)) if (e.path().extension() == ".dylib" && e.path().string() > last) found.push_back(e.path().string());
    std::sort(found.begin(), found.end());
    for (const std::string& f : found) { load(f); last = f; }
}
}  // namespace hotreload
#else
namespace hotreload { void tick() {} }
#endif
