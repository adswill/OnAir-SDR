// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#pragma once
// x86 instruction set detection for the system information of a problem report.
// Decoding is a pure function of the register values so that it can be tested anywhere.
#include <cstdint>
#include <string>
#include <vector>

#if (defined(__x86_64__) || defined(__i386__)) && (defined(__GNUC__) || defined(__clang__))
#define DECT2_CPUID 1
#include <cpuid.h>
#endif

namespace dect2::cpu {

struct X86Regs {
    uint32_t maxLeaf = 0, maxExt = 0;
    uint32_t l1ecx = 0, l1edx = 0;                          // leaf 1
    uint32_t l7ebx = 0, l7ecx = 0, l7edx = 0, l71eax = 0;   // leaf 7, subleaves 0 and 1
    uint32_t e1ecx = 0, e1edx = 0;                          // leaf 0x80000001
    uint64_t xcr0 = 0;
    bool hypervisor() const { return (l1ecx >> 31) & 1u; }
};

struct Feature {
    const char* name;
    bool cpu;         // the processor has it
    bool os = true;   // the operating system saves the registers it needs
};

// Every known feature, present or not, in the order they are listed.
inline std::vector<Feature> decodeX86(const X86Regs& r) {
    const bool leaf7 = r.maxLeaf >= 7;
    const uint32_t b7 = leaf7 ? r.l7ebx : 0, c7 = leaf7 ? r.l7ecx : 0, d7 = leaf7 ? r.l7edx : 0;
    const uint32_t a71 = leaf7 ? r.l71eax : 0;
    const uint32_t ec = r.maxExt >= 0x80000001u ? r.e1ecx : 0;
    const uint32_t c1 = r.l1ecx, d1 = r.l1edx;

    const bool xsave = (c1 >> 27) & 1u;
    const bool avx = xsave && (r.xcr0 & 0x6) == 0x6;
    const bool avx512 = avx && (r.xcr0 & 0xE0) == 0xE0;
    const bool amx = xsave && (r.xcr0 & 0x60000) == 0x60000;

    auto has = [](uint32_t reg, int bit) { return ((reg >> bit) & 1u) != 0; };
    return {
        {"MMX", has(d1, 23)},
        {"SSE", has(d1, 25)},
        {"SSE2", has(d1, 26)},
        {"SSE3", has(c1, 0)},
        {"SSSE3", has(c1, 9)},
        {"SSE4.1", has(c1, 19)},
        {"SSE4.2", has(c1, 20)},
        {"SSE4a", has(ec, 6)},
        {"POPCNT", has(c1, 23)},
        {"LZCNT", has(ec, 5)},
        {"MOVBE", has(c1, 22)},
        {"PCLMULQDQ", has(c1, 1)},
        {"AES-NI", has(c1, 25)},
        {"SHA", has(b7, 29)},
        {"RDRAND", has(c1, 30)},
        {"RDSEED", has(b7, 18)},
        {"BMI1", has(b7, 3)},
        {"BMI2", has(b7, 8)},
        {"ADX", has(b7, 19)},
        {"GFNI", has(c7, 8)},
        {"AVX", has(c1, 28), avx},
        {"F16C", has(c1, 29), avx},
        {"FMA", has(c1, 12), avx},
        {"FMA4", has(ec, 16), avx},
        {"AVX2", has(b7, 5), avx},
        {"AVX-VNNI", has(a71, 4), avx},
        {"VAES", has(c7, 9), avx},
        {"VPCLMULQDQ", has(c7, 10), avx},
        {"AVX-512F", has(b7, 16), avx512},
        {"AVX-512CD", has(b7, 28), avx512},
        {"AVX-512BW", has(b7, 30), avx512},
        {"AVX-512DQ", has(b7, 17), avx512},
        {"AVX-512VL", has(b7, 31), avx512},
        {"AVX-512IFMA", has(b7, 21), avx512},
        {"AVX-512VBMI", has(c7, 1), avx512},
        {"AVX-512VBMI2", has(c7, 6), avx512},
        {"AVX-512VNNI", has(c7, 11), avx512},
        {"AVX-512BITALG", has(c7, 12), avx512},
        {"AVX-512VPOPCNTDQ", has(c7, 14), avx512},
        {"AVX-512BF16", has(a71, 5), avx512},
        {"AVX-512FP16", has(d7, 23), avx512},
        {"AMX-TILE", has(d7, 24), amx},
        {"AMX-INT8", has(d7, 25), amx},
        {"AMX-BF16", has(d7, 22), amx},
    };
}

inline std::string featureLine(const std::vector<Feature>& features) {
    std::string out;
    for (const Feature& f : features) {
        if (!f.cpu) continue;
        if (!out.empty()) out += ' ';
        out += f.name;
        if (!f.os) out += "(cpu only)";
    }
    return out.empty() ? "none" : out;
}

// All zero where CPUID cannot be read.
inline X86Regs readX86() {
    X86Regs r;
#ifdef DECT2_CPUID
    unsigned a = 0, b = 0, c = 0, d = 0;
    r.maxLeaf = __get_cpuid_max(0, nullptr);
    r.maxExt = __get_cpuid_max(0x80000000u, nullptr);
    if (r.maxLeaf >= 1) {
        __cpuid(1, a, b, c, d);
        r.l1ecx = c;
        r.l1edx = d;
    }
    if (r.maxLeaf >= 7) {
        __cpuid_count(7, 0, a, b, c, d);
        const unsigned maxSub = a;
        r.l7ebx = b;
        r.l7ecx = c;
        r.l7edx = d;
        if (maxSub >= 1) {
            __cpuid_count(7, 1, a, b, c, d);
            r.l71eax = a;
        }
    }
    if (r.maxExt >= 0x80000001u) {
        __cpuid(0x80000001u, a, b, c, d);
        r.e1ecx = c;
        r.e1edx = d;
    }
    if ((r.l1ecx >> 27) & 1u) {   // OSXSAVE: XGETBV is allowed
        uint32_t lo = 0, hi = 0;
        __asm__ volatile(".byte 0x0f, 0x01, 0xd0" : "=a"(lo), "=d"(hi) : "c"(0));
        r.xcr0 = ((uint64_t)hi << 32) | lo;
    }
#endif
    return r;
}

}  // namespace dect2::cpu
