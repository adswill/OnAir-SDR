// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Parts of the problem report that need no window: CPU feature decoding, the log size limit and the
// removal of addresses and positions.
#include <cstdio>
#include <string>

#include "dect2/common/cpu_features.h"
#include "dect2/common/log_tail.h"
#include "dect2/common/report_redact.h"

static int failures = 0;
#define CHECK(x) \
    do { if (!(x)) { std::fprintf(stderr, "line %d: %s\n", __LINE__, #x); ++failures; } } while (0)

static bool usable(const std::vector<dect2::cpu::Feature>& f, const std::string& name) {
    for (const auto& x : f)
        if (name == x.name) return x.cpu && x.os;
    return false;
}

static void testCpu() {
    using namespace dect2::cpu;
    X86Regs r;
    r.maxLeaf = 7;
    r.l1ecx = (1u << 12) | (1u << 27) | (1u << 28);
    r.l1edx = 1u << 26;
    r.l7ebx = (1u << 5) | (1u << 16);
    r.xcr0 = 0xE7;
    auto f = decodeX86(r);
    CHECK(usable(f, "AVX2") && usable(f, "AVX-512F") && usable(f, "FMA"));
    CHECK(!usable(f, "AMX-TILE"));
    CHECK(featureLine(f).find("(cpu only)") == std::string::npos);

    r.xcr0 = 7;
    f = decodeX86(r);
    CHECK(usable(f, "AVX2"));
    CHECK(featureLine(f).find("AVX-512F(cpu only)") != std::string::npos);

    r.l1ecx &= ~(1u << 27);
    CHECK(!usable(decodeX86(r), "AVX"));

    r.maxLeaf = 6;
    CHECK(featureLine(decodeX86(r)).find("AVX2") == std::string::npos);
    CHECK(featureLine(decodeX86(X86Regs{})) == "none");
#if defined(DECT2_CPUID) && defined(__x86_64__)
    CHECK(usable(decodeX86(readX86()), "SSE2"));
#endif
}

static void testLogTail() {
    std::string log;
    for (int i = 0; log.size() < 3u * 1024 * 1024; ++i) log += "line " + std::to_string(i) + " of the log\n";
    log += "the newest line\n";
    const std::string t = dect2::logTail(log);
    CHECK(t.size() <= dect2::kReportLogBytes);
    CHECK(t.size() > dect2::kReportLogBytes - 200);
    CHECK(t[0] == '[');
    const size_t nl = t.find('\n');
    CHECK(t.substr(0, nl).find("earlier lines left out]") != std::string::npos);
    CHECK(t.compare(nl + 1, 5, "line ") == 0);
    CHECK(t.size() >= 16 && t.compare(t.size() - 16, 16, "the newest line\n") == 0);
    CHECK(dect2::logTail("short\nlog\n") == "short\nlog\n");
}

static void testRedact() {
    using dect2::redactAddresses;
    // Documentation addresses and made-up positions only.
    CHECK(redactAddresses("connect 192.0.2.17:1234 failed") == "connect <ip address>:1234 failed");
    CHECK(redactAddresses("host=198.51.100.4.") == "host=<ip address>.");
    CHECK(redactAddresses("peer [2001:db8::5]:80") == "peer [<ip address>]:80");
    CHECK(redactAddresses("2001:db8:0:0:0:0:0:1 up") == "<ip address> up");
    CHECK(redactAddresses("::ffff:203.0.113.9") == "<ip address>");
    CHECK(redactAddresses("listen 127.0.0.1:80 and [::1]") == "listen 127.0.0.1:80 and [::1]");
    CHECK(redactAddresses("12:34:56 dect2::cpu std::add v1.2.3.4 5.12.0") ==
          "12:34:56 dect2::cpu std::add v1.2.3.4 5.12.0");

    CHECK(redactAddresses("lat=12.5 lon=-45.25") == "lat=<position> lon=<position>");
    CHECK(redactAddresses("\"latitude\": 12, \"longitude\": 45") ==
          "\"latitude\": <position>, \"longitude\": <position>");
    CHECK(redactAddresses("stationLat 12.5") == "stationLat <position>");
    CHECK(redactAddresses("lat/lon: 12.5, 45.25") == "lat/lon: <position>, <position>");
    CHECK(redactAddresses("flat=3 plateau 4.5 lat=12ms long 5") == "flat=3 plateau 4.5 lat=12ms long 5");
}

int main() {
    testCpu();
    testLogTail();
    testRedact();
    if (!failures) std::puts("ok");
    return failures ? 1 : 0;
}
