// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A PortaPack in its normal mode: its serial port is found by the USB id only, and the switch command goes out exactly as its shell reads it.
#include "dect2/source/portapack.h"
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <thread>
#ifndef _WIN32
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>
#endif
#include "../common/test_util.h"

using namespace dect2;

#ifndef _WIN32
namespace fs = std::filesystem;

static void tty(const fs::path& root, const std::string& name, const std::string& dev, const char* vid, const char* pid) {
    const fs::path d = root / "sys/devices" / dev;
    fs::create_directories(d / (dev + ":1.0"));
    std::ofstream(d / "idVendor") << vid << "\n";
    std::ofstream(d / "idProduct") << pid << "\n";
    fs::create_directories(root / "sys/class/tty" / name);
    fs::create_directory_symlink(d / (dev + ":1.0"), root / "sys/class/tty" / name / "device");
}

static void testPort() {
    const fs::path root = fs::temp_directory_path() / ("onair_portapack_" + std::to_string(getpid()));
    CHECK(portapack::portUnder(root.string()).empty(), "no such folder: no port");
    tty(root, "ttyACM0", "1-1", "2341", "0043");   // an Arduino: never written to
    tty(root, "ttyACM1", "1-2", "1d50", "6089");   // the same maker, another device
    CHECK(portapack::portUnder(root.string()).empty(), "another serial device was taken for a PortaPack");
    tty(root, "ttyACM2", "1-3", "1d50", "6018");
    CHECK(portapack::portUnder(root.string()) == "/dev/ttyACM2", "port %s", portapack::portUnder(root.string()).c_str());
    std::error_code ec;
    fs::remove_all(root, ec);
}

static void testCommand() {
    const int m = posix_openpt(O_RDWR | O_NOCTTY);
    CHECK(m >= 0 && grantpt(m) == 0 && unlockpt(m) == 0, "no pseudo terminal");
    if (m < 0) return;
    const std::string name = ptsname(m);
    const int hold = ::open(name.c_str(), O_RDWR | O_NOCTTY);   // keeps the terminal, and what was sent, when the port is closed
    termios t;
    if (tcgetattr(hold, &t) == 0) { cfmakeraw(&t); tcsetattr(hold, TCSANOW, &t); }
    std::string err;
    CHECK(portapack::sendSwitch(name, err), "send: %s", err.c_str());
    std::string got;
    for (pollfd p{m, POLLIN, 0}; ::poll(&p, 1, 500) > 0 && (p.revents & POLLIN);) {
        char b[64];
        const ssize_t n = ::read(m, b, sizeof b);
        if (n <= 0) break;
        got.append(b, (size_t)n);
    }
    CHECK(got == "\r\nhackrf\r\n", "sent %zu bytes", got.size());
    ::close(hold);
    ::close(m);
}
#endif

int main() {
#ifndef _WIN32
    testPort();
    testCommand();
#endif
    std::string err;
    CHECK(!portapack::sendSwitch("onair-no-such-port", err) && !err.empty(), "a missing port says why");
    CHECK(portapack::hint()[0] != 0, "hint");
    return testSummary("portapack");
}
