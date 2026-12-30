// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/source/portapack.h"
#include "dect2/source/rig_setup.h"
#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <thread>
#include <vector>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#elif !defined(__EMSCRIPTEN__)
#include <cerrno>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>
#endif
#ifdef __APPLE__
#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOKitLib.h>
#include <IOKit/serial/IOSerialKeys.h>
#endif

namespace dect2 {
bool usbDevicePresent(uint16_t vid, uint16_t pid);   // hackrf_usb.cpp

namespace portapack {

namespace {
const char kCommand[] = "\r\nhackrf\r\n";   // the first line end clears whatever was typed before
constexpr size_t kCommandLen = sizeof kCommand - 1;
constexpr int kShellMs = 300;               // the firmware starts its shell when the port is opened
constexpr int kSendMs = 700;                // the port stays open while the command goes out

#ifdef __APPLE__
int usbNumber(io_service_t s, CFStringRef key) {
    int v = -1;
    CFTypeRef r = IORegistryEntrySearchCFProperty(s, kIOServicePlane, key, kCFAllocatorDefault, kIORegistryIterateRecursively | kIORegistryIterateParents);
    if (!r) return v;
    if (CFGetTypeID(r) == CFNumberGetTypeID()) CFNumberGetValue((CFNumberRef)r, kCFNumberIntType, &v);
    CFRelease(r);
    return v;
}
#endif
} // namespace

bool present() {
#ifdef __EMSCRIPTEN__
    return false;
#else
    return usbDevicePresent(kVid, kPid);
#endif
}

const char* hint() {
    return "A PortaPack is plugged in, running on its own screen. Switch it to HackRF mode and OnAir SDR can use it as a radio.";
}

std::string portUnder(const std::string& root) {
    namespace fs = std::filesystem;
    std::error_code ec;
    std::vector<std::string> found;
    for (const auto& e : fs::directory_iterator(fs::path(root + "/sys/class/tty"), ec)) {
        const std::string n = e.path().filename().string();
        if (n.compare(0, 6, "ttyACM") != 0) continue;
        std::error_code ec2;
        const fs::path iface = fs::canonical(e.path() / "device", ec2);   // the USB interface; the ids are in the device above it
        if (ec2) continue;
        auto id = [&](const char* name) {
            std::ifstream f(iface.parent_path() / name);
            std::string s;
            return (f >> s) ? (int)strtoul(s.c_str(), nullptr, 16) : -1;
        };
        if (id("idVendor") == kVid && id("idProduct") == kPid) found.push_back("/dev/" + n);
    }
    if (found.empty()) return {};
    return *std::min_element(found.begin(), found.end());
}

std::string port() {
#if defined(__EMSCRIPTEN__) || defined(__ANDROID__)
    return {};
#elif defined(_WIN32)
    // Enum\USB\VID_1D50&PID_6018[&MI_00]\<instance>\Device Parameters\PortName, kept after the device is gone: only a port that exists now counts
    const auto live = listSerialPorts();
    HKEY usb;
    if (RegOpenKeyExA(HKEY_LOCAL_MACHINE, "SYSTEM\\CurrentControlSet\\Enum\\USB", 0, KEY_READ, &usb) != ERROR_SUCCESS) return {};
    std::string out;
    for (DWORD i = 0; out.empty(); i++) {
        char dev[256]; DWORD dl = sizeof dev;
        if (RegEnumKeyExA(usb, i, dev, &dl, nullptr, nullptr, nullptr, nullptr) != ERROR_SUCCESS) break;
        if (_strnicmp(dev, "VID_1D50&PID_6018", 17) != 0) continue;
        HKEY dk;
        if (RegOpenKeyExA(usb, dev, 0, KEY_READ, &dk) != ERROR_SUCCESS) continue;
        for (DWORD j = 0; out.empty(); j++) {
            char inst[256]; DWORD il = sizeof inst;
            if (RegEnumKeyExA(dk, j, inst, &il, nullptr, nullptr, nullptr, nullptr) != ERROR_SUCCESS) break;
            char com[64] = {}; DWORD cl = sizeof com - 1;
            if (RegGetValueA(dk, (std::string(inst) + "\\Device Parameters").c_str(), "PortName", RRF_RT_REG_SZ, nullptr, com, &cl) != ERROR_SUCCESS) continue;
            for (const auto& p : live) if (p.path == com) out = com;
        }
        RegCloseKey(dk);
    }
    RegCloseKey(usb);
    return out;
#elif defined(__APPLE__)
    std::string out;
    io_iterator_t it = 0;
    if (IOServiceGetMatchingServices(0, IOServiceMatching(kIOSerialBSDServiceValue), &it) != KERN_SUCCESS) return out;   // 0: the default main port
    for (io_service_t s; (s = IOIteratorNext(it)) != 0; IOObjectRelease(s)) {
        if (!out.empty() || usbNumber(s, CFSTR("idVendor")) != kVid || usbNumber(s, CFSTR("idProduct")) != kPid) continue;
        CFTypeRef r = IORegistryEntryCreateCFProperty(s, CFSTR(kIOCalloutDeviceKey), kCFAllocatorDefault, 0);
        char b[512];
        if (r && CFGetTypeID(r) == CFStringGetTypeID() && CFStringGetCString((CFStringRef)r, b, sizeof b, kCFStringEncodingUTF8)) out = b;
        if (r) CFRelease(r);
    }
    IOObjectRelease(it);
    return out;
#else
    return portUnder("");
#endif
}

bool sendSwitch(const std::string& path, std::string& err) {
#ifdef __EMSCRIPTEN__
    (void)path;
    err = "no serial ports in the browser";
    return false;
#elif defined(_WIN32)
    const HANDLE h = CreateFileA(("\\\\.\\" + path).c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, 0, nullptr);
    if (h == INVALID_HANDLE_VALUE) { err = "cannot open " + path + " (error " + std::to_string(GetLastError()) + ")"; return false; }
    DCB d{};
    d.DCBlength = sizeof d;
    if (GetCommState(h, &d)) {
        d.BaudRate = 115200; d.ByteSize = 8; d.Parity = NOPARITY; d.StopBits = ONESTOPBIT;
        d.fBinary = TRUE; d.fDtrControl = DTR_CONTROL_ENABLE; d.fRtsControl = RTS_CONTROL_ENABLE; d.fOutxCtsFlow = d.fOutxDsrFlow = FALSE;
        SetCommState(h, &d);
    }
    EscapeCommFunction(h, SETDTR);
    COMMTIMEOUTS t{};
    t.ReadIntervalTimeout = MAXDWORD;   // reads return at once
    t.WriteTotalTimeoutConstant = 2000;
    SetCommTimeouts(h, &t);
    Sleep(kShellMs);
    DWORD n = 0;
    const bool ok = WriteFile(h, kCommand, (DWORD)kCommandLen, &n, nullptr) && n == kCommandLen;
    if (!ok) err = "cannot write to " + path + " (error " + std::to_string(GetLastError()) + ")";
    else Sleep(kSendMs);
    CloseHandle(h);
    return ok;
#else
    const int fd = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);   // opening it raises DTR, which the firmware waits for
    if (fd < 0) { err = "cannot open " + path + ": " + std::strerror(errno); return false; }
    termios t;
    if (tcgetattr(fd, &t) == 0) {
        cfmakeraw(&t);
        cfsetspeed(&t, B115200);
        t.c_cflag |= CLOCAL | CREAD;
        tcsetattr(fd, TCSANOW, &t);
    }
    using Clock = std::chrono::steady_clock;
    auto readFor = [fd](int ms) {   // what the shell says is not needed, but a full buffer would hold it up
        const auto end = Clock::now() + std::chrono::milliseconds(ms);
        for (;;) {
            const int left = (int)std::chrono::duration_cast<std::chrono::milliseconds>(end - Clock::now()).count();
            pollfd p{fd, POLLIN, 0};
            if (left <= 0 || ::poll(&p, 1, left) < 0 || (p.revents & (POLLERR | POLLHUP | POLLNVAL))) return;
            char b[256];
            if ((p.revents & POLLIN) && ::read(fd, b, sizeof b) == 0) return;
        }
    };
    readFor(kShellMs);
    size_t done = 0;
    const auto end = Clock::now() + std::chrono::seconds(2);
    while (done < kCommandLen && Clock::now() < end) {
        const ssize_t w = ::write(fd, kCommand + done, kCommandLen - done);
        if (w > 0) { done += (size_t)w; continue; }
        if (w < 0 && errno != EAGAIN && errno != EINTR) break;
        pollfd p{fd, POLLOUT, 0};
        ::poll(&p, 1, 100);
    }
    const bool ok = done == kCommandLen;
    if (!ok) err = "cannot write to " + path + ": " + std::strerror(errno);
    else readFor(kSendMs);
    ::close(fd);
    return ok;
#endif
}

Result toHackrf(std::string& err) {
    const std::string p = port();
    if (p.empty()) return Result::NoPort;
    if (!sendSwitch(p, err)) return Result::NoAccess;
    for (int i = 0; i < 40; i++) {
        std::this_thread::sleep_for(std::chrono::milliseconds(250));
        if (!usbDevicePresent(kVid, kPid) && usbDevicePresent(kVid, kHackrfPid)) return Result::Ok;
    }
    return Result::NotBack;
}

} // namespace portapack
} // namespace dect2
