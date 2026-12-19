// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <cstdint>
#include <string>
#include <vector>

namespace dect2::kcbs {
inline bool matches(const std::string& label, int stream, int bytes) {
    // The DRM receiver sees baseband IQ, including recordings without RF metadata.
    const std::string prefix = "조선중앙제", suffix = "라지오방송";
    if (stream != 0 || bytes != 728 || label.size() <= prefix.size() + suffix.size()
        || label.compare(0, prefix.size(), prefix) != 0
        || label.compare(label.size() - suffix.size(), suffix.size(), suffix) != 0) return false;
    const auto number = label.substr(prefix.size(), label.size() - prefix.size() - suffix.size());
    return (number.size() == 1 && number[0] >= '0' && number[0] <= '9')
        || (number.size() == 3 && number.compare(0, 2, "\xef\xbc") == 0
            && (unsigned char)number[2] >= 0x90 && (unsigned char)number[2] <= 0x99);
}
} // namespace dect2::kcbs

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include "dect2/net/netgate.h"
#include <windows.h>
#include <filesystem>
#include <fstream>
#include <array>

namespace dect2::kcbs {
// Private, bounded, fixed-length protocol. No station-controlled paths or command arguments.
class Bridge {
    HANDLE process = nullptr, input = nullptr, output = nullptr;
    unsigned outstanding = 0;
    bool failed = false;
    static void close(HANDLE& h) {
        if (h && h != INVALID_HANDLE_VALUE) CloseHandle(h);
        h = nullptr;
    }
    bool start(const std::filesystem::path& root) {
        if (!root.is_absolute() || !netgate::programAllowed()) return false;
        std::ifstream config(root / L"python.txt");
        std::string line;
        if (!std::getline(config, line)) return false;
        if (line.empty() || line.size() > 32767) return false;
        std::wstring wide(line.size(), 0);
        int n = MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, line.data(), (int)line.size(), wide.data(), (int)wide.size());
        if (!n || line.find('\0') != std::string::npos) return false;
        wide.resize(n);
        const std::filesystem::path python(wide);
        if (!python.is_absolute() || line.find('"') != std::string::npos) return false;
        auto cmd = L"\"" + python.wstring() + L"\" -I -B \"" + (root / L"worker.py").wstring() + L"\"";
        SECURITY_ATTRIBUTES sa{sizeof(sa), nullptr, TRUE};
        HANDLE rd = nullptr, wr = nullptr;
        HANDLE err = CreateFileW(L"NUL", GENERIC_WRITE, FILE_SHARE_WRITE | FILE_SHARE_READ, &sa,
                                 OPEN_EXISTING, 0, nullptr);
        STARTUPINFOEXW si{};
        si.StartupInfo.cb = sizeof(si);
        si.StartupInfo.dwFlags = STARTF_USESTDHANDLES;
        SIZE_T bytes = 0;
        InitializeProcThreadAttributeList(nullptr, 1, 0, &bytes);
        std::vector<unsigned char> mem(bytes);
        si.lpAttributeList = reinterpret_cast<LPPROC_THREAD_ATTRIBUTE_LIST>(mem.data());
        bool ok = false;
        if (err != INVALID_HANDLE_VALUE && CreatePipe(&rd, &input, &sa, 65536)
            && CreatePipe(&output, &wr, &sa, 131072)
            && SetHandleInformation(input, HANDLE_FLAG_INHERIT, 0)
            && SetHandleInformation(output, HANDLE_FLAG_INHERIT, 0)
            && InitializeProcThreadAttributeList(si.lpAttributeList, 1, 0, &bytes)) {
            HANDLE handles[] = {rd, wr, err};
            si.StartupInfo.hStdInput = rd;
            si.StartupInfo.hStdOutput = wr;
            si.StartupInfo.hStdError = err;
            PROCESS_INFORMATION pi{};
            if (UpdateProcThreadAttribute(si.lpAttributeList, 0, PROC_THREAD_ATTRIBUTE_HANDLE_LIST,
                    handles, sizeof(handles), nullptr, nullptr)
                && CreateProcessW(python.c_str(), cmd.data(), nullptr, nullptr, TRUE,
                    CREATE_NO_WINDOW | EXTENDED_STARTUPINFO_PRESENT, nullptr, root.c_str(), &si.StartupInfo, &pi)) {
                process = pi.hProcess;
                CloseHandle(pi.hThread);
                ok = true;
            }
            DeleteProcThreadAttributeList(si.lpAttributeList);
        }
        close(rd); close(wr); close(err);
        return ok;
    }
    void fail() { reset(); failed = true; }
public:
    Bridge() = default;
    Bridge(const Bridge&) = delete;
    Bridge& operator=(const Bridge&) = delete;
    ~Bridge() { reset(); }
    void reset() {
        close(input); close(output);
        // EOF shuts down the isolated helper. Never wait on the receiver thread.
        close(process);
        outstanding = 0;
        failed = false;
    }
    bool active() const { return process != nullptr; }
    bool error() const { return failed; }
    bool send(const std::filesystem::path& root, const uint8_t* data, int size) {
        if (failed || size != 728) return false;
        if ((!process && !start(root)) || outstanding >= 8) { fail(); return false; }
        DWORD sent = 0;
        if (!WriteFile(input, data, 728, &sent, nullptr) || sent != 728) { fail(); return false; }
        ++outstanding;
        return true;
    }
    // Return -1 when no complete group is available, otherwise the number of usable phases.
    int poll(std::array<int16_t, 19200>& pcm) {
        while (outstanding) {
            DWORD available = 0, got = 0;
            unsigned char tag = 0;
            if (!PeekNamedPipe(output, &tag, 1, &got, &available, nullptr)) { fail(); return -1; }
            if (!got || (tag != 255 && available < 1 + sizeof(pcm))) return -1;
            if (!ReadFile(output, &tag, 1, &got, nullptr) || got != 1) { fail(); return -1; }
            --outstanding;
            if (tag == 255) continue;
            if (tag > 3 || !ReadFile(output, pcm.data(), sizeof(pcm), &got, nullptr)
                || got != sizeof(pcm)) { fail(); return -1; }
            return tag;
        }
        return -1;
    }
};
} // namespace dect2::kcbs
#endif
