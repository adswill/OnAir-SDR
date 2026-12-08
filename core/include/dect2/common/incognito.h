// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Incognito: everything OnAir writes goes to a throwaway folder that is deleted when the program ends (at the next start after a crash).
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <cwchar>
#include <filesystem>
#include <fstream>
#include <string>
#include <system_error>

namespace dect2::incognito {

// Call first in main, before any thread or file. Makes the throwaway folder, copies the settings and saved lists into it and points the
// environment (HOME, TMPDIR, XDG_*, APPDATA, DECT2_DATA_DIR ...) there. False with a reason when it cannot: the caller must then stop,
// or the user's own files would be written.
bool begin(std::string& error);
namespace detail { inline std::string gRoot; }   // set once by begin(), before any thread; tests set it themselves
inline bool active() { return !detail::gRoot.empty(); }
inline std::string root() { return detail::gRoot; }   // UTF-8; empty when not active
void end();                      // deletes the folder (also runs by itself when the program exits)
void removeStale();              // deletes the folders left behind by incognito runs that crashed; those still running are kept

// Two rules, both pass everything when incognito is off.
// maySave: may something the user keeps (recording, picture, export, imported codec) be made at all? The recorders ask this.
inline bool maySave() { return !active(); }
inline constexpr const char* kNoSave = "Recording and saving are off in incognito.";

// mayWrite: may this path be opened for writing? Only inside the throwaway folder (and devices). Every file write asks this, through
// SaveStream, saveFopen or u8fopen below; tools/gate/incognito_write_check.py fails on a raw one.
inline bool mayWrite(const std::filesystem::path& p) {
    if (!active()) return true;
    const std::u8string u = p.generic_u8string();
    const std::string s(u.begin(), u.end());
    if (s.rfind("/dev/", 0) == 0 || s.rfind("/sys/", 0) == 0 || s.rfind("//./", 0) == 0 || s == "NUL") return true;
    std::error_code ec;
    const std::string& r = detail::gRoot;
    const auto base = std::filesystem::weakly_canonical(std::filesystem::path(std::u8string(r.begin(), r.end())), ec);
    const auto full = std::filesystem::weakly_canonical(std::filesystem::absolute(p, ec), ec);
    const auto rel = full.lexically_relative(base);
    return !ec && !rel.empty() && *rel.begin() != "..";
}
// SQLite writes by itself: a database outside the throwaway folder is kept in memory instead
inline std::string sqlitePath(const std::string& utf8) {
    return mayWrite(std::filesystem::path(std::u8string(utf8.begin(), utf8.end()))) ? utf8 : std::string(":memory:");
}
inline bool writeMode(const char* mode) { return std::strpbrk(mode, "wa+") != nullptr; }

}  // namespace dect2::incognito

namespace dect2 {

// std::ofstream that fails to open where incognito does not allow writing
class SaveStream : public std::ofstream {
public:
    SaveStream() = default;
    template <class P> explicit SaveStream(const P& p, std::ios::openmode m = std::ios::out) { open(p, m); }
    template <class P> void open(const P& p, std::ios::openmode m = std::ios::out) {
        if (incognito::mayWrite(p)) std::ofstream::open(p, m | std::ios::out);
        else setstate(std::ios::failbit);
    }
};
inline FILE* saveFopen(const char* path, const char* mode) {
    if (incognito::writeMode(mode) && !incognito::mayWrite(path)) return nullptr;
    return std::fopen(path, mode);
}
#ifdef _WIN32
inline FILE* saveWfopen(const wchar_t* path, const wchar_t* mode) {
    if (std::wcspbrk(mode, L"wa+") && !incognito::mayWrite(path)) return nullptr;
    return _wfopen(path, mode);
}
#endif

// Copies, links and moves under the same rule. A move needs both ends inside: moving the user's own file into the throwaway folder would
// delete it when the window closes.
namespace incognito::detail {
inline bool refuse(std::error_code& ec) { ec = std::make_error_code(std::errc::permission_denied); return false; }
}
inline bool saveCopyFile(const std::filesystem::path& from, const std::filesystem::path& to, std::error_code& ec) {
    return incognito::mayWrite(to) ? std::filesystem::copy_file(from, to, ec) : incognito::detail::refuse(ec);
}
inline bool saveCopyFile(const std::filesystem::path& from, const std::filesystem::path& to, std::filesystem::copy_options o, std::error_code& ec) {
    return incognito::mayWrite(to) ? std::filesystem::copy_file(from, to, o, ec) : incognito::detail::refuse(ec);
}
inline void saveCopy(const std::filesystem::path& from, const std::filesystem::path& to, std::filesystem::copy_options o, std::error_code& ec) {
    if (incognito::mayWrite(to)) std::filesystem::copy(from, to, o, ec); else incognito::detail::refuse(ec);
}
inline void saveHardLink(const std::filesystem::path& from, const std::filesystem::path& to, std::error_code& ec) {
    if (incognito::mayWrite(to)) std::filesystem::create_hard_link(from, to, ec); else incognito::detail::refuse(ec);
}
inline void saveRename(const std::filesystem::path& from, const std::filesystem::path& to, std::error_code& ec) {
    if (incognito::mayWrite(from) && incognito::mayWrite(to)) std::filesystem::rename(from, to, ec); else incognito::detail::refuse(ec);
}
inline void saveRename(const std::filesystem::path& from, const std::filesystem::path& to) {
    std::error_code ec;
    saveRename(from, to, ec);
    if (ec) throw std::filesystem::filesystem_error("rename", from, to, ec);
}
inline int saveRenameC(const char* from, const char* to) {   // std::rename
    return incognito::mayWrite(from) && incognito::mayWrite(to) ? std::rename(from, to) : -1;
}

// Deletes under the same rule: nothing of the user's goes in incognito (retention clean-up, "delete" buttons, old logs).
inline bool saveRemove(const std::filesystem::path& p, std::error_code& ec) {
    return incognito::mayWrite(p) ? std::filesystem::remove(p, ec) : incognito::detail::refuse(ec);
}
inline bool saveRemove(const std::filesystem::path& p) { return incognito::mayWrite(p) && std::filesystem::remove(p); }
inline std::uintmax_t saveRemoveAll(const std::filesystem::path& p, std::error_code& ec) {
    if (incognito::mayWrite(p)) return std::filesystem::remove_all(p, ec);
    incognito::detail::refuse(ec);
    return 0;
}
inline std::uintmax_t saveRemoveAll(const std::filesystem::path& p) { return incognito::mayWrite(p) ? std::filesystem::remove_all(p) : 0; }
inline int saveRemoveC(const char* path) { return incognito::mayWrite(path) ? std::remove(path) : -1; }   // std::remove, unlink
#ifdef _WIN32
inline int saveDeleteW(const wchar_t* path) { return incognito::mayWrite(path) ? (_wremove(path) == 0) : 0; }   // DeleteFileW
#endif

}  // namespace dect2
