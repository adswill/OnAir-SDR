// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// settings.conf text format: values with line breaks, Windows paths, checked writes, cut files (app/platform/prefs_text.h, #360).
#include "../../app/platform/prefs_text.h"
#include <cstdio>
#include <filesystem>
#include <string>

namespace {
int failures = 0;
void check(bool ok, const char* what) {
    if (!ok) { std::printf("FAIL: %s\n", what); failures++; }
}
std::string roundTrip(const std::string& v) { return prefstext::fromFile(prefstext::escape(v), 2); }
}

int main() {
    using namespace prefstext;
    // three mesh channel keys, one line each: they come back whole and the escaped form is a single line
    for (const char* v : {"proto\tname one\tsecret1\nproto\tname two\tsecret2\nproto\tname three\tsecret3",
                          "88.0|99.0|a\nb|c\n1|2|x"}) {
        check(roundTrip(v) == v, "multi-line value round trip");
        check(escape(v).find('\n') == std::string::npos, "escaped form has no line feed");
    }
    const std::string path = "C:\\Users\\me\\Recordings\\new\\rtl";
    check(roundTrip(path) == path, "windows path round trip");
    check(escape(path).find("\\\\n") != std::string::npos, "\\new is not a line break");
    for (const char* v : {"ends with \\", "\r\n\\\\", "", "plain text; a=b|c"})
        check(roundTrip(v) == v, "edge value round trip");
    check(escape("plain text; a=b|c") == "plain text; a=b|c", "plain text unchanged");
    check(fromFile(path, 0) == path, "old format keeps backslashes");
    check(fromFile("a\\nb", 0) == "a\\nb", "old format keeps \\n");
    check(unescape("tab\\there") == "tab\\there", "unknown escape kept");

    const auto dir = std::filesystem::temp_directory_path() / "onair_prefs_a1";
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
    check(writeChecked(dir / "ok.conf", "key=value\n"), "write into a temp folder");
    std::string back;
    check(readText(dir / "ok.conf", back) && back == "key=value\n", "read back");
    check(!writeChecked(dir, "x"), "writing to a folder fails");
    check(!readText(dir / "missing.conf", back), "missing file does not read");
    if (std::filesystem::exists("/dev/full"))
        check(!writeChecked("/dev/full", std::string(1 << 20, 'x')), "full disk is reported");
    std::filesystem::remove_all(dir, ec);

    const std::string whole = std::string(kFormatKey) + "=2\na=b\n" + kEndKey + "=1\n";
    check(complete(whole), "whole new file is complete");
    check(!complete(whole.substr(0, whole.size() - 3)), "cut file is incomplete");
    check(complete("a=b\nc=d\n"), "old file is complete");
    check(!complete(std::string(kFormatKey) + "=2\n" + std::string(1, '\0')), "NUL byte is incomplete");
    check(stripCR("key=val\r") == "key=val", "stripCR");

    if (failures) return 1;
    std::printf("prefs_text ok\n");
    return 0;
}
