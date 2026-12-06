// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Every row of the mode table (app/ui/mode_table.cpp) fills the columns the mode list reads: family, name, group,
// colour, blurb, tip, sub and accent. 5.1 shipped four rows with only five columns, so tip and sub were null and
// the new interface's mode list crashed on start on macOS and Linux (#827). Reads the source (DECT2_SOURCE_DIR).
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include "../common/test_util.h"

// the top-level comma-separated fields of "{a, "b, c", f(x, y), ...}" (strings and brackets kept whole)
static std::vector<std::string> fields(const std::string& row) {
    std::vector<std::string> out;
    std::string cur;
    int depth = 0;
    bool str = false, esc = false;
    const size_t a = row.find('{'), b = row.rfind('}');
    for (size_t i = a + 1; i < b; i++) {
        const char c = row[i];
        if (str) { cur += c; if (esc) esc = false; else if (c == '\\') esc = true; else if (c == '"') str = false; continue; }
        if (c == '"') { str = true; cur += c; continue; }
        if (c == '(' || c == '{') depth++;
        if (c == ')' || c == '}') depth--;
        if (c == ',' && depth == 0) { out.push_back(cur); cur.clear(); continue; }
        cur += c;
    }
    out.push_back(cur);
    for (auto& f : out) { const size_t s = f.find_first_not_of(" \t"), e = f.find_last_not_of(" \t"); f = s == std::string::npos ? "" : f.substr(s, e - s + 1); }
    return out;
}

static bool isText(const std::string& f) { return (f.size() >= 2 && f.front() == '"') || f.rfind("N_(\"", 0) == 0; }

int main() {
    std::ifstream in(std::string(DECT2_SOURCE_DIR) + "/app/ui/mode_table.cpp", std::ios::binary);
    CHECK(in.good(), "cannot read app/ui/mode_table.cpp");
    std::string line;
    int rows = 0, lineNo = 0;
    while (std::getline(in, line)) {
        lineNo++;
        if (line.rfind("    {", 0) != 0 || line.size() < 8 || line[5] < '0' || line[5] > '9') continue;   // a kBuiltinModes row: "    {<family>, "..."
        rows++;
        const auto f = fields(line);
        char what[160];
        snprintf(what, sizeof what, "mode_table.cpp:%d (%s) has %zu columns, needs at least 8 (family .. accent)", lineNo, f.size() > 1 ? f[1].c_str() : "?", f.size());
        CHECK(f.size() >= 8, what);
        if (f.size() < 8) continue;
        snprintf(what, sizeof what, "mode_table.cpp:%d %s: blurb, tip and sub must be text, not null", lineNo, f[1].c_str());
        CHECK(isText(f[4]) && isText(f[5]) && isText(f[6]), what);
        snprintf(what, sizeof what, "mode_table.cpp:%d %s: accent must be a colour, not null", lineNo, f[1].c_str());
        CHECK(!f[7].empty() && f[7] != "nullptr" && f[7] != "0", what);
    }
    CHECK(rows > 300, "found too few mode rows: the row pattern no longer matches the table");
    return testSummary("mode_table_rows");
}
