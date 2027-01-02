// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// #1041: the column edges of every table with a header can be dragged, and the widths come back after a restart and a mode change
// (app/ui/table_widths.h). A table nobody dragged keeps the widths, spacing and flags plain ImGui gives it, and nothing is saved for it.
#include "../../app/ui/table_widths.h"
#include "imgui.h"
#include "imgui_internal.h"
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <sstream>

static int fails = 0;
static void check(bool ok, const char* what) { if (!ok) { printf("FAIL: %s\n", what); fails++; } }

struct Spec { bool tracked = true; bool header = true; int cols = 4; bool fixed = false; ImGuiTableFlags flags = 0; const char* text = "text"; };
struct Seen { float x[8] = {}, w[8] = {}; ImGuiTableFlags flags = 0; ImVec2 head; };   // x: the right edges, w: the widths

static Seen frame(const Spec& s) {
    ImGuiIO& io = ImGui::GetIO();
    io.DisplaySize = ImVec2(1000, 600);
    io.DeltaTime = 1.f / 60.f;
    Seen r;
    ImGui::NewFrame();
    ImGui::SetNextWindowPos(ImVec2(0, 0));
    ImGui::SetNextWindowSize(ImVec2(900, 500));
    ImGui::Begin("##root", nullptr, ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove);
    if (ImGui::BeginTable("##t", s.cols, s.flags)) {
        for (int i = 0; i < s.cols; i++) {
            const char* names[] = {"Time", "Name", "Level", "Text", "More", "Rest"};
            if (s.fixed && i != 1) ImGui::TableSetupColumn(names[i], ImGuiTableColumnFlags_WidthFixed, i == 0 ? 90.f : 0.f);
            else ImGui::TableSetupColumn(names[i], ImGuiTableColumnFlags_WidthStretch, i == 1 ? 2.f : 1.f);
        }
        if (s.header) { if (s.tracked) tablew::headersRow(); else ImGui::TableHeadersRow(); }
        ImGuiTable* t = ImGui::GetCurrentTable();
        for (int row = 0; row < 3; row++) {
            ImGui::TableNextRow();
            for (int i = 0; i < s.cols; i++) { ImGui::TableNextColumn(); ImGui::TextUnformatted(i == 2 ? s.text : "x"); }
        }
        r.flags = t->Flags;
        r.head = ImVec2(t->OuterRect.Min.x, t->OuterRect.Min.y + 6);
        for (int i = 0; i < s.cols; i++) { r.x[i] = t->Columns[i].MaxX; r.w[i] = t->Columns[i].WidthGiven; }
        ImGui::EndTable();
    }
    ImGui::End();
    ImGui::Render();
    return r;
}
static Seen frames(const Spec& s, int n = 5) { Seen r; while (n--) r = frame(s); return r; }

static void start() {   // the program starts: a new ImGui context
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr;
    unsigned char* px; int w, h;
    io.Fonts->GetTexDataAsRGBA32(&px, &w, &h);
    io.AddMousePosEvent(990, 590);
}
static void restart() {
    const std::string kept = tablew::save();
    ImGui::DestroyContext();
    tablew::reset();
    start();
    tablew::restore(kept);
    tablew::takeChanged();
}

static Seen drag(const Spec& s, int col, float by) {
    ImGuiIO& io = ImGui::GetIO();
    const Seen r = frames(s);
    io.AddMousePosEvent(r.x[col], r.head.y);
    frames(s, 12);
    io.AddMouseButtonEvent(0, true);
    frames(s, 2);
    for (int i = 1; i <= 4; i++) { io.AddMousePosEvent(r.x[col] + by * i / 4, r.head.y); frames(s, 1); }
    frames(s, 3);
    io.AddMouseButtonEvent(0, false);
    frames(s, 3);
    io.AddMousePosEvent(990, 590);
    return frames(s, 40);   // long enough that the next press is not a double click
}
static bool same(const Seen& a, const Seen& b, int n, float tol = 1.5f) {
    for (int i = 0; i < n; i++) if (std::fabs(a.w[i] - b.w[i]) > tol || std::fabs(a.x[i] - b.x[i]) > tol) return false;
    return true;
}

static void dragAndKeep(Spec s, const char* name) {
    printf("%s\n", name);
    tablew::reset(); tablew::takeChanged();
    tablew::setMode("5-dmr.ini");
    Spec plain = s; plain.tracked = false;
    const Seen before = frames(plain);
    const Seen un = frames(s);
    check(same(before, un, s.cols, 0.01f), "a table nobody dragged has the widths ImGui gives it");
    check(before.flags == un.flags, "a table nobody dragged has the flags it was made with");
    Spec longer = s; longer.text = "a much longer text than before";
    Spec longerPlain = longer; longerPlain.tracked = false;
    const Seen l1 = frames(longer), l2 = frames(longerPlain);
    check(same(l1, l2, s.cols, 0.01f), "its widths still follow the contents");
    frames(s);
    drag(s, 0, 0);
    check(tablew::save().empty() && !tablew::takeChanged(), "nothing is saved for a click on an edge");

    const Seen after = drag(s, 0, 60);
    check(std::fabs(after.w[0] - (before.w[0] + 60)) < 3, "dragging an edge makes the column wider");
    check(tablew::takeChanged() && !tablew::takeChanged(), "a drag is saved once");
    check(same(after, frames(s), s.cols), "the width stays after the button is let go");
    restart();
    check(same(after, frames(s), s.cols), "the width is there again after a restart");
    check(!tablew::takeChanged(), "loading saves nothing");

    tablew::setMode("7.ini");
    check(same(before, frames(s), s.cols), "another mode has its own widths");
    tablew::setMode("5-dmr.ini");
    check(same(after, frames(s), s.cols), "the first mode finds its widths again");

    Spec more = s; more.cols = 5;
    Spec morePlain = more; morePlain.tracked = false;
    const Seen m = frames(more);
    check(tablew::save().empty() && tablew::takeChanged(), "another number of columns forgets the widths");
    ImGui::DestroyContext(); start();
    check(same(m, frames(morePlain), 5), "and shows the automatic ones");
    drag(s, 0, 60);
    check(!tablew::save().empty(), "it can be dragged again");
    tablew::reset();
    check(same(before, frames(s), s.cols), "a reset gives the automatic widths back");
    check(tablew::save().empty(), "and forgets the kept ones");
}

static void noDirectCalls() {   // new tables get it too
    int calls = 0;
    for (const auto& e : std::filesystem::recursive_directory_iterator(DECT2_SOURCE_DIR "/app")) {
        const std::string ext = e.path().extension().string();
        if ((ext != ".cpp" && ext != ".h" && ext != ".mm") || e.path().filename().string().rfind("table_widths.", 0) == 0) continue;
        std::ifstream f(e.path(), std::ios::binary);
        std::stringstream ss; ss << f.rdbuf();
        if (ss.str().find("ImGui::TableHeadersRow(") != std::string::npos) { printf("  %s: use tablew::headersRow()\n", e.path().string().c_str()); calls++; }
    }
    check(calls == 0, "every table of the program draws its header with tablew::headersRow()");
}

// "Save this table...": the whole table, also what is scrolled out of view
static bool wideFrame(int rows, bool hover) {
    ImGuiIO& io = ImGui::GetIO();
    io.DisplaySize = ImVec2(1000, 600); io.DeltaTime = 1.f / 60.f;
    ImGui::NewFrame();
    tablew::setSaveLabel("Save this table...");
    ImGui::SetNextWindowPos(ImVec2(0, 0)); ImGui::SetNextWindowSize(ImVec2(300, 200));
    ImGui::Begin("##save", nullptr, ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove);
    ImGui::TextUnformatted("before");
    static ImVec2 head;
    if (ImGui::BeginTable("##w", 4, ImGuiTableFlags_ScrollY | ImGuiTableFlags_ScrollX)) {
        ImGui::TableSetupColumn("Time"); ImGui::TableSetupColumn("Name##x"); ImGui::TableSetupColumn(""); ImGui::TableSetupColumn("Text", ImGuiTableColumnFlags_WidthFixed, 900);
        tablew::headersRow();
        head = ImVec2(ImGui::GetCurrentTable()->OuterRect.Min.x + 8, ImGui::GetCurrentTable()->OuterRect.Min.y + 6);
        ImGuiListClipper clip; clip.Begin(rows);
        while (clip.Step()) for (int i = clip.DisplayStart; i < clip.DisplayEnd; i++) {
            ImGui::TableNextRow();
            ImGui::TableNextColumn(); ImGui::Text("%d", i);
            ImGui::TableNextColumn(); char id[32]; snprintf(id, sizeof id, "n|%d##r%d", i, i); ImGui::Selectable(id, false, ImGuiSelectableFlags_SpanAllColumns);
            ImGui::TableSetColumnIndex(3);   // the third column is left out
            ImGui::TextUnformatted("a \"b\","); ImGui::TextUnformatted("line 2");
            if (i == 1 && ImGui::BeginTable("##in", 2)) { ImGui::TableNextRow(); ImGui::TableNextColumn(); ImGui::TextUnformatted("in"); ImGui::TableNextColumn(); ImGui::TextUnformatted("side"); ImGui::EndTable(); }
            if (i == 0) ImGui::SetTooltip("not in the file");
        }
        ImGui::EndTable();
    }
    ImGui::TextUnformatted("after");
    const bool logging = ImGui::GetCurrentContext()->LogEnabled;
    ImGui::End();
    ImGui::Render();
    if (hover) io.AddMousePosEvent(head.x, head.y);
    return !logging;
}

static void saveTable() {
    ImGui::DestroyContext(); start(); tablew::reset(); tablew::setMode("save.ini");
    ImGuiIO& io = ImGui::GetIO();
    tablew::Read r;
    for (int i = 0; i < 6; i++) wideFrame(500, true);
    check(!tablew::takeRead(r), "nothing is read unasked");
    io.AddMouseButtonEvent(1, true); wideFrame(500, false); io.AddMouseButtonEvent(1, false);
    for (int i = 0; i < 4; i++) wideFrame(500, false);
    ImGuiWindow* menu = nullptr;
    for (ImGuiWindow* w : ImGui::GetCurrentContext()->Windows) if (w->Active && (w->Flags & ImGuiWindowFlags_Popup) && !(w->Flags & ImGuiWindowFlags_Tooltip)) menu = w;
    check(menu != nullptr, "a right click on a header opens the menu");
    if (!menu) return;
    io.AddMousePosEvent(menu->Pos.x + menu->Size.x / 2, menu->Pos.y + menu->Size.y - menu->WindowPadding.y - 4); wideFrame(500, false); wideFrame(500, false);
    io.AddMouseButtonEvent(0, true); wideFrame(500, false); io.AddMouseButtonEvent(0, false);
    bool got = false, off = true;
    for (int i = 0; i < 4 && !got; i++) { off &= wideFrame(500, false); got = tablew::takeRead(r); }
    check(got && off, "its entry reads the table, and the log is off after it");
    check(r.cols == std::vector<std::string>({"Time", "Name", "column 3", "Text"}), "the names of the columns");
    check(r.rows.size() == 500, "every row, also the ones out of view");
    bool ok = r.rows.size() == 500;
    for (size_t i = 0; ok && i < 500; i++)
        ok = r.rows[i] == std::vector<std::string>({std::to_string(i), "n|" + std::to_string(i), "", i == 1 ? "a \"b\", line 2 in side" : "a \"b\", line 2"});
    if (!ok && !r.rows.empty()) for (size_t i = 0; i < 3 && i < r.rows.size(); i++) { for (const auto& c : r.rows[i]) printf("  [%s]", c.c_str()); printf("\n"); }
    check(ok, "every cell in its column: a skipped one, one over two lines, a table in a cell, no tooltip");
    for (int i = 0; i < 4; i++) wideFrame(500, false);
    check(!tablew::takeRead(r), "once per click");
    tablew::setSaveLabel(nullptr);
}

int main() {
    start();
    Spec s;
    dragAndKeep(s, "stretched columns");
    s.fixed = true;
    dragAndKeep(s, "fixed columns");
    s.flags = ImGuiTableFlags_NoBordersInBody | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_RowBg;
    dragAndKeep(s, "lines in the header only");
    s.flags = ImGuiTableFlags_Resizable | ImGuiTableFlags_Borders;
    s.fixed = false;
    tablew::reset(); tablew::setMode("5-dmr.ini");
    const Seen r = drag(s, 0, 60);
    restart();
    check(same(r, frames(s), s.cols), "a table that was resizable before is remembered as well");

    Spec bare; bare.header = false;
    tablew::reset(); tablew::takeChanged();
    const Seen b0 = frames(bare), b1 = drag(bare, 0, 60);
    check(same(b0, b1, bare.cols, 0.01f) && !(b1.flags & ImGuiTableFlags_Resizable) && b0.flags == b1.flags, "a table without a header is left alone");
    check(tablew::save().empty(), "and saves nothing");
    tablew::restore("x;5.ini zz;5.ini 12 0 f1;5.ini 12 13 f-3 s1;;5.ini 0000000A 13.00 f20 s1.5;");
    check(tablew::save() == "5.ini 0000000A 13.00 f20 s1.5;", "damaged entries are dropped");
    noDirectCalls();
    saveTable();
    ImGui::DestroyContext();
    printf(fails ? "%d FAILED\n" : "ok\n", fails);
    return fails != 0;
}
