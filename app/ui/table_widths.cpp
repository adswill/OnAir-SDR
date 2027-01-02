// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Draggable, remembered column widths. See table_widths.h.
#include "table_widths.h"
#include "imgui.h"
#include "imgui_internal.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <list>
#include <sstream>
#include <unordered_map>
#include <vector>

// third_party/imgui: the hooks of "Save this table..."
extern void (*gOnAirTableMenu)(ImGuiTable* table, bool separator);
extern void (*gOnAirTableCell)(ImGuiTable* table, int column_n);
extern ImGuiWindow* gOnAirLogRoot;

namespace {
constexpr size_t kMaxKept = 400;   // some tables have one id per item (a call, a satellite): the ones dragged longest ago are dropped

struct Col { bool stretch = false; float v = 0; };                              // a width in pixels, or a stretch weight
struct Kept { std::string mode; ImGuiID id = 0; float font = 0; std::vector<Col> cols; };   // font: the text size the pixels belong to
struct Live { int epoch = -1; bool custom = false; };                           // custom: the user's widths are in use

std::list<Kept> gKept;   // the oldest first
std::unordered_map<ImGuiID, Live> gLive;
std::string gMode = "-";
int gEpoch = 0;          // counts the mode changes and resets: a table looks its widths up again when it moved on
bool gChanged = false;

std::list<Kept>::iterator findKept(ImGuiID id) {
    auto it = gKept.begin();
    while (it != gKept.end() && !(it->id == id && it->mode == gMode)) ++it;
    return it;
}

void forget(ImGuiID id) {
    auto it = findKept(id);
    if (it != gKept.end()) { gKept.erase(it); gChanged = true; }
}

bool isStretch(const ImGuiTableColumn& c) { return (c.Flags & ImGuiTableColumnFlags_WidthStretch) != 0; }

bool fits(const ImGuiTable* t, const Kept& k) {   // the same columns as when the widths were kept
    if ((int)k.cols.size() != t->ColumnsCount) return false;
    for (int i = 0; i < t->ColumnsCount; i++) if (k.cols[i].stretch != isStretch(t->Columns[i])) return false;
    return true;
}

void apply(ImGuiTable* t, const Kept& k) {
    const float scale = ImGui::GetFontSize() / k.font;
    for (int i = 0; i < t->ColumnsCount; i++) {
        ImGuiTableColumn& c = t->Columns[i];
        if (k.cols[i].stretch) c.StretchWeight = k.cols[i].v; else c.WidthRequest = k.cols[i].v * scale;
        c.AutoFitQueue = 0;
    }
}

void applyDefaults(ImGuiTable* t) {   // what ImGui gives the columns of a new table
    for (int i = 0; i < t->ColumnsCount; i++) {
        ImGuiTableColumn& c = t->Columns[i];
        const float init = c.InitStretchWeightOrWidth;
        c.WidthRequest = !isStretch(c) && init > 0 ? init : -1.0f;
        c.StretchWeight = isStretch(c) && init > 0 ? init : -1.0f;
        c.AutoFitQueue = init > 0 ? 0 : 3;
    }
}

void keep(ImGuiTable* t) {   // the widths as they are now, when they differ from the kept ones
    Kept k{gMode, t->ID, ImGui::GetFontSize(), {}};
    for (int i = 0; i < t->ColumnsCount; i++) {
        const ImGuiTableColumn& c = t->Columns[i];
        k.cols.push_back({isStretch(c), isStretch(c) ? c.StretchWeight : c.WidthRequest});
        if (!(k.cols.back().v > 0)) return;   // a hidden column that never had a width
    }
    auto it = findKept(t->ID);
    if (it != gKept.end()) {
        bool same = fits(t, *it);
        const float scale = k.font / it->font;
        for (size_t i = 0; same && i < k.cols.size(); i++) {
            const float was = it->cols[i].v * (k.cols[i].stretch ? 1.0f : scale);
            same = std::fabs(k.cols[i].v - was) < (k.cols[i].stretch ? 0.002f : 1.0f);
        }
        if (same) return;
        gKept.erase(it);
    }
    gKept.push_back(std::move(k));
    if (gKept.size() > kMaxKept) gKept.pop_front();
    gChanged = true;
}

void allowResize(ImGuiTable* t, bool on) {
    if (on) t->Flags |= ImGuiTableFlags_Resizable; else t->Flags &= ~ImGuiTableFlags_Resizable;
    for (int i = 0; i < t->ColumnsCount; i++) {
        ImGuiTableColumnFlags& f = t->Columns[i].Flags;
        if (on) f &= ~ImGuiTableColumnFlags_NoResize; else f |= ImGuiTableColumnFlags_NoResize;
    }
}

bool resetFromMenu(const ImGuiTable* t) {   // "Size all columns" in ImGui's own right-click menu was chosen in this frame
    for (int i = 0; i < t->ColumnsCount; i++) if (t->Columns[i].IsEnabled && t->Columns[i].AutoFitQueue != 2) return false;
    return true;
}

// Saving: the menu names a table, its next headersRow() starts ImGui's text log, and the hooks sort what it writes into cells.
const char* gSaveLabel = nullptr;
ImGuiID gWanted = 0;             // the table the menu was opened on
int gWantedAge = 0;              // frames it has been waited for: a table that is gone is not read when it comes back later
ImGuiTable* gReading = nullptr;
int gCol = -1, gFrom = 0, gLastRow = -1;   // the cell being written, and where its text begins in the log
tablew::Read gRead;
bool gReady = false;

std::string plain(const char* b, const char* e) {   // one line, without icons and double spaces
    std::string out;
    for (const char* p = b; p < e; ) {
        unsigned c = 0;
        const int n = ImTextCharFromUtf8(&c, p, e);
        if (c <= ' ') { if (!out.empty() && out.back() != ' ') out += ' '; }
        else if (c < 0xE000 || c > 0xF8FF) out.append(p, (size_t)n);
        p += n > 0 ? n : 1;
    }
    while (!out.empty() && out.back() == ' ') out.pop_back();
    return out;
}

void endCell() {
    ImGuiTextBuffer& log = ImGui::GetCurrentContext()->LogBuffer;
    if (gCol >= 0 && log.size() > gFrom) {
        std::string& cell = gRead.rows.back()[(size_t)gCol];
        const std::string more = plain(log.begin() + gFrom, log.end());
        if (!cell.empty() && !more.empty()) cell += ' ';
        cell += more;
    }
    gFrom = log.size();
}

void onCell(ImGuiTable* t, int col) {
    if (!gReading) return;
    if (t != gReading) return;   // a table inside a cell: its text belongs to that cell
    endCell();
    gCol = col;
    if (col < 0) {   // the end of the table
        ImGui::LogFinish();
        gOnAirTableCell = nullptr; gOnAirLogRoot = nullptr; gReading = nullptr;
        std::vector<std::vector<std::string>> rows;
        for (auto& r : gRead.rows) { bool any = false; for (const auto& c : r) any |= !c.empty(); if (any) rows.push_back(std::move(r)); }
        gRead.rows = std::move(rows);
        gReady = true;
        return;
    }
    if (t->CurrentRow != gLastRow) { gLastRow = t->CurrentRow; gRead.rows.emplace_back((size_t)t->ColumnsCount); }
}

void startReading(ImGuiTable* t) {
    gWanted = 0;
    if (ImGui::GetCurrentContext()->LogEnabled) return;
    gRead = {};
    for (int i = 0; i < t->ColumnsCount; i++) {
        const char* n = ImGui::TableGetColumnName(t, i);
        std::string name = n ? plain(n, ImGui::FindRenderedTextEnd(n)) : std::string();
        gRead.cols.push_back(name.empty() ? "column " + std::to_string(i + 1) : name);
    }
    ImGui::LogToBuffer();
    gReading = t; gCol = -1; gFrom = 0; gLastRow = -1;
    gOnAirTableCell = onCell;
    gOnAirLogRoot = ImGui::GetCurrentWindow()->RootWindow;
}

void saveMenu(ImGuiTable* t, bool separator) {
    if (!gSaveLabel) return;
    if (separator) ImGui::Separator();
    if (ImGui::MenuItem(gSaveLabel)) { gWanted = t->ID; gWantedAge = 0; }
}
}  // namespace

namespace tablew {

void setSaveLabel(const char* label) {
    gSaveLabel = label;
    gOnAirTableMenu = label ? saveMenu : nullptr;
    if (gWanted && ++gWantedAge > 3) gWanted = 0;
}

bool takeRead(Read& out) {
    if (!gReady) return false;
    gReady = false;
    out = std::move(gRead);
    gRead = {};
    return true;
}

void headersRow() {
    ImGuiTable* t = ImGui::GetCurrentTable();
    if (!t || t->IsLayoutLocked) { ImGui::TableHeadersRow(); return; }   // a row above the header: the widths are settled already
    const bool first = t->InstanceCurrent == 0;
    const bool appResizable = (t->Flags & ImGuiTableFlags_Resizable) != 0;
    Live& s = gLive[t->ID];

    if (first && (t->IsInitializing || s.epoch != gEpoch)) {   // a new table, other columns, another mode or a reset
        const bool was = s.custom;
        s.epoch = gEpoch;
        auto it = findKept(t->ID);
        s.custom = it != gKept.end() && fits(t, *it);
        if (s.custom) apply(t, *it);
        else {
            if (it != gKept.end()) forget(t->ID);
            if (was) applyDefaults(t);
        }
    } else if (first && !s.custom && t->LastResizedColumn != -1) {   // BeginTable() has just moved the edge that is held
        const ImGuiTableColumn& c = t->Columns[t->LastResizedColumn];
        s.custom = std::fabs(c.WidthRequest - c.WidthGiven) >= 1.0f;
    }

    if (s.custom && !appResizable) allowResize(t, true);
    ImGuiTableInstanceData* inst = ImGui::TableGetInstanceData(t, t->InstanceCurrent);
    const float headHeight = inst->LastTopHeadersRowHeight;
    const bool hadHeader = t->IsUsingHeaders;
    ImGui::TableUpdateLayout(t);
    if (!s.custom && !appResizable) {
        // The layout ran with the automatic widths. Only the edges are made to answer the mouse, as TableUpdateLayout() does it for a resizable table.
        const float h = inst->LastTopHeadersRowHeight;
        const bool u = t->IsUsingHeaders;
        inst->LastTopHeadersRowHeight = headHeight;
        t->IsUsingHeaders = hadHeader;
        allowResize(t, true);
        ImGui::TableUpdateBorders(t);
        allowResize(t, false);
        inst->LastTopHeadersRowHeight = h;
        t->IsUsingHeaders = u;
    }
    if (!appResizable && !(t->Flags & ImGuiTableFlags_BordersInnerV) && (t->HoveredColumnBorder != -1 || t->ResizedColumn != -1))
        t->Flags |= ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_NoBordersInBodyUntilResize;   // a table without lines shows the edge under the mouse

    ImGuiContext& g = *ImGui::GetCurrentContext();
    if (t->ResizedColumn != -1 && t->InstanceInteracted == t->InstanceCurrent && g.ActiveIdIsJustActivated)
        g.ActiveIdClickOffset.x += t->CellSpacingX2;   // ImGui leaves this spacing out, as a resizable table has none: without it the edge jumps at the click

    if (first) {
        if (t->AutoFitSingleColumn != -1) {   // a double click on an edge
            const ImGuiTableColumn& c = t->Columns[t->AutoFitSingleColumn];
            if (std::fabs(c.WidthAuto - c.WidthGiven) >= 1.0f) s.custom = true;
        } else if (s.custom && resetFromMenu(t)) {
            forget(t->ID);
            s.custom = false;
        } else if (s.custom && t->ResizedColumn == -1) {
            keep(t);
        }
    }
    ImGui::TableHeadersRow();
    if (gWanted == t->ID && first && !gReading) startReading(t);
}

void setMode(const std::string& mode) {
    if (mode == gMode) return;
    gMode = mode;
    gEpoch++;
}

void restore(const std::string& saved) {   // one table per part, parts end with ;: mode id font, then f<pixels> or s<weight> per column
    gKept.clear();
    gEpoch++;
    std::istringstream in(saved);
    for (std::string line; std::getline(in, line, ';');) {
        std::istringstream ls(line);
        Kept k;
        std::string id, font, w;
        if (!(ls >> k.mode >> id >> font)) continue;
        k.id = (ImGuiID)std::strtoul(id.c_str(), nullptr, 16);
        k.font = (float)std::atof(font.c_str());
        bool ok = k.font >= 1 && k.font < 1000;
        while (ls >> w) {
            const float v = (float)std::atof(w.c_str() + 1);
            if ((w[0] != 'f' && w[0] != 's') || !(v > 0 && v < 100000)) ok = false;
            k.cols.push_back({w[0] == 's', v});
        }
        if (ok && !k.cols.empty() && gKept.size() < kMaxKept) gKept.push_back(std::move(k));
    }
}

std::string save() {
    std::string out;
    char b[48];
    for (const Kept& k : gKept) {
        std::snprintf(b, sizeof b, " %08X %.2f", (unsigned)k.id, (double)k.font);
        out += k.mode + b;
        for (const Col& c : k.cols) { std::snprintf(b, sizeof b, " %c%.7g", c.stretch ? 's' : 'f', (double)c.v); out += b; }
        out += ';';
    }
    return out;
}

bool takeChanged() { const bool c = gChanged; gChanged = false; return c; }

void reset() {
    if (!gKept.empty()) gChanged = true;
    gKept.clear();
    gEpoch++;
}

}  // namespace tablew
