// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The Memory panel: the frequencies the user keeps with their mode and settings. A window (Receive > Memory, Ctrl+M), an optional tab of the main
// screen, and the "M" menu of the quick list. The model and the files are in core (dect2/channels/memory_bank.h), what is captured from and
// applied to a receiver in memory_options.cpp, the edit dialog in memory_edit.cpp.
#include <string>
#include "memory_ui.h"
#include "../ui/window_groups.h"
#include "../state/results_export.h"
#include "../ui/ui_common.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <ctime>
#include <set>
#include "../ui/input_map.h"
#include "../general/general_panels.h"
#include "bookmarks_logic.h"
#include "memory_groups.h"
#include "../scan/scan_marks.h"

namespace {

using dect2::Memory;
using dect2::MemoryBank;
using dect2::MemorySort;

struct U {
    char query[64] = "";
    int sort = 0;                 // MemorySort as the combo shows it (0 = manual order)
    bool desc = false, grouped = true, starsOnly = false, loaded = false;
    uint64_t sel = 0, pendingDel = 0;   // a delete asked for inside a row waits until the table is done
    int target = 0;               // 0: the receiver on screen, else the receiver id
    std::set<std::string> folded; // groups folded (by path), kept in the settings
    memgroups::Undo undo; dect2::ListSet undoLists; bool haveUndo = false; double undoT = 0;   // the last delete or move, with "My lists" as they were
    bool undoAtStar = false;      // that delete was made outside the panel: offer the Undo under the star too
    std::string pendingDelGroup, renameFrom; char renameTo[256] = ""; bool renameAsk = false;
    std::string msg; double msgT = 0; bool msgBad = false;
} u;

void say(const std::string& s, bool bad = false) { u.msg = s; u.msgBad = bad; u.msgT = ImGui::GetTime(); }

App* targetApp(App& a) {
    if (u.target > 0) if (App* r = receiverById(u.target)) return r;
    u.target = 0;
    return &a;
}

void recall(App& a, uint64_t id, bool withMode) {
    MemoryBank& b = memoryBank();
    const Memory* m = b.find(id);
    if (!m) return;
    App* t = targetApp(a);
    std::string note;
    const Memory copy = *m;   // the bank may change under a recall that saves
    if (memoryRecallApp(*t, copy, withMode, note)) {
        b.touch(id, 0);
        memoryChanged();
        char bf[200];
        snprintf(bf, sizeof bf, tr("RX%d: %s"), t->rxId, memui::memoryTitle(copy).c_str());
        say(std::string(bf) + (note.empty() ? "" : "  (" + note + ")"));
    } else say(note.empty() ? std::string(tr("Could not apply this memory.")) : note, true);
}

void storeCurrent(App& a) {
    App* t = targetApp(a);
    Memory m = memoryCapture(*t);
    m.name = memorySuggestName(*t);
    memui::openEdit(*t, m, true);
}

// "Save changes" (dl9ndw): the receiver as it is now into a memory that exists, so one memory follows the settings instead of a new one per
// change. The name, group, tags, notes, colour, star, scan and dwell stay as the user set them.
void saveCurrentInto(App& a, uint64_t id) {
    MemoryBank& b = memoryBank();
    const Memory* old = b.find(id);
    if (!old) return;
    Memory m = memoryCapture(*targetApp(a));
    m.name = old->name; m.group = old->group; m.tags = old->tags; m.notes = old->notes; m.colour = old->colour;
    m.favourite = old->favourite; m.scan = old->scan; m.dwellSec = old->dwellSec; m.lastUsed = old->lastUsed;
    const std::string title = memui::memoryTitle(*old);
    if (b.update(id, m)) { memoryChanged(); say(std::string(tr("Saved the current settings into ")) + title + "."); }
}

void keepUndo(memgroups::Undo x, const dect2::ListSet& lists) { u.undo = std::move(x); u.undoLists = lists; u.haveUndo = !u.undo.empty(); u.undoAtStar = false; u.undoT = ImGui::GetTime(); }
bool removeOne(MemoryBank& b, uint64_t id) {
    memgroups::Undo x;
    Memory m; size_t pos = 0;
    if (!b.remove(id, &m, &pos)) return false;
    x.removed.emplace_back(pos, std::move(m));
    keepUndo(std::move(x), memui::memoryLists());
    memoryChanged();
    return true;
}
void undoLast(MemoryBank& b) {
    memgroups::undo(b, u.undo);
    memui::memoryListsPut(u.undoLists);
    if (!u.undo.removed.empty()) u.sel = u.undo.removed.front().second.id;
    u.haveUndo = false;
    memoryChanged();
}

}  // namespace

void memoryRemoveWithUndo(uint64_t id) { if (removeOne(memoryBank(), id)) u.undoAtStar = true; }

void memoryUndoUnderStar(float x, float y) {
    if (!u.haveUndo || !u.undoAtStar || ImGui::GetTime() - u.undoT > 20) return;
    ImGui::SetNextWindowPos(ImVec2(x, y));
    if (ImGui::Begin("##starundo", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing))
        if (ImGui::Button(tr("Undo delete"))) undoLast(memoryBank());
    ImGui::End();
}

// The star at the top bar: one press stores, the next removes; the name is the station's or the band's, no dialog. Both act on the receiver
// on screen (the one whose star it is), not the Memory panel's target.
void memoryStoreQuick(App& a) {
    const Memory now = memoryCapture(a);
    if (const Memory* have = bookmarks::find(memoryBank(), now.freqHz, now.mode)) {   // the whole memory goes: with an Undo
        memoryRemoveWithUndo(have->id);
        say(tr("Bookmark removed."));
        return;
    }
    std::string band, svc; double w = 0;
    bandPlanServiceAt(a, (double)memoryCurrentFreqHz(a), svc, w, band);
    const bookmarks::Toggle r = bookmarks::toggle(memoryBank(), now, memoryStationName(a), band, 0);
    if (r.changed) memoryChanged();
    if (r.added) say(tr("Bookmark stored."));
}

std::string memoryNameAt(double hz, double tolHz) {
    // a sorted copy of (frequency, name), rebuilt when the bank's size changes or every 2 s (a rename), so a table of hundreds of rows
    // looks each one up by a binary search, not a walk through thousands of memories
    static std::vector<std::pair<double, std::string>> idx;
    static size_t builtSize = (size_t)-1;
    static double builtAt = -1e9;
    const MemoryBank& b = memoryBank();
    const double now = ImGui::GetTime();
    if (b.all().size() != builtSize || now - builtAt > 2.0) {
        idx.clear();
        for (const auto& m : b.all()) if (m.freqHz && !m.name.empty()) idx.emplace_back((double)m.freqHz, m.name);
        std::sort(idx.begin(), idx.end(), [](const auto& x, const auto& y) { return x.first < y.first; });
        builtSize = b.all().size(); builtAt = now;
    }
    auto it = std::lower_bound(idx.begin(), idx.end(), hz - tolHz, [](const auto& e, double v) { return e.first < v; });
    const std::string* best = nullptr;
    double bd = tolHz + 1;
    for (; it != idx.end() && it->first <= hz + tolHz; ++it) if (std::fabs(it->first - hz) < bd) { bd = std::fabs(it->first - hz); best = &it->second; }
    return best ? *best : std::string();
}

bool memoryQuickStarred(const App& a) {
    const MemoryBank& b = memoryBank();
    if (b.empty()) return false;
    return bookmarks::find(b, memoryCurrentFreqHz(a), memoryCurrentModeKey(a)) != nullptr;
}

namespace {

void saveFolds() {
    std::set<std::string> there{std::string()};
    for (const auto& n : dect2::grouppath::tree(memoryBank().groups())) there.insert(n.path);
    for (auto it = u.folded.begin(); it != u.folded.end();) it = there.count(*it) ? std::next(it) : u.folded.erase(it);
    plat::prefs().setS("memFolded", memgroups::foldsText(u.folded));
}
// a group and everything below it under another name: the rename, and the drop of a group on a group
void regroup(MemoryBank& b, const std::string& from, const std::string& to) {
    if (from == to) return;
    memgroups::Undo x = memgroups::groupsOf(b, from);
    const dect2::ListSet lists = memui::memoryLists();
    if (!memui::memoryListRename(b, from, to)) { say(tr("That name is taken or empty."), true); return; }
    keepUndo(std::move(x), lists);
    std::set<std::string> f;
    for (const std::string& g : u.folded) f.insert(dect2::grouppath::renamed(g, from, to));
    u.folded = std::move(f);
    saveFolds();
    memoryChanged();
}
// with the lockout and the priority, as the Scan bar keeps them, and the id its saved settings come with
ScanSeed seedOf(const Memory& m) {
    ScanSeed s{(double)m.freqHz / 1e6, m.mode, m.name, m.dwellSec};
    scanmarks::read(m, s.lockout, s.priority);
    s.memory = m.id;
    return s;
}
std::vector<ScanSeed> groupSeeds(const MemoryBank& b, const std::string& group) {
    std::vector<ScanSeed> list;
    for (size_t i : memgroups::scanMembers(b, group, [](const std::string& k) { return memoryModeIndex(k) >= 0; })) {
        list.push_back(seedOf(b.all()[i]));
    }
    return list;
}

void loadPrefsOnce() {
    if (u.loaded) return;
    u.loaded = true;
    plat::Prefs& p = plat::prefs();
    u.sort = (int)std::max(0L, std::min(5L, p.getI("memSort", 0)));
    u.desc = p.getB("memDesc", false);
    u.grouped = p.getB("memGrouped", true);
    u.folded = memgroups::foldsParse(p.getS("memFolded", ""));
}
void savePrefsUi() {
    plat::Prefs& p = plat::prefs();
    p.setI("memSort", u.sort); p.setB("memDesc", u.desc); p.setB("memGrouped", u.grouped);
}

std::string lastUsedText(int64_t t) { return t > 0 ? fmtLocal(t, "%Y-%m-%d %H:%M") : std::string("-"); }
std::string bwText(double hz) {
    if (hz <= 0) return "-";
    char b[32];
    if (hz >= 1e6) snprintf(b, sizeof b, "%.3g MHz", hz / 1e6); else snprintf(b, sizeof b, "%.4g kHz", hz / 1e3);
    return b;
}

const char* const kSortNames[] = {N_("Manual order"), N_("Name"), N_("Frequency"), N_("Last used"), N_("Group"), N_("Mode")};

// what was dropped where in the table, done once the table is closed
struct Drop { uint64_t mem = 0; int row = -1; bool onGroup = false; std::string group, fromGroup; };
constexpr const char *kDragMem = "onair_memory", *kDragGroup = "onair_memgroup";

// one row; reorder: it can be dropped on another row; toGroup: on a group
void row(App& a, MemoryBank& b, size_t idx, bool reorder, bool toGroup, float indent, Drop& drop) {
    const Memory& m = b.all()[idx];
    ImGui::PushID((int)m.id);
    ImGui::TableNextRow();
    ImGui::TableNextColumn();   // star
    {
        const bool fav = m.favourite;
        if (iconFlat(Ic::Star, tr(fav ? "Favourite: kept at the top. Click to remove" : "Click to make this a favourite"), fav)) { Memory c = m; c.favourite = !fav; b.update(m.id, c); memoryChanged(); }
    }
    ImGui::TableNextColumn();   // name: the whole row is one selectable
    const bool sel = u.sel == m.id;
    if (indent > 0) ImGui::SetCursorPosX(ImGui::GetCursorPosX() + indent);
    if (m.colour) {
        const ImVec2 p = ImGui::GetCursorScreenPos();
        ImGui::GetWindowDrawList()->AddRectFilled(ImVec2(p.x - 3 * gUi, p.y), ImVec2(p.x - 1 * gUi, p.y + ImGui::GetTextLineHeight()), IM_COL32((m.colour >> 16) & 255, (m.colour >> 8) & 255, m.colour & 255, 255));
    }
    char nm[160];
    snprintf(nm, sizeof nm, "%s###r", m.name.empty() ? tr("(no name)") : m.name.c_str());
    if (ImGui::Selectable(nm, sel, ImGuiSelectableFlags_SpanAllColumns | ImGuiSelectableFlags_AllowDoubleClick)) {
        u.sel = m.id;
        if (ImGui::IsMouseDoubleClicked(0)) recall(a, m.id, true);
    }
    if (ImGui::IsItemHovered() && (!m.notes.empty() || !m.radio.empty())) {
        ImGui::BeginTooltip();
        if (!m.notes.empty()) ImGui::TextUnformatted(m.notes.c_str());
        if (!m.radio.empty()) ImGui::TextDisabled(tr("stored with: %s"), m.radio.c_str());
        ImGui::EndTooltip();
    }
    if ((reorder || toGroup) && ImGui::BeginDragDropSource(ImGuiDragDropFlags_None)) {
        const uint64_t from = m.id;
        ImGui::SetDragDropPayload(kDragMem, &from, sizeof from);
        ImGui::TextUnformatted(m.name.c_str());
        ImGui::EndDragDropSource();
    }
    if (reorder && ImGui::BeginDragDropTarget()) {
        if (const ImGuiPayload* p = ImGui::AcceptDragDropPayload(kDragMem)) { memcpy(&drop.mem, p->Data, sizeof drop.mem); drop.row = (int)idx; }
        ImGui::EndDragDropTarget();
    }
    if (ImGui::BeginPopupContextItem("##ctx")) {
        u.sel = m.id;
        if (ImGui::MenuItem(tr("Recall"))) recall(a, m.id, true);
        if (ImGui::MenuItem(tr("Recall frequency only"))) recall(a, m.id, false);
        if (ImGui::MenuItem(tr("Listen to this too"))) vfoAddAt(a, m.freqHz / 1e6);
        if (ImGui::MenuItem(tr("Edit..."))) memui::openEdit(a, m, false);
        if (ImGui::MenuItem(tr("Save current settings here"))) saveCurrentInto(a, m.id);
        if (ImGui::MenuItem(tr("Include in the memory scan"), nullptr, m.scan)) { Memory c = m; c.scan = !m.scan; b.update(m.id, c); memoryChanged(); }
        if (ImGui::MenuItem(tr("Delete"))) u.pendingDel = m.id;
        ImGui::EndPopup();
    }
    ImGui::TableNextColumn(); ImGui::PushFont(a.mono, 0); ImGui::TextUnformatted(memui::freqReadout(m.freqHz).c_str()); ImGui::PopFont();
    ImGui::TableNextColumn();
    { const int mi = memoryModeIndex(m.mode); ImGui::TextUnformatted(m.mode.empty() ? "-" : mi >= 0 ? kModes[mi].name : m.mode.c_str()); }
    ImGui::TableNextColumn(); ImGui::TextDisabled("%s", m.group.empty() ? "-" : m.group.c_str());
    ImGui::TableNextColumn(); ImGui::TextUnformatted(bwText(m.bandwidthHz).c_str());
    ImGui::TableNextColumn(); ImGui::TextDisabled("%s%s", m.tags.c_str(), m.scan ? (m.tags.empty() ? "scan" : "  scan") : "");
    ImGui::TableNextColumn(); ImGui::TextDisabled("%s", lastUsedText(m.lastUsed).c_str());
    ImGui::PopID();
}

void table(App& a, MemoryBank& b, float h) {
    dect2::MemoryQuery q;
    q.text = u.query; q.favouritesOnly = u.starsOnly;
    const MemorySort sort = (MemorySort)u.sort;
    std::vector<size_t> v = b.view(q, sort, u.desc, true);
    v.erase(std::remove_if(v.begin(), v.end(), [&](size_t i) { return !memui::memoryListEnabled(b.all()[i].group); }), v.end());   // lists switched off in "My lists"
    Drop drop;
    std::string scanAsk; bool scanNow = false, folds = false;
    std::vector<memgroups::Row> order;   // the group tree, "no group" last
    if (u.grouped) {
        order = memgroups::rows(b, v);
        if (order.size() == 1 && order[0].node.path.empty()) order.clear();   // no groups used: a plain list
    }
    const bool allowDrag = sort == MemorySort::Manual && !*u.query && !u.starsOnly && order.empty();   // a reorder only makes sense on the whole list in its own order
    const ImGuiTableFlags tf = ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_ScrollY | ImGuiTableFlags_Resizable | ImGuiTableFlags_Sortable | ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_Hideable | ImGuiTableFlags_SortTristate;   // tristate: no heading is sorted until one is clicked
    if (ImGui::BeginTable("##memtable", 8, tf, ImVec2(0, h))) {
        ImGui::TableSetupScrollFreeze(0, 1);
        ImGui::TableSetupColumn("*", ImGuiTableColumnFlags_NoSort | ImGuiTableColumnFlags_NoResize | ImGuiTableColumnFlags_NoHide, 24 * gUi);
        ImGui::TableSetupColumn(tr("Name"), ImGuiTableColumnFlags_WidthStretch, 3.f);
        ImGui::TableSetupColumn(tr("Frequency"), ImGuiTableColumnFlags_WidthFixed, 112 * gUi);
        ImGui::TableSetupColumn(tr("Mode"), ImGuiTableColumnFlags_WidthFixed, 120 * gUi);
        ImGui::TableSetupColumn(tr("Group"), ImGuiTableColumnFlags_WidthFixed, 100 * gUi);   // only in the plain list: the group folders already say it (#759)
        ImGui::TableSetupColumn(tr("Bandwidth"), ImGuiTableColumnFlags_WidthFixed | ImGuiTableColumnFlags_DefaultHide, 76 * gUi);
        ImGui::TableSetupColumn(tr("Tags"), ImGuiTableColumnFlags_WidthStretch | ImGuiTableColumnFlags_NoSort, 1.5f);
        ImGui::TableSetupColumn(tr("Last used"), ImGuiTableColumnFlags_WidthFixed, 110 * gUi);
        ImGui::TableSetColumnEnabled(4, order.empty());   // grouped with folders in use: the folder is the group
        tablew::headersRow();
        if (ImGuiTableSortSpecs* sp = ImGui::TableGetSortSpecs(); sp && sp->SpecsDirty) {   // a click on a heading
            static const int colSort[8] = {0, 1, 2, 5, 4, 0, 0, 3};   // Name, Frequency, Mode, Group, Last used
            const int c = sp->SpecsCount > 0 ? sp->Specs[0].ColumnIndex : 0;
            if (sp->SpecsCount > 0 && colSort[c]) { u.sort = colSort[c]; u.desc = sp->Specs[0].SortDirection == ImGuiSortDirection_Descending; savePrefsUi(); }
            sp->SpecsDirty = false;
        }
        if (order.empty()) for (size_t i : v) row(a, b, i, allowDrag, false, 0, drop);
        int closed = -1;   // the depth of the folded group the rows are in
        for (const memgroups::Row& r : order) {
            const std::string& g = r.node.path;
            if (closed >= 0 && r.node.depth > closed) continue;
            const bool fold = u.folded.count(g) > 0;
            closed = fold ? r.node.depth : -1;
            const float indent = r.node.depth * 16 * gUi;
            ImGui::PushID(g.c_str());
            ImGui::TableNextRow(ImGuiTableRowFlags_None);
            ImGui::TableNextColumn();
            ImGui::TableNextColumn();
            if (indent > 0) ImGui::SetCursorPosX(ImGui::GetCursorPosX() + indent);
            const std::string gl = (g.empty() ? std::string(tr("No group")) : r.node.label) + "  (" + std::to_string(r.total) + ")###g";
            ImGui::SetNextItemOpen(!fold, ImGuiCond_Always);
            const bool open = ImGui::TreeNodeEx(gl.c_str(), ImGuiTreeNodeFlags_SpanAllColumns | ImGuiTreeNodeFlags_DefaultOpen | ImGuiTreeNodeFlags_NoTreePushOnOpen);
            auto foldAll = [&] { for (const memgroups::Row& x : order) u.folded.insert(x.node.path); folds = true; };
            if (open == fold) {
                folds = true;
                if (ImGui::GetIO().KeyShift) { if (open) u.folded.clear(); else foldAll(); }   // #957: Shift and a click folds or opens every group at once
                else if (open) u.folded.erase(g); else u.folded.insert(g);
            }
            if (ImGui::IsItemHovered(ImGuiHoveredFlags_DelayNormal)) wrapTooltip(380 * gUi, tr("Click to fold or open this group, Shift and a click for every group. The right click scans, renames or deletes it. Drag a memory or a group onto it to move it there."));
            if (!g.empty() && ImGui::BeginDragDropSource(ImGuiDragDropFlags_None)) {
                ImGui::SetDragDropPayload(kDragGroup, g.data(), g.size());
                ImGui::TextUnformatted(g.c_str());
                ImGui::EndDragDropSource();
            }
            if (ImGui::BeginDragDropTarget()) {
                if (const ImGuiPayload* p = ImGui::AcceptDragDropPayload(kDragMem)) { memcpy(&drop.mem, p->Data, sizeof drop.mem); drop.onGroup = true; drop.group = g; }
                else if (const ImGuiPayload* q2 = ImGui::AcceptDragDropPayload(kDragGroup)) { drop.fromGroup.assign((const char*)q2->Data, (size_t)q2->DataSize); drop.group = g; }
                ImGui::EndDragDropTarget();
            }
            if (ImGui::BeginPopupContextItem("##grpfold")) {   // #957: the right click on a group
                char l[96];
                const int nScan = (int)memgroups::scanMembers(b, g, [](const std::string& k) { return memoryModeIndex(k) >= 0; }).size();
                snprintf(l, sizeof l, tr("Scan group (%d)"), nScan);
                if (ImGui::MenuItem(l, nullptr, false, nScan > 0)) { scanNow = true; scanAsk = g; }
                if (!g.empty()) {
                    if (ImGui::MenuItem(tr("Rename group..."))) { u.renameAsk = true; u.renameFrom = g; snprintf(u.renameTo, sizeof u.renameTo, "%s", g.c_str()); }
                    snprintf(l, sizeof l, tr("Delete group (%d memories)"), (int)memgroups::groupsOf(b, g).groups.size());
                    if (ImGui::MenuItem(l)) u.pendingDelGroup = g;
                }
                ImGui::Separator();
                if (ImGui::MenuItem(tr("Fold all groups"))) foldAll();
                if (ImGui::MenuItem(tr("Open all groups"))) { u.folded.clear(); folds = true; }
                ImGui::EndPopup();
            }
            ImGui::PopID();
            if (open) for (size_t i : r.own) row(a, b, i, false, true, indent, drop);
        }
        ImGui::EndTable();
    }
    if (folds) saveFolds();
    if (drop.row >= 0) { if (const int from = b.indexOf(drop.mem); from >= 0 && from != drop.row) { b.move((size_t)from, (size_t)drop.row); memoryChanged(); } }
    else if (drop.onGroup) {
        if (Memory* m = b.find(drop.mem); m && m->group != drop.group) {
            memgroups::Undo x; x.groups.emplace_back(m->id, m->group);
            keepUndo(std::move(x), memui::memoryLists());
            m->group = drop.group;
            memoryChanged();
        }
    } else if (!drop.fromGroup.empty()) {
        if (const std::string to = dect2::grouppath::movedTo(drop.fromGroup, drop.group); !to.empty()) regroup(b, drop.fromGroup, to);
    }
    if (u.pendingDel) { removeOne(b, u.pendingDel); u.pendingDel = 0; }
    if (!u.pendingDelGroup.empty()) {
        const dect2::ListSet lists = memui::memoryLists();
        keepUndo(memgroups::removeGroup(b, u.pendingDelGroup), lists);
        u.pendingDelGroup.clear();
        memoryChanged();
    }
    if (scanNow) scannerLoadList(*targetApp(a), groupSeeds(b, scanAsk));
    if (u.renameAsk) { ImGui::OpenPopup("##grprename"); u.renameAsk = false; }
    if (ImGui::BeginPopup("##grprename")) {
        ImGui::TextDisabled("%s", tr("Rename group..."));
        ImGui::SetNextItemWidth(260 * gUi);
        if (ImGui::IsWindowAppearing()) ImGui::SetKeyboardFocusHere();
        bool go = ImGui::InputTextWithHint("##grpto", tr("Parent/Child"), u.renameTo, sizeof u.renameTo, ImGuiInputTextFlags_EnterReturnsTrue);
        ImGui::SameLine();
        go |= ImGui::Button(tr("Rename"));
        if (go) { regroup(b, u.renameFrom, u.renameTo); ImGui::CloseCurrentPopup(); }
        ImGui::EndPopup();
    }
}

void importExport(MemoryBank& b) {
    memui::importButton(b);   // memory_lists_ui.cpp: opens a preview of what a file holds before anything is added
    ImGui::SameLine();
    memui::radioReferenceButton();
    ImGui::SameLine();
    memui::exportAs(b);
    memui::importPopup(b);
    memui::radioReferencePopup(b);
}

// the memory scan: the Scanner steps through the flagged memories (frequency, mode and dwell) and stops on activity; it is the one that knows
// each mode's lock / SNR telemetry, so nothing is repeated here
std::vector<ScanSeed> seedsOf(const MemoryBank& b) {
    std::vector<ScanSeed> list;
    for (const Memory& m : b.all()) if (m.scan && !m.mode.empty() && memoryModeIndex(m.mode) >= 0) list.push_back(seedOf(m));
    return list;
}

void scanButton(App& a, MemoryBank& b) {
    const std::vector<ScanSeed> list = seedsOf(b);
    ImGui::BeginDisabled(list.empty());
    char l[80];
    snprintf(l, sizeof l, "%s (%d)###memscan", tr("Scan memories"), (int)list.size());
    if (ImGui::Button(l)) scannerLoadList(*targetApp(a), list);
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) wrapTooltip(380 * gUi, tr("Steps through the memories marked 'Include in the memory scan': tunes each one, switches the mode, listens for its dwell time and stops while the receiver reports a signal or a lock. Memories without a mode are left out."));
}

void panelBody(App& a, bool inWindow) {
    loadPrefsOnce();
    MemoryBank& b = memoryBank();
    if (ImGui::GetTime() - u.undoT > 20) u.haveUndo = false;
    // controls
    if (iconButton(Ic::Save, tr("Store current"), pal::remap(IM_COL32(32, 96, 140, 255)), pal::remap(IM_COL32(44, 124, 178, 255)))) storeCurrent(a);
    if (ImGui::IsItemHovered()) wrapTooltip(380 * gUi, tr("Keeps this receiver's frequency, mode, sample rate, gains and the mode's options. The name is the station's when the mode reports one."));
    const Memory* sel = b.find(u.sel);
    ImGui::SameLine();
    ImGui::BeginDisabled(!sel);
    if (ImGui::Button(tr("Recall"))) recall(a, u.sel, true);
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) wrapTooltip(380 * gUi, tr("Tunes to the frequency, switches to the stored mode and applies its options and gains. Double-click a row does the same. A running receiver restarts when the mode changes."));
    ImGui::SameLine();
    if (ImGui::Button(tr("Frequency only"))) recall(a, u.sel, false);
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) ImGui::SetTooltip("%s", tr("Tunes to the frequency and keeps the mode as it is"));
    ImGui::SameLine();
    if (ImGui::Button(tr("Edit..."))) memui::openEdit(a, *sel, false);
    ImGui::SameLine();
    if (ImGui::Button(tr("Save changes"))) saveCurrentInto(a, u.sel);
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) wrapTooltip(380 * gUi, tr("Puts this receiver's frequency, mode, gains, options and view (span and dB ranges) into the selected memory. Its name, group, notes and tags stay."));
    ImGui::SameLine();
    if (ImGui::Button(tr("Delete"))) removeOne(b, u.sel);
    ImGui::EndDisabled();
    if (u.haveUndo) {
        ImGui::SameLine();
        if (ImGui::Button(u.undo.removed.empty() ? tr("Undo") : tr("Undo delete"))) undoLast(b);
    }
    {   // the receiver a recall goes to
        const std::vector<App*> rs = receiversAll();
        if (rs.size() > 1) {
            ImGui::SameLine(0, 12 * gUi);
            ImGui::SetNextItemWidth(110 * gUi);
            char cur[24];
            snprintf(cur, sizeof cur, u.target ? "RX%d" : tr("This receiver"), u.target);
            if (ImGui::BeginCombo("##memtarget", cur)) {
                if (ImGui::Selectable(tr("This receiver"), u.target == 0)) u.target = 0;
                for (App* r : rs) { char l[16]; snprintf(l, sizeof l, "RX%d", r->rxId); if (ImGui::Selectable(l, u.target == r->rxId)) u.target = r->rxId; }
                ImGui::EndCombo();
            }
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("The receiver Store current and Recall work on"));
        }
    }
    // search and order
    // #957: one button folds every group or opens them all again (the label says what a click does: all folded -> Expand all)
    std::set<std::string> groups;
    if (u.grouped) {
        std::vector<std::string> on = b.groups();
        on.erase(std::remove_if(on.begin(), on.end(), [](const std::string& g) { return !memui::memoryListEnabled(g); }), on.end());
        if (std::any_of(b.all().begin(), b.all().end(), [](const Memory& m) { return m.group.empty(); })) on.push_back(std::string());
        for (const auto& n : dect2::grouppath::tree(on)) groups.insert(n.path);
    }
    const bool foldButton = groups.size() > 1;
    const bool allFolded = foldButton && std::all_of(groups.begin(), groups.end(), [](const std::string& g) { return u.folded.count(g) > 0; });
    const char* foldLabel = allFolded ? tr("Expand all") : tr("Collapse all");
    const float foldW = foldButton ? ImGui::CalcTextSize(foldLabel).x + 2 * ImGui::GetStyle().FramePadding.x + ImGui::GetStyle().ItemSpacing.x : 0.f;
    ImGui::SetNextItemWidth(std::max(120.f * gUi, ImGui::GetContentRegionAvail().x - 340 * gUi - foldW));
    ImGui::InputTextWithHint("##memq", tr("Search name, tag, mode, frequency (162.4)"), u.query, sizeof u.query);
    ImGui::SameLine(); ImGui::SetNextItemWidth(130 * gUi);
    if (ImGui::BeginCombo("##memsort", tr(kSortNames[u.sort]))) {
        for (int i = 0; i < 6; i++) if (ImGui::Selectable(tr(kSortNames[i]), u.sort == i)) { u.sort = i; savePrefsUi(); }
        ImGui::EndCombo();
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Click a heading of the table to sort by it too"));
    ImGui::SameLine(); if (ImGui::Checkbox(tr("Groups"), &u.grouped)) savePrefsUi();
    ImGui::SameLine(); ImGui::Checkbox(tr("Stars only"), &u.starsOnly);
    if (foldButton) {
        ImGui::SameLine();
        if (ImGui::Button(foldLabel)) { if (allFolded) u.folded.clear(); else u.folded.insert(groups.begin(), groups.end()); saveFolds(); }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", allFolded ? tr("Open every group") : tr("Fold every group to its heading, to find one quickly in a long list"));
    }
    // the table
    const float footer = ImGui::GetFrameHeightWithSpacing() * 2 + 6 * gUi;
    if (b.empty()) {
        ImGui::Spacing();
        ImGui::PushTextWrapPos(0);
        ImGui::TextDisabled("%s", tr("No memories yet. Tune to a frequency you want to keep and press Store current; or import a list."));
        ImGui::PopTextWrapPos();
    } else table(a, b, std::max(80.f * gUi, ImGui::GetContentRegionAvail().y - footer));
    // the bottom line
    importExport(b);
    ImGui::SameLine(); scanButton(a, b);
    memui::listsSection(b);
    memui::statusLine();
    ImGui::SameLine(0, 12 * gUi); ImGui::TextDisabled(tr("%zu memories"), b.size());
    if (!u.msg.empty() && ImGui::GetTime() - u.msgT < 12) { ImGui::PushTextWrapPos(0); ImGui::TextColored(u.msgBad ? pal::badRed() : pal::okGreen(), "%s", u.msg.c_str()); ImGui::PopTextWrapPos(); }
    if (const uint64_t id = memui::editDialogs()) { u.sel = id; u.query[0] = 0; }
    (void)inWindow;
}

// the lines of the quick list: favourites, then the ten most recent that are not favourites
void quickItems(App& a) {
    MemoryBank& b = memoryBank();
    bool any = false;
    auto item = [&](const Memory& m) { any = true; ImGui::PushID((int)m.id); if (ImGui::MenuItem(memui::memoryTitle(m).c_str())) recall(a, m.id, true); ImGui::PopID(); };
    for (const Memory& m : b.all()) if (m.favourite) item(m);
    const std::vector<size_t> r = b.recent(10);
    bool head = false;
    for (size_t i : r) {
        const Memory& m = b.all()[i];
        if (m.favourite) continue;
        if (!head) { if (any) ImGui::Separator(); ImGui::TextDisabled("%s", tr("Recent")); head = true; }
        item(m);
    }
    if (!any) ImGui::TextDisabled("%s", tr("(nothing stored or used yet)"));
}

}  // namespace

namespace { int gDevShow = 0; }   // --memdev: 1 opens the Store current dialog, 2 draws the quick list as a window (a headless run cannot open a menu)
void memoryDev(int what) { gDevShow = what; }

std::vector<ScanSeed> memoryScanSeeds() { return seedsOf(memoryBank()); }

void memoryWindow(App& a) {
    if (gDevShow == 1) { gDevShow = 0; a.memoryOpen = true; storeCurrent(a); }
    if (gDevShow == 2) {
        ImGui::SetNextWindowPos(ImVec2(500 * gUi, 90 * gUi), ImGuiCond_Once);
        if (ImGui::Begin(trw("Quick list (dev)"))) quickItems(a);
        ImGui::End();
    }
    ImGuiIO& io = ImGui::GetIO();
    if (inputmap::pressed(inputmap::Action::MemoryWin)) a.memoryOpen = !a.memoryOpen;   // Ctrl+M by default
    (void)io;
    if (!a.memoryOpen || frequenciesInOwnWindow()) return;   // (in its own OS window: ui/own_window.cpp draws it)
    if (!toolTabBegin(a, &App::memoryOpen)) { ImGui::End(); return; }
    panelBody(a, true);
    ImGui::End();
}

void memoryPanelBody(App& a) { panelBody(a, true); }

void memoryTabItem(App& a) {
    if (tabItem(N_("Memory"), Ic::Star)) { panelBody(a, false); ImGui::EndTabItem(); }
}

void memoryMenu(App& a) {
    if (ImGui::BeginMenu((std::string(tr("Memory")) + "###memmenu").c_str())) {
        if (ImGui::MenuItem(tr("Memory panel..."), inputmap::shortcut(inputmap::Action::MemoryWin).c_str(), a.memoryOpen)) a.memoryOpen = !a.memoryOpen;
        if (ImGui::MenuItem(tr("Store current..."))) { a.memoryOpen = true; storeCurrent(a); }
        ImGui::Separator();
        quickItems(a);
        ImGui::EndMenu();
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", inputmap::tip(tr("Memories: the frequencies you keep, with mode and settings (Ctrl+M)"), inputmap::Action::MemoryWin).c_str());
}

void memoryToolbarButton(App& a) {
    if (ImGui::Button((std::string(tr("Memory")) + "##memtb").c_str()))
        ImGui::OpenPopup("##memquick");
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", inputmap::tip(tr("Memories: the frequencies you keep, with mode and settings (Ctrl+M)"), inputmap::Action::MemoryWin).c_str());
    if (ImGui::BeginPopup("##memquick")) {
        if (ImGui::MenuItem(tr("Memory panel..."), inputmap::shortcut(inputmap::Action::MemoryWin).c_str(), a.memoryOpen)) a.memoryOpen = !a.memoryOpen;
        if (ImGui::MenuItem(tr("Store current..."))) { a.memoryOpen = true; storeCurrent(a); }
        ImGui::Separator();
        quickItems(a);
        ImGui::EndPopup();
    }
}
