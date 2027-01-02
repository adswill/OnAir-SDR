// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// FM: RDS-TMC traffic messages in plain words with the user's own event list and location table, and the TMC log (dect2/fm/tmc_db.h,
// docs/TMC-PLAIN-3.9.md). The imported files are copied to the settings folder ("tmc") and read again at every start. No table ships with
// OnAir: without the files the messages keep their codes, with a "?" that says how to import them.
#include "dect2/common/incognito.h"
#include "app.h"
#include "../adsb/adsb_map.h"
#include "../ui/kit/kit.h"
#include "tmc_event_texts.h"
#include "../ui/theme.h"
#include "../ui/typography.h"
#include "../ui/ui_common.h"
#include "dect2/common/u8file.h"
#include "dect2/fm/tmc_db.h"
#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <string>
#include <vector>

namespace {
namespace td = dect2::tmcdb;
td::Database gDb;
td::Log gLog;
bool gInit = false;
std::string gMsg, gLang = "auto";
bool gWin = false;   // #838: the traffic window is open
uint64_t gSeq = 0;

// ---- the map beside the messages (#1104)
struct MapState {
    adsbmap::View view;
    bool fit = true, loaded = false, stretches = true, scrollTo = false;
    unsigned show = (1u << td::kCategories) - 1;   // the groups drawn, one bit each
    float listW = 0;                               // 0 = half the window
    std::string sel;                               // the message chosen on the map or in the list
} gMap;

const char* const kCatName[td::kCategories] = {N_("Closed"), N_("Accident"), N_("Lane closed"), N_("Slow traffic"), N_("Roadworks"), N_("Other")};
const unsigned kCatRgb[td::kCategories] = {0xE5484D, 0xD6409F, 0xF2994A, 0xE8C547, 0xF08C00, 0x8AA4B8};

std::string keyOf(const TmcMessage& m) { return std::to_string(m.event) + "/" + std::to_string(m.location) + (m.negative ? "-" : "+"); }

std::string tmcFolder() { return plat::dataDir() + "/tmc"; }

void reload() {
    gDb.clear();
    std::error_code ec;
    if (!std::filesystem::is_directory(dect2::u8file(tmcFolder()), ec)) return;
    td::loadFolder(gDb, tmcFolder());
}

void init() {
    if (gInit) return;
    gInit = true;
    plat::Prefs& p = plat::prefs();
    gLang = p.getS("tmcLang", "auto");
    gLog.setPath(p.getS("tmcLogPath", ""));
    gLog.setEnabled(p.getB("tmcLogOn", true));   // on by default: it writes once a path is set
    reload();
}

// Checks the file is a TMC list or table, then copies it into the settings folder and reads the folder again
bool importFile(const std::string& src, std::string& msg) {
    td::Database probe;
    const td::ImportReport r = probe.importFile(src);
    if (!r.ok) { msg = r.message; return false; }
    std::error_code ec;
    const std::filesystem::path dir = dect2::u8file(tmcFolder());
    std::filesystem::create_directories(dir, ec);
    const std::filesystem::path from = dect2::u8file(src);
    std::filesystem::path name = from.filename();
    std::string ext = name.extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) { return (char)std::tolower(c); });
    if (ext != ".csv" && ext != ".txt" && ext != ".dat" && ext != ".tsv") name += ".csv";   // the folder loader reads these
    dect2::saveCopyFile(from, dir / name, std::filesystem::copy_options::overwrite_existing, ec);
    if (ec) { msg = std::string(tr("Could not copy the file into the settings folder")) + ": " + ec.message(); return false; }
    reload();
    msg = r.message;
    return true;
}

void importFolder(const std::string& src, std::string& msg) {
    std::error_code ec;
    int ok = 0, bad = 0;
    for (const auto& e : std::filesystem::directory_iterator(dect2::u8file(src), ec)) {
        if (!e.is_regular_file(ec)) continue;
        const std::u8string u = e.path().u8string();
        std::string m;
        if (importFile(std::string(u.begin(), u.end()), m)) ok++; else bad++;
    }
    char b[160];
    snprintf(b, sizeof b, tr("%d files imported, %d skipped (not TMC lists or tables)."), ok, bad);
    msg = b;
}

void hint() {
    if (!ImGui::IsItemHovered()) return;
    ImGui::BeginTooltip();
    ImGui::PushTextWrapPos(ImGui::GetFontSize() * 30);
    ImGui::TextUnformatted(tr("The event text or the location is not in your TMC files. Location tables are national data and are not included: "
                              "get your country's event list and location table (CSV, or the TISA exchange files) from its TMC service, then use "
                              "\"TMC tables and log\" below, Import file or Import folder. They are kept in the settings folder."));
    ImGui::PopTextWrapPos();
    ImGui::EndTooltip();
}

// #838: "automatic" follows the language OnAir is shown in, when the event list has it (else the list's own default)
std::string evLang() {
    if (gLang != "auto") return gLang;
    const std::string ui = i18n::current();
    for (const std::string& l : gDb.languages()) if (l == ui) return ui;
    return gLang;
}

std::vector<std::string> eventsOf(const td::Plain& p) {
    std::vector<std::string> v{p.event};
    for (const auto& d : p.details) v.push_back(d);
    return v;
}

void chip(const std::string& s) {
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(6 * gUi, 1 * gUi));
    ImGui::PushStyleColor(ImGuiCol_Button, pal::accent(0.35f));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, pal::accent(0.35f));
    ImGui::PushStyleColor(ImGuiCol_ButtonActive, pal::accent(0.35f));
    ImGui::SmallButton(s.c_str());
    ImGui::PopStyleColor(3);
    ImGui::PopStyleVar();
}

// one labelled field; an empty value leaves no line
void field(const char* label, const std::string& v, float labelW) {
    if (v.empty()) return;
    ImGui::TextDisabled("%s", tr(label));
    ImGui::SameLine(labelW);
    ImGui::PushTextWrapPos(0);
    ImGui::TextUnformatted(tr(v.c_str()));
    ImGui::PopTextWrapPos();
}

td::Station stationOf(const App& a) {
    const FmTelemetry& fm = a.rx.fm;
    td::Station st;
    st.freqMhz = a.freqMhz; st.pi = fm.piCode; st.ps = fm.psName; st.ltn = fm.tmc.ltn; st.sid = fm.tmc.sid;
    return st;
}
} // namespace

// Every frame in FM: the log takes the messages that are new (once per telemetry update)
void fmTmcTick(App& a) {
    init();
    const FmTelemetry& fm = a.rx.fm;
    if (!fm.tmc.seen || fm.seq == gSeq || !gLog.enabled()) return;
    gSeq = fm.seq;
    gLog.update(fm.tmcMessages, stationOf(a), &gDb, evLang());
}

// A busy service has hundreds of messages: one that is out of view leaves the room it took when it was last drawn. Call at its top, rowDrawn at its end
static bool rowOutOfView(float* h) {
    if (*h <= 0 || ImGui::IsRectVisible(ImVec2(1, *h))) return false;
    ImGui::Dummy(ImVec2(1, *h));
    return true;
}
static void rowDrawn(float* h, float top) { *h = ImGui::GetCursorPosY() - top - ImGui::GetStyle().ItemSpacing.y; }

void fmTmcPanel(App& a) {
    init();
    fmTmcTick(a);
    const FmTelemetry& fm = a.rx.fm;
    const bool haveDb = gDb.hasEvents() || gDb.hasLocations();
    ImGui::PushTextWrapPos(0);
    if (gDb.hasLocations())
        ImGui::TextDisabled(tr("Table %d%s. Locations from your table (%zu)."), fm.tmc.ltn, fm.tmc.mode == 1 ? tr(", enhanced mode") : "", gDb.locationCount());
    else {
        ImGui::TextDisabled(tr("Table %d%s. Locations are shown as codes: import your country's location table."), fm.tmc.ltn, fm.tmc.mode == 1 ? tr(", enhanced mode") : "");
        ImGui::SameLine(); ImGui::TextDisabled("(?)"); hint();
    }
    if (gDb.tableNumber() >= 0 && fm.tmc.ltn >= 0 && gDb.tableNumber() != fm.tmc.ltn)
        ImGui::TextColored(ImVec4(1.f, 0.75f, 0.3f, 1.f), tr("Your location table is number %d, the station uses table %d: the names may be wrong."), gDb.tableNumber(), fm.tmc.ltn);
    if (ImGui::Button(tr("Open the traffic window"))) gWin = true;
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Every message full size: time, events, road, from, to, direction and the places on the way"));
    ImGui::PopTextWrapPos();
    ImGui::BeginChild("##fmtmc", ImVec2(0, 170 * gUi), ImGuiChildFlags_Borders);
    if (fm.tmcMessages.empty()) ImGui::TextDisabled("%s", tr("No messages yet."));
    const double now = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
    for (size_t i = 0; i < fm.tmcMessages.size(); i++) {
        const TmcMessage& m = fm.tmcMessages[i];
        ImGui::PushID((int)i);
        float* h = ImGui::GetStateStorage()->GetFloatRef(ImGui::GetID("h"));
        const float top = ImGui::GetCursorPosY();
        if (rowOutOfView(h)) { ImGui::PopID(); continue; }
        const td::Plain p = td::describe(m, haveDb ? &gDb : nullptr, evLang());
        ImGui::PushTextWrapPos(0);
        ImGui::TextUnformatted(tr(p.event.c_str()));
        if (!p.eventKnown) { ImGui::SameLine(); ImGui::TextDisabled("(?)"); hint(); }
        for (const auto& s : p.details) ImGui::TextDisabled("  + %s", tr(s.c_str()));
        std::string where = p.road.empty() ? p.location : p.road + ", " + p.location;
        where += ", " + p.direction;
        ImGui::Text("%s", where.c_str());
        if (!p.locationKnown) { ImGui::SameLine(); ImGui::TextDisabled("(?)"); hint(); }
        std::string more;
        if (!p.extent.empty()) more = p.extent;
        if (!p.duration.empty()) more += (more.empty() ? "" : ", ") + p.duration;
        if (!p.diversion.empty()) more += (more.empty() ? "" : ", ") + std::string(tr("diversion advised"));
        if (!more.empty()) ImGui::TextDisabled("%s", tr(more.c_str()));
        char raw[96];
        snprintf(raw, sizeof raw, "event %d, location %d%s", m.event, m.location, m.negative ? ", negative" : "");
        ImGui::TextDisabled(tr("%s; received %d min ago, expires in %d min"), raw, (int)std::max(0.0, (now - m.received) / 60), (int)std::max(0.0, (m.expires - now) / 60));
        ImGui::PopTextWrapPos();
        ImGui::Separator();
        rowDrawn(h, top);
        ImGui::PopID();
    }
    ImGui::EndChild();
    if (typo::collapsingHeader(tr("TMC tables and log"))) {   // the manual part
        ImGui::PushTextWrapPos(0);
        ImGui::TextDisabled(tr("Your files: %zu events, %zu locations (in %s)."), gDb.eventCount(), gDb.locationCount(), tmcFolder().c_str());
        if (ImGui::Button(tr("Import file..."))) { const std::string f = plat::openFileDialog(); if (!f.empty()) importFile(f, gMsg); }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("An event list or a location table (CSV with ; , or tab, or a TISA .DAT file); the columns are found on their own"));
        ImGui::SameLine();
        if (ImGui::Button(tr("Import folder..."))) { const std::string f = plat::openFolderDialog(); if (!f.empty()) importFolder(f, gMsg); }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Every list and table in a folder, such as the TISA exchange files (POINTS, ROADS, SEGMENTS, NAMES, OFFSETS ...)"));
        ImGui::SameLine();
        if (ImGui::Button(tr("Remove all"))) {
            std::error_code ec;
            dect2::saveRemoveAll(dect2::u8file(tmcFolder()), ec);
            reload();
            gMsg = tr("The TMC files were removed from the settings folder.");
        }
        if (!gMsg.empty()) ImGui::TextDisabled("%s", tr(gMsg.c_str()));
        const std::vector<std::string> langs = gDb.languages();
        if (!langs.empty()) {
            ImGui::SetNextItemWidth(120 * gUi);
            if (ImGui::BeginCombo(tr("Event language"), gLang == "auto" ? tr("automatic") : gLang.c_str())) {
                if (ImGui::Selectable(tr("automatic"), gLang == "auto")) { gLang = "auto"; plat::prefs().setS("tmcLang", gLang); }
                for (const std::string& l : langs) if (ImGui::Selectable(l.c_str(), gLang == l)) { gLang = l; plat::prefs().setS("tmcLang", gLang); }
                ImGui::EndCombo();
            }
        }
        bool on = gLog.on();
        if (ImGui::Checkbox(tr("Write a log (CSV and text)"), &on)) { gLog.setEnabled(on); plat::prefs().setB("tmcLogOn", on); }
        ImGui::SameLine();
        if (ImGui::Button(tr("Log file..."))) {
            std::string f = plat::saveFileDialog("tmc-log.csv");
            if (!f.empty()) {
                for (const char* ext : {".csv", ".txt", ".CSV", ".TXT"}) if (f.size() > 4 && f.compare(f.size() - 4, 4, ext) == 0) { f.resize(f.size() - 4); break; }
                gLog.setPath(f); gLog.setEnabled(true); gSeq = 0;
                plat::prefs().setS("tmcLogPath", f); plat::prefs().setB("tmcLogOn", true);
            }
        }
        if (gLog.path().empty()) ImGui::TextDisabled("%s", tr("No log file set: choose one and every new message is written to it."));
        else ImGui::TextDisabled(tr("Logging to %s.csv and .txt"), gLog.path().c_str());
        if (!gLog.lastError().empty()) ImGui::TextColored(ImVec4(1.f, 0.5f, 0.4f, 1.f), "%s", gLog.lastError().c_str());
        ImGui::PopTextWrapPos();
    }
}

namespace {
struct Drawn { size_t i; int cat; std::vector<td::Place> way; };

void mapFit(const std::vector<Drawn>& v, float w, float h) {
    double la0 = 90, la1 = -90, lo0 = 180, lo1 = -180;
    for (const Drawn& d : v) for (const td::Place& p : d.way) { la0 = std::min(la0, p.lat); la1 = std::max(la1, p.lat); lo0 = std::min(lo0, p.lon); lo1 = std::max(lo1, p.lon); }
    if (la0 > la1) return;
    gMap.view.lat = (la0 + la1) / 2; gMap.view.lon = (lo0 + lo1) / 2;
    const double k = std::max(0.2, std::cos(gMap.view.lat * M_PI / 180));
    const double needW = std::max(0.02, lo1 - lo0) / std::max(50.f, w), needH = std::max(0.02, la1 - la0) / k / std::max(50.f, h);   // degrees of longitude per point
    gMap.view.zoom = std::clamp((int)std::floor(std::log2(0.8 * 360.0 / 256.0 / std::max(needW, needH))), adsbmap::kMinZoom, 14);
}

float toSegment(ImVec2 p, ImVec2 a, ImVec2 b) {
    const float dx = b.x - a.x, dy = b.y - a.y, l2 = dx * dx + dy * dy;
    const float t = l2 > 0 ? std::clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / l2, 0.f, 1.f) : 0.f;
    return std::hypot(p.x - a.x - t * dx, p.y - a.y - t * dy);
}

void mapView(const std::vector<TmcMessage>& msgs, ImVec2 size) {
    std::vector<Drawn> v;
    for (size_t i = 0; i < msgs.size(); i++) {
        const int c = (int)td::categoryOf(msgs[i]);
        if (!(gMap.show >> c & 1)) continue;
        std::vector<td::Place> w = td::stretchOf(msgs[i], gDb);
        if (!w.empty()) v.push_back({i, c, std::move(w)});
    }
    if (!gMap.loaded) {
        gMap.loaded = true;
        gMap.stretches = plat::prefs().getB("tmcMapLines", true);
        if (receiverLocationSet()) receiverLocation(gMap.view.lat, gMap.view.lon);
        gMap.view.zoom = 8;
    }
    if (gMap.fit) mapFit(v, size.x, size.y);
    const ImVec2 p0 = ImGui::GetCursorScreenPos();
    const adsbmap::View was = gMap.view;
    const bool over = adsbmap::draw(gMap.view, size);
    if (gMap.view.lat != was.lat || gMap.view.lon != was.lon || gMap.view.zoom != was.zoom) gMap.fit = false;
    ImVec2 at;
    const bool click = adsbmap::clickedAt(at);
    const ImVec2 mouse = ImGui::GetIO().MousePos;
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->PushClipRect(p0, ImVec2(p0.x + size.x, p0.y + size.y), true);
    const Drawn* under = nullptr;
    float best = 9 * gUi;
    const ImU32 edge = adsbmap::tint(adsbmap::panelColour(), 220);
    std::vector<ImVec2> line;
    for (int pass = 0; pass < 2; pass++) for (const Drawn& d : v) {   // the stretches under the markers
        const bool sel = keyOf(msgs[d.i]) == gMap.sel;
        const ImU32 col = adsbmap::tint(adsbmap::legible(kCatRgb[d.cat]), 255);
        line.clear();
        for (const td::Place& p : d.way) line.push_back(adsbmap::project(p.lat, p.lon));
        if (pass == 0) {
            if (!gMap.stretches || line.size() < 2) continue;
            dl->AddPolyline(line.data(), (int)line.size(), edge, ImDrawFlags_None, (sel ? 8.f : 6.f) * gUi);
            dl->AddPolyline(line.data(), (int)line.size(), col, ImDrawFlags_None, (sel ? 5.f : 3.f) * gUi);
        } else {
            dl->AddCircleFilled(line[0], (sel ? 7.f : 5.f) * gUi, col);
            dl->AddCircle(line[0], (sel ? 7.f : 5.f) * gUi, sel ? adsbmap::tint(adsbmap::overlayText(), 255) : edge, 0, (sel ? 2.f : 1.f) * gUi);
        }
        if (!over) continue;
        float dist = std::hypot(mouse.x - line[0].x, mouse.y - line[0].y);
        if (gMap.stretches) for (size_t k = 1; k < line.size(); k++) dist = std::min(dist, toSegment(mouse, line[k - 1], line[k]) + 2 * gUi);   // a marker wins over a line beside it
        if (dist < best) { best = dist; under = &d; }
    }
    dl->PopClipRect();
    if (under) {
        const TmcMessage& m = msgs[under->i];
        const td::Plain p = td::describe(m, &gDb, evLang());
        ImGui::BeginTooltip();
        ImGui::PushTextWrapPos(320 * gUi);
        ImGui::TextUnformatted(tr(p.event.c_str()));
        for (const auto& d : p.details) ImGui::TextUnformatted(tr(d.c_str()));
        ImGui::TextDisabled("%s%s%s", p.road.c_str(), p.road.empty() ? "" : ", ", p.location.c_str());
        ImGui::TextDisabled("%s", p.direction.c_str());
        if (!p.extent.empty()) ImGui::TextDisabled("%s", p.extent.c_str());
        const double now = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
        ImGui::TextDisabled(tr("received %d min ago"), (int)std::max(0.0, (now - m.received) / 60));
        ImGui::PopTextWrapPos();
        ImGui::EndTooltip();
    }
    if (click) { gMap.sel = under ? keyOf(msgs[under->i]) : std::string(); gMap.scrollTo = under != nullptr; }
    ImGui::SetCursorScreenPos(ImVec2(p0.x + 8 * gUi, p0.y + 8 * gUi));
    mapCornerButtons(gMap.view, gMap.fit, "never the messages or your position");
    ImGui::SetCursorScreenPos(ImVec2(p0.x + 8 * gUi, p0.y + size.y - ImGui::GetTextLineHeight() - 6 * gUi));
    adsbmap::legend(size.x, tr("%d of %d messages on the map"), (int)v.size(), (int)msgs.size());
    ImGui::SetCursorScreenPos(ImVec2(p0.x, p0.y + size.y));
    ImGui::Dummy(ImVec2(0, 0));
}

// which groups the map shows, each with its colour, and the stretches
void mapFilter() {
    for (int c = 0; c < td::kCategories; c++) {
        const unsigned rgb = kCatRgb[c];
        ImGui::PushStyleColor(ImGuiCol_CheckMark, adsbmap::tint(rgb, 255));
        ImGui::PushStyleColor(ImGuiCol_Border, adsbmap::tint(rgb, 255));
        bool on = gMap.show >> c & 1;
        if (c) flowNext(10 * gUi);
        if (ImGui::Checkbox(tr(kCatName[c]), &on)) gMap.show ^= 1u << c;
        ImGui::PopStyleColor(2);
    }
    flowNext(10 * gUi);
    if (ImGui::Checkbox(tr("Affected stretch"), &gMap.stretches)) plat::prefs().setB("tmcMapLines", gMap.stretches);
    flowEnd();
}

// dev: DECT2_TMCDEMO=1 opens the window with a made-up road and five messages (tools/ui_shots.sh); no station and no table needed
const FmTelemetry* demoMessages() {
    static const bool on = getenv("DECT2_TMCDEMO") != nullptr;
    if (!on) return nullptr;
    static FmTelemetry t;
    if (t.tmc.seen) return &t;
    init();   // reads the user's own files first: it empties the tables
    t.tmc.seen = true; t.tmc.ltn = 1;
    std::string lcl = "LOCATION CODE;TYPE;SUBTYPE;ROAD_NUMBER;FIRST_NAME;NEGATIVE_OFFSET;POSITIVE_OFFSET;LATITUDE;LONGITUDE\n";
    for (int i = 0; i < 12; i++) {
        char b[160];
        snprintf(b, sizeof b, "%d;P1;3;A 1;Junction %d;%s;%s;%.4f;%.4f\n", 100 + i, i + 1, i ? std::to_string(99 + i).c_str() : "", i < 11 ? std::to_string(101 + i).c_str() : "", 48.0 + 0.07 * i, 11.0 + 0.11 * i + 0.05 * std::sin(i * 1.3));
        lcl += b;
    }
    gDb.importText(lcl, "demo.csv");
    const double now = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
    const int ev[5][3] = {{701, 103, 2}, {401, 106, 1}, {108, 110, 3}, {201, 100, 0}, {500, 107, 0}};
    for (const auto& e : ev) {
        TmcMessage m;
        m.event = e[0]; m.text = TmcDecoder::eventText(e[0]); m.location = e[1]; m.extent = e[2]; m.received = now - 60.0 * e[2] - 90; m.lastSeen = now; m.expires = now + 1800;
        t.tmcMessages.push_back(m);
    }
    gWin = true;
    return &t;
}
}   // namespace

// #838: the messages full size, one card each, in the order of the TMC log: time (UTC), events, road, from, to, direction, the route
void fmTmcWindow(App& a) {
    const FmTelemetry* demo = demoMessages();
    if (!gWin) return;
    init();
    const FmTelemetry& fm = demo ? *demo : a.rx.fm;
    firstWindowSize((gDb.hasPositions() ? 980 : 640) * gUi, 560 * gUi);
    char title[96];
    snprintf(title, sizeof title, "%s (%zu)###fmtmcwin", tr("Traffic messages (TMC)"), fm.tmcMessages.size());
    if (!ImGui::Begin(title, &gWin)) { ImGui::End(); return; }
    const bool haveDb = gDb.hasEvents() || gDb.hasLocations();
    if (!fm.tmc.seen) ImGui::TextDisabled("%s", tr("No TMC on this station (or FM is not running)."));
    else if (fm.tmcMessages.empty()) ImGui::TextDisabled("%s", tr("No messages yet."));
    if (!gDb.hasLocations()) { ImGui::TextDisabled("%s", tr("Places are shown as codes: import your country's location table in the TMC panel.")); ImGui::SameLine(); ImGui::TextDisabled("(?)"); hint(); }
    const bool map = gDb.hasPositions();
    if (gDb.hasLocations() && !map) ImGui::TextDisabled("%s", tr("Your location table has no coordinates, so there is no map."));
    if (map) {
        mapFilter();
        const ImVec2 room = ImGui::GetContentRegionAvail();
        const bool beside = room.x > 620 * gUi;
        if (beside) {
            float w = gMap.listW > 0 ? gMap.listW : room.x * 0.45f;
            w = std::clamp(w, 240 * gUi, std::max(240 * gUi, room.x - 260 * gUi));
            ImGui::BeginGroup();   // one item: the list goes beside the map, not after the last line drawn on it
            mapView(fm.tmcMessages, ImVec2(room.x - w - 8 * gUi, std::max(120.f, room.y)));
            ImGui::EndGroup();
            ImGui::SameLine(0, 0);
            ImGui::InvisibleButton("##tmcsplit", ImVec2(8 * gUi, std::max(120.f, room.y)));
            if (ImGui::IsItemHovered() || ImGui::IsItemActive()) ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
            if (ImGui::IsItemActive()) gMap.listW = w - ImGui::GetIO().MouseDelta.x;
            ImGui::SameLine(0, 0);
        } else mapView(fm.tmcMessages, ImVec2(room.x, std::max(120.f, room.y * 0.45f)));
        ImGui::BeginChild("##tmclist", ImVec2(0, 0));
    }
    const float lw = ImGui::CalcTextSize(tr("Direction")).x + 16 * gUi;
    const double now = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
    std::vector<size_t> order(fm.tmcMessages.size());
    for (size_t i = 0; i < order.size(); i++) order[i] = i;
    std::sort(order.begin(), order.end(), [&](size_t x, size_t y) { return fm.tmcMessages[x].received > fm.tmcMessages[y].received; });   // newest first
    for (size_t k : order) {
        const TmcMessage& m = fm.tmcMessages[k];
        ImGui::PushID((int)k);
        const std::string key = map ? keyOf(m) : std::string();
        const bool sel = map && key == gMap.sel;
        float* h = ImGui::GetStateStorage()->GetFloatRef(ImGui::GetID("h"));
        const float top = ImGui::GetCursorPosY();
        if (!(sel && gMap.scrollTo) && rowOutOfView(h)) { ImGui::PopID(); continue; }
        const td::Plain p = td::describe(m, haveDb ? &gDb : nullptr, evLang());
        if (sel) ImGui::PushStyleColor(ImGuiCol_Border, pal::accent(1.f));
        ImGui::BeginChild("##card", ImVec2(0, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
        if (sel) ImGui::PopStyleColor();
        char when[48];
        const time_t tt = (time_t)m.received;
        struct tm g {};
#ifdef _WIN32
        gmtime_s(&g, &tt);
#else
        gmtime_r(&tt, &g);
#endif
        strftime(when, sizeof when, "%Y-%m-%d %H:%M:%S UTC", &g);
        ImGui::TextDisabled("%s", tr(when));
        ImGui::SameLine();
        ImGui::TextDisabled(tr("(expires in %d min)"), (int)std::max(0.0, (m.expires - now) / 60));
        for (size_t i = 0; const auto& e : eventsOf(p)) { if (i++) ImGui::SameLine(); chip(tr(e.c_str())); }
        if (!p.eventKnown) { ImGui::SameLine(); ImGui::TextDisabled("(?)"); hint(); }
        field(tr("Road"), p.road, lw);
        field(tr("From"), p.from.empty() ? (p.extent.empty() ? std::string() : p.extent) : p.from, lw);
        field(tr("To"), p.to.empty() ? p.location : p.to, lw);
        field(tr("Direction"), p.direction, lw);
        field(tr("Duration"), p.duration, lw);
        if (p.route.size() > 2) {
            std::string r;
            for (const auto& x : p.route) r += (r.empty() ? "" : "  >  ") + x;
            field(tr("Route"), r, lw);
        }
        ImGui::TextDisabled(tr("event %d, location %d, %s, extent %d"), m.event, m.location, m.negative ? "negative" : "positive", m.extent);
        ImGui::EndChild();
        if (sel && gMap.scrollTo) { ImGui::SetScrollHereY(0.3f); gMap.scrollTo = false; }
        if (map && ImGui::IsItemClicked()) {   // the map shows the place of the message that was clicked
            gMap.sel = key;
            const std::vector<td::Place> w = td::stretchOf(m, gDb);
            if (!w.empty()) { gMap.fit = false; mapFit({{k, 0, w}}, 500 * gUi, 400 * gUi); gMap.view.zoom = std::min(gMap.view.zoom, 11); }
        }
        rowDrawn(h, top);
        ImGui::PopID();
    }
    if (map) ImGui::EndChild();
    ImGui::End();
}
