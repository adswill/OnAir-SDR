// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// GUI half of the results export (dialog + button); the pure half is results_export.cpp.
#include "../ui/incognito_ui.h"
#include "dect2/common/incognito.h"
#include "results_export.h"
#include "../app.h"
#include "dect2/common/diag.h"
#include "../ui/icons.h"
#include "../ui/table_widths.h"
#include "../clips/clips.h"
#include <ctime>
#include <fstream>
#include "dect2/common/u8file.h"
#include "../ext/extension.h"

namespace resexp {

static const double kStart = (double)std::time(nullptr);   // when OnAir started: the "since start" cut

bool saveButton(const TableFn& table, const char* kind, std::string& note, const char* id, bool localize) {
    static int fmt = 0, scope = 1;   // Fmt order below; scope 0 = since start, 1 = all
    static const Fmt order[] = {Fmt::Csv, Fmt::Json, Fmt::Adif, Fmt::Kml, Fmt::Gpx, Fmt::GeoJson};
    const double t0 = (double)std::time(nullptr);
    if (clips::tableLog().due(kind, t0)) clips::tableLog().observe(kind, table(), t0);   // radio clips: remembers what the table showed (rate limited inside)
    ImGui::PushID(id);
    noSaveBegin();
    bool hit = iconFlat(Ic::Save, localize ? tr("Save results: CSV, JSON, ADIF logbook (ham modes), KML, GPX or GeoJSON (anything with positions)") : "Save results: CSV, JSON, ADIF logbook (ham modes), KML, GPX or GeoJSON (anything with positions)");
    const char* saveLabel = localize ? tr("Save results...") : "Save results...";
    sameLineIf(ImGui::CalcTextSize(saveLabel).x + 12 * gUi, -1.f);   // wraps in a narrow pane 
    if (ImGui::SmallButton(saveLabel)) hit = true;
    noSaveEnd();
    sameLineIf(90 * gUi, -1.f);
    ImGui::SetNextItemWidth(90 * gUi);
    ImGui::Combo("##fmt", &fmt, "CSV\0JSON\0ADIF\0KML\0GPX\0GeoJSON\0");
    sameLineIf(110 * gUi, -1.f);
    ImGui::SetNextItemWidth(110 * gUi);
    {
        const char* scopes[] = {tr("Since start"), tr("All")};
        ImGui::Combo("##scope", &scope, scopes, IM_ARRAYSIZE(scopes));
    }
    ImGui::PopID();
    if (!hit) return false;
    const Fmt f = order[fmt];
    Table w = table();
    const double now = (double)std::time(nullptr);
    w.epoch.resize(w.rows.size(), 0);
    for (double& e : w.epoch) if (e <= 0) e = now;   // a live snapshot: seen now
    if (scope == 0) w = since(w, kStart);
    const std::string nm = std::string(f == Fmt::Adif ? "log-" : "scan-") + kind + "-" + stamp() + fmtExt(f);
    const std::string path = saveFileDialog(nm.c_str());
    if (path.empty()) return true;
    const Fmt pf = fmtFromPath(path);
    const bool typed = path.size() >= 4 && path.rfind('.') != std::string::npos && path.size() - path.rfind('.') <= 5;
    dect2::SaveStream o(dect2::u8file(path), std::ios::binary);
    o << render(w, typed ? pf : f);
    o.flush();
    if (o) ext::exportWritten(path, kind);
    note = o ? std::string(localize ? tr("saved ") : "saved ") + path : std::string(localize ? tr("could not write ") : "could not write ") + path;
    return true;
}

void tableMenuTick(const std::string& mode, bool menu) {
    tablew::setSaveLabel(menu ? tr("Save this table...") : nullptr);
    tablew::Read r;
    if (!tablew::takeRead(r)) return;
    Table t; t.cols = std::move(r.cols); t.rows = std::move(r.rows);
    const std::string path = saveFileDialog(("onair-" + mode + "-" + stamp() + ".csv").c_str());
    if (path.empty()) return;
    dect2::SaveStream o(dect2::u8file(path), std::ios::binary);
    o << render(t, fmtFromPath(path));
    o.flush();
    if (o) ext::exportWritten(path, "table");
    else DIAG_ERROR(417093, "The table could not be written to %s (the disk may be full or the folder read-only).", path.c_str());
}

}  // namespace resexp
