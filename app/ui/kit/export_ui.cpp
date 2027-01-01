// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// GUI half of the shared export row (see export.h).
#include "export.h"
#include "../../app.h"

namespace kit {

void exportBar(const resexp::TableFn& table, const char* kind, std::string& note, const char* id) {
    ImGui::PushID(id);
    resexp::saveButton(table, kind, note, "sv");
    sameLineIf(ImGui::CalcTextSize(tr("Copy CSV")).x + 12 * gUi, -1.f);
    if (ImGui::SmallButton(tr("Copy CSV"))) {
        const resexp::Table t = table();
        ImGui::SetClipboardText(clipboardCsv(t).c_str());
        note = std::string(tr("copied")) + " " + std::to_string(t.rows.size()) + " " + tr("rows");
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", hasPositions(table()) ? tr("Copy the table as CSV to the clipboard (positions included)") : tr("Copy the table as CSV to the clipboard"));
    if (!note.empty()) { ImGui::SameLine(); ImGui::TextDisabled("%s", tr(note.c_str())); }
    ImGui::PopID();
}

}  // namespace kit

#include "../../state/recdir.h"
namespace kit {
void folderButton(const char* id, const std::string& dir) {
    ImGui::PushID(id);
    if (ImGui::SmallButton(tr("Open recordings folder"))) revealFolder(dir);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s\n%s", dir.c_str(), tr("Where recordings are saved. Change it in Settings > Files."));
    ImGui::PopID();
}
void recordingsButton(const char* id, const char* sub) {
    ImGui::PushID(id);
    const std::string dir = sub ? recordingsSub(sub) : recordingsDir();
    if (ImGui::SmallButton(tr("Open recordings folder"))) revealFolder(dir);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s\n%s", dir.c_str(), tr("Where recordings are saved. Change it in Settings > Files."));
    ImGui::PopID();
}
}  // namespace kit
