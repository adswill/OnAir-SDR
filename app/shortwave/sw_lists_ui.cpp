// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The "Get shortwave schedules" button and what goes with it, shared by the Frequencies window and the shortwave station card.
#include "dect2/common/incognito.h"
#include "app.h"
#include "sw_lists.h"
#include "../ui/ui_common.h"
#include "dect2/engine/updater.h"

namespace swlists {

void ensureLoaded() { static bool done = false; if (!done) { done = true; store().init(plat::dataDir()); } }

void panel() {
    ensureLoaded();
    Store& st = store();
    static int pick = -1;
    if (pick < 0) pick = (int)plat::prefs().getI("swSchedPick", 7) & 7;
    const bool busy = st.busy();
    ImGui::PushID("swlists");
    ImGui::BeginDisabled(busy || !pick);
    if (ImGui::Button(tr("Get shortwave schedules"))) st.get((unsigned)pick);
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) wrapTooltip(380 * gUi, tr("Downloads the ticked schedules from their publishers. Nothing is downloaded before you click."));
    for (int i = 0; i < kLists; i++) {
        flowNext();
        bool on = pick >> i & 1;
        ImGui::BeginDisabled(busy);
        if (ImGui::Checkbox(dect2::swListName((dect2::SwList)i), &on)) { pick ^= 1 << i; plat::prefs().setI("swSchedPick", pick); }
        ImGui::EndDisabled();
    }
    flowEnd();
    if (busy) {
        const int w = st.working();
        if (w >= 0) ImGui::TextDisabled("%s %s...", tr("Downloading"), dect2::swListName((dect2::SwList)w));
        else ImGui::TextDisabled("%s", tr("Reading the saved schedules..."));
    }
    const auto snap = st.snapshot();
    const std::string season = currentSeason();
    bool old = false;
    ImGui::PushTextWrapPos(0);
    for (int i = 0; i < kLists; i++) {
        const auto l = (dect2::SwList)i;
        std::string detail;
        const Err e = st.error(i, &detail);
        if (e == Err::Download) ImGui::TextColored(pal::warnAmber(), "%s: %s (%s)", dect2::swListName(l), tr("the download failed"), detail.c_str());
        else if (e == Err::NoLink) ImGui::TextColored(pal::warnAmber(), "%s: %s", dect2::swListName(l), tr("the publisher has no file for this season yet"));
        else if (e == Err::NoEntries) ImGui::TextColored(pal::warnAmber(), "%s: %s", dect2::swListName(l), tr("the downloaded file has no schedule in it"));
        else if (e == Err::Save) ImGui::TextColored(pal::warnAmber(), "%s: %s", dect2::swListName(l), tr("downloaded, but it could not be saved"));
        const auto& x = snap->list[i];
        if (!x) continue;
        old |= x->season != season;
        ImGui::TextDisabled("%s: %zu %s, %s %s", dect2::swListName(l), x->entries.size(), tr("entries"), tr("downloaded"), x->downloaded.c_str());
        if (!x->fileDate.empty()) { ImGui::SameLine(); ImGui::TextDisabled("(%s %s)", tr("list dated"), x->fileDate.c_str()); }
    }
    ImGui::PopTextWrapPos();
    // who publishes what, with the address
    for (int i = 0; i < kLists; i++) {
        const auto l = (dect2::SwList)i;
        if (!(pick >> i & 1) && !snap->list[i]) continue;
        ImGui::PushID(i);
        ImGui::TextDisabled("%s", dect2::swListCredit(l));
        flowNext();
        if (ImGui::SmallButton(website(l))) dect2::openUrl(website(l));
        flowEnd();
        ImGui::PopID();
    }
    if (old && !busy) ImGui::TextDisabled("%s", tr("A new broadcast season has started: get the schedules again."));
    ImGui::PopID();
}

} // namespace swlists
