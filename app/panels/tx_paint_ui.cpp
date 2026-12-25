// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// RF painting in the transmit panel (the whole of "What to send" of the mode "paint"): a strip that says in a few words what the
// picture is made for (the kind of transmitter, the band, the time, the level), each word opening its own settings; under it the picture
// editor (tx_paint_editor_ui.cpp, with a canvas as wide as a receiver can tell columns apart). The waterfall a receiver will show is
// worked out here for the preview beside the panel. The signal is made by core/src/tx/tx_paint.cpp.
#include "../ui/kit/kit.h"
#include "../ui/typography.h"
#include "../app.h"
#include "../i18n/i18n.h"
#include "../platform/platform.h"
#include "tx_state.h"
#include "dect2/common/incognito.h"
#include "dect2/tx/tx_paint.h"
#include "dect2/automation/json_mini.h"
#include <fstream>
#include <sstream>
#include <algorithm>
#include <cmath>
#include <cctype>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace txui {
namespace {

using namespace dect2;

struct PaintUi {
    bool inited = false;
    int profile = 0;                  // index into paintProfiles()
    int rows = 150;                   // the picture's rows
    std::string shownKey;             // the picture and settings the waterfall was made of
    PaintInfo info;
    bool planOk = false;
    PaintImage wfImg;                 // the same as brightness, row 0 the first line received
    double lowHz = 0, highHz = 0, pauseSec = 0;   // of the waterfall shown: its edges and the silence between two pictures
    std::string planErr;
    std::string saved, saveErr;
    std::string projNote;
    bool projBad = false;
};
PaintUi& U() { static PaintUi u; return u; }

double pv(const TxUi& s, const char* k, double def) { const auto it = s.pv.find(k); return it == s.pv.end() ? def : it->second; }

PaintSettings settingsOf(const TxUi& s, const PaintProfile& p) {
    PaintSettings x;
    x.kind = p.kind;
    x.lowHz = pv(s, "paint.lowKhz", 0.5) * 1e3;
    x.highHz = pv(s, "paint.highKhz", 2.7) * 1e3;
    x.rowSec = pv(s, "paint.rowMs", 100) * 1e-3;
    x.bottomFirst = pv(s, "paint.order", 0) < 0.5;
    x.mirror = pv(s, "paint.mirror", 0) > 0.5;
    x.blackWhite = pv(s, "paint.tone", 0) > 0.5;
    x.gamma = pv(s, "paint.gamma", 1);
    x.sweep = pv(s, "paint.phases", 0) > 0.5;
    x.repeats = 1;
    x.pauseSec = 0;
    x.rateHz = paintRateFor(p, x.highHz);
    return x;
}

std::string hzText(double hz) {
    char b[48];
    if (hz >= 1e6) snprintf(b, sizeof b, "%.6g MHz", hz / 1e6);
    else if (hz >= 1e3) snprintf(b, sizeof b, "%.4g kHz", hz / 1e3);
    else snprintf(b, sizeof b, "%.0f Hz", hz);
    return b;
}

// A project is everything needed to make the same signal again: the kind of transmitter, the rows, the mode's settings and the layout.
namespace J = dect2::automation::json;
const char* const kProjKeys[] = {"paint.lowKhz", "paint.highKhz", "paint.rowMs", "paint.order", "paint.tone", "paint.mirror", "paint.gamma", "paint.repeats", "paint.pauseSec", "paint.phases", "paint.levelDb"};
const double kProjDefs[] = {0.5, 2.7, 100, 0, 0, 0, 1, 1, 1, 0, 0};

bool saveProject(const TxUi& s, const PaintUi& u, const std::string& path) {
    J::Value r = J::Value::object();
    r.set("format", J::Value::string("onair-rf-painting"));
    r.set("profile", J::Value::string(paintProfiles()[(size_t)u.profile].id));
    r.set("rows", J::Value::number(u.rows));
    J::Value o = J::Value::object();
    for (size_t i = 0; i < sizeof kProjKeys / sizeof *kProjKeys; i++) o.set(kProjKeys[i], J::Value::number(pv(s, kProjKeys[i], kProjDefs[i])));
    r.set("settings", o);
    r.set("picture", J::Value::string(paintEditorJson()));
    dect2::SaveStream f(path, std::ios::binary);
    f << J::dump(r, true);
    return (bool)f;
}

bool loadProject(TxUi& s, PaintUi& u, const std::string& path, std::string& err) {
    std::ifstream f(path, std::ios::binary);
    std::stringstream ss;
    ss << f.rdbuf();
    J::Value r;
    if (!f || !J::parse(ss.str(), r, err)) { if (err.empty()) err = "the file could not be read"; return false; }
    if (r.type != J::Value::Obj || r.str("format") != "onair-rf-painting") { err = "not an RF painting project"; return false; }
    if (r.str("picture").empty()) { err = "a project of an older version: its picture cannot be read"; return false; }
    if (!paintEditorLoadJson(r.str("picture"), err)) return false;
    const auto& profs = paintProfiles();
    for (int i = 0; i < (int)profs.size(); i++) if (r.str("profile") == profs[(size_t)i].id) u.profile = i;
    u.rows = std::clamp((int)r.num("rows", u.rows), 16, 600);
    plat::prefs().setS("paintProfile", profs[(size_t)u.profile].id);
    plat::prefs().setI("paintRows", u.rows);
    if (const J::Value* o = r.get("settings"))
        for (size_t i = 0; i < sizeof kProjKeys / sizeof *kProjKeys; i++) paramsSet(s, {{kProjKeys[i], o->num(kProjKeys[i], kProjDefs[i])}});
    return true;
}

// The transmit radio chosen in the panel, as far as the picture depends on it (set by the panel before it draws the rows).
struct ChosenRadio {
    bool any = false;
    DeviceInfo::Kind kind = DeviceInfo::Synthetic;
    std::string name;
    double maxRateHz = 0;
};
ChosenRadio& chosen() { static ChosenRadio c; return c; }

// The profile that fits the transmitter the signal goes to now: -1 when it goes to no transmitter (a test, a file, the network).
int connectedProfile(const TxUi& s, std::string& name, double& maxRateHz) {
    const auto& profs = paintProfiles();
    auto idx = [&](const char* id) { for (int i = 0; i < (int)profs.size(); i++) if (!strcmp(profs[(size_t)i].id, id)) return i; return -1; };
    maxRateHz = 0;
    if (s.dryRun) return -1;
    if (s.destKind == 3) { name = tr("the sound card"); return idx("audio"); }
    const ChosenRadio& c = chosen();
    if (s.destKind != 0 || !c.any) return -1;
    name = c.name;
    maxRateHz = c.maxRateHz;
    if (c.kind == DeviceInfo::Hamlib) return idx("ssb");
    if (c.kind == DeviceInfo::HackRF) return idx("hackrf");
    std::string low = c.name;
    for (char& ch : low) ch = (char)std::tolower((unsigned char)ch);
    if (low.find("pluto") != std::string::npos) return idx("pluto");
    if (low.find("spectran") != std::string::npos) return idx("spectran");
    if (low.find("vsg") != std::string::npos) return idx("vsg");
    return idx("iq");
}

// A kind of transmitter is picked: its band, and a level that suits it (an SSB transmitter's ALC must not work, see tx_paint.h).
void useProfile(TxUi& s, PaintUi& u, int i) {
    const PaintProfile& q = paintProfiles()[(size_t)i];
    u.profile = i;
    plat::prefs().setS("paintProfile", q.id);
    paramsSet(s, {{"paint.lowKhz", q.lowHz / 1e3}, {"paint.highKhz", q.highHz / 1e3}, {"paint.rowMs", q.kind == PaintKind::Audio ? 100.0 : 20.0},
                  {"paint.levelDb", !strcmp(q.id, "ssb") ? -50.0 : 0.0}});
}

}  // namespace

const PaintImage* paintShown(double& lowHz, double& highHz, double& rowSec, double& pauseSec) {
    const PaintUi& u = U();
    if (!u.planOk || u.wfImg.w <= 0 || u.wfImg.h <= 0 || u.highHz <= u.lowHz || u.info.seconds <= 0) return nullptr;
    lowHz = u.lowHz; highHz = u.highHz; rowSec = u.info.seconds / u.wfImg.h; pauseSec = u.pauseSec;
    return &u.wfImg;
}

void paintSetRadio(const DeviceInfo* radio) {
    ChosenRadio& c = chosen();
    c.any = radio != nullptr;
    if (!radio) return;
    c.kind = radio->kind;
    c.name = txRadioLabel(*radio);
    c.maxRateHz = radio->txMaxRateHz;
}

namespace {

// a word of the strip: a button that opens the settings behind it
bool chip(const char* text, const char* popup, const char* tip, bool warn = false) {
    kit::flowItem(ImGui::CalcTextSize(text, nullptr, true).x + ImGui::GetStyle().FramePadding.x * 2);
    if (warn) ImGui::PushStyleColor(ImGuiCol_Text, kit::tokens().warn);
    const bool hit = ImGui::Button(text);
    if (warn) ImGui::PopStyleColor();
    if (tip) ImGui::SetItemTooltip("%s", tip);
    if (hit && popup) ImGui::OpenPopup(popup);
    return hit;
}

// a number of the mode's table, as a slider in a popup
void numRow(TxUi& s, const char* key, const char* label, double def, float lo, float hi, const char* fmt, const char* tip, bool log = false) {
    float v = (float)pv(s, key, def);
    ImGui::SetNextItemWidth(200 * gUi);
    if (ImGui::SliderFloat(label, &v, lo, hi, fmt, (log ? ImGuiSliderFlags_Logarithmic : 0) | ImGuiSliderFlags_AlwaysClamp)) paramsSet(s, {{key, (double)v}});
    if (tip) ImGui::SetItemTooltip("%s", tip);
}

void pickRow(TxUi& s, const char* key, const char* label, const char* a, const char* b, const char* tip) {
    int v = pv(s, key, 0) > 0.5 ? 1 : 0;
    const char* items[] = {a, b};
    ImGui::SetNextItemWidth(200 * gUi);
    if (ImGui::Combo(label, &v, items, 2)) paramsSet(s, {{key, (double)v}});
    if (tip) ImGui::SetItemTooltip("%s", tip);
}

}  // namespace

void paintPanel(TxUi& s, bool running) {
    PaintUi& u = U();
    const auto& profs = paintProfiles();
    if (!u.inited) {
        u.inited = true;
        const std::string id = plat::prefs().getS("paintProfile", "ssb");
        for (int i = 0; i < (int)profs.size(); i++) if (id == profs[(size_t)i].id) u.profile = i;
        u.rows = (int)std::min(600L, std::max(16L, plat::prefs().getI("paintRows", 150)));
    }
    u.profile = std::min(std::max(0, u.profile), (int)profs.size() - 1);
    PaintProfile p = profs[(size_t)u.profile];

    // the transmitter the signal goes to now: does the picture fit it
    std::string connName;
    double connRate = 0;
    const int conn = connectedProfile(s, connName, connRate);
    // the chosen radio's own fastest rate narrows what the kind of transmitter takes
    if (conn == u.profile && p.kind == PaintKind::Iq && connRate > 0) {
        p.maxRateHz = std::min(p.maxRateHz, connRate);
        p.highMaxHz = std::min(p.highMaxHz, 0.4 * connRate);
    }
    PaintSettings x = settingsOf(s, p);
    const double band = x.highHz - x.lowHz;
    const bool outside = x.highHz > p.highMaxHz + 1e-6 || x.lowHz < p.lowMinHz - 1e-6;
    const bool rig = conn == u.profile && !strcmp(p.id, "ssb");
    const double level = pv(s, "paint.levelDb", -50);

    // ---- the strip: what the picture is made for, each word opening its settings ----
    char b[160];
    ImGui::BeginDisabled(running);
    kit::beginFlow();
    chip((std::string(tr(p.name)) + "##pc_tx").c_str(), "##pp_tx", tr("The transmitter the picture is for. It need not be connected: the picture can be saved as a file and sent from another computer."), conn >= 0 && conn != u.profile);
    snprintf(b, sizeof b, "%s - %s##pc_band", hzText(x.lowHz).c_str(), hzText(x.highHz).c_str());
    chip(b, "##pp_band", tr("The picture's edges, from the tuned frequency."), outside);
    snprintf(b, sizeof b, "%d %s, %.1f s", u.rows, tr("rows"), u.rows * x.rowSec);
    chip((std::string(b) + "##pc_time").c_str(), "##pp_time", tr("Each row is sent for the row time: the rows times that time is how long the picture takes."));
    snprintf(b, sizeof b, "%.0f dB##pc_level", level);
    chip(b, "##pp_level", tr("The signal's strength below full scale."), rig && level > -10);
    const int reps = (int)std::lround(pv(s, "paint.repeats", 1));
    if (reps == 0) snprintf(b, sizeof b, "%s", tr("until stopped"));
    else snprintf(b, sizeof b, "%d %s", reps, tr("times"));
    chip((std::string(b) + "##pc_rep").c_str(), "##pp_rep", tr("How many times the picture is sent, and the silence between two pictures."));
    chip((std::string(tr("More...")) + "##pc_more").c_str(), "##pp_more", tr("Settings that are seldom changed."));
    chip((std::string(tr("Project...")) + "##pc_proj").c_str(), "##pp_proj", tr("The picture with the kind of transmitter and the settings, as one file to open again or to give to someone."));

    ImGui::EndDisabled();
    // a file, for a transmitter that is somewhere else
    ImGui::BeginDisabled(!u.planOk);
    bool saveFile = chip((std::string(tr("Save the signal as a file...")) + "##pc_file").c_str(), nullptr, tr("One picture as a sound file for an SSB transmitter, or as samples for a radio, to be sent from another program or computer. No radio is needed for this."));
    ImGui::EndDisabled();
    kit::endFlow();
    ImGui::BeginDisabled(running);

    if (ImGui::BeginPopup("##pp_tx")) {
        ImGui::TextDisabled("%s", tr("Made for"));
        for (int i = 0; i < (int)profs.size(); i++)
            if (ImGui::Selectable(tr(profs[(size_t)i].name), i == u.profile)) useProfile(s, u, i);
        ImGui::Separator();
        if (p.kind == PaintKind::Audio)
            ImGui::TextDisabled(tr("Audio for the transmitter's microphone input, upper sideband: %s to %s."), hzText(p.lowMinHz).c_str(), hzText(p.highMaxHz).c_str());
        else
            ImGui::TextDisabled(tr("Samples for the radio, up to %s beside the tuned frequency (at %s samples a second)."), hzText(p.highMaxHz).c_str(), hzText(p.maxRateHz).c_str());
        ImGui::EndPopup();
    }
    if (ImGui::BeginPopup("##pp_band")) {
        const float top = (float)(p.highMaxHz / 1e3);
        numRow(s, "paint.lowKhz", tr("Left edge (kHz)"), 0.5, 0.f, top, "%.3f", tr("Where the picture starts, above the tuned frequency. Through an SSB transmitter this is the audio frequency."), top > 50);
        numRow(s, "paint.highKhz", tr("Right edge (kHz)"), 2.7, 0.05f, top, "%.3f", tr("Where the picture ends, above the tuned frequency."), top > 50);
        ImGui::TextDisabled("%s", tr("Ctrl and a click on a slider: type the value."));
        ImGui::EndPopup();
    }
    if (ImGui::BeginPopup("##pp_time")) {
        numRow(s, "paint.rowMs", tr("Row time (ms)"), 100, 1.f, 1000.f, "%.0f", tr("How long each row of the picture is sent. The width times this time is how many columns a receiver can tell apart."), true);
        ImGui::SetNextItemWidth(200 * gUi);
        if (ImGui::SliderInt(tr("Rows of the picture"), &u.rows, 16, 600)) plat::prefs().setI("paintRows", u.rows);
        ImGui::EndPopup();
    }
    if (ImGui::BeginPopup("##pp_level")) {
        numRow(s, "paint.levelDb", tr("Level (dB)"), -50, -60.f, 0.f, "%.0f", nullptr);
        ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + 330 * gUi);
        ImGui::TextDisabled("%s", tr("Through an SSB transmitter: lower it until the ALC meter does not move at all, or the picture gets a haze three times its width."));
        ImGui::PopTextWrapPos();
        ImGui::EndPopup();
    }
    if (ImGui::BeginPopup("##pp_rep")) {
        int r = reps;
        ImGui::SetNextItemWidth(200 * gUi);
        if (ImGui::SliderInt(tr("Repeats"), &r, 0, 50, r == 0 ? tr("until stopped") : "%d", ImGuiSliderFlags_AlwaysClamp)) paramsSet(s, {{"paint.repeats", (double)r}});
        numRow(s, "paint.pauseSec", tr("Pause (s)"), 1, 0.f, 60.f, "%.1f", tr("Silence between two pictures."));
        ImGui::EndPopup();
    }
    if (ImGui::BeginPopup("##pp_more")) {
        pickRow(s, "paint.order", tr("First row"), tr("Bottom row first"), tr("Top row first"), tr("A waterfall with its newest line at the top shows the picture upright when the bottom row is sent first."));
        pickRow(s, "paint.tone", tr("Tones"), tr("Grey"), tr("Black and white"), tr("Black and white sends every point at full strength or not at all, which reads on a waterfall of any scale."));
        pickRow(s, "paint.phases", tr("Carrier phases"), tr("Random"), tr("Sweep"), tr("How the carriers of a row are set against one another. Random is the usual choice."));
        bool mir = pv(s, "paint.mirror", 0) > 0.5;
        if (ImGui::Checkbox(tr("Mirrored"), &mir)) paramsSet(s, {{"paint.mirror", mir ? 1.0 : 0.0}});
        ImGui::SetItemTooltip("%s", tr("Left and right swapped: for a receiver on the lower sideband."));
        numRow(s, "paint.gamma", tr("Gamma"), 1, 0.2f, 5.f, "%.2f", tr("The strength of a point is its brightness to this power: above 1 the dark shades get darker."));
        ImGui::Separator();
        if (ImGui::Selectable(tr("Back to this transmitter's usual settings"))) {
            useProfile(s, u, u.profile);
            paramsSet(s, {{"paint.order", 0}, {"paint.tone", 0}, {"paint.phases", 0}, {"paint.mirror", 0}, {"paint.gamma", 1}, {"paint.repeats", 1}, {"paint.pauseSec", 1}});
        }
        ImGui::EndPopup();
    }
    if (ImGui::BeginPopup("##pp_proj")) {
        paintEditorPictures();
        ImGui::Separator();
        ImGui::TextDisabled("%s", tr("Project file (picture and settings)"));
        if (ImGui::Selectable(tr("Open project..."))) {
            const std::string path = plat::openFileDialog();
            if (!path.empty()) {
                std::string err;
                u.projBad = !loadProject(s, u, path, err);
                u.projNote = u.projBad ? std::string(tr("Could not open the project: ")) + err : std::string(tr("Project opened."));
            }
        }
        if (ImGui::Selectable(tr("Save project..."))) {
            std::string path = plat::saveFileDialog("rf_painting.json");
            if (!path.empty()) {
                if (path.size() < 5 || path.compare(path.size() - 5, 5, ".json")) path += ".json";
                u.projBad = !saveProject(s, u, path);
                u.projNote = u.projBad ? std::string(tr("Could not write the project file.")) : std::string(tr("Saved: %s")).replace(std::string(tr("Saved: %s")).find("%s"), 2, path);
            }
        }
        ImGui::EndPopup();
    }
    ImGui::EndDisabled();


    // what needs a look, and nothing when all is well
    ImGui::PushTextWrapPos(0);
    if (conn >= 0 && conn != u.profile) {
        ImGui::TextColored(kit::tokens().warn, tr("The transmitter chosen is %s: the picture is made for another kind."), connName.c_str());
        ImGui::SameLine();
        ImGui::BeginDisabled(running);
        if (ImGui::SmallButton(tr("Use the chosen transmitter"))) useProfile(s, u, conn);
        ImGui::EndDisabled();
        ImGui::SetItemTooltip("%s", tr("Sets the picture's edges, the row time and the level to what the chosen transmitter takes."));
    }
    if (outside)
        ImGui::TextColored(kit::tokens().warn, "%s", tr("The picture's edges are outside what this transmitter takes."));
    else if (p.kind == PaintKind::Iq && x.lowHz < 2e3)
        ImGui::TextColored(kit::tokens().warn, "%s", tr("The left edge is at the tuned frequency: the radio's own carrier will draw a line there."));
    if (rig && level > -10)
        ImGui::TextColored(kit::tokens().warn, "%s", tr("At this level the transmitter's ALC will most likely work and draw a haze three times as wide as the picture. Lower the level until the ALC meter stays still."));
    if (!u.projNote.empty()) ImGui::TextColored(u.projBad ? kit::tokens().error : kit::tokens().textDim, "%s", u.projNote.c_str());
    if (!u.saved.empty()) ImGui::TextDisabled(tr("Saved: %s"), u.saved.c_str());
    if (!u.saveErr.empty()) ImGui::TextColored(kit::tokens().error, "%s", u.saveErr.c_str());
    ImGui::PopTextWrapPos();

    // ---- the editor: a canvas with as many columns as a receiver can tell apart ----
    const int W = band > 0 ? (int)std::min(1024.0, std::max(32.0, std::floor(band * x.rowSec))) : 32;
    const int H = u.rows;
    ImGui::Spacing();
    paintEditor(s, running, W, H);

    // the waterfall a receiver draws of it, for the preview beside the panel
    int rev = 0;
    const PaintImage* ed = paintEditorImage(rev);
    const PaintImage img = ed ? *ed : paintTestCard();
    char kb[220];
    snprintf(kb, sizeof kb, "%d|%d|%.6g|%.6g|%.6g|%.6g|%d%d%d|%.4g", ed ? rev : -1, (int)x.kind, x.rateHz, x.lowHz, x.highHz, x.rowSec, x.bottomFirst, x.mirror, x.blackWhite, x.gamma);
    if (u.shownKey != kb) {
        u.shownKey = kb;
        u.planErr.clear();
        u.planOk = img.w > 0 && paintPlan(img, x, u.info, u.planErr);
        u.lowHz = x.lowHz; u.highHz = x.highHz; u.pauseSec = x.pauseSec;
        if (u.planOk) {
            std::string err;
            u.wfImg = paintPreview(img, x, std::min(512, std::max(32, u.info.columns)), err);
            if (u.wfImg.w <= 0 || u.wfImg.h <= 0) { u.planOk = false; u.planErr = err; }
        }
    }
    if (!u.planOk) {
        if (!u.planErr.empty()) ImGui::TextColored(kit::tokens().error, "%s", u.planErr.c_str());
    } else {
        ImGui::TextDisabled(tr("%d x %d points, %.1f s, %s wide, %s a row"), u.info.columns, u.info.rows, u.info.seconds, hzText(band).c_str(), hzText(1.0 / u.info.rowSec).c_str());
        ImGui::TextDisabled(tr("Mean power %.1f dB under the peaks: a transmitter set to 10 W sends about %.1f W of it."), u.info.peakToMeanDb, 10.0 * std::pow(10.0, -u.info.peakToMeanDb / 10.0));
    }
    if (rig) {
        ImGui::PushTextWrapPos(0);
        ImGui::TextDisabled("%s", tr("While it is sent, mute any receiver whose sound this computer plays: its audio must not come back into the transmitter."));
        ImGui::PopTextWrapPos();
    }

    if (saveFile && u.planOk) {
        const bool audio = p.kind == PaintKind::Audio;
        char name[96];
        if (audio) snprintf(name, sizeof name, "rf_painting_%s_%.0fHz.wav", p.id, x.rateHz);
        else snprintf(name, sizeof name, "rf_painting_%s_%.0fsps", p.id, x.rateHz);
        std::string path = plat::saveFileDialog(name);
        u.saved.clear(); u.saveErr.clear();
        if (!path.empty()) {
            if (!audio) path = iqFilePath(path, name, p.format);
            PaintInfo inf;
            if (paintExport(img, x, path, p.format, s.freqMhz * 1e6, inf, u.saveErr)) u.saved = path;
        }
    }
}

}  // namespace txui
