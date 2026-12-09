// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Screens of the 4.0 signal modes (the x40 variants, docs/X40-4.0.md): one table of what was decoded and one Receiver page per variant,
// built from one template over the variant number. Stl defaults: a +-60 kHz composite link in a 250 kHz channel.
#include "app.h"
#include "panels/automation_internal.h"
#include "dect2/common/diag.h"
#include "ui/kit/mode_export_ui.h"
#include "dect2/export/mode_exports.h"
#include "dect2/export/exporters.h"
#include "dect2/x40/x40_rx.h"
#include "dect2/x40/x40_tel.h"
#include "dect2/x40/mer_const.h"
#include "dect2/x40/ssb_limits.h"
#include "dect2/x40/stl_cfg.h"
#include "dect2/x40/fskmodem_cfg.h"
#include "dect2/x40/obw_limit.h"
#include "dect2/x40/freqacc_ppm.h"
#include "dect2/x40/enr_table.h"
#include "dect2/x40/scada_proto.h"
#include "dect2/selfcal/selfcal.h"
#include "ism/ook_scatter_ui.h"
#include "ui/theme.h"
#include "gfx/plot.h"
#include "platform/platform.h"
#include <algorithm>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <string>
#include <vector>

void scadaTab(App& a);
void scadaList(App& a);

namespace {

namespace xv = dect2::x40;
using dect2::X40Plot;
using dect2::X40Row;
using dect2::X40Telemetry;

template <int V> bool live(const App& a) { return a.rx.standard == xv::activeOfVariant(V); }

void notLive(App& a) { ImGui::TextDisabled("%s", tr(a.engine.running() ? "starting" : "stopped")); }

void headlineLine(App& a, const std::string& s) {
    ImGui::PushFont(a.mono, 0);
    ImGui::TextUnformatted(s.c_str());
    ImGui::PopFont();
}

// ---- text helpers
std::string x40FormatFloat0(double v) { char b[48]; std::snprintf(b, sizeof b, "%.0f", v); return b; }

// Puts args into the conversions of a (translated) pattern as plain text; a stray percent sign stays as it is.
std::string x40Subst(const char* pat, const std::vector<std::string>& args) {
    std::string out;
    size_t next = 0;
    for (const char* p = pat; *p; p++) {
        if (*p != '%') { out += *p; continue; }
        if (p[1] == '%') { out += '%'; p++; continue; }
        const char* q = p + 1;
        while (*q && std::strchr("0123456789.-+ #l", *q)) q++;
        if (*q && std::strchr("dsfu", *q) && next < args.size()) { out += args[next++]; p = q; }
        else out += '%';
    }
    return out;
}

std::string x40OokHeadline(const std::string& h) {
    static const char* const kPwm = N_("PWM (pulse width, fixed bit period)");
    static const char* const kPpm = N_("PPM (pulse position, the gap is the bit)");
    if (h == N_("waiting for data") || h == N_("no OOK frame yet")) return tr(h.c_str());
    int n = 0, used = 0;
    if (std::sscanf(h.c_str(), "%d frames seen, none with a recognised pattern yet%n", &n, &used) == 1 && used > 0 && h[(size_t)used] == 0)
        return x40Subst(tr("%d frames seen, none with a recognised pattern yet"), {std::to_string(n)});
    std::string mod, rest;
    for (const char* fixed : {kPwm, kPpm}) {
        const size_t len = std::strlen(fixed);
        if (h.compare(0, len, fixed) == 0 && h.compare(len, 2, ", ") == 0) { mod = fixed; rest = h.substr(len + 2); }
    }
    if (mod.empty()) {
        char m[96] = {0};
        int at = 0;
        if (std::sscanf(h.c_str(), "%95[^,],%n", m, &at) < 1 || at <= 0) return h;
        mod = m;
        rest = h.substr((size_t)at);
        while (!rest.empty() && rest[0] == ' ') rest.erase(0, 1);
    }
    int bits = 0, rep = 0;
    char data[160] = {0};
    if (std::sscanf(rest.c_str(), "%d bits: %159[^,], repeated %d time(s)", &bits, data, &rep) != 3) return h;
    std::string shown = mod;
    float f = 0;
    int u = 0;
    if (mod == kPwm || mod == kPpm) shown = tr(mod.c_str());
    else if (std::sscanf(mod.c_str(), "Manchester (half-bit %f us)%n", &f, &u) == 1 && u > 0 && mod[(size_t)u] == 0)
        shown = x40Subst(tr("Manchester (half-bit %.0f us)"), {x40FormatFloat0(f)});
    else if (std::sscanf(mod.c_str(), "PCM / NRZ-like (unit %f us)%n", &f, &u) == 1 && u > 0 && mod[(size_t)u] == 0)
        shown = x40Subst(tr("PCM / NRZ-like (unit %.0f us)"), {x40FormatFloat0(f)});
    return x40Subst(tr("%s, %d bits: %s, repeated %d time(s)"), {shown, std::to_string(bits), data, std::to_string(rep)});
}

// ---- plots
void x40PlotDraw(const X40Plot& p, int id) {
    ImGui::PushID(id);
    ImGui::TextDisabled("%s", tr(p.title.c_str()));
    if (plt::BeginPlot("##x40plot", ImVec2(-1, 150 * gUi), plt::Flags_NoLegend)) {
        std::string xl = tr(p.xLabel.c_str()), yl = tr(p.yLabel.c_str());
        if (!p.xUnit.empty()) xl += std::string(" (") + tr(p.xUnit.c_str()) + ")";
        if (!p.yUnit.empty()) yl += std::string(" (") + tr(p.yUnit.c_str()) + ")";
        plt::SetupAxes(xl.c_str(), yl.c_str(), plt::AxisFlags_AutoFit, plt::AxisFlags_AutoFit);
        if (p.logX) plt::SetupAxisScale(plt::X1, plt::Scale_Log10);
        if (p.logY) plt::SetupAxisScale(plt::Y1, plt::Scale_Log10);
        const size_t n = p.series.size();
        for (size_t i = 0; i < n; i++) {
            const auto& s = p.series[i];
            std::vector<double> xs, ys;
            for (const auto& pt : s.pts) { xs.push_back(pt.first); ys.push_back(pt.second); }
            plt::Spec sp;
            sp.LineWeight = 1.5f;
            if (n == 1) { sp.LineColor = pal::accent(1.0f); sp.Marker = plt::Marker_Circle; }
            else sp.LineColor = pal::accent(0.35f + 0.65f * (float)(i + 1) / (float)n);
            plt::PlotLine(s.name.c_str(), xs.data(), ys.data(), (int)xs.size(), sp);
        }
        plt::EndPlot();
    }
    ImGui::PopID();
}

// ---- tuning from a row
void x40TuneRow(App& a, const X40Row& r) {
    const double mhz = radioCenterMhz(a) + r.hz / 1e6;
    a.freqMhz = mhz;
    if (a.engine.running()) { a.tune.centerHz = mhz * 1e6; a.engine.retune(a.tune); }
    else startReceiver(a);
}

// ---- modulation quality
void evmPanel(const X40Telemetry& t) {
    if (t.evmM == 0 || t.evmSyms.empty()) return;
    ImGui::BeginGroup();
    for (const auto& f : t.facts) ImGui::Text("%s  %s", tr(f.first.c_str()), f.second.c_str());
    ImGui::EndGroup();
    ImGui::SameLine();
    const float side = 180 * gUi, half = side * 0.5f, scale = side / 3.2f;
    const ImVec2 o = ImGui::GetCursorScreenPos();
    ImGui::Dummy(ImVec2(side, side));
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImU32 sep = ImGui::GetColorU32(ImGuiCol_Separator);
    dl->AddRectFilled(o, ImVec2(o.x + side, o.y + side), ImGui::GetColorU32(ImGuiCol_FrameBg), 3.f);
    dl->AddLine(ImVec2(o.x, o.y + half), ImVec2(o.x + side, o.y + half), sep);
    dl->AddLine(ImVec2(o.x + half, o.y), ImVec2(o.x + half, o.y + side), sep);
    dl->AddCircle(ImVec2(o.x + half, o.y + half), half / 1.6f, sep, 48);
    auto px = [&](float v) { return o.x + (std::max(-1.6f, std::min(1.6f, v)) + 1.6f) * scale; };
    auto py = [&](float v) { return o.y + (1.6f - std::max(-1.6f, std::min(1.6f, v))) * scale; };
    const ImU32 dot = ImGui::ColorConvertFloat4ToU32(pal::accent(0.6f));
    for (const auto& s : t.evmSyms) { const float x = px(s.real()), y = py(s.imag()); dl->AddRectFilled(ImVec2(x, y), ImVec2(x + 2, y + 2), dot); }
    const ImU32 txt = ImGui::GetColorU32(ImGuiCol_Text);
    for (const auto& s : xv::merIdealPsk(t.evmM)) dl->AddCircle(ImVec2(px(s.real()), py(s.imag())), 4 * gUi, txt, 16);
    dl->AddRect(o, ImVec2(o.x + side, o.y + side), sep);
}

// ---- SSB transmitter test
struct SsbForm {
    bool loaded = false;
    std::array<xv::SsbLimit, xv::kSsbProducts> lim{};
    char buf[xv::kSsbProducts][16] = {};
};
SsbForm& ssbForm() {
    static SsbForm f;
    if (!f.loaded) {
        f.loaded = true;
        f.lim = xv::ssbLimitsFromText(plat::prefs().getS("x40SsbLimits", ""));
        for (int i = 0; i < xv::kSsbProducts; i++) {
            f.buf[i][0] = 0;
            if (f.lim[(size_t)i].set) std::snprintf(f.buf[i], sizeof f.buf[i], "%g", f.lim[(size_t)i].depthDb);
        }
    }
    return f;
}

void ssbLimitTable(const App& a, bool on) {
    SsbForm& f = ssbForm();
    ImGui::TextDisabled("%s", tr("Limit check (dB under the reference)"));
    ImGui::SameLine();
    ImGui::TextDisabled("(?)");
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("A row passes when its measured depth reaches the limit. Empty: no limit. Carrier leak and opposite sideband are under the tone; IMD under PEP."));
    std::array<xv::SsbReading, xv::kSsbProducts> rd{};
    if (on) rd = a.rx.x40.ssb;
    const auto res = xv::ssbCheck(f.lim, rd);
    static const xv::SsbProduct kOrder[] = {xv::SsbProduct::Imd3, xv::SsbProduct::Imd5, xv::SsbProduct::Carrier, xv::SsbProduct::OppositeSideband};
    if (!ImGui::BeginTable("##ssblim", 4, ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_SizingStretchProp)) return;
    ImGui::TableSetupColumn(tr("Product"));
    ImGui::TableSetupColumn(tr("Limit (dBc)"));
    ImGui::TableSetupColumn(tr("Measured"));
    ImGui::TableSetupColumn(tr("Result"));
    ImGui::TableHeadersRow();
    for (const xv::SsbProduct p : kOrder) {
        const int i = (int)p;
        ImGui::PushID(i);
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        ImGui::TextUnformatted(tr(xv::ssbProductName(p)));
        ImGui::TableNextColumn();
        ImGui::SetNextItemWidth(90 * gUi);
        if (ImGui::InputText("##ssblimit", f.buf[i], sizeof f.buf[i], ImGuiInputTextFlags_CharsDecimal)) {
            const auto one = xv::ssbLimitsFromText(std::string(xv::ssbProductKey(p)) + "=" + f.buf[i]);
            f.lim[(size_t)i] = one[(size_t)i];
            plat::prefs().setS("x40SsbLimits", xv::ssbLimitsToText(f.lim));
        }
        ImGui::TableNextColumn();
        const xv::SsbReading& r = rd[(size_t)i];
        if (!on) ImGui::TextDisabled("-");
        else if (!r.present) ImGui::TextDisabled("%s", tr("not measured"));
        else if (r.floorOnly) ImGui::Text(tr("under -%.0f dB"), r.depthDb);
        else ImGui::Text(tr("-%.1f dB"), r.depthDb);
        ImGui::TableNextColumn();
        const xv::SsbRowResult& rr = res[(size_t)i];
        if (!on || !rr.checked) ImGui::TextDisabled("-");
        else if (rr.pass) ImGui::TextColored(pal::okGreen(), "%s", tr("PASS"));
        else ImGui::TextColored(pal::badRed(), "%s", tr("FAIL"));
        ImGui::PopID();
    }
    ImGui::EndTable();
}

// ---- notifications
void vlfNotify(const X40Telemetry& t) {
    static double handled = 0;
    static bool synced = false;
    if (t.rows.empty()) return;
    const double newest = t.rows.front().timeSec;
    if (!synced || newest < handled) { synced = true; handled = newest; return; }
    std::vector<const X40Row*> fresh;
    for (const X40Row& r : t.rows) {
        if (r.timeSec <= handled) break;
        if (r.kind == "Transmitter") fresh.push_back(&r);
    }
    handled = newest;
    if (!plat::prefs().getB("notifySystem", true)) return;
    for (size_t i = fresh.size(); i-- > 0;) {
        const X40Row& r = *fresh[i];
        const char* title = r.id == "on" ? tr("VLF transmitter on air") : r.id == "off" ? tr("VLF transmitter off air") : tr("VLF transmitter changed bit rate");
        plat::notify(title, tr(r.text.c_str()));
    }
}

void uvbAlerts(App& a) {
    static double seen = -1;
    const X40Telemetry& t = a.rx.x40;
    if (seen < 0 || t.timeSec < seen) { seen = t.timeSec; return; }
    for (const X40Row& r : t.rows) {
        if (r.timeSec <= seen) break;
        if (r.kind == "Buzz stopped") automationapp::alertNow(a, tr("UVB-76: buzz stopped"), tr(r.text.c_str()), false);
        else if (r.kind == "Voice started") automationapp::alertNow(a, tr("UVB-76: voice message"), tr("a voice message started (not decoded)"), true);
    }
    seen = t.timeSec;
}

// ---- controls
bool comboRow(const char* id, int& row, const char* const* names, int n, float width) {
    bool changed = false;
    ImGui::SetNextItemWidth(width);
    if (ImGui::BeginCombo(id, tr(names[row]))) {
        for (int i = 0; i < n; i++)
            if (ImGui::Selectable(tr(names[i]), i == row)) { row = i; changed = true; }
        ImGui::EndCombo();
    }
    return changed;
}

void stlControls() {
    dect2::StlConfig& c = dect2::stlConfig();
    ImGui::TextDisabled("%s", tr("Sound level"));
    for (const float db : {c.peakDbfs.load(), c.rmsDbfs.load()}) {
        char cap[32];
        std::snprintf(cap, sizeof cap, "%.0f dBFS", db);
        ImGui::ProgressBar(std::max(0.f, std::min(1.f, (db + 60.f) / 60.f)), ImVec2(-1, 0), cap);
    }
    float vol = c.volume.load();
    ImGui::SetNextItemWidth(140 * gUi);
    if (ImGui::SliderFloat("##stlvol", &vol, 0.f, 1.f, "%.2f")) c.volume = vol;
    ImGui::SameLine();
    bool mute = c.muted.load();
    if (ImGui::Checkbox(tr("Mute"), &mute)) c.muted = mute;
    if (!ImGui::TreeNode(trw("Link settings (advanced)"))) return;
    ImGui::TextDisabled("%s", tr("Deviation at 100 % (kHz)"));
    ImGui::SameLine();
    float dev = (float)(c.deviationHz.load() / 1000.0);
    ImGui::SetNextItemWidth(140 * gUi);
    if (ImGui::DragFloat("##stldev", &dev, 1.f, 10.f, 300.f, "%.0f kHz")) c.deviationHz = (double)dev * 1000.0;
    bool autoW = c.autoWidth.load();
    if (ImGui::Checkbox(tr("Automatic channel width and centre"), &autoW)) c.autoWidth = autoW;
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Follows the link: Carson's rule on the measured deviation and the multiplex content (RDS, SCA), or the occupied width, plus a margin; the carrier offset is removed first."));
    if (autoW) ImGui::TextDisabled("%.0f kHz", c.widthNowHz.load() / 1000.0);
    else {
        ImGui::TextDisabled("%s", tr("Channel width (kHz)"));
        ImGui::SameLine();
        float w = (float)(c.channelWidthHz.load() / 1000.0);
        ImGui::SetNextItemWidth(140 * gUi);
        if (ImGui::DragFloat("##stlwid", &w, 5.f, 20.f, 1000.f, "%.0f kHz")) c.channelWidthHz = (double)w * 1000.0;
    }
    static const int kDe[] = {75, 50, 0};
    static const char* const kDeN[] = {N_("75 us (US)"), N_("50 us"), N_("Flat (no de-emphasis)")};
    const int deNow = c.deemphasisUs.load();
    int row = deNow == 50 ? 1 : deNow == 0 ? 2 : 0;
    if (comboRow("##stlde", row, kDeN, 3, 200 * gUi)) c.deemphasisUs = kDe[row];
    static const char* const kModeN[] = {N_("Automatic (stereo when the pilot is locked)"), N_("Composite stereo"), N_("Mono")};
    row = c.mode.load();
    if (row < 0 || row > 2) row = 0;
    if (comboRow("##stlmode", row, kModeN, 3, 200 * gUi)) c.mode = row;
    static const char* const kScaN[] = {N_("the programme"), "SCA 67 kHz", "SCA 92 kHz"};
    row = c.scaListen.load() + 1;
    if (row < 0 || row > 2) row = 0;
    if (comboRow("##stlsca", row, kScaN, 3, 200 * gUi)) c.scaListen = row - 1;
    static const char* const kRegN[] = {N_("Auto (RBDS on odd tenths)"), N_("RDS (Europe)"), N_("RBDS (US)")};
    row = c.rdsRegion.load();
    if (row < 0 || row > 2) row = 2;
    if (comboRow("##stlreg", row, kRegN, 3, 200 * gUi)) c.rdsRegion = row;
    ImGui::TreePop();
}

void fskControls() {
    dect2::FskModemConfig& c = dect2::fskModemConfig();
    static bool loaded = false;
    if (!loaded) {
        loaded = true;
        c.choice = (int)std::max(0L, std::min(1L, plat::prefs().getI("x40FskChoice", 0)));
        c.baudHz = plat::prefs().getD("x40FskBaud", 600);
        c.shiftHz = plat::prefs().getD("x40FskShift", 400);
    }
    static const char* const kStd[] = {N_("Standards: automatic (Bell 103, V.21, V.23, Bell 202)"), N_("Custom")};
    int row = std::max(0, std::min(1, c.choice.load()));
    if (comboRow("##fskstd", row, kStd, 2, 320 * gUi)) { c.choice = row; plat::prefs().setI("x40FskChoice", row); }
    if (!ImGui::TreeNode(trw("Custom baud and shift (advanced)"))) return;
    ImGui::TextDisabled("%s", tr("Baud rate (10 - 9600)"));
    ImGui::SameLine();
    float baud = (float)c.baudHz.load();
    ImGui::SetNextItemWidth(140 * gUi);
    if (ImGui::DragFloat("##fskbaud", &baud, 5.f, 10.f, 9600.f, "%.0f Bd")) { c.baudHz = (double)baud; plat::prefs().setD("x40FskBaud", (double)baud); }
    ImGui::TextDisabled("%s", tr("Tone shift (10 - 2000 Hz)"));
    ImGui::SameLine();
    float shift = (float)c.shiftHz.load();
    ImGui::SetNextItemWidth(140 * gUi);
    if (ImGui::DragFloat("##fskshift", &shift, 5.f, 10.f, 2000.f, "%.0f Hz")) { c.shiftHz = (double)shift; plat::prefs().setD("x40FskShift", (double)shift); }
    ImGui::TreePop();
}

void obwLimitControls(const App& a) {
    static bool loaded = false;
    static float limit = 0;
    if (!loaded) { loaded = true; limit = (float)plat::prefs().getD("x40ObwLimitKhz", 0); }
    ImGui::TextDisabled("%s", tr("Limit, 99 % bandwidth (0 = none)"));
    ImGui::SameLine();
    ImGui::SetNextItemWidth(140 * gUi);
    if (ImGui::DragFloat("##obwlimit", &limit, 0.5f, 0.f, 10000.f, "%.2f kHz")) plat::prefs().setD("x40ObwLimitKhz", (double)limit);
    const double obw = a.rx.x40.obwHz;
    const xv::ObwVerdict v = xv::obwLimitVerdict(obw, (double)limit * 1e3);
    if (v == xv::ObwVerdict::None) return;
    ImGui::SameLine();
    ImGui::Text("%.2f kHz", obw / 1e3);
    ImGui::SameLine();
    if (v == xv::ObwVerdict::Pass) ImGui::TextColored(pal::okGreen(), "%s", tr("PASS"));
    else ImGui::TextColored(pal::badRed(), "%s", tr("FAIL"));
}

void freqAccUse(App& a) {
    static int lastWrite = -1;
    const dect2::X40FreqAcc& f = a.rx.x40.freqAcc;
    if (f.readings < lastWrite) lastWrite = -1;
    bool hasPpm = false;
    if (a.devIdx >= 0 && a.devIdx < (int)a.devices.size())
        for (const auto& s : a.devices[(size_t)a.devIdx].settings) if (s.key == "ppm") hasPpm = true;
    const bool fresh = lastWrite < 0 || f.readings - lastWrite >= dect2::ppmapply::kMinReadings;
    const auto it = a.tune.radio.find("ppm");
    const double cur = it != a.tune.radio.end() ? std::atof(it->second.c_str()) : 0.0;
    double out = 0;
    const bool ok = hasPpm && fresh && dect2::ppmapply::settled(f.carrier, f.readings, f.scatterHz, f.centreHz)
                    && dect2::ppmapply::correctionPpm(cur, f.offsetHz, f.centreHz, out);
    ImGui::BeginDisabled(!ok);
    const bool click = ImGui::SmallButton(trw("Use as ppm correction"));
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) ImGui::SetTooltip("%s", tr("Writes the measured error, corrected for the setting in use, into this radio's frequency correction. Enabled once the reading has settled."));
    if (click && ok) {
        dect2::selfcal::applyPpm(a.tune.radio, out);
        saveRadioSettings(a);
        if (a.engine.running()) a.engine.retune(a.tune);
        lastWrite = f.readings;
    }
    if (ok) { ImGui::SameLine(); ImGui::TextDisabled(tr("Sets %+.2f ppm"), out); }
}

struct EnrForm {
    bool loaded = false;
    std::vector<xv::NamedEnr> list;
    int sel = -1;
    char name[48] = {};
    char pts[160] = {};
};
void enrApply(const std::vector<xv::EnrPoint>& p) {
    xv::NoiseSourceConfig& c = xv::noiseSourceConfig();
    std::lock_guard<std::mutex> lk(c.mu);
    c.points = p;
}
void enrControls(App& a) {
    static EnrForm F;
    if (!F.loaded) { F.loaded = true; F.list = xv::parseNamedEnr(plat::prefs().getS("x40EnrSources", "")); }
    xv::NoiseSourceConfig& cfg = xv::noiseSourceConfig();
    { std::lock_guard<std::mutex> lk(cfg.mu); cfg.tunedMHz = a.freqMhz; }
    auto save = [&] { plat::prefs().setS("x40EnrSources", xv::formatNamedEnr(F.list)); };
    ImGui::TextDisabled("%s", tr("Noise source (ENR)"));
    ImGui::SetNextItemWidth(220 * gUi);
    const std::string prev = F.sel >= 0 && F.sel < (int)F.list.size() ? F.list[(size_t)F.sel].name : std::string(tr("Custom"));
    if (ImGui::BeginCombo("##enrsrc", prev.c_str())) {
        for (int i = 0; i < (int)F.list.size(); i++) {
            ImGui::PushID(i);
            if (ImGui::Selectable(F.list[(size_t)i].name.c_str(), i == F.sel)) {
                F.sel = i;
                std::snprintf(F.name, sizeof F.name, "%s", F.list[(size_t)i].name.c_str());
                std::snprintf(F.pts, sizeof F.pts, "%s", xv::formatEnrPoints(F.list[(size_t)i].points).c_str());
                enrApply(F.list[(size_t)i].points);
            }
            ImGui::PopID();
        }
        if (ImGui::Selectable(tr("Custom"), F.sel < 0)) F.sel = -1;
        ImGui::EndCombo();
    }
    ImGui::SetNextItemWidth(220 * gUi);
    ImGui::InputTextWithHint("##enrname", tr("Name"), F.name, sizeof F.name);
    ImGui::SetNextItemWidth(220 * gUi);
    ImGui::InputTextWithHint("##enrpts", tr("15 or 144:5.2, 433:5.4"), F.pts, sizeof F.pts);
    const std::vector<xv::EnrPoint> typed = xv::parseEnrPoints(F.pts);
    if (ImGui::SmallButton(tr("Use")) && !typed.empty()) enrApply(typed);
    ImGui::SameLine();
    if (ImGui::SmallButton(tr("Save"))) {
        const std::string nm = xv::cleanEnrName(F.name);
        if (!typed.empty() && !nm.empty()) {
            int at = -1;
            for (int i = 0; i < (int)F.list.size(); i++) if (F.list[(size_t)i].name == nm) at = i;
            if (at >= 0) F.list[(size_t)at].points = typed;
            else { F.list.push_back({nm, typed}); at = (int)F.list.size() - 1; }
            F.sel = at;
            save();
            enrApply(typed);
        }
    }
    if (F.sel >= 0 && F.sel < (int)F.list.size()) {
        ImGui::SameLine();
        if (ImGui::SmallButton(tr("Delete"))) {
            F.list.erase(F.list.begin() + F.sel);
            F.sel = -1;
            save();
            enrApply({});
        }
    }
    std::vector<xv::EnrPoint> act;
    double tuned = 0;
    { std::lock_guard<std::mutex> lk(cfg.mu); act = cfg.points; tuned = cfg.tunedMHz; }
    if (!act.empty()) ImGui::TextDisabled(tr("Active: ENR %.2f dB at %.3f MHz"), xv::enrAt(act, tuned), tuned);
}

// ---- the per-variant screens
template <int V> void x40Tab(App& a) {
    if constexpr (V == xv::Scada) { scadaTab(a); return; }
    if constexpr (V == xv::SsbTest) { ssbLimitTable(a, live<V>(a)); ImGui::Separator(); }
    if (!live<V>(a)) { notLive(a); return; }
    const X40Telemetry& t = a.rx.x40;
    if constexpr (V == xv::VlfMsk) vlfNotify(t);
    headlineLine(a, V == xv::OokPulse ? x40OokHeadline(t.headline) : t.headline);
    if constexpr (V == xv::Evm) evmPanel(t);
    if constexpr (V == xv::OokPulse) {
        static OokScatterState st;
        const std::vector<dect2::ookscatter::Burst> bursts(t.ookBursts.begin(), t.ookBursts.end());
        ookScatterPanel(bursts, (int)bursts.size() - 1, st);
        ImGui::Separator();
    }
    for (size_t i = 0; i < t.plots.size(); i++) x40PlotDraw(t.plots[i], (int)i);
    if (t.rows.empty()) { ImGui::TextDisabled("%s", tr("nothing decoded yet")); return; }
    const bool birdie = V == xv::Birdie;
    const ImVec2 av = ImGui::GetContentRegionAvail();
    if (!ImGui::BeginTable("##x40", birdie ? 5 : 4, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_Resizable, ImVec2(av.x, av.y))) return;
    ImGui::TableSetupColumn(tr("Time"));
    ImGui::TableSetupColumn(tr("Kind"));
    ImGui::TableSetupColumn(tr("ID"));
    ImGui::TableSetupColumn(tr("Decoded"), ImGuiTableColumnFlags_WidthStretch);
    if (birdie) ImGui::TableSetupColumn(tr("Notch"), ImGuiTableColumnFlags_WidthFixed, 110 * gUi);
    ImGui::TableHeadersRow();
    for (size_t i = 0; i < t.rows.size(); i++) {
        const X40Row& r = t.rows[i];
        ImGui::PushID((int)i);
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        if (r.hasHz) {
            if (ImGui::Selectable("##tune", false, ImGuiSelectableFlags_SpanAllColumns | ImGuiSelectableFlags_AllowOverlap)) x40TuneRow(a, r);
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Click to tune the radio to this frequency and listen."));
            ImGui::SameLine();
        }
        ImGui::Text("%.1f", r.timeSec);
        ImGui::TableNextColumn();
        ImGui::TextUnformatted(tr(r.kind.c_str()));
        ImGui::TableNextColumn();
        ImGui::TextUnformatted(r.id.c_str());
        ImGui::TableNextColumn();
        ImGui::TextUnformatted(r.text.c_str());
        if (birdie) {
            ImGui::TableNextColumn();
            if (r.hasHz && r.kind != "Gone" && ImGui::SmallButton(tr("Notch this carrier")))
                if (!notchAdd(a, radioCenterMhz(a) * 1e6 + r.hz)) DIAG(740101, "The notch list is full; delete one first.");
        }
        ImGui::PopID();
    }
    ImGui::EndTable();
}

void kv(App& a, const char* key, const std::string& val) {
    ImGui::TextDisabled("%s", tr(key));
    kvColumn(150 * gUi);
    ImGui::PushFont(a.mono, 0);
    ImGui::PushTextWrapPos(0);
    ImGui::TextUnformatted(val.c_str());
    ImGui::PopTextWrapPos();
    ImGui::PopFont();
}

template <int V> void x40Receiver(App& a) {
    if (!live<V>(a)) { notLive(a); return; }
    const X40Telemetry& t = a.rx.x40;
    char b[96];
    kv(a, N_("state"), t.headline);
    std::snprintf(b, sizeof b, "%llu good, %llu bad", (unsigned long long)t.blocksOk, (unsigned long long)t.blocksBad);
    kv(a, N_("frames"), b);
    std::snprintf(b, sizeof b, "%.1f dB", (double)t.snrDb);
    kv(a, N_("signal"), b);
    std::snprintf(b, sizeof b, "%.0f Hz", t.cfoHz);
    kv(a, N_("offset"), b);
    std::snprintf(b, sizeof b, "%.3f Msps", t.inputRate / 1e6);
    kv(a, N_("input"), b);
    for (const auto& f : t.facts) kv(a, f.first.c_str(), f.second);
}

template <int V> void x40List(App& a) {
    if constexpr (V == xv::Scada) { scadaList(a); return; }
    if (!live<V>(a)) { notLive(a); return; }
    const auto& rows = a.rx.x40.rows;
    if (rows.empty()) { ImGui::TextDisabled("%s", tr("nothing yet")); return; }
    for (size_t i = 0; i < rows.size() && i < 40; i++) ImGui::Text("%s  %s", rows[i].kind.c_str(), rows[i].id.c_str());
}

template <int V> void x40Decoder(App& a, bool&) {
    if (ImGui::SmallButton(trw("Clear"))) {
        a.engine.x40().clearResults(V);
        if constexpr (V == xv::Scada) {
            dect2::scada::Store& st = dect2::scada::store();
            std::lock_guard<std::mutex> lk(st.mu);
            st.tr.clear();
            st.phy.clear();
            st.version++;
        }
    }
    ImGui::SameLine();
    static std::string note;
    if (kit::exportButton(trw("Save CSV..."), trw("The decoded rows as a table"), "meters", ".csv",
                          [&] { return dect2::xport::toCsv(dect2::xport::x40Table(a.rx.x40.rows)); }, note) < 0)
        DIAG(481211, "The meter table could not be written (%s).", note.c_str());
    kit::exportNote(note);
    if constexpr (V == xv::Stl) stlControls();
    if constexpr (V == xv::FskModem) fskControls();
    if constexpr (V == xv::YFactor) enrControls(a);
    if constexpr (V == xv::OccBw) obwLimitControls(a);
    if constexpr (V == xv::FreqAcc) freqAccUse(a);
}

template <int V> void x40Status(App& a) {
    const bool on = live<V>(a);
    if constexpr (V == xv::Uvb76) { if (on) uvbAlerts(a); }
    lamp("Decode", on && a.rx.x40.state >= 2 ? 1 : 0);
    flowNext(10 * gUi);
    if (!on) ImGui::TextUnformatted(tr(a.engine.running() ? "starting" : "stopped"));
    else ImGui::TextUnformatted(a.rx.x40.headline.c_str());
    flowEnd();
}

template <int V> void x40Summary(const App& a, std::string& l1, std::string& l2) {
    l1 = xv::variantName(V);
    if (live<V>(a)) l2 = a.rx.x40.headline;
}

template <int V> ModeUi makeUi() {
    ModeUi u;
    u.sideTitle = "HEARD";
    u.tabName = "Decoded";
    u.tabIcon = Ic::Signal;
    u.tab = &x40Tab<V>;
    u.receiver = &x40Receiver<V>;
    u.list = &x40List<V>;
    u.status = &x40Status<V>;
    u.summary = &x40Summary<V>;
    u.decoder = &x40Decoder<V>;
    return u;
}

static_assert(xv::kNumVariants == 57, "kX40Ui must have one entry per x40 variant");

} // namespace

extern const ModeUi kX40Ui[57];
const ModeUi kX40Ui[57] = {
    makeUi<0>(),
    makeUi<1>(),
    makeUi<2>(),
    makeUi<3>(),
    makeUi<4>(),
    makeUi<5>(),
    makeUi<6>(),
    makeUi<7>(),
    makeUi<8>(),
    makeUi<9>(),
    makeUi<10>(),
    makeUi<11>(),
    makeUi<12>(),
    makeUi<13>(),
    makeUi<14>(),
    makeUi<15>(),
    makeUi<16>(),
    makeUi<17>(),
    makeUi<18>(),
    makeUi<19>(),
    makeUi<20>(),
    makeUi<21>(),
    makeUi<22>(),
    makeUi<23>(),
    makeUi<24>(),
    makeUi<25>(),
    makeUi<26>(),
    makeUi<27>(),
    makeUi<28>(),
    makeUi<29>(),
    makeUi<30>(),
    makeUi<31>(),
    makeUi<32>(),
    makeUi<33>(),
    makeUi<34>(),
    makeUi<35>(),
    makeUi<36>(),
    makeUi<37>(),
    makeUi<38>(),
    makeUi<39>(),
    makeUi<40>(),
    makeUi<41>(),
    makeUi<42>(),
    makeUi<43>(),
    makeUi<44>(),
    makeUi<45>(),
    makeUi<46>(),
    makeUi<47>(),
    makeUi<48>(),
    makeUi<49>(),
    makeUi<50>(),
    makeUi<51>(),
    makeUi<52>(),
    makeUi<53>(),
    makeUi<54>(),
    makeUi<55>(),
    makeUi<56>()
};
