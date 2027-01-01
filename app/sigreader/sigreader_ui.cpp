// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Unknown signal reader screens: what the signal is, its point picture, the text and frames read, the raw bits, and the saved results on the right.
// Receive only. Nothing is decrypted or guessed: encrypted or unknown contents stay bits.
#include "app.h"
#include "state/results_export.h"
#include "state/rx_width.h"
#include "ui/steady_text.h"
#include "ui/table_widths.h"
#include "ui/ui_common.h"
#include "dect2/sigreader/sigreader_tel.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace {

using dect2::SigReaderTelemetry;
using dect2::sigreader::Telemetry;

struct State {
    int view = 0;                  // 0 signal, 1 bits
    char own[24] = "";             // the width being typed
    double quietSince = -1;        // ImGui time since nothing has been found, -1: something is there
};
State S;

constexpr double kDefaultWidthHz = 12500;
constexpr struct { double hz; const char* name; } kWidths[] = {
    {300, "300 Hz"}, {1000, "1 kHz"}, {3000, "3 kHz"}, {12500, "12.5 kHz"}, {25000, "25 kHz"}, {100000, "100 kHz"}, {200000, "200 kHz"}};

bool live(const App& a) { return a.rx.standard == 916; }   // the engine reports its standard code minus one (engine standard 917)

const char* idleText(const App& a) { return a.engine.running() ? tr("starting") : tr("stopped"); }

const char* stateText(int state) { return state == 2 ? tr("reading") : state == 1 ? tr("signal found") : tr("listening"); }

std::string widthText(double hz) {
    char b[24];
    if (hz < 1000) snprintf(b, sizeof b, "%g Hz", hz);
    else snprintf(b, sizeof b, "%g kHz", hz / 1e3);
    return b;
}

// "2-FSK, 50 baud, shift 170 Hz, SNR 15 dB"
std::string headline(const SigReaderTelemetry& t) {
    if (t.state != 2) return stateText(t.state);
    const Telemetry& r = t.read;
    char b[200];
    int n = snprintf(b, sizeof b, "%s, %.6g %s", dect2::sigreader::familyName(r.family), std::round(r.symbolRate * 10) / 10, tr("baud"));
    if (r.shiftHz > 0 && n < (int)sizeof b) n += snprintf(b + n, sizeof b - n, ", %s %.0f Hz", tr("shift"), r.shiftHz);
    if (n < (int)sizeof b) snprintf(b + n, sizeof b - n, ", SNR %.0f dB", t.snrDb);
    return b;
}

// PSK points in the plane; for FSK and OOK the levels of the symbols in the order they came
void pointPicture(const App& a, float side) {
    const Telemetry& r = a.rx.sigreader.read;
    const bool on = live(a) && a.rx.sigreader.state == 2;
    float lim = 0;
    if (on) for (const cf32& p : r.points) lim = std::max(lim, r.levels ? std::fabs(p.real()) : std::abs(p));
    lim = lim > 0 ? lim * 1.15f : 1.f;
    if (!on || !r.levels) { scatter("##srpts", on ? r.points : std::vector<cf32>(), ImVec2(side, side), lim, pal::accent(0.45f)); return; }
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 p0 = ImGui::GetCursorScreenPos(), p1(p0.x + side, p0.y + side);
    dl->AddRectFilled(p0, p1, ImGui::GetColorU32(ImGuiCol_FrameBg));
    dl->AddLine(ImVec2(p0.x, p0.y + side * 0.5f), ImVec2(p1.x, p0.y + side * 0.5f), ImGui::GetColorU32(ImGuiCol_Border));
    const ImU32 col = ImGui::GetColorU32(pal::accent(0.7f));
    const float n = (float)std::max<size_t>(1, r.points.size());
    for (size_t i = 0; i < r.points.size(); i++)
        dl->AddCircleFilled(ImVec2(p0.x + side * ((float)i + 0.5f) / n, p0.y + side * 0.5f * (1 - r.points[i].real() / lim)), 1.6f * gUi, col);
    ImGui::Dummy(ImVec2(side, side));
}

void textBox(App& a, ImVec2 size) {
    const SigReaderTelemetry& t = a.rx.sigreader;
    const Telemetry& r = t.read;
    const bool has = t.state == 2 && !r.text.empty();
    if (ImGui::BeginChild("##srtext", size, ImGuiChildFlags_Borders)) {
        ImGui::TextDisabled("%s", tr("Text read"));
        if (has) { ImGui::SameLine(); ImGui::TextDisabled("(%s)", r.codeName.c_str()); }
        ImGui::PushTextWrapPos(0);
        if (has) {
            ImGui::PushFont(a.mono, ImGui::GetStyle().FontSizeBase * 1.35f);
            ImGui::TextUnformatted(r.text.c_str());
            ImGui::PopFont();
        } else {
            ImGui::TextDisabled("%s", t.state == 2 ? tr("No readable text. Encrypted or unknown contents stay as bits (see Bits).") : tr("No text yet."));
        }
        ImGui::PopTextWrapPos();
    }
    ImGui::EndChild();
}

void framesTable(App& a, float height) {
    const Telemetry& r = a.rx.sigreader.read;
    if (!ImGui::BeginTable("##srframes", 3, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_Resizable | ImGuiTableFlags_SizingFixedFit, ImVec2(0, height))) return;
    ImGui::TableSetupScrollFreeze(0, 1);
    ImGui::TableSetupColumn(tr("Time"), 0, 70 * gUi);
    ImGui::TableSetupColumn(tr("Check"), 0, 70 * gUi);
    ImGui::TableSetupColumn(tr("Frame bytes (hex)"), ImGuiTableColumnFlags_WidthStretch);
    tablew::headersRow();
    for (size_t i = r.frames.size(); i-- > 0;) {   // newest first
        const auto& f = r.frames[i];
        ImGui::TableNextRow();
        ImGui::PushFont(a.mono, 0);
        ImGui::TableNextColumn(); ImGui::Text("%.1f s", f.timeSec);
        ImGui::TableNextColumn(); ImGui::Text("CRC-%d", f.checkBits);
        ImGui::TableNextColumn(); ImGui::PushTextWrapPos(0); ImGui::TextUnformatted(f.hex.c_str()); ImGui::PopTextWrapPos();
        ImGui::PopFont();
    }
    ImGui::EndTable();
}

void signalView(App& a) {
    if (!live(a)) { ImGui::TextDisabled("%s", idleText(a)); return; }
    const SigReaderTelemetry& t = a.rx.sigreader;
    const std::string head = headline(t);
    helpHint(head.c_str(), t.state == 2 && !t.read.why.empty() ? t.read.why.c_str()
        : tr("The reader measures the signal inside the chosen width. It reports it once two measurements in a row agree, and says here why."));
    // a fixed line, so nothing moves when it appears
    if (t.state != 0) S.quietSince = -1;
    else if (S.quietSince < 0) S.quietSince = ImGui::GetTime();
    const bool wide = S.quietSince >= 0 && ImGui::GetTime() - S.quietSince > 10 && t.widthHz > kDefaultWidthHz * 1.01;
    steadyText("##srhint", 2, pal::warnAmber(), wide ? tr("Nothing found yet. A narrower width helps: set it a little wider than the signal.") : "");
    const float W = ImGui::GetContentRegionAvail().x, H = ImGui::GetContentRegionAvail().y;
    const float side = std::max(120.f * gUi, std::min({W * 0.35f, H * 0.5f, 320.f * gUi}));
    pointPicture(a, side);
    ImGui::SameLine(0, 8 * gUi);
    textBox(a, ImVec2(0, side));
    ImGui::Spacing();
    ImGui::PushTextWrapPos(0);
    ImGui::TextDisabled("%s", tr("Nothing is decrypted or guessed: encrypted or unknown contents stay as bits."));
    ImGui::PopTextWrapPos();
    framesTable(a, std::max(100.f * gUi, ImGui::GetContentRegionAvail().y));
}

void bitsView(App& a) {
    if (!live(a)) { ImGui::TextDisabled("%s", idleText(a)); return; }
    const Telemetry& r = a.rx.sigreader.read;
    const bool has = !r.bitRows.empty();
    ImGui::BeginDisabled(!has);
    if (ImGui::Button(tr("Copy bits"))) {
        std::string all;
        for (const std::string& row : r.bitRows) { all += row; all += '\n'; }
        ImGui::SetClipboardText(all.c_str());
    }
    ImGui::EndDisabled();
    ImGui::SameLine();
    if (!has) ImGui::TextDisabled("%s", tr("No bits yet."));
    else if (r.frameBits > 0) ImGui::TextDisabled(tr("Rows of %d bits, the length of the repeating frame."), r.frameBits);
    else ImGui::TextDisabled("%s", tr("Rows of 64 bits; no repeating frame found."));
    if (ImGui::BeginChild("##srbits", ImVec2(0, 0), ImGuiChildFlags_Borders, ImGuiWindowFlags_HorizontalScrollbar)) {
        ImGui::PushFont(a.mono, 0);
        ImGuiListClipper clip;
        clip.Begin((int)r.bitRows.size());
        while (clip.Step())
            for (int i = clip.DisplayStart; i < clip.DisplayEnd; i++) ImGui::TextUnformatted(r.bitRows[(size_t)i].c_str());
        ImGui::PopFont();
    }
    ImGui::EndChild();
}

void tab(App& a) {
    subNav("sigreader", S.view, {tr("Signal"), tr("Bits")});
    if (S.view == 0) signalView(a);
    else bitsView(a);
}

resexp::Table exportTable(const SigReaderTelemetry& t) {
    resexp::Table x;
    x.cols = {"seen_utc", "kind", "keying", "baud", "shift_hz", "offset_hz", "code", "text"};
    for (const auto& r : t.results)
        x.add({clockText(r.when), r.frame ? "frame" : "signal", r.keying, resexp::num(r.symbolRate, 2), resexp::num(r.shiftHz, 0), resexp::num(r.carrierHz, 0), r.code, r.text},
              (double)r.when);
    return x;
}

void list(App& a) {
    const SigReaderTelemetry& t = a.rx.sigreader;
    if (ImGui::Button(tr("Clear"))) a.engine.sigReader().clearResults();
    ImGui::SameLine();
    static std::string note;
    resexp::saveButton([&] { return exportTable(t); }, "sigreader", note, "svsr");
    if (!note.empty()) { ImGui::PushTextWrapPos(0); ImGui::TextDisabled("%s", tr(note.c_str())); ImGui::PopTextWrapPos(); }
    if (t.results.empty()) {
        ImGui::PushTextWrapPos(0);
        ImGui::TextDisabled("%s", tr("Signals that were read and frames that passed their check appear here."));
        ImGui::PopTextWrapPos();
        return;
    }
    if (ImGui::BeginChild("##srlist", ImVec2(0, 0))) {
        for (size_t i = t.results.size(); i-- > 0;) {   // newest first
            const auto& r = t.results[i];
            ImGui::Separator();
            ImGui::PushFont(a.mono, 0);
            ImGui::PushTextWrapPos(0);
            ImGui::TextDisabled("%s  %s  %.6g Bd  %s", clockText(r.when).c_str(), r.keying.c_str(), std::round(r.symbolRate * 10) / 10, r.code.c_str());
            if (!r.text.empty()) ImGui::TextUnformatted(r.text.c_str());
            ImGui::PopTextWrapPos();
            ImGui::PopFont();
        }
    }
    ImGui::EndChild();
}

void receiver(App& a) {
    if (!live(a)) { ImGui::TextDisabled("%s", idleText(a)); return; }
    const SigReaderTelemetry& t = a.rx.sigreader;
    const Telemetry& r = t.read;
    const bool on = t.state == 2;
    kvRow(a, tr("state"), "%s", stateText(t.state));
    kvRow(a, tr("width"), "%s", widthText(t.widthHz).c_str());
    char b[64] = "-";
    // where in that width it looks: the signal's own band once it is found
    if (t.state != 0 && r.bandWidthHz > 0) snprintf(b, sizeof b, tr("%s wide, at %+.0f Hz"), widthText(std::round(r.bandWidthHz / 10) * 10).c_str(), r.bandOffsetHz);
    kvRow(a, tr("reads in"), "%s", b);
    snprintf(b, sizeof b, "-");
    if (on) snprintf(b, sizeof b, "%+.0f Hz", t.cfoHz);
    kvRow(a, tr("offset"), "%s", b);
    snprintf(b, sizeof b, "-");
    if (on) snprintf(b, sizeof b, "%.0f Hz", r.bandwidthHz);
    kvRow(a, tr("signal width"), "%s", b);
    snprintf(b, sizeof b, "-");
    if (on) snprintf(b, sizeof b, "%.0f %%", r.confidence * 100);
    kvRow(a, tr("how sure"), "%s", b);
    snprintf(b, sizeof b, "-");
    if (on) snprintf(b, sizeof b, "%.0f %%", r.quality * 100);
    kvRow(a, tr("point quality"), "%s", b);
    snprintf(b, sizeof b, "-");
    if (on && r.burstPeriodSec > 0) snprintf(b, sizeof b, "%.0f ms / %.0f ms", r.burstLengthSec * 1e3, r.burstPeriodSec * 1e3);
    kvRow(a, tr("bursts"), "%s", b);
    kvRow(a, tr("bit order"), "%s", on && !r.streamName.empty() ? r.streamName.c_str() : "-");
    kvRow(a, tr("frames"), "%llu", (unsigned long long)t.blocksOk);
    kvRow(a, tr("input"), "%.3f Msps", t.inputRate / 1e6);
}

// the reader's own width: presets or any typed value (the band it looks in, around the tuned frequency)
void tuner(App&, bool& retune) {
    const double now = sigReaderWidthHz();
    auto set = [&](double hz) {
        if (!(hz >= 100) || std::fabs(hz - now) < 0.5) return;
        plat::prefs().setD("sigreaderWidthHz", hz);
        retune = true;
    };
    helpHint(tr("Width"), tr("The band the reader looks in, around the tuned frequency. The strongest signal in it is found by itself and read in its own band. When another signal is stronger, make the width narrower. Choose a preset or type any value: 800 Hz, 6.25k, 0.05 MHz."));
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::BeginCombo("##srwidth", widthText(now).c_str())) {
        for (const auto& w : kWidths)
            if (ImGui::Selectable(w.name, std::fabs(w.hz - now) < 0.5)) set(w.hz);
        ImGui::EndCombo();
    }
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::InputTextWithHint("##srown", tr("other width"), S.own, sizeof S.own, ImGuiInputTextFlags_EnterReturnsTrue)) {
        const std::string s = S.own;
        const double mhz = parseWidthMhz(S.own);
        const bool unit = s.find_first_of("kKhHmM") != std::string::npos;
        set(unit ? mhz * 1e6 : mhz);   // a bare number is Hz here
        S.own[0] = 0;
    }
}

void synth(App& a, bool& changed) {
    const char* names[] = {tr("Teletype text"), tr("Packet frames"), tr("Fixed-length frames"), tr("Bursts")};
    int w = std::max(0, std::min(3, (int)a.tune.synth.modeOpt[0]));
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::Combo("##srsynth", &w, names, 4)) { a.tune.synth.modeOpt[0] = w; changed = true; }
}

void status(App& a) {
    const bool on = live(a);
    const SigReaderTelemetry& t = a.rx.sigreader;
    StatusPanel panel;
    statusIqLamp(a);
    lamp(tr("Signal"), !on ? 0 : t.state == 2 ? 1 : t.state == 1 ? 2 : 0); flowNext(10 * gUi);
    lamp(tr("Read"), !on || t.state != 2 ? 0 : t.dataValid ? 1 : 2);
    statusState(a, on, [&] { return std::string(dect2::sigReaderSummary(t)); });
}

void summary(const App& a, std::string& l1, std::string& l2) {
    l1 = tr("Unknown signal reader");
    if (live(a)) l2 = dect2::sigReaderSummary(a.rx.sigreader);
}

} // namespace

double sigReaderWidthHz() {
    const double hz = plat::prefs().getD("sigreaderWidthHz", kDefaultWidthHz);
    return hz >= 100 && std::isfinite(hz) ? hz : kDefaultWidthHz;
}

extern const ModeUi kSigReaderUi;
const ModeUi kSigReaderUi = {
    .sideTitle = "RESULTS",
    .tabName = "Signal",
    .tabIcon = Ic::Pulse,
    .tab = tab,
    .receiver = receiver,
    .list = list,
    .status = status,
    .summary = summary,
    .tuner = tuner,
    .synth = synth,
};
