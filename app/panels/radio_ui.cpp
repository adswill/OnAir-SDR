// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The "Radio settings" section under the gain controls: the radio's own settings its driver lists (DeviceInfo::settings: frequency
// correction, direct sampling, notch filters, gain modes, ...), only those the selected radio has. The values live in a.tune.radio, are
// saved per radio (app_state.cpp: syncRadioSettings / saveRadioSettings) and reach a running radio at once (a retune); one that takes
// effect when the radio is opened restarts a running receiver. A value set back to its default is dropped, so the driver does what it always did.
#include "setting_row_ui.h"
#include "../station/station_loc.h"
#include "dect2/common/exit_stop.h"
#include "../app.h"
#include "../ui/ui_common.h"
#include "dect2/common/thread_name.h"
#include <atomic>
#include <mutex>
#include <thread>
#include "dect2/source/converter.h"
#include "dect2/source/if_receiver.h"
#include "dect2/selfcal/selfcal.h"
#include "dect2/selfcal/ppmcal.h"
#include "dect2/source/icom_r8600.h"
#include "dect2/sweep/station_health.h"
#include <cmath>
#include <map>

namespace {

// one setting; true when its value changed (the new value is in v, "" = back to the default)
bool settingRow(const RadioSetting& r, std::string& v, bool vertical) {
    const std::string cur = v.empty() ? r.def : v;
    bool changed = false;
    ImGui::PushID(r.key.c_str());
    const float w = (vertical ? 150 : 170) * gUi;
    switch (r.type) {
    case RadioSetting::Bool:
        changed = settingui::drawBool(r.label.c_str(), cur, v);
        break;
    case RadioSetting::Choice:
        ImGui::TextDisabled("%s", r.label.c_str());
        if (ImGui::IsItemHovered() && !r.help.empty()) ImGui::SetTooltip("%s", r.help.c_str());
        ImGui::SetNextItemWidth(w);
        changed = settingui::drawChoice("##v", r, cur, v);
        break;
    case RadioSetting::Number: {
        // typed values are taken when the field is left (not at every key); the step buttons take effect at once
        static std::map<std::string, double> editing;
        auto it = editing.find(r.key);
        double val = it != editing.end() ? it->second : atof(cur.c_str());
        ImGui::TextDisabled("%s", r.label.c_str());
        if (ImGui::IsItemHovered() && !r.help.empty()) ImGui::SetTooltip("%s", r.help.c_str());
        ImGui::SetNextItemWidth(w);
        const std::string fmt = settingui::numberFormat(r);
        if (ImGui::InputDouble("##v", &val, r.step > 0 ? r.step : 0.0, r.step > 0 ? r.step * 10 : 0.0, fmt.c_str())) editing[r.key] = val;
        changed = settingui::finishNumberEdit(editing, r.key, r, cur, v);
        break;
    }
    case RadioSetting::Text: {
        // typed text is taken when the field is left (not at every key)
        static std::map<std::string, std::string> editing;
        auto it = editing.find(r.key);
        const std::string shown = it != editing.end() ? it->second : cur;
        ImGui::TextDisabled("%s", r.label.c_str());
        if (ImGui::IsItemHovered() && !r.help.empty()) ImGui::SetTooltip("%s", r.help.c_str());
        char buf[512];
        snprintf(buf, sizeof buf, "%s", shown.c_str());
        ImGui::SetNextItemWidth(w);
        if (ImGui::InputText("##v", buf, sizeof buf, r.secret ? ImGuiInputTextFlags_Password : 0)) editing[r.key] = buf;
        changed = settingui::finishTextEdit(editing, r.key, cur, v);
        break;
    }
    }
    if (r.type == RadioSetting::Bool && ImGui::IsItemHovered() && !r.help.empty()) ImGui::SetTooltip("%s", r.help.c_str());
    ImGui::PopID();
    return settingui::clearIfDefault(r, v, changed);
}

// "IF output of another receiver" (if_receiver.h): the IF, how the receiver is tuned, and how the link to it is doing. True when a setting changed.
bool ifReceiverUi(App& a) {
    using namespace dect2;
    bool changed = false;
    auto& R = a.tune.radio;
    auto get = [&](const char* k, const char* def) { auto it = R.find(k); return it != R.end() ? it->second : std::string(def); };
    auto put = [&](const char* k, const std::string& v, const char* def) { if (v.empty() || v == def) R.erase(k); else R[k] = v; changed = true; };
    // typed numbers are taken when the field is left: every one of them retunes
    auto mhzField = [&](const char* label, const char* key, double cur, const char* fmt) {
        static std::map<std::string, double> editing;
        double v = editing.count(key) ? editing[key] : cur;
        ImGui::SetNextItemWidth(140 * gUi);
        if (ImGui::InputDouble(label, &v, 0, 0, fmt)) editing[key] = v;
        if (!ImGui::IsItemDeactivated()) return 0.0;
        const bool edited = editing.erase(key) > 0;
        return edited && v > 0 && std::fabs(v - cur) > 1e-7 ? v : 0.0;
    };
    const double dial = settingsRetuneCentreHz(a);
    const double ifMhz = atof(get(convKeyIf(), settingui::numberText(kDefaultIfMhz).c_str()).c_str());
    if (const double v = mhzField(tr("IF (MHz)"), convKeyIf(), ifMhz, "%.6f"); v > 0) put(convKeyIf(), settingui::numberText(v), settingui::numberText(kDefaultIfMhz).c_str());
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("The centre of the receiver's IF output, from its manual. 21.4 MHz is usual for monitoring receivers."));

    const std::string ctl = get(convKeyControl(), "net");
    const bool onServer = serverRadio(a);   // the receiver is beside the server: where it is, is set there
    int ci = ctl == "rig" ? 1 : ctl == "hand" ? 2 : 0;
    const char* ways[3] = {tr("R&S receiver over the network (SCPI)"), tr("Receiver through Hamlib"), tr("By hand")};
    ImGui::SetNextItemWidth(260 * gUi);
    if (ImGui::Combo(tr("Tuned by"), &ci, ways, 3)) {
        put(convKeyControl(), ci == 1 ? "rig" : ci == 2 ? "hand" : "net", "net");
        if (ci == 2) R[convKeyShown()] = settingui::numberText(dial / 1e6);
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("How the other receiver is tuned. The first two do it for you and follow its tuning knob. By hand: you turn the receiver and type what it shows."));
    if (ci == 0) {
        static std::map<std::string, std::string> editing;
        const std::string cur = get(convKeyAddress(), "");
        const auto it = editing.find(convKeyAddress());
        char buf[256];
        snprintf(buf, sizeof buf, "%s", (it != editing.end() ? it->second : cur).c_str());
        ImGui::BeginDisabled(onServer);
        ImGui::SetNextItemWidth(260 * gUi);
        if (ImGui::InputTextWithHint(tr("Receiver's address"), "192.168.1.50:5555", buf, sizeof buf)) editing[convKeyAddress()] = buf;
        if (ImGui::IsItemDeactivated() && editing.erase(convKeyAddress()) > 0 && cur != buf) put(convKeyAddress(), buf, "");
        ImGui::EndDisabled();
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) ImGui::SetTooltip("%s", tr("The receiver's network address, with :port when it is not 5555. Remote control must be allowed in the receiver."));
        if (!ifReceiverAddressOk(convKeyAddress(), get(convKeyAddress(), ""))) ImGui::TextColored(pal::warnAmber(), "%s", tr("This is not an address. Example: 192.168.1.50:5555"));
    } else if (ci == 1) {
        const std::string cur = get(convKeyRig(), "");
        std::string shown = cur.empty() ? tr("choose a receiver") : cur;
        for (const auto& r : a.hamlibRigs) if (hamlibRigSerial(r.model, r.path, r.baud) == cur) shown = hamlibRigDeviceName(r);
        ImGui::BeginDisabled(onServer);
        ImGui::SetNextItemWidth(260 * gUi);
        if (ImGui::BeginCombo("##ifrxrig", shown.c_str())) {
            for (const auto& r : a.hamlibRigs) {
                const std::string s = hamlibRigSerial(r.model, r.path, r.baud);
                ImGui::PushID(s.c_str());
                if (ImGui::Selectable(hamlibRigDeviceName(r).c_str(), s == cur)) put(convKeyRig(), s, "");
                ImGui::PopID();
            }
            if (ImGui::Selectable(tr("Add Hamlib rig…"))) a.hamlibAddOpen = true;
            ImGui::EndCombo();
        }
        ImGui::EndDisabled();
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) ImGui::SetTooltip("%s", tr("The receivers in your Hamlib list. OnAir SDR only sets and reads the frequency, it never transmits."));
    } else {
        const double shown = atof(get(convKeyShown(), settingui::numberText(dial / 1e6).c_str()).c_str());
        if (const double v = mhzField(tr("The receiver shows (MHz)"), convKeyShown(), shown, "%.6f"); v > 0) {
            put(convKeyShown(), settingui::numberText(v), "");
            a.freqMhz = v;   // the receiver was turned, so what is heard is there now
            a.tune.centerHz = v * 1e6;
            a.engine.setDecodeShiftHz(0);
            savePrefsSoon(a);
        }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Type the frequency on the receiver's display each time you turn it. OnAir SDR then shows the true frequency."));
    }

    const double dialNow = settingsRetuneCentreHz(a);   // a number typed above moved it
    const Converter c = converterFromRadio(R, dialNow);
    const double rx = ci == 2 ? atof(get(convKeyShown(), "0").c_str()) * 1e6 : dialNow;
    ImGui::PushTextWrapPos(0);
    ImGui::TextColored(pal::accent(), tr("receiver %.10g MHz -> radio %.10g MHz%s"), rx / 1e6, c.rfToIf(dialNow) / 1e6, c.inverts() ? tr("  (mirrored: I/Q swapped)") : "");
    if (ci == 2) {
        const double rate = a.engine.sampleRate() > 0 ? a.engine.sampleRate() : a.tune.sampleRate;
        if (!c.reachable(dialNow) || std::fabs(dialNow - rx) > rate / 2)
            ImGui::TextColored(pal::warnAmber(), tr("Far from the receiver's frequency. Turn the receiver to %.6f MHz and type it above."), dialNow / 1e6);
    } else if (!onServer) {
        const IfRxState st = a.engine.ifReceiver();
        if (st.phase == IfRxState::Off) ImGui::TextDisabled("%s", tr("The receiver is tuned as soon as you press Play."));
        else if (st.phase == IfRxState::Connecting) ImGui::TextDisabled("%s", tr("Connecting to the receiver..."));
        else if (st.phase == IfRxState::Up) ImGui::TextColored(pal::okGreen(), tr("Connected, the receiver is on %.6f MHz"), st.hz / 1e6);
        else ImGui::TextColored(pal::badRed(), "%s", tr("No link to the receiver, trying again:"));
        if (!st.status.empty()) ImGui::TextColored(pal::warnAmber(), "%s", tr(st.status.c_str()));
    }
    ImGui::PopTextWrapPos();
    return changed;
}

// The converter in front of the radio (converter.h): up-converter or LNB. The app then works with the frequency at the antenna; the radio
// is tuned to the IF. Stored in a.tune.radio under the conv.* keys, so it is saved per radio with the other settings. True when it changed.
bool converterUi(App& a, bool vertical) {
    (void)vertical;
    using namespace dect2;
    bool changed = false;
    auto& R = a.tune.radio;
    auto get = [&](const char* k, const char* def) { auto it = R.find(k); return it != R.end() ? it->second : std::string(def); };
    auto put = [&](const char* k, const std::string& v, const char* def) { if (v.empty() || v == def) R.erase(k); else R[k] = v; changed = true; };
    ImGui::Separator();
    ImGui::TextUnformatted(tr("Converter (up-converter / LNB)"));
    const std::string id = get(convKeyPreset(), "none");
    const ConverterPreset* cur = findConverterPreset(id);
    if (!cur) cur = &converterPresets()[0];
    ImGui::SetNextItemWidth(260 * gUi);
    if (ImGui::BeginCombo("##convpreset", tr(cur->name))) {
        for (const auto& p : converterPresets()) {
            if (ImGui::Selectable(tr(p.name), &p == cur)) {
                put(convKeyPreset(), p.id, "none");
                R.erase(convKeyLo()); R.erase(convKeyMode()); R.erase(convKeyPpm());
                if (p.custom) { R[convKeyLo()] = "125"; R[convKeyMode()] = "add"; }
            }
        }
        ImGui::EndCombo();
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Show and tune the frequency at the antenna while the radio is tuned to what the converter outputs."));
    if (std::string(cur->id) == "hamitdown") {
        ImGui::PushTextWrapPos(0);
        ImGui::TextDisabled("%s", tr("Ham It Down: 1500 MHz down-converter for about 1.5 to 3 GHz (2.4 GHz, 2.3/3.4 GHz). Connect it between the antenna and the radio; the radio sees RF - 1500 MHz. Below 1500 MHz is not supported."));
        ImGui::PopTextWrapPos();
    }
    const bool ifrx = std::string(cur->id) == ifReceiverPreset();
    if (ifrx) {
        ImGui::SameLine();
        helpHint(tr("How to connect it"), tr("Run a cable from the IF output of the receiver (a socket marked IF OUT or 21.4 MHz) to the antenna input of this radio. The receiver gets the antenna. Tune in OnAir SDR as usual: the receiver goes to that frequency, this radio stays on the IF, and the frequency shown is the true one. Start with a low gain, an IF output can be strong."));
        changed |= ifReceiverUi(a);
    }
    if (cur->custom) {
        double lo = atof(get(convKeyLo(), "125").c_str());
        ImGui::SetNextItemWidth(120 * gUi);
        if (ImGui::InputDouble(tr("LO (MHz)"), &lo, 0, 0, "%.6f") && lo >= 0) put(convKeyLo(), settingui::numberText(lo), "");
        const std::string m = get(convKeyMode(), "add");
        int mi = m == "sub" ? 1 : m == "high" ? 2 : 0;
        const char* names[3] = {tr("Up: radio = RF + LO"), tr("Down, LO below: radio = RF - LO"), tr("Down, LO above: radio = LO - RF (mirrored)")};
        ImGui::SetNextItemWidth(300 * gUi);
        if (ImGui::Combo("##convmode", &mi, names, 3)) put(convKeyMode(), mi == 1 ? "sub" : mi == 2 ? "high" : "add", "");
    }
    if (cur->hasPpm) {
        double ppm = atof(get(convKeyPpm(), "0").c_str());
        ImGui::SetNextItemWidth(120 * gUi);
        if (ImGui::InputDouble(tr("LO correction (ppm)"), &ppm, 0, 0, "%.3f")) put(convKeyPpm(), settingui::numberText(ppm), "0");
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("How far the converter's oscillator runs fast (positive) or slow. The LO used is LO x (1 + ppm / 1e6)."));
    }
    if (std::string(cur->id) != "none") {
        bool inv = get(convKeyInvert(), "0") == "1";
        if (ImGui::Checkbox(tr("Mirror the spectrum (swap I and Q)"), &inv)) put(convKeyInvert(), inv ? "1" : "", "");
        if (ifrx) {
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Switch this on when a signal above the tuned frequency shows up below it. Some receivers put out a mirrored IF."));
            return changed;
        }
        const Converter c = converterFromRadio(R);
        const double rf = a.freqMhz * 1e6;
        char b[256];
        if (c.active) {
            snprintf(b, sizeof b, tr("antenna %.6g MHz -> %s LO %.6g -> radio %.6g MHz%s"), rf / 1e6, c.mode == Converter::Add ? tr("up-converter") : tr("LNB"),
                     c.effLoHz() / 1e6, c.rfToIf(rf) / 1e6, c.inverts() ? tr("  (mirrored: I/Q swapped)") : "");
            ImGui::PushTextWrapPos(0);
            ImGui::TextColored(ImVec4(0.55f, 0.85f, 1.0f, 1.0f), "%s", b);
            if (!c.reachable(rf)) ImGui::TextColored(ImVec4(1.0f, 0.6f, 0.3f, 1.0f), "%s", tr("This frequency is not reachable through the converter."));
            ImGui::PopTextWrapPos();
        } else ImGui::TextDisabled("%s", tr("Set the LO above 0 MHz."));
    }
    return changed;
}

// ---- Calibrate frequency: the frequency self-calibration dialog (selfcal.h, ppmcal.h, docs/self-calibration.md)
struct CalState {
    std::unique_ptr<selfcal::LiveCal> live;
    selfcal::Wizard wiz{0.05, 180};   // 1-sigma 0.05 ppm = a 95 % interval under 0.1 ppm
    selfcal::Store store;
    selfcal::PpmAverager avg;         // the finished measurements of this session (several stations / repeats)
    selfcal::DriftTrack drift;        // the optional 10 minute track
    bool loaded = false, open = false, running = false, quick = false, tracking = false;
    int method = 0;                   // 0 FM station, 1 ATSC pilot, 2 time signal / AM carrier, 3 manual
    int fmIdx = 0, atscIdx = 0, timeIdx = 0;
    bool useTuned = true;             // FM: the station the receiver is tuned to
    double carrierMhz = 0;            // 2: a typed AM carrier (MHz), 0 = use the list
    double manExpMhz = 0, manObsMhz = 0;
    double t0 = 0;
    double basePpm = 0;               // the radio's ppm setting while measuring (the result is the error left on top of it)
    selfcal::Estimate result;
    selfcal::QuickResult quickRes;
    bool haveQuick = false, subCarrier = false;
    std::string serial;
};
CalState& cal() { static CalState c; return c; }

void calStop(App& a) {
    CalState& c = cal();
    if (c.running) a.engine.setIqTap(nullptr);
    c.running = false;
}

// the chosen reference: nominal frequency (Hz) and whether it is a sub-carrier
bool calReference(const App& a, double& hz, bool& sub) {
    CalState& c = cal();
    static const auto fm = selfcal::fmChannels();
    static const auto at = selfcal::atscChannels();
    static const auto tm = selfcal::timeCarriers();
    if (c.method == 0) {
        sub = true;
        hz = c.useTuned ? a.freqMhz * 1e6 : fm[std::max(0, std::min((int)fm.size() - 1, c.fmIdx))].nominalHz;
    } else if (c.method == 1) {
        sub = false; hz = at[std::max(0, std::min((int)at.size() - 1, c.atscIdx))].nominalHz;
    } else {
        sub = false;
        hz = c.carrierMhz > 0 ? c.carrierMhz * 1e6 : tm[std::max(0, std::min((int)tm.size() - 1, c.timeIdx))].nominalHz;
    }
    return hz > 0;
}

void calStart(App& a, const std::string& serial, bool quick, bool tracking) {
    CalState& c = cal();
    auto it = a.tune.radio.find("ppm");
    c.basePpm = it != a.tune.radio.end() ? atof(it->second.c_str()) : 0;
    c.serial = serial;
    c.result = selfcal::Estimate();
    c.quick = quick; c.tracking = tracking; c.haveQuick = false;
    double hz = 0; bool sub = false;
    if (!calReference(a, hz, sub)) return;
    c.subCarrier = sub;
    if (std::fabs(hz - a.freqMhz * 1e6) > 1.0 && !(c.method == 0 && c.useTuned)) {   // tune to the chosen reference
        a.freqMhz = hz / 1e6;
        if (a.engine.running()) { a.tune.centerHz = hz; retuneDial(a); }
    }
    c.live.reset(new selfcal::LiveCal(c.method == 0 ? selfcal::LiveCal::FmStation : selfcal::LiveCal::Carrier, hz));
    c.wiz = (quick || tracking) ? selfcal::Wizard(0.3, 60) : selfcal::Wizard(0.05, 180);
    c.wiz.start();
    c.t0 = ImGui::GetTime();
    selfcal::LiveCal* lc = c.live.get();
    App* ap = &a;
    a.engine.setIqTap([lc, ap](const std::complex<float>* x, size_t n, double rate) {
        lc->push(x, n, rate, ap->freqMhz * 1e6 - ap->engine.offsetHz());
    });
    c.running = true;
}

void calHistoryPlot(const std::vector<selfcal::Entry>& h) {
    const float w = std::max(200.f, ImGui::GetContentRegionAvail().x), hgt = 90 * gUi;
    const ImVec2 p0 = ImGui::GetCursorScreenPos();
    ImGui::Dummy(ImVec2(w, hgt));
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + hgt), IM_COL32(20, 24, 30, 255));
    if (h.size() < 2) return;
    double lo = 1e9, hi = -1e9;
    for (const auto& e : h) { lo = std::min(lo, e.ppm - e.sigmaPpm); hi = std::max(hi, e.ppm + e.sigmaPpm); }
    if (hi - lo < 0.5) { const double m = 0.5 * (hi + lo); lo = m - 0.25; hi = m + 0.25; }
    const double t0 = h.front().utc, t1 = std::max(h.back().utc, t0 + 1);
    std::vector<ImVec2> pts;
    for (const auto& e : h) {
        const float x = p0.x + 6 + (float)((e.utc - t0) / (t1 - t0)) * (w - 12);
        const float y = p0.y + hgt - 6 - (float)((e.ppm - lo) / (hi - lo)) * (hgt - 12);
        pts.push_back(ImVec2(x, y));
        dl->AddLine(ImVec2(x, y - (float)(e.sigmaPpm / (hi - lo)) * (hgt - 12)), ImVec2(x, y + (float)(e.sigmaPpm / (hi - lo)) * (hgt - 12)), IM_COL32(120, 160, 200, 200));
    }
    dl->AddPolyline(pts.data(), (int)pts.size(), IM_COL32(110, 220, 140, 255), 0, 1.5f);
    for (const auto& q : pts) dl->AddCircleFilled(q, 2.5f, IM_COL32(110, 220, 140, 255));
    char b[48];
    snprintf(b, sizeof b, "%+.2f", hi); dl->AddText(ImVec2(p0.x + 8, p0.y + 2), IM_COL32(170, 170, 170, 255), b);
    snprintf(b, sizeof b, "%+.2f", lo); dl->AddText(ImVec2(p0.x + 8, p0.y + hgt - 16), IM_COL32(170, 170, 170, 255), b);
}

// a finished full measurement: into the history of this radio (kept in the preferences, per radio key)
void calRecord(App& a, const std::string& serial, const selfcal::Estimate& e) {
    CalState& c = cal();
    selfcal::Entry en;
    en.serial = serial; en.utc = (double)utcNowOf(a); en.ppm = c.basePpm + e.ppm; en.sigmaPpm = e.sigmaPpm; en.source = e.source;
    c.store.add(en);
    plat::prefs().setS("selfcal.hist", c.store.toText());
    plat::prefs().flush();
}

// the dialog; true when it changed the radio's ppm setting
// From a known carrier (moved here from the Station health window): a sweep around the carrier gives the radio's clock error in ppm
struct CarrierCal {
    dect2::StaticThread th;
    std::atomic<bool> cancel{false}, running{false};
    std::mutex mu;
    dect2::sweep::PpmResult ppm;
    bool have = false;
    std::string msg;
    float mhz = 0;
    std::string radioKey;   // of the radio it measures
};
CarrierCal& carrierCal() { static CarrierCal c; return c; }

void carrierWorker(DeviceInfo dev, TuneSettings t, double carrierHz) {
    using namespace dect2::sweep;
    CarrierCal& s = carrierCal();
    std::string err;
    PpmResult pp;
    IqSweepSource src(dev, t);
    if (src.open(err)) {
        SweepConfig sc;
        sc.startHz = carrierHz - 100e3; sc.stopHz = carrierHz + 100e3; sc.binHz = 1e3; sc.dwellSec = 0.3; sc.settleSec = HealthConfig().settleSec;
        Sweep sw;
        if (runSweep(src, sc, sw, err, &s.cancel)) pp = frequencyError(sw, carrierHz, 50e3);
        src.close();
    }
    std::lock_guard<std::mutex> l(s.mu);
    if (!err.empty() && err != "cancelled") s.msg = err;
    s.ppm = pp; s.have = !s.cancel.load();
    s.running = false;
}

void carrierStop() {
    CarrierCal& s = carrierCal();
    s.cancel = true;
    if (s.th.joinable()) s.th.join();
    s.running = false;
}
const dect2::exitstop::AtExit gCarrierStop(carrierStop);

void carrierStart(App& a) {
    CarrierCal& s = carrierCal();
    if (s.running) return;
    if (s.th.joinable()) s.th.join();
    if (s.mhz <= 0) { s.msg = tr("Type the carrier's frequency first"); return; }
    if (a.devIdx < 0 || a.devIdx >= (int)a.devices.size() || !a.devices[(size_t)a.devIdx].isRadio()) { s.msg = tr("Pick a radio first (the test signal and files cannot be measured)"); return; }
    if (a.engine.running()) a.engine.stop();   // the receiver stops while it measures
    DeviceInfo dev = a.devices[(size_t)a.devIdx];
    TuneSettings t = a.tune;
    t.sampleRate = 10e6;
    if (dev.maxRateHz > 0) t.sampleRate = std::min(t.sampleRate, dev.maxRateHz);
    t.bandwidthMhz = t.sampleRate / 1e6;
    const double hz = (double)s.mhz * 1e6;
    t.centerHz = hz;
    s.cancel = false; s.running = true; s.msg.clear(); s.have = false;
    s.radioKey = radioKeyOf(dev);
    s.th = dect2::namedThread("onair-carrier", carrierWorker, dev, t, hz);
}

bool calibrateDialog(App& a, const DeviceInfo& d) {
    CalState& c = cal();
    bool changed = false;
    if (!c.loaded) { c.store.fromText(plat::prefs().getS("selfcal.hist", "")); c.loaded = true; c.manExpMhz = a.freqMhz; c.manObsMhz = a.freqMhz; }
    const std::string serial = radioKeyOf(d);   // the radio's own key (its serial when it has one): history and the stored ppm are per radio
    if (c.open) { ImGui::OpenPopup(trw("Frequency calibration")); c.open = false; }
    ImGui::SetNextWindowSize(ImVec2(470 * gUi, 0), ImGuiCond_Appearing);
    bool keep = true;
    if (!ImGui::BeginPopupModal(trw("Frequency calibration"), &keep, ImGuiWindowFlags_AlwaysAutoResize)) return false;
    helpHint(tr("Measure this radio's clock error"), tr("Measures how far this radio's clock is off against a signal of known frequency and sets the ppm correction for this radio. Let the radio warm up for about 10 minutes first."));
    const bool conv = converterFromRadio(a.tune.radio).active;
    bool hasPpm = false;
    for (const auto& r : d.settings) if (r.key == "ppm") hasPpm = true;
    if (conv) ImGui::TextColored(ImVec4(1, 0.6f, 0.3f, 1), "%s", tr("Not with a converter in front of the radio."));
    else if (!a.engine.running() && !c.running && c.method != 3) ImGui::TextColored(ImVec4(1, 0.6f, 0.3f, 1), "%s", tr("Start the receiver first."));
    if (!hasPpm) ImGui::TextColored(ImVec4(1, 0.6f, 0.3f, 1), "%s", tr("This radio has no frequency correction setting: the result cannot be applied."));
    ImGui::BeginDisabled(c.running);
    static const char* kMethods[] = {"FM station (stereo pilot)", "ATSC pilot (US TV channel)", "Time signal or AM carrier", "Manual: type what you see"};
    ImGui::SetNextItemWidth(260 * gUi);
    if (ImGui::BeginCombo(tr("Method"), tr(kMethods[c.method]))) {
        for (int i = 0; i < 4; i++)
            if (ImGui::Selectable(tr(kMethods[i]), c.method == i)) { c.method = i; c.wiz = selfcal::Wizard(0.05, 180); c.result = selfcal::Estimate(); c.haveQuick = false; }
        ImGui::EndCombo();
    }
    {
        static const auto fm = selfcal::fmChannels();
        static const auto at = selfcal::atscChannels();
        static const auto tm = selfcal::timeCarriers();
        if (c.method == 0) {
            ImGui::Checkbox(tr("The station the receiver is tuned to"), &c.useTuned);
            if (!c.useTuned) {
                ImGui::SetNextItemWidth(260 * gUi);
                if (ImGui::BeginCombo("##calfm", fm[c.fmIdx].label.c_str())) {
                    for (int i = 0; i < (int)fm.size(); i++) if (ImGui::Selectable(fm[i].label.c_str(), c.fmIdx == i)) c.fmIdx = i;
                    ImGui::EndCombo();
                }
            }
        } else if (c.method == 1) {
            ImGui::SetNextItemWidth(260 * gUi);
            if (ImGui::BeginCombo("##calat", at[c.atscIdx].label.c_str())) {
                for (int i = 0; i < (int)at.size(); i++) if (ImGui::Selectable(at[i].label.c_str(), c.atscIdx == i)) c.atscIdx = i;
                ImGui::EndCombo();
            }
        } else if (c.method == 2) {
            ImGui::SetNextItemWidth(260 * gUi);
            if (ImGui::BeginCombo("##caltm", c.carrierMhz > 0 ? tr("Typed carrier") : tm[c.timeIdx].label.c_str())) {
                for (int i = 0; i < (int)tm.size(); i++) if (ImGui::Selectable(tm[i].label.c_str(), c.carrierMhz <= 0 && c.timeIdx == i)) { c.timeIdx = i; c.carrierMhz = 0; }
                ImGui::EndCombo();
            }
            ImGui::SetNextItemWidth(120 * gUi);
            ImGui::InputDouble(tr("or an AM carrier of known frequency (MHz, 0 = list)"), &c.carrierMhz, 0, 0, "%.6f");
        }
    }
    ImGui::EndDisabled();
    ImGui::PushTextWrapPos(450 * gUi);
    // one short line per method; the full explanation sits behind (?)
    const char* methodShort = c.method == 0 ? tr("Repeat on two or three strong stations.")
                            : c.method == 1 ? tr("A main carrier: accurate to a fraction of a ppm.")
                            : c.method == 2 ? tr("Exact, if the radio reaches the frequency.")
                            : nullptr;
    const char* methodLong = c.method == 0 ? tr("A station's pilot is not always exact: repeat on two or three stations. Strong, steady stations are best.")
                           : c.method == 1 ? tr("The ATSC pilot sits 309.44 kHz above the lower channel edge; the radio is tuned to it. A main carrier, accurate to a fraction of a ppm.")
                           : c.method == 2 ? tr("Time stations and long/medium-wave broadcast carriers are exact. The radio must reach the frequency (direct sampling or an upconverter below 24 MHz).")
                           : nullptr;
    if (methodShort) {
        ImGui::TextDisabled("%s", tr(methodShort));
        ImGui::SameLine();
        if (ImGui::SmallButton("?##calmethod")) ImGui::OpenPopup("calmethodhelp");
        if (ImGui::BeginPopup("calmethodhelp")) {
            ImGui::PushTextWrapPos(ImGui::GetFontSize() * 28);
            ImGui::TextUnformatted(tr(methodLong));
            ImGui::PopTextWrapPos();
            ImGui::EndPopup();
        }
    }
    ImGui::PopTextWrapPos();

    char b[240];
    if (c.method == 3) {
        ImGui::SetNextItemWidth(130 * gUi); ImGui::InputDouble(tr("Expected frequency (MHz)"), &c.manExpMhz, 0, 0, "%.6f");
        ImGui::SetNextItemWidth(130 * gUi); ImGui::InputDouble(tr("Observed frequency (MHz)"), &c.manObsMhz, 0, 0, "%.6f");
        if (ImGui::Button(tr("Compute"))) {
            selfcal::Estimate e;
            e.valid = true; e.ppm = selfcal::ppmFromObserved(c.manExpMhz * 1e6, c.manObsMhz * 1e6); e.sigmaPpm = 0.1; e.source = "manual";
            auto it = a.tune.radio.find("ppm");
            c.basePpm = it != a.tune.radio.end() ? atof(it->second.c_str()) : 0;
            c.subCarrier = false; c.serial = serial; c.result = e; c.haveQuick = false; c.quick = false; c.tracking = false;
            c.wiz = selfcal::Wizard(1.0, 1.0);
            c.wiz.start();
            c.wiz.update(e, 1.0);   // a typed pair needs no integration: the wizard goes straight to Done
            calRecord(a, serial, e);
            c.avg.add(c.basePpm + e.ppm, 0.3);
        }
        ImGui::SameLine();
        ImGui::PushTextWrapPos(450 * gUi);
        ImGui::TextDisabled("%s", tr("Type the frequency a signal shows with the present setting, and the frequency it should have."));
        ImGui::PopTextWrapPos();
    }

    if (c.running) {
        const double sec = ImGui::GetTime() - c.t0;
        const auto e = c.live->estimate();
        const auto st = c.wiz.update(e, sec);
        if (!a.engine.running() || conv) { calStop(a); c.wiz.start(); c.tracking = false; }
        else if (st == selfcal::Wizard::Done || st == selfcal::Wizard::Failed) {
            calStop(a);
            if (st == selfcal::Wizard::Done) {
                c.result = c.wiz.result();
                if (c.quick) { c.quickRes = selfcal::quickCheck(c.result.ppm, c.result.sigmaPpm); c.haveQuick = true; }
                else if (c.tracking) {
                    const double now = ImGui::GetTime();
                    c.drift.add(now, c.basePpm + c.result.ppm, c.result.sigmaPpm);
                    if (!c.drift.finished(now) && a.engine.running()) calStart(a, serial, false, true);   // the next point
                    else c.tracking = false;
                } else {
                    calRecord(a, serial, c.result);
                    c.avg.add(c.basePpm + c.result.ppm, std::max(0.02, c.result.sigmaPpm));
                }
            } else c.tracking = false;
        }
        ImGui::ProgressBar((float)c.wiz.progress(), ImVec2(-1, 0));
    }
    switch (c.wiz.stage()) {
    case selfcal::Wizard::Idle: ImGui::TextUnformatted(tr("Ready.")); break;
    case selfcal::Wizard::Searching: ImGui::TextUnformatted(tr("Looking for a reference signal.")); break;
    case selfcal::Wizard::Integrating:
        snprintf(b, sizeof b, tr("Measuring: %+.2f ppm, uncertainty %.2f ppm."), c.wiz.result().ppm, c.wiz.result().sigmaPpm); ImGui::TextUnformatted(tr(b)); break;
    case selfcal::Wizard::Done:
        snprintf(b, sizeof b, tr("Done: %+.2f ppm (95%% interval +-%.2f ppm)."), c.wiz.result().ppm, 1.96 * c.wiz.result().sigmaPpm); ImGui::TextUnformatted(tr(b)); break;
    case selfcal::Wizard::Failed: ImGui::TextUnformatted(tr("No usable reference signal was found.")); break;
    }
    if (c.haveQuick) ImGui::TextColored(c.quickRes.verdict == selfcal::QuickVerdict::Good ? ImVec4(0.5f, 1, 0.5f, 1) : ImVec4(1, 0.7f, 0.3f, 1), "%s", c.quickRes.text.c_str());
    if (c.method != 3) {
        ImGui::BeginDisabled(conv || (!a.engine.running() && !c.running));
        if (!c.running) {
            if (ImGui::Button(tr("Start"))) { c.drift.reset(); calStart(a, serial, false, false); }
            ImGui::SameLine();
            if (ImGui::Button(tr("Quick check"))) { c.drift.reset(); calStart(a, serial, true, false); }
            if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) ImGui::SetTooltip("%s", tr("A short measurement with the present correction: does it still hold? Nothing is stored."));
            ImGui::SameLine();
            if (ImGui::Button(tr("Track drift (10 min)"))) { c.drift.reset(); calStart(a, serial, false, true); }
            if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) ImGui::SetTooltip("%s", tr("Measure every minute or so for 10 minutes and draw the drift: shows when the radio has warmed up."));
        } else if (ImGui::Button(tr("Stop"))) { calStop(a); c.wiz.start(); c.tracking = false; }
        ImGui::EndDisabled();
    }
    if (c.drift.size() > 0) {
        std::vector<selfcal::Entry> dv;
        for (size_t i = 0; i < c.drift.size(); i++) { selfcal::Entry e; e.utc = c.drift.time(i); e.ppm = c.drift.ppm(i); e.sigmaPpm = c.drift.sigma(i); dv.push_back(e); }
        ImGui::TextUnformatted(tr("Drift track (ppm over time)"));
        calHistoryPlot(dv);
        ImGui::TextDisabled("%s", c.drift.note().c_str());
    }
    if (!c.running && !c.tracking && !c.quick && c.wiz.stage() == selfcal::Wizard::Done && c.result.valid) {
        const double np = c.basePpm + c.result.ppm;
        const auto san = selfcal::checkPpm(np, selfcal::Tcxo::Unknown, c.subCarrier, 1.96 * c.result.sigmaPpm);
        for (const auto& n : san.notes) { ImGui::PushTextWrapPos(450 * gUi); ImGui::TextColored(ImVec4(1, 0.7f, 0.3f, 1), "%s", n.c_str()); ImGui::PopTextWrapPos(); }
        if (c.avg.count() > 1) {
            snprintf(b, sizeof b, tr("%d measurements this session: %+.2f ppm, 95%% interval +-%.2f ppm."), c.avg.count(), c.avg.mean(), c.avg.ci95());
            ImGui::TextDisabled("%s", tr(b));
        }
        ImGui::BeginDisabled(!san.accepted || !hasPpm);
        snprintf(b, sizeof b, tr("Apply %+.2f ppm to this radio"), np);
        if (ImGui::Button(b)) {
            selfcal::applyPpm(a.tune.radio, np);
            saveRadioSettings(a);   // stored with this radio's settings, which come back with the radio
            changed = true;
            c.wiz = selfcal::Wizard(0.05, 180);
            c.result = selfcal::Estimate();
        }
        ImGui::EndDisabled();
    }
    {
        auto it = a.tune.radio.find("ppm");
        snprintf(b, sizeof b, tr("Current setting: %.2f ppm"), it != a.tune.radio.end() ? atof(it->second.c_str()) : 0.0);
        ImGui::TextDisabled("%s", tr(b));
    }
    {
        CarrierCal& k = carrierCal();
        const bool run = k.running.load();
        if (k.th.joinable() && !run) k.th.join();
        ImGui::Separator();
        ImGui::TextColored(pal::heading(), "%s", tr("From a known carrier"));
        ImGui::BeginDisabled(run);
        ImGui::SetNextItemWidth(110 * gUi);
        ImGui::InputFloat(tr("Carrier MHz"), &k.mhz, 0, 0, "%.4f");
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
            ImGui::SetTooltip("%s", tr("A carrier whose frequency you trust (an ATSC pilot, a cell tower's beacon, a time signal). The report gives the radio's clock error in ppm from it. Leave at 0 to skip."));
        ImGui::EndDisabled();
        ImGui::SameLine();
        if (ImGui::Button(tr(run ? "Stop" : "Measure"))) { if (run) carrierStop(); else carrierStart(a); }
        if (run) ImGui::TextDisabled("%s", tr("Measuring..."));
        std::lock_guard<std::mutex> l(k.mu);
        if (!k.msg.empty()) ImGui::TextColored(pal::warnAmber(), "%s", k.msg.c_str());
        if (k.have && !run) {
            if (k.ppm.valid) ImGui::Text(tr("Clock error: %+.2f ppm (%+.0f Hz at %.4f MHz)"), k.ppm.ppm, k.ppm.errorHz, k.ppm.expectedHz / 1e6);
            else ImGui::TextDisabled("%s", tr("No carrier found at the frequency given"));
        }
    }
    const auto h = c.store.history(serial);
    ImGui::Separator();
    if (h.empty()) ImGui::TextDisabled("%s", tr("No measurements of this radio yet."));
    else {
        ImGui::TextUnformatted(tr("History of this radio (ppm)"));
        calHistoryPlot(h);
        double dr = 0;
        if (c.store.drift(serial, 3600, dr)) { snprintf(b, sizeof b, tr("Drift: %+.3f ppm per minute"), dr); ImGui::TextDisabled("%s", tr(b)); }
    }
    if (ImGui::Button(tr("Close"))) keep = false;
    if (!keep) { calStop(a); c.tracking = false; carrierStop(); ImGui::CloseCurrentPopup(); }
    ImGui::EndPopup();
    return changed;
}

}   // namespace

bool carrierReleaseRadio(const std::string& radioKey) {
    CarrierCal& s = carrierCal();
    if (!s.running.load() || s.radioKey != radioKey) return false;
    carrierStop();
    return true;
}

// Analyse > Calibrate frequency: opens the dialog; calibrateFrequencyDraw() (once per frame, draw_ui.cpp) draws it for the selected radio
void calibrateFrequencyOpen(App&) { cal().open = true; }
void calibrateFrequencyDraw(App& a) {
    if (a.devIdx < 0 || a.devIdx >= (int)a.devices.size()) { cal().open = false; return; }
    const DeviceInfo& d = a.devices[a.devIdx];
    if (!d.isRadio()) { cal().open = false; return; }
    syncRadioSettings(a);
    if (calibrateDialog(a, d) && a.engine.running()) { a.tune.centerHz = settingsRetuneCentreHz(a); a.engine.retune(a.tune); }
}

// The Icom IC-R8600's I/Q port needs Icom's own FX2 firmware, which OnAir cannot ship: the user imports it once (like a voice codec).
static void icomFirmwareUi(App& a) {
    static bool have = false;
    static double checkedAt = -10;
    static std::string note;
    static bool noteOk = false;
    const double now = ImGui::GetTime();
    if (now - checkedAt > 2.0) { have = dect2::icom::firmwareInstalled(); checkedAt = now; }
    ImGui::Separator();
    ImGui::TextUnformatted(tr("Icom IC-R8600 firmware"));
    if (have) ImGui::TextColored(pal::okGreen(), "%s", tr("Firmware found."));
    else ImGui::TextColored(pal::warnAmber(), "%s", tr("Needs Icom firmware, see ?"));
    if (ImGui::Button(tr("Import Icom firmware..."))) {
        const std::string f = plat::openFileDialog();
        if (!f.empty()) {
            std::string where, err;
            noteOk = dect2::icom::importFirmwareFile(f, where, err);
            note = noteOk ? std::string(tr("Firmware stored in ")) + where : err;
            a.engine.log(noteOk ? "Icom firmware imported" : "Icom firmware not imported: " + err);
            checkedAt = -10;
            if (noteOk) a.devicesDirty = true;
        }
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Choose IC-R8600_usb_iq.spt (or spt_seq.json). OnAir SDR converts it, checks its SHA-256 and keeps a copy in your OnAir SDR folder."));
    ImGui::SameLine();
    if (ImGui::SmallButton("?##icomfw")) ImGui::OpenPopup("icomfwhelp");
    if (ImGui::BeginPopup("icomfwhelp")) {
        ImGui::PushTextWrapPos(ImGui::GetFontSize() * 30);
        ImGui::TextUnformatted(tr("Icom IC-R8600 (I/Q)"));
        ImGui::Separator();
        ImGui::TextWrapped("%s", tr("The I/Q OUT USB port of the IC-R8600 has no program of its own: it needs Icom's firmware each time it is plugged in. "
                                    "OnAir SDR cannot include it (it is Icom's), so you bring the file once."));
        ImGui::Spacing();
        ImGui::TextDisabled("%s", tr("Where to get it"));
        ImGui::TextWrapped("%s", tr("Install Icom's free \"USB I/Q Package for HDSDR\" on a Windows PC. It puts IC-R8600_usb_iq.spt in "
                                    "C:\\Windows\\System32\\IC-R8600\\ . Copy that file to this computer and choose Import Icom firmware."));
        ImGui::Spacing();
        ImGui::TextDisabled("%s", tr("What OnAir SDR does"));
        ImGui::TextWrapped("%s", tr("It converts the file, checks it against the Icom package (SHA-256), keeps a copy in your OnAir SDR folder and writes it into the "
                                    "radio's USB RAM when you start (nothing is flashed to the radio). Connect the I/Q OUT USB port, not the control port. Receive only."));
        ImGui::Spacing();
        ImGui::TextDisabled("%s", tr("Windows, Linux"));
        ImGui::TextWrapped("%s", tr("Windows: install the WinUSB driver (Zadig) for USB IDs 0C26:0022 and 0C26:0023, and close HDSDR. "
                                    "Linux: OnAir SDR's udev rules cover both. This driver has not been tried on a real radio yet: please report how it goes."));
        ImGui::Spacing();
        ImGui::TextDisabled("%s", tr("Credit"));
        ImGui::TextWrapped("%s", tr("Driver written from the work of Topol (in collaboration with AI, MIT) and Pieter Ibelings (ic-r8600-usb-iq, MIT)."));
        ImGui::PopTextWrapPos();
        ImGui::EndPopup();
    }
    if (!note.empty()) ImGui::TextWrapped("%s", tr(note.c_str()));
}

void radioSettingsUi(App& a, bool vertical) {
    if (a.devIdx < 0 || a.devIdx >= (int)a.devices.size()) return;
    DeviceInfo& d = a.devices[(size_t)a.devIdx];
    if (!d.isRadio()) return;
    if (d.kind == DeviceInfo::Soapy) soapyLearnRanges(d);   // the driver's settings are known once the radio was opened
    syncRadioSettings(a);
    int changedN = 0;
    for (const auto& r : d.settings) if (a.tune.radio.count(r.key)) changedN++;
    if (a.tune.radio.count(dect2::convKeyPreset())) changedN++;
    if (a.tune.radio.count("decim")) changedN++;
    char title[64];
    snprintf(title, sizeof title, changedN ? tr("Radio settings (%d changed)###radioset") : tr("Radio settings###radioset"), changedN);
    bool open = false;
    if (vertical) {
        ImGui::SetNextItemOpen(false, ImGuiCond_FirstUseEver);
        open = ImGui::TreeNodeEx(title, ImGuiTreeNodeFlags_SpanAvailWidth);
    } else {   // a one-line bar: a button with the settings in a popup (the caller places it)
        if (ImGui::SmallButton(tr(changedN ? "Radio settings*" : "Radio settings"))) ImGui::OpenPopup("##radiosetpop");
        if (ImGui::IsItemHovered()) ImGui::SetTooltip(tr("%s: frequency correction and the other settings of this radio"), title);
        open = ImGui::BeginPopup("##radiosetpop");
    }
    settingui::SoapyProbe& probe = settingui::radioSoapyProbe();
    if (!open) { probe.clearTried(); return; }   // a failed probe retries the next time the panel is opened
    bool restart = false, retune = false;
    const bool server = serverRadio(a), known = !server || serverRadioInfo(a).valid;   // an OnAir server: its radio's settings, shown and changed over the link (#1021)
    if (!known) {
        const auto rc = a.engine.remote();
        ImGui::TextDisabled("%s", !rc ? tr("Press Play to connect: the settings of the server's radio\nshow up here then.")
                                      : rc->status().valid && rc->status().radioSeq < 0 ? tr("This server is older than 5.6: the settings of its radio\ncan only be changed on the server.")
                                                                                        : tr("Loading the settings of the server's radio..."));
    } else if (server) {
        const dect2::RadioInfo& si = serverRadioInfo(a);
        ImGui::SetNextItemWidth(260 * gUi);
        if (ImGui::BeginCombo(tr("Radio on the server"), si.device.c_str())) {
            for (const auto& o : si.devices) {
                ImGui::PushID(o.first);
                if (ImGui::Selectable(o.second.c_str(), o.first == si.deviceIndex) && o.first != si.deviceIndex) if (const auto rc = a.engine.remote()) rc->setDevice(o.first);
                ImGui::PopID();
            }
            ImGui::EndCombo();
        }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("The server runs one radio at a time: everyone who listens to it hears the one chosen here."));
    }
    if (known) for (const auto& r : d.settings) {
        auto it = a.tune.radio.find(r.key);
        std::string v = it != a.tune.radio.end() ? it->second : std::string();
        if (!settingRow(r, v, vertical)) continue;
        if (v.empty()) a.tune.radio.erase(r.key); else a.tune.radio[r.key] = v;
        saveRadioSettings(a);
        if (r.restart) restart = true; else retune = true;
    }
    if (d.board == "icr8600") icomFirmwareUi(a);
    if (known && converterUi(a, vertical)) { saveRadioSettings(a); retune = true; }
    if (known && (d.kind == DeviceInfo::HackRF || d.kind == DeviceInfo::Soapy || d.kind == DeviceInfo::Native)) {   // #233: decimation in OnAir, for radios that are poor at low sample rates
        static const int kDec[] = {1, 2, 4, 8, 16};
        const int cur = dect2::radioDecimation(a.tune);
        char lb[48];
        const int fits = dect2::fittingDecimation(a.tune, a.tune.sampleRate, d.maxRateHz > 0 ? d.maxRateHz : d.kind == DeviceInfo::HackRF ? 20e6 : 0);
        if (fits < cur) snprintf(lb, sizeof lb, "%d x → %d x", cur, fits);   // what this radio can run at the rate chosen
        else if (cur > 1) snprintf(lb, sizeof lb, "%d x", cur); else snprintf(lb, sizeof lb, "%s", tr("Off"));
        ImGui::SetNextItemWidth(110 * gUi);
        if (ImGui::BeginCombo(tr("Decimate in OnAir SDR"), lb)) {
            for (int v : kDec) {
                char o[48];
                if (v > 1) snprintf(o, sizeof o, "%d x", v); else snprintf(o, sizeof o, "%s", tr("Off"));
                if (ImGui::Selectable(o, v == cur)) {
                    if (v > 1) a.tune.radio["decim"] = std::to_string(v); else a.tune.radio.erase("decim");
                    saveRadioSettings(a);
                    restart = true;
                }
            }
            ImGui::EndCombo();
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", tr("The radio runs this many times faster than the mode asks, and OnAir SDR filters the samples down to the mode's rate itself.\n"
                                       "For radios that are poor at low sample rates (images, a weak anti-alias filter). Costs CPU and USB bandwidth;\n"
                                       "the radio's highest rate still applies. Off: the radio runs at the mode's rate."));
    }
    {
        bool hasPpm = false;
        for (const auto& r : d.settings) if (r.key == "ppm") hasPpm = true;
        if (hasPpm && !server) {   // the calibration measures the I/Q, which stays on the server
            if (ImGui::SmallButton(tr("Calibrate..."))) cal().open = true;
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Measure this radio's frequency error against an FM station or a carrier of known frequency"));
        }
    }
    stationloc::radioRow(a);
    if (stationloc::radioIsElsewhere()) receiverPositionFields(a);
    {   // the level offset of this radio, for the spectrum in dBm (plots.cpp): only the picture changes, the radio is not touched
        float off = dbmOffset(a);
        ImGui::SetNextItemWidth((vertical ? 150 : 170) * gUi);
        if (ImGui::InputFloat(tr("dBm offset (dB)"), &off, 0.5f, 5.f, "%+.1f")) setDbmOffset(a, std::max(-200.f, std::min(200.f, off)));
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Added to a level in dBFS to give dBm for this radio: feed a known signal into the antenna port and set the difference. Used when the spectrum shows dBm (Spectrum button on the plot)."));
    }
    if (d.kind == DeviceInfo::Soapy && d.settings.size() <= 1) {   // a host, a port or a password can be edited before Play
        const std::string key = d.serial.empty() ? d.soapyArgs : d.serial;
        if (!a.engine.running()) probe.start(d, key);
        if (probe.busy()) ImGui::TextDisabled("%s", tr("Loading driver settings..."));
        else ImGui::TextDisabled("%s", tr("The driver's own settings show up here\nonce this radio has been started."));
    }
    if (vertical) ImGui::TreePop(); else ImGui::EndPopup();
    if (!a.engine.running() || server) return;   // the next start takes them; the server retunes or restarts its radio itself
    if (restart) { a.engine.log("radio setting changed: restarting the radio"); startReceiver(a); }
    else if (retune) { a.tune.centerHz = settingsRetuneCentreHz(a); a.engine.retune(a.tune); }
}
