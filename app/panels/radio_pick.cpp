// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The radio for a mode: with two or more radios connected, choosing a mode moves to a free radio that can receive it when the selected one cannot, and the
// mode list judges all of them. The rules are in core/src/station/station.cpp (docs/STATION-3.8.md); this file maps them to the device list.
#include "../app.h"
#include <algorithm>
#include "dect2/engine/device_claims.h"
#include "dect2/engine/mode_tuning.h"
#include "dect2/engine/rate_choice.h"
#include "dect2/station/station.h"
#include "dect2/hdr/hdr_rx.h"
#include "dect2/drm/drm_rx.h"

using namespace dect2;
namespace st = dect2::station;

namespace {

struct Set {
    std::vector<st::Radio> radios;
    std::vector<int> dev;       // radios[i] is a.devices[dev[i]]
    std::vector<bool> busy;     // held by another receiver
    int current = -1;           // the selected one, -1: the test signal, a file, a sound card
};

Set radiosOf(const App& a) {
    Set s;
    const std::string prefId = plat::prefs().getS("preferredRadio", "");
    for (int i = 0; i < (int)a.devices.size(); i++) {
        const DeviceInfo& d = a.devices[(size_t)i];
        if (!d.isRadio() || !d.canReceive) continue;
        st::Radio r;
        r.id = radioPreferenceKey(d, a.devices);
        const std::string key = radioKeyOf(d);
        r.converter = converterFromRadio(key == a.radioKey ? a.tune.radio : savedRadioSettings(key));
        r.name = d.name; r.minHz = d.minFreqHz; r.maxHz = d.maxFreqHz; r.maxRateHz = rateLimitsOf(d).maxHz;
        r.autoPick = d.autoPickable() || (i == a.devIdx && !d.tunesAtDial());   // the selected radio is judged like any other
        r.preferred = d.autoPickable() && (a.preferredRadioIdx >= 0 ? i == a.preferredRadioIdx : !prefId.empty() && prefId == r.id);   // #1050: user's preferred/primary SDR
        if (i == a.devIdx) s.current = (int)s.radios.size();
        const int h = deviceHolderOther(d, a.rxId);
        s.radios.push_back(r); s.dev.push_back(i); s.busy.push_back(h != 0);
    }
    return s;
}

// the mode list asks for every visible row of a frame: one look at the devices per frame and receiver
const Set& radiosThisFrame(const App& a) {
    static Set s; static int frame = -1, rx = -1;
    if (frame != ImGui::GetFrameCount() || rx != a.rxId) { s = radiosOf(a); frame = ImGui::GetFrameCount(); rx = a.rxId; }
    return s;
}

double minRateForMode(const App& a, const ModeDef& m, double mhz) {
    const int stdMode = m.family >= 6 ? m.family + 2 : m.family == 1 ? 3 : m.family == 2 ? 4 : m.family == 3 ? 5 : m.family == 4 ? 6 : m.family == 5 ? 7 : a.stdMode;
    if (stdMode == 23) return hdrMinSampleRate(mhz);
    if (stdMode == 12) return mhz >= 30.0 ? kDrmPlusMinRateHz : minSampleRateFor(12, 0);
    if (stdMode == 10 && m.family == a.family && a.atvNbtv) return modeMinSampleRate(a);
    if (stdMode == 10 && !a.atvNbtv && (a.atvFm || a.atvWide)) return 16e6;
    double bwMhz = 8.0;
    if (m.family == 0) bwMhz = kBw[std::clamp(a.bwIdx, 0, (int)(sizeof kBw / sizeof *kBw) - 1)].mhz;
    else if (m.family == 1 || m.family == 3) bwMhz = 6.0;
    else if (m.family == 4) bwMhz = a.isdbtBwMhz > 0 ? (double)a.isdbtBwMhz : 8.0;
    else if (m.family == 7) bwMhz = a.dtmbAuto ? 8.0 : (double)a.dtmbBwMhz;
    return std::max(m.minRateMsps * 1e6, minSampleRateFor(stdMode, bwMhz));
}

st::ModeNeed needOf(const App& a, const ModeDef& m, double mhz) {
    if (!(mhz > 0)) mhz = m.bandMinMhz;
    return {mhz * 1e6, minRateForMode(a, m, mhz)};
}

const char* missingText(st::Missing m) {
    switch (m) {
    case st::Missing::RadioRange: return tr("no radio here reaches this frequency");
    case st::Missing::RadioRate: return tr("needs a radio with a higher sample rate");
    case st::Missing::NoRadioFree: return tr("no free radio connected");
    }
    return "";
}

}  // namespace

bool radiosFit(const App& a, const ModeDef& m, bool& ok, std::string& reason) {
    const Set& s = radiosThisFrame(a);
    if (s.radios.size() < 2 || s.current < 0) return false;
    const st::Verdict v = st::assess(s.radios, needOf(a, m, m.bandMinMhz), s.busy);
    ok = v.ok;
    reason.clear();
    for (st::Missing x : v.missing) { if (!reason.empty()) reason += ", "; reason += missingText(x); }
    return true;
}

std::string radioUseLine(const App& a, const ModeDef& m) {
    const Set& s = radiosThisFrame(a);
    if (s.radios.size() < 2 || s.current < 0) return std::string();
    const st::Verdict v = st::assess(s.radios, needOf(a, m, m.bandMinMhz), s.busy);
    return v.ok ? s.radios[(size_t)v.radio].name : std::string();
}

void radioAutoPick(App& a, bool onlyIfBusy, double checkFreqMhz) {
    {   // 5.3: the old window had its own switch for this
        auto& p = plat::prefs();
        if (!p.getB("myStationAuto", true)) { p.setB("modeKeepRadio", true); p.setB("myStationAuto", true); }
        if (p.getB("modeKeepRadio", false)) return;   // #868: the radio is kept
    }
    Set s = radiosOf(a);
    if (s.radios.size() < 2 || s.current < 0) return;   // the test signal or a file stay what they are
    // a Hamlib rig (IC-7300 ...) is chosen by the user and hears audio at 48 kHz: judged by the IQ rate a mode asks for it would always lose to an SDR (#707)
    if (a.devices[(size_t)a.devIdx].tunesAtDial()) return;
    if (checkFreqMhz > 0 && std::none_of(s.radios.begin(), s.radios.end(), [](const st::Radio& r) { return r.preferred; })) return;
    if (onlyIfBusy && !s.busy[(size_t)s.current]) return;   // Start never overrules a radio that is free
    modeInfoFill();
    const ModeDef* cur = nullptr;
    for (const auto& m : allModes()) if (modeSelected(a, m)) { cur = &m; break; }
    if (!cur) return;
    const double freqMhz = checkFreqMhz > 0 ? checkFreqMhz : a.freqMhz;
    const st::ModeNeed n = needOf(a, *cur, freqMhz);
    const int mode = engineStd(a);
    const ModeTuning* mt = modeTuning(mode);
    for (size_t i = 0; i < s.radios.size(); ++i) {
        st::Radio& r = s.radios[i];
        if (!r.autoPick || s.busy[i]) continue;
        const auto& dv = a.devices[(size_t)s.dev[i]];
        const auto tune = previewRadioTune(a, dv, n.freqHz * 1e-6);
        // The engine adds the narrow-mode shift, then subtracts the automatic DC offset
        // before applying the converter. The running source keeps its negotiated offset.
        const bool keepRunning = checkFreqMhz > 0 && (int)i == s.current && a.engine.running();
        const auto& effective = keepRunning ? a.tune : tune;
        const double up = mt ? tuneOffsetAt(*mt, effective.sampleRate, effective.signalBwMhz() * 1e6) : 0;
        if (keepRunning) r.tuneOffsetHz = up - a.engine.offsetHz();
        else {
            const auto offset = a.engine.startOffset(mode, dv, tune);
            r.tuneOffsetHz = up - (offset.plan.ok ? offset.plan.offsetHz : 0);
        }
    }
    const int want = st::pickRadio(s.radios, n, s.current, s.busy);
    if (want == s.current) return;
    a.devIdx = s.dev[(size_t)want];
    a.tune.biasTee = false;   // antenna power set for another radio is never carried over
    if (!a.engine.running()) a.engine.setDecodeShiftHz(0);   // #1050: stale decode shift never carries to the next start on another radio
    if (checkFreqMhz <= 0) a.engine.log("using " + s.radios[(size_t)want].name + " for this mode");
}
