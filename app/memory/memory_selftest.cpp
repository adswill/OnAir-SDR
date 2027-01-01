// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// --memory-selftest: applies memories to the receiver of a hidden run and checks the state (mode, sub-mode, frequency, options, gains), so the
// recall is tested through the real App without drawing anything or touching a radio. tests/app/run_memory_recall.cmake runs it from a
// renamed copy of the program with its own data and settings folders. Prints one line per check; the exit code is the number of failures.
#include "memory_options.h"
#include "mode_bookmark.h"
#include "dect2/audio/audio_cleanup.h"
#include "dect2/audio/voice_inversion.h"
#include "../state/state_internal.h"
#include "../state/receivers.h"
#include <cmath>
#include <cstdio>

namespace {
int fails = 0;
void check(bool ok, const char* what) { if (!ok) { fails++; printf("FAIL: %s\n", what); } }

const ModeDef* modeOfFamily(int family, const char* subId = nullptr) {
    for (const auto& m : allModes()) if (m.family == family && (!subId || (m.subId && !strcmp(m.subId, subId)))) return &m;
    return nullptr;
}
dect2::Memory mem(const ModeDef& md, uint64_t hz) {
    dect2::Memory m;
    m.name = md.name; m.freqHz = hz; m.mode = memoryModeKey(md); m.family = md.family; m.subId = md.subId ? md.subId : "";
    return m;
}
App& otherRx() { static App b; b.rxId = 2; b.family = 23; return b; }   // a second receiver, never started (an App is large: one for all checks)

// RX 2 next to RX 1: neither may change what belongs to the other
void receiversSelfTest(App& a) {
    App& b = otherRx();
    plat::Prefs& p = plat::prefs();
    a.fmDeemph = 75; a.specAvgSec = 1.5f; a.wf.minDb = -90; a.wf.maxDb = -40; a.freqMhz = 100.1;
    savePrefs(a);
    b.fmDeemph = 50; b.specAvgSec = 0.5f; b.wf.minDb = -120; b.wf.maxDb = -60; b.freqMhz = 153.35;
    savePrefsSoon(b); savePrefsFlush();   // the deferred save runs outside RX 2's turn
    check(p.getI("fmDeemph", 0) == 75 && p.getD("specAvg", 0) == 1.5 && p.getD("wfMin", 0) == -90 && p.getD("freqMhz", 0) == 100.1, "saving RX 2 leaves RX 1's settings alone");
    check(p.getI("rx2_fmDeemph", 0) == 50 && p.getD("rx2_wfMin", 0) == -120 && p.getD("rx2_freqMhz", 0) == 153.35, "RX 2 keeps its own");

    // the settings of the whole program, changed in a menu of RX 2
    windowPrefsCopy(a, b);
    b.uiTextScale = 1.5f; b.lightUi = true; b.perfOverlay = true; b.audioBoostDb = 12;
    savePrefs(b);
    check(p.getD("audioBoostDb", 9) != 12 && !p.has("rx2_audioBoostDb"), "RX 2 does not save them itself");
    check(windowPrefsCopy(b, a) && a.uiTextScale == 1.5f && a.lightUi && a.perfOverlay && a.audioBoostDb == 12, "they reach receiver 1");
    check(!windowPrefsCopy(b, a) && a.freqMhz == 100.1 && a.fmDeemph == 75, "and nothing else does");
    savePrefs(a);
    check(p.getI("uiTextScale", 100) == 150 && p.getI("lightUi", 0) == 1 && p.getD("audioBoostDb", 9) == 12, "receiver 1 saves them");
    a.uiTextScale = 1; a.lightUi = false; a.perfOverlay = false; a.audioBoostDb = 9;
    savePrefs(a);

    // the sound follows the receiver that is heard (RX 1, FM), not the one ticked last (RX 2, pagers)
    const int fam = a.family;
    a.family = 55; audioCleanupTick(a); voiceInversionTick(a);
    p.setB("vi.accepted", true); p.setB("vi.5.on", true);
    a.family = 5; audioCleanupTick(a); voiceInversionTick(a);
    const float level = dect2::AudioCleanupConfig::global().get().levelTargetDb;
    check(audioCleanupProfileOf(a) != audioCleanupProfileOf(b) && level == dect2::audioCleanupPreset(dect2::AudioProfile::WFM).levelTargetDb, "the cleanup settings of the heard mode");
    audioCleanupTick(b); voiceInversionTick(b);
    check(dect2::AudioCleanupConfig::global().get().levelTargetDb == level, "RX 2 does not change the cleanup of RX 1's sound");
    check(dect2::VoiceInversionConfig::global().get().on, "nor its voice inversion");
    p.setB("vi.accepted", false); p.setB("vi.5.on", false);
    a.family = fam;

    // both receivers go to ATSC: both scan its 6 MHz channels
    for (int f : {0, 1}) { setFamilyFlags(a, f); setFamilyFlags(b, f); }
    check(a.scanCfg.stepMHz == 6 && a.scanCfg.startMHz == 473, "ATSC: RX 1 scans the 6 MHz raster");
    check(b.scanCfg.stepMHz == 6 && b.scanCfg.startMHz == 473, "ATSC: RX 2 too");
    setFamilyFlags(a, fam); setFamilyFlags(b, 23);

    // RX 1 on an OnAir server, RX 2 on a local radio
    a.server.info.valid = true; a.server.sentHz = 1e8;
    remoteSync(b);
    check(serverRadioInfo(a).valid && a.server.sentHz == 1e8 && !serverRadioInfo(b).valid, "RX 2 without a server leaves RX 1's server link alone");
    a.server = {};

    // the notches go to an engine when they change, not again each time another receiver had its turn
    dect2::Notch nt; nt.rfHz = 100e6;
    const std::string notch0 = a.notchText;
    a.notchText = dect2::NotchBank::toText({nt}); notchSync(a);
    check(a.engine.notches().size() == 1, "a notch reaches the engine");
    a.engine.setNotches({});
    notchSync(b); notchSync(a);
    check(a.engine.notches().empty(), "RX 2's turn does not make RX 1 set its notches again");
    a.notchText = notch0; notchSync(a);

    // nor its noise blanker, and receiver 1 alone switches the verbose log
    const bool nb = a.nbOn, verbose = a.verboseLog;
    b.nbOn = !a.nbOn; b.nbThr = a.nbThr + 1; b.specOverlap = a.specOverlap < 0 ? 0.5f : -1.f;   // another choice than receiver 1's: shared memory would show
    syncSpectrumEngine(a);
    a.engine.setNoiseBlanker(!nb, a.nbThr, a.nbWidthUs);
    syncSpectrumEngine(b); syncSpectrumEngine(a);
    check(a.engine.noiseBlankerOn() == !nb, "RX 2's turn does not make RX 1 set its blanker again");
    a.engine.setNoiseBlanker(nb, a.nbThr, a.nbWidthUs);
    a.verboseLog = true; b.verboseLog = false;
    syncSpectrumEngine(a); syncSpectrumEngine(b);
    check(dect2::verboseLogging(), "RX 2 does not switch the verbose log");
    a.verboseLog = verbose; syncSpectrumEngine(a);

    // each receiver's signal density counts its own zoom frames (both are at frame 7 here)
    for (App* r : {&a, &b}) {
        r->specDensity = r->specZoomFft = true;
        r->zd.plan.on = true; r->zd.plan.bins = 64; r->zd.plan.rateHz = 1e6; r->zd.plan.binHz = 1e6 / 64;
        r->zd.view.assign(64, -80.f); r->zd.cMhz = 100; r->zd.frameT = 1; r->zd.lastSeq = 7;
        r->dens.reqLo = r->dens.reqHi = 100;
        densityIngest(*r, 1);
    }
    check(a.densZoomSeq == 7 && b.densZoomSeq == 7, "RX 2 takes its own zoom frame");
    a.zd = {}; b.zd = {};
}

// the menus of a real second receiver, through the same scope as its turn and as a workspace block
void receiverTurnSelfTest(App& a) {
    plat::Prefs& p = plat::prefs();
    static App* two = nullptr;
    two = addReceiver();
    check(two != nullptr, "a second receiver opens");
    if (!two) return;
    const std::string favs = a.modeFavs;
    receiverDraw(two->rxId, [](App& r) { r.modeFavs = "menu"; });
    savePrefsFlush();
    check(a.modeFavs == "menu" && p.getS("modeFavs", "") == "menu", "a menu of RX 2 reaches receiver 1, which saves it");
    {   ReceiverScope turn(*two);
        { ReceiverScope block(a); a.modeFavs = "block1"; }
    }
    savePrefsFlush();
    check(a.modeFavs == "block1" && p.getS("modeFavs", "") == "block1", "a block of RX 1 in RX 2's turn keeps its change");
    {   ReceiverScope turn(a);
        { ReceiverScope block(*two); two->modeFavs = "block2"; }
    }
    savePrefsFlush();
    check(a.modeFavs == "block2" && p.getS("modeFavs", "") == "block2", "a block of RX 2 in RX 1's turn keeps its change");
    a.modeFavs = favs; savePrefs(a);
}
}  // namespace

int memorySelfTest(App& a) {
    fails = 0;
    std::string note;
    check(!a.engine.running(), "the self test runs without a radio");
    const ModeDef* fm = modeOfFamily(5);
    const ModeDef* gen = modeOfFamily(55);
    const ModeDef* dtmb = modeOfFamily(7);
    const ModeDef* pager = modeOfFamily(23);
    check(fm && gen && dtmb && pager, "the modes the test needs are in this build");
    if (!(fm && gen && dtmb && pager)) return fails;

    // FM: frequency, options, gains
    {
        const int dtmbBefore = a.dtmbBwMhz;   // the settings of an earlier run may have set it
        dect2::Memory m = mem(*fm, 100100000);
        m.options["fmDeemph"] = "75"; m.options["fmMono"] = "1"; m.options["fmChanKhz"] = "180"; m.options["dtmbBwMhz"] = dtmbBefore == 6 ? "8" : "6";   // the last one belongs to another mode: ignored
        m.hasGain = true; m.lna = 8; m.vga = 16; m.amp = false; m.gainDb = 12;
        check(memoryRecallApp(a, m, true, note), "recall FM");
        check(a.family == 5 && a.fmMode, "FM: the mode is selected");
        check(std::fabs(a.freqMhz - 100.1) < 1e-9 && std::llround(a.tune.centerHz) == 100100000, "FM: frequency");
        check(a.fmDeemph == 75 && a.fmMono && a.fmChanKhz == 180, "FM: options");
        check(a.tune.lnaDb == 8 && a.tune.vgaDb == 16 && !a.tune.ampOn && a.tune.gainDb == 12, "FM: gains");
        check(a.dtmbBwMhz == dtmbBefore, "an option of another mode is not applied");
        const dect2::Memory c = memoryCapture(a);
        check(c.freqHz == 100100000 && c.mode == m.mode && c.options.at("fmDeemph") == "75" && c.options.count("dtmbBwMhz") == 0, "capture gives back what was applied");
    }
    // a frequency only keeps the mode and the options
    {
        dect2::Memory m = mem(*gen, 145500000);
        m.options["fmDeemph"] = "50";
        check(memoryRecallApp(a, m, false, note), "recall frequency only");
        check(a.family == 5 && std::fabs(a.freqMhz - 145.5) < 1e-9 && a.fmDeemph == 75, "frequency only: mode and options stay");
    }
    // the general receiver with its own state
    {
        dect2::Memory m = mem(*gen, 121500000);
        m.options["genDemod"] = "2"; m.options["genSquelch"] = "level"; m.options["genSquelchDb"] = "-72";
        check(memoryRecallApp(a, m, true, note), "recall general receiver");
        check(a.family == 55 && std::fabs(a.freqMhz - 121.5) < 1e-9, "general: mode and frequency");
        const dect2::Memory c = memoryCapture(a);
        check(c.freqHz == 121500000 && c.options.at("genDemod") == "2" && c.options.at("genSquelch") == "level" && c.options.at("genSquelchDb") == "-72", "general: options read back");
    }
    // DTMB 6 MHz, and a sub-mode
    {
        dect2::Memory m = mem(*dtmb, 474000000);
        m.options["dtmbBwMhz"] = "6";
        check(memoryRecallApp(a, m, true, note) && a.family == 7 && a.dtmbBwMhz == 6, "DTMB: width");
        dect2::Memory p = mem(*pager, 153350000);
        p.options["pagerNarrow"] = "1";
        check(memoryRecallApp(a, p, true, note) && a.family == 23 && a.pagerNarrow, "pager: mode and option");
        check(a.sub == subIndexOf(pager->subId) && std::fabs(a.freqMhz - 153.35) < 1e-9, "pager: sub-mode and frequency");
        check(memoryCapture(a).subId == (pager->subId ? pager->subId : ""), "capture keeps the sub-mode id");
    }
    // a bookmark opens a mode with the mode's own settings (mode_bookmark.h): WEFAX at 60 lines a minute, and back to the first one
    if (const ModeDef* fax = modeOfFamily(15, "wefax")) {
        plat::Prefs& p = plat::prefs();
        const long lpm0 = p.getI("marineLpm", 0);
        const bool send0 = p.getB("mapSend", false);
        check(memoryRecallApp(a, mem(*fax, 3853100), true, note) && a.family == 15, "WEFAX: mode");
        if (const ModeUi* mu = modeUi(15)) { modeset::Scope s(15); mu->tick(a); }
        dect2::Memory one = memoryCapture(a);
        check(modeSettingsCount(one.options) > 3 && one.options.count("set.marineLpm") == 1, "WEFAX: the bookmark keeps the mode's settings");
        dect2::Memory two = one;
        two.options["set.marineLpm"] = one.options["set.marineLpm"] == "i1" ? "i2" : "i1";
        two.options["set.mapSend"] = send0 ? "b0" : "b1";   // not a setting of this mode: must not be written
        check(memoryRecallApp(a, mem(*fm, 100100000), true, note) && a.family == 5, "away to FM");
        check(memoryRecallApp(a, two, true, note) && a.family == 15, "the second WEFAX bookmark");
        if (const ModeUi* mu = modeUi(15)) { modeset::Scope s(15); mu->tick(a); }
        check(memoryCapture(a).options["set.marineLpm"] == two.options["set.marineLpm"], "WEFAX: its setting is set");
        check(p.getB("mapSend", false) == send0, "a foreign setting in a bookmark is ignored");
        check(memoryRecallApp(a, one, true, note) && memoryCapture(a).options["set.marineLpm"] == one.options["set.marineLpm"], "WEFAX: the first one again, the mode open already");
        // a setting whose screen has not loaded yet waits for it, and a second receiver in another mode does not take it away
        dect2::Memory three = one;
        three.options["set.selfTestTab"] = "i7";
        check(memoryRecallApp(a, three, true, note), "WEFAX: a bookmark with a setting of a tab nobody opened");
        App& other = otherRx();
        modeSettingsFrame(other);
        static bool tabLoaded = false;
        { modeset::Scope s(15); modeset::Load once(tabLoaded); p.getI("selfTestTab", 0); }
        modeSettingsFrame(other); modeSettingsFrame(a);
        check(p.getI("selfTestTab", 0) == 7 && !tabLoaded, "the tab's setting is there when it opens");
        p.setI("marineLpm", lpm0);
    } else check(false, "WEFAX is in the mode list");
    // the settings the App keeps: TETRA's slot choice
    if (const ModeDef* tetra = modeOfFamily(46)) {
        check(memoryRecallApp(a, mem(*tetra, 390000000), true, note) && a.family == 46, "TETRA: mode");
        const int was = a.tetraSlotNum;
        a.tetraSlotNum = 3;
        const dect2::Memory t = memoryCapture(a);
        a.tetraSlotNum = 1;
        check(memoryRecallApp(a, t, true, note) && a.tetraSlotNum == 3, "TETRA: the slot of the bookmark");
        a.tetraSlotNum = was;
    }
    // a mode this build lacks changes nothing
    {
        const int fam = a.family; const double f = a.freqMhz;
        dect2::Memory m; m.name = "x"; m.freqHz = 50000000; m.mode = "no-such-mode";
        check(!memoryRecallApp(a, m, true, note) && !note.empty() && a.family == fam && a.freqMhz == f, "unknown mode: refused, nothing changed");
    }
    // the bank on its own file (the data folder is the test's)
    {
        dect2::MemoryBank& b = memoryBank();
        b.clear();
        b.add(mem(*fm, 93900000));
        memoryChanged();
        dect2::MemoryBank again;
        check(again.load(memoryFilePath()).loaded == 1 && memoryFilePath().find("memories.json") != std::string::npos, "the bank is saved as memories.json");
    }
    receiversSelfTest(a);
    receiverTurnSelfTest(a);
    printf(fails ? "memory selftest: %d failed\n" : "memory selftest: all passed\n", fails);
    return fails;
}
