// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Two receivers, each with its own Whole span state (app/state/wide_sync.h): a carrier picked in one stays picked, a follower stays on, and both
// engines get the switch, the volume and the mute. Volume and mute changed without a control of the desktop window reach every player.
#include "../../app/state/wide_sync.h"
#include <vector>
#include "../common/test_util.h"

struct Sound { float volume = 1; bool muted = false; void setVolume(float v) { volume = v; } void setMuted(bool m) { muted = m; } };
struct FakeEngine {
    Sound tv, dab, wide;
    bool voice = false, follow = false; int voiceCalls = 0, volumeCalls = 0, sel = 0, tunings = 0;
    Sound& player() { return tv; }
    Sound& dabAudio() { return dab; }
    void setWideFollow(bool on, const std::vector<double>&) { follow = on; }
    void setWideTuning(int) { tunings++; }
    void setWideVoice(bool on) { voice = on; voiceCalls++; }
    void setWideSelected(int id) { sel = id; }
    void setWideMuted(bool m) { wide.muted = m; }
    void setWideVolume(float v) { wide.volume = v; volumeCalls++; }
};
struct Rx {   // the members of App that are used
    int family = 0, wideSel = 0, wideTuning = 0;
    bool wideDecode = false, wideFollow = false, wideTuningDirty = true, muted = false;
    float volume = 1;
    WideSyncState wideSent;
    FakeEngine engine;
};

static void frame(Rx& a, Rx& b, bool onA = true, bool onB = true) {
    wideSyncStep(a, onA, true); soundSync(a);
    wideSyncStep(b, onB, true); soundSync(b);
}

int main() {
    {   // different modes
        Rx a, b; a.family = 9; b.family = 31;
        frame(a, b);
        a.wideSel = 3; b.wideFollow = true; b.engine.follow = true;
        for (int i = 0; i < 5; i++) frame(a, b);
        CHECK(a.wideSel == 3 && a.engine.sel == 3, "the picked carrier is lost: %d, engine %d", a.wideSel, a.engine.sel);
        CHECK(b.wideFollow && b.engine.follow, "the follower of the other receiver was switched off");
        CHECK(a.engine.voice && b.engine.voice, "Whole span on in one engine only");
        a.family = 21;   // another mode: its carriers are others
        frame(a, b, false);
        CHECK(a.wideSel == 0 && !a.wideDecode && !a.engine.voice && b.engine.voice, "a mode change did not stay with its receiver");
    }
    {   // the same mode in both
        Rx a, b; a.family = b.family = 49;
        for (int i = 0; i < 5; i++) frame(a, b);
        CHECK(a.wideDecode && b.wideDecode && a.engine.voice && b.engine.voice, "the second receiver has no Whole span");
        CHECK(a.engine.tunings == 1 && b.engine.tunings == 1, "the detector's settings are sent once");
    }
    {   // one on, one off: nothing is sent again in every frame
        Rx a, b; a.family = 9; b.family = 31;
        for (int i = 0; i < 5; i++) frame(a, b, true, false);
        CHECK(a.engine.voice && !b.engine.voice && a.engine.voiceCalls == 1, "switched %d times", a.engine.voiceCalls);
    }
    {   // the sound moves to the other receiver; the volume is set without the desktop slider
        Rx a, b; a.family = 9; b.family = 31; b.muted = true;
        frame(a, b);
        CHECK(!a.engine.tv.muted && b.engine.tv.muted && b.engine.dab.muted && b.engine.wide.muted, "the receiver that is not heard plays");
        a.muted = true; b.muted = false; b.volume = 0.25f;
        for (int i = 0; i < 5; i++) frame(a, b);
        CHECK(a.engine.tv.muted && a.engine.dab.muted && a.engine.wide.muted, "the receiver that was heard goes on playing");
        CHECK(!b.engine.tv.muted && !b.engine.dab.muted && !b.engine.wide.muted, "the receiver that is heard now stays silent");
        CHECK(b.engine.tv.volume == 0.25f && b.engine.dab.volume == 0.25f && b.engine.wide.volume == 0.25f && a.engine.tv.volume == 1.f, "the volume did not reach the players");
        CHECK(b.engine.volumeCalls == 2, "the whole-span volume is sent when it changes only: %d", b.engine.volumeCalls);
    }
    return testSummary("wide_sync");
}
