// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What a receiver (RX 1 .. RX 4) last told its own engine about Whole span and the sound. Each App has one: shared by all, two receivers undid
// each other's settings in every frame. Templates, so that the test needs no interface (tests/state/test_wide_sync.cpp).
#pragma once
#include <string>

struct WideSyncState {
    int family = -1;
    bool on = false, muted = false;
    int sel = -1;
    float volume = -1;
    std::string priorKey;   // the band plan channels sent
};

// Every frame, for every receiver. savedOn: the Whole span switch kept for the mode; can: Whole span works here. True: it is on.
template <class A> bool wideSyncStep(A& a, bool savedOn, bool can) {
    WideSyncState& s = a.wideSent;
    if (a.family != s.family) {   // the switch is kept per mode
        s.family = a.family;
        a.wideDecode = savedOn;
        a.wideSel = 0; s.sel = -1;
        if (a.wideFollow) { a.wideFollow = false; a.engine.setWideFollow(false, {}); }   // the follower belongs to the mode that was left
    }
    const bool on = (a.wideDecode || a.wideFollow) && can;
    if (a.wideTuningDirty) { a.engine.setWideTuning(a.wideTuning); a.wideTuningDirty = false; }
    if (on != s.on) { a.engine.setWideVoice(on); s.on = on; a.wideSel = 0; s.sel = -1; }
    if (!on) return false;
    if (a.wideSel != s.sel) { a.engine.setWideSelected(a.wideSel); s.sel = a.wideSel; }
    if (a.muted != s.muted) { a.engine.setWideMuted(a.muted); s.muted = a.muted; }
    if (a.volume != s.volume) { a.engine.setWideVolume(a.volume); s.volume = a.volume; }   // whoever moved it: a slider, a key, the remote API
    return true;
}

// Every frame, for every receiver: volume and mute to the players that no mode's own tick looks after
template <class A> void soundSync(A& a) {
    a.engine.player().setVolume(a.volume); a.engine.player().setMuted(a.muted);
    a.engine.dabAudio().setVolume(a.volume); a.engine.dabAudio().setMuted(a.muted);
}
