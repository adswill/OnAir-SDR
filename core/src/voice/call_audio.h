// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The decoded voice of a digital voice receiver on its way out: to the audio tap, to the call's recording and, at 48 kHz stereo, to the
// mode's output device. A receiver's Impl derives from it.
#pragma once
#include "dect2/audio/audioout.h"
#include "dect2/dsp/up6.h"
#include "dect2/voice/voice_monitor.h"
#include <atomic>
#include <functional>
#include <memory>
#include <vector>

namespace dect2::voice {

struct CallAudio {
    explicit CallAudio(const char* monitorName) : monName(monitorName) {}

    std::function<void(const float*, size_t)> tapSet, tap;   // setAudioTap's, and the feed thread's copy of it
    std::atomic<float> volume{1.f};
    std::atomic<bool> muted{false}, silent{false};
    const char* const monName;
    Monitor* monSet = nullptr;          // setVoiceMonitor; else monitor(monName) while not silent
    CallInfo playing;                   // the call whose voice is in aud8
    std::vector<float> aud8, pcmOut;    // 8 kHz mono, and the same at 48 kHz stereo
    Up6 up;                             // 8 -> 48 kHz (dsp/up6.h)
    std::unique_ptr<AudioOut> audioOut;

    Monitor* activeMonitor() { return monSet ? monSet : silent.load() ? nullptr : &monitor(monName); }

    void flushAudio() {
        if (aud8.empty()) return;
        if (tap) tap(aud8.data(), aud8.size());
        Monitor* mon = activeMonitor();
        if (mon) mon->audio(playing, aud8.data(), aud8.size(), 1, 8000);   // the call's recording (when on)
        if (!silent.load() && mon) {
            pcmOut.clear();
            for (float s : aud8) {
                up.push(s, [&](float v) { pcmOut.push_back(v); pcmOut.push_back(v); });
            }
            ensureOutput(audioOut, *mon);   // on the mode's output device
            audioOut->setVolume(volume.load() * mon->volume());
            audioOut->setMuted(muted.load());
            if (audioOut->bufferedFrames() > 48000 * 3 / 2) audioOut->flush();   // over 1.5 s behind: catch up
            audioOut->write(pcmOut.data(), (int)(pcmOut.size() / 2));
        }
        aud8.clear();
    }
};

} // namespace dect2::voice
