// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The one sound output of the onair-kaal app: opened once at the start of the program and never reopened on a station or tab switch. A thread keeps
// it fed: the sound the source function gives, silence while there is none.
#pragma once
#include <functional>
#include <memory>

namespace kaalapp {

class SharedAudio {
public:
    using Source = std::function<void(float* stereo, int frames)>;   // fills interleaved 48 kHz stereo
    SharedAudio();
    ~SharedAudio();
    bool start();                  // opens the device (once); false when it could not be opened (the app runs on without sound)
    void setSource(Source s);      // an empty source is silence
    bool running() const;
    static SharedAudio& instance();
private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

}  // namespace kaalapp
