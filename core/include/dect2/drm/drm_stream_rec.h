// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DRM "as broadcast" recording (#893): the xHE-AAC stream of the service being played, as received (not encoded again), in an MP4 audio
// file (.m4a) that players with an xHE-AAC (USAC) decoder open. The AudioSpecificConfig is the decoder config, every access unit with a
// good CRC is one sample. The file is opened at the first access unit; another config (a different service or stream) ends the recording.
// The decoded sound as WAV, FLAC or MP3 is "Record audio" (dect2/audio/audio_rec.h), which works for every mode.
#pragma once
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace dect2::drm {

struct StreamRecStats {
    bool active = false;      // started and not ended
    bool writing = false;     // the file is open (the first access unit came)
    std::string path, error;  // error: why it ended by itself
    uint64_t frames = 0, bytes = 0;
    double seconds = 0;
};

class XheRecorder {
public:
    static XheRecorder& instance();
    // path: the .m4a file. Nothing is written until an access unit arrives.
    bool start(const std::string& path, std::string& err);
    void stop();
    bool active() const;
    // From the audio decoder thread: one access unit with a good CRC. asc: the AudioSpecificConfig; channels 1 or 2; samples48k: the 48 kHz
    // samples it decoded to (0 when the decoder gave none: the last duration is used).
    void offer(const std::vector<uint8_t>& asc, int sampleRate, int channels, const uint8_t* au, size_t n, int samples48k);
    StreamRecStats stats() const;
    XheRecorder();
    ~XheRecorder();

    struct Impl;

private:
    std::unique_ptr<Impl> p_;
    mutable std::mutex mu_;
};

}  // namespace dect2::drm
