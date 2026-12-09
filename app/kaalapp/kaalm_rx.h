// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KAAL-M music receive for the onair-kaal app: a KaalDecoder that KaalRtlInput can host (setDecoder). It brings the rtl_tcp IQ to 48 kHz baseband, runs the
// KAAL-M receiver (behind the small Engine adapter in kaalm_rx.cpp, so the receiver can be swapped), plays the selected slot, records it to a WAV file and
// keeps a snapshot the panel reads without blocking the decode thread. The signal is expected at the tuned centre (the receiver tolerates a carrier offset).
#pragma once
#include "dect2/kaal/kaal_decoder.h"
#include "dect2/kaalm/guide.h"
#include "dect2/kaalm/profile.h"
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

namespace kaalapp {

struct KaalmSlotView {
    std::string name, callsign;     // service table entry
    bool controlOk = false;
    // What this slot's own metadata says: every slot of the signal is decoded for it, not only the one that is playing.
    std::string stationName, nowPlaying, bio, country, language;
    dect2::kaalm::GuideView guide;  // this slot's song guide (valid = false when none is sent); elapsed time runs on between updates
};

struct KaalmPicture {
    uint16_t id = 0;
    std::string title;
    std::vector<uint8_t> jpeg;
};

struct KaalmRxView {
    bool locked = false, searching = false;   // locked: synchronised AND the control block of a slot decodes
    bool syncing = false;           // synchronised only (a signal with the right frame shape, maybe another profile)
    std::string profileName;        // "2x24 layered"
    std::string profileText;        // "2 x 24 kbit/s, 20 kHz"
    int baseNeedDb = 0, fullNeedDb = 0;   // measured thresholds of the profile (receiver-reported SNR), 0 = unknown
    double bandwidthHz = 0;
    double needDb = 0;              // the signal-to-noise this profile needs (0: not known)
    int sampleRateHz = 48000;       // the profile's OFDM rate
    float snrDb = 0;
    double cfoHz = 0;
    int slots = 0, selected = 0;
    std::vector<KaalmSlotView> slotInfo;
    int audioLayersTotal = 0, audioLayersOk = 0;
    std::vector<bool> levelOk;
    bool speech = false;            // narrow speech profile
    std::string quality;            // "No audio" / "Mono base only" / "Stereo" / "Full"
    int audioChannels = 0;
    // selected slot metadata
    std::string stationName, callsign, nowPlaying, bio, country, language;
    uint64_t superframes = 0, lostSuperframes = 0, groupsConcealed = 0, frameErrors = 0;
    uint64_t decodeDrops = 0;       // async mode: frames dropped because the decode thread lagged by more than the queue limit
    float cpu = 0;                  // share of real time spent decoding (1 = the whole core)
    float level = 0;                // peak of the last audio block, 0..1
    dect2::kaalm::GuideView guide;  // song guide of the selected station (valid = false when none is sent); elapsed time runs on between updates
    std::vector<KaalmPicture> pictures;
    uint64_t pictureSeq = 0;        // grows when the picture list changed
    bool recording = false;
    std::string recordPath;
};

class KaalmRx : public dect2::KaalDecoder {
public:
    explicit KaalmRx(dect2::kaalm::ProfileId id = dect2::kaalm::ProfileId::Layered2x24);
    ~KaalmRx() override;
    // KaalDecoder
    const char* name() const override { return "KAAL-M"; }
    void configure(double inputRateHz) override;
    void reset() override;
    void retuned(double deltaHz) override;      // thread safe: applied at the next feed()
    void feed(const dect2::cf32* iq, size_t n) override;
    bool status(dect2::KaalDecoderStatus& out) override;
    std::vector<dect2::KaalSlotInfo> slots() const override;
    int slotCount() const override;
    void setPlaySlot(int slot) override;
    void setVolume(float v) override;
    void setMuted(bool m) override;
    void setSilent(bool s) override;
    void setAudioTap(std::function<void(const int16_t*, size_t)> cb) override;

    // Async mode (default off: feed() decodes inline, which is what the tests rely on): feed() only queues a copy of the IQ block and returns at once; a worker thread
    // does everything else (resampling, OFDM sync, FFT demodulation, the superframe decode, metadata, snapshot, audio output) on the same blocks in the same order, so the
    // results are identical. The queue holds at most 12 s of IQ (a worker that lags more drops the oldest blocks and counts them in view().decodeDrops). A hard retune
    // discards the queued blocks (they belong to the old station). Set it before the first feed(); switching it off drains the queue first. flush() waits for the queue.
    void setAsync(bool on);
    void flush();
    void setProfile(dect2::kaalm::ProfileId id);   // takes effect at the next feed()
    // Stream time (seconds of IQ fed since the last reset) at which the first audio / the first audible audio (peak above 2 %) reached the output;
    // -1 until then. The output is the sound device, or nothing when silent (tests): the time is the same.
    double firstAudioSec() const;
    double firstAudibleSec() const;
    double lastAudibleSec() const;
    double streamSec() const;
    void setActive(bool a);                        // an inactive receiver decodes but its audio is not delivered
    // Recording of the selected slot's decoded audio to <dir>/kaalm-YYYYMMDD-HHMMSS.wav (16-bit, 48 kHz); the file is closed by stop or the destructor.
    void setRecordDir(const std::string& dir);
    void setRecording(bool on);
    KaalmRxView view() const;
    bool streamLocked() const;           // the frame sync is up (a good superframe may still be missing)
    bool lockInfo(float& snrDb) const;   // cheap: locked now, and the SNR (no picture copies)

private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

// 16-bit PCM WAV writer; the sizes in the header are fixed when the file is closed.
class WavWriter {
public:
    ~WavWriter() { close(); }
    bool open(const std::string& path, int channels, int rate);
    void write(const float* interleaved, size_t samples);
    void close();
    bool isOpen() const { return f_ != nullptr; }
    uint64_t frames() const { return frames_; }
private:
    FILE* f_ = nullptr;
    int ch_ = 1;
    uint64_t frames_ = 0;
};

}  // namespace kaalapp
