// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal: the KAAL-M music transmit controller. Audio sources (IAudioSource) -> the KAAL-M generator (dect2::kaalm::Generator) in a worker
// thread, segment by segment (whole superframes, the next segment is made while the current one is sent) -> either the SimTX network sink
// (dect2::makeNetTxSink: complex baseband, written at the pace of its sample rate) or a 16-bit WAV file of the real passband (48 kHz).
// The sources loop: an end of file continues at its start.
#pragma once
#include "audio_source.h"
#include "dect2/kaalm/generator.h"
#include "dect2/source/source.h"
#include "dect2/tx/tx_netsink.h"
#include <atomic>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace kaalapp {

// A file (WAV, MP3, anything the app's audio reader opens: dect2::AudioIn, FFmpeg) as 48 kHz stereo.
class FileAudioSource : public IAudioSource {
public:
    FileAudioSource();
    ~FileAudioSource() override;
    bool open(const std::string& path, std::string& err);
    double seconds() const;
    size_t read(float* interleaved, size_t frames) override;
    int sampleRate() const override { return 48000; }
    int channels() const override { return 2; }
private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

struct KaalmSlotConfig {
    std::shared_ptr<IAudioSource> source;   // null: the slot is silent
    std::string name, callsign;
    std::function<std::string()> nowPlayingFn;   // when set, asked once per segment for this slot's now-playing text (slot 0 falls back to KaalmTxConfig::nowPlayingFn)
    std::function<std::string()> nameFn;   // when set, asked once per segment for the service name (it follows the current track); else `name`
};

struct KaalmTxConfig {
    dect2::kaalm::ProfileId profile = dect2::kaalm::ProfileId::Layered2x24;
    KaalmSlotConfig slot[8];                 // one per station (kKaalmMaxUiStations)
    bool slotB = true;                       // false: only station A is sent, the others are silent
    dect2::kaalm::StationMetadata meta;
    std::function<std::string()> nowPlayingFn;   // when set, asked once per segment for the now-playing text; else meta.nowPlaying
    float level = 0.8f;                      // times the signal, 0 .. 1
    // output: a WAV file (toWav) or the network sink
    bool toWav = false;
    std::string wavPath;
    double seconds = 0;                      // 0: until stop(); else stop after this many seconds of signal (a WAV file needs it)
    dect2::TxNetConfig net;                  // used when no sinkFactory
    double sampleRateHz = 48000;             // the sink's rate (SimTX's Bandwidth setting)
    std::function<std::unique_ptr<dect2::TxSink>()> sinkFactory;   // tests: a stand-in for the network sink
    int segmentSuperframes = 12;             // 2.4 s each
};

// What the panel shows next to a profile
struct KaalmProfileInfo {
    dect2::kaalm::ProfileId id;
    const char* label;        // "2 x 24 kbit/s music (default)"
    double bandwidthHz;       // occupied channel
    double requiredSnrDb;     // base layer, AWGN (docs/KAAL-M.md section 8)
    const char* note;
};
const std::vector<KaalmProfileInfo>& kaalmProfileInfos();
const KaalmProfileInfo& kaalmProfileInfo(dect2::kaalm::ProfileId id);   // also for the width variants (made from the profile table)
double kaalmNeedDb(const dect2::kaalm::BroadcastProfile& p);   // the measured base threshold, or the estimate (strong 14, weak 10 dB) when not measured

// ---- the rate list of the Transmit page: every rate with any number of stations ----------------------------------------------
constexpr int kKaalmMaxUiStations = 8;
constexpr double kKaalmMaxAudioHz = 23000;   // widest channel that fits the 48 kHz audio rate
const std::vector<int>& kaalmRateList();     // kbit/s per station, fastest first: 54 32 24 22 16 11 8 4 2 1
struct KaalmRateChoice {
    int kbps = 0, stations = 1;
    bool ok = false;
    std::string reason;                 // why it is greyed (plain words), "" when ok
    dect2::kaalm::ProfileId id = dect2::kaalm::ProfileId::Layered2x24;   // what Start sends
    double widthHz = 0;
    int needDb = 0;                     // base level, in the receiver's reported SNR; 0 = not known
    std::string text;                   // "16 kbit/s x 3 stations - 24 kHz - needs about 8 dB"
};
// The profile for a rate and a number of stations. 54, 24, 22 and 11 keep their fixed profiles (54: one station; 24: two; 22: one or two; 11: one);
// 32, 16, 8, 4, 2 and 1 take any number of stations that fits the width limit.
KaalmRateChoice kaalmRateChoice(int kbps, int stations);
// An old saved profile number as a rate and a station count.
void kaalmMigrateProfile(int legacyProfile, bool slotB, int& kbps, int& stations);

class KaalmTxController {
public:
    ~KaalmTxController() { stop(); }
    bool start(const KaalmTxConfig& c, std::string& err);   // false: nothing started, err in plain words
    void stop();
    bool running() const { return running_.load(); }
    std::string status() const;
    // Forwarded to the generator's picture carousel (JPEG bytes, one entry per picture); takes effect at the next segment.
    void setPictures(const std::vector<std::vector<uint8_t>>& jpegs);

    double seconds() const { return sentSamples_.load() / (rate_.load() > 0 ? rate_.load() : 1.0); }   // signal sent / written so far
    uint64_t underruns() const { return underruns_.load(); }      // segments that were not ready in time (silence sent)
    double cpuLoad() const { return cpu_.load(); }                // generator time / signal time: 1.0 = exactly real time
    double renderSpeed() const { double c = cpu_.load(); return c > 0 ? 1.0 / c : 0; }   // times real time
    float peak() const { return peak_.load(); }
    double occupiedHz() const { return occupiedHz_.load(); }
    double producedSeconds() const { return produced_.load(); }
    // The most recent text of why a run ended ("" while running or when it ended on request)
    std::string lastError() const;

private:
    void produce(KaalmTxConfig c);
    void consume(KaalmTxConfig c);
    struct Segment { std::vector<float> real; std::vector<dect2::cf32> iq; };
    std::thread prod_, cons_;
    std::atomic<bool> running_{false}, stopReq_{false}, prodDone_{false};
    std::atomic<uint64_t> underruns_{0};
    std::atomic<double> sentSamples_{0}, rate_{0}, cpu_{0}, produced_{0}, occupiedHz_{0};
    std::atomic<float> peak_{0};
    mutable std::mutex mu_;
    std::string status_ = "stopped", err_;
    std::vector<dect2::kaalm::Picture> pics_;
    std::vector<Segment> queue_;   // at most 2
    std::condition_variable cv_;
    void setStatus(const std::string& t) { std::lock_guard<std::mutex> l(mu_); status_ = t; }
    void fail(const std::string& why);
};

}  // namespace kaalapp
