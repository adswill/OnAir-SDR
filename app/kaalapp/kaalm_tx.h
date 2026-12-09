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
    std::function<dect2::kaalm::GuideSchedule()> guideFn;   // when set, asked once per segment right after the pull for this slot's song guide (PlaylistSource::guideSchedule)
};

struct KaalmTxConfig {
    dect2::kaalm::ProfileId profile = dect2::kaalm::ProfileId::Layered2x24;
    KaalmSlotConfig slot[8];                 // one per station (kKaalmMaxUiStations)
    bool slotB = true;                       // false: only station A is sent, the others are silent
    dect2::kaalm::StationMetadata meta;
    std::function<std::string()> nowPlayingFn;   // when set, asked once per segment for the now-playing text; else meta.nowPlaying
    float level = 0.8f;                      // times the signal, 0 .. 1
    bool sendGuide = true;                   // the song guide (now playing clock, upcoming titles) in the metadata cells; off: none is sent
    // output: a WAV file (toWav) or the network sink
    bool toWav = false;
    std::string wavPath;
    double seconds = 0;                      // 0: until stop(); else stop after this many seconds of signal (a WAV file needs it)
    dect2::TxNetConfig net;                  // used when no sinkFactory
    double sampleRateHz = 48000;             // the sink's rate (SimTX's Bandwidth setting)
    std::function<std::unique_ptr<dect2::TxSink>()> sinkFactory;   // tests: a stand-in for the network sink
    int segmentSuperframes = 12;             // 2.4 s each
    std::function<void(double)> beforeSegment;   // tests: runs in the producer thread before each segment is made (argument: seconds produced so far); a sleep here is a lag spike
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

// ---- the rate list of the Transmit page: the width-variant profile table, for 1..8 stations ---------------------------------
constexpr int kKaalmMaxUiStations = 8;
struct KaalmRow {
    dect2::kaalm::ProfileId id = dect2::kaalm::ProfileId::Layered2x24;   // what Start sends
    int kbps = 0, stations = 1;
    bool strong = true;
    bool ok = false;
    std::string reason;                 // why it is greyed (plain words), "" when ok
    std::string linkReason;             // "" when the current link rate carries it; else a short reason (the row stays usable: warn only)
    double widthHz = 0;
    int needDb = 0;                     // measured base threshold, in the receiver's reported SNR; 0 = not measured yet
    std::string text;                   // "16 kbit/s x 3 stations - 24 kHz - needs about 12 dB"
};
// The rows of the table for a number of stations and one signal variant, in the table's order (nothing hidden: rows over the width cap are listed, not ok).
// linkRateHz > 0 also fills linkReason for the rows the link to SimTX cannot carry at that rate.
std::vector<KaalmRow> kaalmRows(int stations, bool strong, double linkRateHz = 0);
// The link to SimTX is a complex (I and Q) stream centred on the signal, so a link at rate R holds a band of -R/2 .. +R/2 around the centre,
// less the resampler's transition band: kKaalmLinkFill of R in width (measured in test_kaalapp_kaalm_tx: in-band droop and fold-over).
constexpr double kKaalmLinkFill = 0.90;
// What a link at this sample rate carries (Hz of channel width): kKaalmLinkFill x the rate, so 43.2 kHz at 48 kHz, 90 kHz at 100 kHz.
double kaalmLinkCarriesHz(double linkRateHz);
// The smallest link rate (Hz) that carries a signal of this width.
double kaalmLinkMinRateHz(double widthHz);
// True when a link at linkRateHz carries a signal of widthHz whole.
bool kaalmLinkFits(double widthHz, double linkRateHz);
// The smallest usual rate (48000, 96000, 192000, 384000, 768000, 1000000) that carries the width; the largest one when none does.
double kaalmMatchRateHz(double widthHz);
// The rate Start uses: the matched usual rate when match is on, else the rate the user chose.
double kaalmLinkRateFor(bool match, double chosenHz, double widthHz);
// "" when a link at linkRateHz carries the profile; else one plain amber line (never a refusal: Start always starts).
std::string kaalmLinkMessage(const dect2::kaalm::BroadcastProfile& p, double linkRateHz);
// True when the id is a width variant of the table (as opposed to an old profile number).
bool kaalmIsVariant(int id);
// The same rate and variant for another number of stations (the first row of that list when the rate does not exist there); other ids unchanged.
dect2::kaalm::ProfileId kaalmWithStations(int id, int stations);
// The number of stations of a variant id (1 for the old profiles).
int kaalmStationsOf(int id);
// Variant id from the old saved ids (the table's migration); ids that stay legacy come back unchanged.
int kaalmMigrateProfile(int legacyProfile);

// How fast the link takes the signal. The sender writes at the pace of the sample rate, so a healthy link takes the rate; a far end that reads slower
// (a loaded SimTX, a weak network) makes the writes wait and the throughput falls under it. Measured in windows of 1 s of wall time: slow after 3 s in a
// row under 90% of the rate, back to normal after 3 s in a row at or above it. Thread safe: the sender notes what it wrote, the window thread asks.
class LinkThroughputWatch {
public:
    static constexpr double kShare = 0.90, kWindowSec = 1.0, kSlowSec = 3.0, kClearSec = 3.0;
    struct State { bool slow = false; double measuredHz = 0, rateHz = 0; };
    void reset(double rateHz, double nowSec);                 // a new run starts counting here
    void note(double nowSec, double totalSamples);            // samples handed to the link so far
    State state(double nowSec);                               // evaluates the elapsed window too, so a link that stopped taking anything shows at once
private:
    void evaluate(double nowSec);
    std::mutex mu_;
    double rate_ = 0, total_ = 0, winStart_ = 0, winTotal_ = 0, measured_ = 0, slowSince_ = -1, slowTotal_ = 0, okSince_ = -1;
    bool slow_ = false;
};
// The one amber line of the Transmit page while the link takes the signal slower than it is sent.
std::string kaalmSlowLinkMessage(double measuredHz, double rateHz);

class KaalmTxController {
public:
    ~KaalmTxController() { stop(); }
    bool start(const KaalmTxConfig& c, std::string& err);   // false: nothing started, err in plain words
    void stop();
    // true from start() until both threads are done: after stopAsync() it stays true while the producer finishes the segment it is making
    bool running() const { return running_.load() || prodAlive_.load(); }
    // Ends the run without waiting for anything (the window thread's Stop): the sender leaves a stalled link at once, the producer ends after its segment.
    void stopAsync();
    std::string status() const;
    // Forwarded to the generator's picture carousel (JPEG bytes, one entry per picture); takes effect at the next segment.
    void setPictures(const std::vector<std::vector<uint8_t>>& jpegs);
    // A fixed song guide for a slot (a single file, or tests); used while the slot has no guideFn. Takes effect at the next segment.
    void setSlotGuide(int slot, const dect2::kaalm::GuideSchedule& g);
    // Superframes of signal made since the run started: where the next segment continues the metadata and picture carousels.
    uint64_t carouselPosition() const { return carouselSf_.load(); }
    // Start the carousels at superframe n instead of 0 (call before start()).
    void setCarouselPosition(uint64_t n) { startSf_ = n; }

    double seconds() const { return sentSamples_.load() / (rate_.load() > 0 ? rate_.load() : 1.0); }   // signal sent / written so far
    double maxWriteGapMs() const { return maxGapMs_.load(); }      // longest time between two sink writes while sending (test and KAAL_TX_DEBUG)
    uint64_t underruns() const { return underruns_.load(); }      // segments that were not ready in time (silence sent)
    double cpuLoad() const { return cpu_.load(); }                // generator time / signal time: 1.0 = exactly real time
    double renderSpeed() const { double c = cpu_.load(); return c > 0 ? 1.0 / c : 0; }   // times real time
    float peak() const { return peak_.load(); }
    double occupiedHz() const { return occupiedHz_.load(); }
    LinkThroughputWatch::State linkThroughput();                   // slow = true while the link takes the signal slower than it is sent (never stops the run)
    double producedSeconds() const { return produced_.load(); }
    // The most recent text of why a run ended ("" while running or when it ended on request)
    std::string lastError() const;

private:
    void produce(KaalmTxConfig c);
    void consume(KaalmTxConfig c);
    // iq: finished for the link (resampled to the link rate, level applied, clipped): the sender only copies it to the sink
    struct Segment { std::vector<float> real; std::vector<dect2::cf32> iq; };
    std::thread prod_, cons_;
    std::atomic<bool> running_{false}, stopReq_{false}, prodDone_{false}, prodAlive_{false};
    std::atomic<uint64_t> underruns_{0};
    std::atomic<double> sentSamples_{0}, rate_{0}, cpu_{0}, produced_{0}, occupiedHz_{0};
    std::atomic<float> peak_{0};
    std::atomic<double> maxGapMs_{0};
    LinkThroughputWatch watch_;
    mutable std::mutex mu_;
    std::string status_ = "stopped", err_;
    std::vector<dect2::kaalm::Picture> pics_;
    dect2::kaalm::GuideSchedule guide_[8];   // one per station (kKaalmMaxUiStations)
    std::atomic<uint64_t> carouselSf_{0}, startSf_{0};
    std::vector<Segment> queue_;   // at most 2 finished segments waiting, and the sender does not start before both are there
    std::condition_variable cv_;
    void setStatus(const std::string& t) { std::lock_guard<std::mutex> l(mu_); status_ = t; }
    void fail(const std::string& why);
};

}  // namespace kaalapp
