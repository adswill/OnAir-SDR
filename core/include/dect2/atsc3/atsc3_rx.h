// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The ATSC 3.0 receiver as the engine uses it: samples in (any rate), a transport stream and telemetry out. Runs on its own threads, like the
// ATSC 1.0 receiver: one decodes the samples, one passes the transport stream on.
#pragma once
#include "atsc3_sync.h"
#include "dect2/tv/ts.h"
#include <atomic>
#include <condition_variable>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

namespace dect2 {

struct Atsc3Telemetry {
    uint64_t seq = 0;
    bool locked = false;                 // frames are being decoded
    double cfoHz = 0;
    long bootstraps = 0, frames = 0, framesFailed = 0, bbPackets = 0, bbBad = 0;
    long alpPackets = 0, udp = 0, llsTables = 0, routeObjects = 0;
    long alpCompressedIp = 0;            // ALP packets with a compressed IP header (A/330 5.2.1 type 1: not decoded)
    long alpSignaling = 0;               // link layer signalling packets
    long llsSigned = 0;                  // signed LLS tables (SignedMultiTable)
    long slsObjects = 0, slsTables = 0;  // objects on the chosen service's SLS channel, and the documents read from them
    double secSinceFrame = 1e9;          // seconds (of wall clock) since the last decoded frame
    std::vector<atsc3::SltService> services;
    std::vector<atsc3::AeatAlert> alerts;     // advanced emergency alerts in force
    int selected = -1;
    bool serviceReady = false;
    atsc3::FrameInfo frame;
    long tsBytes = 0;
    long droppedBlocks = 0;              // sample blocks dropped because the decoder was behind
    double droppedSec = 0;               // seconds of signal that were in those blocks
    uint64_t plpMask = ~0ull;            // bit i set: PLP i is decoded
    long plpsLeftOut = 0;                // PLPs left out of frames because nothing needs them
    double load = 0;                     // decoding time / signal time over the last seconds (1 = just keeping up)
    // the programme guide, rebuilt when new fragments arrived (and then at most once a second until it is complete)
    std::shared_ptr<const std::map<int, std::vector<EpgEvent>>> guide;
    size_t guideFragments = 0;
    bool guideComplete = false;          // every fragment the guide announces has arrived
    int bsid = 0;                        // broadcast stream id of the SLT, 0 until it has arrived
};

class Atsc3Rx {
public:
    Atsc3Rx();
    ~Atsc3Rx();
    void configure(double sampleRate);
    void reset();                                       // starts again from the next samples; the chosen service is kept
    void feed(const cf32* x, size_t n);
    // How many seconds of signal the live input queue holds before the oldest is dropped (blocking mode never drops). Set before the first samples.
    void setQueueSeconds(double s) { queueSeconds_ = s; }
    static constexpr double kQueueSeconds = 6.0;
    void setBlocking(bool b) { blocking_ = b; }         // recordings: wait when behind instead of dropping samples
    void setGuideOnly(bool on) { guideOnly_ = on; }     // a channel scan: read the service list and the guide, select and play nothing (before the first samples)
    void setDecodeAllPlps(bool on);                     // decode every PLP, not only those that carry a wanted service
    void setPaced(bool on) { paced_ = on; }             // deliver the stream at its real time (live) or as fast as it is decoded (files)
    void setPacketCallback(std::function<void(const uint8_t*, size_t, double)> f) { cb_ = std::move(f); }
    void selectService(int serviceId);                  // -1: the first video service that appears
    bool telemetry(Atsc3Telemetry& t, uint64_t lastSeq);
    void stop();
    // test seam (#650): called by selectService and setDecodeAllPlps while they use the receiver, to hold them there
    void setUseHookForTest(std::function<void()> f) { std::lock_guard<std::mutex> lk(rxMu_); useHook_ = std::move(f); }

private:
    void start();
    void worker();
    void pump();
    void autoSelect();

    double rate_ = 0;
    std::mutex mu_;
    std::condition_variable cv_, cvSpace_;
    std::deque<std::vector<cf32>> q_;
    size_t queued_ = 0;
    std::atomic<bool> stop_{false}, blocking_{false}, paced_{false}, guideOnly_{false}, decodeAll_{false};
    double queueSeconds_ = kQueueSeconds;
    size_t lostPending_ = 0;           // samples dropped from the queue that the synchroniser has not been told about yet (under mu_)
    std::thread worker_, pump_;
    std::mutex rxMu_;                  // guards the rx_ pointer: selectService and setDecodeAllPlps come from the interface thread while stop/start replace the receiver (#650)
    std::function<void()> useHook_;
    std::unique_ptr<atsc3::Atsc3Receiver> rx_;
    std::unique_ptr<atsc3::Atsc3Sync> sync_;
    std::function<void(const uint8_t*, size_t, double)> cb_;
    std::atomic<int> want_{-1};
    std::atomic<long> dropped_{0}, tsBytes_{0};
    std::atomic<double> droppedSec_{0};
    std::atomic<double> busySec_{0}, signalSec_{0};
    std::atomic<double> lastFrameWall_{0};
    std::atomic<long> lastFrames_{0};
    std::atomic<uint64_t> seq_{0};
    std::mutex tmu_;
    Atsc3Telemetry tel_;
};

} // namespace dect2
