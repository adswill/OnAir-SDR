// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// OnAir SDR as a client of onair-server (5.4). The server keeps the radio and the receiver; over its remote-control API (port 8765,
// docs/headless-server.md) this sends the frequency, mode, gain and rate, and takes back the spectrum (one byte a bin, as the browser
// page), the demodulated audio and the status. No IQ crosses the link, so a slow one (mobile data) is enough.
// The engine runs it in place of a radio (Engine::start with an "onair-server" device): the app's spectrum, waterfall, tuning and gain
// work as with a radio of its own.
#pragma once
#include "dect2/dab/dab_tel.h"
#include "dect2/dsp/spectrum.h"
#include "dect2/source/radio_settings.h"
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace dect2 {

class AudioOut;

namespace onairc {

constexpr int kDefaultPort = 8765;
constexpr int kAudioRateHz = 16000;   // asked of the server: 256 kbit/s of 16-bit mono
constexpr int kSpectrumBins = 2048;   // the most the server sends
constexpr int kSpectrumFps = 15;
constexpr int kDabFamily = 4;         // the engine standard of DAB / DAB+ (Status::family)

// The server's spectrum message: [0x01] u32 seq, f32 centre Hz, f32 rate Hz, f32 floor dB, f32 top dB (little-endian), then one byte a bin
struct SpecFrame { uint32_t seq = 0; double centreHz = 0, rateHz = 0; std::vector<float> dbfs; };
bool parseSpectrum(const unsigned char* p, size_t n, SpecFrame& out);

// GET /api/v1/status: what the server runs ("family" is the engine standard, "sub" the protocol id of a shared receiver)
struct Status {
    bool valid = false, running = false;
    double freqHz = 0, rateHz = 0, gainDb = 0;
    int family = -1;
    double radioSeq = -1;   // changes with the settings of the server's radio (GET /api/v1/radio); -1: the server is older than 5.6 and has none
    std::string sub, mode, device, error;
};
bool parseStatus(const std::string& json, Status& out);
// The ADC level of GET /api/v1/spectrum (rmsDbfs, peak, clipFraction); false when the answer has none
bool parseLevel(const std::string& json, float& rmsDbfs, float& peak, float& clipFraction);

// 16-bit little-endian mono at rateHz (up to 48 kHz) to interleaved float stereo at 48 kHz (linear interpolation). `prev` carries the
// last sample and `phase` the position between calls (start both at 0), so consecutive blocks join without a click.
void pcmToStereo48k(const unsigned char* pcm, size_t bytes, int rateHz, std::vector<float>& out, float& prev, double& phase);

std::string wsPath();                            // the WebSocket path (the token goes in the Authorization header)
std::string subscribeJson(bool audio);           // what the client asks the WebSocket for
// "host", "host:port", "[v6]:port" or "http://host:port/..." to a host and a port (0: none given)
bool splitAddress(const std::string& text, std::string& host, int& port);

}  // namespace onairc

class OnAirClient {
public:
    OnAirClient(std::string host, int port, std::string token);
    ~OnAirClient();
    OnAirClient(const OnAirClient&) = delete;
    OnAirClient& operator=(const OnAirClient&) = delete;

    // Asks the server for its status (checks the address and the token), then starts the connection's threads. False: err says why.
    bool start(std::string& err);
    void stop();

    // The newest spectrum, when newer than lastSeq: per-bin dB, the capture's centre and rate
    bool latestSpectrum(SpectrumFrame& out, uint64_t lastSeq, double& centreHz, double& rateHz);
    // The mode's whole results as the server last sent them (webschema::panelJsonFull, read with webimport::panelImport), when newer than lastSeq
    bool latestPanel(std::string& out, uint64_t lastSeq, uint64_t& seq) const;
    onairc::Status status() const;
    bool connected() const { return wsUp_.load(); }
    std::string lastError() const;
    double kbitPerSec() const { return kbps_.load(); }   // what the link carried over the last second

    // Sent in the background, the newest value of each; mode before frequency, the run command last
    void setFrequency(double hz);
    void setMode(int family, const std::string& sub);
    void setGain(double db);
    void setSampleRate(double hz);
    void run(bool on);
    void setDevice(int index);   // the server runs its receiver on another of its radios

    // The settings of the server's radio, when newer than lastSeq. Nothing while a change made here is still on its way, so what the user
    // has just set is not taken back by the answer to the change before it.
    bool radio(RadioInfo& out, uint64_t lastSeq, uint64_t& seq) const;
    void setRadio(const std::string& key, const std::string& value);   // "" = back to the default; a change that the server refuses comes back with radio()
    void setAudio(bool on, float volume);   // the demodulated sound of the server (on by default)

    // DAB / DAB+ (GET and POST /api/v1/x/dab, 5.8): the stations the server's receiver found, asked for once a second while the server is in
    // the DAB mode, and the sub-channel it plays (-1 none). Empty with an older server, which has no such endpoint.
    DabEnsemble dabEnsemble() const;
    int dabSelected() const;            // what was last chosen here until the server has answered it, then what the server plays
    void setDabStation(int sub);        // the server decodes this sub-channel and sends its sound (-1: none)

    // The server's scheduled jobs (GET /api/v1/scheduler, every 3 s while watched): the scheduler's JSON, newer than lastSeq
    void watchJobs(bool on);
    bool jobs(std::string& json, uint64_t lastSeq, uint64_t& seq) const;
    // POST /api/v1/x/jobs/<what> with a flat JSON body (save, delete, enable, run, stop, clear, result); the list is fetched again after it
    void jobPost(const std::string& what, const std::string& body);
    std::string jobMessage() const;                 // the server's answer to the last post when it refused, "" when it was fine
    bool takeJobResult(std::string& json);          // the answer to a "result" post ({"t":..,"panel":{...}}), once
    void showPanel(const std::string& panelJson);   // shown on the mode's screens as if the server had just sent it (a past run's results)

private:
    void wsLoop();
    void cmdLoop();
    void queue(const std::string& path, const std::string& body);
    void setError(const std::string& e);
    void playPcm(const unsigned char* p, size_t n);

    std::string host_, token_;
    int port_;
    std::atomic<bool> quit_{false}, wsUp_{false}, audioOn_{true};
    std::atomic<float> volume_{1.0f};
    std::atomic<double> sentRate_{-1.0};   // the sample rate last sent (-1: none yet)
    std::atomic<double> kbps_{0};
    std::atomic<long long> wsSock_{-1};
    std::thread ws_, cmd_;

    mutable std::mutex specMu_;
    SpectrumFrame spec_;
    double specCentre_ = 0, specRate_ = 0;

    mutable std::mutex panelMu_;
    std::string panel_;
    uint64_t panelSeq_ = 0;

    mutable std::mutex stMu_;
    onairc::Status status_;
    std::string err_;

    std::atomic<bool> jobsWatch_{false};
    mutable std::mutex jobsMu_;
    std::string jobsJson_, jobMsg_, jobResult_;
    uint64_t jobsSeq_ = 0;
    int jobOrder_ = 1000;

    std::mutex cmdMu_;
    std::condition_variable cmdCv_;
    std::map<int, std::pair<std::string, std::string>> pending_;   // by sending order: path, body
    std::map<std::string, std::string> radioTodo_;                 // the radio settings to send, all in one request

    mutable std::mutex radioMu_;
    RadioInfo radio_;
    uint64_t radioCount_ = 0;
    bool radioFresh_ = false;

    mutable std::mutex dabMu_;
    DabEnsemble dab_;
    int dabSel_ = -1;
    bool dabPending_ = false;           // a choice made here is on its way: the server's older answer does not take it back

    std::unique_ptr<AudioOut> audio_;   // the WebSocket thread's (playPcm); closed by stop() after that thread ends
    bool audioFailed_ = false;
    std::vector<float> stereo_;
    float prev_ = 0;
    double phase_ = 0;
};

// The "Add network radio" check: the status with the token, within timeoutMs. False: err says what to fix.
bool onairServerProbe(const std::string& host, int port, const std::string& token, int timeoutMs, std::string& err);

// The token of a server, by "host:port" (netradio.cpp sets it as the radio list is built; the engine reads it at the start)
void onairSetToken(const std::string& hostPort, const std::string& token);
std::string onairToken(const std::string& hostPort);

}  // namespace dect2
