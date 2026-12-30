// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/common/thread_name.h"
#include "dect2/common/diag.h"
#include "dect2/engine/rate_choice.h"
#include "dect2/engine/scan_steps.h"
#include "dect2/engine/scanner.h"
#include "dect2/autodet/tv_look.h"
#include "dect2/dsp/fftutil.h"
#include "dect2/fastscan/radio_caps.h"
#include "dect2/power/power.h"
#include "dect2/isdbt/isdbt.h"
#include "dect2/dsp/bandwidth.h"
#include "dect2/dvbt/dvbt.h"
#include "dect2/engine/mode_tuning.h"
#include "dect2/source/autogain.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <condition_variable>
#include <deque>
#include <future>
#include <limits>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace dect2 {

using Clock = std::chrono::steady_clock;

Scanner::Scanner() {}
Scanner::~Scanner() { stop(); }

std::vector<double> Scanner::channels(const ScanConfig& c) {
    std::vector<double> f;
    for (double x = c.startMHz; x <= c.stopMHz + 1e-6; x += c.stepMHz) f.push_back(x);
    return f;
}

ScanProgress Scanner::progress() const { std::lock_guard<std::mutex> lk(mu_); return prog_; }
std::vector<ScanResult> Scanner::results() const { std::lock_guard<std::mutex> lk(mu_); return results_; }
std::vector<ScanRow> Scanner::rows() const { std::lock_guard<std::mutex> lk(mu_); return rows_; }
std::vector<ScanGuide> Scanner::guides() const { std::lock_guard<std::mutex> lk(mu_); return guides_; }
void Scanner::setResults(std::vector<ScanResult> r) {
    std::lock_guard<std::mutex> lk(mu_);
    if (prog_.running) return;
    results_ = std::move(r);
    rows_.clear();
}

// A finished channel goes into the results at its place; one that was finished already is replaced
void Scanner::publish(size_t i, ScanState st, const ScanResult& r) {
    std::lock_guard<std::mutex> lk(mu_);
    rows_[i].state = st;
    rows_[i].result = r;
    if (st == ScanState::Final) {
        auto it = std::lower_bound(results_.begin(), results_.end(), r.freqMHz, [](const ScanResult& a, double f) { return a.freqMHz < f - 1e-6; });
        if (it != results_.end() && std::fabs(it->freqMHz - r.freqMHz) < 1e-6) *it = r;
        else results_.insert(it, r);
    }
    prog_.found = prog_.final = 0;
    for (const ScanRow& w : rows_) if (w.result.seen || w.state == ScanState::Named || w.state == ScanState::Decoding) { prog_.found++; if (w.state == ScanState::Final) prog_.final++; }
}

namespace {
// Takes one capture out of the engine's sample stream: `want` samples, the first one taken at `from` or later
struct Capture {
    std::mutex mu;
    std::condition_variable cv;
    ArrivalClock clock;
    std::vector<cf32> buf;
    size_t want = 0;
    double from = 0, rate = 0;
    double last = now();   // when samples came
    static double now() { return std::chrono::duration<double>(Clock::now().time_since_epoch()).count(); }
    // at: the time now; backlog: seconds of signal that still wait behind these samples. A receiver that starts up is behind, and without this the first looks
    // took the samples of the channel before
    void push(const cf32* x, size_t n, double r, double at, double backlog) {
        std::lock_guard<std::mutex> lk(mu);
        last = at;
        const double first = clock.add(at - backlog, n, r);
        if (!want || buf.size() >= want) return;
        rate = r;
        const double late = (from - first) * r;
        const size_t skip = late <= 0 ? 0 : late >= (double)n ? n : (size_t)std::ceil(late);
        buf.insert(buf.end(), x + skip, x + skip + std::min(n - skip, want - buf.size()));
        if (buf.size() >= want) cv.notify_all();
    }
    double quiet() { std::lock_guard<std::mutex> lk(mu); return now() - last; }   // seconds since samples came
    // The radio was away: the samples it sends from now on have nothing to do with the count so far
    void restart() { std::lock_guard<std::mutex> lk(mu); clock = ArrivalClock(); last = now(); }
    // false: cancelled, or no samples for `patience` seconds
    bool take(double settle, double sec, double r, std::vector<cf32>& out, const std::atomic<bool>& cancel, double patience = 5.0) {
        std::unique_lock<std::mutex> lk(mu);
        buf.clear();
        from = now() + settle;
        want = (size_t)(sec * r);
        buf.reserve(want);
        const double t = now();
        while (buf.size() < want && !cancel) {
            cv.wait_for(lk, std::chrono::milliseconds(50));
            if (now() - std::max(t, last) > patience) break;
        }
        const bool ok = buf.size() >= want;
        want = 0;
        out.swap(buf);
        return ok;
    }
};

struct ChannelLook {
    double levelDbfs = -120, occupancyDb = 0, floorDb = 0;
    BandwidthEstimate shape;
    autodet::TvLook tv;
};

// One capture: its power over the floor, the width of a flat top, and the standard
ChannelLook lookAt(const std::vector<cf32>& x, double rate, int std, double chBw, bool anyWidth) {
    constexpr int N = 32768;
    ChannelLook k;
    ScanOccupancy occ(chBw);
    BandwidthDetector shape;
    std::vector<float> win((size_t)N), db((size_t)N);
    std::vector<cf32> a((size_t)N);
    hannWindowNorm(win.data(), N);
    Fft f(N);
    for (size_t o = 0; o + N <= x.size(); o += N / 2) {
        for (int i = 0; i < N; i++) a[(size_t)i] = x[o + (size_t)i] * win[(size_t)i];
        f.forward(a.data());
        for (int i = 0; i < N; i++) db[(size_t)i] = 10 * std::log10(std::norm(a[(size_t)((i + N / 2) % N)]) + 1e-20f);
        occ.add(db, rate / 1e6);
        shape.add(db, rate / 1e6);
    }
    k.levelDbfs = occ.levelDbfs();
    k.floorDb = occ.floorDb();
    k.occupancyDb = occ.occupancyDb(std::numeric_limits<double>::infinity());
    k.shape = shape.estimate();
    using autodet::LookMode;
    if (std == 3) return k;   // ATSC 1.0: by its power
    const LookMode m = std == 6 ? LookMode::Isdbt : std == 5 ? LookMode::Atsc3 : std == 9 ? LookMode::Dtmb : LookMode::Dvb;
    k.tv = autodet::lookTv(x.data(), x.size(), rate, m, chBw, {chBw});
    if (std == 0 && anyWidth && !k.tv.named() && (k.occupancyDb >= 1 || k.shape.valid)) {   // a signal of another width on this raster
        const autodet::TvLook o = autodet::lookTv(x.data(), x.size(), rate, m, std::max(8.0, chBw), scanOtherWidths(chBw, rate));
        if (o.z > k.tv.z) k.tv = o;
    }
    return k;
}
}   // namespace

bool Scanner::check(const DeviceInfo& dev, const ScanConfig& cfg, std::string& err) {
    if (!dev.isRadio() && !(cfg.testTune && dev.kind == DeviceInfo::Synthetic)) { DIAG_DEBUG(711188, "A scan was requested on a device that is not a radio, so it is refused."); err = "scanning needs a radio (the synthetic signal and recordings cannot be scanned)"; return false; }
    // a range that is empty or silly would tune the radio to 0 Hz, or step through thousands of channels
    if (!(cfg.startMHz > 0) || !(cfg.stopMHz >= cfg.startMHz)) { DIAG_DEBUG(623598, "A scan was requested with an empty range (%.3f to %.3f MHz), so it is refused.", cfg.startMHz, cfg.stopMHz); err = "the scan range is empty: the start frequency must be above 0 and not above the stop frequency"; return false; }
    if (!(cfg.stepMHz >= 0.1) || !(cfg.bwMhz >= 1.0 && cfg.bwMhz <= 10.0)) { DIAG_DEBUG(882716, "A scan was requested with a step of %.3f MHz and a bandwidth of %.3f MHz, outside the allowed limits, so it is refused.", cfg.stepMHz, cfg.bwMhz); err = "the step must be at least 0.1 MHz and the channel bandwidth between 1 and 10 MHz"; return false; }
    if ((cfg.stopMHz - cfg.startMHz) / cfg.stepMHz > 2000) { DIAG_DEBUG(511334, "A scan was requested over more than 2000 channels, so it is refused."); err = "the scan range has more than 2000 channels: use a larger step"; return false; }
    // a radio that cannot reach the sample rate a channel needs would only see part of it
    const double needMhz = cfg.atsc || cfg.isdbt || cfg.atsc3 ? 6.0 : cfg.dtmb ? (cfg.bwMhz < 7 ? 6.0 : 8.0) : cfg.bwMhz;
    if (dev.isGeneric() && dev.maxRateHz > 0 && dev.maxRateHz < needMhz * 1e6 * 1.15) {
        char b[200];
        snprintf(b, sizeof b, "%s reaches at most %.1f Msps, too low for a %.0f MHz channel (it needs about %.1f)", dev.name.c_str(), dev.maxRateHz / 1e6, needMhz, needMhz * 1.15);
        err = b;
        DIAG_DEBUG(250451, "The radio %s cannot reach the sample rate that a %.0f MHz scan channel needs, so the scan is refused.", dev.name.c_str(), needMhz);
        return false;
    }
    // no channel is left out for the radio's specified range: every channel is asked of the driver, and one it refuses is noted in its result
    return true;
}

bool Scanner::start(const DeviceInfo& dev, const ScanConfig& cfg, std::string& err) {
    stop();
    if (!check(dev, cfg, err)) return false;
    cfg_ = cfg;
    dev_ = dev;
    cancel_ = false;
    {
        std::lock_guard<std::mutex> lk(mu_);
        results_.clear();
        guides_.clear();
        rows_.clear();
        for (double f : channels(cfg)) { ScanRow w; w.result.freqMHz = f; rows_.push_back(w); }
        prog_ = ScanProgress();
        prog_.running = true;
        prog_.total = (int)channels(cfg).size();
        prog_.phase = "starting";
    }
    eng_ = std::make_unique<Engine>();
    // an exception that leaves a thread ends the whole program: the scan fails instead, with the reason in the progress line
    th_ = dect2::namedThread("onair-scan", [this] {
        std::string why;
        try { run(); return; }
        catch (const std::exception& ex) { why = ex.what(); }
        catch (...) { why = "unknown error"; }
        DIAG_ERROR(279876, "The scan stopped on an exception (%s), so it ends here.", why.c_str());
        try { if (eng_) eng_->stop(); } catch (...) {}
        std::lock_guard<std::mutex> lk(mu_);
        prog_.running = false;
        prog_.phase = "scan failed: " + why;
    });
    return true;
}

void Scanner::stop() {
    cancel_ = true;
    if (th_.joinable()) th_.join();
    eng_.reset();
    std::lock_guard<std::mutex> lk(mu_);
    prog_.running = false;
}

bool Scanner::sleepOrCancel(double s) {
    // Save power when hidden: the scan waits (the dwell restarts) until the window is shown again or the scan is cancelled
    while (power::pauseWhenHidden() && !cancel_) std::this_thread::sleep_for(std::chrono::milliseconds(250));
    auto end = Clock::now() + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(s));
    while (Clock::now() < end) {
        if (cancel_) return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(power::lowPower() ? 25 : 10));
    }
    return !cancel_;
}

void Scanner::run() {
    Engine& e = *eng_;
    const auto freqs = channels(cfg_);
    TuneSettings tune = cfg_.tune;
    tune.bandwidthMhz = cfg_.bwMhz;
    tune.channelBwMhz = 0;   // a custom capture width in the receiver leaves the width of its channel here: the scan would decode every channel with it
    tune.sampleRate = cfg_.bwMhz >= 7 || cfg_.autoBandwidth ? 10e6 : 8e6;
    tune.basebandFilterHz = 0;   // automatic: the receiver's tune may still carry the narrow filter of FM, DAB or a narrow-band mode
    tune.centerHz = freqs.empty() ? 0 : freqs[0] * 1e6;
    if (cfg_.atsc) { tune.bandwidthMhz = 6; tune.sampleRate = 8e6; e.setStandard(3); }   // ATSC: always 6 MHz, no bandwidth detection
    if (cfg_.isdbt) { tune.bandwidthMhz = 6; tune.sampleRate = 8e6; e.setStandard(6); }   // ISDB-T: 6 MHz channels as well
    if (cfg_.atsc3) { tune.bandwidthMhz = 6; tune.sampleRate = 8e6; e.setStandard(5); e.setAtsc3GuideOnly(cfg_.identifyServices); }   // ATSC 3.0 needs at least 6.144 Msps; 8 leaves room for the channel edges
    if (cfg_.dtmb) { tune.bandwidthMhz = cfg_.bwMhz < 7 ? 6 : 8; tune.sampleRate = 10e6; e.setStandard(9); }   // DTMB: 8 MHz channels (6 MHz in Cuba), no bandwidth detection
    // the width of the channels: the 6 MHz modes and DTMB have their own, whatever bwMhz the scan tab was left on
    const double chBw = cfg_.atsc || cfg_.isdbt || cfg_.atsc3 ? 6.0 : cfg_.dtmb ? (cfg_.bwMhz < 7 ? 6.0 : 8.0) : cfg_.bwMhz;
    if (cfg_.testTune) cfg_.testTune(tune.centerHz / 1e6, tune);
    // other radios than the HackRF report the rates and gains they can do
    if (dev_.isGeneric()) {
        // DVB-T/T2 on a PlutoSDR: its native rate; on its USB cable above what the cable carries when the channel needs it (linkRateFor)
        const int sm0 = cfg_.atsc ? 3 : cfg_.isdbt ? 6 : cfg_.atsc3 ? 5 : cfg_.dtmb ? 9 : 0;
        if (dev_.kind == DeviceInfo::Native && dev_.board == "pluto" && sm0 == 0 && !cfg_.autoBandwidth && chBw >= 5) tune.sampleRate = dvbNativeRate(chBw);
        tune.sampleRate = linkRateFor(dev_, tune, tune.sampleRate, minSampleRateFor(sm0, cfg_.autoBandwidth && sm0 == 0 ? 8.0 : chBw));
        if (dev_.gainMaxDb > 0 && tune.gainDb > dev_.gainMaxDb) tune.gainDb = dev_.gainMaxDb;
        if (dev_.gainMaxDb > dev_.gainMinDb && tune.gainDb < dev_.gainMinDb) tune.gainDb = dev_.gainMinDb;
    }
    FileOptions fo;
    const std::string radioName = dev_.kind == DeviceInfo::HackRF ? "the HackRF" : dev_.name;
    // whether the radio sends samples: a spectrum frame other than the one there was (a reopened source may count from 0 again) comes
    // within `sec` seconds
    auto delivering = [&](double sec) {
        uint64_t s0 = 0;
        { SpectrumFrame z; if (e.latestSpectrum(z, 0)) s0 = z.seq; }
        const auto t = Clock::now();
        while (!cancel_ && std::chrono::duration<double>(Clock::now() - t).count() < sec) {
            SpectrumFrame z;
            if (e.latestSpectrum(z, 0) && z.seq != s0) return true;
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        return false;
    };
    // The radio was probably in use by the receiver a moment ago: the system may need a short while to let go of it, so a failed open is
    // tried again. An open that succeeds is not enough either: a radio opened the moment another handle let go of it can start a stream
    // that never delivers (the first scan after the receiver ran then went through every channel without seeing anything), so the scan
    // starts only once samples come, and a silent radio is closed and opened again.
    bool silent = false;
    auto openRadio = [&](const TuneSettings& t) {
        silent = false;
        for (int attempt = 0; attempt < 3 && !cancel_; attempt++) {
            if (attempt) { { std::lock_guard<std::mutex> lk(mu_); prog_.phase = "opening the radio again"; } if (!sleepOrCancel(attempt * 0.5)) break; }
            if (!e.start(dev_, t, fo)) continue;
            if (delivering(dev_.isRadio() ? 5.0 : 15.0)) return true;   // the test signal of a slow mode on a busy machine may take longer
            if (cancel_) break;
            silent = true;
            e.log("scan: " + radioName + " opened but sends no samples: opening it again");
            DIAG(908805, "The radio %s opened for the scan but delivered no samples, so it is closed and opened again.", radioName.c_str());
            e.stop();
        }
        return false;
    };
    // the channels that were read but not finished (their names were still coming) go into the results as they are
    auto keepRead = [&] {
        std::vector<std::pair<size_t, ScanResult>> v;
        {
            std::lock_guard<std::mutex> lk(mu_);
            for (size_t i = 0; i < rows_.size(); i++) if (rows_[i].state != ScanState::Final && rows_[i].result.t2) v.push_back({i, rows_[i].result});
        }
        for (const auto& [i, r] : v) publish(i, ScanState::Final, r);
    };
    auto openFailed = [&]() {
        keepRead();
        std::string why;   // the engine logged what the radio driver said
        size_t total = 0;
        for (const auto& l : e.logSnapshot(total)) { const size_t p = l.find("source start failed: "); if (p != std::string::npos) why = l.substr(p + 21); }
        e.stop();
        std::lock_guard<std::mutex> lk(mu_);
        prog_.running = false;
        prog_.phase = cancel_ ? "stopped" : silent ? radioName + " sends no samples (unplugged, or in use by another program?)"
                                                   : "could not open " + radioName + (why.empty() ? "" : ": " + why);
    };
    if (!openRadio(tune)) { openFailed(); return; }
    {   // the rate the radio really runs at (an Airspy Mini lists 10 Msps and may give 6, a SoapySDR radio is only known once opened):
        // too slow for the channels, every one would read "signal present, no DVB-T2" - say why instead
        const int sm = cfg_.atsc ? 3 : cfg_.isdbt ? 6 : cfg_.atsc3 ? 5 : cfg_.dtmb ? 9 : 0;
        const double need = minSampleRateFor(sm, chBw);
        if (need > 0 && e.sampleRate() < need - 1) {
            char b[240];
            snprintf(b, sizeof b, "%s runs at %.2f Msps: too low for %g MHz channels (at least %.2f Msps is needed)", dev_.kind == DeviceInfo::HackRF ? "the HackRF" : dev_.name.c_str(), e.sampleRate() / 1e6, chBw, need / 1e6);
            e.stop();
            std::lock_guard<std::mutex> lk(mu_);
            prog_.running = false;
            prog_.phase = b;
            return;
        }
    }
    const int stdMode = cfg_.atsc ? 3 : cfg_.isdbt ? 6 : cfg_.atsc3 ? 5 : cfg_.dtmb ? 9 : 0;   // Engine::setStandard; 0: DVB-T and DVB-T2
    // the bar shows the work done, in channels, and never goes back
    auto setPhase = [&](const char* ph, double done, double f) {
        std::lock_guard<std::mutex> lk(mu_);
        prog_.phase = ph; prog_.index = std::max(prog_.index, (int)(done * prog_.total)); prog_.currentMHz = f;
    };
    struct Channel {
        ScanEvidence ev;
        ScanResult r;
        autodet::TvLook tv;          // the best look
        double floorDb = 0, widthMhz = 0;
        bool tried = false, patient = false, finished = false, guide = false;
    };
    std::vector<Channel> ch(freqs.size());
    for (size_t i = 0; i < freqs.size(); i++) { ch[i].r.freqMHz = freqs[i]; ch[i].r.bwMhz = chBw; ch[i].widthMhz = chBw; }
    if (stdMode == 3) for (Channel& c : ch) c.r.standard.clear();   // power is all a look knows of ATSC, and a carrier has it too: the receiver gives the name
    const bool anyWidth = cfg_.autoBandwidth && stdMode == 0;

    // ---- a sweep of looks over some channels. The receivers run on, but nothing is reset and nothing waits for them.
    Capture cap;
    e.setIqTap([&cap, &e](const cf32* x, size_t n, double rate) { const double t = Capture::now(); cap.push(x, n, rate, t, e.backlogSec()); });
    struct TapOff { Engine& e; ~TapOff() { e.setIqTap(nullptr); } } tapOff{e};
    // how long the radio still sends the old channel: its synthesizer, and the block that was on its way (HackRF: 256 KiB)
    const fastscan::SweepCaps caps = fastscan::sweepCapsForBoard(dev_.kind == DeviceInfo::HackRF ? "hackrf" : dev_.board.empty() ? dev_.name : dev_.board, dev_.maxRateHz);
    const double usbSettle = caps.settleSec + caps.hopLatencySec + (dev_.kind == DeviceInfo::HackRF ? 131072 / e.radioRate() : 0.004);
    // a link that delays every sample by the same time cannot be seen in the samples: networks and radios without a row in the table get a time that covers it
    const bool slowLink = dev_.isRadio() && (dev_.isNetwork() || dev_.soapyArgs.find("remote") != std::string::npos || caps.id == "generic");
    const double settle = scanSettleSec(usbSettle, slowLink);
    auto refusal = [&] {
        std::string why;
        size_t total = 0;
        for (const auto& l : e.logSnapshot(total)) { const size_t p = l.find("retune failed: "); if (p != std::string::npos) why = l.substr(p + 15); }
        return "could not tune" + (why.empty() ? std::string() : ": " + why);
    };
    auto tuneTo = [&](size_t i, double width) {
        tune.centerHz = freqs[i] * 1e6;
        tune.bandwidthMhz = width;
        if (cfg_.testTune) cfg_.testTune(freqs[i], tune);
    };
    // Refused: the radio works, but does not take this frequency. Lost: it is away. A refusal alone does not tell which (a HackRF that was unplugged refuses,
    // the native radios take everything), only samples taken after it do.
    enum class Tuned { Yes, Refused, Lost };
    auto tuneRadio = [&](bool reset) {
        std::vector<cf32> x;
        for (int n = 0; n < 2; n++) {
            // the receivers must not start on what a slow link still carries of the channel before
            if (reset && slowLink && e.retune(tune) && !cap.take(settle, 0.002, e.radioRate(), x, cancel_)) return Tuned::Lost;
            const uint64_t rc = e.resetCount();
            if (reset ? e.retuneReset(tune) : e.retune(tune)) {
                // until the receiver has really started again: before that its reports can be those of a channel the scan looked at earlier. A busy
                // machine with a backlog can need more than half a second
                for (int w = 0; reset && w < 1000 && e.resetCount() == rc && !cancel_; w++) std::this_thread::sleep_for(std::chrono::milliseconds(5));
                return Tuned::Yes;
            }
            if (n == 0 && (e.radioLost() || !cap.take(0.1, 0.01, e.radioRate(), x, cancel_, 1.0))) return Tuned::Lost;   // samples still come: asked once more
        }
        return Tuned::Refused;
    };
    // The radio went silent on channel i, for the again-th time. The engine opens a HackRF again when it is back, and the native radios do that themselves;
    // one that stays away, and every other radio, is closed and opened here. False: the scan ends (cancelled, or openFailed() has reported it).
    auto recover = [&](size_t i, int again) {
        if (cancel_) return false;
        e.log("scan: " + radioName + " stopped sending samples: opening it again");
        setPhase("the radio sends nothing: opening it again", 0, freqs[i]);
        bool back = false;
        if (again < 2) {
            std::vector<cf32> x;
            cap.restart();
            back = cap.take(0, 0.02, e.radioRate(), x, cancel_, dev_.kind == DeviceInfo::HackRF || dev_.kind == DeviceInfo::Native ? 10.0 : 3.0);
            for (int w = 0; w < 100 && back && e.radioLost() && !cancel_; w++) std::this_thread::sleep_for(std::chrono::milliseconds(10));
            if (!back && !cancel_) { e.stop(); back = openRadio(tune); cap.restart(); }
            // The clock starts again with the radio, and it is right from the first block that comes in time: on a busy computer that is not the first one,
            // and until then samples of the channel before count as new ones
            if (back) cap.take(0, 0.5, e.radioRate(), x, cancel_);
        }
        if (cancel_) return false;
        if (!back) { silent = true; openFailed(); }
        return back;
    };
    // false: the scan ends here (cancelled, or a silent radio, which openFailed() has reported)
    auto sweep = [&](const std::vector<size_t>& list, const char* phase, double from, double to) {
        struct Job { size_t i; std::future<ChannelLook> look; };
        std::deque<Job> jobs;
        std::vector<std::pair<size_t, ChannelLook>> done;
        const size_t workers = std::clamp<size_t>(std::thread::hardware_concurrency() / 2, 1, 4);
        // the floor of the channels around it tells a strong channel between strong neighbours from an empty one
        auto judge = [&](size_t i, const ChannelLook& k) {
            Channel& c = ch[i];
            ScanFloors around;
            for (auto it = done.rbegin(); it != done.rend() && it - done.rbegin() < 3; ++it) around.add(it->second.floorDb);
            done.push_back({i, k});
            c.floorDb = std::min(k.floorDb, around.lowest());
            const double occ = std::max(k.occupancyDb, k.levelDbfs - c.floorDb);
            bool occupied = occ >= cfg_.occupancyDb;
            if (anyWidth) {
                if (k.shape.valid) { occupied = true; c.widthMhz = k.shape.bwMhz; }
                else if (occupied && !k.shape.noFloor) occupied = false;   // power but no signal shape: not a TV channel
            }
            c.ev.looks++;
            c.ev.occupied |= occupied;
            c.ev.occupancyDb = std::max({c.ev.occupancyDb, occ, k.shape.valid ? k.shape.snrDb : 0.0});
            if (k.tv.z > c.ev.z) { c.ev.z = k.tv.z; c.tv = k.tv; }
            c.ev.named |= k.tv.named();
            if (c.tv.named() && anyWidth) c.widthMhz = c.tv.chanMhz;
            if (stdMode == 3 && occupied) c.ev.named = true;   // ATSC 1.0 is found by its power, and its visit has the full time at once; the list shows a plain signal until then
            c.r.levelDbfs = std::max(c.r.levelDbfs, k.levelDbfs);
            c.r.occupancyDb = c.ev.occupancyDb;
            c.r.occupied = c.ev.occupied || c.ev.named;
            c.r.bwMhz = c.widthMhz;
            if (c.ev.named && stdMode != 3) c.r.standard = stdMode == 0 ? autodet::tvStdName(c.tv.std) : stdMode == 6 ? "ISDB-T" : stdMode == 5 ? "ATSC 3.0" : "DTMB";
            if (getenv("DECT2_SCANDEBUG")) fprintf(stderr, "[scan] %.1f look %d level %.1f occ %.1f floor %.1f shape %.1f z %.1f std %d %dK\n", freqs[i], c.ev.looks, k.levelDbfs, occ, k.floorDb, k.shape.valid ? k.shape.bwMhz : 0, k.tv.z, k.tv.std, k.tv.fftK);
            publish(i, c.ev.named && stdMode != 3 ? ScanState::Named : c.ev.occupied ? ScanState::Signal : ScanState::Unseen, c.r);
        };
        auto collect = [&](size_t keep) { while (jobs.size() > keep) { judge(jobs.front().i, jobs.front().look.get()); jobs.pop_front(); } };
        for (size_t n = 0; n < list.size() && !cancel_; n++) {
            const size_t i = list[n];
            while (power::pauseWhenHidden() && !cancel_) std::this_thread::sleep_for(std::chrono::milliseconds(250));
            tuneTo(i, chBw);
            std::vector<cf32> x;
            Tuned tuned = Tuned::Lost;
            for (int again = 0; !cancel_; again++) {
                setPhase(phase, from + (to - from) * (double)n / (double)list.size(), freqs[i]);
                tuned = tuneRadio(false);
                if (tuned == Tuned::Refused || (tuned == Tuned::Yes && cap.take(settle, scanLookSeconds(ch[i].ev), e.radioRate(), x, cancel_))) break;
                if (cancel_) break;
                collect(0);   // what the looks before have shown is listed, also when the scan ends here
                if (!recover(i, again)) return false;
            }
            if (cancel_) break;
            if (tuned == Tuned::Refused) {   // the radio stayed where it was: a look would file the previous channel under this frequency
                ch[i].r.note = refusal();
                ch[i].finished = true;
                publish(i, ScanState::Final, ch[i].r);
                continue;
            }
            collect(x.size() > 0.1 * e.radioRate() ? 1 : workers - 1);   // a long look takes some 80 MB
            jobs.push_back({i, std::async(std::launch::async, [x = std::move(x), rate = e.radioRate(), stdMode, chBw, anyWidth] { return lookAt(x, rate, stdMode, chBw, anyWidth); })});
            while (!jobs.empty() && jobs.front().look.wait_for(std::chrono::seconds(0)) == std::future_status::ready) collect(jobs.size() - 1);
        }
        collect(0);
        return !cancel_;
    };

    // DVB-T2 (1) or DVB-T (2) gets the samples, and has them before the call returns: a reset that comes earlier only reaches the receiver before it
    auto useReceiver = [&](int m) {
        e.setStandard(m);
        for (int w = 0; w < 100 && e.activeStandard() != m - 1 && !cancel_; w++) std::this_thread::sleep_for(std::chrono::milliseconds(5));
    };

    // A visit found nothing, and the radio is still on the channel. One wrong look is enough to bring a visit about (samples of the channel before, a burst of
    // interference): three looks without any sign now, as for every other channel, and it is empty
    auto quietNow = [&](const Channel& c) {
        for (int n = 0; n < 3; n++) {
            std::vector<cf32> x;
            if (!cap.take(0, scanLookSeconds(c.ev), e.radioRate(), x, cancel_)) return false;
            const ChannelLook k = lookAt(x, e.radioRate(), stdMode, chBw, anyWidth);
            ScanEvidence v;
            v.occupied = k.shape.valid || std::max(k.occupancyDb, k.levelDbfs - c.floorDb) >= cfg_.occupancyDb;
            v.z = k.tv.z;
            if (v.sign() || k.tv.named()) return false;
        }
        return true;
    };

    // ---- a visit: the receiver starts on the channel, and reads it. patient: with all the time it can need, both DVB receivers in turn
    enum class Visit { Short, Patient, Guide };
    enum class Went { Done, Stopped, Lost };   // Stopped: cancelled. Lost: the radio went silent, and the channel wants another visit (the again-th)
    auto visitOnce = [&](size_t i, Visit how, double done, int again) {
        Channel& c = ch[i];
        const double f = freqs[i];
        const bool patient = how == Visit::Patient;
        ScanResult r = c.r;
        r.bwMhz = c.widthMhz;
        (patient ? c.patient : c.tried) = true;
        setPhase("tuning", done, f);
        // the short visit starts with the receiver the look has named: DVB-T first when it can be either
        int dvb = 0;
        if (stdMode == 0) { if (!patient) dvb = c.tv.std == autodet::TvDvbt2 ? 1 : 2; useReceiver(patient ? 1 : dvb); if (patient) e.setStandard(0); }   // both in turn, DVB-T2 first
        tuneTo(i, c.widthMhz);
        if (stdMode == 0) scanSetWidth(e, c.widthMhz, [this] { return cancel_.load(); });
        const Tuned tuned = tuneRadio(true);
        if (tuned == Tuned::Lost) return Went::Lost;
        if (tuned == Tuned::Refused) { r.note = refusal(); c.finished = true; publish(i, ScanState::Final, r); return Went::Done; }
        // what the receivers reported before this channel is old: only newer reports count
        uint64_t a3base = 0;
        std::pair<uint64_t, int> rxLast{0, -1};   // each receiver numbers its reports by itself: a lower number can be a newer report
        { Atsc3Telemetry z; if (e.atsc3Telemetry(z)) a3base = z.seq; RxTelemetry zr; if (e.latestRx(zr, 0)) rxLast = {zr.seq, zr.standard}; }

        // ---- the gain for this channel: a quick "Optimise once" (faster settle, shorter measurements; the amp stays as it is)
        if (cfg_.autoGain && !cfg_.testTune && how != Visit::Guide) {
            setPhase("optimising the gain", done, f);
            ag::AgSettings as;
            as.loopSpeed = 3; as.settleSec = 0.6; as.measureSec = 0.5;
            const ag::AgRunResult gr = ag::autogainRun(e, tune, dev_, stdMode, ag::AgMode::Once, as, cfg_.autoGainSec, &cancel_);
            r.gainDb = gr.plan.totalDb;
            char fb[32];
            snprintf(fb, sizeof fb, "%.1f", f);
            e.log(std::string("scan: ") + fb + " MHz, gain " + gr.text);
            if (cancel_) return Went::Stopped;
        }

        // ---- try to lock DVB-T2
        setPhase(cfg_.isdbt ? "looking for ISDB-T" : cfg_.atsc3 ? "looking for ATSC 3.0" : cfg_.dtmb ? "looking for DTMB" : cfg_.atsc ? "looking for ATSC" : "looking for DVB-T2 / DVB-T", done, f);
        RxTelemetry t;
        Atsc3Telemetry at;
        // a report that is not the last one of the channel before: that one gave this channel its lock, and its standard with it
        auto newReport = [&](RxTelemetry& o) {
            RxTelemetry z;
            if (!e.latestRx(z, 0) || rxLast == std::pair<uint64_t, int>{z.seq, z.standard}) return false;
            rxLast = {z.seq, z.standard};
            o = std::move(z);
            return true;
        };
        auto tl = Clock::now();
        bool l1 = false, tlock = false, alock = false, ilock = false, a3lock = false, dlock = false, fieldSync = false;
        const bool isShort = !patient && stdMode == 0;
        while (std::chrono::duration<double>(Clock::now() - tl).count() < cfg_.lockTimeoutSec && !cancel_) {
            if (e.radioLost()) return Went::Lost;
            if (isShort) {
                const double sec = std::chrono::duration<double>(Clock::now() - tl).count();
                const ScanPatience pt = scanFirstPatience(true, dvb == 1);
                if (sec > (l1 || tlock ? pt.withSign : pt.noSign)) {
                    if (dvb == 1 || c.tv.sure || tlock) break;
                    dvb = 1;                       // not DVB-T: the same FFT size and guard exist in DVB-T2
                    useReceiver(dvb);
                    if (!e.retuneReset(tune)) break;
                    tl = Clock::now();
                }
            }
            if (cfg_.atsc3) {
                // frames are decoded, so the bootstrap was found and L1 decoded
                Atsc3Telemetry a;
                if (e.atsc3Telemetry(a) && a.seq > a3base && a.locked && a.frame.valid) { at = a; a3lock = true; break; }
            } else if (newReport(t)) {
                if (isShort && (t.standard == 1) != (dvb == 2)) { t = RxTelemetry{}; continue; }   // the receiver that ran before the switch
                if (t.standard == 8) {
                    if (t.dtmb.header >= 0 && t.dtmb.siOk) {
                        dlock = true;
                        if (t.dtmb.tsLock) break;
                        if (std::chrono::duration<double>(Clock::now() - tl).count() > cfg_.lockTimeoutSec - 0.8) break;
                    }
                } else if (t.standard == 5) {
                    if (t.isdbt.tmccOk) {
                        ilock = true;
                        bool sync = false;
                        for (int k = 0; k < 3; k++) sync |= t.isdbt.layer[k].synced;
                        if (sync) break;
                        if (std::chrono::duration<double>(Clock::now() - tl).count() > cfg_.lockTimeoutSec - 0.8) break;
                    }
                } else if (t.standard == 2) {
                    fieldSync |= t.atsc.fieldSync;
                    if (t.atsc.fieldSync && t.atsc.eqTrained) { alock = true; if (t.atsc.tsOk) break; }
                } else if (t.standard == 1) {
                    if (t.dvbt.tpsOk) { tlock = true; if (t.dvbt.fecSync && t.dataValid) break; if (std::chrono::duration<double>(Clock::now() - tl).count() > cfg_.lockTimeoutSec - 0.8) break; }
                } else if (t.l1preOk && t.chValid) { l1 = true; if ((t.l1postOk && t.dataValid) || std::chrono::duration<double>(Clock::now() - tl).count() > 3.0) break; }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(25));
        }
        if (getenv("DECT2_SCANDEBUG")) fprintf(stderr, "[scan] %.1f visit %d: l1 %d tps %d data %d p1 %d after %.2f s, waiting %.2f s, skipped %.2f s\n", f, (int)how, l1, tlock, (int)t.dataValid, (int)t.p1Count, std::chrono::duration<double>(Clock::now() - tl).count(), e.backlogSec(), (double)e.droppedSamples() / e.radioRate());
        if (cancel_) return Went::Stopped;
        // nothing found, but the radio has just gone silent (the engine says so after 2 s): that is no verdict on the channel
        if (dev_.isRadio() && again < 2 && !l1 && !tlock && !alock && !ilock && !a3lock && !dlock && cap.quiet() > 0.5) return Went::Lost;
        // a short DVB visit without data: the patient one decides
        if (isShort && !(tlock ? t.dvbt.fecSync && t.dataValid : l1 && t.l1postOk && t.dataValid)) { publish(i, ScanState::Doubtful, r); return Went::Done; }
        if (!l1 && !tlock && !alock && !ilock && !a3lock && !dlock) {
            if (how == Visit::Guide || c.r.t2) { publish(i, ScanState::Final, c.r); return Went::Done; }   // it was read before: that stays
            r.note = cfg_.atsc3 ? "signal present, no ATSC 3.0" : cfg_.dtmb ? (t.dtmb.header >= 0 ? "DTMB frames found, system information not decodable (weak?)" : "signal present, no DTMB") : cfg_.isdbt ? "signal present, no ISDB-T" : cfg_.atsc ? "signal present, no ATSC" : t.p1Count > 0 ? "T2 preamble found, L1 not decodable (weak?)" : "signal present, no DVB-T2";
            // the standard is there but too weak to decode (a T2 preamble, DTMB frame headers): still listed, unlike a signal of another kind
            r.seen = cfg_.dtmb ? t.dtmb.header >= 0 : !cfg_.atsc3 && !cfg_.isdbt && !cfg_.atsc && t.p1Count > 0 && t.p1.valid &&
                     t.p1Count < 100 * std::chrono::duration<double>(Clock::now() - tl).count();   // a bare carrier gives hundreds of them a second, frames do not
            if (!r.seen && !fieldSync && quietNow(c)) {
                r.note = "empty";
                r.standard.clear();
                r.occupied = false;
                c.finished = true;
                c.r = r;
                publish(i, ScanState::Final, r);
                return Went::Done;
            }
            if (cancel_) return Went::Stopped;
            if (cfg_.dtmb) r.standard = "DTMB";
            if (fieldSync) r.standard = "ATSC";
            if (t.p1Count > 0 && t.p1.valid) {
                const FftMode* fm = fftModeFromS2(t.p1.s2field1);
                r.mode = std::string(s1Name(t.p1.s1)) + " " + (fm ? fm->name : "?");
            }
            c.finished = true;
            c.r = r;
            publish(i, ScanState::Final, r);
            return Went::Done;
        }
        r.t2 = true;
        r.seen = true;
        r.l1post = t.l1postOk;
        const bool other = !tlock && !alock && !ilock && !a3lock && !dlock;   // a DVB-T2 lock: the others have their own fields
        if (a3lock) {
            r.standard = "ATSC 3.0";
            const auto& fi = at.frame;
            char b[200];
            snprintf(b, sizeof b, "ATSC 3.0, %dK FFT, guard %d samples, pilots Dx%d Dy%d", fi.fftSize / 1024, fi.guard, fi.spDx, fi.spDy);
            r.mode = b;
            if (!fi.plps.empty()) {
                const auto& p = fi.plps[0];
                static const char* modN[] = {"", "", "QPSK", "", "16QAM", "", "64QAM", "", "256QAM", "", "1024QAM", "", "4096QAM"};
                snprintf(b, sizeof b, "%s %d/15 (%zu PLP)", p.bitsPerCell >= 2 && p.bitsPerCell <= 12 && modN[p.bitsPerCell][0] ? modN[p.bitsPerCell] : "?", p.rate15, fi.plps.size());
                r.plpInfo = b;
            }
            // the receiver reports no signal-to-noise ratio for ATSC 3.0: snrDb stays 0
        } else if (dlock) {
            r.standard = "DTMB";
            static const char* hdr[3] = {"PN420", "PN595", "PN945"};
            static const char* map[5] = {"4QAM-NR", "4QAM", "16QAM", "32QAM", "64QAM"};
            static const char* rt[3] = {"0.4", "0.6", "0.8"};
            const DtmbTelemetry& d = t.dtmb;
            char b[200];
            snprintf(b, sizeof b, "DTMB %s, %s", d.carriers == 1 ? "single carrier" : d.carriers ? "multi-carrier" : "carrier mode unknown", hdr[d.header]);
            r.mode = b;
            snprintf(b, sizeof b, "%s %s, interleaver %s", d.mapping >= 0 && d.mapping < 5 ? map[d.mapping] : "?", d.rate >= 0 && d.rate < 3 ? rt[d.rate] : "?", d.interleaver == 1 ? "240" : d.interleaver == 2 ? "720" : "?");
            r.plpInfo = b;
            r.snrDb = d.snrPnDb;
        } else if (ilock) {
            r.standard = "ISDB-T";
            char b[200];
            snprintf(b, sizeof b, "ISDB-T mode %d, GI %s, %d segments%s", t.isdbt.mode, isdbt::guardName(t.giIdx), t.isdbt.layer[0].segments + t.isdbt.layer[1].segments + t.isdbt.layer[2].segments, t.isdbt.partial ? " (with a one-segment layer)" : "");
            r.mode = b;
            std::string s;
            for (int k = 0; k < 3; k++) {
                const auto& L = t.isdbt.layer[k];
                if (!L.segments) continue;
                snprintf(b, sizeof b, "%s%c: %d x %s %s", s.empty() ? "" : ", ", 'A' + k, L.segments, isdbt::modName(L.mod), isdbt::rateName(L.rate));
                s += b;
            }
            r.plpInfo = s;
            r.snrDb = t.dataSnrDb;
        } else if (alock) {
            r.standard = "ATSC";
            r.mode = "8-VSB, 6 MHz";
            char b[120];
            snprintf(b, sizeof b, "field sync %d, SNR %.1f dB", t.atsc.fieldParity, t.atsc.snrDb);
            r.plpInfo = b;
            r.snrDb = (float)t.atsc.snrDb;
        } else if (tlock) {
            r.standard = "DVB-T";
            char b[160];
            snprintf(b, sizeof b, "DVB-T %s GI %s", t.fftN == 8192 ? "8K" : t.fftN == 4096 ? "4K" : "2K", dvbt::guardName(t.giIdx));
            r.mode = b;
            snprintf(b, sizeof b, "%s %s%s", dvbt::modName(t.dvbt.mod), dvbt::rateName(t.dvbt.crHp), t.dvbt.hier ? " (hierarchical)" : "");
            r.plpInfo = b;
            r.cellId = t.dvbt.cellId;
            r.snrDb = t.dataSnrDb;
            if (t.dvbt.hier) t.unsupported.push_back("hierarchical modulation: only the high-priority stream is decoded");
        } else {
            r.standard = "DVB-T2";   // the look may have called it DVB-T
            const L1Pre& p = t.l1pre;
            const FftMode* fm = fftModeFromS2(p.s2 >> 1);
            char b[160];
            snprintf(b, sizeof b, "%s %s GI %s PP%d%s", s1Name(p.s1), fm ? fm->name : "?", guardName(p.guardInterval), p.pilotPattern + 1, p.bwtExt ? " ext" : "");
            r.mode = b;
            r.cellId = p.cellId; r.networkId = p.networkId;
        }
        if (other) {
        r.snrDb = t.dataValid ? t.dataSnrDb : t.p2SnrDb;
        if (t.plpMerDb > 0) r.snrDb = (float)t.plpMerDb;
        }
        if (other && t.l1postOk) {
            static const char* modN[] = {"QPSK", "16-QAM", "64-QAM", "256-QAM"};
            std::string s;
            for (size_t k = 0; k < t.l1post.plps.size(); k++) {
                const L1PlpConf& c = t.l1post.plps[k];
                if (c.type == 0 && t.l1post.plps.size() > 1) continue;
                char b[100];
                snprintf(b, sizeof b, "%s%s %s%s", k ? ", " : "", c.mod < 4 ? modN[c.mod] : "?", rateName(c.cod), c.rotation ? " rot" : "");
                s += b;
            }
            r.plpInfo = s + " (" + std::to_string(t.l1post.numPlp) + " PLP)";
        }
        publish(i, ScanState::Decoding, r);
        // ---- service list
        bool namesLater = false, lost = false;   // lost: the radio went silent while the list was read
        if (cfg_.identifyServices && a3lock) {
            // ATSC 3.0: the services are in the SLT (the receiver plays nothing here, so there is no transport stream to read them from),
            // and the guide service sends the programmes. The guide is whole when every fragment its delivery descriptor lists has arrived.
            setPhase(how == Visit::Guide ? "reading the programme guides" : "reading services", done, f);
            auto ts0 = Clock::now();
            auto since = [&] { return std::chrono::duration<double>(Clock::now() - ts0).count(); };
            Atsc3Telemetry a;
            size_t frags = 0;
            double lastNew = -1, sltAt = -1;
            while (since() < cfg_.guideTimeoutSec && !cancel_) {
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
                if ((lost = e.radioLost())) break;
                if (!e.atsc3Telemetry(a)) continue;
                if (!a.services.empty() && sltAt < 0) sltAt = since();
                if (a.guideFragments != frags) { frags = a.guideFragments; lastNew = since(); }
                bool hasGuide = false;
                for (auto& sv : a.services) hasGuide = hasGuide || (sv.category == 4 && sv.slsProtocol == 1);
                if (sltAt >= 0 && how != Visit::Guide && since() - sltAt > 1.0) { c.guide = hasGuide && !a.guideComplete; break; }   // the guides come last, after every channel is listed
                if (sltAt >= 0 && !hasGuide && since() - sltAt > 1.0) break;                       // no guide service on this multiplex
                if (a.guideComplete) break;                                                       // every fragment its descriptor lists
                if (frags > 0 && since() - lastNew > 8.0 && a.guide) break;                       // no descriptor seen, and it has stopped growing
                if (sltAt < 0 && since() > cfg_.serviceTimeoutSec) break;                         // not even the service list
                if (sltAt >= 0 && frags == 0 && since() - sltAt > 12.0) break;                    // a guide service is listed, but nothing of it comes
            }
            {
                ScanGuide g;
                g.freqMHz = f; g.bsid = a.bsid; g.services = a.services; g.guide = a.guide; g.seconds = since();
                std::lock_guard<std::mutex> lk(mu_);
                guides_.erase(std::remove_if(guides_.begin(), guides_.end(), [&](const ScanGuide& o) { return o.freqMHz == f; }), guides_.end());
                guides_.push_back(std::move(g));
            }
            if (!a.services.empty()) r.services.clear();
            for (auto& sv : a.services) {
                if (sv.category == 4 || sv.hidden) continue;
                char b[160];
                if (sv.majorChannel > 0) snprintf(b, sizeof b, "%d.%d %s", sv.majorChannel, sv.minorChannel, sv.shortName.c_str());
                else snprintf(b, sizeof b, "%s", sv.shortName.c_str());
                r.services.push_back(b);
            }
            e.latestRx(t, 0);
            uint64_t tot = t.blocksOk + t.blocksBad;
            r.fecGood = tot ? (double)t.blocksOk / tot : 0;
        } else if (cfg_.identifyServices) {
            setPhase("reading services", done, f);
            auto ts0 = Clock::now();
            double firstNames = -1;
            TsSnapshot ts;
            for (;;) {
                ts = e.tsSnapshot();
                ScanTableState st;
                st.tables = ts.tables;
                st.sinceStart = std::chrono::duration<double>(Clock::now() - ts0).count();
                st.services = (int)ts.services.size();
                st.wantNetwork = stdMode != 3;
                st.network = !ts.networkName.empty();
                for (auto& sv : ts.services) if (!sv.name.empty()) st.named++;
                if (st.named > 0 && firstNames < 0) firstNames = st.sinceStart;
                if (firstNames >= 0) st.sinceNames = st.sinceStart - firstNames;
                const ScanLeave lv = scanTablesDone(st, cfg_.serviceTimeoutSec, patient);
                namesLater = lv == ScanLeave::NamesLater;
                if (lv != ScanLeave::Stay || cancel_ || (lost = e.radioLost())) break;
                std::this_thread::sleep_for(std::chrono::milliseconds(30));
            }
            if (c.r.t2 && ts.services.size() < c.r.services.size()) { publish(i, ScanState::Final, c.r); return lost ? Went::Lost : cancel_ ? Went::Stopped : Went::Done; }   // the visit before read more
            r.services.clear();
            r.networkName = ts.networkName;
            for (auto& sv : ts.services) r.services.push_back((sv.name.empty() ? "service " + std::to_string(sv.id) : sv.name) + " [" + sv.typeName() + "]");
            r.muxKbps = ts.muxKbps;
            e.latestRx(t, 0);
            if (a3lock) {}   // no SNR to read
            else if (t.standard == 8) r.snrDb = t.dtmb.snrPnDb;
            else if (t.standard == 2) r.snrDb = (float)t.atsc.snrDb;
            else if (t.standard == 1 || t.standard == 5) r.snrDb = t.dataSnrDb;
            else if (t.plpValid && t.plpMerDb > 0) r.snrDb = (float)t.plpMerDb; else if (t.dataValid) r.snrDb = t.dataSnrDb;
            uint64_t tot = t.blocksOk + t.blocksBad;
            r.fecGood = tot ? (double)t.blocksOk / tot : 0;
        }
        r.unsupported = t.unsupported;
        r.note = r.unsupported.empty() ? r.standard : r.standard + ", partly unsupported: " + r.unsupported[0];
        c.r = r;
        namesLater |= lost;
        c.finished = !namesLater;
        publish(i, namesLater && !cancel_ ? ScanState::NamesPending : ScanState::Final, r);
        return lost ? Went::Lost : cancel_ ? Went::Stopped : Went::Done;
    };
    // false: the scan ends here, as in sweep()
    auto visit = [&](size_t i, Visit how, double done) {
        for (int again = 0;; again++) {
            const Went w = visitOnce(i, how, done, again);
            if (w != Went::Lost) return w == Went::Done;
            if (!recover(i, again)) return false;
        }
    };

    // ---- the scan. Every channel is looked at once; those with a name are read, the strongest first
    auto step = [&](size_t i) { return scanNextStep(ch[i].ev, ch[i].tried, ch[i].patient, ch[i].finished); };
    auto list = [&](ScanStep s) { std::vector<size_t> v; for (size_t i = 0; i < ch.size(); i++) if (step(i) == s) v.push_back(i); return v; };
    auto visits = [&](ScanStep s, Visit how, double from, double to) {
        std::vector<size_t> v = list(s);
        std::stable_sort(v.begin(), v.end(), [&](size_t a, size_t b) { return ch[a].r.levelDbfs > ch[b].r.levelDbfs; });
        for (size_t n = 0; n < v.size() && !cancel_; n++) if (!visit(v[n], how, from + (to - from) * (double)n / (double)v.size())) return false;
        return !cancel_;
    };
    bool ok = sweep(list(ScanStep::Look), "looking at every channel", 0, 0.2) && visits(ScanStep::Decode, Visit::Short, 0.2, 0.6);
    // the channels that showed nothing get two more looks, in other orders and at other moments: a fade, or a frame's silent part
    for (int n = 0; n < 2 && ok; n++) {
        std::vector<size_t> v = list(ScanStep::Look);
        if (n == 0) std::reverse(v.begin(), v.end());
        ok = sweep(v, "looking again at the quiet channels", 0.6 + 0.05 * n, 0.65 + 0.05 * n) && visits(ScanStep::Decode, Visit::Short, 0.65 + 0.05 * n, 0.65 + 0.05 * n);
    }
    if (ok) for (size_t i = 0; i < ch.size(); i++) if (step(i) == ScanStep::Done && !ch[i].finished) { ch[i].finished = true; ch[i].r.note = "empty"; publish(i, ScanState::Final, ch[i].r); }
    ok = ok && visits(ScanStep::Patient, Visit::Patient, 0.7, 0.95);
    for (size_t i = 0; i < ch.size() && ok; i++) if (ch[i].guide) ok = visit(i, Visit::Guide, 0.95);
    { std::lock_guard<std::mutex> lk(mu_); if (!prog_.running) return; }   // the radio went silent, and openFailed() has said so
    keepRead();   // stopped: what was read so far stays
    if (!cancel_) { std::lock_guard<std::mutex> lk(mu_); prog_.index = prog_.total; }
    e.setIqTap(nullptr);
    e.stop();
    std::lock_guard<std::mutex> lk(mu_);
    prog_.running = false;
    prog_.phase = cancel_ ? "stopped" : "finished";
}

} // namespace dect2
