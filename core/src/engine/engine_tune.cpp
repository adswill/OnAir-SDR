// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Retuning a running engine: the radio and hardware tune settings (radioTune/hwTune), retune, retune with receiver reset, and the
// restart when the sample rate has to change.
#include "dect2/engine/wide_freq.h"
#include "dect2/engine/engine.h"
#include "dect2/common/diag.h"
#include "engine_internal.h"
#include "engine_ctl.h"
#include "dect2/source/converter.h"
#include "dect2/net/share.h"
#include "dect2/engine/device_claims.h"
#include "dect2/hfdig/hfdig_ftx.h"
#include "dect2/hfdig/hfdig_kbd.h"
#include "dect2/engine/rate_choice.h"
#include "dect2/dvbt/dvbt.h"
#include "dect2/isdbt/isdbt.h"
#include "dect2/engine/modes.h"
#include "dect2/t2/t2rx.h"
#include <chrono>
#include "dect2/common/platform.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <algorithm>
#include <cstdint>
#include <map>
#include <mutex>
#include <atomic>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace dect2 {

// The radio of a narrow-channel mode is tuned tuneOffsetHz above the user's frequency, so the channel stays off the DC spike.
TuneSettings Engine::radioTune(const TuneSettings& t) const {
    TuneSettings r = t;
    if (const ModeTuning* mt = noTuneOffset_.load() ? nullptr : modeTuning(stdMode_.load())) {
        const double off = tuneOffsetAt(*mt, t.sampleRate, t.signalBwMhz() * 1e6);
        r.centerHz += off;
        r.synth.cfoHz += mt->tuneOffsetHz - off;   // the test signal is made tuneOffsetHz below the centre: it moves with the dial
        if (off != 0) r.radio["tune_offset_hz"] = std::to_string(off);   // a source with only a few kHz of spectrum (KiwiSDR) tunes to the dial and shifts the samples by it
    }
    if (noTuneOffset_.load()) if (const ModeTuning* mt = modeTuning(stdMode_.load())) if (mt->minSampleRate > 0) r.radio["audio_min_rate"] = std::to_string(mt->minSampleRate);   // a sound card: interpolated up to what the mode's receiver needs
    if (offHz_ > 0) { r.centerHz -= offHz_; r.sampleRate = offRate_; r.basebandFilterHz = 0; }   // offset tuning: the radio below the channel
    else if (const int d = fittingDecimation(t, t.sampleRate, radioMaxHz_); d > 1 && t.sampleRate > 0 && !specanSweep_ && src_ && src_->realtimeHardware())
        r.sampleRate = t.sampleRate * d;   // #233: the radio runs faster, start() resamples back down to the mode's rate (offRs_)
    if (specanSweep_) {   // HackrfSource sweeps this range itself (MHz)
        double lo = 0, hi = 0;
        rxSpecan_.range(lo, hi);
        r.radio["specan_sweep"] = std::to_string(lo / 1e6) + ":" + std::to_string(hi / 1e6);
        r.sampleRate = 20e6; r.basebandFilterHz = 15e6;
    }
    return r;
}

// The converter (converter.h): the user's frequency is the one at the antenna, the radio goes to what comes out of the converter.
// Not for a file or the synthetic signal (they have no radio), nor the HackRF sweep (its range is the radio's own).
TuneSettings Engine::hwTune(const TuneSettings& t) const {
    TuneSettings r = radioTune(t);
    const Converter c = converterFromRadio(t.radio, t.centerHz);
    const bool live = c.active && !specanSweep_ && src_ && src_->realtimeHardware();
    convSwap_.store(live && c.inverts());
    if (live && c.reachable(r.centerHz)) r.centerHz = c.rfToIf(r.centerHz);
    if (live) steerIfReceiver(t);
    return r;
}

// The outside receiver is tuned to the dial itself and not to the radio's centre: it shows the same number as OnAir, and the mode's tune
// offset is taken on the IF, where the radio stays.
void Engine::steerIfReceiver(const TuneSettings& t) const {
    const std::string key = ifReceiverKey(t.radio);
    std::shared_ptr<IfRxLink> old;   // closed outside the lock
    std::lock_guard<std::mutex> lk(ifRxMu_);
    if (key != ifRxKey_ || (!key.empty() && !ifRx_)) { old = std::move(ifRx_); ifRx_ = ifReceiverLink(t.radio); ifRxKey_ = key; }
    if (ifRx_) ifRx_->tune(t.centerHz);
}

void Engine::releaseIfReceiver() {
    std::shared_ptr<IfRxLink> old;
    std::lock_guard<std::mutex> lk(ifRxMu_);
    old.swap(ifRx_);
    ifRxKey_.clear();
}

IfRxState Engine::ifReceiver() const { std::lock_guard<std::mutex> lk(ifRxMu_); return ifRx_ ? ifRx_->state() : IfRxState(); }
bool Engine::ifReceiverKnob(double& hz) { std::lock_guard<std::mutex> lk(ifRxMu_); return ifRx_ && ifRx_->takeKnob(hz); }

// The one place a running receiver learns a new frequency: it goes through placeReceiver(), as start() and a second mode do. A receiver
// that names or picks channels by frequency needs its setter there (tests/engine/check_retune_placement.py fails otherwise).
void Engine::followRetune(const TuneSettings& tune, bool moved) {
    if (lastDev_.kind == DeviceInfo::File) { rxWs_.setDialHz(tune.centerHz); rxZw_.setDialHz(tune.centerHz); setVoiceChannel(stdMode_.load() == 0 ? activeStd_.load() : activeStdFor(stdMode_.load()), tune.centerHz); return; }   // a recording's centre does not move
    const int m = stdMode_.load();
    const int a = m == 0 ? activeStd_.load() : activeStdFor(m);
    if (a == 916) rxSr_.setWidthHz(tune.signalBwMhz() * 1e6);   // Unknown signal reader: a new bandwidth moves nothing, the receiver still has to hear of it
    // a retune that does not move (the gain, the AGC) leaves the receiver alone, unless the mode changed since it was last placed
    if (!moved && (a == placedAct_.load() || a == secAct_.load())) return;
    placeReceiverAsPrimary(a, false);
}

// Only for DVB-T chosen by the user (the automatic search between DVB-T and T2 needs samples), one channel, and a width the chip can do
bool Engine::wantsTvChip(const DeviceInfo& dev, const TuneSettings& tune) const {
    if (dev.kind != DeviceInfo::Native || dev.board != "rtlsdr" || stdMode_.load() != 2 || mtvOn_.load() || dev.name == tvChipRefused_) return false;
    const double w = tune.channelBwMhz > 0 ? tune.channelBwMhz : tune.bandwidthMhz;
    if (const auto c = tune.radio.find(convKeyPreset()); c != tune.radio.end() && c->second == ifReceiverPreset()) return false;   // the chip would be tuned to the dial, not to the IF
    return radioFlag(tune, "tvchip", true) && w >= 5 && w <= 8 && tune.centerHz >= 40e6;
}

bool Engine::retune(const TuneSettings& tune) {
    std::lock_guard<std::recursive_mutex> ctl(engineControlMutex());   // the tuning thread and the UI's start / stop take turns
    if (remote_) {   // an OnAir server: the gain and the rate go over; the frequency and the mode follow the app (remoteSync)
        remote_->setGain(tune.gainDb);
        // Auto is sent too, as 0: the server keeps a rate it was given for every mode after it (FT8's 0.25 Msps left POCSAG without a receiver)
        remote_->setSampleRate(tune.rateChosen ? tune.sampleRate : 0);
        return true;
    }
    if (!src_) { DIAG_DEBUG(913103, "A retune was requested while no radio is open, so it is ignored."); return false; }
    std::string err;
    {   // a gain alone does not make the radio pause: while a slider is dragged the check for lost samples goes on
        bool pause;
        { std::lock_guard<std::mutex> lk(tuneMu_); pause = std::fabs(lastTune_.centerHz - tune.centerHz) > 0.5 || lastTune_.sampleRate != tune.sampleRate || lastTune_.bandwidthMhz != tune.bandwidthMhz; }
        if (pause) holdDelivery(300);
    }
    if (!src_->retune(hwTune(tune), err)) {
        log("retune failed: " + err);
        DIAG(903454, "The radio refused the new tuning (%s), so it stays on the previous frequency and rate.", err.c_str());
        return false;
    }
    setNote(err, true);
    if (restartIfRateChanged(tune)) return running_;
    double oldCentre = 0;
    { std::lock_guard<std::mutex> lk(tuneMu_); oldCentre = radioTune(lastTune_).centerHz; lastTune_ = tune; }
    if (lastDev_.kind == DeviceInfo::File) fileFollowVfo(tune);   // a recording: the VFO moves, the spectrum does not
    // a retune that does not move (the gain, the AGC) leaves a second mode's receiver alone: placing it again would restart it
    const bool moved = std::fabs(oldCentre - radioTune(tune).centerHz) > 0.5;
    { const double wc_ = lastDev_.kind != DeviceInfo::File ? wideSpanCentreHz(radioTune(tune).centerHz, offHz_.load()) : fileCentreHz_.load();   /* offset tuning: the samples are mixed back to the channel centre */ wide_.setCenterHz(wc_); wideAllCentre_.store(wc_); }
    if (lastDev_.isRadio()) rxAis_.setCenterHz(radioTune(tune).centerHz);   // AIS runs beside other modes: it follows in all of them
    followRetune(tune, moved);
    refreshSecondary(moved);
    if (moved) forgetT2mi();
    return true;
}

// Every receiver was set up for the rate the radio had at start(); a retune that changes it (another rate asked for, or the radio
// picking a different one) would leave them decoding at the wrong rate, so the engine starts again with the new settings
// A driver note is logged when it is new (a retune that brings the same one again, as the AGC does, does not fill the log)
void Engine::setNote(const std::string& n, bool retune) {
    {
        std::lock_guard<std::mutex> lk(noteMu_);
        std::string& slot = retune ? retuneNote_ : note_;
        if (n == slot) return;
        slot = n;
    }
    if (!n.empty()) log("note: " + n);
}

bool Engine::restartIfRateChanged(const TuneSettings& tune) {
    if (!src_) return false;
    const bool chip = wantsTvChip(lastDev_, tune) != tvChip_.load();   // into or out of DVB-T by the stick's own receiver: another source
    if (!chip && (tvChip_ || std::fabs(src_->sampleRate() - srcRate_) < 0.5)) return false;
    if (!chip) {
        char b[160];
        snprintf(b, sizeof b, "the radio now runs at %.3f Msps (was %.3f): restarting the receivers", src_->sampleRate() / 1e6, srcRate_ / 1e6);
        log(b);
    }
    const DeviceInfo dev = lastDev_;
    const FileOptions file = lastFile_;
    engineRestartDecodeShiftHz() = dev.kind != DeviceInfo::File ? decodeShiftHz_.load() : 0.0;
    stop();
    start(dev, tune, file);
    engineRestartDecodeShiftHz() = 0.0;
    return true;
}

bool Engine::retuneReset(const TuneSettings& tune) {
    std::lock_guard<std::recursive_mutex> ctl(engineControlMutex());
    if (!src_) { DIAG_DEBUG(354074, "A retune with a receiver reset was requested while no radio is open, so it is ignored."); return false; }
    std::string err;
    holdDelivery(300);
    if (!src_->retune(hwTune(tune), err)) {
        log("retune failed: " + err);
        DIAG(876774, "The radio refused the new tuning of a retune with a receiver reset (%s), so it stays on the previous frequency and rate.", err.c_str());
        return false;
    }
    setNote(err, true);
    if (restartIfRateChanged(tune)) return running_;
    double oldCentre = 0;
    { std::lock_guard<std::mutex> lk(tuneMu_); oldCentre = radioTune(lastTune_).centerHz; lastTune_ = tune; }
    if (lastDev_.kind == DeviceInfo::File) fileFollowVfo(tune);   // a recording: the VFO moves, the spectrum does not
    // a retune that does not move (the gain, the AGC) leaves a second mode's receiver alone: placing it again would restart it
    const bool moved = std::fabs(oldCentre - radioTune(tune).centerHz) > 0.5;
    { const double wc_ = lastDev_.kind != DeviceInfo::File ? wideSpanCentreHz(radioTune(tune).centerHz, offHz_.load()) : fileCentreHz_.load();   /* offset tuning: the samples are mixed back to the channel centre */ wide_.setCenterHz(wc_); wideAllCentre_.store(wc_); }
    if (lastDev_.isRadio()) rxAis_.setCenterHz(radioTune(tune).centerHz);   // AIS runs beside other modes: it follows in all of them
    followRetune(tune, moved);
    refreshSecondary(moved);
    if (moved) forgetT2mi();
    resetReq_ = true;
    return true;
}

}   // namespace dect2
