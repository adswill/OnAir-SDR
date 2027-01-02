// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Engine::start(): opens the source, plans offset tuning, configures every receiver for the new sample rate and channel, and
// starts the worker threads. The long body is split into small steps called in the original order.
#include "dect2/dmr/dmr_csv.h"
#include "dect2/engine/wide_freq.h"
#include "dect2/engine/engine.h"
#include "dect2/common/diag.h"
#include "dect2/automation/engine.h"
#include "engine_ctl.h"
#include "engine_internal.h"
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

// An OnAir server: the address and the token, a check of both, then the client's threads; the app keeps the server's frequency and mode in
// step with its own (app_state.cpp remoteSync). The receiver stays the server's: stopping here only disconnects.
bool Engine::startRemote(const DeviceInfo& dev, const TuneSettings& tune) {
    std::string host;
    int port = 0;
    if (!onairc::splitAddress(dev.nativeArgs, host, port)) {
        std::lock_guard<std::mutex> lk(noteMu_); startErr_ = "the server's address is not valid";
        return false;
    }
    auto c = std::make_shared<OnAirClient>(host, port, onairToken(dev.nativeArgs));
    std::string err;
    if (!c->start(err)) {
        log("OnAir server " + dev.nativeArgs + ": " + err);
        DIAG_ERROR(283597, "The OnAir server %s could not be used (%s), so the receiver stays stopped.", dev.nativeArgs.c_str(), err.c_str());
        std::lock_guard<std::mutex> lk(noteMu_); startErr_ = err;
        return false;
    }
    c->setGain(tune.gainDb);
    c->setSampleRate(tune.rateChosen ? tune.sampleRate : 0);   // 0: the server's own choice for the mode (it may hold a rate of an earlier session)
    c->run(true);
    { std::lock_guard<std::mutex> lk(remoteMu_); remote_ = std::move(c); }
    remoteCentreHz_ = 0;
    fileCentreHz_ = 0;
    decodeShiftHz_ = 0;   // a remote capture starts centred on the server's dial, not a prior file/sticky shift (#1135)
    rate_ = tune.sampleRate;
    { std::lock_guard<std::mutex> lk(noteMu_); startErr_.clear(); note_ = "the OnAir server runs the receiver; this computer shows its spectrum and plays its sound"; retuneNote_.clear(); }
    log("connected to the OnAir server " + dev.nativeArgs);
    startEpoch_++;
    remoteOn_ = true;
    running_ = true;
    return true;
}

bool Engine::start(const DeviceInfo& dev, const TuneSettings& tune, const FileOptions& file) {
    std::lock_guard<std::recursive_mutex> ctl(engineControlMutex());
    const double keepShiftHz = engineRestartDecodeShiftHz();
    engineRestartDecodeShiftHz() = 0.0;
    stop();
    { std::lock_guard<std::mutex> lk(rxMu_); rxTel_ = RxTelemetry(); }   // the last report of the previous mode must not be shown as this mode's (its seq stays below rxPub_)
    if (dev.kind == DeviceInfo::Native && dev.board == "onair-server") return startRemote(dev, tune);
    cpuAccounts();   // the receiver's CPU accounts (its number may have changed since the last start)
    radioMaxHz_ = dev.maxRateHz > 0 ? dev.maxRateHz : dev.kind == DeviceInfo::HackRF ? 20e6 : 0;
    noTuneOffset_ = dev.tunesAtDial();   // a sound card or a Hamlib rig's audio has no DC spike to tune off: the signal is where the IF centre puts it (0 Hz)
    radioMissing_ = 0; radioMissEvents_ = 0; cpuDropEvents_ = 0; ringDroppedSeen_ = 0; srcLostEvents_ = 0; ringLostSeen_ = 0; lastSrcLostNs_ = 0; cpuCause_ = 0; loopMarks_.clear();
    lastRadioMissNs_ = 0; lastCpuDropNs_ = 0; loadPct_ = 0; cpuPct_ = 0; loadT_ = 0; deliveredPct_ = -1; delivRate_.restart();
    holdDelivery(1000);   // a radio often stutters while its stream starts
    std::string err;
    if (int holder = 0; !claimDevice(dev, receiverId_, &holder)) {
        log("this radio is in use by " + deviceHolderText(holder));
        DIAG(368551, "The radio %s is already in use by another receiver, so this receiver does not start.", dev.name.c_str());
        return false;
    }
    if (dev.kind == DeviceInfo::File)
        src_ = makeFileSource(file.path, file.format, file.sampleRate, file.loop, file.offsetBytes, file.endBytes, file.bigEndian);
    else
        src_ = makeSource(dev);
    tvChip_ = false; tvChipSeq_ = 0; tvChipShown_ = -1;
    if (wantsTvChip(dev, tune)) {
        // DVB-T on an RTL-SDR: the stick's own receiver. Its samples (3.2 MHz at most) could not hold the channel.
        auto tv = makeTvChipSource(dev);
        std::string why;
        if (tv) {
            tv->setPacketSink([this](const uint8_t* pk, size_t n, double secs) { if (running_ && !stopReq_) onTsPackets(pk, n, secs); });   // nothing before start() is through
            if (tv->start(hwTune(tune), ring_, why)) { src_ = std::move(tv); tvChip_ = true; }
        }
        TvChipStatus c;
        if (!tvChip_ && tv && tv->tvChip(c) && c.unsupported) tvChipRefused_ = dev.name;   // another tuner stays another tuner; a busy stick may be free the next time
        if (!tvChip_ && !why.empty()) { log("DVB-T by the stick's own receiver is not possible: " + why); }
    }
    if (!src_) {
        log("no source");
        DIAG_ERROR(968464, "No sample source could be created for the device %s, so the receiver does not start.", dev.name.c_str());
        releaseDevice(receiverId_);
        return false;
    }
    offHz_ = 0; offRate_ = 0; offsetDc_ = false;
    std::string offNote;
    // HD Radio AM: the carrier, which the receiver locks to, would sit on the radio's own DC spike and be taken out with it (by the driver too: an
    // SDRplay left 9 dB less of it and nothing locked, #1063). So the radio is always tuned beside the station, and the spike is never removed
    const bool amCarrier = stdMode_.load() == 23 && hdrIsAmBand(tune.centerHz / 1e6);
    if (tvChip_) {}   // no samples, nothing to offset
    else if (autoOffset_ && dev.isRadio() && offsetAllowed(tune.centerHz) && mtvOn_.load() && multiChannelSupported(stdMode_.load()) && wholeSpanFits(stdMode_.load(), tune.sampleRate, tune.bandwidthMhz, 0)) {
        // a wide capture for multi-channel TV: the DC spike is inside the span whatever the offset (it would sit in a neighbouring channel), and
        // shifting 60 Msps back by the offset costs a double-precision mixer pass over every sample: the spike is removed instead
        offsetDc_ = true;
    } else if ((autoOffset_ || amCarrier) && dev.isRadio() && !dev.tunesAtDial() && dev.kind != DeviceInfo::Group && dev.board != "kiwisdr" && offsetAllowed(tune.centerHz)) {   // not a 12 kHz window
        // a HackRF has no listed maximum (20 Msps); the HackRF Pro tunes exactly only at up to 10 Msps and at 20, so it gets 20 above 10
        double maxRate = dev.maxRateHz > 0 ? dev.maxRateHz : dev.kind == DeviceInfo::HackRF ? 20e6 : 0;
        // a link slower than the converter (a PlutoSDR on its USB cable): no faster than it carries, or than the mode already runs above it
        if (linkCapHz(dev, tune) > 0) maxRate = std::max(tune.sampleRate, linkCapHz(dev, tune));
        OffsetPlan p = planOffset(tune.bandwidthMhz * 1e6, tune.sampleRate, maxRate, dev.minRateHz);
        if (p.ok && dev.kind == DeviceInfo::HackRF && p.rateHz > 10e6) p.rateHz = 20e6;
        // the only frequency test here: a radio cannot be tuned below 0 Hz, so a channel closer to 0 than the offset keeps the DC removal instead
        if (p.ok && tune.centerHz - p.offsetHz < 0) { p.ok = false; p.why = "the channel is too close to 0 Hz"; }
        if (p.ok) { offHz_ = p.offsetHz; offRate_ = p.rateHz; }
        else { offsetDc_ = !amCarrier; offNote = "offset tuning not possible (" + p.why + (amCarrier ? "): the carrier sits on the DC spike" : "): removing the DC spike instead"); }
    }
    // the spectrum analyser on a HackRF: the radio's own sweep (DECT2_SPECAN_STEPPED=1 steps it like any other radio)
    specanSweep_ = stdMode_.load() == 44 && dev.kind == DeviceInfo::HackRF && !getenv("DECT2_SPECAN_STEPPED") &&
                   !(converterFromRadio(tune.radio).active && tune.radio.at(convKeyPreset()) == ifReceiverPreset());   // behind another receiver only the IF is there to see
    { std::lock_guard<std::mutex> lk(noteMu_); startErr_.clear(); }
    ring_.setCapacity(ringCapacityFor(hwTune(tune).sampleRate));   // by the radio's own rate (offset tuning runs it faster than the mode)
    ring_.clear();
    ring_.resetDropped();
    TuneSettings hw = hwTune(tune);
    hw.stepSweep = stdMode_.load() == 44 && dev.isRadio() && !specanSweep_;   // the radio sets itself up for many far retunes
    if (!tvChip_ && !src_->start(hw, ring_, err)) {   // (the chip runs already)
        log("source start failed: " + err + " (" + dev.name + ")");   // the radio the user selected, so a failure names it
        DIAG_ERROR(283584, "The radio %s did not start (%s), so the receiver stays stopped.", dev.name.c_str(), err.c_str());
        { std::lock_guard<std::mutex> lk(noteMu_); startErr_ = err.empty() ? "the radio did not start" : err; }
        src_.reset();
        releaseIfReceiver();
        releaseDevice(receiverId_);
        return false;
    }
    if (offHz_ > 0 && src_->sampleRate() / 2 < offHz_ + tune.bandwidthMhz * 0.5e6) {
        // the radio did not take the rate the offset needs: back on the channel, with the DC removal
        offNote = "offset tuning not possible (the radio runs at " + std::to_string(src_->sampleRate() / 1e6).substr(0, 5) + " Msps)" + (amCarrier ? ": the carrier sits on the DC spike" : ": removing the DC spike instead");
        offHz_ = 0; offRate_ = 0; offsetDc_ = !amCarrier;
        std::string e2;
        if (!src_->retune(hwTune(tune), e2)) {
            log("retune failed: " + e2);
            DIAG(150014, "Returning the radio to the channel centre after the offset rate was refused failed (%s), so the radio may stay tuned to the offset.", e2.c_str());
        }
    }
    { std::lock_guard<std::mutex> lk(noteMu_); note_.clear(); retuneNote_.clear(); }
    setNote(offNote.empty() ? err : err.empty() ? offNote : err + "; " + offNote, false);
    srcRate_ = src_->sampleRate();
    rate_ = srcRate_;
    {   // 3.5: what was asked of the radio and what it confirmed, so a rate that is not the chosen one is in the log with its reason
        const double asked = hwTune(tune).sampleRate;
        char b[200];
        if (std::fabs(srcRate_ - tune.sampleRate) > tune.sampleRate * 1e-3 || std::fabs(asked - srcRate_) > srcRate_ * 1e-3) {
            snprintf(b, sizeof b, "sample rate: the mode asks %.3f Msps, the radio was set to %.3f and confirmed %.3f Msps%s", tune.sampleRate / 1e6, asked / 1e6, srcRate_ / 1e6,
                     offHz_ > 0 ? " (offset tuning)" : radioDecimation(tune) > 1 ? " (decimation in OnAir SDR)" : std::fabs(asked - srcRate_) > srcRate_ * 1e-3 ? " (the driver rounded it)" : "");
        } else snprintf(b, sizeof b, "sample rate: the radio runs at %.3f Msps as asked", srcRate_ / 1e6);
        log(b);
    }
    live_ = src_->realtimeHardware();
    if (tvChip_) log("DVB-T: the stick's own receiver decodes the channel; it sends no samples, so there is no spectrum");
    if (tmSeconds_ > 0 && dev.kind != DeviceInfo::File) tm_.configure(tmSeconds_, srcRate_, tmDecim_, tmBudgetMB_);   // the time machine (time_machine.h)
    // FT8 / WSPR slots: a live radio follows the system clock; a recording or the test signal starts anywhere in a slot, so the
    // slots are found from the signals
    hfdig().ftx().setSlotSearch(!live_.load());
    offMix_.set(offHz_, srcRate_);
    offResample_ = false;
    if (offHz_ > 0) {
        // back to the mode's rate after the shift (if the radio runs faster than the mode asked for)
        if (tune.sampleRate > 0 && srcRate_ > tune.sampleRate * 1.001 && offRs_.configure(srcRate_, tune.sampleRate)) { offRs_.reset(); offResample_ = true; rate_ = tune.sampleRate; }
        char b[200];
        snprintf(b, sizeof b, "offset tuning: the radio sits %.3f MHz below the channel at %.2f Msps, its DC spike outside the channel; the receiver gets %.3f Msps",
                 offHz_.load() / 1e6, srcRate_ / 1e6, rate_.load() / 1e6);
        log(b);
    } else if (radioDecimation(tune) > 1 && live_.load() && tune.sampleRate > 0 && srcRate_ > tune.sampleRate * 1.001 && offRs_.configure(srcRate_, tune.sampleRate)) {
        // "Decimate in OnAir" (#233): the radio was asked for a multiple of the mode's rate (radioTune); the receivers get the mode's rate
        offRs_.reset(); offResample_ = true; rate_ = tune.sampleRate;
        char b[160];
        snprintf(b, sizeof b, "decimation in OnAir SDR: the radio runs at %.3f Msps, the receiver gets %.3f Msps", srcRate_ / 1e6, rate_.load() / 1e6);
        log(b);
    }
    if (dev.kind == DeviceInfo::File) {   // a recording: the spectrum stays on its centre, the tune frequency is the VFO (a decode shift)
        fileCentreHz_ = file.centreHz > 0 ? file.centreHz : tune.centerHz;
        const double lim = 0.45 * rate_.load();
        decodeShiftHz_ = std::min(lim, std::max(-lim, tune.centerHz - fileCentreHz_.load()));
    } else {
        fileCentreHz_ = 0;
        const double lim = 0.45 * rate_.load();
        decodeShiftHz_ = keepShiftHz != 0.0 && lim > 0 ? std::min(lim, std::max(-lim, keepShiftHz)) : 0.0;   // internal rate-change restart keeps sticky shift; explicit start clears stale shift (#1135)
    }
    drmSearch_ = dev.kind == DeviceInfo::File && std::fabs(decodeShiftHz_.load()) <= 600;   // drmSearchFile(): only while the box is on the centre
    drmSearchFind_.reset();
    autoVfoHz_ = 0;
    dcn_.set(rate_.load()); dcn_.reset();
    decodeMix_.set(decodeShiftHz_.load(), rate_.load());   // sticky tuning, mixed just before the receiver (after the offset resampler)
    {
        std::lock_guard<std::mutex> lk(tuneMu_);
        lastDev_ = dev; lastTune_ = tune; lastFile_ = file;
        lastNetwork_ = dev.isNetwork();
    }
    radioLost_ = false; lastSamples_ = std::chrono::steady_clock::now(); reconnectErr_.clear();
    automation::receiverState("started", "receiver started");
    logP1Count_ = 0; logGi_ = -2; logState_ = -1; logFrameSyms_ = 0;
    bwMhz_ = tune.channelBwMhz > 0 ? tune.channelBwMhz : tune.bandwidthMhz; bwActive_ = bwMhz_;   // (a custom capture bandwidth does not change the width of the signal)
    bwDetected_ = 0; bwReset_ = true; bwReq_ = false;
    // configuring a receiver makes it say its rate line ("Balise: the sample rate is too low", "APRS / Packet: listening...", ...); those
    // are not this mode's, so they stay out of the log (they appeared on every restart after the first, #SARSAT)
    rxLogQuiet_ = true;
    wantReceivers();
    configureTvReceivers(dev, tune);
    placeNarrowReceivers(dev, tune);
    configureDecoderReceivers(dev, tune);
    configureDataReceivers(dev, tune);
    rxLogQuiet_ = false;
    checkRateAndResetState(dev, tune);
    rxLogQuiet_ = true;
    freshenReceivers();
    rxLogQuiet_ = false;
    announceAndRun(dev, tune);
    return true;
}

// Configures the TV, DAB, FM, DVB-S, DTMB, analog TV and first group of receivers for the current sample rate
void Engine::configureTvReceivers(const DeviceInfo& dev, const TuneSettings& tune) {
    const double chanBw = tune.channelBwMhz > 0 ? tune.channelBwMhz : tune.bandwidthMhz;   // the signal's channel; a custom capture bandwidth is the radio's, not the channel's
    if (wants(rx_)) rx_.configure(rate_, chanBw);
    {   // the resampler on its own thread: live radios on Windows by default (not yet tried elsewhere); DECT2_PIPELINE=0/1 forces it off/on
#ifdef _WIN32
        bool pipe = src_->realtimeHardware();
#else
        bool pipe = false;
#endif
        if (const char* e = getenv("DECT2_PIPELINE")) pipe = atoi(e) != 0;
        if (wants(rx_)) rx_.setPipelined(pipe);
    }
    if (wants(rxT_)) rxT_.configure(rate_, chanBw);
    {   // DVB-T: the error correction on its own thread for a live radio, so the analysis thread only demodulates (DECT2_PIPELINE=0/1 forces it)
        bool pipe = src_->realtimeHardware();
        if (const char* e = getenv("DECT2_PIPELINE")) pipe = atoi(e) != 0;
        if (wants(rxT_)) rxT_.setPipelined(pipe);
    }
    if (wants(rxT_)) rxT_.setPacketCallback([this](const uint8_t* pk, size_t n, double secs) { onTsPackets(pk, n, secs); });
    if (wants(rxA_)) rxA_.configure(rate_);
    if (wants(rxA_)) rxA_.setBlocking(!src_->realtimeHardware());
    if (wants(rxA_)) rxA_.setPacketCallback([this](const uint8_t* pk, size_t n, double secs) { onTsPackets(pk, n, secs); });   // runs on the ATSC worker thread
    if (wants(rxD_)) rxD_.configure(rate_);
    if (wants(rxD_)) rxD_.setPacketCallback([this](const uint8_t* pk, size_t n, double secs) { onTsPackets(pk, n, secs); });   // DMB video, on the receiver thread
    if (wants(rxI_)) rxI_.configure(rate_, tune.isdbtBwMhz);
    if (wants(rxI_)) rxI_.setPacketCallback([this](const uint8_t* pk, size_t n, double secs) { onTsPackets(pk, n, secs); });
    if (wants(rxTsb_)) rxTsb_.configureTsb(rate_, tune.isdbtBwMhz == 7 || tune.isdbtBwMhz == 8 ? tune.isdbtBwMhz : 6, 0);
    if (wants(rxTsb_)) rxTsb_.setPacketCallback([this](const uint8_t* pk, size_t n, double secs) { onTsPackets(pk, n, secs); });
    if (wants(rxFm_)) rxFm_.configure(rate_);
    if (wants(rxFm_)) rxFm_.setStationFinder(lastDev_.kind == DeviceInfo::File || lastDev_.kind == DeviceInfo::Synthetic);   // a live radio stays on the frequency tuned: a weak station is not traded for a strong neighbour
    if (wants(rxFm_) && stdMode_.load() == 7 && !rxFm_.ready()) log("FM needs a sample rate of at least 500 ksps");
    if (wants(rxDvbs_)) rxDvbs_.configure(rate_);
    if (wants(rxDvbs_)) rxDvbs_.setPacketCallback([this](const uint8_t* pk, size_t n, double secs) { rxDvbs_.feedTs(pk, n); onTsPackets(pk, n, secs); });   // runs on the receiver thread
    if (wants(rxDvbs_)) rxDvbs_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxDtmb_)) rxDtmb_.configure(rate_, chanBw);
    if (wants(rxDtmb_)) rxDtmb_.setPacketCallback([this](const uint8_t* pk, size_t n, double secs) { onTsPackets(pk, n, secs); });   // runs on the receiver thread
    if (wants(rxDtmb_)) rxDtmb_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxCmmb_)) rxCmmb_.configure(rate_, chanBw);
    if (wants(rxCmmb_)) rxCmmb_.setPacketCallback([this](const uint8_t* pk, size_t n, double secs) { onTsPackets(pk, n, secs); });   // runs on the receiver thread
    if (wants(rxCmmb_)) rxCmmb_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxAtv_)) rxAtv_.configure(rate_);
    if (wants(rxAtv_)) rxAtv_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxDmr_)) rxDmr_.configure(rate_);
    if (wants(rxDmr_)) rxDmr_.setCallQueue(&dmrcsv::queue());
    if (wants(rxDmr_)) rxDmr_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxDrm_)) rxDrm_.configure(rate_);
    if (wants(rxDrm_)) rxDrm_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxAdsb_)) rxAdsb_.configure(rate_);
    if (wants(rxAdsb_)) rxAdsb_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxGnss_)) rxGnss_.configure(rate_);
    if (wants(rxGnss_)) rxGnss_.setLogCallback([this](const std::string& s) { rxLog(s); });
    rxCats_.setLive(dev.isRadio() && dev.board != "simtx");   // also for a later change to CATS while running
    if (wants(rxGnss_)) rxGnss_.setClockCompare(dev.isRadio());   // the satellites' UTC against the computer's clock: a radio only (a file or the simulator keeps its own date)
    if (wants(rxA3_)) rxA3_.setPaced(true);
    if (wants(rxA3_)) rxA3_.configure(rate_);
    if (wants(rxA3_)) rxA3_.setBlocking(!src_->realtimeHardware());
    if (wants(rxA3_)) rxA3_.setPacketCallback([this](const uint8_t* pk, size_t n, double secs) { onTsPackets(pk, n, secs); });   // runs on the ATSC 3.0 worker thread
    wide_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (!ensuring_) vfo_.configure(rate_);   // multi-VFO: the extra channels follow the capture's rate
}

// Gives every narrow-channel receiver the channel offset and centre/dial frequency it needs
void Engine::placeNarrowReceivers(const DeviceInfo& dev, const TuneSettings& tune) {
    {   // a narrow channel sits tuneOffsetHz away from the radio's centre (a file holds the channel as recorded: no offset)
        const ModeTuning* mto = modeTuning(stdMode_.load());
        const double o = mto && dev.kind != DeviceInfo::File && !dev.tunesAtDial() ? -tuneOffsetAt(*mto, tune.sampleRate, tune.signalBwMhz() * 1e6) : 0.0;
        for (int wm : WideModes::modes()) if (std::find(wideReady_.begin(), wideReady_.end(), wm) != wideReady_.end()) wide_.configure(wm, rate_, o);
        // offset tuning: the radio sits offHz_ below, the samples are mixed back to the channel centre (offMix_), so the span centre is the channel's
        { const double wc_ = dev.kind != DeviceInfo::File ? wideSpanCentreHz(radioTune(tune).centerHz, offHz_.load()) : fileCentreHz_.load(); wide_.setCenterHz(wc_); wideAllCentre_.store(wc_); }   // the logs of a whole-span decoder keep their rows' frequencies over a retune
        if (wants(rxSonde_)) rxSonde_.setSignalOffset(o);
        if (wants(rxAis_)) rxAis_.setSignalOffset(o);
        if (wants(rxAis_)) rxAis_.setCenterHz(dev.isRadio() ? radioTune(tune).centerHz : dev.kind == DeviceInfo::File && rate_ >= 5e6 ? fileCentreHz_.load() : 0.0);   // a wide capture holds the long-range channels too
        if (wants(rxMarine_)) rxMarine_.setSignalOffset(o);
        if (wants(rxSitor_)) rxSitor_.setSignalOffset(o);
        if (wants(rxAcars_)) rxAcars_.setSignalOffset(o);
        if (wants(rxAcars_)) { if (dev.kind != DeviceInfo::File) rxAcars_.setCenterHz(radioTune(tune).centerHz); }   // channel frequencies and the 25 kHz grid come from it
        if (wants(rxInmc_)) rxInmc_.setSignalOffset(o);
        if (wants(rxAero_)) rxAero_.setSignalOffset(o);
        if (wants(rxIridium_)) rxIridium_.setSignalOffset(o);
        if (wants(rxMesh_)) rxMesh_.setSignalOffset(o);
        if (wants(rxPager_)) rxPager_.setSignalOffset(o);
        if (wants(rxPacket_)) rxPacket_.setSignalOffset(o);
        if (wants(rxHfdig_)) rxHfdig_.setSignalOffset(o);
        if (wants(rxHfdig_)) rxHfdig_.setDialHz(dev.kind != DeviceInfo::File ? tune.centerHz : 0.0);   // the dial of every FT8 / FT4 / WSPR decode (Band / Dial MHz, PSK Reporter); the multi-band monitor is centred from it
        if (wants(rxAirband_)) rxAirband_.setSignalOffset(o);
        if (wants(rxVdl2_)) rxVdl2_.setSignalOffset(o);
        if (wants(rxVdl2_)) rxVdl2_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);
        if (wants(rxDme_)) rxDme_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);   // the channel number of the tuned reply frequency
        if (wants(rxAirband_)) rxAirband_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);   // the channels are placed from it
        if (wants(rxIsm_)) rxIsm_.setSignalOffset(o);
        if (wants(rxIsm_)) rxIsm_.setRealtime(dev.kind != DeviceInfo::File);   // a radio: feed() never waits (#542); a file: nothing is dropped
        if (wants(rxIsm_)) rxIsm_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);   // the devices' frequencies
        if (wants(rxVor_)) rxVor_.setSignalOffset(o);
        if (wants(rxVor_)) rxVor_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);   // VOR, localizer, glide slope or marker by the frequency
        if (wants(rxNdb_)) rxNdb_.setSignalOffset(o);
        if (wants(rxM17_)) rxM17_.setSignalOffset(o);
        if (wants(rxDmr_)) setVoiceChannel(10, tune.centerHz);   // the calls carry the channel's frequency
        if (wants(rxM17_)) setVoiceChannel(32, tune.centerHz);
        if (wants(rxDstar_)) setVoiceChannel(34, tune.centerHz);
        if (wants(rxNxdn_)) setVoiceChannel(39, tune.centerHz);
        if (wants(rxDpmr_)) setVoiceChannel(46, tune.centerHz);
        if (wants(rxP25_)) setVoiceChannel(51, tune.centerHz);
        if (wants(rxFusion_)) setVoiceChannel(129, tune.centerHz);
        if (wants(rxP25p2_)) setVoiceChannel(181, tune.centerHz);
        if (wants(rxHfdl_)) rxHfdl_.setSignalOffset(o);
        if (wants(rxHfdl_)) rxHfdl_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : (tune.centerHz >= 2e6 && tune.centerHz <= 30e6 ? tune.centerHz : 0.0));   // the channels are placed from it; a recording: the frequency entered for it (HFDL is HF), else 8.9 MHz
        if (wants(rxCell_)) rxCell_.setSignalOffset(o);
        if (wants(rxCell_)) rxCell_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);   // the cells' EARFCNs
        if (wants(rxCw_)) rxCw_.setSignalOffset(o);
        if (wants(rxDstar_)) rxDstar_.setSignalOffset(o);
        if (wants(rxNxdn_)) rxNxdn_.setSignalOffset(o);
        if (wants(rxDpmr_)) rxDpmr_.setSignalOffset(o);
        if (wants(rxMac_)) rxMac_.setSignalOffset(o);
        if (wants(rxMuse_)) rxMuse_.setSignalOffset(o);
        if (wants(rxP25_)) rxP25_.setSignalOffset(o);
        if (wants(rxGsmr_)) rxGsmr_.setSignalOffset(o);
        if (wants(rxGsmr_)) rxGsmr_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);   // the carriers' ARFCNs
        if (wants(rxTetra_)) rxTetra_.setSignalOffset(o);
        if (wants(rxTetra_)) rxTetra_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);   // the carriers' frequencies
        if (wants(rxPsk_)) rxPsk_.setSignalOffset(o);
        if (wants(rxJs8_)) rxJs8_.setSignalOffset(o);
        if (wants(rxAle_)) rxAle_.setSignalOffset(o);
        if (wants(rxAle_)) rxAle_.setDialHz(dev.kind != DeviceInfo::File ? tune.centerHz : 0.0);   // the dial, logged with each call
        if (wants(rxOrb_)) rxOrb_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);   // absolute frequencies and Doppler
        if (wants(rxBle_)) rxBle_.setSignalOffset(o);
        if (wants(rxBtc_)) rxBtc_.setSignalOffset(o);
        if (wants(rxBtc_)) rxBtc_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);   // which 1 MHz channels the capture covers
        if (wants(rxBle_)) rxBle_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : (fileCentreHz_.load() >= 2.38e9 && fileCentreHz_.load() <= 2.5e9 ? fileCentreHz_.load() : 0.0));   // the advertising channel tried first (a recording: its centre in the 2.4 GHz band)
        if (wants(rxQo100_)) rxQo100_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);   // the IF: where the beacons and transponders lie
        if (wants(rxTime_)) rxTime_.setSignalOffset(o);
        if (wants(rxCube_)) rxCube_.setSignalOffset(o);
        if (wants(rxGs_)) rxGs_.setSignalOffset(o);
        if (wants(rxGs_)) rxGs_.setDialHz(dev.kind != DeviceInfo::File ? tune.centerHz : 0.0);   // places the 13 channels
        if (wants(rxVdes_)) rxVdes_.setSignalOffset(o);
        if (wants(rxVdes_)) rxVdes_.setDialHz(dev.kind != DeviceInfo::File ? tune.centerHz : 0.0);   // places the ASM channels and the VDE-TER bands
        if (wants(rxFlarm_)) rxFlarm_.setSignalOffset(o);
        if (wants(rxAdsl_)) rxAdsl_.setSignalOffset(o);
        if (wants(rxAvRoad_)) rxAvRoad_.setSignalOffset(o);
        if (wants(rxX40_)) { rxX40_.setSignalOffset(o); rxX40_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0); }
        if (wants(rxAvRoad_)) rxAvRoad_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);
        if (wants(rxAdsl_)) rxAdsl_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);   // which channels are in the capture
        if (wants(rxDji_)) rxDji_.setSignalOffset(o);
        if (wants(rxDji_)) rxDji_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);   // the bands and frequencies of the signals
        if (wants(rxCube_)) rxCube_.setDialHz(dev.kind != DeviceInfo::File ? tune.centerHz : 0.0);   // names frames after the satellite table
        if (wants(rxLr_)) rxLr_.setSignalOffset(o);
        if (wants(rxLw_)) rxLw_.setSignalOffset(o);
        if (wants(rxLw_)) rxLw_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);
        if (wants(rxLs_)) rxLs_.setSignalOffset(o);
        if (wants(rxPac_)) rxPac_.setSignalOffset(o);
        if (wants(rxEsg_)) rxEsg_.setSignalOffset(o);
        if (wants(rxRoshf_)) rxRoshf_.setSignalOffset(o);
        if (wants(rxSsdv_)) rxSsdv_.setSignalOffset(o);
        if (wants(rxEbi_)) rxEbi_.setSignalOffset(o);
        if (wants(rxInmsat_)) rxInmsat_.setSignalOffset(o);
        if (wants(rxRc_)) rxRc_.setSignalOffset(o);
        if (wants(rxXlink_)) rxXlink_.setSignalOffset(o);
        for (auto& r : rxCis_) if (wants(r)) r.setSignalOffset(o);
        for (auto& r : rxW1a_) if (wants(r)) r.setSignalOffset(o);
        if (wants(rxXlink_)) rxXlink_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);
        if (wants(rxRc_)) rxRc_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);
        if (wants(rxNrf_)) rxNrf_.setSignalOffset(o);
        if (wants(rxSens_)) rxSens_.setSignalOffset(o);
        if (wants(rxBgan_)) { rxBgan_.setSignalOffset(o); rxBgan_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0); }
        if (wants(rxSfer_)) rxSfer_.setSignalOffset(o);
        if (wants(rxLtpos_)) rxLtpos_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);
        if (wants(rxFbr_)) { rxFbr_.setSignalOffset(o); rxFbr_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0); }   // Fleet Broadcast: the Doppler shift is searched around this
        if (wants(rxAtis_)) rxAtis_.setSignalOffset(o);
        if (wants(rxSelcal_)) rxSelcal_.setSignalOffset(o);
        if (wants(rxSelcal_)) rxSelcal_.setDialHz(tune.centerHz);
        if (wants(rxFy3a_)) rxFy3a_.setSignalOffset(o);
        for (auto& w : rxWx_) if (wants(w)) w.setSignalOffset(o);
        for (auto& w : rxSd3_) if (wants(w)) w.setSignalOffset(o);
        for (auto& h : rxHs_) if (wants(h)) h.setSignalOffset(o);
        for (auto& w : rxXb_) if (wants(w)) w.setSignalOffset(o);
        if (wants(rxFy3m_)) rxFy3m_.setSignalOffset(o);
        for (auto& h : rxHfu_) if (wants(h)) h.setSignalOffset(o);
        for (auto& h : rxHfm_) if (wants(h)) h.setSignalOffset(o);
        if (wants(rxRpr_)) rxRpr_.setSignalOffset(o);
        if (wants(rxCats_)) rxCats_.setSignalOffset(o);
        if (wants(rxMobitex_)) rxMobitex_.setSignalOffset(o);
        if (wants(rxSidewalk_)) rxSidewalk_.setSignalOffset(o);
        if (wants(rxP3i_)) rxP3i_.setSignalOffset(o);
        if (wants(rxThuraya_)) rxThuraya_.setSignalOffset(o);
        if (wants(rxThuraya_)) rxThuraya_.setDialFreqHz(tune.centerHz);   // carrier numbers come from the tuned frequency (a recording: the frequency set for it)
        if (wants(rxDtr_)) rxDtr_.setSignalOffset(o);
        if (wants(rxDtr_)) rxDtr_.setDialFreqHz(tune.centerHz);
        if (wants(rxSr_)) { rxSr_.setSignalOffset(o); rxSr_.setWidthHz(tune.signalBwMhz() * 1e6); rxSr_.setTunedHz(tune.centerHz); }   // Unknown signal reader: the tuned channel
        if (wants(rxAtcs_)) { rxAtcs_.setSignalOffset(o); rxAtcs_.setCenterHz(decodeCentreHz(tune, dev.kind)); }   // the channel plan lies at its real frequencies
        if (wants(rxPtc_)) { rxPtc_.setSignalOffset(o); rxPtc_.setCenterHz(decodeCentreHz(tune, dev.kind)); }
        if (wants(rxNavdat_)) rxNavdat_.setSignalOffset(o);
        if (wants(rxWbhf_)) rxWbhf_.setSignalOffset(o);
        if (wants(rxLrfhss_)) rxLrfhss_.setSignalOffset(o);
        if (wants(rxAuracast_)) rxAuracast_.setSignalOffset(o);
        if (wants(rxXf_)) rxXf_.setSignalOffset(o);
        if (wants(rxXf_)) rxXf_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);
        if (wants(rxPh2_)) rxPh2_.setSignalOffset(o);
        if (wants(rxPh3_)) rxPh3_.setSignalOffset(o);
        if (wants(rxPh4_)) rxPh4_.setSignalOffset(o);
        if (wants(rxSw_)) rxSw_.setSignalOffset(o);
        if (wants(rxSw_)) rxSw_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);
        if (wants(rxInmsat_)) rxInmsat_.setCenterFrequency(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);
        if (wants(rxPskd_)) rxPskd_.setSignalOffset(o);
        if (wants(rxLs_)) rxLs_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);
        if (wants(rxWs_)) rxWs_.setSignalOffset(o);
        if (wants(rxEcz_)) rxEcz_.setSignalOffset(o);
        if (wants(rxFpv_)) rxFpv_.setSignalOffset(o);
        if (wants(rxFpv_)) rxFpv_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);   // which channels of the plans lie in the capture
        if (wants(rxWmb_)) rxWmb_.setSignalOffset(o);
        if (wants(rxWmb_)) rxWmb_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);   // which channels lie in the capture
        if (wants(rxTones_)) rxTones_.setSignalOffset(o);
        if (wants(rxSar_)) rxSar_.setSignalOffset(o);
        if (wants(rxSar_)) rxSar_.setCenterHz(
            dev.kind == DeviceInfo::Synthetic ? 0.0
            : (dev.kind == DeviceInfo::File && fileCentreHz_.load() > 0 ? fileCentreHz_.load() : tune.centerHz) + decodeShiftHz_.load());
        if (wants(rxMt63_)) rxMt63_.setSignalOffset(o);
        if (wants(rxKaws_)) rxKaws_.setSignalOffset(o);
        if (wants(rxFsq_)) rxFsq_.setSignalOffset(o);
        if (wants(rxIfkp_)) rxIfkp_.setSignalOffset(o);
        if (wants(rxCq_)) rxCq_.setSignalOffset(o);
        if (wants(rxArd_)) rxArd_.setSignalOffset(o);
        if (wants(rxZw_)) rxZw_.setDialHz(tune.centerHz);
        if (wants(rxSw_)) rxSw_.setDialHz(tune.centerHz);
        if (wants(rxZw_)) rxZw_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);
        if (wants(rxSb_)) rxSb_.setSignalOffset(o);
        if (wants(rxSatd_)) rxSatd_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);
        if (wants(rxSb_)) rxSb_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);   // for the CSV and the screen
        if (wants(rxMs_)) rxMs_.setSignalOffset(o);
        if (wants(rxGd_)) rxGd_.setSignalOffset(o);
        if (wants(rxGd_)) rxGd_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);   // for the channel numbers and the CSV
        if (wants(rxHrdcp_)) rxHrdcp_.setSignalOffset(o);
        if (wants(rxHrdcp_)) rxHrdcp_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);
        if (wants(rxModeAc_)) rxModeAc_.setSignalOffset(o);
        if (wants(rxBt_)) rxBt_.setSignalOffset(o);
        if (wants(rxMs_)) rxMs_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);   // for the CSV and the screen
        if (wants(rxBt_)) rxBt_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);   // the advertising channel tried first
        if (wants(rxWs_)) rxWs_.setDialHz(tune.centerHz);   // a file: where its channels are when it does not say
        if (wants(rxWs_)) rxWs_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);   // where every Wi-SUN channel lies in the band taken in
        if (wants(rxZb_)) rxZb_.setSignalOffset(o);
        if (wants(rxZb_)) rxZb_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);   // which 802.15.4 channel the radio is on
        if (wants(rxTh_)) rxTh_.setSignalOffset(o);
        if (wants(rxTh_)) rxTh_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);
        if (wants(rxNb_)) rxNb_.setSignalOffset(o);
        if (wants(rxNb_)) rxNb_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);   // which raster points the radio takes in
        if (wants(rxHl_)) rxHl_.setSignalOffset(o);
        if (wants(rxHl_)) rxHl_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);   // which HaLow channel the radio is on
        if (wants(rxCd_)) rxCd_.setSignalOffset(o);
        if (wants(rxDw_)) rxDw_.setSignalOffset(o);
        if (wants(rxDw_)) rxDw_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);   // which buoy channel the radio is on
        if (wants(rxSame_)) rxSame_.setSignalOffset(o);
        if (wants(rxAnt_)) rxAnt_.setSignalOffset(o);
        if (wants(rxAnt_)) rxAnt_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);
        if (wants(rxDect_)) rxDect_.setSignalOffset(o);
        if (wants(rxDect_)) rxDect_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);
        if (wants(rxTetrapol_)) rxTetrapol_.setSignalOffset(o);
        if (wants(rxTetrapol_)) rxTetrapol_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);
        if (wants(rxKlw_)) rxKlw_.setSignalOffset(o);
        if (wants(rxTdcs_)) rxTdcs_.setSignalOffset(o);
        if (wants(rxKlw_)) rxKlw_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);
        if (wants(rxTdcs_)) rxTdcs_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);
        if (wants(rxHorus_)) rxHorus_.setSignalOffset(o);
        if (wants(rxHorus_)) rxHorus_.setCenterHz(dev.kind != DeviceInfo::File ? tune.centerHz : 0.0);   // the dial (the packets' frequency)
        if (wants(rxLbj_)) rxLbj_.setSignalOffset(o);
        if (wants(rxLbj_)) rxLbj_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);
        if (wants(rxEloran_)) rxEloran_.setSignalOffset(o);
        if (wants(rxEloran_)) rxEloran_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);
        if (wants(rxNfc_)) rxNfc_.setSignalOffset(o);
        if (wants(rxNfc_)) rxNfc_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);
        if (wants(rxDgps_)) rxDgps_.setSignalOffset(o);
        if (wants(rxFusion_)) rxFusion_.setSignalOffset(o);
        if (wants(rxFusion_)) rxFusion_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);
        if (wants(rxMilhf_)) rxMilhf_.setSignalOffset(o);
        if (wants(rxSbas_)) rxSbas_.setSignalOffset(o);
        if (wants(rxSbas_)) rxSbas_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);
        if (wants(rxArgos_)) rxArgos_.setSignalOffset(o);
        if (wants(rxArgos_)) rxArgos_.setDialHz(tune.centerHz);   // a file: the link from where it says it was taken, or the uplink
        if (wants(rxSfx_)) rxSfx_.setSignalOffset(o);
        if (wants(rxSfx_)) rxSfx_.setDialHz(tune.centerHz);
        if (wants(rxMilhf_)) rxMilhf_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);
        if (wants(rxDgps_)) rxDgps_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);
        if (wants(rxIsdbs_)) rxIsdbs_.setSignalOffset(o);
        if (wants(rxDvbsh_)) rxDvbsh_.setSignalOffset(o);
        if (wants(rxIsdbs_)) rxIsdbs_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);
        if (wants(rxC2_)) rxC2_.setSignalOffset(o);
        if (wants(rxC2_)) rxC2_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);
        if (wants(rxMpt_)) rxMpt_.setSignalOffset(o);
        if (wants(rxMpt_)) rxMpt_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);
        if (wants(rxLtr_)) rxLtr_.setSignalOffset(o);
        if (wants(rxLtr_)) rxLtr_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);
        if (wants(rxEdacs_)) rxEdacs_.setSignalOffset(o);
        if (wants(rxEdacs_)) rxEdacs_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);
        if (wants(rxSmartnet_)) rxSmartnet_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);
        if (wants(rxSmartnet_)) rxSmartnet_.setSignalOffset(o);
        if (wants(rxTetraDmo_)) rxTetraDmo_.setSignalOffset(o);
        if (wants(rxOpenSky_)) rxOpenSky_.setSignalOffset(o);
        if (wants(rxMarineVhf_)) rxMarineVhf_.setSignalOffset(o);
        if (wants(rxMarineVhf_)) rxMarineVhf_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);
        if (wants(rxMarineVhf_)) rxMarineVhf_.setDialHz(tune.centerHz);   // files: the dial frequency places the channels
        if (wants(rxChv_)) rxChv_.setSignalOffset(o);
        if (wants(rxChv_)) rxChv_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);
        if (wants(rxChv_)) rxChv_.setDialHz(tune.centerHz);
        if (wants(rxP25p2_)) rxP25p2_.setSignalOffset(o);
        if (wants(rxMt_)) rxMt_.setSignalOffset(o);
        if (wants(rxCd_)) rxCd_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);   // which part of the HF radar bands the radio is on
        if (wants(rxTime_)) rxTime_.setDialHz(dev.kind != DeviceInfo::File ? tune.centerHz : 0.0);   // the station when none is chosen
        if (wants(rxWifi_)) rxWifi_.setSignalOffset(o);
        if (wants(rxGeneral_)) rxGeneral_.setSignalOffset(o);
        for (auto& g : extraGeneral_) g.setSignalOffset(o);
        if (wants(rxRid_)) rxRid_.setSignalOffset(o);
        // which BLE and Wi-Fi channels lie in the band; a recording: its centre (the frequency entered for it) when that is in the 2.4 GHz band,
        // since the BLE whitening and the channel offsets follow from it (with no centre the receiver assumed a channel on the centre)
        const double fc = fileCentreHz_.load(), fc24 = fc >= 2.38e9 && fc <= 2.5e9 ? fc : 0.0;
        if (wants(rxRid_)) rxRid_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : fc24);
        if (wants(rxEspnow_)) rxEspnow_.setSignalOffset(o);
        if (wants(rxEspnow_)) rxEspnow_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : fc24);   // a recording: the channel from its centre when that is in the band
        if (wants(rxMeteor_)) rxMeteor_.setSignalOffset(o);
        if (wants(rxNr_)) rxNr_.setSignalOffset(o);
        // the sync raster points searched; a recording: its centre (the frequency entered for it) when it is in the NR bands (with none, only the
        // dial was searched and an SSB on a raster point off the centre was never found)
        if (wants(rxNr_)) { const double fcn = fileCentreHz_.load(); rxNr_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : (fcn >= 400e6 && fcn <= 7.2e9 ? fcn : 0.0)); }
        if (wants(rxGoes_)) rxGoes_.setSignalOffset(o);
        if (wants(rxEl_)) rxEl_.setSignalOffset(o);
        if (wants(rxGkL_)) rxGkL_.setSignalOffset(o);
        if (wants(rxGkH_)) rxGkH_.setSignalOffset(o);
        if (wants(rxFy_)) rxFy_.setSignalOffset(o);
        if (wants(rxVdl4_)) rxVdl4_.setSignalOffset(o);
        if (wants(rxHrpt_)) rxHrpt_.setSignalOffset(o);
        if (wants(rxWifi_)) rxWifi_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);   // the channel noted with each network
    }
}

// Configures the narrow-channel decoders (sondes, ais, acars... tetra, psk, spectrum tools, astro, ...) with their log callbacks
void Engine::configureDecoderReceivers(const DeviceInfo& dev, const TuneSettings& tune) {
    if (wants(rxSonde_)) rxSonde_.configure(rate_);
    if (wants(rxSonde_)) rxSonde_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxAis_)) rxAis_.configure(rate_);
    if (wants(rxAis_)) rxAis_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxMarine_)) rxMarine_.setAudioInput(dev.kind == DeviceInfo::Audio);   // a sound card or WAV gives the demodulated audio itself (VHF DSC tones), a radio gives an FM channel
    if (wants(rxMarine_)) rxMarine_.configure(rate_);
    if (wants(rxMarine_)) rxMarine_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxAcars_)) rxAcars_.configure(rate_);
    if (wants(rxAcars_)) rxAcars_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxInmc_)) rxInmc_.configure(rate_);
    if (wants(rxInmc_)) rxInmc_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxAero_)) rxAero_.configure(rate_);
    if (wants(rxAero_)) rxAero_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxIridium_)) rxIridium_.configure(rate_);
    if (wants(rxIridium_)) rxIridium_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxMesh_)) rxMesh_.configure(rate_);
    if (wants(rxMesh_)) rxMesh_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxHdr_)) rxHdr_.configure(rate_);
    if (wants(rxHdr_)) rxHdr_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxCdr_)) rxCdr_.configure(rate_);
    if (wants(rxCdr_)) rxCdr_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxPager_)) rxPager_.configure(rate_);
    if (wants(rxPager_)) rxPager_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxPacket_)) rxPacket_.configure(rate_);
    if (wants(rxPacket_)) rxPacket_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxHfdig_)) rxHfdig_.configure(rate_);
    if (wants(rxHfdig_)) rxHfdig_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxAirband_)) rxAirband_.configure(rate_);
    if (wants(rxVdl2_)) rxVdl2_.configure(rate_);
    if (wants(rxVdl2_)) rxVdl2_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxAirband_)) rxAirband_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxIsm_)) rxIsm_.configure(rate_);
    if (wants(rxIsm_)) rxIsm_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxVor_)) rxVor_.configure(rate_);
    if (wants(rxVor_)) rxVor_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxNdb_)) rxNdb_.configure(rate_);
    if (wants(rxNdb_)) rxNdb_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxSitor_)) rxSitor_.configure(rate_);
    if (wants(rxSitor_)) rxSitor_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxDme_)) rxDme_.configure(rate_);
    if (wants(rxDme_)) rxDme_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxM17_)) rxM17_.configure(rate_);
    if (wants(rxHfdl_)) rxHfdl_.configure(rate_);
    if (wants(rxHfdl_)) rxHfdl_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxM17_)) rxM17_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxCell_)) rxCell_.configure(rate_);
    if (wants(rxCell_)) rxCell_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxCw_)) rxCw_.configure(rate_);
    if (wants(rxCw_)) rxCw_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxDstar_)) rxDstar_.configure(rate_);
    if (wants(rxDstar_)) rxDstar_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxNxdn_)) rxNxdn_.configure(rate_);
    if (wants(rxDpmr_)) rxDpmr_.configure(rate_);
    if (wants(rxDpmr_)) rxDpmr_.setChannel(tune.centerHz / 1e6);   // the PMR446 channel it sits on (the scan steps from there)
    if (wants(rxDpmr_)) rxDpmr_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxMac_)) rxMac_.configure(rate_);
    if (wants(rxMac_)) rxMac_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxNxdn_)) rxNxdn_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxP25_)) rxP25_.configure(rate_);
    if (wants(rxP25_)) rxP25_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxGsmr_)) rxGsmr_.configure(rate_);
    if (wants(rxGsmr_)) rxGsmr_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxTetra_)) rxTetra_.configure(rate_);
    if (wants(rxTetra_)) rxTetra_.setLogCallback([this](const std::string& s) { rxLog(s); });
    // the other receivers say what they listen for when configured, and the last of these stays on the bottom line: name the active one last
    if (!ensuring_ && stdMode_.load() == 34) log("Cell towers: searching for LTE cells");
    if (!ensuring_ && stdMode_.load() == 41) log("GSM-R: searching for base stations (BCCH carriers)");
    if (!ensuring_ && stdMode_.load() == 48) log("TETRA: searching for base stations (receive only, nothing is decrypted)");
    if (wants(rxPsk_)) rxPsk_.configure(rate_);
    if (wants(rxPsk_)) rxPsk_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxJs8_)) rxJs8_.configure(rate_);
    if (wants(rxSpecx_)) rxSpecx_.configure(rate_);
    if (wants(rxSpecx_)) rxSpecx_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxSpecan_)) rxSpecan_.configure(rate_);
    if (wants(rxSpecan_)) rxSpecan_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxSpecan_)) rxSpecan_.setCenterHz(dev.kind != DeviceInfo::File ? radioTune(tune).centerHz : 0.0);
    // stepped sweeps retune the radio straight from the receiver (no hold, no reset: the receiver skips the settling samples itself);
    // a file, the test signal and the HackRF's own sweep do not step; nor does a radio on another receiver's IF output: these steps do not
    // wait for that receiver, so they would measure it while it is still moving (it shows the band the IF carries)
    if (wants(rxSpecan_) && stdMode_.load() == 44 && dev.isRadio() && !specanSweep_ && !ifReceiverSteered(tune.radio))
        rxSpecan_.setRetuneCallback([this](double hz) {
            if (!src_) return false;
            TuneSettings t; { std::lock_guard<std::mutex> lk(tuneMu_); t = lastTune_; }
            if (ifReceiverSteered(t.radio)) return false;   // chosen while running
            t.centerHz = hz;
            std::string err;
            const int64_t t0 = steadyNs();
            const bool ok = src_->retune(hwTune(t), err);
            retuneWaitNs_ += steadyNs() - t0;
            sweepFlush_ = true;   // what the radio sent until now is from the step before: the analysis thread throws it away
            return ok;
        });
    else if (wants(rxSpecan_)) rxSpecan_.setRetuneCallback(nullptr);
    if (wants(rxSpecan_)) rxSpecan_.setRetuneSettle(src_ ? src_->retuneSettleSeconds() : -1);
    // the steps stay where the radio tunes (behind a converter the radio's range is not the antenna's: not known)
    if (wants(rxSpecan_)) {
        const bool conv = converterFromRadio(tune.radio).active;
        rxSpecan_.setTuneRange(conv ? 0 : dev.minFreqHz, conv ? 0 : dev.maxFreqHz);
    }
    if (wants(rxAstro_)) rxAstro_.configure(rate_);
    if (wants(rxAstro_)) rxAstro_.setLogCallback([this](const std::string& s) { rxLog(s); });
    // frequency switching retunes the radio straight from the receiver (it skips the settling samples itself); a file or the test signal cannot
    if (wants(rxAstro_) && stdMode_.load() == 50 && dev.isRadio() && !ifReceiverSteered(tune.radio))
        rxAstro_.setRetuneCallback([this](double offsetHz) {
            if (!src_) return false;
            TuneSettings t; { std::lock_guard<std::mutex> lk(tuneMu_); t = lastTune_; }
            if (ifReceiverSteered(t.radio)) return false;   // chosen while running
            t.centerHz += offsetHz;
            std::string err;
            const int64_t t0 = steadyNs();
            const bool ok = src_->retune(hwTune(t), err);
            retuneWaitNs_ += steadyNs() - t0;
            return ok;
        });
    else if (wants(rxAstro_)) rxAstro_.setRetuneCallback(nullptr);
}

// Configures the remaining decoders (cube, flarm, DJI, wifi, general, goes...), their log callbacks and clocks
void Engine::configureDataReceivers(const DeviceInfo& dev, const TuneSettings& tune) {
    if (wants(rxDvbc_)) rxDvbc_.configure(rate_);
    if (wants(rxDvbc_)) rxDvbc_.setBlocking(dev.kind == DeviceInfo::File);
    if (wants(rxDvbc_)) rxDvbc_.setPacketCallback([this](const uint8_t* pk, size_t n, double secs) { onTsPackets(pk, n, secs); });   // runs on the receiver thread
    if (wants(rxDvbc_)) rxDvbc_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxC2_)) rxC2_.configure(rate_);
    if (wants(rxC2_)) rxC2_.setBlocking(dev.kind == DeviceInfo::File);
    if (wants(rxC2_)) rxC2_.setPacketCallback([this](const uint8_t* pk, size_t n, double secs) { onTsPackets(pk, n, secs); });   // runs on the receiver thread
    if (wants(rxC2_)) rxC2_.setIpCallback([this](const uint8_t* ip, size_t n) { ipOut_.packet(ip, n); });   // GSE PLPs
    if (wants(rxC2_)) rxC2_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxIsdbs_)) rxIsdbs_.configure(rate_);
    if (wants(rxDvbsh_)) rxDvbsh_.configure(rate_);
    if (wants(rxDvbsh_)) rxDvbsh_.setPacketCallback([this](const uint8_t* pk, size_t n, double secs) { onTsPackets(pk, n, secs); });   // DVB-SH: to the TV player
    if (wants(rxIsdbs_)) rxIsdbs_.setPacketCallback([this](const uint8_t* pk, size_t n, double secs) { onTsPackets(pk, n, secs); });   // runs on the receiver thread
    if (wants(rxIsdbs_)) rxIsdbs_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxOrb_)) rxOrb_.configure(rate_);
    if (wants(rxOrb_)) rxOrb_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxUplink_)) rxUplink_.configure(rate_);
    if (wants(rxUplink_)) rxUplink_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxAle_)) rxAle_.configure(rate_);
    if (wants(rxAle_)) rxAle_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxBle_)) rxBle_.configure(rate_);
    if (wants(rxBle_)) rxBle_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxIono_)) rxIono_.configure(rate_);
    if (wants(rxIono_)) rxIono_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxIono_)) rxIono_.setCenterHz(radioTune(tune).centerHz);   // 0 .. 30 MHz is placed from it (a file: the frequency it was set to)
    // sweep starts are whole seconds of UTC with a radio (the computer clock at the first sample); a file or the test signal counts from 0
    if (wants(rxIono_)) rxIono_.setTimeOrigin(dev.isRadio() ? std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count() : 0.0);
    if (wants(rxQo100_)) rxQo100_.configure(rate_);
    if (wants(rxTime_)) rxTime_.configure(rate_);
    if (wants(rxCube_)) rxCube_.configure(rate_);
    if (wants(rxCube_)) { const CubesatView* cv = cubesatViewForActive(activeStdFor(stdMode_.load())); rxCube_.setFramingMask(cv ? 1u << cv->framing : 0u); }   // an entry of one framing hears that framing only
    if (wants(rxGs_)) rxGs_.configure(rate_);
    if (wants(rxGs_)) rxGs_.setWallClock(dev.kind != DeviceInfo::File);
    if (wants(rxGs_)) rxGs_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxVdes_)) rxVdes_.configure(rate_);
    if (wants(rxVdes_)) rxVdes_.setWallClock(dev.kind != DeviceInfo::File);
    if (wants(rxVdes_)) rxVdes_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxFlarm_)) rxFlarm_.configure(rate_);
    if (wants(rxFlarm_)) rxFlarm_.setWallClock(true);   // the packets are keyed to the time of day; a file is decoded as if it were live
    if (wants(rxFlarm_)) rxFlarm_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxAdsl_)) rxAdsl_.configure(rate_);
    if (wants(rxAvRoad_)) { if (const int v = avroad::variantOfActive(activeStdFor(stdMode_.load())); v >= 0) { rxAvRoad_.setVariant(v); rxAvRoad_.configure(rate_); } }
    if (wants(rxX40_)) { if (const int v = x40::variantOfActive(activeStdFor(stdMode_.load())); v >= 0) { rxX40_.setVariant(v); rxX40_.configure(rate_); } }
    if (wants(rxX40_)) rxX40_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxAvRoad_)) rxAvRoad_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxAdsl_)) rxAdsl_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxDji_)) rxDji_.configure(rate_);
    if (wants(rxDji_)) rxDji_.setWallClock(dev.kind != DeviceInfo::File);
    if (wants(rxDji_)) rxDji_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxCube_)) rxCube_.setWallClock(dev.kind != DeviceInfo::File);
    if (wants(rxCube_)) rxCube_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxZb_)) rxZb_.configure(rate_);
    if (wants(rxTh_)) rxTh_.configure(rate_);
    if (wants(rxTh_)) rxTh_.setThreadMode(true);
    if (wants(rxNb_)) rxNb_.configure(rate_);
    if (wants(rxNb_)) rxNb_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxHl_)) rxHl_.configure(rate_);
    if (wants(rxHl_)) rxHl_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxCd_)) rxCd_.configure(rate_);
    if (wants(rxWb_)) rxWb_.configure(rate_);
    if (wants(rxCd_)) rxCd_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxDw_)) rxDw_.configure(rate_);
    if (wants(rxDw_)) rxDw_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxSame_)) rxSame_.configure(rate_);
    if (wants(rxSame_)) rxSame_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxAnt_)) rxAnt_.configure(rate_);
    if (wants(rxAnt_)) rxAnt_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxDect_)) rxDect_.configure(rate_);
    if (wants(rxDect_)) rxDect_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxTetrapol_)) rxTetrapol_.configure(rate_);
    if (wants(rxTetrapol_)) rxTetrapol_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxKlw_)) rxKlw_.configure(rate_);
    if (wants(rxTdcs_)) rxTdcs_.configure(rate_);
    if (wants(rxKlw_)) rxKlw_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxTdcs_)) rxTdcs_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxHorus_)) rxHorus_.configure(rate_);
    if (wants(rxHorus_)) rxHorus_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxLbj_)) rxLbj_.configure(rate_);
    if (wants(rxLbj_)) rxLbj_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxEloran_)) rxEloran_.configure(rate_);
    if (wants(rxEloran_)) rxEloran_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxNfc_)) rxNfc_.configure(rate_);
    if (wants(rxNfc_)) rxNfc_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxSbas_)) rxSbas_.configure(rate_);
    if (wants(rxSbas_)) rxSbas_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxMilhf_)) rxMilhf_.configure(rate_);
    if (wants(rxMilhf_)) rxMilhf_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxArgos_)) rxArgos_.configure(rate_);
    if (wants(rxArgos_)) rxArgos_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxSfx_)) rxSfx_.configure(rate_);
    if (wants(rxSfx_)) rxSfx_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxDgps_)) rxDgps_.configure(rate_);
    if (wants(rxFusion_)) rxFusion_.configure(rate_);
    if (wants(rxFusion_)) rxFusion_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxDgps_)) rxDgps_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxMpt_)) rxMpt_.configure(rate_);
    if (wants(rxMpt_)) rxMpt_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxLtr_)) rxLtr_.configure(rate_);
    if (wants(rxLtr_)) rxLtr_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxEdacs_)) rxEdacs_.configure(rate_);
    if (wants(rxEdacs_)) rxEdacs_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxSmartnet_)) rxSmartnet_.configure(rate_);
    if (wants(rxSmartnet_)) rxSmartnet_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxTetraDmo_)) rxTetraDmo_.configure(rate_);
    if (wants(rxTetraDmo_)) rxTetraDmo_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxOpenSky_)) rxOpenSky_.configure(rate_);
    if (wants(rxOpenSky_)) rxOpenSky_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxMarineVhf_)) rxMarineVhf_.configure(rate_);
    if (wants(rxMarineVhf_)) rxMarineVhf_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxChv_)) rxChv_.configure(rate_);
    // the service of the mode: only the app's screen chose it, so headless runs (command line, web, the QA sweep) ran CB on every one
    if (wants(rxChv_)) { if (const int ca = activeStdFor(stdMode_.load()); ca >= 341 && ca <= 348) rxChv_.setService((chv::Service)(ca - 341)); }
    if (wants(rxChv_)) rxChv_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxP25p2_)) rxP25p2_.configure(rate_);
    if (wants(rxP25p2_)) rxP25p2_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxMt_)) rxMt_.configure(rate_);
    if (wants(rxMt_)) rxMt_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxZb_)) rxZb_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxTh_)) rxTh_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxLr_)) rxLr_.configure(rate_);
    if (wants(rxLr_)) rxLr_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxLw_)) rxLw_.configure(rate_);
    if (wants(rxLw_)) rxLw_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxLs_)) rxLs_.configure(rate_);
    if (wants(rxLs_)) rxLs_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxPac_)) rxPac_.configure(rate_);
    if (wants(rxPac_)) rxPac_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxEsg_)) rxEsg_.configure(rate_);
    if (wants(rxRoshf_)) rxRoshf_.configure(rate_);
    if (wants(rxRoshf_)) rxRoshf_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxSsdv_)) rxSsdv_.configure(rate_);
    if (wants(rxSsdv_)) rxSsdv_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxEbi_)) rxEbi_.configure(rate_);
    if (wants(rxEbi_)) rxEbi_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxRc_)) rxRc_.configure(rate_);
    if (wants(rxXlink_)) rxXlink_.configure(rate_);
    for (auto& r : rxCis_) { if (!wants(r)) continue; r.configure(rate_); r.setLogCallback([this](const std::string& s) { rxLog(s); }); }
    for (auto& r : rxW1a_) { if (!wants(r)) continue; r.configure(rate_); r.setLogCallback([this](const std::string& s) { rxLog(s); }); }
    if (wants(rxNrf_)) rxNrf_.configure(rate_);
    if (wants(rxSens_)) rxSens_.configure(rate_);
    if (wants(rxBgan_)) rxBgan_.configure(rate_);
    if (wants(rxBgan_)) rxBgan_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxSfer_)) rxSfer_.configure(rate_);
    if (wants(rxSfer_)) rxSfer_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxLtpos_)) rxLtpos_.setClockKey(&ring_);
    if (wants(rxLtpos_)) rxLtpos_.configure(rate_);
    if (wants(rxLtpos_)) rxLtpos_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxFbr_)) rxFbr_.configure(rate_);
    if (wants(rxFbr_)) rxFbr_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxSw_)) rxSw_.configure(rate_);
    if (wants(rxSw_)) rxSw_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxRc_)) rxRc_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxXlink_)) rxXlink_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxNrf_)) rxNrf_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxSens_)) rxSens_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxSelcal_)) rxSelcal_.setAudioInput(dev.kind == DeviceInfo::Audio);
    if (wants(rxSelcal_)) rxSelcal_.configure(rate_);
    if (wants(rxSelcal_)) rxSelcal_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxUmts_)) rxUmts_.configure(rate_);
    if (wants(rxUmts_)) rxUmts_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxCdma_)) rxCdma_.configure(rate_);
    if (wants(rxCdma_)) rxCdma_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxTds_)) rxTds_.configure(rate_);
    if (wants(rxTds_)) rxTds_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxVdl3_)) rxVdl3_.configure(rate_);
    if (wants(rxVdl3_)) rxVdl3_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxCp16_)) rxCp16_.configure(rate_);
    if (wants(rxCp16_)) rxCp16_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxAtis_)) rxAtis_.configure(rate_);
    if (wants(rxAtis_)) rxAtis_.setLogCallback([this](const std::string& s) { rxLog(s); });
    for (auto& w : rxWx_) { if (!wants(w)) continue; w.setBlocking(!src_->realtimeHardware()); w.configure(rate_); w.setLogCallback([this](const std::string& s) { rxLog(s); }); }
    for (auto& w : rxSd3_) { if (!wants(w)) continue; w.configure(rate_); w.setLogCallback([this](const std::string& s) { rxLog(s); }); }
    for (auto& h : rxHs_) { if (!wants(h)) continue; h.configure(rate_); h.setLogCallback([this](const std::string& s) { rxLog(s); }); }
    for (auto& w : rxXb_) { if (!wants(w)) continue; w.configure(rate_); w.setLogCallback([this](const std::string& s) { rxLog(s); }); }
    if (wants(rxFy3a_)) rxFy3a_.configure(rate_);
    if (wants(rxFy3a_)) rxFy3a_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxFy3m_)) rxFy3m_.configure(rate_);
    if (wants(rxFy3m_)) rxFy3m_.setLogCallback([this](const std::string& s) { rxLog(s); });
    for (auto& h : rxHfu_) { if (!wants(h)) continue; h.configure(rate_); h.setLogCallback([this](const std::string& s) { rxLog(s); }); }
    for (auto& h : rxHfm_) { if (!wants(h)) continue; h.configure(rate_); h.setLogCallback([this](const std::string& s) { rxLog(s); }); }
    if (wants(rxRpr_)) rxRpr_.configure(rate_);
    if (wants(rxRpr_)) rxRpr_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxCats_)) rxCats_.configure(rate_);
    if (wants(rxCats_)) rxCats_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxMobitex_)) rxMobitex_.configure(rate_);
    if (wants(rxMobitex_)) rxMobitex_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxSidewalk_)) rxSidewalk_.configure(rate_);
    if (wants(rxSidewalk_)) rxSidewalk_.setCentreHz(tune.centerHz);
    if (wants(rxSidewalk_)) rxSidewalk_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxP3i_)) rxP3i_.configure(rate_);
    if (wants(rxP3i_)) rxP3i_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxThuraya_)) rxThuraya_.configure(rate_);
    if (wants(rxThuraya_)) rxThuraya_.setWallClock(true);
    if (wants(rxThuraya_)) rxThuraya_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxDtr_)) rxDtr_.configure(rate_);
    if (wants(rxHd_)) rxHd_.configure(rate_);
    if (wants(rxSr_)) rxSr_.configure(rate_);
    for (RailReceiver* r : {&rxAtcs_, &rxPtc_}) if (wants(*r)) { r->configure(rate_); r->setLogCallback([this](const std::string& s) { rxLog(s); }); }
    if (wants(rxNavdat_)) { rxNavdat_.configure(rate_); rxNavdat_.setLogCallback([this](const std::string& s) { rxLog(s); }); }
    if (wants(rxWbhf_)) { rxWbhf_.configure(rate_); rxWbhf_.setLogCallback([this](const std::string& s) { rxLog(s); }); }
    if (wants(rxDtr_)) rxDtr_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxHd_)) rxHd_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxDvbNip_)) rxDvbNip_.configure(rate_);
    if (wants(rxDvbNip_)) rxDvbNip_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxLrfhss_)) rxLrfhss_.configure(rate_);
    if (wants(rxAuracast_)) rxAuracast_.configure(rate_, tune.centerHz);
    if (wants(rxAuracast_)) rxAuracast_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxWhart_)) rxWhart_.configure(rate_);
    if (wants(rxMuse_)) rxMuse_.configure(rate_);
    if (wants(rxMuse_)) rxMuse_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxLrfhss_)) rxLrfhss_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxXf_)) rxXf_.configure(rate_);
    if (wants(rxXf_)) rxXf_.setProtocols(rclink::Crossfire);
    if (wants(rxXf_)) rxXf_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxPh2_)) rxPh2_.configure(rate_);
    if (wants(rxPh2_)) rxPh2_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxPh3_)) rxPh3_.configure(rate_);
    if (wants(rxPh3_)) rxPh3_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxPh4_)) rxPh4_.configure(rate_);
    if (wants(rxPh4_)) rxPh4_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxInmsat_)) rxInmsat_.configure(rate_);
    if (wants(rxInmsat_)) rxInmsat_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxEsg_)) rxEsg_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxPskd_)) rxPskd_.configure(rate_);
    if (wants(rxPskd_)) rxPskd_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxWs_)) rxWs_.configure(rate_);
    if (wants(rxWs_)) rxWs_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxFpv_)) rxFpv_.configure(rate_);
    if (wants(rxFpv_)) rxFpv_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxTones_)) rxTones_.setAudioInput(dev.kind == DeviceInfo::Audio);   // a sound card gives the audio itself, a radio gives an FM channel
    if (wants(rxTones_)) rxTones_.configure(rate_);
    if (wants(rxTones_)) rxTones_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxSar_)) rxSar_.configure(rate_);
    // a benchmark plays a file many times faster than real time (DECT2_NOPACE): there the search keeps the samples waiting, because in the background
    // it drops the bursts that come faster than it decodes them, more of them the faster the rest runs
    if (wants(rxSar_)) rxSar_.setAsyncSearch(getenv("DECT2_NOPACE") == nullptr);   // #771: the burst search must not stall the thread that feeds the waterfall and the audio (COSPAS-SARSAT only)
    if (wants(rxSar_)) rxSar_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxMt63_)) rxMt63_.configure(rate_);
    if (wants(rxMt63_)) rxMt63_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxFsq_)) rxFsq_.configure(rate_);
    if (wants(rxFsq_)) rxFsq_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxIfkp_)) rxIfkp_.configure(rate_);
    if (wants(rxIfkp_)) rxIfkp_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxKaal_)) rxKaal_.configure(rate_);
    if (wants(rxKaal_)) rxKaal_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxKait_)) rxKait_.configure(rate_);
    if (wants(rxKait_)) rxKait_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxKavb_)) rxKavb_.configure(rate_);
    if (wants(rxKavb_)) rxKavb_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxKaws_)) rxKaws_.configure(rate_);
    if (wants(rxKaws_)) rxKaws_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxKapp_)) rxKapp_.configure(rate_);
    if (wants(rxKapp_)) rxKapp_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxKaft_)) rxKaft_.configure(rate_);
    if (wants(rxKaft_)) rxKaft_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxCq_)) rxCq_.configure(rate_);
    if (wants(rxCq_)) rxCq_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxArd_)) rxArd_.configure(rate_);
    if (wants(rxArd_)) rxArd_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxZw_)) rxZw_.configure(rate_);
    if (wants(rxBtc_)) rxBtc_.configure(rate_);
    if (wants(rxBtc_)) rxBtc_.setLogCallback([this](const std::string& m) { rxLog(m); });
    if (wants(rxZw_)) rxZw_.setLogCallback([this](const std::string& m) { rxLog(m); });
    if (wants(rxEcz_)) rxEcz_.configure(rate_);
    if (wants(rxWmb_)) rxWmb_.configure(rate_);
    if (wants(rxWmb_)) rxWmb_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxModeAc_)) rxModeAc_.configure(rate_);
    if (wants(rxModeAc_)) rxModeAc_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxSb_)) rxSb_.configure(rate_);
    if (wants(rxNavic_)) rxNavic_.configure(rate_);
    if (wants(rxSatd_)) { if (satmisc::isSatDetectStd(stdMode_.load())) { rxSatd_.setSystem(stdMode_.load()); rxSatd_.configure(rate_); } }
    if (wants(rxSb_)) rxSb_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxMs_)) rxMs_.configure(rate_);
    if (wants(rxBt_)) rxBt_.configure(rate_);
    if (wants(rxMs_)) rxMs_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxGd_)) rxGd_.configure(rate_);
    if (wants(rxGd_)) rxGd_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxHrdcp_)) rxHrdcp_.configure(rate_);
    if (wants(rxHrdcp_)) rxHrdcp_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxBt_)) rxBt_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxEcz_)) rxEcz_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxEcz_)) rxEcz_.setClockMode(dev.kind == DeviceInfo::File ? 0 : 1);   // a file has no clock to compare; a radio and the test signal run on the computer's
    if (wants(rxHfb_)) rxHfb_.configure(rate_);
    if (wants(rxHfb_)) rxHfb_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxHfb_)) rxHfb_.setCenterHz(radioTune(tune).centerHz);
    // NCDXF slots are told from the computer clock at the first sample with a radio; a file or the test signal counts from 0 (no slots)
    if (wants(rxHfb_)) rxHfb_.setTimeOrigin(dev.isRadio() ? std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count() : 0.0, dev.isRadio());
    if (wants(rxTime_)) rxTime_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxTime_)) rxTime_.setClockMode(dev.kind == DeviceInfo::File ? 0 : 1);   // a file has no clock to compare; a radio and the test signal run on the computer's
    if (wants(rxWifi_)) rxWifi_.configure(rate_);
    if (wants(rxGeneral_)) rxGeneral_.configure(rate_);
    if (wants(rxGeneral_)) rxGeneral_.setLogCallback([this](const std::string& s) { rxLog(s); });
    for (auto& g : extraGeneral_) { g.configure(rate_); g.setSilent(true); g.setLogCallback([this](const std::string& s) { rxLog(s); }); }
    if (wants(rxRid_)) rxRid_.configure(rate_);
    if (wants(rxRid_)) rxRid_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxEspnow_)) rxEspnow_.configure(rate_);
    if (wants(rxEspnow_)) rxEspnow_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxNr_)) rxNr_.configure(rate_);
    if (wants(rxNr_)) rxNr_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxWifi_)) rxWifi_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxMeteor_)) rxMeteor_.configure(rate_);
    if (wants(rxMeteor_)) rxMeteor_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxGoes_)) rxGoes_.configure(rate_);
    if (wants(rxEl_)) rxEl_.configure(rate_);
    if (wants(rxGkL_)) rxGkL_.configure(rate_);
    if (wants(rxGkH_)) rxGkH_.configure(rate_);
    if (wants(rxHrpt_)) rxHrpt_.configure(rate_);
    if (wants(rxHrpt_)) rxHrpt_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxGoes_)) rxGoes_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxEl_)) rxEl_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxGkL_)) rxGkL_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxGkH_)) rxGkH_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxFy_)) rxFy_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxFy_)) { if (const int fl = fygeoLinkOfActive(activeStdFor(stdMode_.load()), rxFy_.lritSatellite()); fl >= 0) { rxFy_.setLink(fl); rxFy_.configure(rate_); } }   // FengYun: only when it is the mode (the DVB-S2 receiver inside is heavy)
    if (wants(rxUat_)) rxUat_.configure(rate_);
    if (wants(rxUat_)) rxUat_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxVdl4_)) rxVdl4_.configure(rate_);
    if (wants(rxVdl4_)) rxVdl4_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxQo100_)) rxQo100_.setLogCallback([this](const std::string& s) { rxLog(s); });
    if (wants(rxJs8_)) rxJs8_.setLogCallback([this](const std::string& s) { rxLog(s); });
}

// Warns when the sample rate is too low for the mode, then resets the per-mode counters and the transport-stream state
void Engine::checkRateAndResetState(const DeviceInfo& dev, const TuneSettings& tune) {
    if (const ModeTuning* mt = modeTuning(stdMode_.load()))
        if (rate_.load() < mt->minSampleRate - 1) {
            char m[200];
            snprintf(m, sizeof m, "sample rate %.2f Msps is too low for %s (at least %.2f Msps is needed) - the receiver cannot work with this radio", rate_.load() / 1e6, mt->name, mt->minSampleRate / 1e6);
            log(m);
        }
    logIMode_ = logIGi_ = logITmcc_ = -1; logISync_ = false;
    atsc3Seq_ = 0; logA3State_ = -1; logA3Svc_ = false;
    { std::lock_guard<std::mutex> lk(atsc3Mu_); atsc3Tel_ = Atsc3Telemetry(); }
    dabSeq_ = 0; logDState_ = -1; logDEns_ = false; dmbSub_ = -1;
    for (auto& s : modeSeq_) s = 0;
    atscSeq_ = 0; logAState_ = -1;
    activeStd_ = activeStdFor(stdMode_.load());
    {
        const ModeTuning* mto = modeTuning(stdMode_.load());
        placedOff_ = mto && dev.kind != DeviceInfo::File && !dev.tunesAtDial() ? -tuneOffsetAt(*mto, tune.sampleRate, tune.signalBwMhz() * 1e6) : 0.0;   // as placeNarrowReceivers() set it
    }
    placedAct_ = activeStd_.load();   // started on this frequency: a gain change must not place (and reset) it again
    autoMark_ = 0; lastLockSec_ = 0; logTMode_ = logTGi_ = logTTps_ = -1; logTFec_ = false;
    forgetT2mi();
    {
        std::lock_guard<std::mutex> lk(tsMu_);
        demux_.reset();
        unpack_ = BbUnpacker();
        tsSnap_ = TsSnapshot();
        lastT2Frame_ = -1;
        unpack_.setSink([this](const uint8_t* in) { uint8_t merged[188]; memcpy(merged, in, 188); plpMerge_.step(merged); const uint8_t* pkt = merged; demux_.feed(pkt); if (!playerExternal_) { ttx_.feedTs(pkt); dvbsub_.feedTs(pkt); } frameBuf_.insert(frameBuf_.end(), pkt, pkt + 188); });
    }
    rx_.setPlpCallback([this](const PlpResult& r) { if (plpDump_) plpDump_(r); { std::lock_guard<std::mutex> lk(t2ExportMu_); if (t2Export_) t2Export_->onPlp(r); } onPlp(r); });
    {   // DVB-T2 / DVB-T, ATSC and DAB at a rate their receiver cannot use (the telemetry test that stood here never fired: the receiver
        // publishes nothing before its first samples, so the user got no word at all, e.g. an RTL-SDR at 2.56 Msps on an 8 MHz channel)
        const int sm = stdMode_.load();
        const double chanW = tune.channelBwMhz > 0 ? tune.channelBwMhz : tune.bandwidthMhz;
        const double need = sm <= 4 ? minSampleRateFor(sm, chanW) : 0;
        if (need > 0 && rate_.load() < need - 1) {
            char what[64], m[240];
            if (sm == 3) snprintf(what, sizeof what, "an ATSC channel");
            else if (sm == 4) snprintf(what, sizeof what, "a DAB ensemble");
            else snprintf(what, sizeof what, "the %g MHz %s channel", chanW, sm == 1 ? "DVB-T2" : sm == 2 ? "DVB-T" : "DVB-T2 / DVB-T");
            snprintf(m, sizeof m, "sample rate %.2f Msps is too low for %s (at least %.2f Msps is needed) - %s", rate_.load() / 1e6, what, need / 1e6,
                     sm <= 2 ? "only the spectrum is shown" : "the receiver cannot lock with this radio");
            log(m);
        }
    }
    if (stdMode_ == 5 && rate_.load() < 6.5e6) {
        char m[200];
        snprintf(m, sizeof m, "sample rate %.2f Msps is too low for an ATSC 3.0 channel (about 6.5 Msps or more is needed) - the receiver cannot lock with this radio", rate_.load() / 1e6);
        log(m);
    }
    if (stdMode_ == 6 && rate_.load() < minSampleRateFor(6, tune.isdbtBwMhz ? tune.isdbtBwMhz : 6)) {
        char m[200];
        snprintf(m, sizeof m, "sample rate %.2f Msps is too low for a %d MHz ISDB-T channel (about %.0f Msps or more is needed) - the receiver cannot lock with this radio", rate_.load() / 1e6,
                 tune.isdbtBwMhz ? tune.isdbtBwMhz : 6, minSampleRateFor(6, tune.isdbtBwMhz ? tune.isdbtBwMhz : 6) / 1e6);
        log(m);
    }
}

// Logs the started source, then starts the spectrum and analysis threads and the secondary receiver
void Engine::announceAndRun(const DeviceInfo& dev, const TuneSettings& tune) {
    char b[200];
    // the radio's own frequency when a converter moves it (the status bar shows this line: it must say which frequency it is)
    auto hwNote = [&](const TuneSettings& t) {
        const double hw = hwTune(t).centerHz;
        if (std::fabs(hw - t.centerHz) < 1) return std::string();
        char x[64]; snprintf(x, sizeof x, " (hardware %.3f MHz)", hw / 1e6); return std::string(x);
    };
    snprintf(b, sizeof b, "source started: %s  fs=%.4f Msps", dev.name.c_str(), rate_.load() / 1e6);
    log(b);
    if (dev.isGeneric()) {
        snprintf(b, sizeof b, "radio centre %.3f MHz%s  gain %.0f dB", tune.centerHz / 1e6, hwNote(tune).c_str(), tune.gainDb);
        log(b);
    }
    if (dev.kind == DeviceInfo::HackRF) {
        snprintf(b, sizeof b, "radio centre %.3f MHz%s  LNA %d dB  VGA %d dB  amp %s", tune.centerHz / 1e6, hwNote(tune).c_str(), tune.lnaDb, tune.vgaDb, tune.ampOn ? "on" : "off");
        log(b);
    }
    tSpec_ = tRx_ = tRxCpu_ = 0; nSamp_ = 0;
    stopReq_ = false;
    startEpoch_++;
    running_ = true;
    if (!nap_) nap_ = std::make_unique<power::ReceivingActivity>();
    specStop_ = false;
    specQ_.clear();
    specTh_ = std::thread([this] { spectrumLoop(); });
    th_ = std::thread([this] { analysisLoop(); });
    startSecondary();   // the second mode asked for before (or kept from the last start)
}

}   // namespace dect2
