// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The Engine core: sample ingest (cleaning, offset tuning), stop, recording, applyReset, and the per-receiver feed,
// reset and auto-select switches. Other Engine members live in engine_*.cpp next to this file.
#include "dect2/common/diag.h"
#include "dect2/rs/common.h"
#include "dect2/engine/engine.h"
#include "dect2/engine/spec_light.h"
#include "dect2/source/hw_time.h"
#include "dect2/tv/dvb_text.h"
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
#include "dect2/common/stage_prof.h"
#ifdef __GLIBC__
#include <malloc.h>
#endif
#include <chrono>
#include "dect2/common/platform.h"
#include "dect2/dsp/sample_convert.h"   // dropNonFinite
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

size_t Engine::autoSpecBins() const {
    const double fs = rate_.load();
    return speclight::binsAtStep(SpectrumAnalyzer::autoSize(fs), fs, specLightStep_.load());
}
void Engine::applySpecBlocks() {
    const int u = specBlocksUser_.load();
    analyzer_.setBlocksPerFrame(u > 0 ? (size_t)u : speclight::blocksFor(rate_.load(), SpectrumAnalyzer::kDefaultBlocks));
}
static bool isSatDetectActive(int a) { return satmisc::isSatDetectStd(a + 1); }


// "Remove DC spike" and "IQ correction" of the samples (iq_correct.h), with the part skipped that would harm the active mode (tests/engine/test_iq_modes.cpp):
// the DC removal where the wanted carrier can sit on the centre (FM, and the modes whose ModeTuning says carrierAtCentre), the IQ correction
// where the signal is not circular around the centre (ModeTuning::notCircular)
static void cleanSamples(IqCorrector& fix, OffsetMixer& mix, bool forceDc, cf32* x, size_t n, int activeStd) {
    const ModeTuning* mt = modeTuning(activeStd + 1);
    fix.process(x, n, activeStd == 6 || (mt && mt->carrierAtCentre), mt && mt->notCircular, forceDc);
    mix.mix(x, n);   // offset tuning: the channel back to the centre, after the IQ correction (the imbalance mirrors around the radio's centre)
}

// Offset tuning only where one channel sits on the centre: the TV standards, DAB, FM, DVB-S, DTMB, DMR, DRM, ADS-B, GNSS and radiosondes.
// Not analog TV (its own DC handling, carriers both sides), and not the modes that already tune off the channel or watch several channels.
bool Engine::offsetAllowed(double centerHz) const {
    const int m = stdMode_.load();
    if (m == 10 || m == 16 || m == 18 || m == 21) return false;   // analog TV, AIS, ACARS, Iridium
    if (const ModeTuning* mt = modeTuning(m)) if (mt->tuneOffsetHz != 0) return false;
    if (m == 23) return hdrIsAmBand(centerHz / 1e6);   // HD Radio: in AM the carrier itself sits on the spike (#1063); in FM the spike is between the sidebands
    return m >= 0 && m <= 15;
}

// The first n samples of buf. With the receiver on its own thread it gets the block itself, and buf another one of the same size: no copy.
void Engine::ingest(std::vector<cf32>& buf, size_t n) {
    cf32* x = buf.data();
    const size_t whole = buf.size();
    // the whole receive path is timed (4.0: from here, not from the receiver on; the front end before it is on the same thread and counts
    // in the load and in the overflow classification as much as the receiver does)
    const auto a0 = std::chrono::steady_clock::now();
    const uint64_t c0 = cpu::threadNs();
    if (rxPipe_) pendingRaw_ += n;   // counted when the block reaches the receiver on its thread (rxPipeRun)
    else hwtime::board().consumed(&ring_, n);   // a radio with hardware time: which sample has reached the receivers (one relaxed load otherwise)
    if (convSwap_.load(std::memory_order_relaxed)) swapIq(x, n);   // a converter that mirrors the spectrum: the signal reads the right way round from here on
    rec_.push(x, n);   // the raw samples, before anything touches them
    tm_.push(x, n);    // the time machine's rolling memory (a copy into a ring, nothing else)
    if (iqTapOn_.load(std::memory_order_relaxed)) { std::lock_guard<std::mutex> lk(iqTapMu_); if (iqTap_) iqTap_(x, n, srcRate_); }   // selfcal
    ShareServer::get().offer(x, n);   // "Share my radio": the same samples to the rtl_tcp clients (nothing while sharing is off)
    dropNonFinite(x, n);
    {   // the auto gain's sensors see the radio's samples as delivered: every one of them, before the IQ correction
        const double gr = srcRate_ > 0 ? srcRate_ : rate_.load();
        if (gr != gmRate_) { gmRate_ = gr; gainMeter_.configure(gr, 8); }
        gainMeter_.process(x, n);
        if (src_) {   // a radio that reports an overdriven converter by itself: those samples count as clipped
            const uint64_t over = src_->adcOverloadSamples();
            if (over > gmOverSeen_) gainMeter_.addClipped(over - gmOverSeen_);
            gmOverSeen_ = over;
        }
    }
    cleanSamples(iqFix_, offMix_, offsetDc_.load(), x, n, activeStd_.load());
    if (nbOn_.load(std::memory_order_relaxed)) {   // the noise blanker: clicks out before the spectrum and the decoders see them
        const double r = srcRate_ > 0 ? srcRate_ : rate_.load();   // the samples here are still at the radio's rate
        nbWas_ = true;
        if (nbDirty_.exchange(false) || r != nbRate_) { nb_.set(nbThr_.load(), nbWidthUs_.load() * 1e-6, r); nbRate_ = r; }
        nb_.process(x, n);
        if (nb_.seen() - nbSeen0_ >= (uint64_t)std::max(1.0, r)) {   // about once a second
            nbPct_ = (float)(100.0 * (double)(nb_.blanked() - nbBlank0_) / (double)(nb_.seen() - nbSeen0_));
            nbSeen0_ = nb_.seen(); nbBlank0_ = nb_.blanked();
        }
    } else if (nbWas_) { nbWas_ = false; nbPct_ = 0.f; nb_.reset(); }   // switched off: the next start learns the level again
    if (notches_.active()) {   // the manual notches (dsp/notch_bank.h): before the spectrum and the decoders, at the radio's rate, about the capture centre
        const double r = srcRate_ > 0 ? srcRate_ : rate_.load();
        notches_.process(x, n, r, captureCentreHz());
    } else notches_.process(x, 0, 0, 0);   // takes a pending change of the list (nothing is filtered)
    lastSamples_ = a0;   // the radio is alive, whether or not the resampler gives a sample out of this block
    if (offResample_) { offBuf_.clear(); offRs_.process(x, n, offBuf_); x = offBuf_.data(); n = offBuf_.size(); }
    if (!n) { tRx_ += std::chrono::duration<double>(std::chrono::steady_clock::now() - a0).count(); tRxCpu_ += (double)(cpu::threadNs() - c0) * 1e-9; return; }
    if (sigid_.armed()) sigid_.push(x, n);
    if (autodet_.armed()) autodet_.push(x, n);
    feedSpectrum(x, n);
    if (drmSearch_.load(std::memory_order_relaxed) && !onlyOn_.load(std::memory_order_relaxed)) drmSearchFile(x, n);
    if (const int s = secAct_.load(); s >= 0 && s != activeStd_.load()) pushSecondary(x, n);   // the second mode: a copy, before the first receiver
    if (monitor_.enabled()) {   // "Monitor audio": the tuned channel, a copy
        double dial;
        bool rec;
        { std::lock_guard<std::mutex> lk(tuneMu_); dial = lastTune_.centerHz; rec = lastDev_.kind == DeviceInfo::File; }
        monitor_.push(x, n, rate_.load(), monitorShiftHz(dial, captureCentreHz(), decodeShiftHz_.load(), monitorOffsetHz_.load(), rec));   // the decode shift too (#488)
    }
    // sticky tuning: only the first receiver gets the clicked signal at DC. The spectrum, the signal identifier, the second mode and the
    // monitor see the capture as the radio delivers it (their frequencies are relative to captureCentreHz()), so the display stays put
    // and the tuned marker moves to the click, instead of the whole spectrum sliding by the shift (#262)
    if (dcNotch_.load(std::memory_order_relaxed)) dcn_.process(x, n);   // "Ignore DC spike": after the display, before the receiver
    // a recording with the tune box off its centre: a receiver that watches the whole span (one decoder per carrier, several TV channels, the
    // spectrum analysers) keeps the capture as it is; the tune box is then only a marker for it
    const int act = activeStd_.load();
    const bool wholeSpan = fileCentreHz_.load() > 0 && ((mtvActive_.load(std::memory_order_relaxed) && mtvMatches(act)) || (wideOn_.load(std::memory_order_relaxed) && !onlyOn_.load(std::memory_order_relaxed) && WideModes::supports(act)) || act == 42 || act == 43);
    if (spurNotch_.load(std::memory_order_relaxed) && !wholeSpan) {   // "Clean the input": the radio's own spurs, never the wanted channel
        const double r = rate_.load();
        if (r != spurRate_) { spurRate_ = r; spurn_.configure(r); }
        double bw = 0, rf = captureCentreHz(), tuneOff = 0, tuneBw = 0, tuneRate = 0, tuneSig = 0;
        { std::lock_guard<std::mutex> lk(tuneMu_); tuneBw = lastTune_.bandwidthMhz * 1e6; tuneRate = lastTune_.sampleRate; tuneSig = lastTune_.signalBwMhz() * 1e6; }
        if (const ModeTuning* mt = modeTuning(act + 1)) { bw = mt->bandwidthMhz * 1e6; tuneOff = tuneOffsetAt(*mt, tuneRate, tuneSig); }
        bw = std::max(bw, tuneBw);
        // a wide channel (more than a third of the capture) protects all of it; a mode that tunes off its channel has it on either side of the centre
        if (bw > r / 3) bw = r;
        spurn_.setChannel(decodeShiftHz_.load() + (tuneOff != 0 ? -tuneOff : 0), bw, rf, tuneOff != 0 ? tuneOff : 0);
        spurn_.process(x, n);
        spurLines_ = spurn_.activeCount();
    } else if (spurLines_.load(std::memory_order_relaxed) != 0 || spurRate_ != 0) { spurLines_ = 0; spurRate_ = 0; spurn_.reset(); }
    {
        cpu::Scope cs(cpuDec_.load(std::memory_order_relaxed));   // the receiver's CPU (and its pool jobs) to the decoder account
        // a whole-span bank (one decoder per carrier) covers the capture: a click shift must not slide it under the row frequencies (#757)
        if (!wholeSpan && !(wideOn_.load(std::memory_order_relaxed) && !onlyOn_.load(std::memory_order_relaxed) && WideModes::supports(act))) {
            decodeMix_.set(decodeShiftHz_.load(std::memory_order_relaxed), rate_.load(std::memory_order_relaxed));
            decodeMix_.mix(x, n);
        }
        if (rxPipe_) {   // 4.0: the receiver on its own thread gets this block, in order (rxPipeRun)
            RxBlock b;
            { std::lock_guard<std::mutex> lk(rxFreeMu_); if (!rxFree_.empty()) { b.x = std::move(rxFree_.back()); rxFree_.pop_back(); } }
            if (x == buf.data()) { b.x.swap(buf); buf.resize(whole); }
            else if (x == offBuf_.data()) b.x.swap(offBuf_);   // cleared before the next use
            else b.x.assign(x, x + n);
            b.n = n;
            b.mode = activeStd_.load();
            b.raw = pendingRaw_; pendingRaw_ = 0;
            rxPipe_->push(std::move(b));
        } else feedRx(activeStd_.load(), x, n);
    }
    tRx_ += std::chrono::duration<double>(std::chrono::steady_clock::now() - a0).count();
    tRxCpu_ += (double)(cpu::threadNs() - c0) * 1e-9;
    if (rxPipe_) { const uint64_t pc = rxPipeCpuNs_.load(std::memory_order_relaxed); tRxCpu_ += (double)(pc - rxPipeCpuSeen_) * 1e-9; rxPipeCpuSeen_ = pc; }
    nSamp_ += n;
}

namespace {
// The Rust crates report their diagnostic codes through this: the line is the same as a C++ DIAG (docs/DIAGNOSTICS.md).
void rustDiagEmit(int32_t level, int32_t code, const uint8_t* text, size_t len) {
    const diag::Level l = level <= 0 ? diag::Level::Debug : level == 1 ? diag::Level::Warn : diag::Level::Error;
    diag::emit(l, code, "%.*s", (int)len, reinterpret_cast<const char*>(text));
}
int32_t rustDiagDebug() { return diag::debugEnabled() ? 1 : 0; }
} // namespace

Engine::Engine() : t0_(std::chrono::steady_clock::now()) {
    static const bool rustDiag = (onair_diag_set_sink(&rustDiagEmit, &rustDiagDebug), true);   // once per process
    (void)rustDiag;
    wide_.setTuning(WideTuning());   // the whole-span banks get the CPU limit
    // DVB-H / IP datacasting: datagrams whose bytes are all known good (section CRCs, MPE-FEC) go to the IP output
    mpe_.setDatagramCallback([this](const uint8_t* d, size_t n, bool reliable, int) { if (reliable) ipOut_.packet(d, n); });
}

void Engine::cpuAccounts() {
    const std::string p = "rx" + std::to_string(receiverId_) + " ";
    cpuFront_ = cpu::account(p + "front");
    cpuSpec_ = cpu::account(p + "spectrum");
    cpuDec_ = cpu::account(p + "decoder");
    cpuSec_ = cpu::account(p + "second");
}

std::vector<cpu::Usage> Engine::cpuUsage() const {
    std::vector<cpu::Usage> v;
    for (int id : {cpuFront_.load(), cpuSpec_.load(), cpuDec_.load(), cpuSec_.load()}) {
        if (id > 0) v.push_back({cpu::name(id), cpu::percent(id), cpu::seconds(id)});
    }
    return v;
}
Engine::~Engine() {
    stop();
    if (leftSrc_.joinable()) leftSrc_.join();
    flushResults();
    // The receivers that hand their packets over on a thread of their own (ATSC, DVB-S, ...) end one after the other below, and what onTsPackets()
    // uses may be gone before them: nothing passes from here on.
    std::lock_guard<std::mutex> lk(tsMu_);
    tsClosing_ = true;
}

void Engine::stop() {
    std::lock_guard<std::recursive_mutex> ctl(engineControlMutex());   // never in the middle of a retune on the tuning thread
    monitor_.stop();   // the audio goes quiet with the radio (the setting stays; the next start brings it back)
    stopSecondary();   // stays asked for: the next start() brings it back
    player_.select(-1);
    if (remote_) {   // an OnAir server: disconnect; its receiver goes on for its other listeners and its own jobs
        remoteOn_ = false;
        running_ = false;
        std::shared_ptr<OnAirClient> c;
        { std::lock_guard<std::mutex> lk(remoteMu_); c.swap(remote_); }
        c->stop();   // a reader still holding it only sees an idle client
        remoteCentreHz_ = 0;
        return;
    }
    if (!running_ && !src_) { releaseIfReceiver(); return; }
    stopReq_ = true;
    ring_.wake();   // the analysis thread may be waiting for samples: it looks at stopReq_ at once
    if (th_.joinable()) th_.join();
    rxDmr_.finishCalls(); wide_.finishCalls();   // calls still going are logged
    rxSr_.finish();   // and the signal the unknown signal reader is still reading
    mtvActive_ = false; mtvSat_ = false; mtvOther_ = -1;
    { std::shared_ptr<MultiTv> m; { std::lock_guard<std::mutex> lk(mtvMu_); m.swap(mtv_); } }   // the channels' receivers stop with the radio
    mtvKeyRate_ = -1;
    rec_.stop(true);   // a recording ends with the radio (the analysis thread is gone, nothing pushes any more)
    tm_.off();     // the rolling memory too (the next start() sets it up again)
    {
        std::lock_guard<std::mutex> lk(specQMu_);
        specStop_ = true;
    }
    specQCv_.notify_all();
    if (specTh_.joinable()) specTh_.join();
    live_ = false;
    if (src_) {
        // a test signal that is still being built ends by itself: the next mode does not wait for it (~Engine does)
        if (src_->stopLater()) leftSrc_ = namedThread("onair-srcend", [s = std::shared_ptr<IqSource>(std::move(src_)), before = std::make_shared<std::thread>(std::move(leftSrc_))]() mutable {
            s->stop(); s.reset();
            if (before->joinable()) before->join();
        });
        else { src_->stop(); src_.reset(); }
        char b[160];
        double dur = nSamp_ / std::max(1.0, rate_.load());
        snprintf(b, sizeof b, "source stopped (CPU load: spectrum %.0f%%, receiver %.0f%% of real time)", 100 * tSpec_ / std::max(1e-9, dur), 100 * tRx_ / std::max(1e-9, dur));
        log(b);
        {   // CMMB and DTMB time their stages with prof::Stage (switch on with DECT2_STAGE_PROF=1); the T2 clock is for T2
            std::string st;
            for (const auto& e : prof::stageProfSnapshot()) {
                if (e.second.second == 0 || (e.first.rfind("cmmb.", 0) != 0 && e.first.rfind("dtmb.", 0) != 0)) continue;
                char b2[120]; snprintf(b2, sizeof b2, "%s%s %.2f s (%llu calls)", st.empty() ? "" : ", ", e.first.c_str(), e.second.first, (unsigned long long)e.second.second);
                st += b2;
            }
            log(st.empty() ? t2rxProfile() : "receiver stages (CPU): " + st);
        }
        automation::receiverState("stopped", "receiver stopped");
    }
    releaseIfReceiver();
    rxA3_.stop();
    running_ = false;
    nap_.reset();
    releaseDevice(receiverId_);
#ifdef __GLIBC__
    malloc_trim(0);   // the C library keeps what the receivers freed (750 MB after a walk through all modes): back to the system
#endif
}

bool Engine::syntheticSource() const {
    std::lock_guard<std::mutex> lk(tuneMu_);
    return lastDev_.kind == DeviceInfo::Synthetic;
}

bool Engine::startRecording(const std::string& path, FileFormat fmt, std::string& err) {
    DeviceInfo::Kind kind;
    { std::lock_guard<std::mutex> lk(tuneMu_); kind = lastDev_.kind; }
    if (!running_ || !src_) { DIAG_DEBUG(402703, "A raw IQ recording was requested while no radio is running, so it is refused."); err = "start the radio first"; return false; }
    if (kind == DeviceInfo::File) { DIAG_DEBUG(990557, "A raw IQ recording was requested while a file is playing, so it is refused."); err = "recording a file playback is not needed: the file is already there"; return false; }
    if (tvChip_) {
        DIAG_DEBUG(531846, "A raw IQ recording was requested while the RTL-SDR decodes DVB-T itself, so it is refused.");
        err = "the RTL-SDR decodes DVB-T itself and sends no samples to record: switch off \"DVB-T by the stick itself\" in the radio settings first";
        return false;
    }
    TuneSettings t;
    { std::lock_guard<std::mutex> lk(tuneMu_); t = lastTune_; }
    rec_.setSigmf(recSigmf_, kind == DeviceInfo::Synthetic ? 0.0 : radioTune(t).centerHz, recordingModeId(stdMode_.load()));
    return rec_.start(path, fmt, srcRate_, err);
}

std::string Engine::recordingName(FileFormat fmt) const {
    TuneSettings t;
    { std::lock_guard<std::mutex> lk(tuneMu_); t = lastTune_; }
    return recordingFileName(recordingModeId(stdMode_.load()), radioTune(t).centerHz, srcRate_, fmt);
}

double Engine::setTimeMachine(double seconds, int decimate, int memBudgetMB) {
    tmSeconds_ = seconds; tmDecim_ = decimate; tmBudgetMB_ = memBudgetMB;
    if (!running_ || !src_ || srcRate_ <= 0) return 0;
    DeviceInfo::Kind kind;
    { std::lock_guard<std::mutex> lk(tuneMu_); kind = lastDev_.kind; }
    if (kind == DeviceInfo::File) { tm_.off(); return 0; }   // a file is already there
    return tm_.configure(seconds, srcRate_, decimate, memBudgetMB);
}

std::string Engine::timeMachineName() const {
    TuneSettings t;
    { std::lock_guard<std::mutex> lk(tuneMu_); t = lastTune_; }
    return recordingFileName("rewind-" + recordingModeId(stdMode_.load()), radioTune(t).centerHz, tm_.storedRate(), FileFormat::CS8);
}

bool Engine::timeMachineSaveTo(const std::string& path, double preSeconds, double postSeconds, std::string& err) {
    TuneSettings t;
    DeviceInfo::Kind kind;
    { std::lock_guard<std::mutex> lk(tuneMu_); t = lastTune_; kind = lastDev_.kind; }
    return tm_.trigger(path, preSeconds, postSeconds, kind == DeviceInfo::Synthetic ? 0.0 : radioTune(t).centerHz, recSigmf_, err);
}

// The receivers that active standard a feeds, handed to f one by one: the one table behind the reset, the configuration and the retune.
template <class F>
void Engine::visitReceivers(int a, F&& f) {
    switch (a) {
    case 0: f(rx_); break;
    case 1: f(rxT_); break;
    case 2: f(rxA_); break;
    case 3: f(rxD_); break;
    case 4: f(rxA3_); break;
    case 5: f(rxI_); break;
    case 6: f(rxFm_); break;
    case 7: f(rxDvbs_); break;
    case 8: f(rxDtmb_); break;
    case 9: f(rxAtv_); break;
    case 10: f(rxDmr_); break;
    case 11: f(rxDrm_); break;
    case 12: f(rxAdsb_); break;
    case 13: f(rxGnss_); break;
    case 14: f(rxSonde_); break;
    case 15: f(rxAis_); break;
    case 16: f(rxMarine_); break;
    case 17: f(rxAcars_); break;
    case 18: f(rxInmc_); break;
    case 19: f(rxAero_); break;
    case 20: f(rxIridium_); break;
    case 21: f(rxMesh_); break;
    case 22: f(rxHdr_); break;
    case 23: f(rxCdr_); break;
    case 24: f(rxPager_); break;
    case 25: f(rxPacket_); break;
    case 26: f(rxHfdig_); break;
    case 27: f(rxAirband_); break;
    case 28: f(rxVdl2_); break;
    case 29: f(rxIsm_); break;
    case 30: f(rxNdb_); break;
    case 122: f(rxDme_); break;
    case 120: f(rxSitor_); break;
    case 31: f(rxVor_); break;
    case 32: f(rxM17_); break;
    case 36: f(rxHfdl_); break;
    case 33: f(rxCell_); break;
    case 35: f(rxCw_); break;
    case 34: f(rxDstar_); break;
    case 39: f(rxNxdn_); break;
    case 46: f(rxDpmr_); break;
    case 48: f(rxMac_); break;
    case 51: f(rxP25_); break;
    case 40: f(rxGsmr_); break;
    case 47: f(rxTetra_); break;
    case 37: f(rxPsk_); break;
    case 38: f(rxJs8_); break;
    case 42: f(rxSpecx_); break;
    case 43: f(rxSpecan_); break;
    case 49: f(rxAstro_); break;
    case 41: f(rxDvbc_); break;
    case 742: f(rxC2_); break;
    case 45: f(rxOrb_); break;
    case 44: f(rxUplink_); break;
    case 50: f(rxAle_); break;
    case 52: f(rxBle_); break;
    case 53: f(rxIono_); break;
    case 54: f(rxQo100_); break;
    case 55: f(rxWifi_); break;
    case 56: f(rxGeneral_); for (auto& g : extraGeneral_) f(g); break;
    case 59: f(rxTime_); break;
    case 62: case 841: case 844: case 847: case 850: case 853: case 856: f(rxCube_); break;   // 841 .. 856: the framing entries (cubesat_rx.h)
    case 63: f(rxGs_); break;
    case 64: f(rxVdes_); break;
    case 67: f(rxFlarm_); break;
    case 301: f(rxAdsl_); f(rxFlarm_); break;
    case 401: case 402: case 403: case 404: case 405: case 406: case 407: case 408: case 409: case 410: case 411: case 412: f(rxAvRoad_); break;
    case 68: f(rxHfb_); break;
    case 69: f(rxDji_); break;
    case 72: f(rxLr_); break;
    case 201: f(rxLw_); break;
    case 202: f(rxLs_); break;
    case 204: f(rxPac_); break;
    case 205: f(rxEsg_); break;
    case 206: f(rxRoshf_); break;
    case 207: f(rxSsdv_); break;
    case 208: f(rxEbi_); break;
    case 209: f(rxInmsat_); break;
    case 361: f(rxRc_); break;
    case 601: case 602: f(rxXlink_); break;
    case 621: case 622: case 623: case 624: case 625: case 626: case 627: f(rxCis_[a - 621]); break;
    case 801: case 802: case 803: f(rxW1a_[a - 801]); break;
    case 211: f(rxNrf_); break;
    case 242: f(rxSens_); break;   // 4.0: the sensor-family entries (sensors_rx.h)
    case 246: f(rxBgan_); break;
    case 244: f(rxSfer_); break;
    case 791: f(rxLtpos_); break;
    case 871: f(rxFbr_); break;
    DECT2_X40_ACTIVE_CASES f(rxX40_); break;
    case 212: f(rxAtis_); break;
    case 241: f(rxSelcal_); break;
    case 481: f(rxUmts_); break;
    case 661: f(rxCdma_); break;
    case 662: f(rxTds_); break;
    case 641: f(rxVdl3_); break;
    case 881: f(rxCp16_); break;
    case 236: f(rxFy3a_); break;
    case 461: f(rxHs_[0]); break;
    case 462: f(rxHs_[1]); break;
    case 463: f(rxHs_[2]); break;
    case 464: f(rxHs_[3]); break;
    case 465: f(rxHs_[4]); break;
    case 466: f(rxHs_[5]); break;
    case 501: f(rxHs_[6]); break;
    case 502: f(rxHs_[7]); break;
    case 503: f(rxHs_[8]); break;
    case 751: f(rxHs_[9]); break;
    case 821: f(rxHs_[10]); break;
    case 824: f(rxHs_[11]); break;
    case 827: f(rxHs_[12]); break;
    case 830: f(rxHs_[13]); break;
    case 833: f(rxHs_[14]); break;
    case 836: f(rxHs_[15]); break;
    case 531: case 532: case 533: case 534: case 535: case 536: case 537: case 538: case 539: case 540:
    case 541: case 542: case 543: case 544: case 545: case 546: case 547: case 548: case 549: case 550: f(rxXb_[a - 531]); break;
    case 291: f(rxSd3_[0]); break;
    case 292: f(rxSd3_[1]); break;
    case 293: f(rxSd3_[2]); break;
    case 294: f(rxSd3_[3]); break;
    case 295: f(rxSd3_[4]); break;
    case 296: f(rxSd3_[5]); break;
    case 297: f(rxSd3_[6]); break;
    case 298: f(rxSd3_[7]); break;
    case 299: f(rxSd3_[8]); break;
    case 300: f(rxSd3_[9]); break;
    case 511: f(rxSd3_[10]); break;
    case 914: f(rxSd3_[11]); break;
    case 261: f(rxWx_[0]); break;
    case 262: f(rxWx_[1]); break;
    case 263: f(rxWx_[2]); break;
    case 264: f(rxWx_[3]); break;
    case 265: f(rxWx_[4]); break;
    case 266: f(rxWx_[5]); break;
    case 267: f(rxWx_[6]); break;
    case 268: f(rxWx_[7]); break;
    case 269: f(rxWx_[8]); break;
    case 270: f(rxWx_[9]); break;
    case 271: f(rxWx_[10]); break;
    case 272: f(rxWx_[11]); break;
    case 237: f(rxFy3m_); break;
    case 431: case 432: case 433: case 434: case 435: case 436: case 437: case 438: case 439: case 440: f(rxHfu_[a - 431]); break;
    case kHfuHdrFamily + 1: case kHfuAle3gFamily + 1: case kHfuLink11Family + 1: case kHfu4481Family + 1: f(rxHfm_[a - kHfuExtraActiveFirst]); break;
    case 901: f(rxCats_); break;
    case 911: f(rxMobitex_); break;
    case 906: f(rxSidewalk_); break;
    case 910: f(rxP3i_); break;
    case 912: f(rxThuraya_); break;
    case 913: f(rxDtr_); break;
    case 915: f(rxHd_); break;
    case 916: f(rxSr_); break;
    case 917: f(rxAtcs_); break;
    case 918: f(rxPtc_); break;
    case 919: f(rxNavdat_); break;
    case 920: f(rxWbhf_); break;
    case 905: f(rxDvbNip_); break;
    case 904: f(rxLrfhss_); break;
    case 903: f(rxAuracast_); break;
    case 907: f(rxXf_); break;
    case 908: f(rxWhart_); break;
    case 909: f(rxMuse_); break;
    case 900: f(rxRpr_); break;
    case 902: f(rxCmmb_); break;
    case 238: f(rxPh2_); break;
    case 239: f(rxPh3_); break;
    case 240: f(rxPh4_); break;
    case 213: f(rxSw_); break;
    case 231: f(rxGkL_); break;
    case 232: f(rxGkH_); break;
    case 233: case 234: case 235: f(rxFy_); break;
    case 203: f(rxPskd_); break;
    case 85: f(rxWs_); break;
    case 99: f(rxZw_); break;
    case 381: f(rxBtc_); break;
    case 86: f(rxEcz_); break;
    case 102: f(rxFpv_); break;
    case 87: f(rxWmb_); break;
    case 90: f(rxTones_); break;
    case 93: f(rxSar_); break;
    case 96: f(rxMt63_); break;
    case 114: f(rxFsq_); break;
    case 117: f(rxIfkp_); break;
    case 123: f(rxKaal_); break;
    case 132: f(rxKait_); break;
    case 134: f(rxKaws_); break;
    case 125: f(rxKapp_); break;
    case 124: f(rxKavb_); break;
    case 126: f(rxKaft_); break;
    case 108: f(rxCq_); break;
    case 105: f(rxMs_); break;
    case 142: f(rxGd_); break;
    case 701: f(rxHrdcp_); break;
    case 143: f(rxModeAc_); break;
    case 144: f(rxBt_); break;
    case 146: f(rxMilhf_); break;
    case 151: f(rxSbas_); break;
    case 152: f(rxAsterix_); break;      // ASTERIX keeps its tracks over a retune
    case 153: f(rxArgos_); break;
    case 154: f(rxSfx_); break;
    case 145: f(rxSb_); break;
    case 551: case 552: case 553: case 554: case 555: case 556: case 557: case 558: case 559: case 560: case 561: case 563: f(rxSatd_); break;
    case 562: f(rxNavic_); break;
    case 731: f(rxTsb_); break;
    case 155: f(rxIsdbs_); break;
    case 747: f(rxDvbsh_); break;
    case 130: f(rxLtr_); break;
    case 131: f(rxEdacs_); break;
    case 321: f(rxSmartnet_); break;
    case 322: f(rxTetraDmo_); break;
    case 323: f(rxOpenSky_); break;
    case 156: f(rxMarineVhf_); break;
    case 341: case 342: case 343: case 344: case 345: case 346: case 347: case 348: f(rxChv_); break;
    case 181: f(rxP25p2_); break;
    case 61: f(rxGoes_); break;
    case 65: f(rxHrpt_); break;
    case 66: f(rxZb_); break;
    case 245: f(rxTh_); break;
    case 70: f(rxNb_); break;
    case 71: f(rxHl_); break;
    case 73: f(rxCd_); break;
    case 74: f(rxWb_); break;
    case 75: f(rxDw_); break;
    case 77: f(rxSame_); break;
    case 78: f(rxAnt_); break;
    case 79: f(rxDect_); break;
    case 80: f(rxTetrapol_); break;
    case 81: f(rxEl_); break;
    case 82: f(rxLbj_); break;
    case railway::kKlwActiveStandard: f(rxKlw_); break;
    case railway::kTdcsActiveStandard: f(rxTdcs_); break;
    case horus::kActiveStandard: f(rxHorus_); break;
    case 121: f(rxDgps_); break;
    case 127: f(rxEloran_); break;
    case 149: f(rxNfc_); break;
    case 128: f(rxMpt_); break;
    case 129: f(rxFusion_); break;
    case 141: f(rxArd_); break;
    case 84: f(rxUat_); break;
    case 83: f(rxVdl4_); break;
    case 76: f(rxMt_); break;
    case 57: f(rxRid_); break;
    case 899: f(rxEspnow_); break;
    case 60: f(rxMeteor_); break;
    case 58: f(rxNr_); break;
    default: break;
    }
}

// These hold what they know of a network or their tracks over a retune (a trunking system's channels, ASTERIX): a retune does not reset them.
bool Engine::keepsOverRetune(const void* r) const {
    for (const void* k : {(const void*)&rxArd_, (const void*)&rxBt_, (const void*)&rxEdacs_, (const void*)&rxFusion_, (const void*)&rxLtr_, (const void*)&rxModeAc_,
                          (const void*)&rxMpt_, (const void*)&rxOpenSky_, (const void*)&rxP25p2_, (const void*)&rxSmartnet_, (const void*)&rxTetraDmo_, (const void*)&rxAsterix_})
        if (k == r) return true;
    return false;
}

void Engine::applyReset() {
    // a receiver that is reset says its start line again: not news after a retune
    struct QuietLog { std::atomic<bool>& q; bool was; explicit QuietLog(std::atomic<bool>& a) : q(a), was(a.exchange(true)) {} ~QuietLog() { q.store(was); } } quietLog(rxLogQuiet_);
    rxStartNs_ = steadyNs();   // an overflow in the next seconds belongs to the reset (overflow_cause.h)
    tm_.discard();   // the history is at the old centre frequency
    std::lock_guard<std::mutex> secLk(secFeedMu_);   // the second mode's receiver is reset with the rest, never while it takes a block
    {
        std::lock_guard<std::mutex> lk(secQMu_);
        secQ_.clear(); secQN_ = 0;
    }
    secQCv_.notify_all();
    secFlush_ = true;
    ring_.clear();
    holdDelivery(300);
    if (auto m = mtvGet()) m->reset();   // multi-channel TV: the channels are found again
    vfo_.reset();                        // multi-VFO: the channels forget the signal
    // the receivers that run: the first mode's (both of automatic DVB) and the second mode's. The others get no samples; one that is switched to
    // later is reset then (autoSelect, start)
    const auto reset = [this](auto& r) { if (!keepsOverRetune(&r)) r.reset(); };
    const int act = activeStd_.load(), sec = secAct_.load();
    if (stdMode_.load() == 0) { visitReceivers(0, reset); visitReceivers(1, reset); }
    else visitReceivers(act, reset);
    if (sec >= 0 && sec != act) visitReceivers(sec, reset);
    for (int g = 0; g < extraGeneralN_.load(); g++) extraGeneral_[g].reset();
    autoMark_ = nSamp_ / std::max(1.0, rate_.load()); lastLockSec_ = autoMark_;
    analyzer_.resize(specFft_.load() > 0 ? (size_t)specFft_.load() : autoSpecBins());   // finer bins for a wide capture
    applySpecBlocks();
    analyzer_.setSampleRate(rate_.load());
    analyzer_.reset();
    zoom_.reset();   // the zoom spectrum's samples belong to the old tuning too (its plan stays: the screen asks again each frame)
    analyzer_.setFastRows(0, 0); analyzer_.setFastRows(fastRps_.load(), rate_.load());   // the sample rate may have changed: the hop and the row transform follow
    forgetT2mi();
    {
        std::lock_guard<std::mutex> lk(tsMu_);
        demux_.reset();
        mpe_.reset();
        unpack_ = BbUnpacker();
        unpack_.setSink([this](const uint8_t* in) { uint8_t merged[188]; memcpy(merged, in, 188); plpMerge_.step(merged); const uint8_t* pkt = merged; demux_.feed(pkt); if (!playerExternal_) { ttx_.feedTs(pkt); dvbsub_.feedTs(pkt); } frameBuf_.insert(frameBuf_.end(), pkt, pkt + 188); });
        tsSnap_ = TsSnapshot();
        lastT2Frame_ = -1;
        frameBuf_.clear();
    }
    {
        std::lock_guard<std::mutex> lk(specMu_);
        spec_ = SpectrumFrame();
    }
    {
        std::lock_guard<std::mutex> lk(rxMu_);
        rxTel_ = RxTelemetry();
    }
    logP1Count_ = 0; logGi_ = -2; logState_ = -1; logFrameSyms_ = 0;
    resets_++;
    ranAt_[act] = resets_.load();
    if (stdMode_.load() == 0) ranAt_[0] = ranAt_[1] = resets_.load();
    if (sec >= 0) ranAt_[sec] = resets_.load();
}

void Engine::onTsPackets(const uint8_t* pk, size_t n, double secs) {
    std::lock_guard<std::mutex> lk(tsMu_);
    if (tsClosing_) return;
    const int standard = stdMode_.load();
    const auto dtmbEncoding = rxDtmb_.sixMhzChannel() ? dvbsi::TextEncoding::Latin1 : dvbsi::TextEncoding::Gb2312;
    demux_.setTextEncoding(standard == 9 ? dtmbEncoding :
                          standard == 5 || standard == 156 ? dvbsi::TextEncoding::Isdb : dvbsi::TextEncoding::Dvb);
    // T2-MI: a transmitter feed in this stream. The monitor keeps looking at the outer stream; the demuxer and the player can follow a PLP inside it.
    t2miInner_.clear();
    {
        t2miIn_.setSink([this](int plp, const uint8_t* p) { if (plp == t2miUse_.load()) t2miInner_.insert(t2miInner_.end(), p, p + 188); });
        for (size_t i = 0; i < n; i++) t2miIn_.feed(pk + i * 188);
    }
    // After a reset on the same channel the feed is looked for again: until it is found nothing goes on, or the outer stream would land in the
    // recording of the chosen PLP. A stream that has no feed after all is shown after a few seconds
    const bool innerOnly = t2miUse_.load() >= 0 && (t2miIn_.found() || (t2miLostSecs_ += secs) < 3.0);
    if (innerOnly) { pk = t2miInner_.data(); n = t2miInner_.size() / 188; }
    for (size_t i = 0; i < n; i++) {
        const uint8_t* q = pk + i * 188;
        demux_.feed(q);
        tr290_.feed(q, tr290T_); tr290T_ += n ? secs / (double)n : 0;
        if (!playerExternal_) ttx_.feedTs(q);
        if (!playerExternal_) dvbsub_.feedTs(q);
    }
    mpe_.feed(pk, n);   // DVB-H and other IP datacasting: MPE / MPE-FEC sections found by themselves
    demux_.advance(secs);
    tsSnap_ = demux_.snapshot();
    outputs_.packets(pk, n, &tsSnap_);
    if (tap_) tap_(pk, n, &tsSnap_, secs);
    if (rtap_) rtap_(pk, n, &tsSnap_, secs);
    if (player_.selected() >= 0 && !playerExternal_) player_.push(pk, n, tsSnap_);
    outputs_.burstDone(secs);
}

// Auto mode alternates between the two receivers until one locks, then stays with it. Only the active receiver sees samples,
// so idle searching costs one receiver, not two.
void Engine::feedRx(int a, const cf32* x, size_t n) {
    if (!onlyOn_.load(std::memory_order_relaxed) || only_.passesAll()) { feedReceiver(a, x, n); return; }
    onlyBuf_.clear();
    only_.process(x, n, onlyBuf_);
    if (!onlyBuf_.empty()) feedReceiver(a, onlyBuf_.data(), onlyBuf_.size());
}

// "Only the tuned channel": the switch, and the channel after a change of mode, rate, width or dial. On the analysis thread, the receiver idle.
bool Engine::syncOnlyTuned() {
    const int m = stdMode_.load();
    const bool on = onlyReq_.load() && onlyTunedSupported(m), was = onlyOn_.load();
    if (!on && !was) return false;
    TunedWidth w;
    double dial = 0;
    if (on) {
        TuneSettings t;
        bool atDial;
        { std::lock_guard<std::mutex> lk(tuneMu_); t = lastTune_; atDial = lastDev_.kind == DeviceInfo::File; }
        TunedWidthInput in;
        in.dialHz = t.centerHz; in.channelMhz = bwMhz_; in.isdbtMhz = t.isdbtBwMhz; in.captureMhz = t.bandwidthMhz; in.symbolRate = rxDvbs_.symbolRateSetting();
        tunedWidth(m, in, w);
        const ModeTuning* mt = modeTuning(m);   // the dial in the receiver's samples, as placeNarrowReceivers() has it (the decode shift is mixed out already)
        const double o = mt && !atDial && !noTuneOffset_.load() ? -tuneOffsetAt(*mt, t.sampleRate, t.signalBwMhz() * 1e6) : 0.0;
        only_.configure(rate_.load(), o + w.loHz, o + w.hiHz, w.transHz);
        dial = t.centerHz;
    }
    if (on == was && m == onlyMode_ && dial == onlyDialHz_) return false;
    only_.reset();   // nothing of the old channel in the new one
    onlyMode_ = m; onlyDialHz_ = dial;
    if (on == was) return false;   // a retune or another mode: the receiver has its own reset
    onlyOn_ = on;
    syncMultiTv(); syncWideAll(); syncSmartCube();   // the whole-span decoders stop before the next block, or start again
    if (stdMode_.load() == 0) { resetReceiver(0); resetReceiver(1); }
    else resetReceiver(activeStd_.load());
    if (on) log("only the tuned channel: " + std::to_string((w.hiHz - w.loHz) / 1e3) + " kHz");
    else log("only the tuned channel: off");
    return true;
}

void Engine::setPluginSink(PluginIqSink f) {
    std::atomic_store(&pluginSink_, f ? std::make_shared<const PluginIqSink>(std::move(f)) : std::shared_ptr<const PluginIqSink>());
}

void Engine::vfoFeed(const cf32* x, size_t n) {
    vfo_.setSink([this](const float* st, size_t frames) {
        if (!vfoSoundOn_.load()) return;
        std::lock_guard<std::mutex> lk(vfoOutMu_);
        if (!vfoOut_) { vfoOut_.reset(new AudioOut()); if (!vfoOut_->start(VfoBank::kAudioRate)) { vfoOut_.reset(); return; } }
        vfoOut_->write(st, (int)frames);
    });
    vfo_.feed(x, n);
}

void Engine::vfoCloseSound() { std::lock_guard<std::mutex> lk(vfoOutMu_); vfoOut_.reset(); }

// 5.2: a receiver that throws on input it cannot handle (a bad length, an allocation that fails, an index out of range) must not end the
// program or the sample path: the block is dropped, the receivers are reset on the analysis thread, and the log says so (at most once in 10 s).
void Engine::feedReceiver(int a, const cf32* x, size_t n, bool second) {
    try { feedReceiverImpl(a, x, n, second); return; }
    catch (const std::exception& ex) { noteReceiverFault(a, ex.what()); }
    catch (...) { noteReceiverFault(a, "unknown error"); }
}

void Engine::noteReceiverFault(int a, const char* what) {
    rxRestarts_.fetch_add(1, std::memory_order_relaxed);
    resetReq_ = true;
    const int64_t now = steadyNs();
    if (now - rxRestartLogNs_ < 10'000'000'000LL) return;
    rxRestartLogNs_ = now;
    log("The receiver (mode " + std::to_string(a) + ") stopped on input it could not handle (" + std::string(what ? what : "") + ") and was started again.");
}

void Engine::feedReceiverImpl(int a, const cf32* x, size_t n, bool second) {
    if (a >= 1001) {   // a plugin mode (mode_tuning.h kPluginStdBase): the plugin host takes the samples
        if (auto sink = std::atomic_load(&pluginSink_)) (*sink)(reinterpret_cast<const float*>(x), n, rate_.load());
        return;
    }
    // the searches and the whole-span decoders take the capture from the first mode's thread only: the second mode's samples are shifted to its own
    // frequency and rate, and come from another thread. With "Only the tuned channel" they rest
    const bool all = !second && !onlyOn_.load(std::memory_order_relaxed);
    if (all && fmCensusOn_.load(std::memory_order_relaxed) && a == 6) {   // the FM census: every station in the capture, beside the listened one
        const double c = captureCentreHz(), r = rate_.load();
        if (!fmCensusReady_ || c != fmCensusC_ || r != fmCensusR_) { fmCensusC_ = c; fmCensusR_ = r; fmCensusReady_ = fmCensus_.configure(r, c); }
        if (fmCensusReady_) fmCensus_.feed(x, n);
    }
    if (all && dabCensusOn_.load(std::memory_order_relaxed) && a == 3) {  // the DAB census: every ensemble in the capture, beside the listened one
        const double c = captureCentreHz(), r = rate_.load();
        if (!dabCensusReady_ || c != dabCensusC_ || r != dabCensusR_) { dabCensusC_ = c; dabCensusR_ = r; dabCensusReady_ = dabCensus_.configure(r, c); }
        if (dabCensusReady_) dabCensus_.feed(x, n);
    }
    // General, Shortwave and DRM show what the two AM searches find, as the first mode or the second; elsewhere they rest, the switches stay.
    // As the second mode it is this thread that still feeds them: the capture here is not shifted
    const auto amShows = [](int r) { return r == 56 || r == 213 || r == 11; };
    const bool amScreen = amShows(a) || amShows(secAct_.load(std::memory_order_relaxed));
    if (all && amScreen && amCensusOn_.load(std::memory_order_relaxed)) {   // the AM census: every carrier of the capture, analysis only
        const double c = captureCentreHz(), r = rate_.load();
        if (!amCensusReady_ || c != amCensusC_ || r != amCensusR_) { amCensusC_ = c; amCensusR_ = r; amCensusReady_ = amCensus_.configure(r, c); }
        if (amCensusReady_) amCensus_.feed(x, n);
    }
    if (all && amScreen && amFindOn_.load(std::memory_order_relaxed)) {     // the AM signal finder: every AM carrier of the capture, analysis only
        const double c = captureCentreHz(), r = rate_.load();
        if (!amFindReady_ || c != amFindC_ || r != amFindR_) {
            amFindC_ = c; amFindR_ = r; amFindCfgRaster_ = amFindRaster_; amFindSamples_ = 0;
            AmFindConfig fc; fc.rasterHz = amFindRaster_;
            amFindReady_ = amFind_.configure(r, c, fc);
        }
        if (amFindReady_) { amFind_.feed(x, n); amFindSamples_ += (double)n; amFindClock_ = amFindSamples_ / amFindR_; }
    }
    if (all && pagerFindOn_.load(std::memory_order_relaxed) && a == 24) {   // the pager scan: every pager carrier of the capture, beside the mode's own receiver
        const double c = captureCentreHz(), r = rate_.load();
        if (!pagerFindReady_ || c != pagerFindC_ || r != pagerFindR_) { pagerFindC_ = c; pagerFindR_ = r; pagerFindReady_ = pagerFind_.configure(r, c); }
        if (pagerFindReady_) pagerFind_.feed(x, n);
    }
    if (all && smartCubeOn_.load(std::memory_order_relaxed) && a == 62) { smartCube_.feed(x, n); return; }   // Smart CubeSat takes the capture
    if (all && wideAllOn_.load(std::memory_order_relaxed)) { wideAll_.feed(x, n); return; }   // decode everything in view: the session takes the capture
    if (all && vfoN_.load(std::memory_order_relaxed)) vfoFeed(x, n);   // multi-VFO: the extra channels on the same capture (the mode's own receiver still gets the samples below)
    if (!second && mtvActive_.load(std::memory_order_relaxed) && mtvMatches(a)) { if (auto m = mtvGet()) { m->feed(x, n); return; } }   // multi-channel TV: one receiver per channel of the span
    if (all && wideOn_.load(std::memory_order_relaxed) && WideModes::supports(a)) {
        if (a == 24) wide_.setPagerOptions(rxPager_.protocols(), rxPager_.pocsagBauds(), rxPager_.selcall(), rxPager_.selcallStandards());   // the screens' POCSAG / FLEX / baud choice reaches every carrier
        if (a == 24 || a == 25) wide_.setNarrowChannels(rxPager_.narrowChannel(), rxPacket_.narrowChannel());   // the 12.5 / 25 kHz choice too
        if (a == 25) wide_.setPacketOptions(rxPacket_.fixBits(), rxPacket_.emphasis());                         // and fix bits / emphasis
        if (a == 10) wide_.setDmrListenSlot(rxDmr_.listenSlot());
        if (a == 32) wide_.setM17CanFilter(rxM17_.canFilter());
        if (a == 50) wide_.setAleDemod(rxAle_.demod());
        if (a == 51) wide_.setP25Demodulator((int)rxP25_.demodulator());
        if (a == 11) wide_.setDrmChannelFilterHz(rxDrm_.channelFilterHz());
        if (a == 128) wide_.setMptSyncMode((int)rxMpt_.syncMode());
        if (a == 131) { const auto l = rxEdacs_.layout(); wide_.setEdacsLayout(l.extended, l.esk); }
        wide_.feed(a, x, n);
        return;
    }   // whole-span decoding: one decoder per carrier
    if (x40::variantOfActive(a) >= 0) { rxX40_.feed(x, n); return; }   // 4.0 signal modes
    if (a >= 401 && a <= 412) { rxAvRoad_.feed(x, n); return; }   // aviation, rail and road modes
    if (a == 301) { rxAdsl_.feed(x, n); rxFlarm_.feed(x, n); return; }
    if (a == 901) { rxCats_.feed(x, n); return; }   // CATS
    if (a == 911) { rxMobitex_.feed(x, n); return; }   // MOBITEX
    if (a == 906) { rxSidewalk_.feed(x, n); return; }   // Amazon Sidewalk
    if (a == 910) { rxP3i_.feed(x, n); return; }   // PilotAware P3i
    if (a == 912) { rxThuraya_.feed(x, n); return; }   // Thuraya GMR-1
    if (a == 913) { rxDtr_.feed(x, n); return; }   // Motorola DTR
    if (a == 915) { rxHd_.feed(x, n); return; }   // HDZero
    if (a == 916) { rxSr_.feed(x, n); return; }   // Unknown signal reader
    if (a == 917) { rxAtcs_.feed(x, n); return; }   // ATCS
    if (a == 918) { rxPtc_.feed(x, n); return; }   // PTC
    if (a == 919) { rxNavdat_.feed(x, n); return; }   // NAVDAT
    if (a == 920) { rxWbhf_.feed(x, n); return; }   // wideband HF data
    if (a == 905) { rxDvbNip_.feed(x, n); return; }   // DVB-NIP
    if (a == 904) { rxLrfhss_.feed(x, n); return; }   // LR-FHSS
    if (a == 903) { rxAuracast_.feed(x, n); return; }   // Auracast
    if (a == 907) { rxXf_.feed(x, n); return; }   // TBS Crossfire
    if (a == 908) { rxWhart_.feed(x, n); return; }   // WirelessHART
    if (a == 909) { rxMuse_.feed(x, n); return; }   // MUSE
    if (a == 902) { rxCmmb_.feed(x, n); return; }   // CMMB
    if (a == 900) { rxRpr_.feed(x, n); return; }   // Robust Packet
    if (a == 899) { rxEspnow_.feed(x, n); return; }   // ESP-NOW   // ADS-L hears FLARM from the same capture
    if (a == 5) rxI_.feed(x, n); else if (a == 4) rxA3_.feed(x, n); else if (a == 3) rxD_.feed(x, n); else if (a == 2) rxA_.feed(x, n); else if (a == 1) rxT_.feed(x, n); else if (a == 6) rxFm_.feed(x, n); else if (a == 7) rxDvbs_.feed(x, n); else if (a == 8) rxDtmb_.feed(x, n); else if (a == 9) rxAtv_.feed(x, n); else if (a == 10) rxDmr_.feed(x, n); else if (a == 11) rxDrm_.feed(x, n); else if (a == 12) rxAdsb_.feed(x, n); else if (a == 13) rxGnss_.feed(x, n); else if (a == 14) rxSonde_.feed(x, n); else if (a == 15) rxAis_.feed(x, n); else if (a == 16) rxMarine_.feed(x, n); else if (a == 17) rxAcars_.feed(x, n); else if (a == 18) rxInmc_.feed(x, n); else if (a == 19) rxAero_.feed(x, n); else if (a == 20) rxIridium_.feed(x, n); else if (a == 21) rxMesh_.feed(x, n); else if (a == 22) rxHdr_.feed(x, n); else if (a == 23) rxCdr_.feed(x, n); else if (a == 24) rxPager_.feed(x, n); else if (a == 25) rxPacket_.feed(x, n); else if (a == 26) rxHfdig_.feed(x, n); else if (a == 27) rxAirband_.feed(x, n); else if (a == 28) rxVdl2_.feed(x, n); else if (a == 29) rxIsm_.feed(x, n); else if (a == 30) rxNdb_.feed(x, n); else if (a == 31) rxVor_.feed(x, n); else if (a == 32) rxM17_.feed(x, n); else if (a == 33) rxCell_.feed(x, n); else if (a == 35) rxCw_.feed(x, n); else if (a == 34) rxDstar_.feed(x, n); else if (a == 36) rxHfdl_.feed(x, n); else if (a == 39) rxNxdn_.feed(x, n); else if (a == 46) rxDpmr_.feed(x, n); else if (a == 40) rxGsmr_.feed(x, n); else if (a == 37) rxPsk_.feed(x, n); else if (a == 38) rxJs8_.feed(x, n); else if (a == 42) rxSpecx_.feed(x, n); else if (a == 43) rxSpecan_.feed(x, n); else if (a == 41) rxDvbc_.feed(x, n); else if (a == 45) rxOrb_.feed(x, n); else if (a == 44) rxUplink_.feed(x, n); else if (a == 47) rxTetra_.feed(x, n); else if (a == 50) rxAle_.feed(x, n); else if (a == 48) rxMac_.feed(x, n); else if (a == 49) rxAstro_.feed(x, n); else if (a == 51) rxP25_.feed(x, n); else if (a == 52) rxBle_.feed(x, n); else if (a == 53) rxIono_.feed(x, n); else if (a == 54) rxQo100_.feed(x, n); else if (a == 55) rxWifi_.feed(x, n); else if (a == 56) { rxGeneral_.feed(x, n); for (int i = 0, k = extraGeneralN_.load(std::memory_order_relaxed); i < k; i++) extraGeneral_[(size_t)i].feed(x, n); } else if (a == 59) rxTime_.feed(x, n); else if (a == 57) rxRid_.feed(x, n); else if (a == 60) rxMeteor_.feed(x, n); else if (a == 58) rxNr_.feed(x, n); else if (a == 61) rxGoes_.feed(x, n); else if (a == 62 || cubesatViewForActive(a)) rxCube_.feed(x, n);   /* 3.9 framing views share it */ else if (a == 63) rxGs_.feed(x, n); else if (a == 64) rxVdes_.feed(x, n); else if (a == 65) rxHrpt_.feed(x, n); else if (a == 66) rxZb_.feed(x, n); else if (a == 245) rxTh_.feed(x, n); else if (a == 67) rxFlarm_.feed(x, n); else if (a == 68) rxHfb_.feed(x, n); else if (a == 69) rxDji_.feed(x, n); else if (a == 70) rxNb_.feed(x, n); else if (a == 71) rxHl_.feed(x, n); else if (a == 73) rxCd_.feed(x, n); else if (a == 74) rxWb_.feed(x, n); else if (a == 75) rxDw_.feed(x, n); else if (a == 77) rxSame_.feed(x, n); else if (a == 78) rxAnt_.feed(x, n); else if (a == 79) rxDect_.feed(x, n); else if (a == 80) rxTetrapol_.feed(x, n); else if (a == 81) rxEl_.feed(x, n); else if (a == 82) rxLbj_.feed(x, n); else if (a == railway::kKlwActiveStandard) rxKlw_.feed(x, n); else if (a == railway::kTdcsActiveStandard) rxTdcs_.feed(x, n); else if (a == horus::kActiveStandard) rxHorus_.feed(x, n); else if (a == 83) rxVdl4_.feed(x, n); else if (a == 84) rxUat_.feed(x, n); else if (a == 85) rxWs_.feed(x, n); else if (a == 86) rxEcz_.feed(x, n); else if (a == 87) rxWmb_.feed(x, n); else if (a == 102) rxFpv_.feed(x, n); else if (a == 90) rxTones_.feed(x, n); else if (a == 93) rxSar_.feed(x, n); else if (a == 96) rxMt63_.feed(x, n); else if (a == 114) rxFsq_.feed(x, n); else if (a == 117) rxIfkp_.feed(x, n); else if (a == 121) rxDgps_.feed(x, n); else if (a == 99) rxZw_.feed(x, n); else if (a == 105) rxMs_.feed(x, n); else if (a == 76) rxMt_.feed(x, n); else if (a == 72) rxLr_.feed(x, n); else if (a == 108) rxCq_.feed(x, n); else if (a == 122) rxDme_.feed(x, n); else if (a == 120) rxSitor_.feed(x, n); else if (a == 123) rxKaal_.feed(x, n); else if (a == 127) rxEloran_.feed(x, n); else if (a == 149) rxNfc_.feed(x, n); else if (a == 128) rxMpt_.feed(x, n); else if (a == 129) rxFusion_.feed(x, n); else if (a == 141) rxArd_.feed(x, n); else if (a == 142) rxGd_.feed(x, n); else if (a == 701) rxHrdcp_.feed(x, n); else if (a == 143) rxModeAc_.feed(x, n); else if (a == 144) rxBt_.feed(x, n); else if (a == 145) rxSb_.feed(x, n); else if (a == 124) rxKavb_.feed(x, n); else if (a == 134) rxKaws_.feed(x, n); else if (a == 146) rxMilhf_.feed(x, n); else if (a == 153) rxArgos_.feed(x, n); else if (a == 154) rxSfx_.feed(x, n); else if (a == 151) rxSbas_.feed(x, n); else if (a == 152) rxAsterix_.feed(x, n); else if (a == 130) rxLtr_.feed(x, n); else if (a == 131) rxEdacs_.feed(x, n); else if (a == 181) rxP25p2_.feed(x, n); else if (a == 156) rxMarineVhf_.feed(x, n); else if (a == 132) rxKait_.feed(x, n); else if (a == 125) rxKapp_.feed(x, n); else if (a == 126) rxKaft_.feed(x, n); else if (a == 201) rxLw_.feed(x, n); else if (a == 202) rxLs_.feed(x, n); else if (a == 155) rxIsdbs_.feed(x, n); else if (a == 204) rxPac_.feed(x, n); else if (a == 205) rxEsg_.feed(x, n); else if (a == 206) rxRoshf_.feed(x, n); else if (a == 207) rxSsdv_.feed(x, n); else if (a == 208) rxEbi_.feed(x, n); else if (a == 209) rxInmsat_.feed(x, n); else if (a == 210) {}   /* Internet TV: no receiver, the stream goes straight to the player */ else if (a == 211) rxNrf_.feed(x, n); else if (a == 242) rxSens_.feed(x, n); else if (a == 246) rxBgan_.feed(x, n); else if (a == 361) rxRc_.feed(x, n); else if (a >= 261 && a < 261 + kWxNumProfiles) rxWx_[a - 261].feed(x, n); else if (a == 244) rxSfer_.feed(x, n); else if (a == 791) rxLtpos_.feed(x, n); else if (a == 212) rxAtis_.feed(x, n); else if (a == 241) rxSelcal_.feed(x, n); else if (a == 236) rxFy3a_.feed(x, n); else if (a == 237) rxFy3m_.feed(x, n); else if (a == 238) rxPh2_.feed(x, n); else if (a == 239) rxPh3_.feed(x, n); else if (a == 240) rxPh4_.feed(x, n); else if (a == 231) rxGkL_.feed(x, n); else if (a == 232) rxGkH_.feed(x, n); else if (a == 213) rxSw_.feed(x, n); else if (a == 203) rxPskd_.feed(x, n); else if (a >= 233 && a <= 235) rxFy_.feed(x, n); else if (a == 381) rxBtc_.feed(x, n); else if (a >= 341 && a <= 348) rxChv_.feed(x, n); else if ((a >= 291 && a <= 300) || a == 511 || a == 914) rxSd3_[sd3ProfileOfActive(a)].feed(x, n); else if (a >= 431 && a <= 440) rxHfu_[a - 431].feed(x, n); else if (a >= kHfuExtraActiveFirst && a <= kHfuExtraActiveLast) rxHfm_[a - kHfuExtraActiveFirst].feed(x, n); else if (hamsciKindOfActive(a) >= 0) rxHs_[hamsciKindOfActive(a)].feed(x, n); else if (a == 481) rxUmts_.feed(x, n); else if (a == 661) rxCdma_.feed(x, n); else if (a == 662) rxTds_.feed(x, n); else if (a == 641) rxVdl3_.feed(x, n); else if (a == 881) rxCp16_.feed(x, n); else if (isSatDetectActive(a)) rxSatd_.feed(x, n); else if (a == 562) rxNavic_.feed(x, n); else if (a == 731) rxTsb_.feed(x, n); else if (a == 747) rxDvbsh_.feed(x, n); else if (a >= 531 && a <= 550) rxXb_[a - 531].feed(x, n); else if (a == 601 || a == 602) rxXlink_.feed(x, n); else if (a >= 621 && a <= 627) rxCis_[a - 621].feed(x, n); else if (a >= 801 && a <= 803) rxW1a_[a - 801].feed(x, n); else if (a == 742) rxC2_.feed(x, n); else if (a == 871) rxFbr_.feed(x, n); else rx_.feed(x, n);
}

void Engine::setAmDiversity(bool on, double offsetHz) {
    if (on) {
        GeneralReceiver& x = extraGeneral_[0];
        x.setChannelOffsetHz(offsetHz);
        if (extraGeneralN_.load() < 1) extraGeneralN_ = 1;
        amDiv_.start(48000);
        rxGeneral_.setAudioTap([this](const float* v, size_t n) { amDiv_.pushA(v, n); });
        x.setAudioTap([this](const float* v, size_t n) { amDiv_.pushB(v, n); });
        rxGeneral_.setMuted(true);
    } else {
        rxGeneral_.setAudioTap(nullptr); extraGeneral_[0].setAudioTap(nullptr);
        rxGeneral_.setMuted(false);
        amDiv_.stop();
    }
    amDivOn_ = on;
}

void Engine::changeBandwidth(double mhz) {
    if (mhz == bwMhz_) return;
    char b[160];
    snprintf(b, sizeof b, "bandwidth: %.4g MHz -> %.4g MHz", bwMhz_, mhz);
    log(b);
    bwMhz_ = mhz; bwActive_ = mhz;
    rx_.configure(rate_, mhz);
    rxT_.configure(rate_, mhz);
    applyReset();
}

// While nothing is locked: average the spectrum, measure the width of the flat top and switch to that channel bandwidth
void Engine::bandwidthStep(const SpectrumFrame& f, const RxTelemetry& t, bool tLocked) {
    const double now = nSamp_ / std::max(1.0, rate_.load());
    if (bwReset_.exchange(false)) { bwDet_.reset(); bwMark_ = now; bwVote_ = 0; }
    if (bwReq_.exchange(false)) { changeBandwidth(bwReqVal_); bwDet_.reset(); bwMark_ = now; }
    if (!bwAuto_ || activeStd_ >= 2 || mtvActive_.load() || decodeShiftHz_.load() != 0) return;   // a shifted decode: the centre of the spectrum is not the channel   // an ATSC channel is always 6 MHz, a DAB ensemble 1.536 MHz
    const bool locked = activeStd_ == 0 ? t.state == 2 : tLocked;
    if (locked) { bwDet_.reset(); bwMark_ = now; bwVote_ = 0; return; }
    bwDet_.add(f.dbfs, rate_ / 1e6);
    if (bwDet_.frames() < 12) return;
    const BandwidthEstimate e = bwDet_.estimate();
    if (e.valid) {
        if (bwDet_.frames() == 12 || bwVote_ == 0) bwVote_ = e.bwMhz;   // the first answer; the average has to say the same some frames later
        else if (e.bwMhz != bwVote_) { bwVote_ = e.bwMhz; bwDet_.reset(); return; }
        if (bwDet_.frames() >= 20) {
            bwDetected_ = e.bwMhz;
            if (e.bwMhz != bwMhz_) { char b[160]; snprintf(b, sizeof b, "signal is %.2f MHz wide: %.4g MHz channel", e.occupiedMhz, e.bwMhz); log(b); changeBandwidth(e.bwMhz); }
            bwDet_.reset(); bwMark_ = now;
        }
    }
    if (now - bwMark_ > 6.0) { bwDet_.reset(); bwMark_ = now; }   // keep the average fresh
}

// A fresh start of the receiver of active standard a (the first mode switching to it, the second mode starting)
void Engine::resetReceiver(int a, bool second) {
    if (!second && WideModes::supports(a)) wide_.reset();
    if (a == 152) return;   // ASTERIX keeps its tracks over a retune
    if (a >= 341 && a <= 348) rxChv_.setService((chv::Service)(a - 341));   // a mode change: its service
    visitReceivers(a, [](auto& r) { r.reset(); });
}

// The end of a recording: what the receiver still holds (a message without its end, the last blocks of a long look) is decoded now, nothing
// more will come. Once, on the thread that feeds, when the receiver has had every sample.
void Engine::finishRecording() {
    if (recordingDone_ || !src_ || !src_->ended() || ring_.available() > 0) return;
    recordingDone_ = true;
    rxPipeFlush();
    const std::vector<cf32> tail((size_t)std::clamp(0.1 * rate_.load(), 0.0, 65536.0));   // a moment of silence brings the last samples through the receiver's filters
    if (!tail.empty()) feedRx(activeStd_.load(), tail.data(), tail.size());
    visitReceivers(activeStd_.load(), [](auto& r) {
        if constexpr (requires { r.flush(true); }) r.flush(true);
        else if constexpr (requires { r.flush(); }) r.flush();
    });
}

// The receivers start() has to set up: only these are configured, placed and reset. There are about 200 in an engine and one (two in automatic
// DVB) runs; setting all of them up cost memory, start-up time and, on every retune, a stall of the sample path.
void Engine::wantReceivers() {
    std::lock_guard<std::mutex> fl(secFeedMu_);
    wanted_.clear(); wideReady_.clear();
    const int m = stdMode_.load();
    const auto add = [this](auto& r) { wanted_.push_back(&r); };
    visitReceivers(activeStdFor(m), add);
    if (m == 0) { visitReceivers(0, add); visitReceivers(1, add); }
    wideReady_.push_back(activeStdFor(m));
}

// Another receiver asked for while running (the P25 follower hopping to Phase 2, the second mode): set up now when start() did not. The
// receivers that already run are not touched. Under secFeedMu_, which the first mode's hop and the second mode both take.
void Engine::ensureReceiver(int a, bool first) {
    std::vector<const void*> need;
    visitReceivers(a, [&](auto& r) { if (!wants(r)) need.push_back(&r); });
    std::vector<int> wide;
    if (first && std::find(wideReady_.begin(), wideReady_.end(), a) == wideReady_.end()) wide.push_back(a);
    if ((need.empty() && wide.empty()) || !src_) return;
    DeviceInfo dev; TuneSettings tune;
    { std::lock_guard<std::mutex> lk(tuneMu_); dev = lastDev_; tune = lastTune_; }
    if (a <= 1) tune.channelBwMhz = bwMhz_;   // the width found on the air, not the one start() was given
    need.swap(wanted_); wide.swap(wideReady_);   // only what is missing, while these run
    ensuring_ = true;
    const bool quiet = rxLogQuiet_.exchange(true);
    configureTvReceivers(dev, tune);
    placeNarrowReceivers(dev, tune);
    configureDecoderReceivers(dev, tune);
    configureDataReceivers(dev, tune);
    rxLogQuiet_ = quiet;
    ensuring_ = false;
    wanted_.insert(wanted_.end(), need.begin(), need.end());
    wideReady_.insert(wideReady_.end(), wide.begin(), wide.end());
}

// start(): a receiver that sat out retunes while another mode ran forgets what it heard on the old frequency
void Engine::freshenReceivers() {
    std::lock_guard<std::mutex> fl(secFeedMu_);
    const auto one = [this](int a) {
        const auto it = ranAt_.find(a);
        if (it != ranAt_.end() && it->second != resets_.load()) visitReceivers(a, [this](auto& r) { if (!keepsOverRetune(&r)) r.reset(); });
        ranAt_[a] = resets_.load();
    };
    const int m = stdMode_.load();
    one(activeStdFor(m));
    if (m == 0) { one(0); one(1); }
}


void Engine::autoSelect(const RxTelemetry& t, bool tLocked) {
    const double now = nSamp_ / std::max(1.0, rate_.load());
    if (stdReq_.exchange(false)) {
        const int m = stdMode_.load();
        if (m == 0 && activeStd_ > 1) {   // automatic DVB after another mode: it searches from DVB-T2 on
            std::lock_guard<std::mutex> fl(secFeedMu_);
            ensureReceiver(0, true); ensureReceiver(1, true);
            activeStd_ = 0;
            resetReceiver(0); resetReceiver(1);
        } else if (m >= 1 && activeStd_ != activeStdFor(m)) {
            if (dmbSub_ >= 0) { player_.select(-1); dmbSub_ = -1; }   // leaving DAB: the DMB picture stops with it
            { std::lock_guard<std::mutex> fl(secFeedMu_); ensureReceiver(activeStdFor(m), true); }   // start() set up the mode it was started in only
            activeStd_ = activeStdFor(m);
            // the second mode on this receiver stops first (secondaryLoop() checks secAct_ under secFeedMu_)
            if (secAct_.load() == activeStd_.load()) {
                std::lock_guard<std::mutex> fl(secFeedMu_);
                secAct_ = -1;
                setSecNote("suspended: the first mode is now the same receiver");
                configureReceiver(activeStd_.load(), rate_.load());
                placeReceiverAsPrimary(activeStd_.load());
                secReady_ = false;   // now set for the capture's rate: the second mode sets it up again when it resumes
            }
            resetReceiver(activeStd_.load());
            forgetT2mi();
            if (lastDev_.kind != DeviceInfo::File) placeReceiverAsPrimary(activeStd_.load(), false);   // it may have missed retunes while idle
            for (auto& q : modeSeq_) q = 0;   // the fresh receiver numbers its reports from 0 again
        }
        autoMark_ = lastLockSec_ = now;
        return;
    }
    if (stdMode_.load() != 0) return;
    const bool locked = activeStd_ == 0 ? t.state == 2 : tLocked;
    if (locked) { lastLockSec_ = now; autoMark_ = now; return; }
    const double slice = activeStd_ == 0 ? 1.6 : 1.3;
    if (now - autoMark_ < slice) return;
    if (activeStd_ == 0) { activeStd_ = 1; rxT_.reset(); log("auto: trying DVB-T"); }
    else { activeStd_ = 0; rx_.reset(); log("auto: trying DVB-T2"); }
    autoMark_ = now;
}


} // namespace dect2
