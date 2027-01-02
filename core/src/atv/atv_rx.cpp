// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Analog TV receiver: the glue between the radio side (atv_front), the picture side (atv_video), the sound and the outside world.
//
//   input -> DC removal -> [searching: spectrum -> vision carrier + sound carrier]
//                       -> [running: vision channel -> picture decoder -> pictures]
//                                    sound channel  -> 48 kHz mono -> sound device
#include "dect2/dsp/resampler.h"
#include "dect2/common/mathconst.h"
#include "dect2/atv/atv_sound2.h"
#include "dect2/atv/atv_btsc.h"
#include "dect2/atv/atv_mts.h"
#include "dect2/atv/atv_rec.h"
#include "dect2/atv/atv_rx.h"
#include "atv_dsp.h"
#include "atv_front.h"
#include "dect2/dsp/fftutil.h"
#include "atv_fm.h"
#include "atv_nbtv_sound_rx.h"
#include "atv_video.h"
#include "dect2/atv/atv_nbtv.h"
#include "dect2/audio/audioout.h"
#include "dect2/common/diag.h"
#include "dect2/common/stage_prof.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <mutex>

namespace dect2 {

using atvdsp::kPi;

struct AtvReceiver::Impl {
    double fs = 0;               // the rate the receiver works at
    double inRate = 0;           // the rate of the samples it is given
    bool upOn = false;           // broadcast TV on a radio slower than the receiver: the samples are interpolated by a whole number first
    RationalResampler up;
    std::vector<cf32> upBuf;
    bool ready = false;
    bool tv = false;              // the input is wide enough for broadcast and FM video; a narrower one carries NBTV only
    std::mutex mu;
    AtvTelemetry tel;
    uint64_t telSeq = 0;
    std::shared_ptr<const AtvFrame> latest;
    std::function<void(const std::string&)> logCb;

    AtvCarrierSearch search;
    AtvCarrierSearch searchInv;         // the same on the mirrored spectrum (I and Q swapped by the radio or the file format)
    bool inverted = false;              // the carrier in use was found in the mirrored spectrum: the input is conjugated
    std::vector<cf32> xc;
    std::vector<cf32> clean;            // the input with non-finite samples replaced
    AtvFront front;
    AtvVideo video;
    AtvSound sound;
    BtscRx btsc;                        // BTSC stereo and SAP on the 4.5 MHz sound carrier of system M
    EiajRx eiaj;                        // the Japanese stereo and two-language sound on the same carrier
    std::vector<float> btl, btr;
    A2Rx a2rx;                          // second sound: A2 (two FM carriers) and NICAM-728, found by themselves
    NicamRx nicrx;
    std::atomic<int> sndMode{0};        // 0 automatic, 1 FM sound only
    std::atomic<bool> sndGate{false};   // FM sound: noise gate on (atv_soundgate.h)
    std::atomic<bool> sndPll{false};    // FM sound: phase-locked loop demodulator on (atv_fm_pll.h)
    std::atomic<int> dualChoice{0};     // dual sound: 0 sound A / first channel, 1 sound B / second channel
    std::vector<float> audioR, a2l, a2r, nl, nr;
    uint64_t a2Next = 0, a2Until = 0;   // when A2 is looked for next, and until when this time
    int a2Try = 0, a2Kinds = 0;         // which of the system's layouts of the second carrier (a2::Kind) is being tried, and how many there are
    std::string soundSys;
    AtvFmDemod fm;                      // FM video (FPV): the frequency of the carrier is the picture
    std::atomic<int> modulation{0};     // 0 AM, 1 FM, 2 NBTV on AM, 3 NBTV on FM, as asked for (setModulation)
    // NBTV and mechanical television: the video is the audio of an AM or narrow FM signal at the centre of the input
    AtvNbtvRadio nbtv;
    std::mutex nbtvMu;
    NbtvFormat nbtvAsk;                 // what setNbtv asked for (under nbtvMu)
    double nbtvDevAsk = 5000;
    NbtvRadioOpts nbtvOptsAsk;          // setNbtvRadio (under nbtvMu)
    NbtvManual nbtvManAsk;              // setNbtvManual (under nbtvMu)
    double rasterSync = -1, rasterBlack = -1, rasterAspect = -1;   // setRaster (under nbtvMu): < 0 the format's own
    NbtvRadioOpts nbtvOpts;
    std::atomic<bool> nbtvDirty{false};
    NbtvSoundRxOpts nbtvSndAsk;         // setNbtvSound (under nbtvMu)
    NbtvSoundRxOpts nbtvSndOpts;
    std::atomic<bool> nbtvSndDirty{false};
    NbtvSoundRx nbtvSnd;                // the sound carrier beside the picture
    double nbtvSndPicHz = 0;            // the picture's width it was set up for
    bool nbtvSndHeard = false;          // it was there once: the sound goes on, with silence in the gaps
    NbtvFormat nbtvFmt;
    double nbtvDev = 5000;
    int active = 0;                     // the one the receiver is set up for
    bool fmSyncLow = true;
    uint64_t fmFlipAt = 0;
    // FM video: the pre-emphasis and the sound subcarrier
    int fmAutoEmph = 0;                 // 625 or 525: automatic found pre-emphasis and undoes it
    std::atomic<int> fmEmph{0}, fmSndAsk{0};
    bool fmSndSure = false;             // the search has heard the one being played as an FM carrier
    int fmSndKhz = 0;                   // the subcarrier being played, 0 none
    static constexpr int kFmSndN = 4096;
    Fft fmSndFft{kFmSndN};
    std::vector<cf32> fmSndWin;         // the block of discriminator samples being looked at
    std::vector<double> fmSndSpec;      // the mean spectrum of the looks so far
    int fmSndLooks = 0;
    uint64_t fmSndNext = 0, fmSndHeard = 0;   // when to look again, and when the subcarrier was last there
    struct FmNo { int khz; uint64_t until; };
    std::vector<FmNo> fmSndNo;          // looked like a subcarrier and was not one (a beat or a harmonic of the colour)


    // state
    enum Mode { kSearch, kTrial, kRun } mode = kSearch;
    uint64_t nIn = 0;                       // input samples so far
    uint64_t trialAt = 0, lostAt = 0, lastTelAt = 0;
    AtvCarrier carrier;                     // the one being followed
    bool haveCarrier = false;
    std::vector<AtvCarrier> pending;        // the other candidates of the last search, best first
    struct Bad { double hz; uint64_t until; };
    std::vector<Bad> bad;
    cf32 dc = cf32(0, 0);
    float dcA = 2e-4f;
    std::vector<cf32> xd;
    std::vector<float> audioBuf;
    double soundOff = 0;                     // sound carrier spacing in Hz (from the vision carrier)
    uint64_t sndHeard = 0, sndLookAt = 0;    // when the sound carrier was last there, and when it was last looked for
    AtvCarrierSearch::Sound sndSeen;         // what the last look found
    int sndAm = -1;                          // the sound is AM (1) or FM (0) as last decided, -1 not decided
    int sysHint = 0;

    // output
    std::unique_ptr<AudioOut> audio;
    std::atomic<bool> silent{false}, muted{false};
    std::atomic<float> volume{1.f};
    std::function<void(const float*, const float*, size_t)> tap;
    std::mutex tapMu;
    std::vector<float> inter;

    // controls
    AtvVideoParams prm;
    std::atomic<int> detMode{0};
    std::atomic<int> chanWidthMhz{8};
    std::atomic<bool> prmDirty{false};
    std::mutex prmMu;
    AtvVideoParams prmNew;
    bool syncOn = false;

    void log(const std::string& s) { if (logCb) logCb(s); }

    // Every picture, from the decoders and from the snow below, gets the next number of one sequence, so the interface can tell which is newer
    uint64_t frameSeq = 0;
    void publishFrame(std::shared_ptr<const AtvFrame> f) {
        std::shared_ptr<const AtvFrame> c;
        {
            std::lock_guard<std::mutex> lk(mu);
            if (!f) return;
            auto n = std::make_shared<AtvFrame>(*f);
            n->seq = ++frameSeq;
            latest = n;
            c = std::move(n);
        }
        if (fs > 0) AtvRecorder::offerFrame(c, (double)nIn / fs);   // the recording takes the picture on its own thread (atv_rec.h)
    }

    // ---- the untuned picture ("snow"), for hunting weak signals: while there is no picture signal the detected video of the channel is drawn
    // on a free-running raster of 625 lines at 15625 Hz, as a TV without a station does. The grey follows the noise (its mean and spread are tracked).
    std::atomic<bool> snowOn{false};
    struct Snow {
        static constexpr int W = 768, H = 576;
        std::vector<uint8_t> img;
        int px = 0, line = 0;
        double pend = 0, accSum = 0, mean = 0, var = 0;
        int accN = 0;
        double last = 0;
        bool have = false;
    } sn;

    void snowReset() { sn.img.clear(); sn.px = sn.line = 0; sn.pend = sn.accSum = 0; sn.accN = 0; sn.have = false; sn.last = 0; }

    // v: detected video samples at `rate`
    void snowFeed(const float* v, size_t n, double rate) {
        if (rate < 1e6) return;
        if (sn.img.empty()) sn.img.assign((size_t)Snow::W * Snow::H * 4, 255);
        const double spp = rate / (Snow::W / 64e-6);          // input samples a pixel (768 pixels in 64 us)
        for (size_t i = 0; i < n; i++) {
            sn.accSum += v[i]; sn.accN++;
            sn.pend += 1.0;
            while (sn.pend >= spp) {
                sn.pend -= spp;
                if (sn.accN) { sn.last = sn.accSum / sn.accN; sn.accSum = 0; sn.accN = 0; }
                const double px = sn.last;
                if (!sn.have) { sn.mean = px; sn.var = 1e-6; sn.have = true; }
                sn.mean += (px - sn.mean) * 2e-5; const double d = px - sn.mean; sn.var += (d * d - sn.var) * 2e-5;
                const double sd = std::sqrt(std::max(sn.var, 1e-12));
                const int g = (int)std::lround(128.0 + 40.0 * d / sd);
                const uint8_t u = (uint8_t)std::max(0, std::min(255, g));
                uint8_t* o = &sn.img[((size_t)sn.line * Snow::W + (size_t)sn.px) * 4];
                o[0] = o[1] = o[2] = u; o[3] = 255;
                if (++sn.px >= Snow::W) {
                    sn.px = 0;
                    if (++sn.line >= Snow::H) {
                        sn.line = 0;
                        auto f = std::make_shared<AtvFrame>();
                        f->width = Snow::W; f->height = Snow::H; f->fieldRate = 50; f->colour = false; f->untuned = true; f->rgba = sn.img;
                        publishFrame(f);
                    }
                }
            }
        }
    }
    std::vector<float> snowBuf;
    void snowAm(const cf32* x, size_t m) {
        snowBuf.resize(m);
        for (size_t i = 0; i < m; i++) snowBuf[i] = math::mag(x[i]);
        snowFeed(snowBuf.data(), m, fs);
    }

    // An RTL-SDR and other slow radios: what they show of the channel is enough for the picture (2 Msps: 1.5 MHz of it), with the vision carrier
    // in view. Colour and sound come with the width (6 Msps holds a whole system M channel).
    static bool interpolates(double rate, int mod) { return mod == 0 && rate >= atvTuning().minSampleRate - 1 && rate < 9.5e6; }
    void configure(double rate) {
        inRate = rate;
        upOn = interpolates(rate, modulation.load());
        if (upOn) {
            const double wide = rate * std::ceil(9.5e6 / rate);
            if (up.configure(rate, wide)) { up.reset(); rate = wide; } else upOn = false;
        }
        for (AtvCarrierSearch* s : {&search, &searchInv, &searchRaw, &searchRawInv}) s->setBand(upOn ? inRate / 2 : 0);
        fs = rate;
        ready = false;
        active = 0;
        tv = rate >= 7.9e6;
        if (!tv && modulation.load() < 2)
            DIAG(118542, "Analog TV was given an input rate of %.2f Msps, below what it needs (2 Msps for broadcast TV, 16 for FM video), so the analog TV receiver stays off.", rate / 1e6);
        if (!tv) {   // the first block starts NBTV when that is the modulation asked for
            if (!(rate > 0)) return;
            search.configure(rate);
            ready = true;
            resetAll();
            return;
        }
        dcA = (float)(1.0 / (0.0005 * rate));
        search.configure(rate);
        searchInv.configure(rate);
        searchRaw.configure(rate); searchRawInv.configure(rate);
        searchRaw.setCentreExclusion(0); searchRawInv.setCentreExclusion(0);
        front.configure(rate);
        sound.configure(rate);
        a2rx.configure(rate);
        btsc.configure(rate);
        eiaj.configure(btsc.deviationRate());
        nicrx.configure(rate);
        video.configure(front.videoRate(), front.colourCapable());
        videoRateNow = front.videoRate();
        video.setNoiseScale(front.noiseGain() * rate / 5e6);
        video.carrierError = [this](double rad, double trust) { front.carrierError(rad, trust); };
        video.log = [this](const std::string& s) { log(s); };
        video.frameReady = [this](std::shared_ptr<const AtvFrame> f) { publishFrame(std::move(f)); };
        ready = true;
        active = 0;
        resetAll();
        if (modulation.load() == 1) switchModulation(1);
        if (!silent.load() && !audio) { /* opened on the first audio */ }
    }

    // broadcast transmitters send the colour 170 ns early (BT.470), which the decoder puts right; an FPV transmitter does not
    void applyPrm() {
        AtvVideoParams p = prm;
        if (active == 1 && p.chromaDelayNs < 0) p.chromaDelayNs = 0;
        video.setParams(p);
        // a system from before 1950 was chosen (or left): its channel is laid out in its own way, so the search for the carriers starts again
        const int h = atvSysHistoric(p.forceSys) ? p.forceSys : -1;
        if (h != histSys) {
            histSys = h; hist = AtvFormat();
            if (h >= 0) atvMakeFormat(h, kAtvMono, hist);
            for (AtvCarrierSearch* s : {&search, &searchInv, &searchRaw, &searchRawInv}) { s->setSpacing(h >= 0 ? std::fabs(hist.soundSpacingMhz) : 0); s->reset(); }
            if (haveCarrier && active == 0) backToSearch();
        }
    }
    int histSys = -1;                        // the chosen system when it is one from before 1950, and its format
    AtvFormat hist;

    // AM and FM share the picture decoder; it takes the video rate of the radio side in use
    void startNbtv() {
        {
            std::lock_guard<std::mutex> lk(nbtvMu);
            nbtvFmt = nbtvAsk; nbtvDev = nbtvDevAsk;
            nbtvOpts = nbtvOptsAsk;
            nbtvOpts.mod = active == 3 ? kNbtvFm : nbtvOpts.mod == kNbtvFm ? kNbtvAm : nbtvOpts.mod;
            nbtvOpts.devHz = nbtvDev;
            nbtv.decoder().setManual(nbtvManAsk);
        }
        nbtv.configure(fs, nbtvFmt, nbtvOpts);
        nbtv.decoder().frameReady = [this](std::shared_ptr<const AtvFrame> f) { publishFrame(std::move(f)); };
        nbtv.decoder().log = [this](const std::string& s) { log(s); };
        char b[160];
        nbtvSndPicHz = 0; nbtvSndHeard = false;
        snprintf(b, sizeof b, "analog TV: %s from %s, video at %.1f kHz", nbtvFmt.name().c_str(), nbtvModName(nbtvOpts.mod), nbtv.audioRate() / 1e3);
        log(b);
    }

    void switchModulation(int m) {
        if (!ready) return;
        active = m;
        if (m >= 2) startNbtv();
        else if (!tv) { resetAll(); return; }
        else if (m == 1) {
            if (fs < 15.9e6) {
                DIAG(556842, "Analog FM video needs about 17 MHz of bandwidth but the input rate is only %.2f Msps, so the picture will be cut off.", fs / 1e6);
                log("analog TV, FM video: a link is about 17 MHz wide, this input rate is too low (use 20 Msps)");
            }
            fm.configure(fs);
            video.configure(fm.videoRate(), fm.videoRate() >= 9.5e6);
            video.setNoiseScale(1.0);
            video.setFmVideo(true);
            applyPrm();
        } else {
            video.configure(front.videoRate(), front.colourCapable());
            videoRateNow = front.videoRate();
            video.setNoiseScale(front.noiseGain() * fs / 5e6);
            video.setFmVideo(false);
            applyPrm();
        }
        resetAll();
    }

    // System E needs the full input rate for its 10 MHz of video: the vision channel's output rate follows the plan, the decoder follows it
    double videoRateNow = 0;
    void syncVideoRate() {
        if (active != 0 || front.videoRate() == videoRateNow) return;
        videoRateNow = front.videoRate();
        video.configure(front.videoRate(), front.colourCapable());
        video.setFmVideo(false);
        applyPrm();
    }

    // the vestigial sideband that goes with a sound spacing: 1.25 MHz with 6.0 MHz sound (I), 2 MHz with 11.15 (E), 0.75 otherwise
    double vsbFor(double spacing) const { return histSys >= 0 ? hist.vestigialMhz : spacing > 5.8 && spacing < 6.1 ? 1.25 : spacing > 8 ? 2.0 : 0; }

    void resetAll() {
        if (!ready) return;
        if (!tv) {
            search.reset(); search.setMonitor(true);
            mode = kRun;
            if (active >= 2) nbtv.reset();
            std::lock_guard<std::mutex> lk(mu);
            tel = AtvTelemetry();
            tel.seq = ++telSeq;
            latest.reset();
            return;
        }
        search.setMonitor(false);
        searchInv.reset(); searchRaw.reset(); searchRawInv.reset(); inverted = false;
        front.reset();
        front.setPlan(5.5);
        syncVideoRate();
        video.setNoiseScale(front.noiseGain() * fs / 5e6);
        pending.clear();
        video.reset();
        btsc.reset(); eiaj.reset(); sound.reset(); a2rx.reset(); nicrx.reset(); soundSys.clear(); a2Next = a2Until = 0; a2Try = 0;
        mode = kSearch; haveCarrier = false; syncOn = false; rawMode = false;
        front.setSyncDetector(false);
        dc = cf32(0, 0);
        trialAt = lostAt = 0;
        bad.clear();
        if (audio) audio->flush();
        snowReset();
        {
            std::lock_guard<std::mutex> lk(mu);
            tel = AtvTelemetry();
            tel.seq = ++telSeq;
            latest.reset();
        }
        if (active == 1) startFm();
        if (active >= 2) { nbtv.reset(); search.setMonitor(true); mode = kRun; }
    }

    void startFm() {
        fm.reset(); fmAutoEmph = 0;
        fmSndKhz = 0; fmSndRestart(); fmSndNext = 0; fmSndNo.clear();
        fmSyncLow = true; fm.setSyncLow(true);
        search.setMonitor(true);          // the spectrum for the display
        video.setSoundSpacing(0);
        mode = kTrial; trialAt = nIn; lostAt = 0; fmFlipAt = nIn;
    }

    bool isAmSpacing(double s) const { return histSys >= 0 ? hist.amSound : (s > 3.4 && s < 3.6) || s > 8; }

    // The video band follows the sound spacing, except for SECAM chosen on M or N: its subcarriers reach 4.756 MHz, above the 4.5 MHz of
    // their sound carrier (which such a signal cannot have): the band of the 5.5 MHz plan then
    double planSpacing(double spacing) const {
        if (histSys >= 0) return std::fabs(hist.soundSpacingMhz);
        const bool secamNarrow = prm.forceColour == kAtvSecam && (prm.forceSys == kAtvM || prm.forceSys == kAtvN || (prm.forceSys < 0 && spacing > 0 && spacing < 5));
        if (secamNarrow) return 5.5;
        return spacing > 0 ? spacing : 5.5;
    }

    bool isBad(double hz) const {
        for (const auto& b : bad) if (b.until > nIn && std::fabs(hz - b.hz) < 60e3) return true;
        return false;
    }

    // The user tuned the vision carrier itself (channel tables list it, tuners show it): the carrier sits at 0 Hz, where the DC removal of the
    // radio's centre spike takes it away. A search that finds nothing is repeated without DC removal, and only a carrier within 40 kHz of the centre counts.
    bool rawMode = false;
    AtvCarrierSearch searchRaw, searchRawInv;
    void setRaw(bool on) {
        if (on && !rawMode) log("analog TV: the vision carrier is at the centre of the input (tuned to the vision frequency)");
        rawMode = on;
        dc = cf32(0, 0);
    }
    bool trialWeak = false;
    uint64_t afcAt = 0;
    double afcPrev = 0;
    bool afcHave = false;
    int goneN = 0;
    bool haveRef = false;
    double refDb = 0;

    // The carrier follows the strongest line in the spectrum near it: the loop on the sync tips holds it to within a few kilohertz, this brings it
    // back from a jump or a drift that is faster or larger than that. Two checks 0.2 s apart have to agree before it moves.
    void afc() {
        if (nIn - afcAt < (uint64_t)(0.2 * fs) || search.spectra() < 6) return;
        afcAt = nIn;
        double f, prom, lvl;
        const double c = front.carrierHz();
        if (!search.peakNear(c, 150e3, f, prom, lvl)) return;
        // the line is as strong as it was when the carrier was taken, within 12 dB; if not, the signal went somewhere else, or went off
        if (!haveRef) { refDb = lvl; haveRef = true; }
        refDb = std::max(refDb - 0.1, lvl);
        if (prom < 12 || lvl < refDb - 12) {
            afcHave = false;
            if (++goneN >= 4) { goneN = 0; DIAG_DEBUG(214876, "The analog TV vision carrier near %.3f MHz disappeared from the spectrum, so the receiver searches for carriers again.", front.carrierHz() / 1e6); log("analog TV: the vision carrier is gone"); backToSearch(); pending.clear(); }
            return;
        }
        goneN = 0;
        if (prom < 20) { afcHave = false; return; }
        const double d = f - c;
        if (std::fabs(d) < 1.5e3) { afcHave = false; return; }
        if (afcHave && std::fabs(d - afcPrev) < 1.0e3) {
            char b[120];
            snprintf(b, sizeof b, "analog TV: vision carrier moved by %+.1f kHz", d / 1e3);
            log(b);
            front.setCarrier(f);
            afcHave = false;
        } else { afcHave = true; afcPrev = d; }
    }
    void startCarrier(const AtvCarrier& c, bool weak = false) {
        carrier = c; haveCarrier = true; trialWeak = weak;
        front.setPlan(planSpacing(c.spacingMhz), vsbFor(c.spacingMhz));
        syncVideoRate();
        video.setSlicerWidth(weak ? 2.4 : 1.0);
        video.setNoiseScale(front.noiseGain() * fs / 5e6);
        search.setMonitor(true);
        front.setCarrier(c.visionHz);
        front.setDsbAmount((float)std::min(1.0, std::max(0.0, (c.dsbDb + 8.0) / 8.0)));
        front.setSyncDetector(false); syncOn = false;
        video.syncDetectorChanged(false);
        video.reset();
        video.setSoundSpacing(c.spacingMhz);
        video.setMirrored(inverted);
        double own = 5.5;                    // no sound carrier yet: where the chosen system has it
        AtvFormat ff;
        if (prm.forceSys >= 0 && histSys < 0 && atvMakeFormat(prm.forceSys, kAtvMono, ff)) own = std::fabs(ff.soundSpacingMhz);
        soundOff = c.spacingMhz > 0 ? c.soundHz - c.visionHz : own * 1e6;
        soundSystem(c.spacingMhz > 0 ? c.spacingMhz : own);
        sndHeard = sndLookAt = nIn; sndSeen = {}; sndAm = -1;
        // AM sound with 3.5 MHz (A) and 11.15 MHz (E) spacing; with the others once the picture says the modulation is positive (C, L)
        sound.setAm(isAmSpacing(c.spacingMhz));
        mode = kTrial; trialAt = nIn; lostAt = 0; goneN = 0; afcHave = false; haveRef = false;
        char b[200];
        snprintf(b, sizeof b, "analog TV: vision carrier at %+.3f MHz (%.0f dB above its surroundings)%s", c.visionHz / 1e6, c.visionDb, c.spacingMhz > 0 ? ", sound carrier found" : "");
        log(b);
    }

    void soundSystem(double spacing) {
        sound.reset();
        sound.setSystem(spacing < 5 ? 25 : 50, spacing < 5 ? 75 : 50);
    }

    // The sound carrier may come on after the picture, or move (a sender that is put together piece by piece, a programme change): while there is none,
    // it is looked for in the running spectrum. Two looks have to agree.
    void lookForSound() {
        if (sound.present() && carrier.spacingMhz > 0) { sndHeard = nIn; return; }
        if (histSys >= 0 || nIn - sndLookAt < (uint64_t)(0.1 * fs) || search.spectra() < 6) return;
        if (carrier.spacingMhz > 0 && nIn - sndHeard < (uint64_t)(0.5 * fs)) return;
        sndLookAt = nIn;
        const AtvCarrierSearch::Sound s = search.soundOf(front.carrierHz()), was = sndSeen;
        sndSeen = s;
        if (s.spacingMhz <= 4 || s.spacingMhz >= 7 || s.spacingMhz != was.spacingMhz || std::fabs(s.offsetHz - was.offsetHz) > 20e3) return;
        if (s.spacingMhz < 5 && s.promDb < 22) return;                       // the colour of PAL is close by
        const double off = s.spacingMhz * 1e6 + s.offsetHz;
        if (s.spacingMhz == carrier.spacingMhz && std::fabs(off - soundOff) < 20e3) return;
        const bool same = s.spacingMhz == carrier.spacingMhz, playing = sound.present() && std::fabs(off - soundOff) < 20e3;
        carrier.spacingMhz = s.spacingMhz; soundOff = off; sndHeard = nIn;
        if (!playing) soundSystem(s.spacingMhz);
        char b[120];
        snprintf(b, sizeof b, "analog TV: sound carrier found at %+.3f MHz from the vision carrier", off / 1e6);
        log(b);
        if (same) return;
        const double hz = front.carrierHz();
        front.setPlan(planSpacing(s.spacingMhz), vsbFor(s.spacingMhz));      // the picture leaves the sound carrier out from now on
        front.setCarrier(hz);
        video.setNoiseScale(front.noiseGain() * fs / 5e6);
        video.setSoundSpacing(s.spacingMhz);
    }

    void feed(const cf32* x, size_t n) {
        if (!ready) return;
        {
            std::lock_guard<std::mutex> lk(prmMu);
            if (tv && prmDirty.exchange(false)) {
                prm = prmNew; applyPrm();
                if (haveCarrier && active == 0) { front.setPlan(planSpacing(carrier.spacingMhz), vsbFor(carrier.spacingMhz)); syncVideoRate(); }
            }
        }
        // NBTV takes a slow radio's samples as they are
        if (interpolates(inRate, modulation.load()) != upOn) { configure(inRate); prmDirty = true; }
        if (modulation.load() != active) switchModulation(modulation.load());
        else if (active >= 2 && nbtvDirty.exchange(false)) { startNbtv(); resetAll(); }
        // a NaN or infinite sample (a broken file) would stay for good in the DC estimate and the loops: such samples count as silence
        for (size_t k = 0; k < n; k++) {
            if (std::isfinite(x[k].real() + x[k].imag())) continue;
            clean.assign(x, x + n);
            for (cf32& v : clean) if (!std::isfinite(v.real() + v.imag())) v = cf32(0, 0);
            x = clean.data();
            break;
        }
        if (upOn) { upBuf.clear(); up.process(x, n, upBuf); x = upBuf.data(); n = upBuf.size(); }
        size_t i = 0;
        while (i < n) {
            const size_t m = std::min(n - i, AtvFront::kMaxBlock);
            block(x + i, m);
            i += m;
        }
    }

    // the next carrier of the last search that has not failed a trial
    bool nextCandidate() {
        while (!pending.empty()) {
            const AtvCarrier c = pending.front();
            pending.erase(pending.begin());
            if (isBad(c.visionHz) || c.visionDb < 12) continue;
            startCarrier(c);
            return true;
        }
        return false;
    }

    void backToSearch() {
        mode = kSearch; haveCarrier = false; setRaw(false); search.setMonitor(false); sound.reset();
        front.setSyncDetector(false); syncOn = false; video.syncDetectorChanged(false);
    }

    // the radio's centre spike out of the block: the mean of the block moves a slow estimate, once per block. The picture and the sound carrier
    // turn at megahertz, so their mean over a block is nothing; the spike does not turn.
    void removeDc(const cf32* x, size_t m) {
        if (rawMode) { xd.assign(x, x + m); return; }      // a vision carrier at the centre: the DC estimate would take it away (see the search)
        xd.resize(m);
        // the sums in four lanes: a single running sum would make every addition wait for the last
        float sr4[4] = {0, 0, 0, 0}, si4[4] = {0, 0, 0, 0};
        size_t k = 0;
        for (; k + 4 <= m; k += 4) for (size_t l = 0; l < 4; l++) { sr4[l] += x[k + l].real(); si4[l] += x[k + l].imag(); }
        for (; k < m; k++) { sr4[0] += x[k].real(); si4[0] += x[k].imag(); }
        const float sr = (sr4[0] + sr4[1]) + (sr4[2] + sr4[3]), si = (si4[0] + si4[1]) + (si4[2] + si4[3]);
        const float w = std::min(1.f, dcA * (float)m);
        dc += (cf32(sr, si) / (float)m - dc) * w;
        const float dr = dc.real(), di = dc.imag();
        for (size_t q = 0; q < m; q++) xd[q] = cf32(x[q].real() - dr, x[q].imag() - di);
    }

    void fmSndRestart() { fmSndWin.clear(); fmSndLooks = 0; fmSndSpec.clear(); }
    void fmSndSet(int khz) {
        if (khz == fmSndKhz) return;
        fmSndKhz = khz;
        sound.reset();
        if (!khz) return;
        sound.setAm(false); sound.setSystem(50, 50); sound.setCarrier(khz * 1e3);
        char b[96];
        snprintf(b, sizeof b, "analog TV, FM video: sound subcarrier at %.2f MHz", khz / 1e3);
        log(b);
    }
    // Where is the sound subcarrier: anywhere from 4.4 to 9 MHz, a bump of 120 kHz well above what is 200 to 320 kHz to either side of it, in the mean
    // of eight spectra. The one that stands out most is played; when its envelope does not stand still it is no FM carrier and the next one has its turn.
    void fmSndSearch(const std::vector<cf32>& raw) {
        if (fmSndKhz) {
            if (sound.present()) { fmSndHeard = nIn; fmSndSure = true; return; }
            if (nIn - fmSndHeard < (uint64_t)(0.5 * fs)) return;
            fmSndNo.push_back({fmSndKhz, nIn + (uint64_t)(5 * fs)});
            fmSndSet(0); fmSndRestart(); fmSndNext = 0;
        }
        if (nIn < fmSndNext) return;
        for (size_t k = 0; k < raw.size(); k++) {
            fmSndWin.push_back(cf32(raw[k].real() * (float)(0.5 - 0.5 * std::cos(2 * kPi * (double)fmSndWin.size() / kFmSndN)), 0.f));
            if (fmSndWin.size() == (size_t)kFmSndN) break;
        }
        if (fmSndWin.size() < (size_t)kFmSndN) return;
        fmSndFft.forward(fmSndWin.data());
        if (fmSndSpec.empty()) fmSndSpec.assign(kFmSndN / 2, 0.0);
        for (size_t k = 0; k < fmSndSpec.size(); k++) fmSndSpec[k] += std::norm(fmSndWin[k]);
        fmSndWin.clear();
        fmSndNext = nIn + (uint64_t)(0.012 * fs);
        if (++fmSndLooks < 8) return;
        const double bin = fs / kFmSndN;
        const int h = (int)std::lround(60e3 / bin), o0 = (int)std::lround(200e3 / bin), o1 = (int)std::lround(320e3 / bin);
        std::vector<double> sum(fmSndSpec.size() + 1, 0.0);
        for (size_t k = 0; k < fmSndSpec.size(); k++) sum[k + 1] = sum[k] + fmSndSpec[k];
        auto mean = [&](int a, int b) { return (sum[(size_t)b + 1] - sum[(size_t)a]) / (b - a + 1); };
        fmSndNo.erase(std::remove_if(fmSndNo.begin(), fmSndNo.end(), [&](const FmNo& q) { return q.until <= nIn; }), fmSndNo.end());
        // below 4.65 MHz sits the colour of 625 lines; 525 lines have it at 3.58 MHz and their sound at 4.5
        const double lo = video.info().lines == 525 ? 4.45e6 : 4.8e6, hi = std::min(9e6, fs / 2 - 350e3);
        double best = 6, at = 0;                                             // at least 8 dB above both sides
        for (int k = (int)(lo / bin); k < (int)(hi / bin); k++) {
            const double r = mean(k - h, k + h) / std::max(1e-30, std::max(mean(k - o1, k - o0), mean(k + o0, k + o1)));
            if (r <= best) continue;
            bool no = false;
            for (const FmNo& q : fmSndNo) no |= std::fabs(k * bin - q.khz * 1e3) < 100e3;
            if (no) continue;
            const double fl = std::max(mean(k - o1, k - o0), mean(k + o0, k + o1));
            double sw = 0, sk = 0;
            for (int q = k - 2 * h; q <= k + 2 * h; q++) { const double p = std::max(0.0, fmSndSpec[(size_t)q] - 2 * fl); sw += p; sk += p * q; }
            best = r; at = sw > 0 ? sk / sw * bin : k * bin;
        }
        fmSndRestart();
        if (at > 0) { fmSndHeard = nIn; fmSndSure = false; fmSndSet((int)std::lround(at / 1e3)); }
        else fmSndNext = nIn + (uint64_t)(0.25 * fs);
    }
    void fmSound() {
        const int ask = fmSndAsk.load();
        if (ask < 0) fmSndSearch(fm.raw()); else fmSndSet(ask);
        if (!fmSndKhz) return;
        audioBuf.clear(); audioR.clear();
        sound.setGate(sndGate.load()); sound.setPll(sndPll.load());
        sound.process(fm.raw().data(), fm.raw().size(), audioBuf);
        if (ask < 0 && !fmSndSure) return;                 // still finding out whether this is a sound carrier: nothing is played
        soundSys = "FM";
        emitAudio();
    }

    // FM video: no carrier to find; the discriminator is the detector. The polarity (which end of the swing is the sync tip) is tried: when no lines
    // lock within a second and a bit, the other one is.
    void blockFm(const cf32* x, size_t m) {
        removeDc(x, m);
        nIn += m;
        search.feed(xd.data(), m);
        const int em = fmEmph.load();
        const int undo = em == 1 ? 625 : em == 2 ? 525 : em == 3 ? 0 : fmAutoEmph;
        fm.setEmphasis(undo); video.setEmphasisUndone(undo != 0);
        fm.setKeepRaw(fmSndAsk.load() != 0 && mode == kRun);
        const size_t nv = fm.process(xd.data(), m);
        if (!fm.raw().empty()) fmSound();
        else if (fmSndKhz) { fmSndSet(0); fmSndRestart(); fmSndNext = 0; soundSys.clear(); }
        if (nv) {
            // the colour is demodulated from the i and q of the radio side: here the analytic signal of the video
            video.process(fm.v(), fm.i(), fm.q(), nv);
            if (em == 0 && video.preEmphasised() && !fmAutoEmph) { fmAutoEmph = video.info().lines == 525 ? 525 : 625; video.reset(); log("analog TV, FM video: the signal has pre-emphasis, undone"); }
            if (snowOn.load() && mode != kRun) snowFeed(fm.v(), nv, fm.videoRate());
        }
        if (mode == kTrial) {
            if (video.lineLocked()) {
                mode = kRun; lostAt = 0;
                log(std::string("analog TV, FM video: locked, the sync tip is the ") + (fmSyncLow ? "lowest" : "highest") + " frequency");
            } else if (nIn - fmFlipAt > (uint64_t)(1.2 * fs)) {
                DIAG_DEBUG(633221, "No analog FM video lines were found within 1.2 seconds, so the sync tip polarity is flipped and the lock is tried again.");
                fmSyncLow = !fmSyncLow; fm.setSyncLow(fmSyncLow);
                video.reset();
                fmFlipAt = nIn;
                log(std::string("analog TV, FM video: no lines, trying the sync tip at the ") + (fmSyncLow ? "lowest" : "highest") + " frequency");
            }
        } else if (mode == kRun) {
            if (video.lineLocked()) lostAt = 0;
            else { if (!lostAt) lostAt = nIn; if (nIn - lostAt > (uint64_t)(2.0 * fs)) { DIAG_DEBUG(420169, "The analog FM video lost its line lock for more than 2 seconds, so the receiver tries the other sync polarity."); log("analog TV, FM video: signal lost"); mode = kTrial; fmFlipAt = nIn; } }
        }
        if (nIn - lastTelAt >= (uint64_t)(fs * 0.25)) { lastTelAt = nIn; publish(); }
    }

    // The sound carrier: its place follows the picture's width, which a colour picture makes larger (as the sender places it, tx.cpp)
    void nbtvSound(const cf32* x, size_t m) {
        NbtvRadioOpts o; o.mod = nbtvOpts.mod; o.devHz = nbtvOpts.devHz;
        const double pic = nbtvWidthHz(nbtv.format(), o);
        if (nbtvSndDirty.exchange(false) || pic != nbtvSndPicHz) {
            { std::lock_guard<std::mutex> lk(nbtvMu); nbtvSndOpts = nbtvSndAsk; }
            nbtvSndPicHz = pic;
            nbtvSnd.configure(fs, nbtvSndOpts, pic, nbtvOpts.mod);
        }
        nbtvSnd.setPictureCarrier(nbtv.carrierHz());
        audioBuf.clear(); audioR.clear();
        const bool was = nbtvSnd.present();
        nbtvSnd.process(x, m, audioBuf);
        if (nbtvSnd.present() && !was) {
            char b[120];
            snprintf(b, sizeof b, "analog TV: %s sound %+.1f kHz from the picture carrier", nbtvSnd.mod() == kNbtvSoundAm ? "AM" : "FM", nbtvSnd.offsetHz() / 1e3);
            log(b);
        }
        nbtvSndHeard |= nbtvSnd.present();
        if (nbtvSndHeard) emitAudio(); else audioBuf.clear();
    }

    // NBTV: demodulate the carrier at the centre, the picture decoder works on the audio
    void blockNbtv(const cf32* x, size_t m) {
        // no DC removal: the carrier sits at the centre, where the radio's own DC is (a carrier stronger than that spike is needed)
        nIn += m;
        search.feed(x, m);
        nbtv.process(x, m);
        nbtvSound(x, m);
        if (nIn - lastTelAt >= (uint64_t)(fs * 0.25)) { lastTelAt = nIn; publish(); }
    }

    void block(const cf32* x, size_t m) {
    DECT2_STAGE("atv.block");
        if (active >= 2) { blockNbtv(x, m); return; }
        if (!tv) return;
        if (active == 1) { blockFm(x, m); return; }
        removeDc(x, m);
        nIn += m;
        if (mode == kSearch) {
            search.feed(xd.data(), m);
            xc.resize(m);
            for (size_t q = 0; q < m; q++) xc[q] = std::conj(xd[q]);
            searchInv.feed(xc.data(), m);
            searchRaw.feed(x, m);
            for (size_t q = 0; q < m; q++) xc[q] = std::conj(x[q]);
            searchRawInv.feed(xc.data(), m);
            if (search.spectra() >= 24) {
                // the mirrored spectrum wins only clearly (its sound carrier sits on the right side of the vision carrier, its vestigial sideband
                // has the right shape), so a normal signal never turns
                std::vector<AtvCarrier> a = search.candidates(), b = searchInv.candidates();
                const double sa = a.empty() ? -1e9 : a[0].score, sb = b.empty() ? -1e9 : b[0].score;
                const bool inv = sb > sa + 5;
                if (inv != inverted) log(inv ? "analog TV: the spectrum is mirrored (I and Q swapped)" : "analog TV: the spectrum is the right way round");
                inverted = inv;
                pending = inv ? b : a;
                // a "carrier" within 40 kHz of the centre is more likely a line next to a carrier at the centre (the DC removal took it away) than a carrier
                // a vision carrier at the very centre (the user tuned the vision frequency): two more searches on the input as it is, without the
                // DC removal that would take that carrier away; only a carrier near the centre with a sound carrier beside it counts, and it
                // is taken when it is at least as good as the best of the others
                std::vector<AtvCarrier> r1 = searchRaw.candidates(), r2 = searchRawInv.candidates();
                auto centred = [](std::vector<AtvCarrier>& v) {
                    v.erase(std::remove_if(v.begin(), v.end(), [](const AtvCarrier& c) { return std::fabs(c.visionHz) > 40e3 || c.spacingMhz <= 0 || c.visionDb < 12; }), v.end());
                };
                centred(r1); centred(r2);
                const double s1 = r1.empty() ? -1e9 : r1[0].score, s2 = r2.empty() ? -1e9 : r2[0].score, sn = pending.empty() ? -1e9 : pending[0].score;
                if (std::max(s1, s2) > -1e8 && std::max(s1, s2) >= sn) {
                    inverted = s2 > s1;
                    pending = inverted ? r2 : r1;
                    setRaw(true);
                }
                searchInv.reset(); searchRaw.reset(); searchRawInv.reset();
                if (!nextCandidate()) { setRaw(false); search.reset(); }
            }
        } else {
            if (inverted) for (size_t q = 0; q < m; q++) xd[q] = std::conj(xd[q]);
            search.feed(xd.data(), m);          // the spectrum for the display, a few FFTs a second
            runBlock(m);
        }
        if (snowOn.load() && mode != kRun) snowAm(xd.data(), m);
        if (nIn - lastTelAt >= (uint64_t)(fs * 0.25)) { lastTelAt = nIn; publish(); }
    }

    void runBlock(size_t m) {
        afc();
        const size_t nv = front.process(xd.data(), m);
        if (nv) video.process(front.v(), front.i(), front.q(), nv);
        // the detector: synchronous once the carrier loop is locked (and the user did not ask for the envelope)
        const bool want = detMode.load() == 0 && video.wantSyncDetector();
        if (want != syncOn) { if (getenv("ATVDBG")) fprintf(stderr, "ATVDBG t=%.3f sync->%d lineLocked=%d fieldLocked=%d\n", nIn / fs, (int)want, (int)video.lineLocked(), (int)video.fieldLocked()); syncOn = want; front.setSyncDetector(want); video.syncDetectorChanged(want); }
        // sound: AM with the positive-modulation systems. Without a picture the carrier itself tells: AM moves its envelope and keeps its frequency
        {
            if (video.lineLocked()) sndAm = video.positive();
            else if (sound.kind() >= 0) sndAm = sound.kind();
            const bool am = isAmSpacing(carrier.spacingMhz) || sndAm > 0;
            if (am != sound.am()) sound.setAm(am);
        }
        lookForSound();
        sound.setCarrier(front.carrierHz() + soundOff);
        audioBuf.clear(); audioR.clear();
        sound.setGate(sndGate.load());
        sound.setPll(sndPll.load());
        sound.process(xd.data(), m, audioBuf);
        secondSound(m);
        emitAudio();
        // supervision
        if (mode == kTrial) {
            if (video.lineLocked()) { mode = kRun; lostAt = 0; log("analog TV: locked"); }
            else if (nIn - trialAt > (uint64_t)((trialWeak ? 1.6 : 1.0) * fs)) {
                if (!trialWeak) {                                    // the lines may be under the noise: the same carrier again with a wider slicer
                    log("analog TV: no lines found, trying again for a weak signal");
                    startCarrier(carrier, true);
                } else {
                    bad.push_back({carrier.visionHz, nIn + (uint64_t)(6 * fs)});
                    DIAG_DEBUG(722867, "No analog TV lines were found on the carrier at %.3f MHz even with the weak-signal slicer, so this carrier is skipped for 6 seconds.", carrier.visionHz / 1e6);
                    log("analog TV: no picture signal on that carrier");
                    if (!nextCandidate()) backToSearch();
                }
            }
        } else if (mode == kRun) {
            if (video.lineLocked()) lostAt = 0;
            else { if (!lostAt) lostAt = nIn; if (nIn - lostAt > (uint64_t)(2.0 * fs)) { DIAG_DEBUG(130177, "The analog TV picture lost its line lock for more than 2 seconds at %.3f MHz, so the receiver searches for carriers again.", front.carrierHz() / 1e6); log("analog TV: signal lost"); backToSearch(); pending.clear(); } }
        }
    }

    // NICAM-728 and A2 next to the FM sound (atv_sound2.h): when one of them is there and valid its sound replaces the mono FM sound.
    // Each one runs only on the systems that carry it (atv_std.h): BTSC on NTSC-M and on NTSC-N (a 4.5 MHz PAL signal is PAL-N, never BTSC),
    // NICAM-728 on B/G, I, D/K and L, A2 on B/G and D/K. Other systems are not looked at for it.
    // Runs the A2 receiver when it is time to look, or for as long as its pilot is there; every layout of the system gets its turn. True: it ran.
    bool lookForA2(size_t m, const int* kinds, int n, double devKhz, double preUs) {
        if (n != a2Kinds) { a2Kinds = n; a2Try = 0; a2Next = 0; }
        const bool have = a2rx.status().carrier2;
        if (!have && nIn >= a2Until) {
            if (a2Until && a2Try + 1 < n && nIn < a2Next) { a2Try++; a2Until = nIn + (uint64_t)(0.7 * fs); }
            else if (nIn >= a2Next) { a2Try = 0; a2Until = nIn + (uint64_t)((n > 1 ? 0.7 : 1.2) * fs); a2Next = nIn + (uint64_t)(6 * fs); }
        }
        if (!have && nIn >= a2Until) { a2rx.reset(); return false; }
        if (!have) a2rx.setKind(kinds[std::min(a2Try, n - 1)]);
        a2l.clear(); a2r.clear();
        a2rx.process(xd.data(), m, front.carrierHz() + soundOff + sound.trimHz(), devKhz, preUs, a2l, a2r);
        return true;
    }
    // The sound of A2 to the output, when it has any. True: it is A2's now.
    bool takeA2() {
        const A2Status as = a2rx.status();
        if (!as.carrier2) return false;
        if (as.mode == 0) { soundSys = "FM mono (A2 pilot)"; return true; }
        if (as.mode < 1 || a2l.size() != a2r.size()) return false;
        soundSys = as.mode == 1 ? "A2 stereo" : (dualChoice.load() ? "A2 dual, sound B" : "A2 dual, sound A");
        if (as.mode == 2) { const std::vector<float>& c = dualChoice.load() ? a2r : a2l; audioBuf = c; audioR = c; }
        else { audioBuf = a2l; audioR = a2r; }
        return true;
    }

    void secondSound(size_t m) {
    DECT2_STAGE("atv.sound2");
        soundSys = "FM";
        const double sp = carrier.spacingMhz;
        if (sp == 4.5 && sndMode.load() == 0 && !sound.am() && video.lineLocked()) {
            const AtvFormat bf = video.format();
            if (bf.sys != kAtvM && !(bf.sys == kAtvN && bf.colour == kAtvNtsc)) return;
            static const int kKr[] = {a2::kKorea};
            if (bf.sys == kAtvM && lookForA2(m, kKr, 1, 25, 75) && takeA2()) return;
            btl.clear(); btr.clear();
            const bool wantSap = dualChoice.load() != 0;
            btsc.process(xd.data(), m, front.carrierHz() + soundOff + sound.trimHz(), wantSap, btl, btr);
            const BtscStatus bs = btsc.status();
            if (bs.pilot || (wantSap && bs.sap)) {
                soundSys = wantSap && bs.sap ? "BTSC second audio program" : bs.sap ? "BTSC stereo + SAP" : "BTSC stereo";
                audioBuf = btl; audioR = btr;
                return;
            }
            btl.clear(); btr.clear();
            eiaj.process(btsc.deviation().data(), btsc.deviation().size(), wantSap, btl, btr);
            const EiajStatus es = eiaj.status();
            if (es.mode) {
                soundSys = es.mode == 1 ? "EIAJ stereo" : wantSap ? "EIAJ two languages, second" : "EIAJ two languages, first";
                if (!btl.empty()) { audioBuf = btl; audioR = btr; }
            } else if (bs.sap) soundSys = "FM mono + SAP";
            return;
        }
        const bool sysI = sp > 5.9 && sp < 6.1;
        if (sndMode.load() != 0 || !video.lineLocked() || !(sp == 5.5 || sp == 6.5 || sysI)) return;
        const int sys = video.format().sys;
        if (sys != kAtvG && sys != kAtvB && sys != kAtvI && sys != kAtvDK && sys != kAtvL) return;
        const double vis = front.carrierHz();
        // NICAM: its carrier is 5.85 MHz (system I: 6.552 MHz) above the vision carrier
        nl.clear(); nr.clear();
        nicrx.process(xd.data(), m, vis + (sysI ? nicam::kCarrierSpacingIMhz : nicam::kCarrierSpacingMhz) * 1e6, sysI, dualChoice.load(), nl, nr);
        // A2: a second FM carrier 242 kHz above the first, with a pilot. Looked for for a second now and then (the two extra filter chains cost
        // as much as the sound channel itself), and followed for as long as the pilot is there.
        bool a2Active = false;
        if ((sp == 5.5 || sp == 6.5) && !sound.am() && (sys == kAtvG || sys == kAtvB || sys == kAtvDK)) {
            static const int kBg[] = {a2::kStandard}, kDk[] = {a2::kStandard, a2::kDK1, a2::kDK3};
            a2Active = lookForA2(m, sys == kAtvDK ? kDk : kBg, sys == kAtvDK ? 3 : 1, 50, 50);
        }
        if (nicrx.audioValid()) {
            const NicamStatus ns = nicrx.status();
            soundSys = ns.mode == 0 ? "NICAM stereo" : ns.mode == 1 ? (dualChoice.load() ? "NICAM dual mono, channel 2" : "NICAM dual mono, channel 1") : "NICAM mono";
            audioBuf = nl; audioR = nr;
        } else if (a2Active) takeA2();
    }

    void emitAudio() {
        if (audioBuf.empty()) return;
        const size_t n = audioBuf.size();
        const bool stereo = audioR.size() == n;
        const float vol = volume.load();
        {
            std::lock_guard<std::mutex> lk(tapMu);
            if (tap) tap(audioBuf.data(), stereo ? audioR.data() : audioBuf.data(), n);
        }
        if (fs > 0) AtvRecorder::offerAudio(audioBuf.data(), stereo ? audioR.data() : audioBuf.data(), n, (double)nIn / fs);
        if (silent.load()) return;
        if (!audio) {
            audio = std::make_unique<AudioOut>();
            audio->start(48000);
            audio->setStartThreshold(48000 / 5);
        }
        audio->setVolume(vol); audio->setMuted(muted.load());
        inter.resize(n * 2 + 2);
        for (size_t i = 0; i < n; i++) { inter[2 * i] = audioBuf[i]; inter[2 * i + 1] = stereo ? audioR[i] : audioBuf[i]; }
        int frames = (int)n;
        if (audio->playing()) {
            // the radio's clock and the sound card's differ by a few ppm: keep the queue near 0.2 s by adding or removing one frame per block
            const int queued = audio->bufferedFrames();
            if (queued > 14400 && frames > 1) frames--;
            else if (queued < 4800 && frames > 0) { inter[2 * (size_t)frames] = inter[2 * (size_t)frames - 2]; inter[2 * (size_t)frames + 1] = inter[2 * (size_t)frames - 1]; frames++; }
        }
        audio->write(inter.data(), frames);
    }

    void publishNbtv() {
        AtvTelemetry t;
        const NbtvStatus s = nbtv.decoder().status();
        t.system = nbtvFmt.name(); t.colour = s.colour; t.colourSystem = s.colour ? "in-line colour" : "mono"; t.lines = nbtvFmt.lines;
        t.lineHz = s.lineHz; t.lineErrPpm = s.lineErrPpm; t.fieldHz = s.lineHz / nbtvFmt.lines;
        t.syncQuality = s.syncQuality; t.lineCount = s.lines; t.frameCount = s.frames; t.fieldCount = s.frames;
        t.snrDb = s.snrDb; t.lineWave = s.lineWave;
        t.carrierDbfs = nbtv.carrierDbfs();
        if (nbtvOpts.mod != kNbtvFm) { t.bfoLock = nbtv.bfoLock(); t.visionHz = nbtv.carrierHz(); }
        if (nbtvSnd.on()) {
            t.soundPresent = nbtvSnd.present();
            t.soundSystem = !nbtvSnd.fits() ? "outside the capture" : !t.soundPresent ? "" : nbtvSnd.mod() == kNbtvSoundAm ? "AM" : "FM";
            t.soundDevKhz = nbtvSnd.devKhz(); t.soundLevelDb = nbtvSnd.levelDb();
            if (t.soundPresent) { t.soundHz = t.visionHz + nbtvSnd.offsetHz(); t.soundSpacingMhz = nbtvSnd.offsetHz() / 1e6; }
        }
        t.state = s.frameLocked ? 2 : s.lineLocked ? 1 : 0;
        t.dataValid = t.state == 2;
        t.blocksOk = s.frames;
        t.modulation = active;
        t.specLoMhz = -fs / 2e6 * 0.9; t.specHiMhz = fs / 2e6 * 0.9;
        search.display(0, t.specLoMhz, t.specHiMhz, 170, t.specDb);
        std::lock_guard<std::mutex> lk(mu);
        t.seq = ++telSeq;
        tel = std::move(t);
    }

    void publish() {
        if (active >= 2) { publishNbtv(); return; }
        AtvTelemetry t;
        const AtvVideo::Info vi = video.info();
        t.system = vi.system; t.colourSystem = vi.colourSystem; t.lines = vi.lines;
        t.fieldHz = vi.fieldHz;
        t.colour = vi.colour; t.colourKiller = vi.killer;
        t.syncDetector = syncOn;
        t.snrDb = vi.snrDb;
        t.lineHz = vi.lineHz; t.lineErrPpm = vi.lineErrPpm;
        t.syncQuality = vi.syncQuality;
        t.lineCount = vi.lines_; t.fieldCount = vi.fields; t.frameCount = vi.frames; t.fieldNo = vi.fieldNo;
        t.syncDepthPct = vi.syncTip; t.whitePeak = vi.whitePeak; t.burstLevel = vi.burstLevel; t.syncCompressionPct = vi.syncCompressionPct; t.chromaPhaseErrDeg = vi.chromaErrDeg;
        t.blocksOk = vi.fieldsOk; t.blocksBad = vi.fieldsBad;
        t.vitsLines = vi.vitsLines; t.vitsLineNo = vi.vitsLineNo; t.vitsRate = vi.vitsRate;
        t.lineWave = vi.lineWave; t.vbiWave = vi.vbiWave; t.ttxPackets = vi.vbi.ttxPackets; t.ttx = vi.ttx; t.wssText = vi.vbi.wssText; t.captions = vi.vbi.captions;
        t.station = vi.vbi.station; t.vps = vi.vbi.vps; t.timecode = vi.vbi.timecode; t.flags = vi.vbi.flags; t.xds = vi.vbi.xds; t.ghostFound = vi.ghost.found; t.ghostDelayUs = vi.ghost.delayUs; t.ghostDb = vi.ghost.levelDb;
        t.soundSystem = soundSys;
        t.soundPresent = sound.present(); t.soundDevKhz = sound.devKhz(); t.soundLevelDb = sound.levelDb();
        if (haveCarrier) {
            const AtvFormat vf = video.format();
            // the systems added with positive modulation (A, C, E, L, L') and H, K': the channel layout of the system that was found
            const bool newSys = !vi.system.empty() && vf.sys >= kAtvA;
            // a channel that is turned round by nature (A, L') is read in the mirrored spectrum: the carriers are reported where they are
            const bool turned = newSys && vf.mirrored && inverted;
            t.visionHz = turned ? -front.carrierHz() : front.carrierHz();
            t.soundSpacingMhz = turned ? -carrier.spacingMhz : carrier.spacingMhz;
            t.soundHz = carrier.spacingMhz > 0 ? (turned ? -(front.carrierHz() + soundOff + sound.trimHz()) : t.visionHz + soundOff + sound.trimHz()) : 0;
            t.carrierDbfs = vi.carrierLevel > 0 ? (float)(20 * std::log10(vi.carrierLevel)) : -120.f;
            t.carrierToNoiseDb = vi.carrierToNoiseDb;
            // The offset from where the standard puts the carrier in the channel (vision carrier 1.25 MHz above the channel's lower edge: -2.75,
            // -2.25 and -1.75 MHz from the centre of an 8, 7 and 6 MHz channel). The signal cannot say which width the channel has when the
            // sound is at +5.5 MHz (PAL B is 7 MHz, PAL G is 8 MHz, and an 8 MHz channel with the carrier 500 kHz high looks like a 7 MHz one),
            // so that case follows setChannelWidth() and assumes 8 MHz (the tuning table's width) when it is not set. 6.0 and 6.5 MHz
            // only exist in 8 MHz channels, 4.5 MHz and the 525-line systems only in 6 MHz channels.
            static const double kLay[3] = {-2.75e6, -2.25e6, -1.75e6};
            double best = kLay[0];
            if (vi.lines == 525 || carrier.spacingMhz == 4.5) best = kLay[2];
            else if (carrier.spacingMhz == 5.5 || carrier.spacingMhz == 0) {
                const int w = chanWidthMhz.load();
                best = w == 7 ? kLay[1] : w == 6 ? kLay[2] : kLay[0];
            }
            if (newSys) best = atvVisionOffsetHz(vf);
            t.cfoHz = upOn && inRate < 6e6 ? 0 : t.visionHz - best;   // a radio that shows a part of the channel is tuned beside its centre
            search.display(front.carrierHz(), t.specLoMhz, t.specHiMhz, 170, t.specDb);
        }
        t.modulation = active; t.fmSyncLow = fmSyncLow;
        if (active == 1) {   // no carrier: the spectrum of the whole input
            if (fmSndKhz) { t.soundHz = fmSndKhz * 1e3 + sound.trimHz(); t.soundSpacingMhz = fmSndKhz / 1e3; }
            t.specLoMhz = -fs / 2e6 * 0.9; t.specHiMhz = fs / 2e6 * 0.9;
            search.display(0, t.specLoMhz, t.specHiMhz, 170, t.specDb);
        }
        t.state = ((haveCarrier || active == 1) && mode != kSearch) ? (video.fieldLocked() ? 2 : video.lineLocked() ? 1 : 0) : 0;
        t.dataValid = t.state == 2 || (sound.present() && mode == kRun);
        std::lock_guard<std::mutex> lk(mu);
        t.seq = ++telSeq;
        tel = std::move(t);
    }

    void setPrm(const AtvVideoParams& p) { std::lock_guard<std::mutex> lk(prmMu); prmNew = p; prmDirty = true; }
    AtvVideoParams curPrm() { std::lock_guard<std::mutex> lk(prmMu); return prmNew; }
};

AtvReceiver::AtvReceiver() : p_(std::make_unique<Impl>()) {}
AtvReceiver::~AtvReceiver() = default;

void AtvReceiver::configure(double inputRateHz) { p_->configure(inputRateHz); }
bool AtvReceiver::ready() const {
    if (!p_->ready) return false;
    const int m = p_->modulation.load();
    if (m == 0) return p_->inRate >= atvTuning().minSampleRate - 1;
    if (m == 1) return p_->inRate >= kAtvFullRateHz - 1;
    std::lock_guard<std::mutex> lk(p_->nbtvMu);
    NbtvRadioOpts o = p_->nbtvOptsAsk;
    o.mod = m == 3 ? kNbtvFm : o.mod == kNbtvFm ? kNbtvAm : o.mod; o.devHz = p_->nbtvDevAsk;
    return p_->inRate >= nbtvWidthHz(p_->nbtvAsk, o);
}
void AtvReceiver::reset() { p_->resetAll(); }
void AtvReceiver::feed(const cf32* x, size_t n) { p_->feed(x, n); }
bool AtvReceiver::telemetry(AtvTelemetry& out, uint64_t lastSeq) {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (p_->tel.seq <= lastSeq) return false;
    out = p_->tel;
    return true;
}
std::shared_ptr<const AtvFrame> AtvReceiver::frame(uint64_t& lastSeq) {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (!p_->latest || p_->latest->seq <= lastSeq) return nullptr;
    lastSeq = p_->latest->seq;
    return p_->latest;
}
void AtvReceiver::setLogCallback(std::function<void(const std::string&)> cb) { p_->logCb = std::move(cb); }
void AtvReceiver::setVolume(float v) { p_->volume = std::max(0.f, std::min(1.f, v)); }
void AtvReceiver::setMuted(bool m) { p_->muted = m; }
void AtvReceiver::setSilent(bool s) { p_->silent = s; }
void AtvReceiver::setAudioTap(std::function<void(const float*, const float*, size_t)> cb) { std::lock_guard<std::mutex> lk(p_->tapMu); p_->tap = std::move(cb); }
void AtvReceiver::setDeinterlace(int mode) { auto p = p_->curPrm(); p.deinterlace = mode; p_->setPrm(p); }
void AtvReceiver::setNoiseReduction(int mode) { auto p = p_->curPrm(); p.denoise = mode; p_->setPrm(p); }
void AtvReceiver::setStandard(int system, int colour) { auto p = p_->curPrm(); p.forceSys = system; p.forceColour = colour; p_->setPrm(p); }
void AtvReceiver::setBlackSetup(int mode) { auto p = p_->curPrm(); p.setupMode = mode; p_->setPrm(p); }
void AtvReceiver::setChromaDelayNs(double ns) { auto p = p_->curPrm(); p.chromaDelayNs = ns; p_->setPrm(p); }
void AtvReceiver::setColour(bool on) { auto p = p_->curPrm(); p.colourOn = on; p_->setPrm(p); }
void AtvReceiver::setComb3d(bool on) { auto p = p_->curPrm(); p.comb3d = on; p_->setPrm(p); }
void AtvReceiver::setPalPlus(bool on) { auto p = p_->curPrm(); p.palplus = on; p_->setPrm(p); }
void AtvReceiver::setSaturation(float s) { auto p = p_->curPrm(); p.saturation = s; p_->setPrm(p); }
void AtvReceiver::setHue(float d) { auto p = p_->curPrm(); p.hueDeg = d; p_->setPrm(p); }
void AtvReceiver::setShowSnow(bool on) { p_->snowOn = on; }
void AtvReceiver::setSoundSystem(int mode) { p_->sndMode = mode == 1 ? 1 : 0; }
void AtvReceiver::setSoundGate(bool on) { p_->sndGate = on; }
void AtvReceiver::setSoundPll(bool on) { p_->sndPll = on; }
void AtvReceiver::setDualSound(int channel) { p_->dualChoice = channel == 1 ? 1 : 0; }
void AtvReceiver::setDetector(int mode) { p_->detMode = mode; }
uint64_t AtvReceiver::btscRuns() const { return p_->btsc.runs(); }
void AtvReceiver::setModulation(int mode) { p_->modulation = mode >= 0 && mode <= 3 ? mode : 0; }
void AtvReceiver::setFmEmphasis(int mode) { p_->fmEmph = mode >= 1 && mode <= 3 ? mode : 0; }
void AtvReceiver::setFmSound(int khz) { p_->fmSndAsk = khz < 0 ? -1 : khz < 3000 ? 0 : std::min(khz, 10000); }
void AtvReceiver::setNbtv(int lines, double frameHz, double devKhz, bool vertical) {
    NbtvFormat f = lines == 32 && frameHz == 12.5 ? nbtvStandard() : nbtvMechanical(lines, frameHz);
    f.vertical = vertical;
    {
        std::lock_guard<std::mutex> lk(p_->nbtvMu);
        if (p_->rasterSync > 0) f.syncFrac = p_->rasterSync / 100;
        if (p_->rasterBlack > 0) f.blackLevel = p_->rasterBlack / 100;
        if (p_->rasterAspect > 0) f.aspect = p_->rasterAspect;
        p_->nbtvAsk = f; p_->nbtvDevAsk = devKhz > 0 ? devKhz * 1e3 : 5000;
    }
    p_->nbtvDirty = true;
}
void AtvReceiver::setChannelWidth(int mhz) { p_->chanWidthMhz = mhz; }
void AtvReceiver::setRaster(double syncPct, double blackPct, double aspect) {
    NbtvFormat f;
    {
        std::lock_guard<std::mutex> lk(p_->nbtvMu);
        p_->rasterSync = syncPct > 0 ? std::min(30.0, std::max(1.0, syncPct)) : -1;
        p_->rasterBlack = blackPct > 0 ? std::min(60.0, std::max(5.0, blackPct)) : -1;
        p_->rasterAspect = aspect > 0 ? std::min(4.0, std::max(0.25, aspect)) : -1;
        f = p_->nbtvAsk;
    }
    setNbtv(f.lines, f.frameHz, p_->nbtvDevAsk / 1e3, f.vertical);   // the format again, with these
}
void AtvReceiver::setNbtvRadio(const NbtvRadioOpts& o) { { std::lock_guard<std::mutex> lk(p_->nbtvMu); p_->nbtvOptsAsk = o; } p_->nbtvDirty = true; }
void AtvReceiver::setNbtvSound(const NbtvSoundRxOpts& o) { { std::lock_guard<std::mutex> lk(p_->nbtvMu); p_->nbtvSndAsk = o; } p_->nbtvSndDirty = true; }
void AtvReceiver::setNbtvManual(const NbtvManual& m) { { std::lock_guard<std::mutex> lk(p_->nbtvMu); p_->nbtvManAsk = m; } p_->nbtvDirty = true; }

double atvCentreHz(double lowHz, double widthHz, double rateHz) {
    const double centre = lowHz + widthHz / 2;
    if (rateHz <= 0 || rateHz >= (widthHz <= 6.5e6 ? 6.0e6 : 7.3e6)) return centre;
    return lowHz + 1.25e6 - 0.6e6 + 0.46 * rateHz;   // the vision carrier is 1.25 MHz above the lower edge; 0.6 MHz of the vestige stays in view
}

ModeTuning atvTuning() {
    ModeTuning t;
    t.stdMode = 10; t.id = "atv"; t.name = "Analog TV";
    t.minMhz = 45; t.maxMhz = 6000; t.defMhz = 600.0;
    t.sampleRate = 10000000.0; t.basebandHz = 9000000.0; t.bandwidthMhz = 8;
    t.minSampleRate = 2000000.0;   // the picture alone, in black and white; the whole channel from kAtvFullRateHz
    // in system B/G the sound carrier (+2.75 MHz) is the mirror image of the vision carrier (-2.75 MHz) around the channel centre: the pair is
    // not circular, the blind IQ estimate reads it as an imbalance and its correction put the vision carrier's image on the sound (S/N 53 -> 40 dB)
    t.notCircular = true;
    return t;
}

} // namespace dect2
