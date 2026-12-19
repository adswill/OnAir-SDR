// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DRM receiver telemetry, shared by the receiver and the UI.
#pragma once
#include "dect2/drm/drm_msg.h"
#include "dect2/common/ring.h"
#include "drm_afs.h"
#include <cstdint>
#include <cstdlib>
#include <cstdio>
#include <string>
#include <vector>

namespace dect2 {

// One service of the multiplex (FAC and SDC combined)
struct DrmService {
    int shortId = 0;
    uint32_t id = 0;               // 24 bit service identifier
    bool audio = true;             // false: data service
    std::string label;             // SDC type 1 ("" until received)
    int language = 0;              // FAC code, Table 18
    std::string languageName;      // from the FAC code, or the ISO 639-2 code of SDC type 12 when that came
    std::string country;           // ISO 3166 code of SDC type 12
    int programmeType = 0;         // Table 19 (audio services); for data services the application identifier
    std::string programmeName;
    bool conditionalAccess = false;
    bool audioCa = false, dataCa = false;   // the FAC flags, separately
    bool alarm = false;            // FAC service descriptor 30: this service carries an alarm announcement now
    std::string text;              // the text message of this service (every service with text keeps its own)
    // audio description (SDC type 9)
    int audioCoding = -1;          // 0 AAC, 3 xHE-AAC, -1 not known yet
    bool sbr = false;
    int audioMode = -1;            // 0 mono, 1 parametric stereo, 2 stereo
    int audioRateHz = 0;           // sampling rate of the core coder
    bool textMessage = false;
    int streamId = -1;
    int bitrateBps = 0;            // net rate of the stream that carries the service
    std::string codecText;         // "AAC + SBR + PS, 24 kHz, mono core"
    // data services: the application information of the SDC (type 5); appName is empty until it came
    std::string appName;           // "MOT slide show", "MOT broadcast website", "Journaline" ...
    std::string appMode;           // "packet mode, data units, packet id 1" or "stream mode data, not decoded"
    bool appDecoded = false;       // this receiver decodes the application
};

// SDC type 5 identifies applications before any MSC objects arrive. An audio
// service may share its short id with several packet applications.
struct DrmDataApps {
    bool epg = false, slides = false, journaline = false, website = false, tpeg = false;
    bool any() const { return epg || slides || journaline || website || tpeg; }
};

inline DrmDataApps drmAnnouncedApps(const drm::SdcInfo& sd) {
    DrmDataApps apps;
    for (const auto& stream : sd.packetApps) {
        for (const auto& a : stream) {
            if (!a.present || !a.packet || !a.dataUnit || a.packetLen <= 0) continue;
            switch (a.dabUserApp()) {
                case 0x002: apps.slides = true; break;
                case 0x003: apps.website = true; break;
                case 0x004: apps.tpeg = true; break;
                case 0x007: apps.epg = true; break;
                case 0x44A: apps.journaline = true; break;
                default: break;
            }
        }
    }
    return apps;
}

struct DrmTelemetry {
    drm::SdcExtra sdcExtra;           // schedules, regions, announcements, alternative frequencies, CA, packet FEC (SDC types 2, 3, 4, 6, 7, 14)
    // ---- the part every mode has: the engine copies it into RxTelemetry; keep these members and what they mean
    uint64_t seq = 0;            // grows with every report and never restarts (not even after reset())
    int state = 0;               // 0 searching, 1 partly locked (synchronised, the FAC is read), 2 locked and decoding (SDC and MSC)
    double cfoHz = 0;            // carrier offset: how far the reference frequency (carrier 0) is from the tuned frequency
    float snrDb = 0;             // signal to noise ratio of the cells, from the pilots (MER); 0 while there is no signal
    bool dataValid = false;      // the main service channel decodes (audio super frames come out)
    uint64_t blocksOk = 0, blocksBad = 0;   // audio frames received well and badly since the start (blocks = frames of the audio super frames)

    // ---- this mode's own fields below
    // signal and multiplex (from the FAC and SDC)
    int mode = -1;               // robustness mode 0 A, 1 B, 2 C, 3 D, 4 E; -1 until detected
    char modeName = '-';
    int occupancy = -1;          // spectrum occupancy code (Table 48); -1 until the FAC is read
    float bandwidthKhz = 0;      // nominal channel width
    int longInterleave = -1;     // 1: long (2 s), 0: short (400 ms); -1 unknown
    int mscQam = 0;              // 4, 16 or 64; 0 unknown
    int sdcQam = 0;
    int protA = 0, protB = 0;    // protection levels (SDC type 0)
    int protRateA = 0, protRateB = 0;   // overall code rate in percent (50, 60, 71, ...) of each part
    int numStreams = 0;
    int streamLenA[4] = {}, streamLenB[4] = {};   // bytes per logical frame
    int identity = -1;           // FAC identity of the frame being received (0 first of the super frame)
    int reconfiguration = 0;
    bool hierarchicalUnsupported = false;   // the FAC asks for a mapping this receiver does not decode
    DrmDataApps announcedApps;   // whole multiplex, independent of the playing service
    std::vector<DrmService> services;
    int serviceAudioSelected = -1;   // short id of the service that is played, -1 none
    // time and date (SDC type 8)
    bool timeValid = false;
    int year = 0, month = 0, day = 0, hour = 0, minute = 0;
    bool hasLocalOffset = false;
    int localOffsetHalfHours = 0;
    // measurements
    float levelDbfs = -120;      // level of the signal in the 48 kHz channel (relative to full scale)
    float sroPpm = 0;            // sample rate offset between the transmitter and the radio
    float dopplerHz = 0;         // Doppler spread (rate of change of the channel)
    float delaySpreadMs = 0;     // delay spread of the channel (rms of the impulse response)
    float quality = 0;           // 0 .. 1: share of the audio frames or FAC blocks received well over the last seconds, weighted by the SNR
    float timingMs = 0;          // position of the strongest path relative to the symbol start
    float correlation = 0;       // guard interval correlation (0 .. 1) at the symbol timing: how clean the OFDM structure is
    // counters
    uint64_t facOk = 0, facBad = 0, sdcOk = 0, sdcBad = 0, mscFramesOk = 0, mscFramesBad = 0;   // FAC blocks, SDC blocks, multiplex frames (CRC of the audio super frame header)
    // plots (capped)
    std::vector<float> chanDb;   // |H(k)| in dB over the occupied carriers (decimated to at most 512 points)
    int chanFirstCarrier = 0;    // carrier number of chanDb[0]
    float chanCarrierStep = 1;   // carriers per point
    float chanSpacingHz = 0;     // carrier spacing 1/Tu
    std::vector<float> cirDb;    // impulse response |h(t)|^2 in dB, from the pilots (at most 256 points)
    float cirStartMs = 0, cirStepMs = 0;   // delay of the first point and spacing
    std::vector<float> specDb;   // spectrum of the 48 kHz channel (256 points over -24 .. +24 kHz)
    std::vector<cf32> facConst, sdcConst, mscConst;   // equalised cells of the last FAC, SDC and MSC blocks (at most 1024 each)
    // audio
    int audioState = 0;          // 0 no audio stream, 1 frames received but no decoder for this format, 2 decoding
    std::string audioInfo;       // what is played, or why not
    uint64_t audioSamples = 0;   // 48 kHz samples produced
    double audioConcealedSecs = 0;   // sound made up by the concealment (lost frames, gaps in the signal) since the start, above silence
    double audioMutedSecs = 0;       // made up and faded to silence (losses longer than 220 ms)
    double audioRealSecs = 0;        // decoded sound played
    float audioConcealedPct = 0;     // share of made-up sound (concealed or muted) over the last 10 s
    uint64_t audioConcealEvents = 0; // concealments started
    float audioQueueSecs = 0;        // sound waiting in the playout's queue
    float audioDriftPpm = 0;         // the playout's resampler: how much faster the sound card runs than the radio (ppm)
    int audioUnderruns = 0;          // the sound device ran empty
    bool holding = false;            // the signal is in a fade: the tracker holds its loops (frequency, timing, clock) until it comes back
    uint64_t fades = 0;              // fades the tracker held through
    uint64_t resyncs = 0;            // the tracker found the signal at another timing or frequency and synchronised again at once
    std::string textMessage;     // text message of the audio service
    uint64_t textSegmentsOk = 0, textSegmentsBad = 0;
    std::string status;          // one line: what the receiver is doing
    // signalling read from the FAC and SDC, shown as it came
    bool alarm = false;                 // an alarm is signalled: FAC descriptor 30 on a service, or SDC type 6 switching on the alarm bit
    std::vector<std::string> announcements;   // the announcement types switched on now (SDC type 6), in words
    bool facToggle = false, facEnhancement = false;
    int numServicesCode = -1, numAudioServices = -1, numDataServices = -1;   // FAC number of services code and what it means
    std::vector<std::string> unknownEntities;   // "entity type 10, 6 bytes: 01 02 ..." for the SDC entities this receiver does not interpret
    std::vector<std::string> regionTexts;       // SDC type 7 regions in words
    std::vector<DrmAltFreq> altFreqs;   // other frequencies of this multiplex and the same programme elsewhere (SDC types 3, 4, 11)
};

// Fills the signalling part of the telemetry from the last FAC and SDC (header-only so the tests can call it without a receiver).
inline void drmApplySignalling(DrmTelemetry& t, const drm::FacInfo& f, const drm::SdcInfo& sd) {
    t.facToggle = f.toggle != 0; t.facEnhancement = f.enhancement; t.numServicesCode = f.numServicesCode;
    t.numAudioServices = drm::facAudioServices(f.numServicesCode); t.numDataServices = drm::facDataServices(f.numServicesCode);
    t.alarm = false;
    for (int i = 0; i < (f.modeE ? 2 : 1); i++) if (!f.svc[i].data && f.svc[i].descriptor == 30) t.alarm = true;
    t.announcements.clear();
    for (const auto& a : sd.extra.announcements) {
        if (drm::announcementHasAlarm(a.switching)) t.alarm = true;
        for (const auto& n : drm::announcementNames(a.switching)) {
            bool have = false;
            for (const auto& x : t.announcements) if (x == n) have = true;
            if (!have) t.announcements.push_back(n);
        }
    }
    t.unknownEntities.clear();
    for (const auto& o : sd.extra.others) {
        std::string x = "entity type " + std::to_string(o.type) + ", " + std::to_string(o.bytes.size()) + " bytes";
        if (!o.bytes.empty()) {
            x += ":";
            for (size_t i = 0; i < o.bytes.size() && i < 16; i++) { char h[8]; snprintf(h, sizeof h, " %02X", o.bytes[i]); x += h; }
            if (o.bytes.size() > 16) x += " ...";
        }
        t.unknownEntities.push_back(x);
    }
    t.regionTexts.clear();
    for (const auto& r : sd.extra.regions) {
        char b[160];
        snprintf(b, sizeof b, "area %d: from %d deg %s, %d deg %s, %d deg north and %d deg east", r.id, std::abs(r.latDeg), r.latDeg < 0 ? "south" : "north", std::abs(r.lonDeg), r.lonDeg < 0 ? "west" : "east", r.latExt, r.lonExt);
        t.regionTexts.push_back(b);
    }
}

inline const char* drmServiceKind(const DrmService& s) { return s.audio ? "audio" : "data"; }

// One line for the command line and the log
inline std::string drmSummary(const DrmTelemetry& t) {
    char b[320];
    if (t.mode < 0) { snprintf(b, sizeof b, "DRM: searching  level %.0f dBFS", t.levelDbfs); return b; }
    const char* lab = t.services.empty() ? "" : t.services[0].label.c_str();
    snprintf(b, sizeof b, "DRM: mode %c %.1f kHz  state %d  SNR %.1f dB  CFO %+.1f Hz  FAC %llu/%llu  SDC %llu/%llu  audio ok %llu bad %llu  '%s'",
             t.modeName, t.bandwidthKhz, t.state, t.snrDb, t.cfoHz, (unsigned long long)t.facOk, (unsigned long long)t.facBad, (unsigned long long)t.sdcOk, (unsigned long long)t.sdcBad,
             (unsigned long long)t.blocksOk, (unsigned long long)t.blocksBad, lab);
    return b;
}

} // namespace dect2
