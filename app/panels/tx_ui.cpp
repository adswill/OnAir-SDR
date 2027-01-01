// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The transmitter: the RX / TX switch at the top left of the interface and the Transmit panel that fills the main area in TX view. What can be sent is the
// table in core/include/dect2/tx/tx.h; the session, the radios' sinks and the rules are in core/src/tx/tx.cpp and the radios' sources.
//
// The transmitter is independent of the receivers: it has its own radio choice and its own state (not an App's), so a receiver goes on receiving while it
// transmits (the owner's example: a HackRF Pro transmits, an RTL-SDR receives and decodes it). A radio is never used by both unless it is genuinely full
// duplex: a radio a receiver holds is refused with a plain sentence (txClaimRadio, device_claims.h), never by silently stopping the receiver.
//
// Rules this file keeps: transmitting never starts by itself (only the big button), is never saved in the settings (only "the notice was read" is; the
// view itself opens as RX), and stops when it is stopped, the radio fails or the program ends. Nothing is limited here: frequency and gain go to the
// driver as typed, and the driver's own refusal is shown as it came.
#include "../app.h"
#include "../ui/view_switch.h"
#include "../ui/view_switch_ui.h"
#include "dect2/net/netgate.h"
#include "dect2/tx/tx_station.h"
#include "dect2/common/diag.h"
#include "dect2/hfdig/hfdig_sstv.h"
#include "dect2/tv/videogen.h"
#include "dect2/general/general_rx.h"
#include <algorithm>
#include <filesystem>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

using namespace dect2;

#include "tx_state.h"
#include "../state/listen_freq.h"
#include "../simtx/simtx_ui.h"
#include "dect2/source/rig_control.h"
#include <ctime>
#include "dect2/hfdig/hfdig_sstv.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

using namespace dect2;

namespace {
// The texts the core gives (the no-generator note, the radios' gain notes) come through tr() above; listed here so the translation files can be checked against the sources
[[maybe_unused]] const char* const kCoreTexts[] = {
    N_("Waveform"),
    N_("MP1 and MP3 are the hybrid FM forms (MP3 adds a third programme); MA1 is hybrid AM, MA3 all-digital AM."),
    N_("MP1 (FM)"),
    N_("MP3 (FM)"),
    N_("MA1 (AM)"),
    N_("MA3 (AM)"),
    N_("The station name the receiver shows (up to 12 characters)."),
    N_("Song title"),
    N_("The title in the first programme's song data."),
    N_("The artist in the first programme's song data."),
    N_("Logo image"),
    N_("A PNG or JPEG of at most 64 KB, sent as the first programme's picture. Empty: the built-in logo."),
    N_("The logo must be a PNG or JPEG file of at most 64 KB: the built-in logo is sent."),
    N_("No HDC encoder is installed: the sound goes out on the analog signal only, the digital programmes are silent."),
    N_("No HDC encoder is installed: MA3 has no analog sound, so nothing is heard."),
    N_("The network name receivers show: plain Latin letters, digits and signs."),
    N_("A text of your own, sent all the time beside the sound. Every language works."),
    N_("DRA+ encoder"),
    N_("Whether the encoder for the digital sound was found, and how to add it."),
    N_("Saved DRA+ file"),
    N_("A .dra file (Save stream on the CDR screen writes one). It is sent as the digital sound over and over, and needs no encoder. Empty: the audio input."),
    N_("Spectrum mode"),
    N_("The first two are digital only. The others put digital blocks on both sides of a normal FM programme, which every FM radio plays."),
    N_("1: digital, 100 kHz"),
    N_("2: digital, 200 kHz"),
    N_("9: digital beside stereo FM"),
    N_("10: digital beside stereo FM, wider"),
    N_("22: digital beside mono FM"),
    N_("23: digital beside mono FM, wider"),
    N_("Transmission mode"),
    N_("How the carriers are spaced. Mode 1 is the usual one."),
    N_("The carriers of the programmes: 64QAM carries three times as much as QPSK and needs a stronger signal."),
    N_("How much of the signal carries the programmes; the rest is error correction. 1/4 is the most robust, 3/4 carries the most."),
    N_("Modulation of the service data"),
    N_("The carriers of the station's name and service list."),
    N_("Time interleaving"),
    N_("Longer interleaving rides through longer fades; the receiver starts later."),
    N_("1 frame (640 ms)"),
    N_("2 frames"),
    N_("4 frames"),
    N_("The normal FM signal between the digital blocks. Off: only the digital blocks are sent."),
    N_("Test tone"),
    N_("The pitch of the test tone."),
    N_("Digital sound: bit rate"),
    N_("Automatic: as much as the signal has room for, up to 128 kbit/s."),
    N_("Digital sound: sampling rate"),
    N_("Automatic: follows the bit rate."),
    N_("Digital sound: channels"),
    N_("Automatic: stereo from 32 kbit/s on."),
    N_("Three letters, for example CHN. Empty: CHN."),
    N_("The number of the station's network."),
    N_("The number of the sound service. The text service has this number plus 2."),
    N_("The country must be three letters, for example CHN: CHN is sent."),
    N_("No DRA+ encoder is installed. The sound goes out on the analog FM signal only, the digital programme has none."),
    N_("No DRA+ encoder is installed. This signal has no analog FM, so no sound is sent. Pick a spectrum mode with FM, or a saved DRA+ file."),
    N_("The network name can only hold plain Latin letters, digits and signs: the others are left out."),
    N_("The text is left out: there is no room for it beside the sound."),
    N_("this mode has no transmit generator"),
    N_("TX VGA 0 to 47 dB; the +14 dB amplifier has its own switch"),
    N_("the AD9361's TX attenuation shown as a gain: -89.75 dB (least power) to 0 dB (most)"),
    N_("the driver's own TX gain scale (known after the radio has been opened once)"),
    N_("Live voice is encoded with Codec 2 (libcodec2)."),
    N_("libcodec2 is not loaded: live encode is off. Destination callsigns still go on the air; voice bits are the known test pattern. A 1 kHz tone, silence or a WAV/MP3 can still be sent as analog NFM."),
    N_("Live voice is encoded with Codec 2 (FreeDV)."),
    N_("libcodec2 is not loaded: live encode is off. A 1 kHz tone, silence or a WAV/MP3 can still be sent."),
    N_("This vocoder cannot encode: OnAir SDR loads mbelib for decode only (AMBE/IMBE). Destination ID / talkgroup / colour code still go on the air; voice bits are the test pattern. A 1 kHz tone, silence or a WAV/MP3 can be sent as analog NFM instead."),
    N_("TETRA ACELP is not encoded here. Colour code and IDs are shown; the downlink test pattern is sent. A 1 kHz tone, silence or a WAV/MP3 can be sent as analog NFM instead."),
};
}

namespace txui {

TxUi& ui() {
    static TxUi u;
    return u;
}

const double kTxBw[4] = {8, 7, 6, 5};

// the engine family of a transmit mode (the inverse of engineStd), for the mode's own synthetic-signal controls
int familyOf(const TxModeSpec& m) {
    switch (m.stdMode) {
    case 0: return 0;
    case 3: return 1;
    case 4: return 2;
    case 5: return 3;
    case 6: return 4;
    case 7: return 5;
    default: return m.stdMode - 2;
    }
}

const TxModeSpec* rxMode(const App& a) { return txModeFor(engineStd(a), a.stdMode == 2 ? 2 : 1); }

void ensureTxMode(App& a, TxUi& s) {
    if (s.family >= 0) return;
    s.family = a.family;
    s.dvbVariant = a.stdMode == 2 ? 2 : 1;
    s.subId[0] = 0;
    int n = 0;
    const SubMode* t = subModes(n);
    if (a.sub >= 1 && a.sub <= n) snprintf(s.subId, sizeof s.subId, "%s", t[a.sub - 1].id);
    const TxModeSpec* m = txModeForList(s.family, s.subId[0] ? s.subId : nullptr, s.dvbVariant);
    if (m) { s.modeId = m->id; s.synth = (rxMode(a) == m) ? txSynthFromRx(*m, a.tune.synth) : SynthConfig(); s.freqMhz = listenMhz(a); }
}

// The generator settings a transmitter takes from the receiver's test signal: all of them for a test-scene generator (its table has scene.options),
// none for a mode whose settings are rows of its table (the receiver's fading, mistuning or noise must never be sent; the table sets the rest)
SynthConfig txSynthFromRx(const TxModeSpec& m, const SynthConfig& rx) {
    TxParamCtx c;
    return txParamFind(txParams(m, c), "scene.options") ? rx : SynthConfig();
}

// the mode chosen for transmitting: its options and frequency start from the receiver's when it is the receiver's own mode
void chooseMode(App& a, TxUi& s, const TxModeSpec& m) {
    if (s.modeId != m.id) { previewDrop(); s.presetName[0] = 0; }
    s.modeId = m.id;
    s.bwIdx = 0;
    const TxModeSpec* rm = rxMode(a);
    s.armed = false;   // a new signal is armed again on purpose
    if (rm && rm == &m) { s.synth = txSynthFromRx(m, a.tune.synth); s.freqMhz = listenMhz(a); }
    else {
        s.synth = SynthConfig();
        const double def = txModeDefaultMhz(m);
        s.freqMhz = def > 0 ? def : listenMhz(a);
    }
}

const ImVec4 kRed(0.90f, 0.12f, 0.12f, 1.f);

std::vector<int> txRadios(const App& a) {
    return txRadioChoices(a.devices);   // one entry per device (a USRP's receive inputs are one radio)
}

// the receiver holding a radio the transmitter wants (0: none, or the radio can do both)
int rxHolder(const DeviceInfo& d) {
    const int h = deviceHolder(d);
    return h != 0 && h != kTxClaimOwner && !d.txFullDuplex ? h : 0;
}

void release(TxUi& s) {
    if (s.claimed) { txReleaseRadio(); s.claimed = false; }
}

void stationFolderLoad() {
    std::string dir = plat::basePrefs().getS("tx.station.folder", "");
    if (dir.empty()) dir = plat::dataDir() + "/Station";
    std::error_code ec;
    std::filesystem::create_directories(std::filesystem::u8path(dir), ec);
    dect2::TxStation::global().setFolder(dir);
}

void loadPayloadPrefs(TxUi& s) {
    if (s.prefsLoaded) return;
    s.prefsLoaded = true;
    stationFolderLoad();
    plat::Prefs& p = plat::basePrefs();
    snprintf(s.callsign, sizeof s.callsign, "%s", p.getS("tx.callsign", "").c_str());
    snprintf(s.grid, sizeof s.grid, "%s", p.getS("tx.grid", "").c_str());
    snprintf(s.text, sizeof s.text, "%s", p.getS("tx.text", "").c_str());
    s.loraHex = p.getS("tx.loraHex", "");
    snprintf(s.meshLong, sizeof s.meshLong, "%s", p.getS("tx.meshLong", "OnAir").c_str());
    snprintf(s.meshShort, sizeof s.meshShort, "%s", p.getS("tx.meshShort", "ONAR").c_str());
    snprintf(s.meshNode, sizeof s.meshNode, "%s", p.getS("tx.meshNode", "").c_str());
    snprintf(s.meshChan, sizeof s.meshChan, "%s", p.getS("tx.meshChan", "LongFast").c_str());
    snprintf(s.meshPsk, sizeof s.meshPsk, "%s", p.getS("tx.meshPsk", "default").c_str());
    snprintf(s.meshPreset, sizeof s.meshPreset, "%s", p.getS("tx.meshPreset", "LongFast").c_str());
    s.meshHop = (int)std::max(0L, std::min(7L, (long)p.getI("tx.meshHop", 3)));
    s.meshCallInMsg = p.getB("tx.meshCallInMsg", false);
    s.meshNodeInfo = p.getB("tx.meshNodeInfo", true);
    s.offsetMhz = p.getD("tx.offsetMhz", 0);
    s.transverterMhz = p.getD("tx.transverterMhz", 0);
    s.dryRun = p.getB("tx.dryRun", false);
    s.loop = p.getB("tx.loop", true);   // with the repeat schedule, which needs an end to repeat after
    s.onceSeconds = std::max(1, std::min(3600, (int)p.getD("tx.onceSeconds", s.onceSeconds)));
    s.destKind = (int)p.getI("tx.destKind", 0);
    if (s.destKind < 0 || s.destKind > 3) s.destKind = 0;   // an older setting (a removed destination) falls back to the radio
    s.netUdp = p.getB("tx.netUdp", true);
    snprintf(s.netHost, sizeof s.netHost, "%s", p.getS("tx.netHost", "127.0.0.1").c_str());
    s.netPort = std::max(1, std::min(65535, (int)p.getI("tx.netPort", kTxNetPort)));
    s.netRateHz = std::max(0.0, p.getD("tx.netRateHz", 0));
    s.simtxRateHz = std::max(0.0, p.getD("tx.simtxRateHz", 0));
    s.netSimtx = p.getB("tx.netSimtx", false);
    s.simtxPort = std::max(1, std::min(65535, (int)p.getI("tx.simtxPort", 7355)));
    s.soundDevice = p.getS("tx.soundDevice", "");
    s.soundRateHz = std::max(8000, std::min(384000, (int)p.getI("tx.soundRateHz", 48000)));
    s.soundMono = p.getB("tx.soundMono", false);
    s.soundLevel = (float)std::max(0.05, std::min(1.0, p.getD("tx.soundLevel", 0.7)));
    snprintf(s.ifPath, sizeof s.ifPath, "%s", p.getS("tx.ifPath", "").c_str());
    s.ifFormat = std::max(0, std::min(kIqFileFormats - 1, (int)p.getI("tx.ifFormat", 0)));
    s.ifRateHz = p.getD("tx.ifRateHz", 48000);
    if (!(s.ifRateHz > 0)) s.ifRateHz = 48000;
    // recent: "id,mhz,gain;id,mhz,gain"
    const std::string rec = p.getS("tx.recent", "");
    size_t pos = 0;
    while (pos < rec.size() && s.recent.size() < 6) {
        size_t e = rec.find(';', pos);
        if (e == std::string::npos) e = rec.size();
        const std::string item = rec.substr(pos, e - pos);
        pos = e + 1;
        const size_t c1 = item.find(','), c2 = item.rfind(',');
        if (c1 == std::string::npos || c2 == c1) continue;
        TxUi::Recent r;
        r.id = item.substr(0, c1);
        r.mhz = atof(item.substr(c1 + 1, c2 - c1 - 1).c_str());
        r.gain = (float)atof(item.substr(c2 + 1).c_str());
        if (txModeById(r.id)) s.recent.push_back(r);
    }
}

void saveRecent(const TxUi& s) {
    std::string o;
    char b[96];
    for (const auto& r : s.recent) { snprintf(b, sizeof b, "%s,%.6f,%.1f", r.id.c_str(), r.mhz, (double)r.gain); if (!o.empty()) o += ';'; o += b; }
    plat::basePrefs().setS("tx.recent", o);
}

// the signal just sent goes to the front of the recent list (one row per signal)
void pushRecent(TxUi& s, const std::string& id, double mhz, float gain) {
    s.recent.erase(std::remove_if(s.recent.begin(), s.recent.end(), [&](const TxUi::Recent& r) { return r.id == id; }), s.recent.end());
    TxUi::Recent r; r.id = id; r.mhz = mhz; r.gain = gain;
    s.recent.insert(s.recent.begin(), r);
    if (s.recent.size() > 6) s.recent.resize(6);
    saveRecent(s);
}

void saveStr(const char* key, const char* v) {
    plat::basePrefs().setS(key, v);
}

TxRequest makeReq(const TxUi& s, const TxModeSpec& mode, bool carrier) {
    TxRequest r;
    r.modeId = mode.id;
    r.synth = s.synth;
    r.bandwidthMhz = kTxBw[s.bwIdx];
    r.loop = s.loop;
    r.onceSeconds = s.onceSeconds;
    r.tune.centerHz = s.freqMhz * 1e6;
    r.tune.offsetHz = s.offsetMhz * 1e6;
    if (s.destKind == 0) txApplyTransverter(r.tune, s.transverterMhz * 1e6);   // only a radio has a transverter behind it
    r.tune.sampleRate = s.autoSampleRate ? 0 : s.sampleRateMsps * 1e6;
    if (s.destKind == 1 && s.ifRateHz > 0) r.tune.sampleRate = s.ifRateHz;   // an IQ file: the rate the user chose
    if (s.destKind == 2 && s.netRateHz > 0) r.tune.sampleRate = s.netRateHz;   // the network: automatic (the signal's own rate) unless chosen
    if (s.destKind == 3) r.tune.sampleRate = s.soundRateHz;                    // a sound card: the card's rate
    if (s.destKind == 2 && s.netSimtx) r.tune.sampleRate = txListenerRate(s.simtxRateHz, txMinRateHz(mode, TxRequest{}, true));   // SimTX has to be told the number; the panel shows the same one
    r.basebandSink = s.destKind != 0;                  // the preview uses these; a session takes them from its sink
    r.anyRate = s.destKind == 2 && s.netSimtx;
    r.tune.gainDb = s.gainDb;
    r.tune.ampOn = s.ampOn;
    r.tune.channel = s.txCh < 0 ? 0 : s.txCh;
    r.callsign = s.callsign;
    r.grid = s.grid;
    r.text = s.text[0] ? std::string(s.text) : s.rdsRt;
    if (std::string(mode.id) == "mesh") {
        r.mesh.longName = s.meshLong; r.mesh.shortName = s.meshShort; r.mesh.nodeId = s.meshNode; r.mesh.channelName = s.meshChan;
        r.mesh.psk = s.meshPsk; r.mesh.preset = s.meshPreset; r.mesh.hopLimit = s.meshHop;
        r.mesh.callsign = s.callsign; r.mesh.callsignInMessage = s.meshCallInMsg; r.mesh.sendNodeInfo = s.meshNodeInfo;
    }
    if (std::string(mode.id) == "dmr") {
        r.opt["dmr.slotSync"] = s.dmrSlotSync ? 1.0 : 0.0;
        r.opt["dmr.aligned"] = s.dmrAligned ? 1.0 : 0.0;
        r.opt["dmr.latencyMs"] = s.dmrLatencyMs;
    }
    if (std::string(mode.id) == "kaal") {
        r.text = r.text.substr(0, 100);
        r.opt["kaal.powerDbm"] = s.kaalPower;
        r.opt["kaal.beacon"] = s.kaalBeacon ? 1.0 : 0.0;
        r.opt["kaal.bitrate"] = s.kaalBitrate;
        r.opt["kaal.frame"] = s.kaalFrame;
        r.opt["kaal.v4profile"] = s.kaalV4Profile;
        r.opt["kaal.v4voice"] = s.kaalV4Voice;
    }
    if (std::string(mode.id) == "kavb") {
        r.opt["kavb.profile"] = s.kavbProfile;
        r.opt["kavb.fec"] = s.kavbFec;
        r.opt["kavb.seconds"] = s.kavbSeconds;
    }
    if (std::string(mode.id) == "kapp") {
        r.opt["kapp.profile"] = s.kappProfile;
        r.opt["kapp.repeat"] = s.kappPasses;
    }
    if (std::string(mode.id) == "kaws") {
        r.opt["kaws.kind"] = s.kawsKind;
        r.opt["kaws.profile"] = s.kawsProfile;
        r.opt["kaws.repeat"] = s.kawsPasses;
        r.opt["kaws.eirp"] = s.kawsEirp;
        r.opt["kaws.align"] = s.kawsAlign ? 1.0 : 0.0;
    }
    if (std::string(mode.id) == "kaft") {
        r.opt["kaft.profile"] = s.kaftProfile;
        r.opt["kaft.width"] = s.kaftWidth;
        r.opt["kaft.repeat"] = s.kaftPasses;
    }
    r.dest = s.dest;
    r.path = s.path;
    r.file = txFileFor(mode.id, s.file, s.paintFile, false).file;   // RF painting has its own
    if (std::string(mode.id) == "kavb") r.file = s.kavbFile;
    if (std::string(mode.id) == "kapp") r.file = s.kappFile;   // their own file fields: the audio or video file of another mode is never sent as data
    if (std::string(mode.id) == "kaft") r.file = s.kaftFile;
    r.name = s.name;
    r.logo = s.logo;
    r.provider = s.provider;
    r.network = s.network;
    r.serviceId = s.serviceId > 0 ? s.serviceId : 1;
    for (int i = 0; i < std::max(1, std::min(4, s.nsvc)); i++) if (s.svc[i][0]) r.services.push_back(s.svc[i]);
    if (r.services.empty() && s.name[0]) r.services.push_back(s.name);
    if (std::string(mode.id) == "dab") { r.services.clear(); for (int i = 0; i < 4; i++) r.services.push_back(s.svc[i]); }   // by position: service i's name, empty for the default
    r.kind = s.kind;
    r.baudIdx = s.baudIdx;
    r.shiftIdx = s.shiftIdx;
    r.variant = s.variant;
    if (std::string(mode.id) == "kait") {   // the profile and the picture file (other formats are converted to a PPM)
        r.variant = s.kaitProfile;
        r.file = kaitPictureFile(s.file);
    }
    r.wpm = s.wpm;
    r.dbm = s.dbm;
    r.function = s.function;
    r.address = s.address;
    r.toneHz = s.toneHz;
    r.lat = s.lat;
    r.lon = s.lon;
    r.reverse = s.reverse;
    r.carrierTune = carrier;
    r.audioSrc = s.audioSrc;
    r.audioDevice = s.audioDevice;
    r.audioMute = s.audioMute;
    r.micGain = s.micGain;
    r.deviationHz = s.deviationHz;
    r.preemphUs = s.preemphUs;
    r.rdsPi = s.rdsPi;
    r.slot = s.slot;
    r.colorCode = s.colorCode;
    r.talkgroup = s.talkgroup;
    r.analogVoice = s.analogVoice;
    r.videoSrc = s.videoSrc;
    r.videoDevice = s.videoDevice;
    for (int i = 0; i < std::max(1, std::min(4, s.nsvc)); i++) {
        DemoTsService p;
        p.name = s.svc[i][0] ? s.svc[i] : (s.name[0] && i == 0 ? s.name : std::string("OnAir SDR ") + std::to_string(i + 1));
        p.picture = i % 3;
        p.enc.res = s.svcRes[i]; p.enc.codec = s.svcCodec[i]; p.enc.videoKbps = s.svcVKbps[i]; p.enc.audioKbps = s.svcAKbps[i];
        if (s.svcSrc[i] == 1) p.file = s.svcFile[i];
        if (s.svcSrc[i] == 2) { p.liveCamera = true; p.camera = s.svcCam[i]; }
        if (s.svcSrc[i] == 3) { p.generator = std::max(1, std::min(dect2::vgen::kMaxInstances, s.svcGen[i])); p.name = s.svc[i]; }   // empty name: the generator's own
        r.mux.push_back(std::move(p));
    }
    paramsApply(s, r);
    // the General receiver and AM broadcast (issue #660): "Same as the receiver" sends the modulation the receiver's demodulator is set to
    if (std::string(mode.id) == "general" && r.o("general.mod", 0) < 0.5) r.synth.modeOpt[0] = std::max(0, std::min(dect2::GenDemodCount - 1, generalApiDemod()));
    controlApply(s, r);   // the radio's filter, gain stages and calibration (tx_control_ui.cpp)
    return r;
}


// Everything needed to press Start is there: a mode, and (unless this is a test) a radio that no receiver holds
bool canStart(App&, TxUi& s, const DeviceInfo* radio, int conflict, const TxModeSpec* mode) {
    (void)s;
    return mode && (noRadio(s) || (radio && conflict == 0));
}

bool startTx(App& a, TxUi& s, const DeviceInfo* radio, const TxModeSpec* mode, bool carrier) {
    s.error.clear();
    s.info.clear();
    const bool toFile = s.destKind == 1;
    const bool toNet = s.destKind == 2, toSound = s.destKind == 3;
    const bool noRf = toFile || toNet || toSound;   // none of these opens or claims a radio
    if (!s.autoSampleRate && !noRf && (!std::isfinite(s.sampleRateMsps) || s.sampleRateMsps <= 0)) {
        s.error = tr("Manual TX sample rate must be greater than zero.");
        return false;
    }
    if (!s.dryRun && !noRf && !plat::basePrefs().getB("txNoticeAccepted", false)) { s.askNotice = true; return false; }
    if (dpdNoticeNeeded(s)) { s.dpd.askNotice = true; return false; }   // what the observation receiver can take, once per receiver   // the radio notice is for a radio, not for a file
    if (s.modeId == "paint") paintUseSaved(s);
    std::string err;
    TxRequest req = makeReq(s, *mode, carrier);
    if (const std::string no = txFileFor(mode->id, s.file, s.paintFile, paintWriteFailed(s.paintFile)).refuse; !no.empty() && !carrier) { s.error = tr(no.c_str()); return false; }
    std::unique_ptr<TxSink> sink;
    TxRateLimits lim;
    if (toFile) {   // an IQ file: no radio, no claim, no map suspension
        IqFileTxConfig fc;
        fc.format = (IqFileFormat)std::max(0, std::min(kIqFileFormats - 1, s.ifFormat));
        fc.centerHz = req.tune.centerHz;
        const bool fileAudio = txModeNeedsAudio(*mode, req) && !carrier && req.audioSrc == 1 && !dect2::txIsSongListSpec(req.file);   // the song list plays on: paced
        fc.paced = !fileAudio && s.loop && !txModeFinite(*mode);   // a WAV file (or a one-pass transmission) is written as fast as it is made; the rest at its own speed
        fc.description = mode->id ? mode->id : "";
        fc.path = iqFilePath(s.ifPath, iqFileBaseName(mode->id ? mode->id : "tx", req.tune.centerHz, req.tune.sampleRate), fc.format);
        s.ifCounters = std::make_shared<IqFileTxCounters>();
        fc.counters = s.ifCounters;
        s.ifPathUsed = fc.path;
        sink = makeIqFileTxSink(fc);
    } else if (toNet || toSound) {   // the network or a sound card: no radio, no claim, no map suspension
        s.sinkCounters = std::make_shared<TxSinkCounters>();
        if (toNet) {
            TxNetConfig nc;
            nc.udp = s.netUdp; nc.host = s.netHost; nc.port = s.netSimtx ? s.simtxPort : s.netPort; nc.toListener = s.netSimtx; nc.modeId = mode->id ? mode->id : ""; nc.counters = s.sinkCounters;
            sink = makeNetTxSink(nc);
        } else {
            TxAudioConfig ac;
            ac.device = s.soundDevice; ac.mono = s.soundMono; ac.level = s.soundLevel; ac.counters = s.sinkCounters;
            sink = makeAudioTxSink(ac);
        }
    } else if (s.dryRun) {   // no radio, no claim, no map suspension: the generator runs at the radio's rate into a paced null sink
        sink = makeNullTxSink();
        if (radio) lim = TxRateLimits{radio->txMinRateHz, radio->txMaxRateHz};
    } else {
        if (!txClaimRadio(*radio, err)) { DIAG(505722, "The transmit radio could not be claimed (%s), so transmitting did not start.", err.c_str()); s.error = err; return false; }
        s.claimed = true;
        sink = makeTxSink(*radio);
        if (!sink) { DIAG(971405, "This radio has no transmit driver in OnAir SDR, so transmitting did not start."); s.error = txUnavailableReason(*radio); if (s.error.empty()) s.error = tr("This radio has no transmit driver in OnAir SDR."); release(s); return false; }
        lim = TxRateLimits{radio->txMinRateHz, radio->txMaxRateHz};
        mapPauseForTransmit(a);   // before the radio is keyed, so this frame cannot post what the receiver hears from it
    }
    if (!dpdPrepare(a, s, radio, *mode, err)) {   // DPD asked for but not possible: the transmission does not start (nothing goes out without it)
        s.error = err;
        if (!toFile && !toNet && !toSound && !s.dryRun) { release(s); }
        return false;
    }
    txIqStreamSetConfig(txIqStreamFromPrefs());
    txExternalPtt(a, s, true);   // the amplifier / sequencer first, then the radio's RF
    if (s.session.start(std::move(sink), req, lim, err)) {
        s.sessionOut = toNet ? (s.netSimtx ? tr("Sending to SimTX") : s.netUdp ? tr("Sending to RX (UDP)") : tr("Sending to RX (TCP)")) : toSound ? tr("Playing on the sound card") : "";
        s.radioName = toNet ? std::string("network ") + (s.netSimtx ? "SimTX " : s.netUdp ? "UDP " : "TCP ") + s.netHost + ":" + std::to_string(s.netSimtx ? s.simtxPort : s.netPort) : toSound ? std::string("sound card ") + (s.soundDevice.empty() ? "(default)" : s.soundDevice) : toFile ? std::string("IQ file ") + s.ifPathUsed : s.dryRun ? std::string(tr("test (no RF)")) : radio->name;
        s.modeName = mode->name; s.freqSent = req.tune.centerHz;
        s.fileNote = s.session.stats().fileNote;
        s.carrierOnly = carrier;
        s.sessionDry = s.dryRun || noRf;
        s.sessionFile = toFile;
        s.startedAt = ImGui::GetTime();
        s.appliedMhz = s.freqMhz; s.appliedTransverterMhz = s.transverterMhz; s.appliedGain = s.gainDb;
        s.doneShown = false;
        s.wasRunning = true;
        {   // the TX log entry, finished by txSessionEnded
            s.current = TxUi::Sent();
            const time_t now = time(nullptr);
            struct tm u;
#ifdef _WIN32
            gmtime_s(&u, &now);
#else
            gmtime_r(&now, &u);
#endif
            char tb[16]; strftime(tb, sizeof tb, "%H:%M:%S", &u);
            s.current.utc = tb;
            s.current.mode = carrier ? std::string(tr("Carrier tune")) : std::string(mode->name);
            s.current.mhz = s.freqMhz;
            s.current.rf = !s.dryRun && !noRf;
            std::string what = !req.callsign.empty() ? req.callsign : "";
            if (!req.text.empty()) what += (what.empty() ? "" : ": ") + req.text.substr(0, 40);
            if (what.empty() && !req.file.empty()) what = req.file.substr(req.file.find_last_of("/\\") == std::string::npos ? 0 : req.file.find_last_of("/\\") + 1);
            if (toFile) what += (what.empty() ? "" : ", ") + std::string("into ") + s.ifPathUsed;
            s.current.what = what;
        }
        if (!carrier) pushRecent(s, mode->id, s.freqMhz, s.gainDb);
        a.engine.log(std::string(toNet ? "transmit to the network: " : toSound ? "transmit to the sound card: " : toFile ? "transmit into an IQ file: " : s.dryRun ? "transmit test (no RF): " : "transmit: ") + (carrier ? "carrier tune " : "") + mode->name + " on " + s.radioName + " at " + std::to_string(s.freqMhz) + " MHz");
        return true;
    }
    s.error = tr(err.c_str());
    txExternalPtt(a, s, false);
    if (!s.session.running()) { release(s); if (!s.dryRun && !noRf) mapTransmitAbort(a); }
    return false;
}

// stops whatever is running (a transmission or a test), gives the radio back and says why in the engine log
// the external PTT: keyed just before the radio starts sending, released right after it stopped. Never a block: a rig that does not answer is a note.
void txExternalPtt(App& a, TxUi& s, bool on) {
    if (!on) {
        if (!s.pttKeeper) return;
        std::string err;
        if (!s.pttKeeper->ptt(false, err)) a.engine.log("transmit: the rig's PTT could not be released: " + err);
        else a.engine.log("transmit: rig PTT released");
        s.pttKeeper->disconnect();
        s.pttKeeper.reset();
        return;
    }
    if (!s.pttRigOn || noRadio(s) || s.pttKeeper) return;
    if (s.pttRigIdx < 0 || s.pttRigIdx >= (int)a.hamlibRigs.size()) { s.info = tr("External PTT: the chosen rig is not in the radio list any more; sending without it."); return; }
    const HamlibRig& rig = a.hamlibRigs[(size_t)s.pttRigIdx];
    auto k = std::make_shared<RigKeeper>();
    k->setProfile(rig);
    std::string err;
    if (!k->connect(err) || !k->ptt(true, err)) {
        s.info = std::string(tr("External PTT: the rig could not be keyed; the transmission goes on without it. ")) + hamlibErrorHint(err);
        a.engine.log("transmit: external PTT failed: " + err);
        return;
    }
    s.pttKeeper = k;
    a.engine.log(std::string("transmit: rig PTT keyed (") + rigPttName(rig.pttType) + ")");
}

void stopTx(App& a, TxUi& s, const char* why) {
    const bool was = s.session.running() || s.claimed;
    s.session.stop([&] { txExternalPtt(a, s, false); });   // the amplifier's key goes as soon as the radio is off, before a DPD observation receiver that may be slow to stop
    txExternalPtt(a, s, false);   // a session that had already ended does not call it
    release(s);
    s.radioName.clear(); s.carrierOnly = false; s.carrierHeld = false; s.sessionDry = false; s.sessionFile = false; s.sessionOut.clear(); s.pendingStart = false; s.pendingCarrier = false;
    if (s.schedArmed) a.engine.log("transmit: the schedule is cancelled");
    s.schedArmed = false; s.schedRunning = false;   // Stop also cancels a schedule
    if (was) a.engine.log(std::string("transmit: stopped ") + why);
    if (was) txSessionEnded(s, why);
    s.armed = false;   // after a transmission the next one is armed again on purpose
    s.wasRunning = false;
}

// the chosen transmit radio (the first free one when none is chosen) and the receiver that holds it
const DeviceInfo* bindRadio(App& a, TxUi& s, int& conflict) {
    const std::vector<int> radios = txRadios(a);
    const DeviceInfo* radio = nullptr;
    for (int i : radios) if (deviceClaimKey(a.devices[(size_t)i]) == s.radioKey) radio = &a.devices[(size_t)i];
    if (!radio && s.radioKey.empty()) {
        for (int i : radios) if (!rxHolder(a.devices[(size_t)i])) { radio = &a.devices[(size_t)i]; s.radioKey = deviceClaimKey(*radio); break; }
    }
    conflict = radio ? rxHolder(*radio) : 0;
    return radio;
}

// the one-time notice before the first transmission (a popup: it is the owner's notice, shown once)
void txNoticePopup(TxUi& s) {
    if (s.askNotice) { ImGui::OpenPopup("##txnotice"); s.askNotice = false; }
    ImGui::SetNextWindowSize(ImVec2(480 * gUi, 0), ImGuiCond_Appearing);
    if (ImGui::BeginPopupModal("##txnotice", nullptr, ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoTitleBar)) {
        ImGui::PushTextWrapPos(460 * gUi);
        ImGui::TextColored(pal::heading(), "%s", tr("Before you transmit"));
        ImGui::Spacing();
        ImGui::TextUnformatted(tr("Transmitting needs a licence or permission where you are. You are responsible for what you emit and for not interfering with others "
                                  "(including services that people rely on for safety). Connect an antenna, an attenuator or a dummy load to the radio before you start. "
                                  "OnAir SDR does not limit the frequency or the power: the radio's own limits are the only ones."));
        ImGui::Spacing();
        ImGui::TextUnformatted(tr("You are also responsible for your hardware: overdriving the output, an amplifier left on or a long duty cycle can damage the radio."));
        ImGui::Spacing();
        ImGui::TextUnformatted(tr("One rule: while you transmit, and for 10 minutes after, nothing is uploaded to the OnAir SDR map server, and nothing you transmitted in the last 24 hours (callsign, MMSI, ICAO address) is uploaded. Decoding on your screen goes on."));
        ImGui::PopTextWrapPos();
        ImGui::Spacing();
        if (ImGui::Button(tr("I understand"), ImVec2(-1, 0))) { plat::basePrefs().setB("txNoticeAccepted", true); plat::basePrefs().flush(); ImGui::CloseCurrentPopup(); }
        ImGui::EndPopup();
    }
}

} // namespace txui

using namespace txui;

bool& txViewFlag() { return ui().view; }
bool txActive() { return ui().session.running(); }

void txShutdown() {
    TxUi& s = ui();
    const auto unkey = [&] { std::string err; if (s.pttKeeper) { s.pttKeeper->ptt(false, err); s.pttKeeper->disconnect(); s.pttKeeper.reset(); } };
    s.session.stop(unkey);
    unkey();
    release(s);
}

// every frame (the first call of a frame does the work): a transmission that ended by itself or failed gives its radio back; the on-screen indicator
void txTick(App& a) {
    TxUi& s = ui();
    if (s.tickFrame == ImGui::GetFrameCount()) return;
    s.tickFrame = ImGui::GetFrameCount();
    if (!s.session.running() && (s.claimed || s.sessionDry)) {
        const TxSession::Stats st = s.session.stats();
        if (st.failed && s.error.empty()) s.error = st.error;
        s.session.stop([&] { txExternalPtt(a, s, false); });
        txExternalPtt(a, s, false);   // also with the Transmit screen closed: the rig must not stay keyed
        release(s);
        s.radioName.clear();
        s.carrierOnly = false;
        if (!s.sessionDry) mapTransmitEnded();
        s.sessionDry = false;
        s.sessionFile = false; s.sessionOut.clear();
    }
    scheduleTick(a, s);   // a planned start, or the next one after a scheduled transmission has ended
    if (!s.session.running()) return;
    char b[220];
    const TxSession::Stats st = s.session.stats();
    snprintf(b, sizeof b, "%s   %s   %.6f MHz   %.0f s", s.sessionFile ? "WRITING IQ FILE" : !s.sessionOut.empty() ? s.sessionOut.c_str() : s.sessionDry ? tr("TEST - NO RF") : tr("TRANSMITTING"), s.modeName.c_str(), s.freqSent / 1e6, st.seconds);
    ImDrawList* dl = ImGui::GetForegroundDrawList();
    const ImVec2 ts = ImGui::CalcTextSize(b);
    const float pad = 8 * gUi;
    const float x = (ImGui::GetIO().DisplaySize.x - ts.x) * 0.5f - pad;
    const bool blink = std::fmod(ImGui::GetTime(), 1.2) < 0.8;
    const ImU32 c1 = s.sessionDry ? IM_COL32(60, 120, 170, 245) : IM_COL32(200, 20, 20, 245), c2 = s.sessionDry ? IM_COL32(40, 90, 140, 245) : IM_COL32(140, 10, 10, 245);
    dl->AddRectFilled(ImVec2(x, 4 * gUi), ImVec2(x + ts.x + 2 * pad, 4 * gUi + ts.y + 2 * pad), blink ? c1 : c2, 6 * gUi);
    dl->AddText(ImVec2(x + pad, 4 * gUi + pad), IM_COL32(255, 255, 255, 255), b);
}

// The Receive / Transmit / Ham / Scan switch at the right end of the menu row, with the Real / SimTX switch before it. Switching the
// view starts and stops nothing. Returns the width drawn.
float txViewSwitch(App& a, float rowH) {
    const float x0 = ImGui::GetCursorScreenPos().x;
    simtxSwitch(a, rowH);
    return ImGui::GetCursorScreenPos().x - x0 + drawViewSwitch(ui().session.running(), 0.f, rowH);
}

void txSelectMode(App& a, int family, const char* subId) {
    TxUi& s = ui();
    s.family = family;
    snprintf(s.subId, sizeof s.subId, "%s", subId ? subId : "");
    const TxModeSpec* m = txModeForList(family, subId, s.dvbVariant);
    if (m) chooseMode(a, s, *m);
    else { s.modeId.clear(); s.modeName.clear(); }
}

void txui::txSelectById(App& a, const char* modeId) {
    const TxModeSpec* t = txModeById(modeId ? modeId : "");
    if (!t) return;
    const bool ham = !strcmp(t->id, "hamtv");   // amateur TV has no row of its own in the receiver's list: the row of Analog TV
    const bool paint = !strcmp(t->id, "paint");   // nor has RF painting: the row of the General receiver
    const TxModeSpec* row = ham ? txModeById("atv") : paint ? txModeById("general") : t;
    for (const auto& m : allModes()) {
        if (paint && m.subId && *m.subId) continue;
        if (txModeForList(m.family, m.subId, ui().dvbVariant) == row) { txSelectMode(a, m.family, ham ? "hamtv" : paint ? "paint" : m.subId); break; }
    }
}

bool txModeHighlighted(const ModeDef& m) {
    TxUi& s = ui();
    if (s.family < 0) return false;
    if (m.family != s.family) return false;
    if (!m.subId || !*m.subId) return s.subId[0] == 0;
    return std::string(s.subId) == m.subId;
}


// the dev flags --tx and --txdry <id>: TX view on a signal; the test starts by itself only with --txdry (it sends nothing, no radio is opened)
void txDevOpen(App& a, const char* modeId, bool dryRun) {
    TxUi& s = ui();
    setView(View::Tx);
    if (getenv("DECT2_TXLINK")) s.linkRx = true;   // dev: the transmit frequency follows the receiver
    if (getenv("DECT2_TXADV")) s.advOpen = true;   // dev: the Advanced block starts open
    if (getenv("DECT2_TXPOP")) s.popped = true;   // dev: the panel starts in its own window
    if (!modeId || !*modeId) return;
    const TxModeSpec* t = txModeById(modeId);
    if (!t) return;
    txui::txSelectById(a, t->id);
    if (dryRun) { s.dryRun = true; s.devAutoStart = true; }
}
