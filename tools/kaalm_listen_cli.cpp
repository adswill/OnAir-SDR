// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// kaalm_listen_cli: hear what the whole KAAL-M chain delivers at a given SNR and profile.
//   WAV -> layered music codec -> Generator (passband) -> HF channel + noise -> KaalmReceiver -> decoded 48 kHz stereo WAV + report.
//   kaalm_listen_cli --in song.wav --profile 2x24 --slot A --snr 12 --channel moderate --seconds 20 --out out.wav
//                    [--layers n] [--ab] [--sweep dir [--snrs 30,25,...]] [--drift-ppm x] [--offset-hz y] [--seed n]
//   kaalm_listen_cli --selftest
// SNR is the band SNR: mean signal power divided by the noise power inside the occupied bandwidth (printed as "bandwidth"), the
// definition of tests/kaalm/hf_channel.h. The report also gives the value converted to the usual 2.5 kHz reference.
// --layers n: the clean reference of --ab / the report's "codec only" rows is decoded with only the first n codec layers. The
// receiver always plays what the channel lets through; the layers it received are listed per superframe.
#include "dect2/kaalm/generator.h"
#include "dect2/kaalm/receiver.h"
#include "../tests/kaalm/hf_channel.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

#if defined(_WIN32)
#include <direct.h>
#else
#include <sys/stat.h>
#endif

using namespace dect2::kaalm;

namespace {

struct Audio { std::vector<float> pcm; int ch = 2; };   // interleaved 48 kHz

uint32_t rd32(const uint8_t* p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }
uint16_t rd16(const uint8_t* p) { return (uint16_t)(p[0] | (p[1] << 8)); }
void wr32(FILE* f, uint32_t v) { for (int i = 0; i < 4; i++) std::fputc((int)(v >> (8 * i)) & 255, f); }
void wr16(FILE* f, uint16_t v) { std::fputc(v & 255, f); std::fputc(v >> 8, f); }

bool writeWav(const std::string& path, const std::vector<float>& d, int ch) {
    FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) return false;
    const uint32_t dataLen = (uint32_t)(d.size() * 2);
    std::fwrite("RIFF", 1, 4, f); wr32(f, 36 + dataLen); std::fwrite("WAVEfmt ", 1, 8, f);
    wr32(f, 16); wr16(f, 1); wr16(f, (uint16_t)ch); wr32(f, 48000); wr32(f, 48000 * ch * 2); wr16(f, (uint16_t)(ch * 2)); wr16(f, 16);
    std::fwrite("data", 1, 4, f); wr32(f, dataLen);
    for (float x : d) wr16(f, (uint16_t)(int16_t)std::lround(std::max(-1.f, std::min(1.f, x)) * 32767));
    std::fclose(f);
    return true;
}

// 16-bit PCM or float32 WAV, mono or stereo, any rate (resampled to 48 kHz).
Audio readWav(const std::string& path) {
    FILE* f = std::fopen(path.c_str(), "rb");
    if (!f) throw std::runtime_error("cannot open " + path);
    std::vector<uint8_t> d;
    uint8_t buf[65536];
    size_t n;
    while ((n = std::fread(buf, 1, sizeof buf, f)) > 0) d.insert(d.end(), buf, buf + n);
    std::fclose(f);
    if (d.size() < 12 || std::memcmp(d.data(), "RIFF", 4) || std::memcmp(&d[8], "WAVE", 4)) throw std::runtime_error("not a WAV file (convert with tools/kaalm_listen.sh): " + path);
    int fmt = 0, ch = 0, bits = 0, rate = 0;
    const uint8_t* data = nullptr;
    size_t dataLen = 0;
    for (size_t p = 12; p + 8 <= d.size();) {
        const size_t len = rd32(&d[p + 4]);
        if (!std::memcmp(&d[p], "fmt ", 4) && p + 24 <= d.size()) { fmt = rd16(&d[p + 8]); ch = rd16(&d[p + 10]); rate = (int)rd32(&d[p + 12]); bits = rd16(&d[p + 22]); }
        else if (!std::memcmp(&d[p], "data", 4)) { data = &d[p + 8]; dataLen = std::min(len, d.size() - p - 8); break; }
        p += 8 + len + (len & 1);
    }
    if (!data || (ch != 1 && ch != 2) || rate < 8000 || !((fmt == 1 && bits == 16) || (fmt == 3 && bits == 32)))
        throw std::runtime_error("unsupported WAV (need 16-bit PCM or float32, mono or stereo): " + path);
    const size_t frames = dataLen / (size_t)(ch * bits / 8);
    Audio a;
    a.ch = ch;
    std::vector<std::vector<double>> rs(ch);
    for (int c = 0; c < ch; c++) {
        std::vector<double> x(frames);
        for (size_t t = 0; t < frames; t++) {
            const uint8_t* s = data + (t * ch + c) * (bits / 8);
            if (bits == 16) x[t] = (int16_t)rd16(s) / 32768.0;
            else { float v; uint32_t u = rd32(s); std::memcpy(&v, &u, 4); x[t] = v; }
        }
        if (rate == 48000) rs[c] = x;
        else { Resampler r(rate, 48000); r.process(x.data(), x.size(), rs[c]); r.flush(rs[c]); }
    }
    a.pcm.resize(rs[0].size() * ch);
    for (size_t t = 0; t < rs[0].size(); t++)
        for (int c = 0; c < ch; c++) a.pcm[t * ch + c] = (float)std::max(-1.0, std::min(1.0, rs[c][t]));
    return a;
}

Audio toChannels(const Audio& a, int ch) {
    if (a.ch == ch) return a;
    Audio o;
    o.ch = ch;
    const size_t n = a.pcm.size() / a.ch;
    o.pcm.resize(n * ch);
    for (size_t i = 0; i < n; i++) {
        if (ch == 1) o.pcm[i] = 0.5f * (a.pcm[i * 2] + a.pcm[i * 2 + 1]);
        else { o.pcm[i * 2] = a.pcm[i]; o.pcm[i * 2 + 1] = a.pcm[i]; }
    }
    return o;
}

std::vector<float> asStereo(const std::vector<float>& x, int ch) {
    if (ch == 2) return x;
    std::vector<float> o(x.size() * 2);
    for (size_t i = 0; i < x.size(); i++) o[2 * i] = o[2 * i + 1] = x[i];
    return o;
}

std::vector<float> applyDrift(const std::vector<float>& x, double ppm) {
    if (ppm == 0) return x;
    const double r = 1.0 + ppm * 1e-6;
    std::vector<float> y((size_t)((double)x.size() / r) - 2);
    for (size_t i = 0; i < y.size(); i++) {
        const double p = (double)i * r;
        const size_t k = (size_t)p;
        const float u = (float)(p - (double)k);
        y[i] = x[k] * (1 - u) + x[k + 1] * u;
    }
    return y;
}

bool profileFromName(const std::string& s, ProfileId& id) {
    if (s == "2x24") id = ProfileId::Layered2x24;
    else if (s == "2x32") id = ProfileId::Strong2x32;
    else if (s == "1x72") id = ProfileId::Stereo1x72;
    else if (s == "1x32") id = ProfileId::Narrow1x32;
    else if (s == "1x16") id = ProfileId::Narrow1x16;
    else return false;
    return true;
}

struct Options {
    std::string in, out, profile = "2x24", channel = "awgn", sweepDir;
    int slot = 0;
    double snr = 20, seconds = 20, driftPpm = 0, offsetHz = 0;
    int layers = 0;   // 0 = all
    bool ab = false;
    uint64_t seed = 1;
    std::vector<double> snrs = {30, 25, 20, 15, 12, 10, 8, 6};
};

// One transmit signal plus everything needed to compare receptions with it.
struct Tx {
    const BroadcastProfile* prof = nullptr;
    int chans = 2;
    std::vector<float> sig;
    double bandHz = 0, sigPower = 0;
    size_t frameSamples = 0;
    int superframes = 0;
    std::vector<float> codecAll;     // codec only, all layers, at the receiver's channel count
    std::vector<float> codecN;       // codec only, first n layers
    int layersUsed = 0;
    double kbpsAll = 0, kbpsN = 0;
    StationMetadata md;
    size_t picBytes = 0;
};

struct Reception {
    bool locked = false;
    double lockSeconds = -1;
    std::vector<float> audio;        // interleaved, rch channels
    int rch = 0;
    KaalmStatus st;
    std::vector<std::string> perSf;  // text per superframe
    int fullSf = 0, baseOnlySf = 0, lostSf = 0;
    double concealedPct = 0;
    bool metaOk = false, picOk = false;
    StationMetadata md;
    size_t pics = 0;
    double snrEst = 0;
};

std::vector<float> codecOnly(const Audio& in, const BroadcastProfile& p, int chans, int groups, int layers) {
    const Config cfg = codecConfigFor(p, chans);
    std::vector<float> pcm = in.pcm;
    pcm.resize((size_t)groups * 1920 * chans, 0.f);
    Encoder enc(cfg);
    auto g = enc.encode(pcm);
    Decoder dec(cfg, (long long)groups * 1920);
    std::vector<float> out;
    for (auto& grp : g) {
        std::vector<Packet> use(grp.begin(), grp.end());
        if (layers > 0) for (size_t k = (size_t)layers; k < use.size(); k++) use[k].clear();
        dec.decodeGroup(use, out);
    }
    dec.finish(out);
    return out;
}

Tx makeTx(const Options& o, const Audio& song, ProfileId id, std::string& err) {
    Tx t;
    t.prof = &profileById(id);
    const BroadcastProfile& p = *t.prof;
    if (o.slot >= p.slots) { err = "profile " + o.profile + " has only " + std::to_string(p.slots) + " slot(s)"; return t; }
    // The codec of narrow profiles may be mono only: try stereo first, fall back to mono.
    t.chans = configValid(codecConfigFor(p, 2)) ? 2 : 1;
    Audio a = toChannels(song, t.chans);
    const size_t maxFrames = (size_t)(o.seconds * 48000);
    if (a.pcm.size() / a.ch > maxFrames) a.pcm.resize(maxFrames * a.ch);
    Generator g;
    g.setProfile(id);
    SlotInput si;
    si.pcm = a.pcm; si.channels = a.ch; si.name = o.slot ? "Listen B" : "Listen A"; si.callsign = "LISTEN";
    g.setSlot(o.slot, si);
    if (p.slots == 2) {   // the other slot carries a quiet low tone so that both slots are active
        SlotInput other;
        other.channels = 1; other.name = "Other"; other.callsign = "OTHER";
        other.pcm.resize(a.pcm.size() / a.ch);
        for (size_t i = 0; i < other.pcm.size(); i++) other.pcm[i] = 0.05f * (float)std::sin(2 * M_PI * 440.0 * (double)i / 48000.0);
        g.setSlot(1 - o.slot, other);
    }
    t.md.stationName = "Listening test"; t.md.callsign = "LISTEN"; t.md.nowPlaying = "KAAL-M listening test"; t.md.bio = "Test signal"; t.md.country = "AE"; t.md.language = "en";
    g.setMetadata(t.md);
    if (p.audioLayers > 0 && p.slots == 2) {   // small test picture (the carousel shares the slot payload)
        Picture pic; pic.id = 1; pic.title = "Test"; pic.linkText = "on-air.dev"; pic.displaySeconds = 8;
        for (int i = 0; i < 600; i++) pic.data.push_back((uint8_t)(i * 31 + 7));
        t.picBytes = pic.data.size();
        g.setPictures({pic});
    }
    t.superframes = g.superframes();
    t.sig = g.render();
    const OfdmConfig oc = ofdmConfigFor(p);
    t.bandHz = OfdmLayout(oc).bandwidthHz();
    t.frameSamples = (size_t)OfdmLayout(oc).frameSamples();
    t.sigPower = (double)oc.outRms * oc.outRms;
    const int groups = t.superframes * p.groupsPerSuperframe();
    const ProfileInfo pi = profileInfo(codecConfigFor(p, t.chans));
    t.layersUsed = (o.layers > 0 && o.layers < pi.numLayers) ? o.layers : pi.numLayers;
    t.kbpsAll = pi.kbitPerSecond(pi.numLayers);
    t.kbpsN = pi.kbitPerSecond(t.layersUsed);
    t.codecAll = codecOnly(a, p, t.chans, groups, 0);
    t.codecN = t.layersUsed == pi.numLayers ? t.codecAll : codecOnly(a, p, t.chans, groups, t.layersUsed);
    return t;
}

Reception receive(const Tx& t, const Options& o, double snrDb, int slot, uint64_t seed) {
    std::vector<float> in(4000, 0.f);
    in.insert(in.end(), t.sig.begin(), t.sig.end());
    in.insert(in.end(), t.frameSamples, 0.f);
    kaalmtest::Watterson w;
    w.cfoHz = o.offsetHz;
    if (o.channel == "moderate") { w.fading = true; w.delayMs = 1.0; w.dopplerHz = 0.5; }
    else if (o.channel == "poor") { w.fading = true; w.delayMs = 2.0; w.dopplerHz = 1.0; }
    kaalmtest::Rng rng(seed);
    const std::vector<float> rxs = applyDrift(kaalmtest::applyChannel(in, w, snrDb, t.bandHz, rng, t.sigPower), o.driftPpm);

    KaalmReceiver rx(t.prof->id);
    rx.selectSlot(slot);
    Reception r;
    uint64_t lastSf = 0;
    const int nl = t.prof->numLevels;
    for (size_t i = 0; i < rxs.size(); i += 4800) {
        rx.feed(rxs.data() + i, std::min<size_t>(4800, rxs.size() - i));
        const KaalmStatus& st = rx.status();
        if (st.locked && r.lockSeconds < 0) r.lockSeconds = (double)(i + 4800) / 48000.0;
        if (st.superframes > lastSf) {
            lastSf = st.superframes;
            const KaalmSlotStatus& s = st.slots[slot];
            char b[160];
            std::string lv;
            for (int l = 0; l < nl; l++) lv += s.levelOk[l] ? 'y' : 'n';
            std::snprintf(b, sizeof b, "  superframe %3llu: control %s, levels ok [%s], audio layers %d of %d",
                          (unsigned long long)lastSf, s.controlOk ? "yes" : "no ", lv.c_str(), s.controlOk ? s.audioLayersOk : 0, t.prof->audioLayers);
            r.perSf.push_back(b);
            if (s.controlOk && s.audioLayersOk >= t.prof->audioLayers) r.fullSf++;
            else if (s.controlOk && s.audioLayersOk >= 1) r.baseOnlySf++;
            else r.lostSf++;
        }
    }
    r.st = rx.status();
    r.locked = r.st.locked || r.lockSeconds >= 0;
    r.rch = std::max(1, rx.audioChannels());
    r.audio = rx.takeAudio();
    r.md = rx.metadata();
    r.pics = rx.pictures().size();
    r.metaOk = r.md.stationName == t.md.stationName && r.md.nowPlaying == t.md.nowPlaying;
    r.picOk = t.picBytes == 0 ? false : r.pics > 0;
    const KaalmSlotStatus& s = r.st.slots[slot];
    const double totalGroups = (double)t.superframes * t.prof->groupsPerSuperframe();
    r.concealedPct = totalGroups > 0 ? 100.0 * (double)s.groupsConcealed / totalGroups : 0;
    r.snrEst = r.st.snrDb;
    return r;
}

// Pearson correlation of reference and output over the best alignment (group steps, +-3 superframes), mono mix, first 6 s.
double bestCorrelation(const std::vector<float>& ref, int rch, const std::vector<float>& out, int och, int* shiftGroups = nullptr) {
    auto mono = [](const std::vector<float>& x, int ch) { std::vector<float> m(x.size() / ch); for (size_t i = 0; i < m.size(); i++) { double s = 0; for (int c = 0; c < ch; c++) s += x[i * ch + c]; m[i] = (float)(s / ch); } return m; };
    const std::vector<float> a = mono(ref, rch), b = mono(out, och);
    const long win = std::min<long>(6 * 48000, (long)b.size() / 2);
    const long start = std::max<long>(48000, ((long)b.size() - win) / 2);
    double best = -1;
    int bs = 0;
    for (int g = -180; g <= 180; g++) {
        const long off = (long)g * 1920;
        double sa = 0, sb = 0, sab = 0, saa = 0, sbb = 0;
        long cnt = 0;
        for (long i = start; i < start + win && i < (long)b.size(); i += 2) {
            const long j = i + off;
            if (j < 0 || j >= (long)a.size()) continue;
            sa += a[j]; sb += b[i]; sab += (double)a[j] * b[i]; saa += (double)a[j] * a[j]; sbb += (double)b[i] * b[i]; cnt++;
        }
        if (cnt < 1000) continue;
        const double cov = sab - sa * sb / cnt, va = saa - sa * sa / cnt, vb = sbb - sb * sb / cnt;
        const double c = (va > 1e-12 && vb > 1e-12) ? cov / std::sqrt(va * vb) : 0;
        if (c > best) { best = c; bs = g; }
    }
    if (shiftGroups) *shiftGroups = bs;
    return best;
}

void report(FILE* f, const Options& o, const Tx& t, const Reception& r, double snr, double corr) {
    const BroadcastProfile& p = *t.prof;
    std::fprintf(f, "profile %s (%s), slot %c, %d slot(s)\n", o.profile.c_str(), p.name, 'A' + o.slot, p.slots);
    std::fprintf(f, "bandwidth %.0f Hz occupied, audio %.1f kbit/s (%d layers), %.1f kbit/s with %d layer(s) in the codec-only reference\n", t.bandHz, t.kbpsAll, p.audioLayers, t.kbpsN, t.layersUsed);
    std::fprintf(f, "channel %s, band SNR %.1f dB (= %.1f dB in 2.5 kHz), offset %.0f Hz, drift %.0f ppm\n", o.channel.c_str(), snr, kaalmtest::snr2500(snr, t.bandHz), o.offsetHz, o.driftPpm);
    if (r.lockSeconds >= 0) std::fprintf(f, "lock after %.2f s (receiver SNR estimate %.1f dB)\n", r.lockSeconds, r.snrEst);
    else std::fprintf(f, "lock: none\n");
    std::fprintf(f, "superframes: %zu seen, %d with all layers, %d with the base layer only, %d lost\n", r.perSf.size(), r.fullSf, r.baseOnlySf, r.lostSf);
    for (const auto& s : r.perSf) std::fprintf(f, "%s\n", s.c_str());
    std::fprintf(f, "concealed audio %.1f %% of the 40 ms groups\n", r.concealedPct);
    const bool dropped = r.baseOnlySf + r.lostSf > 0;
    std::fprintf(f, "upper layers dropped: %s\n", dropped ? "yes" : "no");
    std::fprintf(f, "metadata %s, picture %s\n", r.metaOk ? "received" : "not received", t.picBytes == 0 ? "not sent in this profile" : (r.picOk ? "received" : "not received"));
    if (corr >= -1) std::fprintf(f, "correlation with the clean codec output %.3f\n", corr);
}

double runOne(const Options& o, const Tx& t, double snr, const std::string& wavPath, FILE* rep, Reception* keep = nullptr) {
    Reception r = receive(t, o, snr, o.slot, o.seed);
    int sh = 0;
    double corr = -2;
    if (!r.audio.empty()) corr = bestCorrelation(t.codecAll, t.chans, r.audio, r.rch, &sh);
    if (!wavPath.empty()) {
        if (!writeWav(wavPath, asStereo(r.audio, r.rch), 2)) std::fprintf(stderr, "cannot write %s\n", wavPath.c_str());
    }
    report(rep, o, t, r, snr, corr);
    if (keep) *keep = r;
    return corr;
}

std::vector<double> parseList(const std::string& v) {
    std::vector<double> o;
    size_t p = 0;
    while (p < v.size()) { size_t q = v.find(',', p); if (q == std::string::npos) q = v.size(); o.push_back(std::atof(v.substr(p, q - p).c_str())); p = q + 1; }
    return o;
}

void makeDir(const std::string& d) {
#if defined(_WIN32)
    _mkdir(d.c_str());
#else
    mkdir(d.c_str(), 0755);
#endif
}

std::string snrName(double s) { char b[32]; std::snprintf(b, sizeof b, "snr_%02.0fdB.wav", s); return b; }

int runTool(const Options& o) {
    ProfileId id;
    if (!profileFromName(o.profile, id)) { std::fprintf(stderr, "unknown profile %s (2x24, 2x32, 1x72, 1x32, 1x16)\n", o.profile.c_str()); return 2; }
    Audio song;
    try { song = readWav(o.in); } catch (const std::exception& e) { std::fprintf(stderr, "%s\n", e.what()); return 2; }
    std::string err;
    Tx t;
    try { t = makeTx(o, song, id, err); } catch (const std::exception& e) { std::fprintf(stderr, "%s\n", e.what()); return 2; }
    if (!err.empty()) { std::fprintf(stderr, "%s\n", err.c_str()); return 2; }
    std::printf("transmit: %d superframes of %.1f s, occupied bandwidth %.0f Hz\n", t.superframes, t.prof->superframeSeconds(), t.bandHz);

    if (!o.sweepDir.empty()) {
        makeDir(o.sweepDir);
        if (!writeWav(o.sweepDir + "/clean_codec.wav", t.codecN.empty() ? t.codecAll : asStereo(t.codecN, t.chans), 2)) { std::fprintf(stderr, "cannot write into %s\n", o.sweepDir.c_str()); return 2; }
        FILE* rf = std::fopen((o.sweepDir + "/README.md").c_str(), "w");
        if (!rf) return 2;
        std::fprintf(rf, "# KAAL-M listening sweep\n\nProfile %s, slot %c, channel %s, %.0f Hz occupied bandwidth. `clean_codec.wav` is the codec output without any radio link;\n"
                         "each `snr_NNdB.wav` is the same music after the whole chain at that band SNR (noise power measured inside the occupied bandwidth;\n"
                         "add %.1f dB for the 2.5 kHz reference).\n\nWhat to expect: at high SNR the files match the clean codec output; as the SNR falls the upper audio layers are\n"
                         "dropped first (the sound gets duller and narrower, stereo collapses toward mono), then groups without the base layer are concealed\n"
                         "(short repeats and gaps); below the base layer threshold there is no lock and the file is empty or silent.\n\n"
                         "| SNR dB | locked | all layers | base only | lost | concealed %% | correlation |\n|---|---|---|---|---|---|---|\n",
                     o.profile.c_str(), 'A' + o.slot, o.channel.c_str(), t.bandHz, 10 * std::log10(t.bandHz / 2500.0));
        for (double s : o.snrs) {
            const std::string path = o.sweepDir + "/" + snrName(s);
            FILE* txt = std::fopen((path.substr(0, path.size() - 4) + ".txt").c_str(), "w");
            Reception r;
            const double c = runOne(o, t, s, path, txt ? txt : stdout, &r);
            if (txt) std::fclose(txt);
            std::fprintf(rf, "| %.0f | %s | %d | %d | %d | %.1f | %.3f |\n", s, r.locked ? "yes" : "no", r.fullSf, r.baseOnlySf, r.lostSf, r.concealedPct, c > -2 ? c : 0.0);
            std::printf("snr %5.1f dB: locked %d, full %d, base only %d, lost %d, correlation %.3f\n", s, r.locked, r.fullSf, r.baseOnlySf, r.lostSf, c);
        }
        std::fclose(rf);
        std::printf("sweep written to %s\n", o.sweepDir.c_str());
        return 0;
    }
    if (o.out.empty()) { std::fprintf(stderr, "need --out out.wav (or --sweep dir)\n"); return 2; }
    runOne(o, t, o.snr, o.out, stdout);
    if (o.ab) {
        std::string clean = o.out;
        const size_t dot = clean.rfind(".wav");
        clean = (dot == std::string::npos ? clean : clean.substr(0, dot)) + "_clean.wav";
        writeWav(clean, asStereo(t.codecN, t.chans), 2);
        std::printf("A/B: %s (clean codec output, %d layer(s)) vs %s (over the air)\n", clean.c_str(), t.layersUsed, o.out.c_str());
    }
    return 0;
}

// Synthetic sine + noise WAV through the whole tool path: high SNR must correlate with the codec reference, low SNR must not
// crash and must report dropped upper layers.
int selfTest() {
    int fail = 0;
    const std::string wav = "kaalm_listen_selftest.wav";
    {
        const size_t n = 48000 * 10;
        std::vector<float> x(n * 2);
        kaalmtest::Rng rng(5);
        double lp = 0;
        for (size_t i = 0; i < n; i++) {
            const double t = i / 48000.0;
            lp = 0.9 * lp + 0.1 * rng.gauss();
            const double env = 0.5 + 0.5 * std::sin(2 * M_PI * 3 * t);
            const double v = 0.22 * std::sin(2 * M_PI * 330 * t) + 0.12 * std::sin(2 * M_PI * 663 * t) * env + 0.08 * std::sin(2 * M_PI * 1660 * t) + 0.12 * lp * (0.3 + 0.7 * env);
            x[i * 2] = (float)v; x[i * 2 + 1] = (float)(0.8 * v);
        }
        if (!writeWav(wav, x, 2)) { std::printf("FAIL cannot write %s\n", wav.c_str()); return 1; }
    }
    Options o;
    o.in = wav; o.seconds = 10;
    ProfileId id;
    profileFromName(o.profile, id);
    std::string err;
    Tx t = makeTx(o, readWav(wav), id, err);
    if (!err.empty()) { std::printf("FAIL %s\n", err.c_str()); return 1; }
    Reception hi, lo;
    FILE* nul = std::fopen("/dev/null", "w");
    FILE* rep = nul ? nul : stdout;
    const double c = runOne(o, t, 30, "", rep, &hi);
    std::printf("high SNR (30 dB): correlation %.3f, full %d, base only %d, lost %d\n", c, hi.fullSf, hi.baseOnlySf, hi.lostSf);
    if (!(c > 0.9)) { std::printf("FAIL correlation %.3f <= 0.9\n", c); fail++; }
    const double cl = runOne(o, t, 15, "", rep, &lo);
    std::printf("low SNR (15 dB): correlation %.3f, full %d, base only %d, lost %d, concealed %.1f %%\n", cl, lo.fullSf, lo.baseOnlySf, lo.lostSf, lo.concealedPct);
    if (!(lo.baseOnlySf + lo.lostSf > 0)) { std::printf("FAIL low SNR did not drop upper layers\n"); fail++; }
    if (!(lo.fullSf < hi.fullSf)) { std::printf("FAIL low SNR kept as many full superframes as high SNR\n"); fail++; }
    if (nul) std::fclose(nul);
    std::remove(wav.c_str());
    std::printf(fail ? "kaalm_listen selftest FAILED\n" : "kaalm_listen selftest ok\n");
    return fail ? 1 : 0;
}

}  // namespace

int main(int argc, char** argv) {
    Options o;
    for (int i = 1; i < argc; i++) {
        const std::string a = argv[i];
        auto val = [&]() -> std::string { if (i + 1 >= argc) { std::fprintf(stderr, "missing value for %s\n", a.c_str()); std::exit(2); } return argv[++i]; };
        if (a == "--selftest") return selfTest();
        else if (a == "--in") o.in = val();
        else if (a == "--out") o.out = val();
        else if (a == "--profile") o.profile = val();
        else if (a == "--slot") { const std::string s = val(); o.slot = (s == "B" || s == "b" || s == "1") ? 1 : 0; }
        else if (a == "--snr") o.snr = std::atof(val().c_str());
        else if (a == "--channel") o.channel = val();
        else if (a == "--seconds") o.seconds = std::atof(val().c_str());
        else if (a == "--layers") o.layers = std::atoi(val().c_str());
        else if (a == "--drift-ppm") o.driftPpm = std::atof(val().c_str());
        else if (a == "--offset-hz") o.offsetHz = std::atof(val().c_str());
        else if (a == "--sweep") o.sweepDir = val();
        else if (a == "--snrs") o.snrs = parseList(val());
        else if (a == "--seed") o.seed = (uint64_t)std::strtoull(val().c_str(), nullptr, 10);
        else if (a == "--ab") o.ab = true;
        else { std::fprintf(stderr, "unknown argument %s\n", a.c_str()); return 2; }
    }
    if (o.channel != "awgn" && o.channel != "moderate" && o.channel != "poor") { std::fprintf(stderr, "channel must be awgn, moderate or poor\n"); return 2; }
    if (o.in.empty()) {
        std::fprintf(stderr, "usage: kaalm_listen_cli --in song.wav --profile 2x24 --slot A --snr 12 --channel moderate --seconds 20 --out out.wav [--ab] [--layers n]\n"
                             "       kaalm_listen_cli --in song.wav --sweep dir [--snrs 30,25,20,15,12,10,8,6]\n       kaalm_listen_cli --selftest\n");
        return 2;
    }
    return runTool(o);
}
