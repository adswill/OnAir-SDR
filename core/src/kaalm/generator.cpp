// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/kaalm/generator.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <future>
#include <stdexcept>

namespace dect2::kaalm {

struct Generator::SlotState {
    int channels = 2;
    std::vector<std::vector<Packet>> groups;   // all groups of the whole broadcast
    std::shared_ptr<MultilevelMapper> mapper;
    SlotBudget budget;
    SlotPayloadLayout layout;
};

Generator::Generator() : p_(profileById(ProfileId::Layered2x24)), in_(2) {}

void Generator::setProfile(ProfileId id) {
    const BroadcastProfile& np = profileById(id);
    requireAvailable(np);
    p_ = np;
    in_.resize(p_.slots);
    st_.clear();
}

void Generator::setSlot(int i, const SlotInput& in) {
    if (i < 0 || i >= p_.slots) throw std::out_of_range("kaalm: slot index");
    if (in.channels != 1 && in.channels != 2) throw std::invalid_argument("kaalm: channels");
    in_[i] = in;
    if (p_.autoLayers && in.channels == 2) {   // the narrow audio ladder is mono: send the mid signal
        in_[i].channels = 1;
        in_[i].pcm.resize(in.pcm.size() / 2);
        for (size_t t = 0; t < in_[i].pcm.size(); t++) in_[i].pcm[t] = 0.5f * (in.pcm[2 * t] + in.pcm[2 * t + 1]);
    }
    st_.clear();
}

namespace {
uint32_t rd32(const uint8_t* d) { return d[0] | d[1] << 8 | d[2] << 16 | (uint32_t)d[3] << 24; }
uint16_t rd16(const uint8_t* d) { return (uint16_t)(d[0] | d[1] << 8); }
}  // namespace

void Generator::setSlotFromWav(int i, const std::string& path, const std::string& name, const std::string& callsign) {
    FILE* f = std::fopen(path.c_str(), "rb");
    if (!f) throw std::runtime_error("cannot open " + path);
    std::vector<uint8_t> d;
    uint8_t buf[65536];
    size_t n;
    while ((n = std::fread(buf, 1, sizeof buf, f)) > 0) d.insert(d.end(), buf, buf + n);
    std::fclose(f);
    if (d.size() < 12 || std::memcmp(d.data(), "RIFF", 4) || std::memcmp(&d[8], "WAVE", 4)) throw std::runtime_error("not a WAV file: " + path);
    int fmt = 0, ch = 0, bits = 0, rate = 0;
    const uint8_t* data = nullptr;
    size_t dataLen = 0;
    for (size_t p = 12; p + 8 <= d.size();) {
        const size_t len = rd32(&d[p + 4]);
        if (!std::memcmp(&d[p], "fmt ", 4) && p + 8 + 16 <= d.size()) {
            fmt = rd16(&d[p + 8]); ch = rd16(&d[p + 10]); rate = (int)rd32(&d[p + 12]); bits = rd16(&d[p + 22]);
        } else if (!std::memcmp(&d[p], "data", 4)) {
            data = &d[p + 8];
            dataLen = std::min(len, d.size() - p - 8);
            break;
        }
        p += 8 + len + (len & 1);
    }
    if (!data || (ch != 1 && ch != 2) || rate < 8000 || !((fmt == 1 && bits == 16) || (fmt == 3 && bits == 32)))
        throw std::runtime_error("unsupported WAV (need 16-bit PCM or float32, mono or stereo): " + path);
    const size_t frames = dataLen / (size_t)(ch * bits / 8);
    std::vector<std::vector<double>> chan(ch, std::vector<double>(frames));
    for (size_t t = 0; t < frames; t++)
        for (int c = 0; c < ch; c++) {
            const uint8_t* s = data + (t * ch + c) * (bits / 8);
            if (bits == 16) chan[c][t] = (int16_t)rd16(s) / 32768.0;
            else { float v; uint32_t u = rd32(s); std::memcpy(&v, &u, 4); chan[c][t] = v; }
        }
    SlotInput in;
    in.channels = ch;
    in.name = name;
    in.callsign = callsign;
    std::vector<std::vector<double>> rs(ch);
    for (int c = 0; c < ch; c++) {
        if (rate == 48000) rs[c] = chan[c];
        else { Resampler r(rate, 48000); r.process(chan[c].data(), chan[c].size(), rs[c]); r.flush(rs[c]); }
    }
    in.pcm.resize(rs[0].size() * ch);
    for (size_t t = 0; t < rs[0].size(); t++)
        for (int c = 0; c < ch; c++) in.pcm[t * ch + c] = (float)std::max(-1.0, std::min(1.0, rs[c][t]));
    setSlot(i, in);
}

int Generator::superframes() {
    const double sfFrames = p_.superframeSeconds() * 48000;
    size_t longest = 0;
    for (const auto& s : in_) longest = std::max(longest, s.pcm.size() / (size_t)s.channels);
    return std::max(1, (int)std::ceil((double)longest / sfFrames - 1e-9));
}

void Generator::prepare() {
    if (!st_.empty()) return;
    const int SF = superframes();
    const int G = SF * p_.groupsPerSuperframe();
    const ProfileBudget b = computeBudget(p_);
    for (int s = 0; s < p_.slots; s++) {
        auto st = std::make_shared<SlotState>();
        st->channels = in_[s].channels;
        st->budget = b.slots[s];
        st->layout = slotPayloadLayout(p_, st->budget);
        if (!st->layout.fits) throw std::runtime_error("kaalm: audio does not fit the slot payload of this profile");
        st->mapper = std::make_shared<MultilevelMapper>(p_, s);
        st_.push_back(st);
    }
    if (p_.audioLayers > 0) {   // the slots' codec encodes are independent: one task per slot
        std::vector<std::future<void>> jobs;
        for (int s = 0; s < p_.slots; s++) {
            jobs.push_back(std::async(std::launch::async, [this, s, G] {
                SlotState& st = *st_[(size_t)s];
                std::vector<float> pcm = in_[(size_t)s].pcm;
                pcm.resize((size_t)G * 1920 * st.channels, 0.f);   // 40 ms = 1920 frames at 48 kHz
                Encoder enc(codecConfigFor(p_, st.channels));
                st.groups = enc.encode(pcm);
                st.groups.resize((size_t)G, std::vector<Packet>(p_.audioLayers));
                for (auto& g : st.groups) g.resize((size_t)p_.audioLayers);
            }));
        }
        for (auto& j : jobs) j.get();
    }
}

std::vector<std::vector<uint8_t>> Generator::slotLevelBytes(int slot, int sf) {
    prepare();
    const uint64_t gsf = sfBase_ + (uint64_t)sf;   // carousel position over all renders
    SlotState& st = *st_.at(slot);
    const int gps = p_.groupsPerSuperframe();
    std::vector<uint8_t> payload(st.layout.total, 0xFF);
    ControlBlock cb;
    cb.profile = (uint8_t)p_.id;
    cb.slot = (uint8_t)slot;
    cb.slots = (uint8_t)p_.slots;
    cb.audioLayers = (uint8_t)p_.audioLayers;
    cb.audioChannels = (uint8_t)st.channels;
    cb.superframe = (uint32_t)gsf;
    cb.utcSeconds = utc_ + (uint32_t)(gsf * p_.superframeSeconds());
    cb.slotName = in_[slot].name;
    cb.callsign = in_[slot].callsign;
    cb.pictureBytes = (uint16_t)st.layout.pictureBytes;
    const auto smd = slotMd_.find(slot);
    const StationMetadata& baseMd = smd != slotMd_.end() ? smd->second : md_;
    std::vector<MetaChunk> guide;
    const auto sg = slotGuide_.find(slot);
    if (sg != slotGuide_.end()) guide = guideChunks(sg->second, (double)sf * p_.superframeSeconds(), guideSettingsFor(p_), p_.autoLayers ? 8 : kMetaChunkPayload);
    if (p_.autoLayers) {   // compact control block: the station name and callsign travel as metadata items
        StationMetadata md = baseMd;
        if (!in_[slot].name.empty()) md.stationName = in_[slot].name;
        if (!in_[slot].callsign.empty()) md.callsign = in_[slot].callsign;
        scheduleMetadataCompact(metadataChunks(md, 8), (uint32_t)gsf, cb, guide);
        const auto ctl = cb.packCompact();
        std::copy(ctl.begin(), ctl.end(), payload.begin());
    } else {
        scheduleMetadata(metadataChunks(baseMd), (uint32_t)gsf, cb, guide);
        const auto ctl = cb.pack();
        std::copy(ctl.begin(), ctl.end(), payload.begin());
    }
    if (p_.audioLayers > 0) {
        const std::vector<std::vector<Packet>> slice(st.groups.begin() + (size_t)sf * gps, st.groups.begin() + (size_t)(sf + 1) * gps);
        const std::vector<uint8_t> a = packAudio(slice, p_.audioLayers);
        size_t src = 0;
        for (int l = 0; l < p_.audioLayers; l++) {
            std::copy(a.begin() + src, a.begin() + src + st.layout.layerLen[l], payload.begin() + st.layout.layerOff[l]);
            src += st.layout.layerLen[l];
        }
    }
    if (st.layout.pictureBytes && !pics_.empty()) {
        const auto recs = pictureRecords(pics_);
        const size_t nrec = st.layout.pictureBytes / kPictureRecordBytes;
        for (size_t i = 0; i < nrec; i++) {
            const auto& r = recs[((size_t)gsf * nrec + i) % recs.size()];
            std::copy(r.begin(), r.end(), payload.begin() + st.layout.pictureRecOff[i]);
        }
        stats_.pictureRecordsSent += nrec;
    }
    return splitIntoLevels(payload, st.budget);
}

std::vector<float> Generator::render() {
    const auto t0 = std::chrono::steady_clock::now();
    st_.clear();
    sfBase_ += lastSf_;
    prepare();
    stats_ = RenderStats();
    const int SF = superframes();
    lastSf_ = (uint64_t)SF;
    const OfdmConfig oc = ofdmConfigFor(p_);
    const OfdmModulator mod(oc);
    const size_t bpf = mod.layout().bitsPerFrame();
    std::vector<float> out;
    out.reserve((size_t)SF * mod.layout().frameSamples());
    for (int sf = 0; sf < SF; sf++) {
        std::vector<uint8_t> bits(bpf, 0);
        for (int s = 0; s < p_.slots; s++) {
            st_[s]->mapper->encode(slotLevelBytes(s, sf), bits);
        }
        const std::vector<float> fr = mod.modulateFrame(bits);
        out.insert(out.end(), fr.begin(), fr.end());
    }
    stats_.superframes = SF;
    stats_.audioSeconds = (double)out.size() / mod.layout().cfg().fs;
    stats_.wallSeconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    stats_.realtimeFactor = stats_.wallSeconds > 0 ? stats_.audioSeconds / stats_.wallSeconds : 0;
    return out;
}

double Generator::centerHz() const { return ofdmConfigFor(p_).centerHz; }

std::vector<cf> Generator::renderBaseband() {
    const std::vector<float> x = render();
    std::vector<cf> z = analyticSignal(x.data(), x.size());
    // exact phase: centre = m * fs / N, so the oscillator repeats every N samples (N = fs / 23.4375 Hz)
    const OfdmConfig oc = ofdmConfigFor(p_);
    const int N = oc.fftSize;
    const long long m = std::llround(centerHz() * (double)N / oc.fs);
    std::vector<cf> osc((size_t)N);
    for (int i = 0; i < N; i++) osc[(size_t)i] = std::polar(1.0f, (float)(-2.0 * 3.14159265358979323846 * (double)((m * i) % N) / (double)N));
    for (size_t n = 0; n < z.size(); n++) z[n] *= osc[n % (size_t)N];
    return z;
}

}  // namespace dect2::kaalm
