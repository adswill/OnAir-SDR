// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/kaalm/receiver.h"
#include "dect2/kaalm/imprint.h"
#include <algorithm>
#include <cmath>

namespace dect2::kaalm {

namespace {
struct SlotRx {
    SlotRx(const BroadcastProfile& p, int slot, const SlotBudget& b)
        : mapper(p, slot), budget(b), layout(slotPayloadLayout(p, b)) {}
    MultilevelMapper mapper;
    SlotBudget budget;
    SlotPayloadLayout layout;
    std::unique_ptr<Decoder> dec;
    int channels = 0;
    ProfileInfo pi;
    std::vector<float> audio;
    MetadataAssembler meta;
    PictureAssembler pics;
    ControlBlock ctl;
    bool haveCtl = false;
};
}  // namespace

struct KaalmReceiver::Impl {
    BroadcastProfile p;
    OfdmConfig oc;
    std::unique_ptr<OfdmStream> stream;
    std::vector<std::unique_ptr<SlotRx>> slots;
    KaalmStatus st;
    int sel = 0;
    uint64_t lastStart = 0;
    bool haveLast = false;
    uint64_t bbCount = 0;
    std::vector<std::complex<float>> osc;
    int frameSamples = 0;
    int aidedPasses = 1;
    // Station mark: its mask follows from the superframe counter and the strength code of the control block. The counter runs one per
    // frame, so it is predicted from the last one; a frame is probed (level 0 without the mask) only when the counter is not known.
    bool maskOn = true;
    ImprintConfig imprintBase;      // schedule of the mark
    bool scheduleSet = false;       // a test told the whole config, dip depth included
    bool ctrValid = false, markKnown = false;
    uint64_t ctr = 0;               // counter of the last frame
    uint8_t markCode = 0;
    uint64_t seenRelocks = 0;

    explicit Impl(ProfileId id) : p(profileById(id)), oc(ofdmConfigFor(p)) {
        stream.reset(new OfdmStream(oc));
        frameSamples = stream->layout().frameSamples();
        const ProfileBudget b = computeBudget(p);
        for (int s = 0; s < p.slots; s++) slots.emplace_back(new SlotRx(p, s, b.slots[s]));
        const long long m = std::llround(oc.centerHz * 2048.0 / oc.fs);
        osc.resize(2048);
        for (int i = 0; i < 2048; i++)
            osc[i] = std::polar(1.0f, (float)(2.0 * 3.14159265358979323846 * (double)((m * i) % 2048) / 2048.0));
        st.selectedSlot = sel;
        st.slots.assign(p.slots, KaalmSlotStatus());
        for (auto& s : st.slots) s.levels = p.numLevels;
    }
    SlotRx& slotAt(int s) { return *slots.at(s < 0 ? sel : s); }
    const SlotRx& slotAt(int s) const { return *slots.at(s < 0 ? sel : s); }

    void concealGroups(int idx, int groups) {
        SlotRx& sr = *slots[idx];
        if (!sr.dec) return;
        const std::vector<Packet> none(p.audioLayers);
        for (int g = 0; g < groups; g++) sr.dec->decodeGroup(none, sr.audio);
        st.slots[idx].groupsConcealed += (uint64_t)groups;
    }

    void decodeSlot(int idx, const OfdmStreamFrame& sf, bool full) {
        SlotRx& sr = *slots[idx];
        KaalmSlotStatus& ss = st.slots[idx];
        const int nl = p.numLevels;
        ss.levelsOk = 0;
        for (int l = 0; l < kMaxLevels; l++) ss.levelOk[l] = false;
        const int maxLevel = full ? nl : 1;
        SlotDecodeOptions opt;
        opt.aidedPasses = full ? aidedPasses : 0;
        const SlotDecode sd = decodeSlotLevels(sr.mapper, sf.frame, maxLevel, opt,
                                               [&](const OfdmAid& aid) { return stream->refine(sf, aid); });
        std::vector<uint8_t> payload;
        std::vector<uint8_t> okByte;   // per payload byte: its level converged
        for (int l = 0; l < sd.levelsRun; l++) {
            const auto& d = sd.lv[l];
            ss.codewordsOk += (uint64_t)d.codewordsOk;
            ss.codewordsBad += (uint64_t)(d.codewords - d.codewordsOk);
            ss.levelOk[l] = d.allOk();
            if (d.allOk()) ss.levelOkCount[l]++;
            ss.levelsOk += d.allOk();
            payload.insert(payload.end(), d.infoBytes.begin(), d.infoBytes.end());
            okByte.insert(okByte.end(), d.infoBytes.size(), (uint8_t)d.allOk());
        }
        if (ss.levelOk[0]) ss.superframesDecoded++; else ss.superframesFailed++;
        if (ss.levelsOk == nl) ss.superframesFull++;

        ControlBlock cb;
        ss.controlOk = payload.size() >= kControlBytes && ControlBlock::unpack(payload.data(), cb);
        if (ss.controlOk) {
            sr.ctl = cb;
            sr.haveCtl = true;
            ss.name = cb.slotName;
            ss.callsign = cb.callsign;
            if (cb.meta.len > 0) sr.meta.add(cb.meta);
        }
        if (!full) return;

        // pictures: whole records; a record inside a failed level fails its CRC anyway
        const SlotPayloadLayout& L = sr.layout;
        for (size_t o : L.pictureRecOff)
            if (o + kPictureRecordBytes <= payload.size() && okByte[o] && okByte[o + kPictureRecordBytes - 1]) sr.pics.addRecord(&payload[o]);

        // audio
        if (p.audioLayers == 0) return;
        const int G = p.groupsPerSuperframe();
        if (ss.controlOk && (cb.audioChannels == 1 || cb.audioChannels == 2) && cb.audioChannels != sr.channels) {
            sr.channels = cb.audioChannels;
            sr.dec.reset(new Decoder(codecConfigFor(p, sr.channels)));
            sr.pi = profileInfo(codecConfigFor(p, sr.channels));
        }
        if (!sr.dec) return;   // channel layout not known yet: nothing can be decoded
        std::vector<std::vector<Packet>> groups;
        std::vector<uint8_t> aud;   // layer-major audio, gathered from the layers' places in the payload
        for (int l = 0; l < p.audioLayers; l++) {
            const size_t o = L.layerOff[l];
            if (o + L.layerLen[l] <= payload.size()) aud.insert(aud.end(), payload.begin() + o, payload.begin() + o + L.layerLen[l]);
            else aud.insert(aud.end(), L.layerLen[l], 0);
        }
        unpackAudio(aud.data(), aud.size(), sr.pi, p.audioLayers, G, groups);
        for (int l = 0; l < p.audioLayers; l++) {
            const size_t sz = (size_t)sr.pi.layerBytes[l];
            for (int g = 0; g < G; g++) {
                // a packet is good when every level covering its bytes converged (levels are contiguous byte ranges)
                const size_t off = L.layerOff[l] + (size_t)g * sz;
                const bool ok = off + sz <= payload.size() && okByte[off] && okByte[off + sz - 1];
                if (!ok) groups[g][l].clear();
            }
        }
        int minLayers = p.audioLayers;
        for (int g = 0; g < G; g++) {
            int have = 0;
            while (have < p.audioLayers && !groups[g][have].empty()) have++;
            minLayers = std::min(minLayers, have);
            if (have == 0) ss.groupsConcealed++;
            sr.dec->decodeGroup(groups[g], sr.audio);
        }
        ss.audioLayersOk = minLayers;
    }

    // The frame demodulated with the mark of counter c divided out (frame untouched when the mark does not touch it).
    bool masked(const OfdmStreamFrame& f, uint64_t c, OfdmStreamFrame& out) const {
        ImprintConfig ic = imprintBase;
        const float dip = ic.dipDb;
        if (!imprintFromCode(markCode, ic)) return false;
        if (scheduleSet) ic.dipDb = dip;
        const std::vector<float> g = Imprint(ic).cellGains(c, stream->layout());
        if (g.empty()) return false;
        out = f;
        out.frame = stream->remask(f, g);
        out.gain = std::make_shared<const std::vector<float>>(g);
        return true;
    }

    // Level 0 of the selected slot without the mask: learns counter and strength code from its control block.
    void probe(const OfdmStreamFrame& f) {
        SlotRx& sr = *slots[sel];
        SlotDecodeOptions opt;
        opt.aidedPasses = 0;
        const SlotDecode sd = decodeSlotLevels(sr.mapper, f.frame, 1, opt, [&](const OfdmAid& aid) { return stream->refine(f, aid); });
        ControlBlock cb;
        if (sd.levelsRun > 0 && sd.lv[0].allOk() && sd.lv[0].infoBytes.size() >= kControlBytes && ControlBlock::unpack(sd.lv[0].infoBytes.data(), cb)) {
            ctr = cb.superframe;
            markCode = cb.imprint;
            ctrValid = markKnown = true;
        }
    }

    void onFrame(const OfdmStreamFrame& f) {
        st.superframes++;
        long long gapFrames = 0;
        if (stream->status().relocks != seenRelocks) { seenRelocks = stream->status().relocks; ctrValid = false; }
        // gap since the previous frame (relock after a long dropout): conceal the missing superframes
        if (haveLast && f.startSample > lastStart) {
            const long long gaps = (long long)std::llround((double)(f.startSample - lastStart) / frameSamples) - 1;
            gapFrames = std::max<long long>(gaps, 0);
            for (long long k = 0; k < std::min<long long>(gaps, 10); k++)
                for (int s = 0; s < p.slots; s++) concealGroups(s, p.groupsPerSuperframe());
            if (gaps > 0) st.lostSuperframes += (uint64_t)gaps;
        }
        lastStart = f.startSample;
        haveLast = true;
        if (ctrValid) ctr += 1 + (uint64_t)gapFrames;   // the counter of this frame
        if (!f.good) {
            st.lostSuperframes++;
            for (int s = 0; s < p.slots; s++) {
                KaalmSlotStatus& ss = st.slots[s];
                ss.levelsOk = 0;
                for (int l = 0; l < kMaxLevels; l++) ss.levelOk[l] = false;
                ss.controlOk = false;
                ss.audioLayersOk = 0;
                ss.superframesFailed++;
                concealGroups(s, p.groupsPerSuperframe());
            }
            return;
        }
        st.snrDb = st.snrDb == 0 ? f.frame.snrDb : 0.7f * st.snrDb + 0.3f * f.frame.snrDb;
        OfdmStreamFrame mf;
        const OfdmStreamFrame* use = &f;
        if (maskOn) {
            if (!ctrValid || !markKnown) probe(f);
            if (ctrValid && markCode && masked(f, ctr, mf)) use = &mf;
        }
        for (int s = 0; s < p.slots; s++) decodeSlot(s, *use, s == sel);
        // the control block says whether the prediction was right (the next frame is then probed or masked with the right counter)
        if (maskOn && st.slots[sel].controlOk) {
            const ControlBlock& cb = slots[sel]->ctl;
            if (cb.superframe != (uint32_t)ctr || cb.imprint != markCode || !ctrValid) { ctr = cb.superframe; markCode = cb.imprint; ctrValid = markKnown = true; }
        }
    }

    void pump() {
        OfdmStreamFrame f;
        while (stream->pop(f)) onFrame(f);
        const OfdmStreamStatus& os = stream->status();
        st.locked = os.locked;
        st.cfoHz = os.cfoHz;
        st.driftPpm = os.driftPpm;
        st.searches = os.searches;
        st.relocks = os.relocks;
        st.selectedSlot = sel;
    }
};

KaalmReceiver::KaalmReceiver(ProfileId id) : p_(new Impl(id)) {}
KaalmReceiver::~KaalmReceiver() = default;
const BroadcastProfile& KaalmReceiver::profile() const { return p_->p; }

void KaalmReceiver::reset() {
    const int sel = p_->sel;
    const ProfileId id = p_->p.id;
    p_.reset(new Impl(id));
    selectSlot(sel);
}

void KaalmReceiver::selectSlot(int slot) {
    if (slot < 0 || slot >= p_->p.slots) return;
    p_->sel = slot;
    p_->st.selectedSlot = slot;
}
int KaalmReceiver::selectedSlot() const { return p_->sel; }
void KaalmReceiver::setAidedPasses(int n) { p_->aidedPasses = std::max(0, n); }
void KaalmReceiver::setImprintSchedule(const ImprintConfig& c) { p_->imprintBase = c; p_->scheduleSet = true; }
void KaalmReceiver::setImprintMask(bool on) { p_->maskOn = on; p_->ctrValid = p_->markKnown = false; }

void KaalmReceiver::feed(const float* x, size_t n) {
    p_->stream->feed(x, n);
    p_->pump();
}

void KaalmReceiver::feedBaseband(const std::complex<float>* iq, size_t n) {
    std::vector<float> x(n);
    for (size_t i = 0; i < n; i++) x[i] = (iq[i] * p_->osc[(p_->bbCount + i) & 2047]).real();
    p_->bbCount += n;
    feed(x.data(), n);
}

const KaalmStatus& KaalmReceiver::status() const { return p_->st; }

std::vector<float> KaalmReceiver::takeAudio(int slot) {
    SlotRx& s = p_->slotAt(slot);
    std::vector<float> out;
    out.swap(s.audio);
    return out;
}
int KaalmReceiver::audioChannels(int slot) const { return p_->slotAt(slot).channels; }
StationMetadata KaalmReceiver::metadata(int slot) const { return p_->slotAt(slot).meta.metadata(); }
std::vector<Picture> KaalmReceiver::pictures(int slot) const { return p_->slotAt(slot).pics.pictures(); }
bool KaalmReceiver::lastControl(ControlBlock& out, int slot) const {
    const SlotRx& s = p_->slotAt(slot);
    if (!s.haveCtl) return false;
    out = s.ctl;
    return true;
}

}  // namespace dect2::kaalm
