// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/kaalm/receiver.h"
#include "dect2/kaalm/rxprof.h"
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
    GuideAssembler guide;
    uint32_t lastSf = 0;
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

    explicit Impl(ProfileId id) : p(profileById(id)), oc((requireAvailable(p), ofdmConfigFor(p))) {
        stream.reset(new OfdmStream(oc));
        frameSamples = stream->layout().frameSamples();
        const ProfileBudget b = computeBudget(p);
        for (int s = 0; s < p.slots; s++) slots.emplace_back(new SlotRx(p, s, b.slots[s]));
        const int N = oc.fftSize;
        const long long m = std::llround(oc.centerHz * (double)N / oc.fs);
        osc.resize((size_t)N);
        for (int i = 0; i < N; i++)
            osc[(size_t)i] = std::polar(1.0f, (float)(2.0 * 3.14159265358979323846 * (double)((m * i) % N) / (double)N));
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
        const bool compact = p.autoLayers;
        ss.controlOk = payload.size() >= p.controlBytes() && (compact ? ControlBlock::unpackCompact(payload.data(), cb) : ControlBlock::unpack(payload.data(), cb));
        if (ss.controlOk) {
            if (compact) cb.audioLayers = (uint8_t)p.audioLayers;
            sr.ctl = cb;
            sr.haveCtl = true;
            sr.lastSf = cb.superframe;
            if (cb.meta.len > 0) { sr.meta.add(cb.meta); sr.guide.add(cb.meta, cb.superframe); }
            if (compact) {
                const StationMetadata& m = sr.meta.metadata();
                ss.name = m.stationName;
                ss.callsign = m.callsign;
            } else {
                ss.name = cb.slotName;
                ss.callsign = cb.callsign;
            }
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
            { rxprof::RxStage st(rxprof::Codec); sr.dec->decodeGroup(groups[g], sr.audio); }
        }
        ss.audioLayersOk = minLayers;
    }

    void onFrame(const OfdmStreamFrame& f) {
        st.superframes++;
        // gap since the previous frame (relock after a long dropout): conceal the missing superframes
        if (haveLast && f.startSample > lastStart) {
            const long long gaps = (long long)std::llround((double)(f.startSample - lastStart) / frameSamples) - 1;
            for (long long k = 0; k < std::min<long long>(gaps, 10); k++)
                for (int s = 0; s < p.slots; s++) concealGroups(s, p.groupsPerSuperframe());
            if (gaps > 0) st.lostSuperframes += (uint64_t)gaps;
        }
        lastStart = f.startSample;
        haveLast = true;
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
        for (int s = 0; s < p.slots; s++) decodeSlot(s, f, s == sel);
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

void KaalmReceiver::retuned(double deltaHz) {
    Impl& m = *p_;
    const bool hard = std::fabs(deltaHz) >= m.p.channelHz();
    m.stream->retuned(deltaHz, hard);
    if (!hard) { m.pump(); return; }
    for (auto& s : m.slots) s->audio.clear();
    m.haveLast = false;
    m.pump();
}

void KaalmReceiver::selectSlot(int slot) {
    if (slot < 0 || slot >= p_->p.slots) return;
    p_->sel = slot;
    p_->st.selectedSlot = slot;
}
int KaalmReceiver::selectedSlot() const { return p_->sel; }
void KaalmReceiver::setAidedPasses(int n) { p_->aidedPasses = std::max(0, n); }

void KaalmReceiver::feed(const float* x, size_t n) {
    p_->stream->feed(x, n);
    p_->pump();
}

void KaalmReceiver::feedBaseband(const std::complex<float>* iq, size_t n) {
    // The baseband goes up to the OFDM's centre frequency as a complex signal and stays complex (feeding the real part would fold the band at DC for a negative carrier offset).
    std::vector<std::complex<float>> x(n);
    for (size_t i = 0; i < n; i++) x[i] = iq[i] * p_->osc[(size_t)((p_->bbCount + i) % p_->osc.size())];
    p_->bbCount += n;
    p_->stream->feedComplex(x.data(), n);
    p_->pump();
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
GuideView KaalmReceiver::guide(int slot) const { const SlotRx& s = p_->slotAt(slot); return s.guide.view(s.lastSf); }
std::vector<Picture> KaalmReceiver::pictures(int slot) const { return p_->slotAt(slot).pics.pictures(); }
bool KaalmReceiver::lastControl(ControlBlock& out, int slot) const {
    const SlotRx& s = p_->slotAt(slot);
    if (!s.haveCtl) return false;
    out = s.ctl;
    return true;
}

KaalmAutoReceiver::KaalmAutoReceiver() { nextTry_ = 4 * 115200; }

bool KaalmAutoReceiver::discover() {
    struct H { ProfileId id; int K; };
    std::vector<H> hyp;
    for (int c = 0; c < kNumStationRates; c++)
        for (int n = 1; n <= kMaxStations; n++) {
            BroadcastProfile p;
            if (multiSlotProfile(n, (StationRate)c, p)) hyp.push_back({p.id, p.numCarriers});
        }
    std::stable_sort(hyp.begin(), hyp.end(), [](const H& a, const H& b) { return a.K < b.K; });
    int lockedK = -1, deadK = -1;
    for (const H& h : hyp) {
        if (h.K == deadK) continue;
        auto rx = std::make_unique<KaalmReceiver>(h.id);
        for (size_t i = 0; i < buf_.size(); i += 9600) rx->feed(buf_.data() + i, std::min<size_t>(9600, buf_.size() - i));
        ControlBlock cb;
        if (rx->lastControl(cb, 0) && cb.profile == (uint8_t)h.id) {
            rate_ = multiSlotRate(h.id);
            rx_ = std::move(rx);
            rx_->selectSlot(std::min(sel_, rx_->profile().slots - 1));
            return true;
        }
        if (h.K != lockedK) {   // first hypothesis of this width: no frame at all means the width is not there
            if (rx->status().superframes == 0) deadK = h.K; else lockedK = h.K;
        }
    }
    return false;
}

void KaalmAutoReceiver::feed(const float* x, size_t n) {
    if (rx_) { rx_->feed(x, n); return; }
    buf_.insert(buf_.end(), x, x + n);
    if (buf_.size() < nextTry_) return;
    if (discover()) {
        std::vector<float> keep;
        keep.swap(buf_);
        rx_->reset();   // replay from the start so the audio and metadata of the buffered superframes are not lost
        rx_->selectSlot(sel_ < rx_->profile().slots ? sel_ : 0);
        for (size_t i = 0; i < keep.size(); i += 9600) rx_->feed(keep.data() + i, std::min<size_t>(9600, keep.size() - i));
        return;
    }
    nextTry_ = buf_.size() + 2 * 115200;
    const size_t cap = 12 * 115200;   // keep the newest 12 superframes while searching
    if (buf_.size() > cap) { buf_.erase(buf_.begin(), buf_.end() - cap); nextTry_ = buf_.size() + 2 * 115200; }
}

}  // namespace dect2::kaalm
