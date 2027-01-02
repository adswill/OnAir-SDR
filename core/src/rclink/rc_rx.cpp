// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Radio-control and mesh link monitor; see rc_rx.h and docs/MESH-RC-3.8.md.
#include "dect2/rclink/rc_rx.h"
#include "dect2/rclink/rc_binding.h"
#include "dect2/common/timecompat.h"
#include "dect2/common/threadpool.h"
#include "dect2/rclink/rc_fsk.h"
#include "dect2/rclink/rc_crossfire.h"
#include "dect2/mesh/mesh_lora.h"
#include "../loraraw/loraraw_bank.h"
#include "elrs_front.h"
#include "rc_elrs_fsk.h"
#include "rc_elrs_flrc.h"
#include "rc_elrs_legacy.h"
#include "rc_elrs_state.h"
#include "dect2/common/crc.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <tuple>
#include <mutex>

namespace dect2 {

using lora::detail::Bank;
using namespace rclink;

const std::vector<RcElrsDomain>& rcElrsDomains() {
    static const std::vector<RcElrsDomain> d = {
        {"AU915", 915500000, 926900000, 20}, {"FCC915", 903500000, 926900000, 40}, {"EU868", 863275000, 869575000, 13}, {"IN866", 865375000, 866950000, 4},
        {"AU433", 433420000, 434420000, 3},  {"EU433", 433100000, 434450000, 3},   {"US433", 433250000, 438000000, 8},  {"US433W", 423500000, 438000000, 20},
        {"TH920", 920500000, 924700000, 8},
        {"ISM2G4", 2400400000, 2479400000, 80},
        // FHSS.cpp in 3.3.1 and 3.5.6 starts EU868 2 MHz higher than 2.5.2 and 4.1.
        {"EU868 v3", 865275000, 869575000, 13},
        {"ISM2G4 0.x/1.x", 2400400000, 2479400000, 80, true},
        {"EU433 0.x-2.x", 433100000, 434450000, 3, false, -1, -1, 433925000},
        {"BR915", 902700000, 927300000, 42, false, 8, 20},
        {"FCC915 0.x/1.x", 903500000, 926900000, 40, true},
        {"AU915 0.x/1.x", 915500000, 926900000, 20, true},
        {"EU868 R9 v0.21", 859504640, 872497152, 27, true},
    };
    return d;
}

ModeTuning rcLinkTuning() {
    ModeTuning t;
    t.stdMode = 362;
    t.id = "rclink";
    t.name = "RC and mesh links";
    t.minMhz = 137; t.maxMhz = 2500; t.defMhz = 868;
    t.sampleRate = 8e6;
    t.bandwidthMhz = 8;
    t.minSampleRate = 1e6;
    return t;
}

ModeTuning crossfireTuning() {
    ModeTuning t;
    t.stdMode = 908;
    t.id = "crossfire";
    t.name = "TBS Crossfire";
    t.minMhz = 860; t.maxMhz = 930; t.defMhz = 915;
    t.sampleRate = 8e6;
    t.bandwidthMhz = 8;
    t.minSampleRate = 6e6;   // lower rates hear too few of the hop channels to see the pattern
    return t;
}

namespace {
struct FskDef {
    int proto = 0;
    double rate = 0;
    std::vector<uint8_t> pattern;
    int maxErrors = 1;
    size_t maxBytes = 0;
    bool msbFirst = true;
    int kind = 0;       // 0 SiK, 1 FrSky D8, 2 FrSky D16, 3 FlySky
};

struct LoraChain {
    std::unique_ptr<Bank> bank;
    double centreOffsetHz = 0;
};

// GFSK and FLRC share a channel filter on each monitored hop.
struct ElrsFskChain {
    lora::Channelizer filter;
    lora::ChanBuf buf;
    std::unique_ptr<ElrsFsk> fsk;
    ElrsFlrc flrc;
    std::vector<ElrsFlrc::Frame> flrcFrames;
    std::vector<ElrsFsk::Frame> fskFrames;
};

// ExpressLRS common.cpp, SX128x LoRa modes in OTA v3 rate-index order (4..9).
// The nominal 800 kHz setting clocks chips at 52 MHz / 64.
struct ElrsRate {
    int sf, cr, preamble, length, hz;
};
constexpr ElrsRate rates2G4[] = {
    {5, 6, 12, 8, 500}, {5, 8, 12, 13, 333}, {6, 8, 14, 8, 250},
    {7, 8, 12, 8, 150}, {7, 8, 12, 13, 100}, {8, 8, 12, 8, 50},
    {9, 6, 12, 8, 50}, {10, 6, 12, 8, 25}, // 1.x and 2.x, 25 Hz in early 1.0 RC builds
    {7, 6, 12, 8, 150}, // LR1121 dual-band 150 Hz, 2.4 GHz leg
    {5, 5, 12, 8, 500}, {9, 5, 12, 8, 50}, {10, 5, 12, 8, 25} // 0.x, ordinary interleaving
};
constexpr ElrsRate ratesSubGhz[] = {
    {6, 7, 8, 8, 0}, {7, 7, 8, 8, 0}, {8, 7, 10, 8, 0}, {9, 7, 10, 8, 0}, {6, 8, 8, 13, 0},
    {5, 8, 8, 8, 0}, {5, 7, 8, 13, 0}, {6, 8, 12, 8, 0}
};
} // namespace

struct RcLinkReceiver::Impl {
    std::mutex m;
    std::function<void(const std::string&)> log;
    double fs = 0, offset = 0, centre = 0;
    int protocols = Reticulum;
    std::string phrase;
    std::optional<std::array<uint8_t, 6>> suppliedUid;
    bool hasBinding() const { return suppliedUid.has_value() || !phrase.empty(); }
    int domain = 2;
    int elrsRateHz = 0;
    double loraBw = 0;
    int loraSf = 0, sikKbps = 0;
    bool dirty = true;

    BurstFinder finder;
    std::vector<FskDef> defs;
    std::vector<LoraChain> chains;                  // Reticulum
    std::unique_ptr<ElrsFront> elrsFront;           // ExpressLRS: all hop channels
    std::vector<double> elrsOffsets;
    std::vector<ElrsFskChain> elrsFsk;
    bool ism = false;
    double elrsFrom = 0;                            // stream time at which elrsFront started
    int mask = 0;                                   // the protocols and the radio's centre as rebuild() found them (feed() reads these)
    double centreNow = 0;
    std::map<int, RnodeReassembly> reas;
    std::map<int, std::vector<uint8_t>> sikTail;
    CrossfireTracker xf;
    double xfLastEval = -1, xfLastReport = -1e9;
    int64_t nIn = 0;

    RcTelemetry tel;
    uint64_t seq = 0;
    RateRing elrsRate;                // valid ExpressLRS packets per second (stream time)

    void resetChannels() {
        for (auto& dev : tel.devices) if (dev.proto == Elrs) ota::clearChannels(dev);
        tel.seq = ++seq;
    }

    void addFrame(const Decoded& d, double freqHz, float snr, const uint8_t* raw, size_t n,
                  bool newLink = false, double timeSec = -1) {
        std::lock_guard<std::mutex> g(m);
        // A setting may have changed while the demodulators were running.
        if (d.proto == Elrs && dirty) return;
        const int64_t now = unixNow();
        RcFrame f;
        f.utc = now;
        f.timeSec = timeSec >= 0 ? timeSec : fs > 0 ? (double)nIn / fs : 0;
        f.proto = d.proto;
        f.id = d.id;
        f.type = d.type;
        f.detail = d.detail;
        f.hex = hexOf(raw, std::min<size_t>(n, 64));
        f.freqHz = freqHz;
        f.snrDb = snr;
        f.encrypted = d.encrypted;
        tel.frames.insert(tel.frames.begin(), std::move(f));
        if (tel.frames.size() > kRcFramesMax) tel.frames.pop_back();
        RcDevice* dev = nullptr;
        for (RcDevice& x : tel.devices) if (x.proto == d.proto && x.id == d.id) { dev = &x; break; }
        if (!dev) {
            RcDevice nd;
            nd.proto = d.proto; nd.id = d.id; nd.firstSeen = now;
            tel.devices.insert(tel.devices.begin(), std::move(nd));
            if (tel.devices.size() > kRcDevicesMax) tel.devices.pop_back();
            dev = &tel.devices.front();
            if (log) log(std::string(protoName(d.proto)) + ": new link " + d.id);
        }
        if (d.proto == Elrs) {
            if (newLink) ota::clearChannels(*dev);
            ota::updateChannels(*dev, d, tel.frames.front().timeSec);
        }
        dev->count++;
        dev->lastSeen = now;
        dev->lastType = d.type;
        dev->lastDetail = d.detail;
        if (d.hasPos) { dev->hasPos = true; dev->lat = d.lat; dev->lon = d.lon; dev->altM = d.altM; }
        if (d.hasVolt) { tel.mavVoltN++; tel.mavVoltV = d.voltV; }
        if (d.hasAlt) { tel.mavAltN++; tel.mavAltM = d.relAltM; }
        tel.blocksOk++;
        tel.state = 2;
        tel.snrDb = snr;
        tel.dataValid = true;
        seq++;
    }

    // Track independent links per on-air format. Only a checked SYNC
    // may add a link. Never assign an ambiguous packet by arrival order.
    struct LinkState {
        ElrsLink link;
        int64_t last;
        std::array<uint8_t, 4> syncWord{};
        ota::Assembly uplink{}, downlink{};
    };
    // A waveform is identified by modulation, spreading factor, code
    // rate and frame length. Some DVDA rates share a LoRa waveform.
    using Profile = std::tuple<ElrsPhy, int, int, size_t>;
    std::map<Profile, std::vector<LinkState>> links;
    ElrsLink ownLink;
    ElrsLink own021;
    std::map<Profile, LinkState> prototypeLinks;

    void receiveElrs(const uint8_t* bytes, size_t size, ElrsPhy phy, double freq, float snr, double timeSec,
                     const lora::Params* lora, const ElrsFsk::Frame* gfsk,
                     const ElrsFlrc::Frame* flrc = nullptr) {
        const ElrsFsk::Frame* fsk = flrc ? flrc : gfsk;
        if (size != kElrsOta4 && size != kElrsOta8) return;
        const Profile profile{phy, lora ? lora->sf : 0, lora ? lora->cr : 0, size};
        auto& known = links[profile];
        std::erase_if(known, [&](const LinkState& s) { return nIn - s.last > 30 * fs; });
        Decoded decoded;
        bool newLink = false;
        // The v0.21 prototype places the type in byte 6, so validate
        // its UID-bound CRC before dispatching on the usual header.
        if (phy == ElrsPhy::SubGHz && own021.phrase && size == kElrsOta4) {
            auto& state = prototypeLinks.try_emplace(profile, LinkState{own021, nIn}).first->second;
            if (nIn - state.last > 30 * fs) state.link.known = false;
            decoded = elrs021Parse(bytes, state.link);
            if (decoded.ok) state.last = nIn;
        }
        if (!decoded.ok && (bytes[0] & 3) == 2) {
            // Reject other FSK traffic before counting CRC failures. Model
            // Match may alter the low six UID5 bits in the OTA payload.
            if (fsk && (bytes[5] != fsk->uid4 || ((bytes[6] ^ fsk->uid5) & 0xc0))) return;
            ElrsLink link;
            link.known = fsk || ownLink.phrase;
            link.uid4 = fsk ? fsk->uid4 : ownLink.uid4;
            link.uid5 = fsk ? fsk->uid5 : ownLink.uid5;
            decoded = elrsParse(bytes, size, link, phy, lora ? lora->sf : 0, timeSec);
            if (decoded.ok) {
                if (flrc) {
                    if (link.version < 3 || flrc->v4 != (link.version == 4)) return;
                    const uint8_t last = link.unversioned ? flrc->sync[3] : flrc->uid5;
                    if (link.uid4 != flrc->uid4 || link.uid5 != last) return;
                } else if (fsk && (link.uid4 != fsk->uid4 || link.uid5 != fsk->uid5)) return;
                // LI 4/6 and 4/7 are prefixes of 4/8. Count each SYNC
                // once, on the code rate used by this OTA generation.
                if (phy == ElrsPhy::LoRa2G4 && size == kElrsOta4) {
                    if (lora->sf >= 9 && link.version > 2) return;
                    if (lora->sf == 7 && lora->cr == 6 && link.version < 3) return;
                    if (lora->cr == 5 && link.version != kElrsAddressed) return;
                    if (lora->sf == 7 && link.version >= 3) {
                        const bool dual = link.rateIndex == (link.version == 3 ? 10 : 101);
                        if (dual != (lora->cr == 6)) return;
                    }
                }
                if (ownLink.phrase && link.uid4 == ownLink.uid4 && link.uid5 == ownLink.uid5 &&
                    (!flrc || flrc->matchesPrefix(ownLink.uid))) {
                    link.uid = ownLink.uid;
                    link.phrase = true;
                }
                auto entry = std::find_if(known.begin(), known.end(), [&](const LinkState& s) {
                    if (flrc) return s.syncWord == flrc->sync;
                    return s.link.uid4 == link.uid4 && s.link.uid5 == link.uid5;
                });
                if (entry == known.end() && known.size() == 16) {
                    auto oldest = std::min_element(known.begin(), known.end(), [](const LinkState& a, const LinkState& b) {
                        return a.last < b.last;
                    });
                    entry = oldest;
                    *entry = {};
                }
                if (entry == known.end()) {
                    known.emplace_back();
                    entry = std::prev(known.end());
                }
                const auto& old = entry->link;
                newLink = link.phrase && (!old.phrase || old.version != link.version ||
                           old.rateIndex != link.rateIndex || old.switchMode != link.switchMode ||
                           old.unversioned != link.unversioned || nIn - entry->last > 3 * fs);
                if (newLink) *entry = {};
                entry->link = link;
                entry->last = nIn;
                if (flrc) entry->syncWord = flrc->sync;
            }
        } else if (!decoded.ok) {
            LinkState* match = nullptr;
            bool checked = false;
            auto check = [&](ElrsLink& link) {
                if (gfsk && (link.uid4 != gfsk->uid4 || link.uid5 != gfsk->uid5)) return Decoded{};
                checked = true;
                return elrsParse(bytes, size, link, phy, 0, timeSec);
            };
            for (auto& s : known) {
                if (flrc && (flrc->sync != s.syncWord || flrc->v4 != (s.link.version == 4))) continue;
                Decoded d = check(s.link);
                if (!d.ok) continue;
                if (match) return;
                decoded = std::move(d);
                match = &s;
            }
            if (match) {
                match->last = nIn;
                if (!decoded.fragment.empty()) {
                    auto& stream = decoded.downlink ? match->downlink : match->uplink;
                    stream.feed(decoded, timeSec);
                }
            } else if (ownLink.phrase && !fsk &&
                       std::none_of(known.begin(), known.end(), [](const LinkState& s) { return s.link.phrase; })) {
                // Before SYNC, check only the primary coding for each waveform.
                // An SF6 CR4/7 burst also triggers the legacy CR4/5 and CR4/8
                // demodulators and can pass a nonce search on the wrong payload.
                if (phy == ElrsPhy::SubGHz) {
                    if (lora->cr == 5 || (lora->sf == 6 && size == kElrsOta4 && lora->cr != 7)) return;
                } else if (lora->sf != 5 && lora->cr != 8) return;
                decoded = check(ownLink);
            }
            if (!checked) return;
        }
        if (decoded.ok) {
            if (gfsk) decoded.detail = "GFSK, " + decoded.detail;
            if (phy == ElrsPhy::LoRa2G4) {
                for (const auto& r : rates2G4) {
                    if (r.sf != lora->sf || r.length != lora->implicitLen || r.cr != lora->cr) continue;
                    decoded.detail = std::to_string(r.hz) + " Hz, " + decoded.detail;
                    break;
                }
            }
            addFrame(decoded, freq, snr, bytes, size, newLink, timeSec);
        }
        std::lock_guard<std::mutex> g(m);
        if (decoded.ok) {
            tel.elrsValid++;
            elrsRate.count(timeSec);
        } else {
            tel.blocksBad++;
            tel.elrsInvalid++;
        }
    }

    void rebuild() {
        dirty = false;
        finder.configure(fs);
        dsmPend.clear(); dsmDone.clear(); dsmDoneFrom = dsmDoneTo = -1; dsmFed = 0; dsmCredit = 0;
        finder.keepBack((protocols & Dsm) ? dsmNeed() + (int64_t)(0.01 * fs) : 0);
        xf.reset(); xf.setCentreHz(centre); xfLastEval = -1; xfLastReport = -1e9;
        defs.clear();
        chains.clear();
        elrsFront.reset(); elrsOffsets.clear(); elrsFsk.clear();
        mask = protocols; centreNow = std::max(centre, 0.0);
        resetChannels();
        links.clear();
        prototypeLinks.clear();
        own021 = {};
        ownLink = {};
        if (protocols & Sik) {
            static const int kAir[] = {2, 4, 8, 16, 19, 24, 32, 48, 64, 96, 128, 192, 250};
            for (int k : kAir) if (sikKbps == 0 || k == sikKbps) {
                if (k * 1e3 * 2.5 > fs) continue;
                FskDef d; d.proto = Sik; d.rate = k * 1e3; d.kind = 0; d.maxBytes = 300; d.maxErrors = 1;
                d.pattern = bitsOfBytes({0xAA, 0xAA, 0x2D, 0xD4});
                defs.push_back(d);
            }
        }
        if (protocols & Frsky) {
            for (auto [r, kind, mb] : std::vector<std::tuple<double, int, size_t>>{{31044, 1, 22}, {70.0e3, 2, 40}, {99.97e3, 2, 40}}) {
                if (r * 2.5 > fs) continue;
                FskDef d; d.proto = Frsky; d.rate = r; d.kind = kind; d.maxBytes = mb; d.maxErrors = 1;
                d.pattern = bitsOfBytes({0xAA, 0xAA, 0xD3, 0x91});
                defs.push_back(d);
            }
        }
        if ((protocols & Flysky) && fs >= 2.5e6) {
            for (bool msb : {true, false}) {
                FskDef d; d.proto = Flysky; d.rate = 500e3; d.kind = 3; d.maxBytes = 40; d.maxErrors = 1; d.msbFirst = msb;
                d.pattern = bitsOfBytes({0x54, 0x75, 0xC5, 0x2A}, msb);
                defs.push_back(d);
            }
        }
        if ((protocols & Sfhss) && 128143.0 * 2.5 <= fs) {   // Futaba S-FHSS: CC2500 2-FSK 128 kbit/s, 38 kHz deviation, 4 preamble bytes, sync D3 91, 13 + 2 bytes
            FskDef d; d.proto = Sfhss; d.rate = 128143; d.kind = 4; d.maxBytes = 15; d.maxErrors = 1;
            d.pattern = bitsOfBytes({0xAA, 0xAA, 0xD3, 0x91});
            defs.push_back(d);
        }
        if (protocols & Reticulum) {
            std::vector<double> bws = {125000, 250000, 62500};
            std::vector<int> sfs = {7, 8, 9, 10, 11};
            if (loraBw > 0) bws = {loraBw};
            if (loraSf > 0) sfs = {loraSf};
            for (double bw : bws) {
                if (bw * 2 > fs) continue;
                std::vector<lora::Params> ps;
                for (int sf : sfs) {
                    lora::Params p;
                    p.sf = sf; p.bwHz = bw; p.cr = 5; p.preamble = 8; p.syncWord = 0x12;
                    p.ldro = lora::autoLdro(sf, bw); p.crc = true;
                    ps.push_back(p);
                }
                LoraChain c;
                c.centreOffsetHz = offset;
                c.bank = std::make_unique<Bank>(fs, offset, bw, ps);
                chains.push_back(std::move(c));
            }
        }
        if (protocols & Elrs) {
            if (suppliedUid) {
                own021.uid = *suppliedUid;
                own021.phrase = true;
            } else {
                own021 = elrs021Link(phrase);
            }
            const auto& dom = rcElrsDomains();
            const bool inBand = centre >= 2400e6 && centre <= 2480e6;
            const auto& selected = dom[std::clamp(domain, 0, (int)dom.size() - 1)];
            const RcElrsDomain& dm = inBand && !selected.is2G4() ? *std::ranges::find_if(dom, &RcElrsDomain::is2G4) : selected;
            const double ref = centre > 0 ? centre : dm.tuneHz() + offset;
            const double bw = dm.is2G4() ? 812500 : 500000;
            if (fs < 2 * bw) return;
            std::vector<lora::Params> ps;
            auto addRate = [&](const ElrsRate& r) {
                if (dm.is2G4() && elrsRateHz && r.hz != elrsRateHz) return;
                lora::Params p;
                p.sf = r.sf;
                p.bwHz = bw;
                p.cr = r.cr;
                p.preamble = r.preamble;
                p.syncWord = 0x12;
                p.crc = false;
                p.implicitHdr = true;
                p.implicitLen = r.length;
                p.longInterleave = dm.is2G4() && r.cr >= 6;
                p.allowLi47 = p.longInterleave && r.cr == 8;
                if (!dm.is2G4() && own021.phrase && r.length == 8 && r.sf <= 8) {
                    uint8_t word = (uint8_t)crc::msbBytes<8, 0xd5>(own021.uid.data(), own021.uid.size(), 0);
                    if (word == 0x34) ++word;
                    p.moreSync.push_back(word);
                }
                ps.push_back(p);
            };
            if (dm.is2G4()) {
                for (const auto& r : rates2G4) {
                    if ((r.cr == 5 || r.sf == 10) && !dm.firstHopSync && ref > 2404e6 && elrsRateHz != 25) continue;
                    addRate(r);
                }
            } else {
                for (const auto& r : ratesSubGhz) addRate(r);
                if (own021.phrase) addRate({8, 8, 8, 8, 0}); // v0.21
                addRate({6, 5, 8, 8, 0}); // R9 and v0.21
            }
            const double step = (dm.stopHz - dm.startHz) / (dm.channels - 1);
            // Keep the centre hops (including 2440.4 and 2441.4 MHz for v4 and v3
            // SYNC) when the capture is wider than the parallel decoder budget.
            const int limit = dm.is2G4() ? (elrsRateHz ? 8 : 4) : 16;
            const double middle = (ref - dm.startHz) / step;
            const int first = std::clamp((int)std::ceil(middle) - limit / 2, 0, std::max(0, dm.channels - limit));
            ism = dm.is2G4();
            for (int i = first; i < dm.channels && (int)elrsOffsets.size() < limit; i++) {
                if (i >= dm.excludeFirst && i <= dm.excludeLast) continue;
                // The original EU433 table is not uniformly spaced.
                const double hop = dm.middleHopHz && i == 1 ? dm.middleHopHz : dm.startHz + i * step;
                const double off = hop - ref;
                if (std::fabs(off) > 0.5 * fs - (0.5 * bw + 50000)) continue;
                elrsOffsets.push_back(off);
                if (!ism || elrsRateHz > 0) continue;
                auto& c = elrsFsk.emplace_back(lora::Channelizer(fs, off, bw));
                if (!elrsRateHz) c.fsk = std::make_unique<ElrsFsk>();
            }
            if (!elrsOffsets.empty() && !ps.empty()) elrsFront = std::make_unique<ElrsFront>(fs, elrsOffsets, bw, ps);
            elrsFrom = (double)nIn / fs;
            if (hasBinding()) {
                ownLink.known = true;
                ownLink.phrase = true;
                ownLink.uid = suppliedUid ? *suppliedUid : elrsUidFromPhrase(phrase);
                ownLink.uid4 = ownLink.uid[4];
                ownLink.uid5 = ownLink.uid[5];
            }
        }
    }

    // Spektrum DSM2 / DSMX: 1 Mchip/s, 64 chip 8DR symbols. The SOP code (and so the pn row and SOP column) is not known in advance: all 40 are tried.
    // The spectrum of a DSSS burst is lumpy: the finder may report pieces of it, in frequency and in time. Each piece queues a search window from one
    // packet length before it to one packet length after it (searched once those samples are in); the piece's centre, the nearest 1 MHz channel (when the
    // radio's frequency is known) and +-400 kHz are tried. Pieces that start inside a packet already decoded are dropped.
    std::vector<Burst> dsmPend;
    int64_t dsmDoneFrom = -1, dsmDoneTo = -1;
    std::vector<std::pair<int64_t, int64_t>> dsmDone;   // the packets decoded lately: first chip after the SOP, end
    int64_t dsmNeed() const { return (int64_t)((24 + 128 + 19 * 64 + 96) * fs / 1e6); }
    // Work bound. At most kDsmPend pieces wait (the oldest is dropped beyond that). The pieces are searched each time another kDsmStep samples are in,
    // wherever the caller's blocks end, so the result does not depend on those. Two searches per millisecond of signal, the rest waits for the next
    // time (up to kDsmFlush searches are saved up); flush (stop) runs kDsmFlush and drops the rest.
    static constexpr size_t kDsmPend = 64;
    static constexpr int kDsmFlush = 32;
    static constexpr size_t kDsmStep = 16384;
    size_t dsmFed = 0;              // samples since the last time
    double dsmCredit = 0;           // searches saved up
    void dsmFeed(const cf32* x, size_t n) {
        while (n > 0) {
            const size_t k = std::min(n, kDsmStep - dsmFed);
            finder.feed(x, k, [&](const Burst& b) { onBurst(b); });
            x += k; n -= k; dsmFed += k;
            if (dsmFed < kDsmStep) break;
            dsmFed = 0;
            dsmCredit = std::min<double>(kDsmFlush, dsmCredit + 2.0 * (double)kDsmStep / fs * 1000.0);
            if (!dsmPend.empty()) dsmCredit -= dsmDrain(false, (int)dsmCredit);
        }
    }
    int dsmDrain(bool all, int budget) {   // returns the searches made
        const int had = budget;
        std::sort(dsmPend.begin(), dsmPend.end(), [](const Burst& a, const Burst& b) { return a.start < b.start; });
        size_t i = 0;
        for (; i < dsmPend.size(); i++) {
            const Burst& b0 = dsmPend[i];
            if (!all && b0.start + dsmNeed() > finder.end()) break;
            if (b0.start >= dsmDoneFrom && b0.start <= dsmDoneTo) continue;
            std::vector<double> fq = {b0.freqHz};
            if (centre > 0) { const double ch = 2400e6 + std::round((centre + b0.freqHz - 2400e6) / 1e6) * 1e6 - centre; if (std::fabs(ch - b0.freqHz) > 50e3) fq.push_back(ch); }
            fq.push_back(b0.freqHz - 400e3);
            fq.push_back(b0.freqHz + 400e3);
            if (budget < (int)fq.size()) break;   // this piece waits for the next block
            for (double f : fq) {
                budget--;
                Burst b = b0;
                b.freqHz = f;
                b.start = std::max(finder.begin(), b0.start - dsmNeed());
                b.end = std::min(finder.end(), b0.start + dsmNeed());
                if (dsmTry(b)) break;
            }
        }
        dsmPend.erase(dsmPend.begin(), dsmPend.begin() + (std::ptrdiff_t)i);
        return had - budget;
    }
    bool dsmTry(const Burst& b) {
        double actual = 0;
        const std::vector<float> disc = discriminate(finder, b, 1.3e6, 4e6, &actual);
        if (actual < 3.5e6 || disc.empty()) return false;
        const double sps = actual / 1e6;
        int bestRow = -1, bestCol = -1;
        const SyncHit best = findDsmSop(disc, sps, 16, &bestRow, &bestCol);
        if (!best.found) return false;
        const DsmCodes k = dsmCodes(bestRow, bestCol);
        const std::vector<uint8_t> chips = sliceBytes(disc, sps, best, 19 * 8, false);
        if (chips.size() < 19 * 8) return false;
        uint8_t v[19];
        for (int s = 0; s < 19; s++) {
            uint64_t c = 0;
            for (int i = 0; i < 8; i++) c |= (uint64_t)chips[(size_t)(8 * s + i)] << (8 * i);
            int e = 0;
            const int x = dsmDespread(k, c, &e);
            if (x < 0 || e > 14) return false;
            v[s] = (uint8_t)x;
        }
        if (v[0] != 16) return false;
        if (std::fabs(best.offset * actual / (2 * M_PI)) > 600e3) return false;   // heard through the filter's skirt (an alias): a closer centre is tried
        const int64_t at = b.start + (int64_t)std::llround(best.position * std::max(1.0, std::floor(fs / 4e6)));   // the first chip after the SOP
        for (const auto& w : dsmDone) if (at > w.first - (int64_t)(64 * fs / 1e6) && at < w.second) return true;   // heard already, from another piece
        const double f = (centre > 0 ? centre : 0.0) + b.freqHz + best.offset * actual / (2 * M_PI);   // the discriminator's mean is the residual carrier
        int rf = -1;
        if (centre > 0) { const long n = std::lround((f - 2400e6) / 1e6); if (n >= 0 && n < 80 && std::fabs(f - 2400e6 - n * 1e6) < 300e3) rf = (int)n; }
        Decoded x = dsmParse(v + 1, 16, rf, bestRow);
        if (!x.ok) return false;
        dsmDoneFrom = at - (int64_t)(160 * fs / 1e6);
        dsmDoneTo = at + (int64_t)(19 * 64 * fs / 1e6);
        dsmDone.push_back({at, dsmDoneTo});
        if (dsmDone.size() > 16) dsmDone.erase(dsmDone.begin());
        char t[60];
        std::snprintf(t, sizeof t, ", pn row %d, SOP column %d", bestRow, bestCol);
        x.detail += t;
        addFrame(x, f, b.snrDb, v + 1, 16);
        return true;
    }


    // TBS Crossfire: identification from the burst pattern only (rc_crossfire.h); the frame format is not public, nothing is decoded
    void crossfireBurst(const Burst& b) {
        if (b.bwHz < 60e3 || b.bwHz > 400e3) return;
        const int N = finder.frameLen(), H = finder.frameHop();
        const double durSec = std::max<int64_t>(0, b.end - b.start - 2 * N - H) / fs;
        if (durSec < 0.6e-3 || durSec > 6e-3) return;
        double actual = 0;
        const std::vector<float> disc = discriminate(finder, b, 150e3, 8 * 85.1e3, &actual);
        if (actual < 400e3 || disc.size() < 40) return;
        const double perSample = actual / 2.0 / M_PI;
        const size_t i0 = (size_t)(((double)N + 0.15 * durSec * fs) / (fs / actual)), i1 = std::min(disc.size(), (size_t)(((double)N + 0.85 * durSec * fs) / (fs / actual)));
        if (i1 <= i0 + 20) return;
        double m = 0;
        for (size_t i = i0; i < i1; i++) m += disc[i];
        m /= (double)(i1 - i0);
        std::vector<float> dev;
        for (size_t i = i0; i < i1; i++) dev.push_back(std::fabs(disc[i] - (float)m));
        std::nth_element(dev.begin(), dev.begin() + (std::ptrdiff_t)(dev.size() * 3 / 4), dev.end());
        XfBurst x;
        x.t = ((double)b.start + N) / fs;
        x.freqHz = (centre > 0 ? centre : 0.0) + b.freqHz + m * perSample;
        x.durSec = durSec; x.bwHz = b.bwHz; x.snrDb = b.snrDb;
        x.devHz = dev[dev.size() * 3 / 4] * perSample;
        if (!xf.add(x)) return;
        if (xfLastEval >= 0 && x.t - xfLastEval < 0.025) return;
        xfLastEval = x.t;
        const XfLink l = xf.evaluate();
        if (!l.ok || x.t - xfLastReport < 2.0) return;
        xfLastReport = x.t;
        Decoded d;
        d.ok = true; d.proto = Crossfire;
        d.id = l.band == 868 ? "868 MHz" : l.band == 915 ? "915 MHz" : "sub-GHz";
        d.type = "LINK";
        char t[260];
        std::snprintf(t, sizeof t, "TBS Crossfire, %.0f Hz packet rate (FSK mode), hopping on %d channels over %.1f MHz, shift %.1f kHz, burst %.1f ms%s, identified from %d bursts (frames are not decoded)",
                      l.rateHz, l.channels, l.spanHz / 1e6, l.devHz / 1e3, l.meanDurSec * 1e3, l.paired ? ", uplink and downlink seen" : "", l.bursts);
        d.detail = t;
        addFrame(d, x.freqHz, l.snrDb, nullptr, 0);
    }

    void onBurst(const Burst& b) {
        { std::lock_guard<std::mutex> g(m); tel.bursts++; if (tel.state == 0) tel.state = 1; }
        if (protocols & Crossfire) crossfireBurst(b);
        if ((protocols & Dsm) && fs >= 4e6 && b.bwHz < 3.5e6) {
            if (dsmPend.size() >= kDsmPend) dsmPend.erase(dsmPend.begin());
            dsmPend.push_back(b);
        }
        bool done = false;
        for (const FskDef& d : defs) {
            if (done) break;
            if (b.bwHz > 8 * d.rate + 200e3) continue;
            double actual = 0;
            const std::vector<float> disc = discriminate(finder, b, 1.2 * d.rate + 20e3, 8 * d.rate, &actual);
            if (actual < 2 * d.rate || disc.empty()) continue;
            const double sps = actual / d.rate;
            const SyncHit hit = findSync(disc, sps, d.pattern, d.maxErrors, d.kind == 3);
            if (!hit.found) continue;
            const std::vector<uint8_t> bytes = sliceBytes(disc, sps, hit, d.maxBytes, d.msbFirst);
            done = handle(d, bytes, b);
        }
    }

    bool handle(const FskDef& d, const std::vector<uint8_t>& bytes, const Burst& b) {
        const double f = (centre > 0 ? centre : 0.0) + b.freqHz;
        if (d.kind == 0) {
            SikPacket s = sikParse(bytes.data(), bytes.size());
            if (!s.ok) return false;
            std::vector<uint8_t>& tail = sikTail[s.netId];
            tail.insert(tail.end(), s.data.begin(), s.data.end());
            size_t used = 0;
            const std::vector<Decoded> frames = mavlinkScan(tail.data(), tail.size(), &used);
            bool any = false;
            for (Decoded x : frames) {
                x.id = "net " + std::to_string(s.netId) + ", " + x.id;
                addFrame(x, f, b.snrDb, tail.data(), used);
                any = true;
            }
            tail.erase(tail.begin(), tail.begin() + (std::ptrdiff_t)used);
            if (tail.size() > 300) tail.clear();
            if (!any) {
                Decoded x;
                x.ok = true; x.proto = Sik; x.id = "net " + std::to_string(s.netId); x.type = s.golay ? "SiK packet (ECC)" : "SiK packet";
                char t[120];
                std::snprintf(t, sizeof t, "%zu bytes, window %d, bonus %d, resend %d", s.data.size(), s.window, (int)s.bonus, (int)s.resend);
                x.detail = t;
                addFrame(x, f, b.snrDb, s.data.data(), s.data.size());
            }
            return true;
        }
        Decoded x;
        if (d.kind == 1) x = frskyD8Parse(bytes.data(), bytes.size());
        else if (d.kind == 2) x = frskyXParse(bytes.data(), bytes.size());
        else if (d.kind == 4) x = sfhssParse(bytes.data(), bytes.size());
        else x = flyskyParse(bytes.data(), bytes.size());
        if (!x.ok) return false;
        addFrame(x, f, b.snrDb, bytes.data(), std::min<size_t>(bytes.size(), d.kind == 1 ? 20 : bytes.size()));
        return true;
    }

    void drainLora(LoraChain& c) {
        for (auto& o : c.bank->decs) {
            for (const lora::RxFrame& fr : o.frames) {
                if (!fr.crcOk) continue;
                std::vector<uint8_t> pkt;
                if (!rnodeUnframe(fr.payload.data(), fr.payload.size(), reas[(int)o.p.bwHz + o.p.sf], pkt)) continue;
                const Decoded d = reticulumParse(pkt.data(), pkt.size());
                if (d.ok) addFrame(d, centreNow + c.centreOffsetHz + fr.cfoHz, (float)fr.snrDb, pkt.data(), pkt.size());
                else { std::lock_guard<std::mutex> g(m); tel.blocksBad++; }
            }
            o.frames.clear();
        }
    }

    void drainElrs() {
        for (const ElrsFront::Found& x : elrsFront->found) {
            const lora::RxFrame& fr = x.frame;
            // Reject mirror images and badly damaged long-interleaved codewords.
            if (x.params->longInterleave && (std::fabs(fr.cfoHz) > 100e3 || fr.corrected > 5)) continue;
            receiveElrs(fr.payload.data(), fr.payload.size(), ism ? ElrsPhy::LoRa2G4 : ElrsPhy::SubGHz,
                        centreNow + elrsOffsets[(size_t)x.channel] + fr.cfoHz, (float)fr.snrDb,
                        elrsFrom + x.timeSec, x.params, nullptr);
        }
        elrsFront->found.clear();
        for (const auto& x : elrsFront->gfsk)
            receiveElrs(x.frame.bytes.data(), kElrsOta8, ElrsPhy::GfskSubGHz,
                        centreNow + elrsOffsets[x.channel] + x.frame.cfo, x.frame.snr,
                        elrsFrom + x.timeSec, nullptr, &x.frame);
        elrsFront->gfsk.clear();
    }

    void updatePreambles() {
        uint64_t n = 0;
        for (const LoraChain& c : chains) for (const auto& o : c.bank->decs) n += o.dm->stats().preambles;
        if (elrsFront) n += elrsFront->preambles;
        std::lock_guard<std::mutex> g(m);
        tel.loraPreambles = n;
        if (tel.state == 0 && n > 0) tel.state = 1;
        tel.timeSec = fs > 0 ? (double)nIn / fs : 0;
        tel.inputRate = fs;
        tel.protocols = protocols;
        tel.phraseSet = hasBinding();
        tel.elrsPerSec = elrsRate.series(tel.timeSec);
        seq++;
        tel.seq = seq;
    }
};

RcLinkReceiver::RcLinkReceiver() : p_(new Impl) {}
RcLinkReceiver::~RcLinkReceiver() = default;

void RcLinkReceiver::configure(double rate) {
    std::lock_guard<std::mutex> g(p_->m);
    p_->resetChannels();
    p_->fs = rate;
    p_->dirty = true;
    p_->nIn = 0;
}
void RcLinkReceiver::setSignalOffset(double hz) { std::lock_guard<std::mutex> g(p_->m); if (p_->offset != hz) { p_->offset = hz; p_->dirty = true; } }
void RcLinkReceiver::setCenterHz(double hz) { std::lock_guard<std::mutex> g(p_->m); if (p_->centre != hz) { p_->centre = hz; p_->dirty = true; } }
bool RcLinkReceiver::ready() const { return p_->fs >= 1e6; }
void RcLinkReceiver::reset() { std::lock_guard<std::mutex> g(p_->m); p_->dirty = true; p_->resetChannels(); p_->sikTail.clear(); p_->reas.clear(); }
void RcLinkReceiver::clearResults() {
    std::lock_guard<std::mutex> g(p_->m);
    p_->tel.frames.clear(); p_->tel.devices.clear();
    p_->tel.blocksOk = p_->tel.blocksBad = p_->tel.bursts = 0;
    p_->tel.elrsValid = p_->tel.elrsInvalid = p_->tel.mavVoltN = p_->tel.mavAltN = 0;
    p_->tel.elrsPerSec.clear();
    p_->elrsRate.clear();
    p_->tel.state = 0;
    if (p_->hasBinding()) p_->dirty = true;
    p_->tel.seq = ++p_->seq;
}
void RcLinkReceiver::setLogCallback(std::function<void(const std::string&)> cb) { std::lock_guard<std::mutex> g(p_->m); p_->log = std::move(cb); }
void RcLinkReceiver::setProtocols(int mask) { std::lock_guard<std::mutex> g(p_->m); if (p_->protocols != mask) { p_->protocols = mask; p_->dirty = true; } }
void RcLinkReceiver::setBindingPhrase(const std::string& input) {
    const auto uid = parseElrsUid(input);
    const std::string_view phrase = input.starts_with(kUidPrefix) ? std::string_view{} : std::string_view(input);
    std::lock_guard<std::mutex> g(p_->m);
    if (p_->phrase == phrase && p_->suppliedUid == uid) return;
    if (p_->hasBinding()) {
        std::erase_if(p_->tel.frames, [](const RcFrame& f) { return f.proto == Elrs && !f.encrypted && f.type != "SYNC"; });
        for (auto& dev : p_->tel.devices) {
            if (dev.proto != Elrs) continue;
            dev.lastType.clear();
            dev.lastDetail.clear();
        }
    }
    p_->resetChannels();
    p_->phrase = phrase;
    p_->suppliedUid = uid;
    p_->tel.phraseSet = p_->hasBinding();
    p_->dirty = true;
}
void RcLinkReceiver::setElrsDomain(int index) { std::lock_guard<std::mutex> g(p_->m); if (p_->domain != index) { p_->domain = index; p_->dirty = true; } }
void RcLinkReceiver::setElrsRateHz(int hz) {
    if (hz && hz != kFlrcOnly && std::none_of(std::begin(rates2G4), std::end(rates2G4), [hz](const ElrsRate& r) { return r.hz == hz; })) return;
    std::lock_guard<std::mutex> g(p_->m);
    if (p_->elrsRateHz != hz) {
        p_->resetChannels();
        p_->elrsRateHz = hz;
        p_->dirty = true;
    }
}
void RcLinkReceiver::setLoraPlan(double bwHz, int sf) { std::lock_guard<std::mutex> g(p_->m); p_->loraBw = bwHz; p_->loraSf = sf; p_->dirty = true; }
void RcLinkReceiver::setSikAirRate(int kbps) { std::lock_guard<std::mutex> g(p_->m); if (p_->sikKbps != kbps) { p_->sikKbps = kbps; p_->dirty = true; } }

void RcLinkReceiver::feed(const cf32* x, size_t n) {
    Impl& s = *p_;
    bool rebuild;
    { std::lock_guard<std::mutex> g(s.m); rebuild = s.dirty && s.fs > 0; }
    if (rebuild) { std::lock_guard<std::mutex> g(s.m); s.rebuild(); }
    if (s.fs <= 0) return;
    if (s.mask & Dsm) s.dsmFeed(x, n);
    else if (!s.defs.empty() || (s.mask & Crossfire)) s.finder.feed(x, n, [&](const Burst& b) { s.onBurst(b); });
    for (LoraChain& c : s.chains) { c.bank->feed(x, n); s.drainLora(c); }
    if (s.elrsFront) { s.elrsFront->feed(x, n); s.drainElrs(); }
    // Each hop has its own filter and demodulators. Drain in
    // channel order so SYNC, link state and frame order stay deterministic.
    auto demodulate = [&](size_t i) {
        ElrsFskChain& c = s.elrsFsk[i];
        c.filter.process(x, n, c.buf);
        c.buf.clear();
        c.flrc.feed(c.filter, [&](const ElrsFlrc::Frame& frame) { c.flrcFrames.push_back(frame); });
        if (c.fsk) c.fsk->feed(c.filter, [&](const ElrsFsk::Frame& frame) { c.fskFrames.push_back(frame); });
    };
    if (n >= 4096 && s.elrsFsk.size() > 1)
        ThreadPool::shared().parallelFor(s.elrsFsk.size(), demodulate);
    else
        for (size_t i = 0; i < s.elrsFsk.size(); ++i) demodulate(i);
    for (ElrsFskChain& c : s.elrsFsk) {
        for (const auto& frame : c.flrcFrames) {
            s.receiveElrs(frame.bytes.data(), kElrsOta4, ElrsPhy::Flrc2G4,
                          s.centreNow + c.filter.offsetHz() + frame.cfo, frame.snr,
                          s.elrsFrom + frame.startSample / c.filter.outRate(), nullptr, nullptr, &frame);
        }
        c.flrcFrames.clear();
        for (const auto& frame : c.fskFrames) {
            s.receiveElrs(frame.bytes.data(), kElrsOta4, ElrsPhy::Gfsk2G4,
                          s.centreNow + c.filter.offsetHz() + frame.cfo, frame.snr,
                          s.elrsFrom + frame.startSample / c.filter.outRate(), nullptr, &frame);
        }
        c.fskFrames.clear();
    }
    s.nIn += (int64_t)n;
    s.updatePreambles();
}

void RcLinkReceiver::flush() {
    Impl& s = *p_;
    if (!s.defs.empty() || (s.mask & (Dsm | Crossfire))) s.finder.flush([&](const Burst& b) { s.onBurst(b); });
    if (!s.dsmPend.empty()) { s.dsmDrain(true, Impl::kDsmFlush); s.dsmPend.clear(); }
    if (s.elrsFront) { s.elrsFront->flush(); s.drainElrs(); }
    s.updatePreambles();
}

bool RcLinkReceiver::telemetry(RcTelemetry& out, uint64_t lastSeq) {
    std::lock_guard<std::mutex> g(p_->m);
    if (p_->tel.seq == lastSeq) return false;
    out = p_->tel;
    return true;
}

} // namespace dect2


