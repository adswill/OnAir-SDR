// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/hdr/hdr_l2.h"
#include "dect2/hdr/hdr_hdc.h"
#include <algorithm>
#include <map>
#include <utility>

namespace dect2 { namespace hdr {

namespace {
constexpr int kChannels = 3, kPrograms = 8;
constexpr uint16_t kPsdPortMain = 0x5100, kPsdPortFirst = 0x5201, kPsdPortLast = 0x5207;
constexpr size_t kMaxFiles = 64, kMaxPorts = 256;
constexpr double kLampSec = 10.0;       // how long the program data and data service lamps stay on

int clampChannel(int c) { return c < 0 ? 0 : c >= kChannels ? kChannels - 1 : c; }

struct Program {
    HdrProgram info;
    HdlcReader psd;
    double kbps[4] = {0, 0, 0, 0};      // by stream
};

struct File {
    LotObject object;
    uint64_t version = 0, touched = 0;
    double timeSec = 0;
};
}

void fixedRegion(const FixedSpec& s, std::vector<uint8_t>& sub, std::vector<uint8_t>& out) {
    const int len = std::max(s.subLen, (int)sub.size());
    sub.resize((size_t)len, 0x7E);
    const int width = std::min(std::max(s.cccWidth & ~1, 12), 30);
    FixedWriter writer;
    writer.region(len, width, sub, out);
    out.back() = (uint8_t)((width / 2) * 0x11);   // a new writer would send its count here
}

struct L2Decoder::Impl {
    std::function<void(const std::string&)> log;
    HdcAudio* audio = nullptr;
    double now = 0;

    SisDecoder sis;
    std::map<int, Program> programs;
    FixedReader fixed[kChannels];
    HdlcReader fixedHdlc[kChannels][kMaxFixedStreams];
    std::vector<SigService> sig;
    std::vector<uint8_t> sigRaw;
    std::map<std::pair<int, int>, File> files;            // by port and file id
    std::map<int, std::pair<uint64_t, uint64_t>> ports;   // packets, bytes
    uint64_t fileVersion = 0, fileTouch = 0;
    uint64_t pciOk[kChannels] = {}, pciBad[kChannels] = {};
    uint64_t pdus = 0, aasOk = 0, aasBad = 0, pidsOk = 0, pidsBad = 0;
    double lastPsd = -1e9, lastData = -1e9;

    void say(const std::string& s) { if (log) log(s); }

    Program& program(int n) {
        Program& p = programs[n];
        p.info.number = n;
        return p;
    }

    void transfer(std::vector<uint8_t>& pdu, int channel, uint32_t pci) {
        size_t end = pdu.size();
        if (pci == kPciAudioFixed || pci == kPciAudioFixedOpp || pci == kPciFixed) {
            const size_t taken = fixed[channel].push(pdu.data(), pdu.size(), [&](int stream, const uint8_t* p, size_t n) {
                if (stream >= 0 && stream < kMaxFixedStreams) hdlc(fixedHdlc[channel][stream], p, n);
            });
            end -= std::min(taken, end);
        }
        if (pci != kPciFixed) audioPdus(pdu.data(), end);
    }

    void audioPdus(uint8_t* data, size_t n) {
        AudioPdu a;
        for (size_t at = 0; at < n;) {
            if (!parseAudioPdu(data + at, n - at, a) || a.length <= 0) break;
            // zero padding is a valid code word: an all zero header ends the PDUs
            if (std::all_of(data + at, data + at + std::min((size_t)14, n - at), [](uint8_t b) { return b == 0; })) break;
            if (a.codecMode != 15) audioPdu(data + at, a);
            at += (size_t)a.length;
        }
    }

    void audioPdu(const uint8_t* data, const AudioPdu& a) {
        if (a.program < 0 || a.program >= kPrograms || a.streamId < 0 || a.streamId > 3) return;
        pdus++;
        Program& p = program(a.program);
        HdrProgram& info = p.info;
        if (!info.onAir) say("HD Radio: audio of HD" + std::to_string(a.program + 1));
        info.onAir = true;
        info.access = a.access;
        if (a.progType >= 0) info.type = a.progType;
        if (a.streamId == 0) { info.codecMode = a.codecMode; info.blend = a.blend; }
        if (a.encrypted) return;

        if (audio) {
            for (const AudioPacket& k : a.packets)
                if (!k.continued) {
                    audio->align(a.program, a.streamId, (unsigned)(k.seq - 2 * a.latency) & 63u);
                    break;
                }
        }
        size_t bytes = 0;
        int starts = 0;
        for (const AudioPacket& k : a.packets) {
            bytes += (size_t)k.length;
            if (!k.continued) starts++;
            if (!k.unfinished) (k.crcOk ? info.packetsOk : info.packetsBad)++;   // a split packet counts where it ends
            if (!audio) continue;
            const HdcAudio::Shape shape = k.continued ? HdcAudio::HalfBack : k.unfinished ? HdcAudio::HalfFront : HdcAudio::Full;
            audio->push(a.program, a.streamId, (unsigned)k.seq, shape, k.crcOk, data + k.offset, (size_t)k.length);
        }
        if (starts > 0) {
            p.kbps[a.streamId] = (double)bytes * 8 / (starts * (kHdcFrameSamples / kHdcRate)) / 1000;
            info.kbps = p.kbps[0] + p.kbps[1] + p.kbps[2] + p.kbps[3];
        }
        if (a.streamId == 0 && a.psdLength > 0) hdlc(p.psd, data + a.psdOffset, (size_t)a.psdLength);
    }

    void hdlc(HdlcReader& reader, const uint8_t* p, size_t n) {
        reader.push(p, n, [this](const uint8_t* f, size_t len, bool ok) {
            if (!ok) { aasBad++; return; }
            aasOk++;
            AasPacket k;
            if (parseAas(f, len, k)) packet(k);
        });
    }

    void packet(const AasPacket& k) {
        if (ports.size() < kMaxPorts || ports.count(k.port)) {
            ports[k.port].first++;
            ports[k.port].second += k.size;
        }
        if (k.port == kPsdPortMain) tag(0, k.data, k.size);
        else if (k.port >= kPsdPortFirst && k.port <= kPsdPortLast) tag(k.port - kPsdPortFirst + 1, k.data, k.size);
        else if (k.port == kSigPort) guide(k.data, k.size);
        else {
            for (const SigService& s : sig)
                for (const SigService::Comp& c : s.comps)
                    if (!c.audio && c.port == k.port) {
                        lastData = now;
                        if (c.type == kSigTransportLot) fragment(k.port, k.data, k.size);
                        return;
                    }
        }
    }

    void tag(int number, const uint8_t* data, size_t n) {
        PsdTag t;
        if (!parseId3(data, n, t)) return;
        HdrProgram& p = program(number).info;
        lastPsd = now;
        p.psdCount++;
        p.title = t.title; p.artist = t.artist; p.album = t.album; p.genre = t.genre; p.comment = t.comment; p.ufid = t.ufid;
        p.comPrice = t.comPrice; p.comSeller = t.comSeller; p.comDesc = t.comDesc; p.comUrl = t.comUrl; p.comValid = t.comValid;
        if (t.xhdrMime != 0) p.xhdrMime = t.xhdrMime;
        if (t.xhdrDrop) p.xhdrLot = -1;
        else if (t.xhdrLot >= 0) p.xhdrLot = t.xhdrLot;
    }

    void guide(const uint8_t* data, size_t n) {
        if (sigRaw.size() == n && std::equal(sigRaw.begin(), sigRaw.end(), data)) return;
        sigRaw.assign(data, data + n);
        sig = parseSig(data, n);
        say("HD Radio: station information guide, " + std::to_string(sig.size()) + " services");
    }

    void fragment(int port, const uint8_t* data, size_t n) {
        LotFragment f;
        if (!parseLotFragment(data, n, f)) return;
        const std::pair<int, int> key(port, f.lot);
        if (!files.count(key) && files.size() >= kMaxFiles) {   // make room: drop the one heard longest ago
            auto oldest = files.begin();
            for (auto it = files.begin(); it != files.end(); ++it)
                if (it->second.touched < oldest->second.touched) oldest = it;
            files.erase(oldest);
        }
        File& file = files[key];
        file.touched = ++fileTouch;
        file.timeSec = now;
        if (file.object.add(f)) {
            file.version = ++fileVersion;
            say("HD Radio: file received: " + file.object.name());
        }
    }

    // The audio program a guide service stands for, -1 for a data service
    static int programOf(const SigService& s) {
        if (!s.audio) return -1;
        for (const SigService::Comp& c : s.comps)
            if (c.audio) return c.port;
        return s.number - 1;
    }

    void fill(HdrTelemetry& t) const {
        sis.fill(t);
        t.pidsOk = pidsOk; t.pidsBad = pidsBad;
        t.pduCount = pdus;
        t.aasPackets = aasOk; t.aasBad = aasBad;
        t.psdSeen = now - lastPsd < kLampSec;
        t.dataSeen = now - lastData < kLampSec;
        t.dataValid = pidsOk > 0 || pdus > 0;

        std::map<int, HdrProgram> list;
        for (const auto& p : programs) list[p.first] = p.second.info;
        auto entry = [&list](int n) -> HdrProgram& {
            HdrProgram& p = list[n];
            p.number = n;
            return p;
        };
        for (const auto& a : sis.audio()) {
            if (a.first < 0 || a.first >= kPrograms) continue;
            HdrProgram& p = entry(a.first);
            p.inSis = true;
            if (p.type < 0) p.type = a.second.type;
            if (!p.onAir) p.access = a.second.access;
            p.soundExp = a.second.soundExp;
        }

        t.dataServices.clear();
        for (const SigService& s : sig) {
            const int number = programOf(s);
            HdrProgram* p = nullptr;
            if (number >= 0 && number < kPrograms) {
                p = &entry(number);
                p->name = s.name;
                p->inSig = true;
            }
            for (const SigService::Comp& c : s.comps) {
                if (c.audio) continue;
                if (p && c.mime == kMimeStationLogo) p->logoPort = c.port;
                if (p && c.mime == kMimePrimaryImage) p->artPort = c.port;
                HdrDataService d;
                d.fromSig = true;
                d.service = s.number;
                d.name = s.name;
                d.program = p ? number : -1;
                d.port = c.port;
                d.aasType = c.type;
                d.mime = c.mime;
                d.sdType = c.sdType;
                const auto count = ports.find(c.port);
                if (count != ports.end()) { d.packets = count->second.first; d.bytes = count->second.second; }
                t.dataServices.push_back(std::move(d));
            }
        }
        for (const SisConfig::Dsd& s : sis.data()) {
            bool listed = false;
            for (HdrDataService& d : t.dataServices)
                if (d.sdType == s.type) {
                    d.sisMime = s.mime;
                    listed = true;
                }
            if (listed) continue;
            HdrDataService d;
            d.sdType = s.type;
            d.sisMime = s.mime;
            t.dataServices.push_back(std::move(d));
        }
        t.programs.clear();
        for (auto& p : list) t.programs.push_back(std::move(p.second));

        std::vector<std::pair<uint64_t, HdrLotInfo>> order;
        for (const auto& f : files) {
            const LotObject& o = f.second.object;
            HdrLotInfo i;
            i.port = f.first.first;
            i.lot = f.first.second;
            i.name = o.name();
            i.mime = o.mime();
            i.size = o.size();
            i.have = o.have();
            i.complete = o.complete();
            i.version = f.second.version;
            i.timeSec = f.second.timeSec;
            order.emplace_back(f.second.touched, std::move(i));
        }
        std::sort(order.begin(), order.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
        t.lots.clear();
        for (auto& o : order) t.lots.push_back(std::move(o.second));
        t.lotVersion = fileVersion;
    }
};

L2Decoder::L2Decoder() : p_(new Impl) {}
L2Decoder::~L2Decoder() = default;

void L2Decoder::reset() {
    std::unique_ptr<Impl> fresh(new Impl);
    fresh->log = std::move(p_->log);
    fresh->audio = p_->audio;
    p_ = std::move(fresh);
}

void L2Decoder::resetTransport() {
    for (auto& p : p_->programs) p.second.psd.reset();
    for (int c = 0; c < kChannels; c++) {
        p_->fixed[c].reset();
        for (HdlcReader& r : p_->fixedHdlc[c]) r.reset();
    }
}

void L2Decoder::setLog(std::function<void(const std::string&)> cb) { p_->log = std::move(cb); }
void L2Decoder::setTime(double sec) { p_->now = sec; }
void L2Decoder::setAudio(HdcAudio* a) { p_->audio = a; }

void L2Decoder::pushPids(const uint8_t* bits) {
    uint8_t ordered[kSisBits];
    pidsReorder(bits, ordered);
    (p_->sis.push(ordered) ? p_->pidsOk : p_->pidsBad)++;
}

void L2Decoder::pushTransfer(const uint8_t* bits, int lenBits, int channel) {
    const int c = clampChannel(channel);
    std::vector<uint8_t> pdu;
    uint32_t received = 0, sequence = 0;
    PciLayout layout;
    if (!pciLayout(lenBits, layout) || !unpackTransfer(bits, lenBits, pdu, received) || matchPci(received, layout.count, sequence) < 0) {
        p_->pciBad[c]++;
        return;
    }
    p_->pciOk[c]++;
    p_->transfer(pdu, c, sequence);
}

void L2Decoder::fill(HdrTelemetry& t) const { p_->fill(t); }

bool L2Decoder::lotBytes(int port, int lot, std::vector<uint8_t>& out) const {
    const auto it = p_->files.find(std::make_pair(port, lot));
    if (it == p_->files.end() || !it->second.object.complete()) return false;
    out = it->second.object.bytes();
    return true;
}

void L2Decoder::lot(int port, const uint8_t* p, size_t n) { p_->fragment(port, p, n); }
uint64_t L2Decoder::pciOk(int channel) const { return p_->pciOk[clampChannel(channel)]; }
uint64_t L2Decoder::pciBad(int channel) const { return p_->pciBad[clampChannel(channel)]; }

}} // namespace dect2::hdr
