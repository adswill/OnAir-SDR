// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/kaalm/framing.h"
#include <algorithm>
#include <cstring>

namespace dect2::kaalm {

uint16_t crc16(const uint8_t* d, size_t n, uint16_t crc) {
    for (size_t i = 0; i < n; i++) {
        crc ^= (uint16_t)d[i] << 8;
        for (int b = 0; b < 8; b++) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

namespace {
void put32(uint8_t* d, uint32_t v) { for (int i = 0; i < 4; i++) d[i] = (uint8_t)(v >> (24 - 8 * i)); }
uint32_t get32(const uint8_t* d) { return (uint32_t)d[0] << 24 | (uint32_t)d[1] << 16 | (uint32_t)d[2] << 8 | d[3]; }
void put16(uint8_t* d, uint16_t v) { d[0] = (uint8_t)(v >> 8); d[1] = (uint8_t)v; }
uint16_t get16(const uint8_t* d) { return (uint16_t)(d[0] << 8 | d[1]); }
void putStr(uint8_t* d, const std::string& s, size_t n) {
    std::memset(d, 0, n);
    std::memcpy(d, s.data(), std::min(n, s.size()));
}
std::string getStr(const uint8_t* d, size_t n) {
    size_t l = 0;
    while (l < n && d[l]) l++;
    return std::string((const char*)d, l);
}
void addItem(std::vector<MetaChunk>& out, MetaItem item, const std::vector<uint8_t>& bytes, size_t chunk) {
    const size_t total = std::min<size_t>(bytes.size(), 255);
    for (size_t off = 0; off < total; off += chunk) {
        MetaChunk c;
        c.item = item;
        c.total = (uint8_t)total;
        c.offset = (uint8_t)off;
        c.len = (uint8_t)std::min(chunk, total - off);
        std::memcpy(c.data, &bytes[off], c.len);
        out.push_back(c);
    }
}
std::vector<uint8_t> bytesOf(const std::string& s, size_t maxLen) { return std::vector<uint8_t>(s.begin(), s.begin() + std::min(s.size(), maxLen)); }
}  // namespace

std::vector<MetaChunk> metadataChunks(const StationMetadata& m, size_t chunkBytes) {
    const size_t ck = std::max<size_t>(1, std::min(chunkBytes, kMetaChunkPayload));
    std::vector<MetaChunk> out;
    addItem(out, MetaItem::StationName, bytesOf(m.stationName, 16), ck);
    addItem(out, MetaItem::Callsign, bytesOf(m.callsign, 12), ck);
    addItem(out, MetaItem::NowPlaying, bytesOf(m.nowPlaying, 64), ck);
    addItem(out, MetaItem::Bio, bytesOf(m.bio, 200), ck);
    std::vector<uint8_t> cl(4, ' ');
    for (size_t i = 0; i < 2 && i < m.country.size(); i++) cl[i] = (uint8_t)m.country[i];
    for (size_t i = 0; i < 2 && i < m.language.size(); i++) cl[2 + i] = (uint8_t)m.language[i];
    if (!m.country.empty() || !m.language.empty()) addItem(out, MetaItem::CountryLanguage, cl, ck);
    std::vector<uint8_t> af;
    for (size_t i = 0; i < m.alternateFrequenciesHz.size() && i < 8; i++) {
        const uint32_t khz = m.alternateFrequenciesHz[i] / 1000;
        af.push_back((uint8_t)(khz >> 16)); af.push_back((uint8_t)(khz >> 8)); af.push_back((uint8_t)khz);
    }
    addItem(out, MetaItem::AltFreq, af, ck);
    return out;
}

void MetadataAssembler::add(const MetaChunk& c) {
    const int i = (int)c.item;
    if (i < 1 || i > 6 || c.len == 0 || (size_t)c.offset + c.len > c.total) return;
    if (buf_[i].size() != c.total) buf_[i].assign(c.total, '\0');
    std::memcpy(&buf_[i][c.offset], c.data, c.len);
}

const StationMetadata& MetadataAssembler::metadata() const {
    md_ = StationMetadata();
    md_.stationName = getStr((const uint8_t*)buf_[1].data(), buf_[1].size());
    md_.callsign = getStr((const uint8_t*)buf_[2].data(), buf_[2].size());
    md_.nowPlaying = getStr((const uint8_t*)buf_[3].data(), buf_[3].size());
    md_.bio = getStr((const uint8_t*)buf_[4].data(), buf_[4].size());
    if (buf_[5].size() == 4) {
        md_.country = std::string(buf_[5].substr(0, 2));
        md_.language = std::string(buf_[5].substr(2, 2));
    }
    for (size_t i = 0; i + 2 < buf_[6].size(); i += 3)
        md_.alternateFrequenciesHz.push_back(1000u * ((uint32_t)(uint8_t)buf_[6][i] << 16 | (uint32_t)(uint8_t)buf_[6][i + 1] << 8 | (uint8_t)buf_[6][i + 2]));
    return md_;
}

// Control block bytes: 0-1 sync "KM", 2 profile, 3 slot, 4 slots, 5 audio layers, 6 channels, 7-10 superframe, 11-14 UTC,
// 15-16 picture bytes, 17-32 slot name, 33-44 callsign, 45-80 metadata chunk (item, total, offset, len, 32 data), 81-83 zero,
// 84-85 CRC-16 of bytes 0-83.
std::array<uint8_t, kControlBytes> ControlBlock::pack() const {
    std::array<uint8_t, kControlBytes> d{};
    d[0] = 'K'; d[1] = 'M';
    d[2] = profile; d[3] = slot; d[4] = slots; d[5] = audioLayers; d[6] = audioChannels;
    put32(&d[7], superframe);
    put32(&d[11], utcSeconds);
    put16(&d[15], pictureBytes);
    putStr(&d[17], slotName, 16);
    putStr(&d[33], callsign, 12);
    d[45] = (uint8_t)meta.item; d[46] = meta.total; d[47] = meta.offset; d[48] = meta.len;
    std::memcpy(&d[49], meta.data, kMetaChunkPayload);
    put16(&d[84], crc16(d.data(), 84));
    return d;
}

bool ControlBlock::unpack(const uint8_t* d, ControlBlock& o) {
    if (d[0] != 'K' || d[1] != 'M' || crc16(d, 84) != get16(&d[84])) return false;
    o.profile = d[2]; o.slot = d[3]; o.slots = d[4]; o.audioLayers = d[5]; o.audioChannels = d[6];
    o.superframe = get32(&d[7]);
    o.utcSeconds = get32(&d[11]);
    o.pictureBytes = get16(&d[15]);
    o.slotName = getStr(&d[17], 16);
    o.callsign = getStr(&d[33], 12);
    o.meta = MetaChunk();
    o.meta.item = (MetaItem)d[45]; o.meta.total = d[46]; o.meta.offset = d[47];
    o.meta.len = (uint8_t)std::min<int>(d[48], (int)kMetaChunkPayload);
    std::memcpy(o.meta.data, &d[49], kMetaChunkPayload);
    return true;
}

std::array<uint8_t, kCompactControlBytes> ControlBlock::packCompact() const {
    std::array<uint8_t, kCompactControlBytes> d{};
    d[0] = 0xA5; d[1] = profile;
    d[2] = (uint8_t)(superframe >> 16); d[3] = (uint8_t)(superframe >> 8); d[4] = (uint8_t)superframe;
    d[5] = (uint8_t)(((unsigned)meta.item & 15) << 4 | (meta.len & 15)); d[6] = meta.total; d[7] = meta.offset;
    std::memcpy(&d[8], meta.data, 8);
    put16(&d[16], crc16(d.data(), 16));
    return d;
}

bool ControlBlock::unpackCompact(const uint8_t* d, ControlBlock& o) {
    if (d[0] != 0xA5 || crc16(d, 16) != get16(&d[16])) return false;
    o = ControlBlock();
    o.profile = d[1]; o.slot = 0; o.slots = 1; o.audioChannels = 1;
    o.superframe = (uint32_t)d[2] << 16 | (uint32_t)d[3] << 8 | d[4];
    o.meta.item = (MetaItem)(d[5] >> 4); o.meta.len = (uint8_t)std::min<int>(d[5] & 15, 8); o.meta.total = d[6]; o.meta.offset = d[7];
    std::memcpy(o.meta.data, &d[8], 8);
    return true;
}

void scheduleMetadataCompact(const std::vector<MetaChunk>& all, uint32_t sf, ControlBlock& cb, const std::vector<MetaChunk>& guide) {
    if (!guide.empty() && (sf % 8 == 3 || sf % 8 == 7)) {
        cb.meta = guide[((size_t)(sf / 8) * 2 + (sf % 8 == 7)) % guide.size()];
        return;
    }
    std::vector<const MetaChunk*> pri, np, other;
    for (const auto& c : all)
        (c.item == MetaItem::NowPlaying ? np : (c.item == MetaItem::StationName || c.item == MetaItem::Callsign || c.item == MetaItem::CountryLanguage) ? pri : other).push_back(&c);
    cb.meta = MetaChunk();
    const uint32_t q = sf / 4;
    const std::vector<const MetaChunk*>* order[3];
    uint32_t idx[3];
    if (sf % 2 == 0) { order[0] = &pri; idx[0] = q * 2 + (sf % 4 == 2); order[1] = &np; idx[1] = q; order[2] = &other; idx[2] = q; }
    else if (sf % 4 == 1) { order[0] = &np; idx[0] = q; order[1] = &other; idx[1] = q; order[2] = &pri; idx[2] = q; }
    else { order[0] = &other; idx[0] = q; order[1] = &np; idx[1] = q; order[2] = &pri; idx[2] = q; }
    for (int i = 0; i < 3; i++)
        if (!order[i]->empty()) { cb.meta = *(*order[i])[idx[i] % order[i]->size()]; return; }
}

void scheduleMetadata(const std::vector<MetaChunk>& all, uint32_t sf, ControlBlock& cb, const std::vector<MetaChunk>& guide) {
    if (!guide.empty() && sf % 4 >= 2) {
        cb.meta = guide[((size_t)(sf / 4) * 2 + (sf % 4 - 2)) % guide.size()];
        return;
    }
    std::vector<const MetaChunk*> np, other;
    for (const auto& c : all) (c.item == MetaItem::NowPlaying ? np : other).push_back(&c);
    cb.meta = MetaChunk();
    cb.meta.len = 0;
    const uint32_t k = guide.empty() ? sf / 2 : sf / 4;   // with a guide the now-playing and other lanes are every 4th superframe
    if ((sf % 2 == 0 && !np.empty()) || other.empty()) {
        if (!np.empty()) cb.meta = *np[k % np.size()];
    } else {
        cb.meta = *other[k % other.size()];
    }
}

std::vector<std::array<uint8_t, kPictureRecordBytes>> pictureRecords(const std::vector<Picture>& pics) {
    std::vector<std::array<uint8_t, kPictureRecordBytes>> out;
    auto finish = [&](std::array<uint8_t, kPictureRecordBytes>& r) {
        put16(&r[kPictureRecordBytes - 2], crc16(r.data(), kPictureRecordBytes - 2));
        out.push_back(r);
    };
    for (const auto& pic : pics) {
        const size_t count = (pic.data.size() + kPictureChunkBytes - 1) / kPictureChunkBytes;
        std::array<uint8_t, kPictureRecordBytes> r{};
        put16(&r[0], pic.id); put16(&r[2], kPictureInfoIndex); put16(&r[4], (uint16_t)count);
        putStr(&r[6], pic.title, 64);
        putStr(&r[70], pic.linkText, 64);
        r[134] = pic.contentType;
        r[135] = pic.displaySeconds & 15;
        put32(&r[136], (uint32_t)pic.data.size());
        finish(r);
        for (size_t i = 0; i < count; i++) {
            std::array<uint8_t, kPictureRecordBytes> d{};
            put16(&d[0], pic.id); put16(&d[2], (uint16_t)i); put16(&d[4], (uint16_t)count);
            const size_t n = std::min(kPictureChunkBytes, pic.data.size() - i * kPictureChunkBytes);
            std::memcpy(&d[6], &pic.data[i * kPictureChunkBytes], n);
            finish(d);
        }
    }
    return out;
}

bool parsePictureRecord(const uint8_t* d, PictureRecord& o) {
    if (crc16(d, kPictureRecordBytes - 2) != get16(&d[kPictureRecordBytes - 2])) return false;
    o.id = get16(&d[0]); o.index = get16(&d[2]); o.count = get16(&d[4]);
    std::memcpy(o.data.data(), &d[6], kPictureChunkBytes);
    return true;
}

PictureAssembler::Entry& PictureAssembler::entry(uint16_t id) {
    for (auto& e : e_) if (e.first == id) return e.second;
    e_.emplace_back(id, Entry());
    return e_.back().second;
}

bool PictureAssembler::addRecord(const uint8_t* rec) {
    PictureRecord r;
    if (!parsePictureRecord(rec, r) || r.count == 0 || r.count > 4096) return false;
    Entry& e = entry(r.id);
    if (e.count != 0 && e.count != r.count) {   // the picture changed under the same id
        e = Entry();
        done_.erase(std::remove(done_.begin(), done_.end(), r.id), done_.end());
    }
    bool was = e.complete();
    if (e.count == 0) { e.count = r.count; e.chunks.assign(r.count, {}); e.have.assign(r.count, 0); }
    if (r.index == kPictureInfoIndex) {
        const uint32_t size = get32(&rec[136]);
        if (e.haveInfo && size != e.size) {   // new content, same chunk count: start over
            const uint16_t id = r.id;
            was = false;
            e = Entry();
            done_.erase(std::remove(done_.begin(), done_.end(), id), done_.end());
            e.count = r.count; e.chunks.assign(r.count, {}); e.have.assign(r.count, 0);
        }
        e.haveInfo = true;
        e.size = size;
        e.pic.id = r.id;
        e.pic.title = getStr(&rec[6], 64);
        e.pic.linkText = getStr(&rec[70], 64);
        e.pic.contentType = rec[134];
        e.pic.displaySeconds = rec[135] & 15;
    } else if (r.index < r.count && !e.have[r.index]) {
        e.chunks[r.index] = r.data;
        e.have[r.index] = 1;
        e.got++;
    }
    if (!was && e.complete() && e.size <= (uint32_t)e.count * kPictureChunkBytes) {
        done_.push_back(r.id);
        return true;
    }
    return false;
}

std::vector<Picture> PictureAssembler::pictures() const {
    std::vector<Picture> out;
    for (uint16_t id : done_)
        for (const auto& pr : e_) {
            if (pr.first != id) continue;
            const Entry& e = pr.second;
            Picture p = e.pic;
            p.data.clear();
            for (const auto& c : e.chunks) p.data.insert(p.data.end(), c.begin(), c.end());
            p.data.resize(e.size);
            out.push_back(std::move(p));
        }
    return out;
}

SlotPayloadLayout slotPayloadLayout(const BroadcastProfile& p, const SlotBudget& b) {
    SlotPayloadLayout l;
    l.total = b.infoBytes;
    l.controlOff = 0;
    l.audioOff = p.controlBytes();
    ProfileInfo pi;
    if (p.audioLayers > 0) {
        pi = profileInfo(codecConfigFor(p, 2));
        for (int i = 0; i < p.audioLayers; i++) {
            l.layerLen[i] = (size_t)pi.layerBytes[i] * (size_t)p.groupsPerSuperframe();
            l.audioBytes += l.layerLen[i];
        }
    }
    // strict placement: control + layer 0 in level 0, each further layer at the start of the first level that holds it whole
    // and lies at or above the level of the previous layer
    {
        std::vector<size_t> start, cap;
        size_t o = 0;
        for (const auto& lv : b.levels) { start.push_back(o); cap.push_back(lv.infoBytes); o += lv.infoBytes; }
        std::vector<size_t> used(cap.size(), 0);
        bool ok = !cap.empty() && cap[0] >= p.controlBytes();
        if (ok) used[0] = p.controlBytes();
        size_t lvl = 0;
        for (int i = 0; ok && i < p.audioLayers; i++) {
            if (i == 0 && used[0] + l.layerLen[0] > cap[0]) { ok = false; break; }
            while (lvl < cap.size() && used[lvl] + l.layerLen[i] > cap[lvl]) lvl++;
            if (lvl >= cap.size()) { ok = false; break; }
            l.layerOff[i] = start[lvl] + used[lvl];
            used[lvl] += l.layerLen[i];
        }
        if (ok) {
            l.strict = true;
            l.fits = true;
            for (size_t v = 0; v < cap.size(); v++)
                for (size_t r = 0; !p.autoLayers && used[v] + kPictureRecordBytes <= cap[v]; r++) {
                    l.pictureRecOff.push_back(start[v] + used[v]);
                    used[v] += kPictureRecordBytes;
                }
            l.pictureBytes = l.pictureRecOff.size() * kPictureRecordBytes;
            l.pictureOff = l.pictureRecOff.empty() ? l.total : l.pictureRecOff[0];
            return l;
        }
    }
    l.pictureOff = l.audioOff + l.audioBytes;
    l.fits = l.total >= l.pictureOff;
    size_t o = l.audioOff;
    for (int i = 0; i < p.audioLayers; i++) { l.layerOff[i] = o; o += l.layerLen[i]; }
    if (l.fits) {
        l.pictureBytes = (l.total - l.pictureOff) / kPictureRecordBytes * kPictureRecordBytes;
        for (size_t r = 0; r < l.pictureBytes; r += kPictureRecordBytes) l.pictureRecOff.push_back(l.pictureOff + r);
    }
    return l;
}

std::vector<std::vector<uint8_t>> splitIntoLevels(const std::vector<uint8_t>& payload, const SlotBudget& b) {
    std::vector<std::vector<uint8_t>> out;
    size_t off = 0;
    for (const auto& lp : b.levels) {
        std::vector<uint8_t> v(lp.infoBytes, 0xFF);
        for (size_t i = 0; i < lp.infoBytes && off + i < payload.size(); i++) v[i] = payload[off + i];
        out.push_back(std::move(v));
        off += lp.infoBytes;
    }
    return out;
}

std::vector<uint8_t> joinLevels(const std::vector<std::vector<uint8_t>>& levels) {
    std::vector<uint8_t> out;
    for (const auto& v : levels) out.insert(out.end(), v.begin(), v.end());
    return out;
}

std::vector<uint8_t> packAudio(const std::vector<std::vector<Packet>>& groups, int layers) {
    std::vector<uint8_t> out;
    for (int l = 0; l < layers; l++)
        for (const auto& g : groups) out.insert(out.end(), g[l].begin(), g[l].end());
    return out;
}

void unpackAudio(const uint8_t* d, size_t n, const ProfileInfo& info, int layers, int groups, std::vector<std::vector<Packet>>& out) {
    out.assign(groups, std::vector<Packet>(layers));
    size_t off = 0;
    for (int l = 0; l < layers; l++)
        for (int g = 0; g < groups; g++) {
            const size_t sz = (size_t)info.layerBytes[l];
            if (off + sz <= n) out[g][l].assign(d + off, d + off + sz);
            off += sz;
        }
}

}  // namespace dect2::kaalm
