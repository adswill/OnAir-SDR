// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/atsc3/atsc3_mmtp.h"
#include <cstdint>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <map>
#include <mutex>
#include <set>

namespace dect2 {
namespace atsc3 {
namespace {

// A bounds-checked big-endian reader: past the end it returns zeros and stays failed.
struct Reader {
    const uint8_t* p;
    size_t n, at = 0;
    bool ok = true;
    Reader(const uint8_t* data, size_t size) : p(data), n(size) {}
    size_t left() const { return n - at; }
    const uint8_t* take(size_t k) {
        if (!ok || k > n - at) { ok = false; return nullptr; }
        const uint8_t* r = p + at;
        at += k;
        return r;
    }
    uint64_t num(int bytes) {
        const uint8_t* b = take((size_t)bytes);
        uint64_t v = 0;
        for (int i = 0; b && i < bytes; i++) v = v << 8 | b[i];
        return v;
    }
    uint32_t u8() { return (uint32_t)num(1); }
    uint32_t u16() { return (uint32_t)num(2); }
    uint32_t u32() { return (uint32_t)num(4); }
    std::string str(size_t k) {
        const uint8_t* b = take(k);
        return b ? std::string((const char*)b, k) : std::string();
    }
};

void put(std::vector<uint8_t>& o, uint64_t v, int bytes) {
    for (int i = bytes - 1; i >= 0; i--) o.push_back((uint8_t)(v >> (8 * i)));
}
void append(std::vector<uint8_t>& o, const uint8_t* d, size_t n) { o.insert(o.end(), d, d + n); }

// ---- ISO BMFF boxes (ISO/IEC 14496-12)
struct Box {
    std::string type;
    const uint8_t* start;
    const uint8_t* body;
    size_t size, bodySize;
};
// The boxes that lie whole inside the range. A final mdat may announce more than is there (only its header travels with a moof).
bool boxes(const uint8_t* d, size_t n, std::vector<Box>& out) {
    out.clear();
    size_t at = 0;
    while (n - at >= 8) {
        Reader r(d + at, n - at);
        uint64_t size = r.u32();
        const std::string type = r.str(4);
        if (size == 1) size = r.num(8);
        else if (size == 0) size = n - at;
        if (!r.ok || size < r.at) return false;
        if (size > n - at) {
            if (type != "mdat") return false;
            size = n - at;
        }
        out.push_back({type, d + at, d + at + r.at, (size_t)size, (size_t)size - r.at});
        at += (size_t)size;
    }
    return at == n;
}
const Box* find(const std::vector<Box>& v, const char* type) {
    for (const Box& b : v) if (b.type == type) return &b;
    return nullptr;
}
bool child(const Box& parent, const char* type, Box& out) {
    std::vector<Box> v;
    if (!boxes(parent.body, parent.bodySize, v)) return false;
    const Box* b = find(v, type);
    if (b) out = *b;
    return b != nullptr;
}
std::vector<uint8_t> box(const char* type, const std::vector<uint8_t>& body) {
    std::vector<uint8_t> o;
    o.reserve(body.size() + 8);
    put(o, body.size() + 8, 4);
    append(o, (const uint8_t*)type, 4);
    append(o, body.data(), body.size());
    return o;
}
void addBox(std::vector<uint8_t>& to, const char* type, const std::vector<uint8_t>& body) {
    const std::vector<uint8_t> b = box(type, body);
    append(to, b.data(), b.size());
}

struct Track { uint32_t id = 0, timescale = 0; std::string handler; int nalLengthSize = 0, maxTemporalId = -1; };

void readHevcConfig(const Box& minf, Track& t) {
    Box stbl, stsd;
    if (!child(minf, "stbl", stbl) || !child(stbl, "stsd", stsd) || stsd.bodySize < 8) return;
    std::vector<Box> entries, inner;
    if (!boxes(stsd.body + 8, stsd.bodySize - 8, entries)) return;
    constexpr size_t kVisualEntry = 78;   // the fixed fields of a VisualSampleEntry
    for (const Box& e : entries) {
        if (e.bodySize <= kVisualEntry || !boxes(e.body + kVisualEntry, e.bodySize - kVisualEntry, inner)) continue;
        const Box* c = find(inner, "hvcC");
        if (!c || c->bodySize < 22) continue;
        t.nalLengthSize = (c->body[21] & 3) + 1;
        const int layers = (c->body[21] >> 3) & 7;
        t.maxTemporalId = layers ? layers - 1 : -1;
    }
}

bool readTrack(const Box& trak, Track& t) {
    Box tkhd, mdia, mdhd, hdlr, minf;
    if (!child(trak, "tkhd", tkhd) || !child(trak, "mdia", mdia) || !child(mdia, "mdhd", mdhd) || !child(mdia, "hdlr", hdlr)) return false;
    auto after = [](const Box& b) {   // the field that follows the two times, whose width depends on the version
        Reader r(b.body, b.bodySize);
        const int version = (int)r.u8();
        r.take(3 + (version == 1 ? 16 : 8));
        const uint32_t v = r.u32();
        return r.ok ? v : 0u;
    };
    t.id = after(tkhd);
    t.timescale = after(mdhd);
    if (hdlr.bodySize < 12) return false;
    t.handler.assign((const char*)hdlr.body + 8, 4);
    if (child(mdia, "minf", minf)) readHevcConfig(minf, t);
    return t.id != 0;
}

}  // namespace

// ---- packets
bool parseMmtpPacket(const uint8_t* data, size_t size, MmtpPacket& p) {
    p = MmtpPacket();
    Reader r(data, size);
    const uint32_t b0 = r.u8(), b1 = r.u8();
    p.version = (int)(b0 >> 6);
    if (p.version > 1) return false;
    p.counterFlag = b0 & 0x20;
    p.fecType = (int)((b0 >> 3) & 3);
    p.extensionFlag = b0 & (p.version ? 0x04 : 0x02);
    p.rap = b0 & (p.version ? 0x02 : 0x01);
    p.type = (int)(b1 & (p.version ? 0x0F : 0x3F));
    p.packetId = (uint16_t)r.u16();
    p.timestamp = r.u32();
    p.sequence = r.u32();
    if (p.counterFlag) p.counter = r.u32();
    if (p.version == 1) r.take(2);
    if (p.extensionFlag) {
        r.u16();
        r.take(r.u16());
    }
    if (!r.ok) return false;
    p.payloadSize = r.left();
    p.payload = data + r.at;
    return true;
}

std::vector<uint8_t> makeMmtpPacket(const MmtpPacket& p, const std::vector<uint8_t>& payload, const std::vector<uint8_t>& ext) {
    std::vector<uint8_t> o;
    const bool v1 = p.version == 1;
    o.push_back((uint8_t)(p.version << 6 | (p.counterFlag ? 0x20 : 0) | (p.fecType & 3) << 3 | (p.extensionFlag ? (v1 ? 0x04 : 0x02) : 0) |
                          (p.rap ? (v1 ? 0x02 : 0x01) : 0)));
    o.push_back((uint8_t)(p.type & (v1 ? 0x0F : 0x3F)));
    put(o, p.packetId, 2);
    put(o, p.timestamp, 4);
    put(o, p.sequence, 4);
    if (p.counterFlag) put(o, p.counter, 4);
    if (v1) put(o, 0, 2);
    if (p.extensionFlag) {
        put(o, 0, 2);
        put(o, ext.size(), 2);
        append(o, ext.data(), ext.size());
    }
    append(o, payload.data(), payload.size());
    return o;
}

bool parseMpuPayload(const uint8_t* data, size_t size, MpuPayload& m) {
    m = MpuPayload();
    Reader head(data, size);
    const size_t length = head.u16();
    const uint8_t* body = head.take(length);   // anything after it (a FEC payload id) is not ours
    if (!body) return false;
    Reader r(body, length);
    const uint32_t b = r.u8();
    m.fragmentType = (int)(b >> 4);
    m.timed = b & 0x08;
    m.fragmentation = (int)((b >> 1) & 3);
    m.aggregated = b & 1;
    m.fragmentCounter = (int)r.u8();
    m.mpuSequence = r.u32();
    if (!r.ok || (m.aggregated && m.fragmentation)) return false;
    if (!m.aggregated) {
        const size_t n = r.left();
        m.units.push_back({r.take(n), n});
        return true;
    }
    while (r.left()) {
        const size_t n = r.u16();
        const uint8_t* u = r.take(n);
        if (!u) return false;
        m.units.push_back({u, n});
    }
    return !m.units.empty();
}

bool parseMfuHeader(const uint8_t* data, size_t size, MfuHeader& h) {
    Reader r(data, size);
    h.fragmentSequence = r.u32();
    h.sample = r.u32();
    h.offset = r.u32();
    h.priority = (int)r.u8();
    h.dependencyCounter = (int)r.u8();
    return r.ok;
}

// ---- signalling
bool parseSignallingMessages(const uint8_t* data, size_t size, bool aggregated, bool longLength, std::vector<SignallingMessage>& out) {
    out.clear();
    auto one = [&out](const uint8_t* d, size_t n) {
        Reader r(d, n);
        SignallingMessage m;
        m.id = (int)r.u16();
        m.version = (int)r.u8();
        // the PA message (0) and the MPI messages (1 to 0x10) have a 32-bit length, the others 16 bits
        const size_t len = (size_t)r.num(m.id <= 0x10 ? 4 : 2);
        const uint8_t* body = r.take(len);
        if (!body) return false;
        m.payload.assign(body, body + len);
        out.push_back(std::move(m));
        return true;
    };
    if (!aggregated) return one(data, size);
    Reader r(data, size);
    while (r.left()) {
        const size_t n = (size_t)r.num(longLength ? 4 : 2);
        const uint8_t* d = r.take(n);
        if (!d || !one(d, n)) return false;
    }
    return !out.empty();
}

namespace {

bool readDescriptors(const uint8_t* d, size_t n, MmtpAsset& a) {
    Reader r(d, n);
    while (r.left()) {
        const uint32_t tag = r.u16();
        const size_t len = (size_t)r.num(tag >= 0x4000 && tag < 0x7000 ? 2 : tag >= 0x7000 && tag < 0x8000 ? 4 : 1);
        const uint8_t* body = r.take(len);
        if (!body) return false;
        if (tag != 0x0001) continue;   // MPU_timestamp_descriptor
        Reader t(body, len);
        while (t.left() >= 12) {
            const uint32_t seq = t.u32();
            a.mpuTimes.push_back({seq, t.num(8)});
        }
    }
    return true;
}

// One MMT_general_location_info; only a packet id of this flow (type 0) is of use here.
bool readLocation(Reader& r, MmtpAsset& a) {
    switch (r.u8()) {
    case 0: { const uint32_t pid = r.u16(); if (r.ok) a.packetIds.push_back((uint16_t)pid); break; }
    case 1: r.take(4 + 4 + 2 + 2); break;
    case 2: r.take(16 + 16 + 2 + 2); break;
    case 3: r.take(2 + 2 + 2); break;
    case 4: r.take(16 + 16 + 2 + 2); break;
    case 5: r.take(r.u8()); break;
    default: return false;
    }
    return r.ok;
}

}  // namespace

bool parseMpTable(const uint8_t* data, size_t size, MpTable& t) {
    t = MpTable();
    Reader head(data, size);
    t.tableId = (int)head.u8();
    t.version = (int)head.u8();
    const size_t length = head.u16();
    const uint8_t* body = head.take(length);
    if (!body || t.tableId < 0x11 || t.tableId > 0x20) return false;
    Reader r(body, length);
    t.mode = (int)(r.u8() & 3);
    if (t.tableId == 0x20 || t.tableId == 0x11) {   // the complete table and the first subset name the package
        t.packageId = r.str(r.u8());
        r.take(r.u16());
    }
    const uint32_t count = r.u8();
    for (uint32_t i = 0; r.ok && i < count; i++) {
        MmtpAsset a;
        r.u8();     // identifier_type
        r.u32();    // asset_id_scheme
        a.id = r.str(r.u32());
        a.type = r.str(4);
        if (r.u8() & 1) {   // asset_clock_relation_flag
            r.u8();
            if (r.u8() & 1) r.u32();
        }
        const uint32_t locations = r.u8();
        for (uint32_t k = 0; r.ok && k < locations; k++)
            if (!readLocation(r, a)) return false;
        const size_t len = r.u16();
        const uint8_t* d = r.take(len);
        if (!d || !readDescriptors(d, len, a)) return false;
        t.assets.push_back(std::move(a));
    }
    return r.ok;
}

std::string assetKind(const std::string& type) {
    for (const char* v : {"hvc1", "hev1", "avc1", "avc3", "vvc1", "vvi1"}) if (type == v) return "video";
    for (const char* v : {"ac-4", "mp4a", "mhm1", "mhm2", "ac-3", "ec-3"}) if (type == v) return "audio";
    for (const char* v : {"stpp", "wvtt"}) if (type == v) return "subtitles";
    return type;
}

// ---- MPU metadata
bool readMpuMetadata(const uint8_t* data, size_t size, MpuInit& out) {
    out = MpuInit();
    std::vector<Box> top, inMoov, inMvex;
    if (!boxes(data, size, top)) return false;
    const Box* ftyp = find(top, "ftyp");
    const Box* moov = find(top, "moov");
    if (!ftyp || !moov || !boxes(moov->body, moov->bodySize, inMoov)) return false;
    std::vector<std::pair<Track, const Box*>> tracks;
    for (const Box& b : inMoov) {
        Track t;
        if (b.type != "trak" || !readTrack(b, t)) continue;
        if (t.handler == "hint") out.hintTrackId = t.id;
        else tracks.push_back({t, &b});
    }
    if (tracks.empty()) return false;
    size_t pick = 0;
    for (size_t i = 0; i < tracks.size(); i++)
        if (tracks[i].first.handler == "vide" || tracks[i].first.handler == "soun") { pick = i; break; }
    const Track& media = tracks[pick].first;
    out.handler = media.handler;
    out.trackId = media.id;
    out.timescale = media.timescale;
    out.nalLengthSize = media.nalLengthSize;
    out.maxTemporalId = media.maxTemporalId;

    std::vector<uint8_t> newMoov;
    for (const Box& b : inMoov) {
        if (b.type == "trak") {
            if (&b == tracks[pick].second) append(newMoov, b.start, b.size);
        } else if (b.type == "mvex") {
            if (!boxes(b.body, b.bodySize, inMvex)) return false;
            std::vector<uint8_t> mvex;
            for (const Box& x : inMvex) {
                if (x.type != "trex") { append(mvex, x.start, x.size); continue; }
                Reader r(x.body, x.bodySize);
                r.u32();
                const uint32_t id = r.u32();
                r.u32();
                const uint32_t duration = r.u32(), bytes = r.u32(), flags = r.u32();
                if (!r.ok) return false;
                if (id == out.hintTrackId) out.hintTrexSize = bytes;
                if (id != media.id) continue;
                out.trexDuration = duration;
                out.trexSize = bytes;
                out.trexFlags = flags;
                append(mvex, x.start, x.size);
            }
            addBox(newMoov, "mvex", mvex);
        } else {
            append(newMoov, b.start, b.size);
        }
    }
    append(out.init, ftyp->start, ftyp->size);
    addBox(out.init, "moov", newMoov);
    return true;
}

// ---- movie fragments
namespace {

struct Tfhd { uint32_t track = 0, description = 0, duration = 0, size = 0, flags = 0; };

bool readTfhd(const Box& b, uint32_t trexDuration, uint32_t trexSize, uint32_t trexFlags, uint32_t mediaTrack, Tfhd& t) {
    Reader r(b.body, b.bodySize);
    const uint32_t f = r.u32() & 0xFFFFFF;
    t.track = r.u32();
    const bool media = t.track == mediaTrack;
    t.duration = media ? trexDuration : 0;
    t.size = trexSize;
    t.flags = media ? trexFlags : 0;
    if (f & 0x01) r.num(8);
    if (f & 0x02) t.description = r.u32();
    if (f & 0x08) t.duration = r.u32();
    if (f & 0x10) t.size = r.u32();
    if (f & 0x20) t.flags = r.u32();
    return r.ok;
}

// Appends the samples of one trun to `out`.
bool readTrun(const Box& b, const Tfhd& def, MpuFragment& out) {
    Reader r(b.body, b.bodySize);
    const uint32_t vf = r.u32();
    const int version = (int)(vf >> 24);
    const uint32_t f = vf & 0xFFFFFF, count = r.u32();
    if (f & 0x001) r.u32();
    const bool haveFirst = f & 0x004;
    const uint32_t first = haveFirst ? r.u32() : 0;
    if (!r.ok || count > kMpuMaxSamples || out.sizes.size() + count > kMpuMaxSamples) return false;
    for (uint32_t i = 0; i < count; i++) {
        const uint32_t duration = f & 0x100 ? r.u32() : def.duration;
        const uint32_t size = f & 0x200 ? r.u32() : def.size;
        uint32_t flags = f & 0x400 ? r.u32() : def.flags;
        if (i == 0 && haveFirst) flags = first;
        int64_t offset = 0;
        if (f & 0x800) {
            const uint32_t raw = r.u32();
            offset = version ? (int64_t)(int32_t)raw : (int64_t)raw;
        }
        if (!r.ok || size > kMpuMaxSampleBytes) return false;
        out.sizes.push_back(size);
        out.durations.push_back(duration);
        out.flags.push_back(flags);
        out.compositionOffsets.push_back(offset);
        out.mediaBytes += size;
        if (out.mediaBytes > kMpuMaxBytes) return false;
    }
    if (f & 0x800) out.trunFlags |= 0x800;
    return true;
}

// A per-sample value of a fragment; one that was left out counts as 0.
template <class T> T valueAt(const std::vector<T>& v, size_t i) { return i < v.size() ? v[i] : T(); }

// The trun that goes out: data offset, and duration, size and flags of every sample, with composition offsets when the track has them.
void layOutTrun(MpuFragment& f) {
    const bool offsets = f.trunFlags & 0x800;
    f.trunFlags = 0x000701 | (f.trunFlags & 0x800);
    f.trunEntries.clear();
    for (size_t i = 0; i < f.sizes.size(); i++) {
        put(f.trunEntries, valueAt(f.durations, i), 4);
        put(f.trunEntries, f.sizes[i], 4);
        put(f.trunEntries, valueAt(f.flags, i), 4);
        if (offsets) put(f.trunEntries, (uint32_t)valueAt(f.compositionOffsets, i), 4);
    }
}

}  // namespace

bool readMpuFragment(const uint8_t* data, size_t size, const MpuInit& init, MpuFragment& out) {
    out = MpuFragment();
    std::vector<Box> top, inMoof, inTraf;
    if (!boxes(data, size, top)) return false;
    const Box* moof = find(top, "moof");
    if (!moof || !boxes(moof->body, moof->bodySize, inMoof)) return false;
    if (const Box* mfhd = find(inMoof, "mfhd")) {
        Reader r(mfhd->body, mfhd->bodySize);
        r.u32();
        out.sequence = r.u32();
    }
    bool found = false;
    for (const Box& traf : inMoof) {
        if (traf.type != "traf") continue;
        if (!boxes(traf.body, traf.bodySize, inTraf)) return false;
        const Box* tfhd = find(inTraf, "tfhd");
        if (!tfhd || tfhd->bodySize < 8) return false;
        Reader peek(tfhd->body + 4, 4);
        const uint32_t track = peek.u32();
        const bool hint = init.hintTrackId && track == init.hintTrackId;
        if (!hint && track != init.trackId) continue;
        Tfhd def;
        if (!readTfhd(*tfhd, init.trexDuration, hint ? init.hintTrexSize : init.trexSize, init.trexFlags, init.trackId, def)) return false;
        if (hint) {   // all hint samples have one layout, so the first one gives the size
            MpuFragment h;
            for (const Box& b : inTraf) if (b.type == "trun" && !readTrun(b, def, h)) return false;
            out.hintSize = h.sizes.empty() ? def.size : h.sizes.front();
            continue;
        }
        found = true;
        out.trackId = track;
        out.descriptionIndex = def.description;
        for (const Box& b : inTraf) {
            if (b.type == "trun") {
                if (!readTrun(b, def, out)) return false;
            } else if (b.type != "tfhd" && b.type != "tfdt") {
                // encryption offsets count from the old moof and cannot be carried over
                if (b.type != "saio" && b.type != "saiz") append(out.trafOther, b.start, b.size);
            }
        }
    }
    layOutTrun(out);
    return found && !out.sizes.empty();
}

std::vector<uint8_t> buildMediaSegment(const MpuFragment& f, uint32_t fragmentNumber, uint64_t baseTime, const std::vector<uint8_t>& media) {
    std::vector<uint8_t> mfhd, tfhd, tfdt, trun;
    put(mfhd, 0, 4);
    put(mfhd, fragmentNumber, 4);
    put(tfhd, f.descriptionIndex ? 0x020002 : 0x020000, 4);   // data offsets count from the moof
    put(tfhd, f.trackId, 4);
    if (f.descriptionIndex) put(tfhd, f.descriptionIndex, 4);
    put(tfdt, 0x01000000, 4);
    put(tfdt, baseTime, 8);
    put(trun, 0x01000000 | f.trunFlags, 4);   // version 1: signed composition offsets
    put(trun, f.sizes.size(), 4);
    const size_t offsetAt = trun.size();
    put(trun, 0, 4);
    append(trun, f.trunEntries.data(), f.trunEntries.size());
    const size_t mfhdBox = mfhd.size() + 8, tfhdBox = tfhd.size() + 8, tfdtBox = tfdt.size() + 8, trunBox = trun.size() + 8;
    const size_t moofSize = 8 + mfhdBox + 8 + tfhdBox + tfdtBox + trunBox + f.trafOther.size();
    std::vector<uint8_t> offset;
    put(offset, moofSize + 8, 4);
    std::copy(offset.begin(), offset.end(), trun.begin() + (long)offsetAt);

    std::vector<uint8_t> traf, moof;
    addBox(traf, "tfhd", tfhd);
    addBox(traf, "tfdt", tfdt);
    addBox(traf, "trun", trun);
    append(traf, f.trafOther.data(), f.trafOther.size());
    addBox(moof, "mfhd", mfhd);
    addBox(moof, "traf", traf);
    std::vector<uint8_t> out = box("moof", moof);
    addBox(out, "mdat", media);
    return out;
}

// ---- incomplete fragments
int sampleDisposable(const uint8_t* data, size_t size, const MpuInit& init) {
    if (init.nalLengthSize < 1 || init.nalLengthSize > 4 || init.maxTemporalId < 0) return -1;
    Reader r(data, size);
    while (r.ok) {
        const size_t len = (size_t)r.num(init.nalLengthSize);
        if (!r.ok || len < 2 || r.left() < 2) return -1;
        const uint8_t* h = r.p + r.at;
        const int type = (h[0] >> 1) & 0x3F, tid = (h[1] & 7) - 1;
        if (type < 32) return (type <= 14 && !(type & 1) && tid == init.maxTemporalId) ? 1 : 0;   // the first coded slice decides
        r.take(len);
    }
    return -1;
}

std::vector<char> playableSamples(const MpuFragment& f, const std::string& handler, const std::vector<char>& whole, const std::vector<char>& disposable,
                                  bool gapAfter) {
    const size_t n = f.sizes.size();
    std::vector<char> keep(n, 0);
    bool marked = false;
    for (uint32_t v : f.flags) marked = marked || (v & 0x10000);
    auto sync = [&](size_t i) {
        if (!marked) return handler != "vide" || i == 0;
        return !(i < f.flags.size() && (f.flags[i] & 0x10000));
    };
    bool broken = false;
    for (size_t i = 0; i < n; i++) {
        if (sync(i)) broken = false;
        if (i < whole.size() && whole[i]) keep[i] = !broken;
        else if (!(i < disposable.size() && disposable[i] == 1)) broken = true;
    }
    if (!gapAfter || !n || keep[n - 1]) return keep;

    std::vector<int64_t> shown(n);
    int64_t t = 0;
    for (size_t i = 0; i < n; i++) {
        shown[i] = t + (f.trunFlags & 0x800 ? valueAt(f.compositionOffsets, i) : 0);
        t += valueAt(f.durations, i);
    }
    size_t cut = n;   // samples from here on are out
    while (cut && !keep[cut - 1]) cut--;
    for (;;) {
        const int64_t earliest = *std::min_element(shown.begin() + (long)cut, shown.end());
        size_t i = 0;
        while (i < cut && !(keep[i] && shown[i] > earliest)) i++;
        if (i == cut) break;
        std::fill(keep.begin() + (long)i, keep.end(), 0);
        cut = i;
        while (cut && !keep[cut - 1]) cut--;   // an earlier run left out is part of the tail now
    }
    return keep;
}

bool keepSamples(const MpuFragment& f, const std::vector<char>& keep, MpuFragment& out, uint64_t& lead) {
    out = MpuFragment();
    lead = 0;
    out.sequence = f.sequence;
    out.trackId = f.trackId;
    out.descriptionIndex = f.descriptionIndex;
    out.trunFlags = f.trunFlags & 0x800;
    out.hintSize = f.hintSize;
    const size_t n = f.sizes.size();
    for (size_t i = 0; i < n; i++) {
        if (i < keep.size() && keep[i]) {
            out.sizes.push_back(f.sizes[i]);
            out.durations.push_back(valueAt(f.durations, i));
            out.flags.push_back(valueAt(f.flags, i));
            out.compositionOffsets.push_back(valueAt(f.compositionOffsets, i));
            out.mediaBytes += f.sizes[i];
        } else if (out.sizes.empty()) {
            lead += valueAt(f.durations, i);
        } else {
            out.durations.back() += valueAt(f.durations, i);
        }
    }
    std::vector<Box> other;
    if (boxes(f.trafOther.data(), f.trafOther.size(), other)) {
        for (const Box& b : other) {
            if (b.type == "sbgp" || b.type == "sgpd" || b.type == "subs" || b.type == "senc") continue;
            if (b.type != "sdtp") { append(out.trafOther, b.start, b.size); continue; }
            if (b.bodySize != 4 + n) continue;
            std::vector<uint8_t> body(b.body, b.body + 4);
            for (size_t i = 0; i < n; i++)
                if (i < keep.size() && keep[i]) body.push_back(b.body[4 + i]);
            addBox(out.trafOther, "sdtp", body);
        }
    }
    layOutTrun(out);
    return !out.sizes.empty();
}

// ---- the service
namespace {

constexpr size_t kMaxStreams = 16;        // packet ids put together at once
constexpr size_t kMaxFragmentsPerMpu = 64;
constexpr size_t kMaxSignalling = 1u << 20;
constexpr size_t kMaxUnitParts = 4096;    // pieces of data units waiting to be joined
constexpr size_t kMaxPieces = 1u << 18;   // media pieces kept for one MPU; beyond this it is abandoned
constexpr size_t kReorderPackets = 4;     // packets of the next MPU kept back while the present one still has gaps
constexpr long kIdlePackets = 2000;       // session packets without one of an asset before its open MPU is given up
constexpr uint32_t kSeqWindow = 16;       // a step in MPU numbers larger than this has to be seen twice
constexpr double kStartSeconds = 2.0;     // where the first MPU goes, leaving room for assets that began a little earlier

// A data unit cut over several packets of one packet id. Packet sequence numbers give the order of the pieces, so they may arrive
// shuffled or twice.
struct Joiner {
    std::vector<uint8_t> data;
    std::map<uint32_t, std::pair<int, std::vector<uint8_t>>> parts;   // sequence number -> fragmentation indicator, bytes
    size_t held = 0;
    // true when `data` now holds a whole unit
    bool add(int fragmentation, uint32_t sequence, const uint8_t* d, size_t n, size_t limit) {
        if (n > limit) return false;
        if (fragmentation == 0) { data.assign(d, d + n); return true; }
        if (parts.count(sequence)) return false;
        if (parts.size() >= kMaxUnitParts || held + n > limit) { parts.clear(); held = 0; }
        parts[sequence] = {fragmentation, std::vector<uint8_t>(d, d + n)};
        held += n;
        uint32_t first = sequence, last = sequence;
        for (auto it = parts.find(first); it->second.first != 1; it = parts.find(--first))
            if (!parts.count(first - 1)) return false;
        for (auto it = parts.find(last); it->second.first != 3; it = parts.find(++last))
            if (!parts.count(last + 1)) return false;
        data.clear();
        for (uint32_t i = first;; i++) {
            const auto it = parts.find(i);
            append(data, it->second.second.data(), it->second.second.size());
            held -= it->second.second.size();
            parts.erase(it);
            if (i == last) break;
        }
        return true;
    }
};

struct Piece { uint32_t offset; bool first, last; std::vector<uint8_t> data; };
struct Fragment {
    std::vector<uint8_t> moof;
    std::map<uint32_t, std::vector<Piece>> samples;   // by sample number, from 1
};

// The media bytes of one sample. `size` 0: not announced, take what the last piece ends at.
bool assemble(const std::vector<Piece>& pieces, uint32_t hint, uint32_t size, std::vector<uint8_t>& out) {
    std::vector<const Piece*> order;
    for (const Piece& p : pieces) order.push_back(&p);
    std::stable_sort(order.begin(), order.end(), [](const Piece* a, const Piece* b) { return a->offset < b->offset; });
    out.clear();
    bool ended = false;
    for (const Piece* p : order) {
        const size_t skip = p->first ? hint : 0;
        if (p->data.size() < skip) return false;
        const size_t len = p->data.size() - skip;
        if (p->offset > out.size() || out.size() > kMpuMaxSampleBytes) return false;
        const size_t have = out.size() - p->offset;   // bytes a repeated packet brings again
        if (len > have) append(out, p->data.data() + skip + have, len - have);
        ended = ended || p->last;
    }
    return size ? out.size() == size : ended && !out.empty();
}

struct Stream {
    bool active = false;                  // an MPU is being put together
    uint32_t mpu = 0;
    bool haveCandidate = false;
    uint32_t candidate = 0;
    Joiner metadata, moof;
    std::map<uint32_t, Fragment> fragments;   // by movie fragment sequence number
    std::set<uint32_t> done;
    bool delivered = false, repaired = false;   // this MPU has been counted so
    bool closed = false;                  // MPU `mpu` was given up: nothing more of it is taken
    uint64_t mpuUnits = 0;                // decode time used so far in this MPU
    bool placed = false;
    uint64_t mpuStart = 0;
    std::vector<std::vector<uint8_t>> early;   // datagrams of the next MPU
    size_t pieces = 0, pieceBytes = 0;
    long lastPacket = 0;
    bool numberedThrough = false;         // sample numbers count through the MPU, not from 1 in each movie fragment

    MpuInit init;
    bool haveInit = false;
    std::vector<uint8_t> sentInit;
    MpuFragment lastFragment;             // for sound whose moof is lost
    bool haveLast = false;
    uint32_t fragmentNumber = 0;
    bool haveTimeline = false;
    uint64_t nextTime = 0, duration = 0;  // in the track's timescale
    uint32_t timedMpu = 0;                // the MPU the timeline stands after
};

struct Output {
    uint16_t pid;
    bool announce, init;
    std::string handler;
    std::vector<uint8_t> data;
    MmtpAsset asset;
};

}  // namespace

struct MmtpService::Impl {
    uint32_t srcIp, dstIp;
    int dstPort;
    mutable std::mutex mu;
    MmtpStats st;
    std::map<uint16_t, Stream> streams;
    std::map<uint16_t, Joiner> signalling;
    std::vector<MmtpAsset> assets;
    std::map<uint16_t, std::string> media;             // packet id of a video or audio asset -> its kind
    std::set<uint16_t> announced;
    std::set<std::string> skipped;
    std::map<uint16_t, std::map<uint32_t, uint64_t>> pidTimes;   // MPU presentation times
    bool haveTable = false, bySequence = false;
    bool haveOrigin = false, haveOriginTime = false;
    double originTime = 0;
    uint32_t originSeq = 0;
    std::vector<Output> queue;

    static double seconds(uint64_t ntp) { return (double)(ntp >> 32) + (double)(ntp & 0xFFFFFFFFu) / 4294967296.0; }

    void table(const MpTable& t) {
        st.mpts++;
        haveTable = true;
        if (t.tableId == 0x20) { assets = t.assets; media.clear(); }
        for (const MmtpAsset& a : t.assets) {
            if (t.tableId != 0x20) {
                auto it = std::find_if(assets.begin(), assets.end(), [&](const MmtpAsset& x) { return x.id == a.id; });
                if (it == assets.end()) assets.push_back(a);
                else *it = a;
            }
            const std::string kind = assetKind(a.type);
            if (kind != "video" && kind != "audio") {
                if (skipped.insert(a.id).second) st.assetsSkipped++;
                continue;
            }
            for (uint16_t pid : a.packetIds) {
                media[pid] = kind;
                auto& known = pidTimes[pid];
                for (const auto& m : a.mpuTimes) known[m.first] = m.second;
                while (known.size() > 64) known.erase(known.begin());
                if (announced.insert(pid).second) queue.push_back({pid, true, false, std::string(), {}, a});
            }
        }
        for (auto& s : streams) emit(s.first, s.second, false);
    }

    void signallingPacket(const MmtpPacket& p) {
        Reader r(p.payload, p.payloadSize);
        const uint32_t b = r.u8();
        r.u8();   // fragment_counter
        if (!r.ok) { st.bad++; return; }
        const int fragmentation = (int)(b >> 6);
        const bool longLength = b & 2, aggregated = b & 1;
        Joiner& j = signalling[p.packetId];
        if (signalling.size() > kMaxStreams) { signalling.clear(); return; }
        if (!j.add(fragmentation, p.sequence, p.payload + r.at, r.left(), kMaxSignalling)) return;
        std::vector<SignallingMessage> messages;
        if (!parseSignallingMessages(j.data.data(), j.data.size(), aggregated, longLength, messages)) { st.bad++; return; }
        st.signalling++;
        for (const SignallingMessage& m : messages) {
            MpTable t;
            if (m.id >= 0x11 && m.id <= 0x20) {
                if (parseMpTable(m.payload.data(), m.payload.size(), t)) table(t);
                else st.bad++;
            } else if (m.id == 0) {   // PA message: a list of tables, then the tables
                Reader pa(m.payload.data(), m.payload.size());
                const uint32_t count = pa.u8();
                pa.take(4 * (size_t)count);
                while (pa.ok && pa.left() >= 4) {
                    const uint8_t* at = pa.p + pa.at;
                    const size_t len = 4 + (size_t)(at[2] << 8 | at[3]);
                    if (!pa.take(len)) break;
                    if (parseMpTable(at, len, t)) table(t);
                }
            }
        }
    }

    // Decode time, in the asset's timescale, of the MPU being sent out. `first`: how long after that its earliest picture is shown,
    // which is the instant a signalled MPU time names (ISO/IEC 23008-1, MPU timestamp descriptor).
    uint64_t place(uint16_t pid, const Stream& s, int64_t first) {
        const double scale = s.init.timescale ? s.init.timescale : 1;
        const double length = (double)s.duration / scale;
        const auto& known = pidTimes[pid];
        const auto it = known.find(s.mpu);
        const bool timed = !bySequence && it != known.end();
        if (!haveOrigin) {
            haveOrigin = true;
            originSeq = s.mpu;
            if (timed) { originTime = seconds(it->second); haveOriginTime = true; }
        }
        if (timed && !haveOriginTime) {   // times appeared later: tie them to the timeline already running
            originTime = seconds(it->second) - (s.haveTimeline ? (double)((int64_t)s.nextTime + first) / scale - kStartSeconds : 0);
            haveOriginTime = true;
        }
        const int32_t step = (int32_t)(s.mpu - s.timedMpu);
        double wanted;
        if (timed) wanted = kStartSeconds + seconds(it->second) - originTime - (double)first / scale;
        else if (s.haveTimeline) wanted = (double)s.nextTime / scale + (step > 1 && step <= (int32_t)kSeqWindow ? (step - 1) * length : 0);
        else wanted = kStartSeconds + (double)(int32_t)(s.mpu - originSeq) * length - (double)first / scale;
        const uint64_t at = (uint64_t)llround(std::max(0.0, wanted) * scale);
        if (!s.haveTimeline) return at;
        // keep running on unless the signalled place is clearly later; never step back
        return at > s.nextTime + (uint64_t)(scale / 10) ? at : s.nextTime;
    }

    // Sends one movie fragment. `final`: nothing more will come for it, so play what can be played.
    bool send(uint16_t pid, Stream& s, uint32_t number, Fragment& fr, uint32_t before, bool final, bool gapAfter) {
        MpuFragment f;
        bool rebuilt = false;
        if (!fr.moof.empty()) {
            if (!readMpuFragment(fr.moof.data(), fr.moof.size(), s.init, f)) return false;
        } else {
            if (!final || !s.haveLast || s.init.handler != "soun") return false;
            f = s.lastFragment;
            f.trafOther.clear();
            rebuilt = true;
        }
        const size_t n = f.sizes.size();
        std::vector<std::vector<uint8_t>> samples(n);
        std::vector<char> whole(n, 0), disposable(n, 0);
        size_t complete = 0;
        // `before`: samples in the earlier movie fragments of this MPU. The numbers received tell how they are counted.
        if (before && !fr.samples.empty()) {
            if (fr.samples.rbegin()->first > n) s.numberedThrough = true;
            else if (fr.samples.begin()->first <= before) s.numberedThrough = false;
        }
        const uint32_t base0 = s.numberedThrough ? before : 0;
        for (size_t i = 0; i < n; i++) {
            const auto it = fr.samples.find(base0 + (uint32_t)i + 1);
            if (it == fr.samples.end()) continue;
            if (assemble(it->second, f.hintSize, rebuilt ? 0 : f.sizes[i], samples[i])) {
                whole[i] = 1;
                complete++;
                if (rebuilt) f.sizes[i] = (uint32_t)samples[i].size();
                continue;
            }
            for (const Piece& p : it->second)
                if (p.offset == 0 && p.first && p.data.size() > f.hintSize) {
                    const int d = sampleDisposable(p.data.data() + f.hintSize, p.data.size() - f.hintSize, s.init);
                    disposable[i] = d == 1;
                }
        }
        if (complete < n && !final) return false;

        if (rebuilt) layOutTrun(f);
        MpuFragment out = f;
        uint64_t lead = 0;
        std::vector<char> keep(n, 1);
        if (complete < n) {
            keep = playableSamples(f, s.init.handler, whole, disposable, gapAfter);
            if (!keepSamples(f, keep, out, lead)) return false;
        }
        std::vector<uint8_t> bytes;
        for (size_t i = 0; i < n; i++)
            if (keep[i]) append(bytes, samples[i].data(), samples[i].size());
        out.mediaBytes = bytes.size();

        uint64_t total = 0;
        for (uint32_t d : f.durations) total += d;
        if (!s.placed) {
            if (!s.duration) s.duration = total;
            int64_t first = INT64_MAX, t = 0;   // of all samples, whether or not they are played
            for (size_t i = 0; i < n; i++) {
                first = std::min(first, t + (f.trunFlags & 0x800 ? valueAt(f.compositionOffsets, i) : 0));
                t += valueAt(f.durations, i);
            }
            s.mpuStart = place(pid, s, n ? first : 0);
            s.placed = true;
            s.mpuUnits = 0;
        }
        const uint64_t base = s.mpuStart + s.mpuUnits + lead;
        s.mpuUnits += total;
        s.haveTimeline = true;
        s.nextTime = s.mpuStart + s.mpuUnits;
        s.timedMpu = s.mpu;

        if (announced.insert(pid).second) {   // sent ahead of any table: announce what the metadata tells
            MmtpAsset a;
            a.packetIds.push_back(pid);
            queue.push_back({pid, true, false, std::string(), {}, a});
        }
        if (s.sentInit != s.init.init) {
            s.sentInit = s.init.init;
            queue.push_back({pid, false, true, s.init.handler, s.init.init, {}});
            st.initsDelivered++;
        }
        queue.push_back({pid, false, false, s.init.handler, buildMediaSegment(out, ++s.fragmentNumber, base, bytes), {}});
        st.fragmentsDelivered++;
        if (!s.delivered) st.mpusDelivered++;
        if (complete < n) {
            if (!s.repaired) st.mpusRepaired++;
            s.repaired = true;
            st.fragmentsRepaired++;
            st.samplesLost += (long)(n - complete);
            st.samplesCut += (long)(complete - out.sizes.size());
        }
        if (rebuilt) st.moofsRebuilt++;
        else { s.lastFragment = f; s.haveLast = true; }
        s.delivered = true;
        s.done.insert(number);
        return true;
    }

    // The MP table says which packet ids are video or audio. Until one is read, an MPU's own metadata says so: an MPU is a
    // self-contained ISO BMFF file (ISO/IEC 23008-1).
    bool playable(uint16_t pid, const Stream& s) const {
        if (haveTable) return media.count(pid) != 0;
        return s.haveInit && (s.init.handler == "vide" || s.init.handler == "soun");
    }

    // Sends the fragments of the current MPU that are ready, in order; with `final`, all that is left. `hole`: no media follows the
    // last of them on time.
    void emit(uint16_t pid, Stream& s, bool final, bool hole = false) {
        if (!s.active || !s.haveInit || !playable(pid, s)) return;
        uint32_t before = 0, next = 0;
        for (auto it = s.fragments.begin(); it != s.fragments.end(); ++it) {
            before = next;
            MpuFragment counted;
            if (!it->second.moof.empty() && readMpuFragment(it->second.moof.data(), it->second.moof.size(), s.init, counted))
                next = before + (uint32_t)counted.sizes.size();
            if (s.done.count(it->first)) continue;
            const bool gapAfter = hole && std::next(it) == s.fragments.end();
            if (send(pid, s, it->first, it->second, before, final, gapAfter)) continue;
            if (!final) break;
            st.fragmentsLost++;
            if (s.placed) {   // keep the later fragments where they belong
                uint64_t total = 0;
                MpuFragment f;
                if (!it->second.moof.empty() && readMpuFragment(it->second.moof.data(), it->second.moof.size(), s.init, f))
                    for (uint32_t d : f.durations) total += d;
                s.mpuUnits += total;
                s.nextTime = s.mpuStart + s.mpuUnits;
            }
        }
    }

    void finish(uint16_t pid, Stream& s, bool hole) {
        if (!s.active) return;
        // data units whose numbers match no moof belong to the only one there is
        std::vector<uint32_t> bare, headed;
        for (const auto& f : s.fragments) {
            if (f.second.moof.empty()) bare.push_back(f.first);
            else if (f.second.samples.empty()) headed.push_back(f.first);
        }
        if (bare.size() == 1 && headed.size() == 1 && !s.done.count(bare[0])) {
            s.fragments[headed[0]].samples = std::move(s.fragments[bare[0]].samples);
            s.fragments.erase(bare[0]);
        }
        emit(pid, s, true, hole);
        if (s.placed) s.duration = s.mpuUnits;   // of all its movie fragments
        if (!s.delivered && playable(pid, s)) st.mpusDropped++;
        s.active = false;
    }

    void start(Stream& s, uint32_t mpu) {
        s.active = true;
        s.closed = false;
        s.mpu = mpu;
        s.fragments.clear();
        s.done.clear();
        s.metadata = Joiner();
        s.moof = Joiner();
        s.delivered = s.repaired = s.placed = false;
        s.mpuUnits = 0;
        s.pieces = s.pieceBytes = 0;
        s.haveCandidate = false;
    }

    // Moves the stream to the MPU of this packet; false when the packet is to be ignored.
    bool follow(uint16_t pid, Stream& s, uint32_t mpu) {
        if (!s.active) {
            if (s.closed && mpu == s.mpu) { st.late++; return false; }
            start(s, mpu);
            return true;
        }
        if (mpu == s.mpu) return true;
        const uint32_t ahead = mpu - s.mpu, behind = s.mpu - mpu;
        if (ahead <= kSeqWindow) {
            finish(pid, s, ahead > 1);
            if (playable(pid, s)) st.mpusDropped += (long)ahead - 1;
            start(s, mpu);
            return true;
        }
        if (behind <= kSeqWindow) { st.late++; return false; }
        if (!s.haveCandidate || mpu - s.candidate > 1) {
            s.haveCandidate = true;
            s.candidate = mpu;
            st.seqRejected++;
            return false;
        }
        finish(pid, s, true);
        st.seqRestarts++;
        s.timedMpu = mpu - 1;
        haveOriginTime = false;
        originSeq = mpu;
        start(s, mpu);
        return true;
    }

    static bool complete(const Stream& s) { return !s.fragments.empty() && s.done.size() == s.fragments.size(); }

    // Packets kept back are taken up, which moves the stream on.
    void release(Stream& s) {
        std::vector<std::vector<uint8_t>> early;
        early.swap(s.early);
        for (const auto& raw : early) {
            MmtpPacket p;
            if (parseMmtpPacket(raw.data(), raw.size(), p)) mpuPacket(p, nullptr);
        }
    }

    void giveUpIdle() {
        for (auto& s : streams) {
            if (!s.second.active || complete(s.second) || st.packets - s.second.lastPacket <= kIdlePackets) continue;
            release(s.second);
            if (!s.second.active || complete(s.second)) continue;
            finish(s.first, s.second, true);
            s.second.closed = true;
        }
    }

    // `raw`: the datagram, when it may be kept back.
    void mpuPacket(const MmtpPacket& p, const std::vector<uint8_t>* raw) {
        MpuPayload m;
        if (!parseMpuPayload(p.payload, p.payloadSize, m)) { st.bad++; return; }
        if (!m.timed) { st.nonTimed++; return; }
        if (!streams.count(p.packetId)) {
            if (streams.size() >= kMaxStreams || (haveTable && !media.count(p.packetId))) return;
        }
        Stream& s = streams[p.packetId];
        s.lastPacket = st.packets;
        if (raw && s.active && m.mpuSequence == s.mpu + 1 && !complete(s)) {
            s.early.push_back(*raw);
            if (s.early.size() > kReorderPackets) release(s);
            return;
        }
        if (raw && !s.early.empty() && m.mpuSequence != s.mpu) release(s);
        if (!follow(p.packetId, s, m.mpuSequence)) return;
        for (const auto& u : m.units) {
            if (m.fragmentType == MpuMetadata) {
                if (!s.metadata.add(m.fragmentation, p.sequence, u.first, u.second, kMpuMaxSampleBytes)) continue;
                MpuInit init;
                if (readMpuMetadata(s.metadata.data.data(), s.metadata.data.size(), init)) {
                    s.init = std::move(init);
                    s.haveInit = true;
                } else {
                    st.bad++;
                }
            } else if (m.fragmentType == MpuMovieFragment) {
                if (!s.moof.add(m.fragmentation, p.sequence, u.first, u.second, kMpuMaxSampleBytes)) continue;
                std::vector<Box> top, inMoof;
                const std::vector<uint8_t>& d = s.moof.data;
                const Box* moof = boxes(d.data(), d.size(), top) ? find(top, "moof") : nullptr;
                if (!moof || !boxes(moof->body, moof->bodySize, inMoof)) { st.bad++; continue; }
                uint32_t number = 0;
                if (const Box* mfhd = find(inMoof, "mfhd")) {
                    Reader r(mfhd->body, mfhd->bodySize);
                    r.u32();
                    number = r.u32();
                }
                if (s.fragments.size() < kMaxFragmentsPerMpu) s.fragments[number].moof = d;
            } else if (m.fragmentType == MpuMfu) {
                MfuHeader h;
                if (!parseMfuHeader(u.first, u.second, h) || !h.sample || h.sample > kMpuMaxSamples) { st.bad++; continue; }
                if (s.done.count(h.fragmentSequence)) continue;
                if (!s.fragments.count(h.fragmentSequence) && s.fragments.size() >= kMaxFragmentsPerMpu) continue;
                if (u.second == kMfuHeaderBytes) continue;   // no media: nothing to keep
                if (s.pieces >= kMaxPieces || s.pieceBytes + u.second > 2 * kMpuMaxBytes) {   // too much for one MPU
                    if (!s.delivered) st.mpusDropped++;
                    s.active = false;
                    s.closed = true;
                    s.fragments.clear();
                    release(s);
                    return;
                }
                s.pieces++;
                s.pieceBytes += u.second;
                s.fragments[h.fragmentSequence].samples[h.sample].push_back(
                    {h.offset, m.fragmentation <= 1, m.fragmentation == 0 || m.fragmentation == 3,
                     std::vector<uint8_t>(u.first + kMfuHeaderBytes, u.first + u.second)});
            }
        }
        emit(p.packetId, s, false);
        if (raw && !s.early.empty() && complete(s)) release(s);
    }
};

MmtpService::MmtpService(uint32_t srcIp, uint32_t dstIp, int dstPort) : p_(new Impl) {
    p_->srcIp = srcIp;
    p_->dstIp = dstIp;
    p_->dstPort = dstPort;
}
MmtpService::~MmtpService() = default;

bool MmtpService::push(const UdpDatagram& d) {
    if (d.dstIp != p_->dstIp || d.dstPort != p_->dstPort || (p_->srcIp && d.srcIp != p_->srcIp)) return false;
    std::vector<Output> out;
    {
        std::lock_guard<std::mutex> lk(p_->mu);
        MmtpPacket p;
        p_->st.packets++;
        if (!parseMmtpPacket(d.payload.data(), d.payload.size(), p)) p_->st.bad++;
        else if (p.type == MmtpSignalling) p_->signallingPacket(p);
        else if (p.type == MmtpMpu) p_->mpuPacket(p, &d.payload);
        p_->giveUpIdle();
        out.swap(p_->queue);
    }
    for (const Output& o : out) {
        if (o.announce) { if (onAsset) onAsset(o.pid, o.asset); }
        else if (onObject) onObject(o.pid, o.handler, o.init, o.data);
    }
    return true;
}

bool MmtpService::ready() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->st.initsDelivered > 0; }
std::vector<MmtpAsset> MmtpService::assets() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->assets; }
MmtpStats MmtpService::stats() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->st; }
void MmtpService::setAlignBySequence(bool on) { std::lock_guard<std::mutex> lk(p_->mu); p_->bySequence = on; }

} // namespace atsc3
} // namespace dect2
