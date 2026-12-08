// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// MMTP: headers and payloads byte by byte, the MP table, and a sound asset sent as MPUs, with and without loss and with no signalling.
#include "dect2/atsc3/atsc3_mmtp.h"
#include <cstdio>
#include <cstring>

using namespace dect2::atsc3;
using Bytes = std::vector<uint8_t>;

static int failures = 0;
#define CHECK(x) do { if (!(x)) { std::printf("FAIL line %d: %s\n", __LINE__, #x); failures++; } } while (0)

static void put(Bytes& o, uint64_t v, int n) { for (int i = n - 1; i >= 0; i--) o.push_back((uint8_t)(v >> (8 * i))); }
static void add(Bytes& o, const Bytes& b) { o.insert(o.end(), b.begin(), b.end()); }
static Bytes box(const char* type, const Bytes& body) {
    Bytes o;
    put(o, body.size() + 8, 4);
    o.insert(o.end(), type, type + 4);
    add(o, body);
    return o;
}
static Bytes words(std::initializer_list<uint32_t> w) { Bytes o; for (uint32_t v : w) put(o, v, 4); return o; }
static uint32_t at32(const Bytes& b, size_t i) { return (uint32_t)b[i] << 24 | (uint32_t)b[i + 1] << 16 | (uint32_t)b[i + 2] << 8 | b[i + 3]; }
static size_t findType(const Bytes& b, const char* t) {
    for (size_t i = 0; i + 4 <= b.size(); i++) if (!std::memcmp(&b[i], t, 4)) return i;
    return 0;
}

static Bytes trak(uint32_t id, const char* handler) {
    Bytes hdlr = words({0, 0});
    hdlr.insert(hdlr.end(), handler, handler + 4);
    add(hdlr, Bytes(13, 0));
    Bytes mdia = box("mdhd", words({0, 0, 0, 48000, 0, 0}));
    add(mdia, box("hdlr", hdlr));
    Bytes t = box("tkhd", words({0, 0, 0, id, 0, 0}));
    add(t, box("mdia", mdia));
    return box("trak", t);
}
static Bytes metadata(uint32_t mpu) {
    Bytes moov = trak(2, "hint");
    add(moov, trak(1, "soun"));
    Bytes mvex = box("trex", words({0, 1, 1, 1024, 0, 0}));
    add(mvex, box("trex", words({0, 2, 1, 0, 6, 0})));
    add(moov, box("mvex", mvex));
    Bytes o = box("ftyp", words({0x6D703431, 0}));
    add(o, box("mmpu", words({0, mpu})));
    add(o, box("moov", moov));
    return o;
}
// three sound samples of 20, 30 and 40 bytes, after a hint traf whose samples are 6 bytes
static const uint32_t kSizes[3] = {20, 30, 40};
static Bytes moofBox() {
    Bytes traf = box("tfhd", words({0x020000, 1}));
    add(traf, box("trun", words({0x000201, 3, 0, 20, 30, 40})));
    Bytes moof = box("mfhd", words({0, 1}));
    add(moof, box("traf", traf));
    add(moof, box("traf", box("tfhd", words({0x020000, 2}))));
    return box("moof", moof);
}

struct Sender {
    MmtpService& svc;
    uint32_t seq = 100;
    std::vector<Bytes>* capture = nullptr;   // keep the packets instead of sending them
    void packet(int type, uint16_t pid, const Bytes& payload) {
        MmtpPacket p;
        p.type = type; p.packetId = pid; p.sequence = seq++;
        dect2::atsc3::UdpDatagram d;
        d.dstIp = 1; d.dstPort = 2;
        d.payload = makeMmtpPacket(p, payload);
        if (capture) capture->push_back(d.payload);
        else CHECK(svc.push(d));
    }
    void mpu(uint32_t number, int ft, int fi, const Bytes& unit) {
        Bytes o;
        put(o, unit.size() + 6, 2);
        o.push_back((uint8_t)(ft << 4 | 0x08 | fi << 1));
        o.push_back(0);
        put(o, number, 4);
        add(o, unit);
        packet(MmtpMpu, 35, o);
    }
    // each sample in two pieces; the hint bytes lead the first one
    void media(uint32_t number, int lose) {
        mpu(number, MpuMetadata, 0, metadata(number));
        mpu(number, MpuMovieFragment, 0, moofBox());
        for (uint32_t s = 0; s < 3; s++) {
            const Bytes data(kSizes[s], (uint8_t)(s + 1));
            for (int half = 0; half < 2; half++) {
                if ((int)s == lose && half == 1) continue;
                Bytes u = words({1, s + 1, half ? 10u : 0u});
                put(u, 0, 2);
                if (!half) add(u, Bytes(6, 0xEE));
                u.insert(u.end(), data.begin() + (half ? 10 : 0), half ? data.end() : data.begin() + 10);
                mpu(number, MpuMfu, half ? 3 : 1, u);
            }
        }
    }
};

// two movie fragments of two samples each; `through`: samples numbered 1 to 4 over the MPU, else 1 and 2 in each
static void twoFragments(Sender& tx, uint32_t number, bool through) {
    tx.mpu(number, MpuMetadata, 0, metadata(number));
    for (uint32_t f = 0; f < 2; f++) {
        Bytes traf = box("tfhd", words({0x020000, 1}));
        add(traf, box("trun", words({0x000201, 2, 0, 20, 20})));
        Bytes moof = box("mfhd", words({0, f + 1}));
        add(moof, box("traf", traf));
        add(moof, box("traf", box("tfhd", words({0x020000, 2}))));
        const Bytes whole = box("moof", moof);
        tx.mpu(number, MpuMovieFragment, 1, Bytes(whole.begin(), whole.begin() + 30));
        tx.mpu(number, MpuMovieFragment, 3, Bytes(whole.begin() + 30, whole.end()));
        for (uint32_t s = 0; s < 2; s++) {
            Bytes u = words({f + 1, (through ? 2 * f : 0) + s + 1, 0});
            put(u, 0, 2);
            add(u, Bytes(6, 0xEE));   // hint sample
            add(u, Bytes(20, (uint8_t)(2 * f + s + 1)));
            tx.mpu(number, MpuMfu, 0, u);
        }
    }
}

// What a service makes of the packets, in the order given.
static std::vector<Bytes> play(const std::vector<Bytes>& packets) {
    MmtpService svc(0, 1, 2);
    std::vector<Bytes> out;
    svc.onObject = [&](uint16_t, const std::string&, bool init, const Bytes& d) { if (!init) out.push_back(d); };
    for (const Bytes& b : packets) {
        dect2::atsc3::UdpDatagram d;
        d.dstIp = 1; d.dstPort = 2;
        d.payload = b;
        CHECK(svc.push(d));
    }
    return out;
}

static void orderAndNumbering() {
    MmtpService unused(0, 1, 2);
    for (bool through : {false, true}) {
        std::vector<Bytes> packets;
        Sender tx{unused};
        tx.capture = &packets;
        for (uint32_t n : {0xFFFFFFFFu, 0u, 1u}) twoFragments(tx, n, through);   // the MPU number wraps
        const std::vector<Bytes> plain = play(packets);
        CHECK(plain.size() == 6);
        for (size_t i = 0; i < plain.size(); i++) {
            const size_t mdat = findType(plain[i], "mdat");
            CHECK(plain[i].size() - mdat - 4 == 40 && plain[i][mdat + 4] == (i % 2) * 2 + 1);
            if (i) CHECK(at32(plain[i], findType(plain[i], "tfdt") + 12) - at32(plain[i - 1], findType(plain[i - 1], "tfdt") + 12) == 2048);
        }
        // neighbours swapped, across MPU boundaries too, and every packet sent twice
        std::vector<Bytes> mixed;
        for (size_t i = 0; i < packets.size(); i += 2) {
            for (size_t k : {i + 1, i})
                if (k < packets.size()) { mixed.push_back(packets[k]); mixed.push_back(packets[k]); }
        }
        CHECK(play(mixed) == plain);
    }
    // a lost last picture takes with it the kept ones presented after it
    MpuFragment f;
    f.sizes.assign(3, 1); f.durations.assign(3, 10); f.flags = {0, 0x10000, 0x10000};
    f.compositionOffsets = {0, 10, -10};   // presented at 0, 20, 10
    CHECK((playableSamples(f, "vide", {1, 1, 0}, {}, true) == std::vector<char>{1, 0, 0}));
    // the cut reaches a run left out earlier, whose pictures count as lost from then on
    f.sizes.assign(4, 1); f.durations.assign(4, 10); f.flags = {0, 0x10000, 0, 0x10000};
    f.compositionOffsets = {20, 0, 20, 0};   // presented at 20, 10, 40, 30
    CHECK((playableSamples(f, "vide", {1, 0, 1, 0}, {}, true) == std::vector<char>{0, 0, 0, 0}));
}

static Bytes mptMessage() {
    Bytes asset = {0};
    put(asset, 0, 4); put(asset, 1, 4); asset.push_back('a');
    add(asset, {'m', 'p', '4', 'a', 0xFE, 1, 0, 0, 35});
    Bytes desc;
    put(desc, 1, 2); desc.push_back(12); put(desc, 7, 4); put(desc, (uint64_t)3900000000u << 32, 8);
    put(asset, desc.size(), 2);
    add(asset, desc);
    Bytes body = {0xFC, 1, 'P', 0, 0, 1};
    add(body, asset);
    Bytes table = {0x20, 3};
    put(table, body.size(), 2);
    add(table, body);
    Bytes sig = {0, 0, 0, 0x20, 3};
    put(sig, table.size(), 2);
    add(sig, table);
    return sig;
}

int main() {
    orderAndNumbering();
    // version 0 header with counter and extension
    const Bytes raw = {0x23, 0x02, 0x12, 0x34, 0, 0, 0, 9, 0, 0, 0, 8, 0, 0, 0, 7, 0, 0, 0, 1, 0xAA, 0x55};
    MmtpPacket p;
    CHECK(parseMmtpPacket(raw.data(), raw.size(), p));
    CHECK(p.version == 0 && p.counterFlag && p.extensionFlag && p.rap && p.type == 2 && p.packetId == 0x1234);
    CHECK(p.timestamp == 9 && p.sequence == 8 && p.counter == 7 && p.payloadSize == 1 && p.payload[0] == 0x55);
    CHECK(!parseMmtpPacket(raw.data(), 20, p));

    // two aggregated data units
    const Bytes agg = {0, 13, 0x29, 0, 0, 0, 0, 5, 0, 1, 'x', 0, 2, 'y', 'z'};
    MpuPayload m;
    CHECK(parseMpuPayload(agg.data(), agg.size(), m));
    CHECK(m.fragmentType == MpuMfu && m.timed && m.aggregated && m.mpuSequence == 5 && m.units.size() == 2 && m.units[1].second == 2);
    CHECK(!parseMpuPayload(agg.data(), agg.size() - 1, m));

    MpuInit init;
    const Bytes meta = metadata(7);
    CHECK(readMpuMetadata(meta.data(), meta.size(), init));
    CHECK(init.handler == "soun" && init.trackId == 1 && init.timescale == 48000 && init.hintTrackId == 2 && init.hintTrexSize == 6);
    CHECK(!findType(init.init, "mmpu") && !findType(init.init, "hint"));

    // which pictures survive a loss: a needed one stops output up to the next sync sample, a disposable one does not
    MpuFragment f;
    f.sizes.assign(5, 1); f.durations.assign(5, 10); f.compositionOffsets.assign(5, 0);
    f.flags = {0, 0x10000, 0x10000, 0, 0x10000};
    CHECK((playableSamples(f, "vide", {1, 0, 1, 1, 1}, {0, 0, 0, 0, 0}, false) == std::vector<char>{1, 0, 0, 1, 1}));
    CHECK((playableSamples(f, "vide", {1, 0, 1, 1, 1}, {0, 1, 0, 0, 0}, false) == std::vector<char>{1, 0, 1, 1, 1}));
    MpuFragment cut;
    uint64_t lead = 0;
    CHECK(keepSamples(f, {0, 1, 0, 0, 1}, cut, lead));
    CHECK(lead == 10 && cut.durations == std::vector<uint32_t>({30, 10}));

    // a fragment filled in by hand may leave per-sample values out
    MpuFragment bare;
    bare.sizes.assign(3, 1);
    CHECK((playableSamples(bare, "soun", {1, 0, 1}, {}, true) == std::vector<char>{1, 0, 1}));
    CHECK(keepSamples(bare, {1, 0, 1}, cut, lead) && cut.sizes.size() == 2 && lead == 0);
    bare.hasCompositionOffsets = true;
    CHECK((playableSamples(bare, "soun", {1, 1, 0}, {}, true) == std::vector<char>{1, 1, 0}));
    CHECK(keepSamples(bare, {0, 1, 1}, cut, lead) && cut.durations.size() == 2);
    CHECK(!buildMediaSegment(bare, 1, 0, Bytes(3, 0)).empty());

    // HEVC: TRAIL_N of the top sub-layer can go, TRAIL_R cannot
    MpuInit hevc;
    hevc.nalLengthSize = 4; hevc.maxTemporalId = 1;
    const Bytes nonRef = {0, 0, 0, 2, 0x00, 0x02}, ref = {0, 0, 0, 2, 0x02, 0x02};
    CHECK(sampleDisposable(nonRef.data(), nonRef.size(), hevc) == 1);
    CHECK(sampleDisposable(ref.data(), ref.size(), hevc) == 0);
    CHECK(sampleDisposable(ref.data(), 3, hevc) == -1);

    MmtpService svc(0, 1, 2);
    std::vector<Bytes> objects;
    int inits = 0, assets = 0;
    svc.onAsset = [&](uint16_t pid, const MmtpAsset& a) { assets++; CHECK(pid == 35 && a.type == "mp4a" && objects.empty()); };
    svc.onObject = [&](uint16_t, const std::string& h, bool isInit, const Bytes& d) {
        CHECK(h == "soun");
        if (isInit) inits++;
        else objects.push_back(d);
    };
    Sender tx{svc};
    tx.packet(MmtpSignalling, 0, mptMessage());
    tx.media(7, -1);
    CHECK(assets == 1 && inits == 1 && objects.size() == 1 && svc.ready());
    CHECK(svc.assets().size() == 1 && svc.assets()[0].mpuTimes.size() == 1);
    tx.media(8, 1);   // the second sample loses its tail
    tx.media(9, -1);
    CHECK(inits == 1 && objects.size() == 3);
    if (objects.size() == 3) {
        const Bytes& a = objects[0];
        const size_t mdat = findType(a, "mdat");
        CHECK(a.size() - mdat - 4 == 90 && a[mdat + 4] == 1 && a[mdat + 24] == 2 && a.back() == 3);   // hint bytes gone
        const Bytes& b = objects[1];
        CHECK(b.size() - findType(b, "mdat") - 4 == 60);
        CHECK(at32(b, findType(b, "trun") + 8) == 2);
        // decode times run on from one MPU to the next, 3 samples of 1024 each
        const auto time = [&](const Bytes& s) { return at32(s, findType(s, "tfdt") + 12); };
        CHECK(time(b) - time(a) == 3072 && time(objects[2]) - time(b) == 3072);
    }
    const MmtpStats st = svc.stats();
    CHECK(st.bad == 0 && st.fragmentsRepaired == 1 && st.samplesLost == 1 && st.mpusDelivered == 2);

    // no signalling at all: the MPU's own metadata is enough to play it
    MmtpService bareSvc(0, 1, 2);
    int announced = 0, bareInits = 0, bareObjects = 0;
    bareSvc.onAsset = [&](uint16_t pid, const MmtpAsset&) { announced++; CHECK(pid == 35 && !bareInits && !bareObjects); };
    bareSvc.onObject = [&](uint16_t, const std::string& h, bool isInit, const Bytes&) {
        CHECK(h == "soun");
        (isInit ? bareInits : bareObjects)++;
    };
    Sender bareTx{bareSvc};
    bareTx.media(7, -1);
    bareTx.media(8, -1);
    CHECK(announced == 1 && bareInits == 1 && bareObjects == 2 && bareSvc.ready());
    CHECK(bareSvc.assets().empty() && bareSvc.stats().mpusDelivered == 1);
    return failures ? 1 : 0;
}
