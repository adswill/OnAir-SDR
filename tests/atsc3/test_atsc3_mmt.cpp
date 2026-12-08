// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// MMTP: headers and payloads byte by byte, the MP table, sound and HEVC video sent as MPUs with and without loss, and the sample tables.
#include "dect2/atsc3/atsc3_mmtp.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iterator>
extern "C" {
#include <libavcodec/avcodec.h>
#include <libavutil/mem.h>
}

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
    uint16_t mpuPid = 35;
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
        packet(MmtpMpu, mpuPid, o);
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

// an MP table (message and table id `id`); each asset has a packet id and may give the time of one MPU
struct Listed { const char* type; uint8_t pid; uint32_t mpu; uint64_t ntp; };
static Bytes mpt(uint8_t id, std::initializer_list<Listed> list) {
    Bytes body = {0xFC, 1, 'P', 0, 0, (uint8_t)list.size()};
    for (const Listed& l : list) {
        add(body, {0, 0, 0, 0, 0, 0, 0, 0, 1, l.pid});
        add(body, Bytes(l.type, l.type + 4));
        add(body, {0xFE, 1, 0, 0, l.pid});
        Bytes desc;
        if (l.ntp) { put(desc, 1, 2); desc.push_back(12); put(desc, l.mpu, 4); put(desc, l.ntp, 8); }
        put(body, desc.size(), 2);
        add(body, desc);
    }
    Bytes table = {id, 3};
    put(table, body.size(), 2);
    add(table, body);
    Bytes sig = {0, 0, 0, id, 3};
    put(sig, table.size(), 2);
    add(sig, table);
    return sig;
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
    f.trunFlags = 0x800;
    CHECK((playableSamples(f, "vide", {1, 1, 0}, {}, true) == std::vector<char>{1, 0, 0}));
    // the cut reaches a run left out earlier, whose pictures count as lost from then on
    f.sizes.assign(4, 1); f.durations.assign(4, 10); f.flags = {0, 0x10000, 0, 0x10000};
    f.compositionOffsets = {20, 0, 20, 0};   // presented at 20, 10, 40, 30
    CHECK((playableSamples(f, "vide", {1, 0, 1, 0}, {}, true) == std::vector<char>{0, 0, 0, 0}));
}

// ---- HEVC video from a file of 25-sample movie fragments (512 ticks each at 12800 per second)
struct Video { Bytes meta; std::vector<Bytes> moof, mdat; MpuInit init; };
static Video readVideo(const char* path) {
    Video v;
    std::ifstream in(path, std::ios::binary);
    const Bytes all((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    for (size_t at = 0; at + 8 <= all.size();) {
        const size_t n = at32(all, at);
        if (n < 8 || n > all.size() - at) break;
        const Bytes b(all.begin() + (long)at, all.begin() + (long)(at + n));
        if (!std::memcmp(&b[4], "ftyp", 4) || !std::memcmp(&b[4], "moov", 4)) add(v.meta, b);
        if (!std::memcmp(&b[4], "moof", 4)) v.moof.push_back(b);
        if (!std::memcmp(&b[4], "mdat", 4)) v.mdat.emplace_back(b.begin() + 8, b.end());
        at += n;
    }
    CHECK(readMpuMetadata(v.meta.data(), v.meta.size(), v.init));
    return v;
}
struct Send {
    int fragments = 1;                       // movie fragments in the MPU, taken from the file in order from `from`
    int from = 0;
    bool through = false, moofLast = false, noMoof = false;
    int halve = -1, absent = -1;             // in the first fragment: a sample losing its second packet, one never sent
    int stopAt = 25;
};
static void videoMpu(Sender& tx, const Video& v, uint32_t number, const Send& o) {
    tx.mpu(number, MpuMetadata, 0, v.meta);
    for (int f = 0; f < o.fragments; f++) {
        const size_t k = (size_t)(o.from + f) % v.moof.size();
        MpuFragment table;
        CHECK(readMpuFragment(v.moof[k].data(), v.moof[k].size(), v.init, table) && table.sizes.size() == 25);
        auto moof = [&] {
            if (o.noMoof) return;
            tx.mpu(number, MpuMovieFragment, 1, Bytes(v.moof[k].begin(), v.moof[k].begin() + 100));
            tx.mpu(number, MpuMovieFragment, 3, Bytes(v.moof[k].begin() + 100, v.moof[k].end()));
        };
        if (!o.moofLast) moof();
        size_t at = 0;
        for (int i = 0; i < (int)table.sizes.size() && i < o.stopAt; at += table.sizes[(size_t)i], i++) {
            if (!f && i == o.absent) continue;
            const size_t size = table.sizes[(size_t)i], cut = std::min(std::max<size_t>(size / 2, 8), size - 1);
            for (int half = 0; half < 2; half++) {
                if (!f && i == o.halve && half) continue;
                Bytes u = words({at32(v.moof[k], findType(v.moof[k], "mfhd") + 8), (uint32_t)((o.through ? 25 * f : 0) + i + 1),
                                 (uint32_t)(half ? cut : 0)});
                put(u, 0, 2);
                u.insert(u.end(), v.mdat[k].begin() + (long)(at + (half ? cut : 0)), v.mdat[k].begin() + (long)(at + (half ? size : cut)));
                tx.mpu(number, MpuMfu, half ? 3 : 1, u);
            }
        }
        if (o.moofLast) moof();
    }
}
static uint32_t tfdtOf(const Bytes& s) { return at32(s, findType(s, "tfdt") + 12); }
static size_t countOf(const Bytes& s) { return at32(s, findType(s, "trun") + 8); }
struct Sink {
    MmtpService svc{0, 1, 2};
    std::vector<Bytes> video, audio;
    Sink() {
        svc.onObject = [this](uint16_t, const std::string& h, bool init, const Bytes& d) {
            if (!init) (h == "vide" ? video : audio).push_back(d);
        };
    }
};

// every sample sent out decodes to one picture
static void decodes(const Video& v, const std::vector<Bytes>& segments) {
    const size_t c = findType(v.init.init, "hvcC");
    CHECK(c);
    const size_t extra = at32(v.init.init, c - 4) - 8;
    AVCodecContext* ctx = avcodec_alloc_context3(avcodec_find_decoder(AV_CODEC_ID_HEVC));
    ctx->extradata = (uint8_t*)av_mallocz(extra + AV_INPUT_BUFFER_PADDING_SIZE);
    std::memcpy(ctx->extradata, &v.init.init[c + 4], extra);
    ctx->extradata_size = (int)extra;
    ctx->err_recognition = AV_EF_CRCCHECK | AV_EF_EXPLODE;
    CHECK(avcodec_open2(ctx, nullptr, nullptr) == 0);
    AVPacket* pkt = av_packet_alloc();
    AVFrame* frame = av_frame_alloc();
    size_t sent = 0, got = 0;
    auto drain = [&] { while (avcodec_receive_frame(ctx, frame) == 0) got++; };
    for (const Bytes& s : segments) {
        MpuFragment f;
        CHECK(readMpuFragment(s.data(), s.size(), v.init, f));
        size_t at = findType(s, "mdat") + 4;
        for (uint32_t size : f.sizes) {
            CHECK(av_new_packet(pkt, (int)size) == 0);
            std::memcpy(pkt->data, &s[at], size);
            at += size;
            CHECK(avcodec_send_packet(ctx, pkt) == 0);
            sent++;
            av_packet_unref(pkt);
            drain();
        }
    }
    avcodec_send_packet(ctx, nullptr);
    drain();
    CHECK(sent > 0 && got == sent);
    av_frame_free(&frame);
    av_packet_free(&pkt);
    avcodec_free_context(&ctx);
}

static void videoLoss(const Video& v) {
    {   // B1, B2: losses with the next MPU on time
        Sink k;
        Sender tx{k.svc};
        for (int i = 0; i < 9; i++) {
            Send o;
            o.from = i;
            o.halve = i == 3 ? 3 : i == 4 ? 2 : i == 5 ? 0 : -1;
            o.noMoof = i == 6;
            videoMpu(tx, v, 1000 + (uint32_t)i, o);
        }
        CHECK(k.video.size() == 7 && k.svc.stats().mpusDropped == 2);
        if (k.video.size() == 7) {
            const int mpu[7] = {0, 1, 2, 3, 4, 7, 8};
            for (int i = 0; i < 7; i++) {
                CHECK(countOf(k.video[(size_t)i]) == (i == 3 ? 3u : i == 4 ? 24u : 25u));
                CHECK(tfdtOf(k.video[(size_t)i]) - tfdtOf(k.video[0]) == (uint32_t)mpu[i] * 12800);
                MpuFragment f;
                CHECK(readMpuFragment(k.video[(size_t)i].data(), k.video[(size_t)i].size(), v.init, f));
                uint64_t total = 0;
                for (uint32_t d : f.durations) total += d;
                CHECK(total == 12800);
            }
            decodes(v, k.video);
        }
    }
    for (int variant = 0; variant < 4; variant++) {   // B3, B4: two movie fragments, both numberings, moof before and after
        Sink k;
        Sender tx{k.svc};
        for (int i = 0; i < 4; i++) {
            Send o;
            o.fragments = 2;
            o.through = variant & 1;
            o.moofLast = variant & 2;
            o.absent = i == 1 ? 4 : -1;
            videoMpu(tx, v, 20 + (uint32_t)i, o);
        }
        const MmtpStats st = k.svc.stats();
        CHECK(k.video.size() == 8 && st.mpusDelivered == 4 && st.fragmentsDelivered == 8 && st.fragmentsLost == 0);
        for (size_t j = 0; j < k.video.size(); j++) {
            CHECK(countOf(k.video[j]) == (j == 2 ? 4u : 25u));
            CHECK(tfdtOf(k.video[j]) - tfdtOf(k.video[0]) == j * 12800);
        }
    }
    {   // B6: an asset that stops in the middle of an MPU
        Sink k;
        Sender tx{k.svc};
        tx.mpuPid = 100;
        Send half;
        half.stopAt = 12;
        videoMpu(tx, v, 7, half);
        tx.mpuPid = 200;
        for (uint32_t n = 100; n < 180; n++) videoMpu(tx, v, n, Send());
        const MmtpStats st = k.svc.stats();
        CHECK(st.mpusDelivered == 81 && st.mpusDropped == 0 && st.mpusRepaired == 1 && k.video.size() == 81);
    }
    {   // B10, B11: one repair, counted once
        Sink k;
        Sender tx{k.svc};
        for (int i = 0; i < 5; i++) {
            Send o;
            o.from = i;
            o.halve = i == 3 ? 6 : -1;
            videoMpu(tx, v, 1000 + (uint32_t)i, o);
        }
        const MmtpStats st = k.svc.stats();
        CHECK(st.mpusDelivered == 5 && st.mpusDropped == 0 && st.mpusRepaired == 1 && st.fragmentsRepaired == 1 && st.samplesLost == 1);
        CHECK(st.samplesCut == 0 || st.samplesCut == 18);
    }
    {   // B12: one sound MPU, three of video, then silence
        Sink k;
        Sender tx{k.svc};
        tx.packet(MmtpSignalling, 0, mpt(0x20, {{"hev1", 36, 0, 0}, {"mp4a", 35, 0, 0}}));
        tx.media(1, -1);
        tx.mpuPid = 36;
        for (int i = 0; i < 3; i++) { Send o; o.from = i; videoMpu(tx, v, 1 + (uint32_t)i, o); }
        CHECK(k.svc.stats().mpusDelivered == 4 && k.svc.stats().mpusDropped == 0);
    }
    for (bool bySequence : {false, true}) {   // B13, B14: where the assets are placed
        Sink k;
        k.svc.setAlignBySequence(bySequence);
        Sender tx{k.svc};
        const uint64_t t = (uint64_t)3900000000u << 32;
        tx.packet(MmtpSignalling, 0, mpt(0x20, {{"hev1", 36, 0, 0}, {"mp4a", 35, 0, 0}}));
        tx.packet(MmtpSignalling, 0, mpt(0x11, {{"hev1", 36, 1000, t}, {"mp4a", 35, 1000, t + (1ull << 30)}}));
        tx.packet(MmtpSignalling, 0, mpt(0x11, {{"hev1", 36, 1001, t + (1ull << 32)}}));
        tx.mpuPid = 36;
        videoMpu(tx, v, 1000, Send());
        tx.mpuPid = 35;
        tx.media(1000, -1);
        tx.mpuPid = 36;
        Send second;
        second.from = 1;
        videoMpu(tx, v, 1001, second);
        CHECK(k.video.size() == 2 && k.audio.size() == 1);
        if (k.video.size() == 2 && k.audio.size() == 1) {
            const double shown = (tfdtOf(k.video[0]) + 1024) / 12800.0, sound = tfdtOf(k.audio[0]) / 48000.0;
            CHECK(std::fabs(sound - shown - (bySequence ? 0.0 : 0.25)) < 0.002);
            CHECK(tfdtOf(k.video[1]) - tfdtOf(k.video[0]) == 12800);
        }
    }
}

// B5: very many tiny pieces for one MPU
static void flood() {
    for (size_t bytes : {1u, 0u}) {
        MmtpService svc(0, 1, 2);
        Sender tx{svc};
        for (uint32_t p = 0; p < 4000; p++) {
            Bytes units;
            for (uint32_t i = 0; i < 90; i++) {
                put(units, kMfuHeaderBytes + bytes, 2);
                add(units, words({1, 1, p * 90 + i}));
                put(units, 0, 2);
                add(units, Bytes(bytes, 7));
            }
            Bytes o;
            put(o, units.size() + 6, 2);
            add(o, {0x29, 0});
            put(o, 42, 4);
            add(o, units);
            tx.packet(MmtpMpu, 35, o);
        }
        CHECK(svc.stats().mpusDropped == (bytes ? 1 : 0) && svc.stats().bad == 0);
    }
}

// B7, B8, B9: cutting sample tables
static void tables() {
    MpuFragment f;
    f.sizes.assign(9, 1); f.durations.assign(9, 100); f.flags.assign(9, 0x10000); f.flags[0] = 0;
    f.compositionOffsets = {900, 0, 0, 0, 0, 0, 0, 0, 0};   // not in use: the flag word has no 0x800
    f.trunFlags = 0x000301;
    CHECK((playableSamples(f, "vide", {1, 1, 1, 1, 1, 1, 0, 1, 1}, {}, true) == std::vector<char>{1, 1, 1, 1, 1, 1, 0, 0, 0}));

    f.flags[5] = 0;
    f.compositionOffsets = {200, 500, 200, 0, 100, 500, 200, 0, 100};
    f.trunFlags = 0x000B01;
    CHECK((playableSamples(f, "vide", {1, 1, 1, 0, 1, 1, 0, 1, 1}, {}, true) == std::vector<char>{1, 0, 0, 0, 0, 0, 0, 0, 0}));

    MpuFragment g, cut;
    g.trackId = 1;
    g.sizes = {10, 20, 30, 40, 50}; g.durations.assign(5, 100); g.flags.assign(5, 0);
    g.compositionOffsets = {0, 200, 0, 0, 0};
    g.trunFlags = 0x000B01;
    g.trafOther = box("sdtp", {0, 0, 0, 0, 1, 2, 3, 4, 5});
    add(g.trafOther, box("sbgp", words({0, 0, 0})));
    uint64_t lead = 0;
    CHECK(keepSamples(g, {0, 1, 0, 1, 0}, cut, lead));
    CHECK(lead == 100 && cut.sizes == std::vector<uint32_t>({20, 40}) && cut.durations == std::vector<uint32_t>({200, 200}));
    CHECK(cut.compositionOffsets == std::vector<int64_t>({200, 0}) && cut.mediaBytes == 60);
    CHECK(cut.trunFlags == 0x000F01 && cut.trunEntries.size() == 32);
    CHECK(cut.trafOther == box("sdtp", {0, 0, 0, 0, 2, 4}));
    const Bytes seg = buildMediaSegment(cut, 7, 1000, Bytes(60, 9));
    CHECK(at32(seg, findType(seg, "mfhd") + 8) == 7 && tfdtOf(seg) == 1000 && countOf(seg) == 2);
    CHECK(at32(seg, findType(seg, "trun") + 12) == findType(seg, "mdat") + 4 - (findType(seg, "moof") - 4));
    CHECK(!keepSamples(g, {0, 0, 0, 0, 0}, cut, lead));
}

int main(int argc, char** argv) {
    orderAndNumbering();
    tables();
    flood();
    const Video video = readVideo(argc > 1 ? argv[1] : "tests/data/route_video.mp4");
    if (video.moof.size() >= 3) videoLoss(video);
    else CHECK(!"the video file");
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
    bare.trunFlags = 0x800;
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
    tx.packet(MmtpSignalling, 0, mpt(0x20, {{"mp4a", 35, 7, (uint64_t)3900000000u << 32}}));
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
    CHECK(st.bad == 0 && st.fragmentsRepaired == 1 && st.samplesLost == 1 && st.mpusDelivered == 3 && st.mpusRepaired == 1);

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
    CHECK(bareSvc.assets().empty() && bareSvc.stats().mpusDelivered == 2);
    return failures ? 1 : 0;
}
