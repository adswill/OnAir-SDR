// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// IP over DVB against packets built by hand: GSE (ETSI TS 102 606-1), MPE (ETSI EN 301 192), ULE (RFC 4326),
// IPv4 reassembly (RFC 791) and the capture file. The CRC here is worked bit by bit from the polynomial.
#include "dect2/dvbs/dvbs_ip.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <initializer_list>
using namespace dect2;
using namespace dect2::dvbsip;
#include "../common/test_util.h"

static Bytes cat(std::initializer_list<Bytes> parts) {
    Bytes o;
    for (const Bytes& p : parts) o.insert(o.end(), p.begin(), p.end());
    return o;
}
static Bytes u16(unsigned v) { return {(uint8_t)(v >> 8), (uint8_t)v}; }
static Bytes cut(const Bytes& b, size_t from, size_t to) { return Bytes(b.begin() + (long)from, b.begin() + (long)to); }

// x^32 + 0x04C11DB7, register preset to ones, most significant bit first, nothing inverted at the end
static Bytes crc(const Bytes& b) {
    uint32_t r = 0xFFFFFFFFu;
    for (uint8_t byte : b)
        for (int k = 7; k >= 0; k--) {
            const bool out = ((r >> 31) ^ (byte >> k)) & 1;
            r <<= 1;
            if (out) r ^= 0x04C11DB7u;
        }
    return cat({u16(r >> 16), u16(r & 0xFFFF)});
}
static Bytes withCrc(const Bytes& b) { return cat({b, crc(b)}); }

static unsigned onesSum(const Bytes& b) {
    uint32_t s = 0;
    for (size_t i = 0; i < b.size(); i++) s += (i & 1) ? b[i] : (uint32_t)b[i] << 8;
    while (s >> 16) s = (s & 0xFFFF) + (s >> 16);
    return ~s & 0xFFFF;
}

// IPv4 header (RFC 791) around a body; field is the flags and fragment offset word
static Bytes ipv4(const Bytes& body, unsigned id = 1, unsigned field = 0) {
    Bytes h = cat({{0x45, 0}, u16(20 + (unsigned)body.size()), u16(id), u16(field), {64, 17, 0, 0}, {10, 0, 0, 1}, {239, 1, 2, 3}});
    const unsigned c = onesSum(h);
    h[10] = (uint8_t)(c >> 8);
    h[11] = (uint8_t)c;
    return cat({h, body});
}
static Bytes udp(size_t n, unsigned id = 1) {
    Bytes data(n);
    for (size_t i = 0; i < n; i++) data[i] = (uint8_t)(i * 7 + id);
    return ipv4(cat({u16(1000), u16(2000), u16(8 + (unsigned)n), u16(0), data}), id);
}

// ---------------------------------------------------------------- GSE

// S, E, label type (2 bits), GSE_Length (12 bits) counting what follows
static Bytes gse(bool s, bool e, unsigned lt, const Bytes& body) {
    return cat({u16((s ? 0x8000u : 0u) | (e ? 0x4000u : 0u) | lt << 12 | (unsigned)body.size()), body});
}
static const Bytes kMac = {2, 3, 4, 5, 6, 7};

static std::vector<Pdu> run(GseDecoder& d, const Bytes& field) {
    std::vector<Pdu> out;
    d.dataField(field.data(), field.size(), false, out);
    return out;
}

static void testGse() {
    const Bytes ip = udp(40);
    {   // complete packets: 6-byte, 3-byte, no label, re-use; padding may hold anything
        GseDecoder d;
        const auto out = run(d, cat({gse(true, true, 0, cat({u16(0x0800), kMac, ip})), gse(true, true, 3, cat({u16(0x0800), ip})),
                                     gse(true, true, 1, cat({u16(0x0800), {9, 8, 7}, ip})), gse(true, true, 2, cat({u16(0x0800), ip})),
                                     {0, 0, 0xFF, 0x55}}));
        CHECK(out.size() == 4, "%zu PDUs", out.size());
        CHECK(d.stats.errors == 0, "%d errors", (int)d.stats.errors);
        if (out.size() == 4) {
            CHECK(out[0].protocol == 0x0800 && out[0].data == ip && out[0].label.type == 0 && out[0].label.text() == "02:03:04:05:06:07", "first");
            CHECK(out[1].label.type == 0 && out[1].label.text() == "02:03:04:05:06:07" && out[1].data == ip, "re-used label");
            CHECK(out[2].label.type == 1 && out[2].label.text() == "09:08:07", "3-byte label");
            CHECK(out[3].label.type == 2 && out[3].data == ip, "broadcast");
        }
    }
    {   // re-use as the first packet of a field, or after a packet without a label, is discarded
        GseDecoder d;
        const Bytes reuse = gse(true, true, 3, cat({u16(0x0800), ip}));
        run(d, gse(true, true, 0, cat({u16(0x0800), kMac, ip})));
        CHECK(run(d, reuse).empty(), "label re-use crossed a data field");
        CHECK(run(d, cat({gse(true, true, 2, cat({u16(0x0800), ip})), reuse})).size() == 1, "label re-use after no label");
        const auto out = run(d, cat({reuse, gse(true, true, 2, cat({u16(0x0800), ip}))}));
        CHECK(out.size() == 1, "the packet behind a discarded one: %zu", out.size());
    }
    // a fragmented PDU: Frag ID 5; the CRC covers total length, protocol type, label and data
    const Bytes covered = cat({u16(2 + 6 + (unsigned)ip.size()), u16(0x0800), kMac, ip});
    const Bytes start = gse(true, false, 0, cat({{5}, cut(covered, 0, 20)}));
    const Bytes middle = gse(false, false, 3, cat({{5}, cut(covered, 20, 50)}));
    const Bytes end = gse(false, true, 3, cat({{5}, cut(covered, 50, covered.size()), crc(covered)}));
    {
        GseDecoder d;
        CHECK(run(d, start).empty() && run(d, middle).empty(), "early delivery");
        const auto out = run(d, end);
        CHECK(out.size() == 1 && out[0].data == ip && out[0].protocol == 0x0800 && out[0].crcOk == 1, "reassembly");
        CHECK(run(d, end).empty() && d.stats.orphans == 1, "Frag ID not freed");
    }
    {   // wrong CRC
        GseDecoder d;
        Bytes bad = end;
        bad.back() ^= 1;
        CHECK(run(d, cat({start, middle, bad})).empty() && d.stats.crcBad == 1, "bad CRC delivered");
    }
    {   // total length that disagrees, with a CRC that matches what was sent
        GseDecoder d;
        Bytes wrong = covered;
        wrong[1] ^= 4;
        CHECK(run(d, cat({gse(true, false, 0, cat({{5}, cut(wrong, 0, 20)})),
                          gse(false, true, 3, cat({{5}, cut(wrong, 20, wrong.size()), crc(wrong)}))})).empty(), "total length not checked");
    }
    {   // a second start under the same Frag ID replaces the first
        GseDecoder d;
        CHECK(run(d, cat({start, start, middle, end})).size() == 1 && d.stats.collisions == 1, "restart");
    }
    {   // the CRC-32 may not straddle the last two packets
        GseDecoder d;
        const Bytes all = cat({covered, crc(covered)});
        CHECK(run(d, cat({gse(true, false, 0, cat({{5}, cut(all, 0, all.size() - 2)})),
                          gse(false, true, 3, cat({{5}, cut(all, all.size() - 2, all.size())}))})).empty(), "split CRC accepted");
    }
    for (int gap : {254, 256}) {   // reassembly time-out
        GseDecoder d;
        run(d, cat({start, middle}));
        for (int i = 0; i < gap; i++) run(d, Bytes{0, 0});
        const size_t got = run(d, end).size();
        CHECK(got == (gap < 255 ? 1u : 0u), "after %d empty fields: %zu", gap, got);
        CHECK(d.stats.timeouts == (gap < 255 ? 0u : 1u), "time-out count %d", (int)d.stats.timeouts);
    }
    {   // protocol types (RFC 4326 section 4.4): optional extension headers are skipped, unknown mandatory ones are not
        GseDecoder d;
        const Bytes optional = cat({{0xAA, 0xBB, 0xCC, 0xDD}, u16(0x0800), ip});         // H-LEN 3: six bytes
        const Bytes bridged = cat({kMac, kMac, u16(0x0800), ip, {0, 0, 0, 0}});
        const auto out = run(d, cat({gse(true, true, 2, cat({u16(0x0301), optional})), gse(true, true, 2, cat({u16(0x0001), bridged})),
                                     gse(true, true, 2, cat({u16(0x0042), ip}))}));
        CHECK(out.size() == 3, "%zu PDUs", out.size());
        const uint8_t* at = nullptr;
        IpInfo info;
        if (out.size() == 3) {
            CHECK(GseIp::ipOf(out[0], at, info) && Bytes(at, at + info.len) == ip, "optional extension header");
            CHECK(GseIp::ipOf(out[1], at, info) && Bytes(at, at + info.len) == ip, "bridged frame");
            CHECK(!GseIp::ipOf(out[2], at, info), "unknown mandatory header");
        }
    }
    {   // the encapsulator against the same layout, and a round trip through the variant chooser
        GseEncapsulator e;
        Label l;
        l.type = 0;
        memcpy(l.b.data(), kMac.data(), 6);
        e.push(0x0800, l, ip);
        CHECK(e.packets(200) == gse(true, true, 0, cat({u16(0x0800), kMac, ip})), "complete packet bytes");
        e.push(0x0800, l, ip);
        GseIp g;
        std::vector<IpPacket> got;
        while (e.queued()) {
            const Bytes f = e.fill(40);
            g.dataField(f.data(), f.size(), got);
        }
        CHECK(got.size() == 1 && got[0].data == ip && g.chosen() == 0, "%zu packets, variant %d", got.size(), g.chosen());
    }
    {   // high efficiency mode: a packet across two data fields, SYNCD in bits to the first start
        const Bytes a = gse(true, true, 2, cat({u16(0x0800), ip})), b = gse(true, true, 2, cat({u16(0x0800), udp(8)}));
        HemDeframer h;
        Bytes out;
        const Bytes first = cut(a, 0, 30), second = cat({cut(a, 30, a.size()), b});
        h.dataField(first.data(), first.size(), 0, out);
        h.dataField(second.data(), second.size(), (uint16_t)((a.size() - 30) * 8), out);
        CHECK(out == cat({a, b}), "HEM join: %zu bytes", out.size());
    }
}

// ---------------------------------------------------------------- transport stream

static Bytes ts(unsigned pid, unsigned cc, bool start, const Bytes& payload) {
    Bytes t = cat({{0x47}, u16((start ? 0x4000u : 0u) | pid), {(uint8_t)(0x10 | (cc & 15))}, payload});
    t.resize(188, 0xFF);
    return t;
}

// ---------------------------------------------------------------- MPE

// flags: reserved(2) payload_scrambling(2) address_scrambling(2) LLC_SNAP(1) current_next(1)
static Bytes mpe(const Bytes& body, unsigned flags = 0xC1, unsigned number = 0, unsigned last = 0) {
    return withCrc(cat({{0x3E}, u16(0xB000u | (unsigned)(9 + body.size() + 4)),
                        {kMac[5], kMac[4], (uint8_t)flags, (uint8_t)number, (uint8_t)last, kMac[3], kMac[2], kMac[1], kMac[0]}, body}));
}

static std::vector<Bytes> mpeRun(const std::vector<Bytes>& sections, MpeStats* stats = nullptr) {
    MpeExtractor m;
    std::vector<Bytes> out;
    unsigned cc = 0;
    for (const Bytes& s : sections) {
        const Bytes t = ts(0x100, cc++, true, cat({{0}, s}));
        m.packet(t.data(), out);
    }
    if (stats) *stats = m.stats;
    return out;
}

static void testMpe() {
    const Bytes ip = udp(40);
    CHECK(buildMpeSection(kMac.data(), ip) == mpe(ip), "section layout");
    CHECK(mpeRun({mpe(ip)}) == std::vector<Bytes>{ip}, "plain datagram");
    CHECK(mpeRun({mpe(cat({ip, {1, 2, 3, 4}}))}) == std::vector<Bytes>{ip}, "stuffing bytes");
    CHECK(mpeRun({mpe(cat({{0xAA, 0xAA, 0x03, 0, 0, 0}, u16(0x0800), ip}), 0xC3)}) == std::vector<Bytes>{ip}, "LLC/SNAP");
    MpeStats st;
    CHECK(mpeRun({mpe(ip, 0xD1)}, &st).empty() && st.skipped == 1, "scrambled payload");
    CHECK(mpeRun({mpe(ip, 0xC5)}) == std::vector<Bytes>{ip}, "scrambled address only");
    Bytes bad = mpe(ip);
    bad[20] ^= 1;
    CHECK(mpeRun({bad}, &st).empty() && st.badSections == 1, "bad CRC");
    const Bytes a = cut(ip, 0, 30), b = cut(ip, 30, 50), c = cut(ip, 50, ip.size());
    CHECK(mpeRun({mpe(a, 0xC1, 0, 2), mpe(b, 0xC1, 1, 2), mpe(c, 0xC1, 2, 2)}) == std::vector<Bytes>{ip}, "datagram in three sections");
    CHECK(mpeRun({mpe(a, 0xC1, 0, 2), mpe(c, 0xC1, 2, 2)}).empty(), "section missing");
}

// ---------------------------------------------------------------- ULE

// D, Length (from after Type to the end of the CRC), Type, [address], PDU, CRC over all before it
static Bytes sndu(unsigned type, const Bytes& pdu, bool address = false) {
    const unsigned len = (unsigned)((address ? 6 : 0) + pdu.size() + 4);
    return withCrc(cat({u16((address ? 0u : 0x8000u) | len), u16(type), address ? kMac : Bytes(), pdu}));
}

struct Ule {
    UleExtractor u;
    unsigned cc = 0;
    std::vector<Bytes> out;
    void send(bool start, const Bytes& payload) {
        const Bytes t = ts(0x200, cc++, start, payload);
        u.packet(t.data(), out);
    }
    // three good SNDUs, after which the PID is taken to carry ULE
    Ule() {
        for (int i = 0; i < 3; i++) send(true, cat({{0}, sndu(0x0800, udp(8, 50))}));
        CHECK(out.size() == 1, "acceptance: %zu", out.size());
        out.clear();
    }
};

static void testUle() {
    const Bytes ip = udp(40), small = udp(8, 2), big = udp(250, 3);
    CHECK(buildUleSndu(0x0800, ip) == sndu(0x0800, ip), "SNDU without address");
    CHECK(buildUleSndu(0x0800, ip, kMac.data()) == sndu(0x0800, ip, true), "SNDU with address");
    {
        Ule u;
        u.send(true, cat({{0}, sndu(0x0800, ip, true), sndu(0x0800, small)}));
        CHECK((u.out == std::vector<Bytes>{ip, small}), "packed: %zu", u.out.size());
        u.out.clear();
        u.send(true, cat({{0}, sndu(0x0200, cat({{1, 2}, u16(0x0800), ip}))}));
        u.send(true, cat({{0}, sndu(0x0001, cat({kMac, kMac, u16(0x0800), small}))}));
        u.send(true, cat({{0}, sndu(0x0000, ip)}));                       // test SNDU: discarded
        CHECK((u.out == std::vector<Bytes>{ip, small}), "extension headers: %zu", u.out.size());
    }
    const Bytes s = sndu(0x0800, big);
    const Bytes head = cut(s, 0, 183), tail = cut(s, 183, s.size());
    {   // across two packets, the pointer naming what is left
        Ule u;
        u.send(true, cat({{0}, head}));
        u.send(true, cat({{(uint8_t)tail.size()}, tail, sndu(0x0800, small)}));
        CHECK((u.out == std::vector<Bytes>{big, small}), "pointer: %zu", u.out.size());
    }
    {   // a pointer that disagrees drops the open SNDU
        Ule u;
        u.send(true, cat({{0}, head}));
        u.send(true, cat({{(uint8_t)(tail.size() + 1)}, tail, {0}, sndu(0x0800, small)}));
        CHECK(u.out == std::vector<Bytes>{small}, "delimiting error: %zu", u.out.size());
    }
    {   // nothing may start behind an SNDU that ends in a packet without the start indicator
        Ule u;
        u.send(true, cat({{0}, head}));
        u.send(false, cat({tail, sndu(0x0800, small)}));
        CHECK(u.out == std::vector<Bytes>{big}, "packed without a pointer: %zu", u.out.size());
    }
    {   // one byte left over ends the reassembly: the next packet without a start is ignored
        Ule u;
        const Bytes fill = sndu(0x0800, udp(146, 4));                     // 182 bytes: one is left after the pointer and this
        u.send(true, cat({{0}, fill, {0xFF}}));
        u.send(false, sndu(0x0800, small));
        CHECK(u.out.size() == 1, "idle after one byte: %zu", u.out.size());
    }
    {   // a bad CRC discards the rest of the payload
        Ule u;
        Bytes bad = sndu(0x0800, small);
        bad.back() ^= 1;
        u.send(true, cat({{0}, bad, sndu(0x0800, small)}));
        CHECK(u.out.empty() && u.u.stats.badCrc == 1, "after a bad CRC: %zu", u.out.size());
    }
    {   // Length 4 or less is invalid, as is the end indicator
        Ule u;
        u.send(true, cat({{0}, withCrc(cat({u16(0x8004), u16(0x0800)})), sndu(0x0800, small)}));
        u.send(true, cat({{0, 0xFF, 0xFF}, sndu(0x0800, small)}));
        CHECK(u.out.empty(), "invalid length: %zu", u.out.size());
    }
    {   // a transport error drops what is held; a repeated packet is ignored
        Ule u;
        u.send(true, cat({{0}, head}));
        Bytes t = ts(0x200, u.cc, false, tail);
        t[1] |= 0x80;
        u.u.packet(t.data(), u.out);
        u.send(false, tail);
        CHECK(u.out.empty(), "transport error");
        u.send(true, cat({{0}, head}));
        u.cc--;
        u.send(true, cat({{0}, head}));
        u.send(false, tail);
        CHECK(u.out == std::vector<Bytes>{big}, "duplicate: %zu", u.out.size());
    }
    {   // the packetiser's own output
        Ule u;
        const std::vector<Bytes> in = {sndu(0x0800, big), sndu(0x0800, small), sndu(0x0800, ip)};
        uint8_t cc = (uint8_t)(u.cc & 15);
        for (const Bytes& t : packetizeUle(0x200, cc, in)) u.u.packet(t.data(), u.out);
        CHECK((u.out == std::vector<Bytes>{big, small, ip}), "packetizeUle: %zu", u.out.size());
    }
}

// ---------------------------------------------------------------- IP and capture

static void testIp() {
    const Bytes ip = udp(100, 9);
    IpInfo info;
    CHECK(parseIp(ip.data(), ip.size(), info) && info.sport == 1000 && info.dport == 2000 && info.len == ip.size(), "parse");
    CHECK(addrString(info.dst, false) == "239.1.2.3", "address");
    CHECK(udpChecksumOk(ip.data(), info) == -1, "no UDP checksum");
    const uint8_t src[4] = {10, 0, 0, 1}, dst[4] = {10, 0, 0, 2};
    const Bytes summed = buildUdpV4(src, dst, 1, 2, {1, 2, 3}, true);
    CHECK(parseIp(summed.data(), summed.size(), info) && udpChecksumOk(summed.data(), info) == 1, "UDP checksum");
    Bytes broken = ip;
    broken[8]--;
    CHECK(!parseIp(broken.data(), broken.size(), info), "header checksum");

    const Bytes body = cut(ip, 20, ip.size());
    const Bytes f0 = ipv4(cut(body, 0, 40), 9, 0x2000), f1 = ipv4(cut(body, 40, 80), 9, 0x2000 | 5), f2 = ipv4(cut(body, 80, body.size()), 9, 10);
    IpSink sink;
    std::vector<Bytes> got;
    sink.onUdp = [&](const IpInfo&, const uint8_t*, const uint8_t* p, size_t n, double) { got.emplace_back(p, p + n); };
    const char* dir = std::getenv("TMPDIR");
    const std::string path = std::string(dir ? dir : ".") + "/ip_layer_test.pcap";
    CHECK(sink.pcap.open(path), "open %s", path.c_str());
    for (const Bytes* f : {&f2, &f0, &f1}) sink.push(f->data(), f->size(), 12.5);
    sink.pcap.close();
    CHECK(sink.frag.reassembled == 1 && got.size() == 1 && got[0] == cut(ip, 28, ip.size()), "fragments");
    Bytes file(24 + 16 + ip.size() + 8);
    FILE* in = std::fopen(path.c_str(), "rb");
    if (in) {
        file.resize(std::fread(file.data(), 1, file.size(), in));
        std::fclose(in);
    }
    std::remove(path.c_str());
    CHECK(file.size() == 24 + 16 + ip.size() && file[0] == 0xD4 && file[3] == 0xA1 && file[20] == 101 && file[24] == 12 &&
          cut(file, 40, file.size()) == ip, "capture file: %zu bytes", file.size());
}

int main() {
    const Bytes check = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    CHECK(crc32Mpeg2(check.data(), check.size()) == 0x0376E6E7u && crc(check) == (Bytes{0x03, 0x76, 0xE6, 0xE7}), "CRC-32");
    testGse();
    testMpe();
    testUle();
    testIp();
    return testSummary("dvbs ip");
}
