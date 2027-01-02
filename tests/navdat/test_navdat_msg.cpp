// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// NAVDAT messages: packets, the head with the area examples of M.2010-3 Table 23, text, and the reassembler with lost packets, repeats, a number used
// again, and hostile input.
#include "dect2/common/bits.h"
#include "dect2/navdat/navdat_files.h"
#include <cmath>
#include <random>
#include <set>
using namespace dect2;
using namespace dect2::navdat;
#include "../common/test_util.h"

using Crc = Assumptions::Crc;
using Bytes = std::vector<uint8_t>;
static constexpr Crc kCrc = Crc::OnesInverted;
static std::mt19937 rng(11);
static Bytes randomBytes(size_t n) { Bytes b(n); for (auto& x : b) x = (uint8_t)(rng() >> 24); return b; }
static Bytes textBytes(size_t n, const char* seed) { Bytes b; while (b.size() < n) for (const char* p = seed; *p && b.size() < n; p++) b.push_back((uint8_t)*p); for (size_t i = 0; i < n; i += 37) b[i] = (uint8_t)('A' + rng() % 26); return b; }
static MessageHead head(int number, int subject = 27) { MessageHead h; h.number = number; h.subject = subject; h.priority = 1; return h; }
static double dms(int d, int m, int s) { return d + m / 60.0 + s / 3600.0; }

static void packets() {
    for (int bytes : {105, 114, 320, 3675}) for (Crc c : {Crc::OnesInverted, Crc::Ones, Crc::Zero}) {
        for (int n = 0; n <= bytes; n++) {
            if (bytes > 400 && n > 3 && n < bytes - 9) continue;
            const Bytes d = randomBytes((size_t)n);
            PacketHeader h, r;
            h.toggle = n & 1; h.first = n & 2; h.last = n & 4; h.id = (n * 7 + 1) & 1023; h.reserved = n & 3;
            const Bits b = packPacket(h, d.data(), d.size(), bytes, c);
            const bool can = n == bytes - 4 || n <= bytes - 6;
            CHECK(b.empty() == !can, "packet of %d with %d bytes", bytes, n);
            if (!can) continue;
            Bytes u;
            CHECK((int)b.size() == bytes * 8 && parsePacket(b.data(), bytes, c, r, u) && u == d, "packet of %d with %d bytes does not come back", bytes, n);
            CHECK(r.toggle == h.toggle && r.first == h.first && r.last == h.last && r.id == h.id && r.reserved == h.reserved && r.padded == (n != bytes - 4), "packet header");
            Bits bad = b;
            bad[rng() % bad.size()] ^= 1;
            CHECK(!parsePacket(bad.data(), bytes, c, r, u), "a wrong bit went through");
        }
        // a length mark beyond the packet
        PacketHeader h, r;
        Bytes u;
        Bits b = packPacket(h, nullptr, 0, bytes, c);
        bits::putMsb(b.data(), 16, (uint64_t)bytes - 5, 16);
        bits::putMsb(b.data(), b.size() - 16, crc16(b.data(), b.size() - 16, c), 16);
        CHECK(!parsePacket(b.data(), bytes, c, r, u), "length beyond the packet");
        const Bits zero((size_t)bytes * 8, 0), ones((size_t)bytes * 8, 1);
        CHECK(!parsePacket(zero.data(), bytes, c, r, u) && !isFiller(zero.data(), bytes), "all zeros");
        CHECK(!parsePacket(ones.data(), bytes, c, r, u) && isFiller(ones.data(), bytes), "filler");
    }
    // the bits of the header, in the order of 5.1
    PacketHeader h;
    h.first = true; h.id = 5; h.reserved = 1;
    const uint8_t d[1] = {0x81};
    const Bits b = packPacket(h, d, 1, 20, kCrc);
    CHECK(bits::getMsb(b.data(), 0, 16) == 0x402D && bits::getMsb(b.data(), 16, 24) == 0x000181, "header bits");
    CHECK(packPacket(h, d, 0, 5, kCrc).empty(), "too small a packet");
}

static void heads() {
    MessageHead h = head(999, 63), r;
    h.priority = 3; h.count = 15; h.length = (uint32_t)kFileMax; h.packets = kPacketsMax; h.type = 2;
    Bytes b = packHead(h, kCrc);
    CHECK(b.size() == 16 && parseHead(b.data(), b.size(), kCrc, r) == 16, "general head");
    CHECK(r.mode == 0 && r.priority == 3 && r.subject == 63 && r.number == 999 && r.count == 15 && r.length == (uint32_t)kFileMax && r.packets == kPacketsMax && r.type == 2, "head fields");
    // 00 11 111111 1111100111 1111, length, packets, 10
    CHECK(bits::getPackedMsb(b.data(), 0, 24) == 0x3FFE7F && bits::getPackedMsb(b.data(), 24, 24) == 0xFFFFFF && bits::getPackedMsb(b.data(), 48, 16) == 0xFFFE, "head bits");
    for (size_t n = 0; n < b.size(); n++) CHECK(!parseHead(b.data(), n, kCrc, r), "truncated head of %zu", n);
    for (size_t i = 0; i < b.size() * 8; i++) { Bytes x = b; x[i / 8] ^= (uint8_t)(1 << (i % 8)); x.resize(33); CHECK(!parseHead(x.data(), x.size(), kCrc, r), "wrong bit %zu", i); }
    const Bytes zero(33, 0);
    CHECK(!parseHead(zero.data(), zero.size(), Crc::Zero, r), "all-zero head");

    h = head(1); h.length = 1; h.packets = 1;
    for (int mode : {1, 2}) {
        h.mode = mode; h.mmsi = "002241234";
        b = packHead(h, kCrc);
        CHECK(b.size() == 16 && parseHead(b.data(), b.size(), kCrc, r) && r.mode == mode && r.mmsi == "0022412340", "MMSI %s", r.mmsi.c_str());
        CHECK(bits::getPackedMsb(b.data(), 72, 40) == 0x0022412340, "MMSI digits");
    }
    auto refused = [&](auto&& change) { MessageHead x = head(1); x.length = 1; x.packets = 1; CHECK(packHead(x, kCrc).size() == 16, "a good head"); change(x); return packHead(x, kCrc).empty(); };
    CHECK(refused([](auto& x) { x.number = 1000; }) && refused([](auto& x) { x.number = 0; }) && refused([](auto& x) { x.subject = 64; }) && refused([](auto& x) { x.subject = 0; })
          && refused([](auto& x) { x.length = 0; }) && refused([](auto& x) { x.length = 1u << 24; }) && refused([](auto& x) { x.packets = 16384; }) && refused([](auto& x) { x.count = 16; })
          && refused([](auto& x) { x.type = 3; }) && refused([](auto& x) { x.mode = 1; }) && refused([](auto& x) { x.mode = 1; x.mmsi = "12a"; }) && refused([](auto& x) { x.mode = 2; x.mmsi = "12345678901"; })
          && refused([](auto& x) { x.mode = 3; x.area.p[2].lat = 90.1; }) && refused([](auto& x) { x.mode = 3; x.area.p[1].lon = NAN; }) && refused([](auto& x) { x.mode = 3; x.area.radiusNm = 311; }), "a head out of range");
    std::set<std::string> names;
    for (int s = -1; s < 65; s++) names.insert(subjectName(s));
    CHECK(names.size() == 49 && std::string(subjectName(27)) == "Meteorological warning" && std::string(subjectName(62)) == "Encrypted message" && std::string(subjectName(54)) == "Reserved"
          && std::string(subjectName(46)) == "Time and height of the tide", "subject names: %zu", names.size());
    CHECK(std::string(broadcastModeName(3)) == "Area" && std::string(priorityName(3)) == "Distress", "names");
}

// Table 23. Zone 2, position 4 is misprinted: its text says 56 seconds of latitude, its bits are those of 57
static void areas() {
    static const char* const print[2] = {
        "0000001" "00101111101010010110010001001011100111011" "00100101110010011000010001011000000001010" "00100000000100111001010000001011101000101" "00100001000100111000001111111011110011100" "00000",
        "0000010" "11010000101010010110101110110011100111011" "11011010110010011000101110100000000001010" "11011111000100111001101111110011101000101" "11011110000100111001110000000011110011100" "00000"};
    for (int z = 0; z < 2; z++) {
        const double s = z ? -1 : 1;
        MessageHead h = head(1), r;
        h.mode = 3; h.length = 1; h.packets = 1; h.area.zone = z + 1;
        h.area.p[0] = {s * dms(47, 42, 22), s * dms(137, 28, 59)};
        h.area.p[1] = {s * dms(37, 50, 24), s * dms(139, 0, 10)};
        h.area.p[2] = {s * dms(32, 4, 57), s * dms(129, 29, 5)};
        h.area.p[3] = {s * dms(33, 4, z ? 57 : 56), s * dms(127, 30, 28)};
        const Bytes b = packHead(h, kCrc);
        CHECK(b.size() == 33 && parseHead(b.data(), b.size(), kCrc, r) == 33 && r.area.valid && r.area.zone == z + 1 && !r.area.radiusNm, "area head");
        for (size_t i = 0; i < 176; i++) if ((int)bits::getPackedMsb(b.data(), 72 + i, 1) != print[z][i] - '0') { CHECK(false, "zone %d: bit %zu is not the printed one", z + 1, i); break; }
        for (int i = 0; i < 4; i++) CHECK(std::fabs(r.area.p[i].lat - h.area.p[i].lat) < 1e-9 && std::fabs(r.area.p[i].lon - h.area.p[i].lon) < 1e-9, "point %d", i);
    }
    // 0 degrees south and west is all ones, a circle has one point
    MessageHead h = head(1), r;
    h.mode = 3; h.length = 1; h.packets = 1;
    h.area.p[0] = {-dms(0, 30, 0), -dms(0, 0, 1)}; h.area.p[1] = {10, 10}; h.area.radiusNm = 95;
    Bytes b = packHead(h, kCrc);
    CHECK(bits::getPackedMsb(b.data(), 79, 20) == (0xFFu << 12 | 30u << 6) && bits::getPackedMsb(b.data(), 99, 21) == (0x1FFu << 12 | 1), "0 degrees south, west");
    CHECK(parseHead(b.data(), b.size(), kCrc, r) && std::fabs(r.area.p[0].lat + 0.5) < 1e-9 && std::fabs(r.area.p[0].lon + 1 / 3600.0) < 1e-9 && r.area.p[1].lat == 0 && r.area.radiusNm == 100, "circle");
    h.area = {};
    for (double lat : {90.0, -90.0, 0.0, -0.0, -1e-9, 59.99999999}) { h.area.p[3] = {lat, 2 * lat}; b = packHead(h, kCrc); CHECK(parseHead(b.data(), b.size(), kCrc, r) && r.area.valid && std::fabs(r.area.p[3].lat - lat) < 2e-4 && !(std::signbit(r.area.p[3].lat) && r.area.p[3].lat == 0), "latitude %g", lat); }
    // off the globe: 91 degrees, and 60 minutes
    for (uint32_t v : {91u << 12, 60u << 6}) {
        Bits x(33 * 8);
        bits::bytesToBitsMsb(b.data(), 33, x.data());
        bits::putMsb(x.data(), 79, v, 20);
        bits::putMsb(x.data(), 248, crc16(x.data(), 248, kCrc), 16);
        Bytes y(33);
        bits::bitsToBytesMsb(x.data(), 33, y.data());
        r = {};
        CHECK(parseHead(y.data(), 33, kCrc, r) == 33 && !r.area.valid, "off the globe");
    }
}

static void texts() {
    auto dec = [](const std::string& s, Assumptions::Text t = Assumptions::Text::Auto) { return decodeText((const uint8_t*)s.data(), s.size(), t); };
    auto valid = [](const std::string& s, bool cut = false) { return validUtf8((const uint8_t*)s.data(), s.size(), cut); };
    CHECK(dec("A\r\nB\rC\nD\tE\x07\x7F") == "A\nB\nC\nD E", "line breaks");
    CHECK(dec("K\xC3\xB8" "benhavn") == "K\xC3\xB8" "benhavn" && dec("K\xF8" "benhavn") == "K\xC3\xB8" "benhavn" && dec("K\xC3\xB8", Assumptions::Text::Latin1) == "K\xC3\x83\xC2\xB8", "UTF-8 and Latin-1");
    CHECK(dec("a\xE2\x80\xAE" "b\xEF\xBB\xBF" "c\xC2\xAD" "d") == "abcd" && dec("a\xF8", Assumptions::Text::Utf8) == "a\xEF\xBF\xBD", "invisible characters");
    for (const char* s : {"\xC0\x80", "\xE0\x80\x80", "\xED\xA0\x80", "\xF4\x90\x80\x80", "\xF8", "\x80", "a\xC3", "\xF0\x80\x80\x80"}) CHECK(!valid(s), "not UTF-8");
    const std::string all = "\xC3\xB8\xE2\x82\xAC\xF0\x9F\x9A\xA2z";
    for (size_t a = 0; a <= all.size(); a++) for (size_t b = a; b <= all.size(); b++) CHECK(valid(all.substr(a, b - a), true), "piece %zu to %zu", a, b);
    CHECK(valid(all) && !valid("K\xF8" "b", true) && !valid("\x80\x80\x80\x80", true) && valid(""), "a cut piece");
}

// ---------------------------------------------------------------- reassembler
struct Link {
    Reassembler r;
    int bytes = 105;
    void send(const std::vector<Bits>& p, const std::set<int>& lost = {}, int from = 0) {
        for (int i = from; i < (int)p.size(); i++) {
            Bits b = p[(size_t)i];
            if (lost.count(i)) b[77] ^= 1;
            CHECK(r.slot(b.data(), (int)b.size() / 8, kCrc) == (lost.count(i) ? Reassembler::Slot::Bad : Reassembler::Slot::Packet), "slot %d", i);
        }
    }
    void filler(int n) { const Bits f((size_t)bytes * 8, 1); while (n--) CHECK(r.slot(f.data(), bytes, kCrc) == Reassembler::Slot::Filler, "filler"); }
    const Received& last() const { static const Received none; return r.messages().empty() ? none : r.messages().back(); }
};
static std::vector<Bits> split(const MessageHead& h, const Bytes& d, bool toggle, int bytes = 105, int id = 0) { return splitMessage(h, d.data(), d.size(), bytes, kCrc, toggle, id); }

static void lengths() {
    for (int bytes : {105, 114, 320}) for (int mode : {0, 3}) for (Crc c : {kCrc, Crc::Zero}) {
        Reassembler r;
        const int room = bytes - 4, hb = headBytes(mode);
        for (int n = 1; n <= 3 * room + 3; n++) {
            MessageHead h = head(1 + n % 999);
            h.mode = mode;
            const Bytes d = randomBytes((size_t)n);
            const auto p = splitMessage(h, d.data(), d.size(), bytes, c, n & 1);
            const int total = hb + n, want = total / room + (total % room != 0) + (total % room == room - 1);
            CHECK((int)p.size() == want && packetCount((size_t)total, bytes) == want, "%d bytes: %zu packets, not %d", n, p.size(), want);
            for (const Bits& b : p) r.slot(b.data(), bytes, c);
            const auto done = r.takeCompleted();
            CHECK(done.size() == 1 && r.find(done[0]) && r.find(done[0])->data() == d && r.find(done[0])->head.packets == want && !r.current(), "%d bytes in packets of %d", n, bytes);
        }
    }
    const Bytes d = randomBytes(10);
    MessageHead h = head(1);
    h.mode = 3;
    CHECK(splitMessage(head(1), d.data(), 0, 105, kCrc, false).empty() && splitMessage(h, d.data(), 10, 38, kCrc, false).empty() && splitMessage(head(0), d.data(), 10, 105, kCrc, false).empty(), "what cannot be sent");
    // more packets than there are IDs, started in the middle of them
    Link l;
    const Bytes big = randomBytes(150000);
    l.send(split(head(5), big, false, 105, 700), {1, 1023, 1024, 1400});
    CHECK(l.last().missing() == 4 && !l.last().complete, "a long file with holes");
    l.send(split(head(5), big, false, 105, 9), {2, 1000});
    CHECK(l.last().complete && l.last().data() == big && l.last().heard == 2 && l.r.messages().size() == 1, "a long file");
}

static void repeats() {
    for (int round = 0; round < 60; round++) {      // random loss, filled by repeats
        Link l;
        const Bytes d = randomBytes(1 + rng() % 4000);
        MessageHead h = head(17);
        int sent = 0;
        uint32_t id = 0;
        while (!l.last().complete && sent < 60) {
            h.count = 1 + sent++ % 15;
            const auto p = split(h, d, false);
            std::set<int> lost;
            for (int i = 0; i < (int)p.size(); i++) if (rng() % 10 < 4) lost.insert(i);
            l.send(p, lost);
            l.filler((int)(rng() % 4));
            if (id && l.r.messages().size()) CHECK(l.r.messages().size() == 1 && l.last().id == id, "a repeat became a message of its own");
            if (!id) id = l.last().id;
        }
        CHECK(l.last().complete && l.last().data() == d && l.r.fragments().size() <= 16, "round %d not complete after %d", round, sent);
        CHECK(l.r.takeCompleted() == std::vector<uint32_t>{id} && l.r.takeCompleted().empty(), "told once");
        l.send(split(h, d, false));
        CHECK(l.r.takeCompleted().empty() && l.r.messages().size() == 1, "a repeat of a complete message");
    }
    // while it is on the air, and the text with a hole. The hole starts and ends inside a character
    Link l;
    Bytes d(300, 'x');
    for (size_t at : {84u, 185u}) { d[at] = 0xC3; d[at + 1] = 0xB8; }          // packets hold 85, 101 and 101 bytes of it
    const auto p = split(head(3), d, true);
    for (int i = 0; i < 3; i++) l.send({p[(size_t)i]}, i == 1 ? std::set<int>{0} : std::set<int>{});
    CHECK(l.r.current() && l.r.current()->parts.size() == 2 && l.r.current()->missing() == 2 && l.r.messages().empty(), "on the air");
    CHECK(l.r.current()->text(Assumptions::Text::Auto, "|") == std::string(84, 'x') + "|" + std::string(100, 'x') + "|", "text with a hole");
    l.r.gap();
    CHECK(!l.r.current() && l.last().missing() == 2, "put away");
    l.send(p);
    CHECK(l.last().complete && l.last().text(Assumptions::Text::Auto).size() == 300 && l.last().heard == 2, "complete");
}

static void reused() {
    const Bytes a = textBytes(500, "GALE WARNING "), b = textBytes(500, "GALE WARNING ");
    Link l;
    l.send(split(head(7), a, false), {2});
    l.send(split(head(7), b, true), {3});
    CHECK(l.r.messages().size() == 2 && !l.r.messages()[0].complete && !l.r.messages()[1].complete, "two warnings with one number were mixed");
    l.send(split(head(7), a, false), {4});
    CHECK(l.last().complete && l.last().data() == a && l.r.messages().size() == 2, "the first one");
    l.send(split(head(7), b, true), {1});
    CHECK(l.last().complete && l.last().data() == b && l.r.messages().size() == 2, "the second one");
    // the same start and a different end: a broadcast that agrees with both and has something new belongs to neither for sure
    Link m;
    Bytes c = a;
    for (size_t i = 200; i < 500; i++) c[i] ^= 1;
    m.send(split(head(7), a, false), {1, 3, 4, 5});       // has 0, 2
    m.send(split(head(7), c, true), {1, 3, 4, 5});
    m.send(split(head(7), a, false), {1, 2, 4, 5});       // has 0, 3
    for (const auto& x : m.r.messages()) CHECK(x.parts.size() == 2, "a guess");
    m.send(split(head(7), a, false));
    CHECK(m.last().complete && m.last().data() == a && m.r.messages().size() == 2, "what the full one contains goes, the other stays: %zu", m.r.messages().size());
    // another priority, area or length is another message
    Link n;
    MessageHead h = head(7);
    n.send(split(h, a, false));
    h.priority = 3;
    n.send(split(h, a, true));
    h.mode = 1; h.mmsi = "1";
    n.send(split(h, a, false));
    CHECK(n.r.messages().size() == 3, "other heads");
}

static void fragments() {
    const Bytes d = textBytes(1000, "ICE CHART OF THE BALTIC SEA ");
    for (int id : {0, 300}) for (bool fragmentFirst : {false, true}) {     // the first packet lost in one broadcast, others in the other
        Link l;
        const auto p = split(head(9), d, false, 105, id);
        if (fragmentFirst) l.send(p, {0, 1, 5}); else l.send(p, {3, 4, 10});
        CHECK(l.r.messages().size() == (fragmentFirst ? 0u : 1u) && l.r.fragments().size() == (fragmentFirst ? 1u : 0u), "before");
        if (fragmentFirst) l.send(p, {3, 4, 10}); else l.send(p, {0, 1, 5});
        CHECK(l.last().complete && l.last().data() == d && l.r.fragments().empty() && l.last().heard == 2, "ID %d, fragment first %d", id, fragmentFirst);
    }
    {   // nothing in common, or something that differs: stays apart
        Link l;
        const auto p = split(head(9), d, false);
        l.send(p, {3, 4, 5, 6, 7, 8, 9, 10});
        l.send(p, {0, 1, 2});
        CHECK(l.last().parts.size() == 3 && l.r.fragments().size() == 1 && l.r.fragments()[0].text(Assumptions::Text::Auto).empty(), "without a common packet");
        Bytes e = d;
        e[950] ^= 1;
        l.send(split(head(10), e, true), {6});
        CHECK(!l.last().complete && l.r.fragments().size() == 1, "a fragment of another message was merged");
        l.send(p, {5});                                   // bridges: now the fragment fits
        CHECK(l.last().complete && l.last().data() == d && l.r.fragments().empty(), "a bridge");
    }
    {   // fits two messages that differ elsewhere: no guess
        Link l;
        Bytes e = d;
        e[250] ^= 1;                                      // packet 2
        l.send(split(head(20), d, false), {6});
        l.send(split(head(21), e, true), {6});
        l.send(split(head(20), d, false), {0, 1, 2});
        CHECK(l.r.messages().size() == 2 && !l.r.messages()[0].complete && !l.r.messages()[1].complete && l.r.fragments().size() == 1, "a fragment that fits two messages");
    }
    {   // the same packet over and over does not tell where a fragment belongs
        Link l;
        const auto p = split(head(9), Bytes(1000, ' '), false, 105, 77);
        l.send(p, {4});
        l.send(p, {0});
        CHECK(l.last().parts.size() == 10 && l.r.fragments().size() == 1, "blank packets are no proof");
    }
    {   // tuned in during a message, and packets that do not belong where they come
        Link l;
        const auto p = split(head(9), d, false), q = split(head(11), textBytes(1000, "PILOT "), true);
        l.send(p, {}, 4);
        CHECK(l.r.fragments().size() == 1 && l.r.fragments()[0].ended, "tuned in late");
        l.r.clear();
        for (int i = 0; i < 11; i++) l.send({i == 5 ? q[5] : p[(size_t)i]});
        CHECK(l.last().missing() == 1 && !l.last().parts.count(5), "a packet with the wrong toggle bit");
        for (int i = 0; i < 11; i++) l.send({i == 5 ? p[6] : p[(size_t)i]});
        CHECK(l.r.messages().size() == 1 && l.last().missing() == 1, "a packet in the wrong slot");
        l.send({p[0], p[1], p[2], q[3], q[4], q[5]});     // slots lost unseen: the next message takes over
        CHECK(l.r.current() && !l.r.current()->hasHead && l.r.current()->parts.size() == 3, "another message takes over");
        l.r.slot(nullptr, 105, kCrc);
        l.send(q, {}, 7);
        CHECK(l.r.fragments().back().parts.size() == 7, "a slot without bits counts");
    }
}

static void hostile() {
    Link l;
    const Bytes d = randomBytes(80);
    auto raw = [&](uint32_t length, int packets, bool last) {      // a head that says anything
        MessageHead h = head(1);
        h.length = length; h.packets = packets;
        Bytes u = packHead(h, kCrc);
        u.insert(u.end(), d.begin(), d.end());
        PacketHeader p;
        p.first = true; p.last = last;
        l.send({packPacket(p, u.data(), u.size(), 105, kCrc)});
        return l.r.current() != nullptr;
    };
    CHECK(!raw(80, kPacketsMax, false) && !raw((uint32_t)kFileMax, 2, false) && !raw((uint32_t)kFileMax, 1, true) && !raw(80, 2, true) && !raw(300, 3, true), "packets that do not fit the length");
    CHECK(l.r.messages().empty() && l.r.fragments().empty(), "nothing kept");
    CHECK(raw(1600000, 15842, false) && l.r.current()->count == 15842 && l.r.current()->held == 80, "a long one starts small");
    raw(200, 2, true);
    CHECK(l.r.current() && l.r.current()->count == 15842, "a bad head does not end what is on the air");
    l.r.clear();
    l.filler(3000);
    CHECK(l.r.messages().empty() && l.r.fragments().empty() && !l.r.current(), "filler only");
    // noise and zeros
    for (int i = 0; i < 300; i++) { Bits b(105 * 8); for (auto& x : b) x = (uint8_t)(rng() >> 31); l.r.slot(b.data(), 105, kCrc); }
    const Bits zero(105 * 8, 0);
    for (int i = 0; i < 300; i++) CHECK(l.r.slot(zero.data(), 105, Crc::Zero) == Reassembler::Slot::Bad, "zeros");
    CHECK(l.r.messages().empty() && !l.r.current(), "something out of nothing");
    // random packets with a good CRC: nothing may break and the limits hold
    Link f;
    f.r = Reassembler({60000, 20, 5});
    for (int i = 0; i < 30000; i++) {
        PacketHeader p;
        p.toggle = rng() % 2; p.first = rng() % 8 == 0; p.last = rng() % 8 == 0; p.id = (int)(rng() % 4 ? i & 1023 : rng() & 1023);
        Bytes u = randomBytes(rng() % 100);
        if (p.first) { MessageHead h = head(1 + (int)(rng() % 3)); h.length = 1 + rng() % 400; h.packets = 1 + (int)(rng() % 5); u.resize(rng() % 80); const Bytes x = packHead(h, kCrc); u.insert(u.begin(), x.begin(), x.end()); }
        const int bytes = rng() % 50 ? 105 : 114;
        f.r.slot(packPacket(p, u.data(), u.size(), bytes, kCrc).data(), bytes, kCrc);
        size_t used = 0;
        for (const auto* v : {&f.r.messages(), &f.r.fragments()}) for (const auto& m : *v) used += m.held;
        if (f.r.messages().size() > 20 || f.r.fragments().size() > 5 || used > 60000) { CHECK(false, "limits"); break; }
    }
    // the memory limit: the oldest go, one that alone is too long is let go
    Link g;
    g.r = Reassembler({50000, 200, 16});
    for (int i = 1; i <= 30; i++) g.send(split(head(i), randomBytes(5000), i & 1));
    CHECK(g.r.messages().size() >= 3 && g.r.messages().size() < 10 && g.last().head.number == 30 && g.last().complete, "%zu kept", g.r.messages().size());
    g.send(split(head(31), randomBytes(200000), true));
    size_t held = g.r.current() ? g.r.current()->held : 0;
    for (const auto* v : {&g.r.messages(), &g.r.fragments()}) for (const auto& m : *v) held += m.held;
    CHECK(held <= 50000 && (g.r.messages().empty() || !g.last().complete), "too long for the limit");
}

static void kinds() {
    const Bytes d = textBytes(300, "text ");
    Link l;
    l.send(split(head(1, 62), d, false));
    CHECK(l.last().complete && l.last().head.encrypted() && l.last().data() == d && l.last().text(Assumptions::Text::Auto).empty(), "an encrypted message stays as it is");
    MessageHead h = head(2);
    h.type = 1;
    l.send(split(h, d, true));
    CHECK(l.last().complete && l.last().text(Assumptions::Text::Auto).empty() && l.last().data() == d, "a file has no text");
    // another packet length in the middle: the mode of the station changed
    l.send({split(head(3), d, false)[0]});
    l.send(split(head(4), d, true, 114));
    CHECK(l.last().complete && l.last().head.number == 4 && l.r.messages().size() == 4, "another packet length");
    // a last packet that is filled with zeros without the mark: the length tells
    Link z;
    auto p = split(head(5), Bytes(d.begin(), d.begin() + 180), false);
    CHECK(p.size() == 2, "two packets");
    Bytes u;
    PacketHeader q;
    CHECK(parsePacket(p[1].data(), 105, kCrc, q, u) && u.size() == 95, "the rest");
    u.resize(101, 0);
    z.send({p[0], packPacket(q, u.data(), u.size(), 105, kCrc)});
    CHECK(z.last().complete && z.last().data() == Bytes(d.begin(), d.begin() + 180), "padding without the mark");
}

int main() {
    packets();
    heads();
    areas();
    texts();
    lengths();
    repeats();
    reused();
    fragments();
    hostile();
    kinds();
    return testSummary("navdat_msg");
}
