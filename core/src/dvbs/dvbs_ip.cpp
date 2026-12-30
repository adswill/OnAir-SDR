// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/dvbs/dvbs_ip.h"
#include "dect2/common/u8file.h"
#include "dect2/common/endian.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <tuple>

namespace dect2 {
namespace dvbsip {
namespace {

unsigned be16(const uint8_t* p) { return (unsigned)p[0] << 8 | p[1]; }
void put16(Bytes& b, unsigned v) { b.push_back((uint8_t)(v >> 8)); b.push_back((uint8_t)v); }
void put32(Bytes& b, uint32_t v) { put16(b, v >> 16); put16(b, v & 0xFFFF); }
void append(Bytes& b, const uint8_t* p, size_t n) { b.insert(b.end(), p, p + n); }

uint32_t sumWords(const uint8_t* p, size_t n, uint32_t sum) {
    for (size_t i = 0; i + 1 < n; i += 2) sum += be16(p + i);
    if (n & 1) sum += (uint32_t)p[n - 1] << 8;
    return sum;
}
uint16_t foldSum(uint32_t sum) {
    while (sum >> 16) sum = (sum & 0xFFFF) + (sum >> 16);
    return (uint16_t)~sum;
}
// ones' complement sum over the UDP pseudo header and datagram
uint16_t udpSum(const uint8_t* ipv4, const uint8_t* udp, size_t n) {
    return foldSum(sumWords(udp, n, sumWords(ipv4 + 12, 8, kProtoUdp + (uint32_t)n)));
}

// where the transport header of a parsed packet begins
size_t transportOffset(const uint8_t* ip, size_t len, uint8_t* protocol) {
    if ((ip[0] >> 4) == 4) { if (protocol) *protocol = ip[9]; return (size_t)(ip[0] & 15) * 4; }
    uint8_t next = ip[6];
    size_t at = 40;
    while ((next == 0 || next == 43 || next == 60) && at + 8 <= len) {
        const size_t step = ((size_t)ip[at + 1] + 1) * 8;
        if (at + step > len) break;
        next = ip[at];
        at += step;
    }
    if (protocol) *protocol = next;
    return at;
}

// Follows a protocol type (RFC 4326 section 4.4) to the IP packet: optional extension headers are skipped, a bridged frame
// is opened, any other mandatory header ends the search. bridged: the bytes may be longer than the IP packet.
bool ipBehind(unsigned type, const uint8_t*& d, size_t& n, bool& v6, bool& bridged) {
    bridged = false;
    while (type >= 0x0100 && type < 0x0600) {                // H-LEN 1 to 5: 2 * H-LEN bytes ending in the next type
        const size_t ext = 2 * (size_t)(type >> 8);
        if (ext > n) return false;
        type = be16(d + ext - 2);
        d += ext;
        n -= ext;
    }
    if (type == 0x0001) {                                    // two MAC addresses, then the EtherType
        if (n < 14) return false;
        bridged = true;
        type = be16(d + 12);
        d += 14;
        n -= 14;
        if (type == 0x8100 && n >= 4) { type = be16(d + 2); d += 4; n -= 4; }
    }
    v6 = type == 0x86DD;
    return v6 || type == 0x0800;
}

// the payload of a transport packet that is usable here: sync byte, no error, not scrambled
struct TsPayload { uint16_t pid; bool start; unsigned cc; const uint8_t* p; size_t n; };
bool tsPayload(const uint8_t* t, TsPayload& o) {
    if (t[0] != 0x47 || (t[1] & 0x80) || (t[3] & 0xC0) || !(t[3] & 0x10)) return false;
    size_t at = 4;
    if (t[3] & 0x20) at += 1 + (size_t)t[4];
    if (at >= 188) return false;
    o = {(uint16_t)(be16(t + 1) & 0x1FFF), (t[1] & 0x40) != 0, (unsigned)(t[3] & 15), t + at, 188 - at};
    return o.pid != 0x1FFF;
}

// Feeds one payload into a PID's buffer, honouring the continuity counter and the payload unit pointer (sections and SNDUs
// share this framing). drain() takes complete units off the front of s.buf.
template <class Pid, class Drain>
void collect(Pid& s, const TsPayload& t, Drain drain) {
    if (s.cc >= 0) {
        if ((unsigned)s.cc == t.cc) return;                               // repeated packet
        if (t.cc != (((unsigned)s.cc + 1) & 15)) { s.buf.clear(); s.synced = false; }
    }
    s.cc = (int)t.cc;
    if (!t.start) {
        if (s.synced) { append(s.buf, t.p, t.n); drain(); }
        return;
    }
    if (t.n >= 3 && t.p[0] == 0 && t.p[1] == 0 && t.p[2] == 1) s.pes = true;   // a PES start: audio or video
    const size_t pointer = t.p[0];
    if (s.pes || 1 + pointer > t.n) { s.buf.clear(); s.synced = false; return; }
    if (s.synced) { append(s.buf, t.p + 1, pointer); drain(); }
    s.buf.assign(t.p + 1 + pointer, t.p + t.n);
    s.synced = true;
    drain();
}

Bytes tsPacket(uint16_t pid, bool start, uint8_t& cc) {
    Bytes t = {0x47, (uint8_t)((start ? 0x40 : 0) | (pid >> 8 & 0x1F)), (uint8_t)pid, (uint8_t)(0x10 | (cc & 15))};
    cc = (uint8_t)((cc + 1) & 15);
    return t;
}

} // namespace

// ---------------------------------------------------------------- checksums

uint32_t crc32Msb(const uint8_t* p, size_t n, uint32_t seed) {
    static const std::array<uint32_t, 256> table = [] {
        std::array<uint32_t, 256> t{};
        for (uint32_t i = 0; i < 256; i++) {
            uint32_t r = i << 24;
            for (int k = 0; k < 8; k++) r = (r << 1) ^ ((r & 0x80000000u) ? 0x04C11DB7u : 0u);
            t[i] = r;
        }
        return t;
    }();
    for (size_t i = 0; i < n; i++) seed = (seed << 8) ^ table[(seed >> 24) ^ p[i]];
    return seed;
}

uint16_t inetChecksum(const uint8_t* p, size_t n) { return foldSum(sumWords(p, n, 0)); }

// ---------------------------------------------------------------- IP

bool parseIp(const uint8_t* d, size_t n, IpInfo& o) {
    o = IpInfo();
    if (n < 20) return false;
    size_t at;
    if ((d[0] >> 4) == 4) {
        const size_t head = (size_t)(d[0] & 15) * 4;
        o.len = be16(d + 2);
        if (head < 20 || o.len < head || o.len > n || inetChecksum(d, head) != 0) return false;
        memcpy(o.src.data(), d + 12, 4);
        memcpy(o.dst.data(), d + 16, 4);
        at = transportOffset(d, o.len, &o.protocol);
        if (be16(d + 6) & 0x1FFF) return true;                           // a later fragment has no transport header
    } else if ((d[0] >> 4) == 6) {
        if (n < 40) return false;
        o.v6 = true;
        o.len = 40 + (size_t)be16(d + 4);
        if (o.len > n) return false;
        memcpy(o.src.data(), d + 8, 16);
        memcpy(o.dst.data(), d + 24, 16);
        at = transportOffset(d, o.len, &o.protocol);
    } else return false;
    if ((o.protocol == kProtoUdp || o.protocol == kProtoTcp) && at + 4 <= o.len) {
        o.hasPorts = true;
        o.sport = (uint16_t)be16(d + at);
        o.dport = (uint16_t)be16(d + at + 2);
    }
    return true;
}

int udpChecksumOk(const uint8_t* ip, const IpInfo& info) {
    if (info.v6 || info.protocol != kProtoUdp || (be16(ip + 6) & 0x3FFF)) return -1;
    const size_t head = (size_t)(ip[0] & 15) * 4;
    if (info.len < head + 8) return -1;
    const uint8_t* udp = ip + head;
    if (be16(udp + 4) != info.len - head || be16(udp + 6) == 0) return -1;
    return udpSum(ip, udp, info.len - head) == 0 ? 1 : 0;
}

std::vector<std::pair<size_t, IpInfo>> blindIpv4Search(const uint8_t* data, size_t n) {
    std::vector<std::pair<size_t, IpInfo>> found;
    IpInfo info;
    for (size_t at = 0; at + 20 <= n;) {
        if ((data[at] >> 4) == 4 && parseIp(data + at, n - at, info)) { found.push_back({at, info}); at += info.len; }
        else at++;
    }
    return found;
}

std::string addrString(const Address& a, bool v6) {
    char text[48];
    if (!v6) { snprintf(text, sizeof text, "%u.%u.%u.%u", a[0], a[1], a[2], a[3]); return text; }
    // RFC 5952: lower case, the longest run of two or more zero groups written "::"
    int run = -1, runLen = 1;
    for (int i = 0; i < 8; i++) {
        int j = i;
        while (j < 8 && be16(&a[(size_t)j * 2]) == 0) j++;
        if (j - i > runLen) { run = i; runLen = j - i; }
    }
    std::string s;
    for (int i = 0; i < 8; i++) {
        if (i == run) { s += "::"; i += runLen - 1; continue; }
        if (!s.empty() && s.back() != ':') s += ':';
        snprintf(text, sizeof text, "%x", be16(&a[(size_t)i * 2]));
        s += text;
    }
    return s;
}

const char* protocolName(uint8_t p) {
    switch (p) {
    case kProtoIcmp: return "ICMP";
    case 2: return "IGMP";
    case kProtoTcp: return "TCP";
    case kProtoUdp: return "UDP";
    case 47: return "GRE";
    case 50: return "ESP";
    case kProtoIcmpV6: return "ICMPv6";
    default: return "other";
    }
}

Bytes buildUdpV4(const uint8_t src[4], const uint8_t dst[4], uint16_t sport, uint16_t dport, const Bytes& payload, bool withUdpChecksum) {
    Bytes d = {0x45, 0};
    put16(d, (unsigned)(28 + payload.size()));
    put32(d, 0);                                    // identification, flags, offset
    d.push_back(64);
    d.push_back(kProtoUdp);
    put16(d, 0);
    append(d, src, 4);
    append(d, dst, 4);
    endian::storeBe16(&d[10], inetChecksum(d.data(), 20));
    put16(d, sport);
    put16(d, dport);
    put16(d, (unsigned)(8 + payload.size()));
    put16(d, 0);
    d.insert(d.end(), payload.begin(), payload.end());
    if (withUdpChecksum) {
        const uint16_t c = udpSum(d.data(), d.data() + 20, d.size() - 20);
        endian::storeBe16(&d[26], c ? c : 0xFFFF);
    }
    return d;
}

std::vector<Bytes> fragmentIpv4(const Bytes& d, size_t mtu) {
    const size_t head = d.size() >= 20 ? (size_t)(d[0] & 15) * 4 : 0;
    if (d.size() <= mtu || head < 20 || mtu < head + 8) return {d};
    const size_t step = (mtu - head) & ~(size_t)7, body = d.size() - head;
    std::vector<Bytes> out;
    for (size_t at = 0; at < body; at += step) {
        const size_t n = std::min(step, body - at);
        Bytes f(d.begin(), d.begin() + (long)head);
        append(f, d.data() + head + at, n);
        endian::storeBe16(&f[2], (unsigned)f.size());
        endian::storeBe16(&f[6], (unsigned)(at / 8) | (at + n < body ? 0x2000u : 0u));
        endian::storeBe16(&f[10], 0);
        endian::storeBe16(&f[10], inetChecksum(f.data(), head));
        out.push_back(std::move(f));
    }
    return out;
}

bool Reassembler::push(const uint8_t* ip, const IpInfo& info, Bytes& out) {
    const unsigned field = info.v6 ? 0 : be16(ip + 6);
    if (!(field & 0x3FFF)) { out.assign(ip, ip + info.len); return true; }
    fragments++;
    const size_t head = (size_t)(ip[0] & 15) * 4, at = (size_t)(field & 0x1FFF) * 8, n = info.len - head;
    const bool more = (field & 0x2000) != 0;
    if (n == 0 || at + n > 65535 - head || (more && (n & 7))) { dropped++; return false; }
    Bytes key(ip + 12, ip + 20);
    append(key, ip + 4, 2);
    key.push_back(ip[9]);
    auto d = std::find_if(open_.begin(), open_.end(), [&](const Datagram& x) { return x.key == key; });
    if (d == open_.end()) {
        if (open_.size() >= 64) { open_.pop_front(); dropped++; }
        open_.emplace_back();
        d = open_.end() - 1;
        d->key = std::move(key);
    }
    if (d->body.size() < at + n) { d->body.resize(at + n); d->have.resize(at + n, false); }
    memcpy(d->body.data() + at, ip + head, n);
    std::fill(d->have.begin() + (long)at, d->have.begin() + (long)(at + n), true);
    if (at == 0) d->head.assign(ip, ip + head);
    if (!more) d->length = at + n;
    if (d->head.empty() || !d->length || d->body.size() < d->length ||
        std::find(d->have.begin(), d->have.begin() + (long)d->length, false) != d->have.begin() + (long)d->length) return false;
    out = d->head;
    append(out, d->body.data(), d->length);
    open_.erase(d);
    if (out.size() > 65535) { dropped++; return false; }
    endian::storeBe16(&out[2], (unsigned)out.size());
    endian::storeBe16(&out[6], be16(&out[6]) & 0x4000);
    endian::storeBe16(&out[10], 0);
    endian::storeBe16(&out[10], inetChecksum(out.data(), (size_t)(out[0] & 15) * 4));
    reassembled++;
    return true;
}

// ---------------------------------------------------------------- GSE

const Variant kVariants[4] = {
    {LengthMode::Standard, FragMode::Plain},
    {LengthMode::Standard, FragMode::Split},
    {LengthMode::HeaderIncluded, FragMode::Plain},
    {LengthMode::HeaderIncluded, FragMode::Split},
};

const char* Variant::label() const {
    if (length == LengthMode::Standard) return frag == FragMode::Plain ? "standard" : "split fragment id";
    return frag == FragMode::Plain ? "length includes header" : "length includes header, split fragment id";
}

std::string Label::text() const {
    if (!size()) return "broadcast";
    std::string s;
    char hex[4];
    for (size_t i = 0; i < size(); i++) { snprintf(hex, sizeof hex, "%s%02x", i ? ":" : "", b[i]); s += hex; }
    return s;
}

void GseDecoder::dataField(const uint8_t* field, size_t n, bool trusted, std::vector<Pdu>& out) {
    fields_++;
    for (auto it = joining_.begin(); it != joining_.end();) {
        if (fields_ - it->second.field > 255) { stats.timeouts++; it = joining_.erase(it); }
        else ++it;
    }
    Label previous;                       // for label re-use, which does not cross data fields
    size_t at = 0;
    while (at + 2 <= n) {
        const unsigned head = be16(field + at);
        if ((head & 0xF000) == 0) return; // padding to the end of the field, whatever its bytes are
        const size_t stated = head & 0x0FFF, counted = variant.length == LengthMode::Standard ? 0 : 2;
        if (stated < counted || at + 2 + stated - counted > n) { stats.errors++; return; }
        stats.packets++;
        packet(head, field + at + 2, stated - counted, trusted, previous, out);
        at += 2 + stated - counted;
    }
    for (; at < n; at++) if (field[at]) { stats.errors++; return; }
}

void GseDecoder::packet(unsigned head, const uint8_t* body, size_t n, bool trusted, Label& previous, std::vector<Pdu>& out) {
    const bool first = (head & 0x8000) != 0, last = (head & 0x4000) != 0;
    // protocol type and label, which open both a whole PDU and a first fragment
    auto readStart = [&](const uint8_t* p, size_t len, Pdu& pdu) -> size_t {
        const int type = (int)(head >> 12 & 3);
        const size_t labelLen = type == 0 ? 6 : type == 1 ? 3 : 0;
        if (len < 2 + labelLen) return 0;
        pdu.protocol = (uint16_t)be16(p);
        if (type == 3) {
            if (!previous.size()) return 0;     // no label before it in this field to re-use
            pdu.label = previous;
        }
        else {
            pdu.label.type = type;
            memcpy(pdu.label.b.data(), p + 2, labelLen);
            previous = pdu.label;
        }
        return 2 + labelLen;
    };
    if (first && last) {
        Pdu pdu;
        const size_t used = readStart(body, n, pdu);
        if (!used) { stats.errors++; return; }
        pdu.data.assign(body + used, body + n);
        out.push_back(std::move(pdu));
        return;
    }
    if (n < 1) { stats.errors++; return; }
    const bool split = variant.frag == FragMode::Split;
    const unsigned id = split ? body[0] >> 2 : body[0], count = body[0] & 3;
    if (first) {
        if (joining_.erase(id)) stats.collisions++;    // the new start replaces what was held, even if it proves unusable
        Joining j;
        j.field = fields_;
        const size_t used = n >= 3 ? readStart(body + 3, n - 3, j.pdu) : 0;
        if (!used) { stats.errors++; return; }
        j.covered.assign(body + 1, body + n);          // total length onwards: what the CRC-32 covers
        j.headerLen = 2 + used;
        j.count = count;
        j.trusted = trusted;
        joining_[id] = std::move(j);
        return;
    }
    auto it = joining_.find(id);
    if (it == joining_.end()) { stats.orphans++; return; }
    Joining& j = it->second;
    if (last && n < 5) { stats.errors++; joining_.erase(it); return; }   // the CRC-32 is whole in the end packet
    j.trusted = j.trusted && trusted && (!split || count == ((j.count + 1) & 3));
    j.count = count;
    append(j.covered, body + 1, n - 1);
    if (j.covered.size() > 65535 + 6) { stats.errors++; joining_.erase(it); return; }
    if (!last) return;
    if (j.covered.size() >= j.headerLen + 4) {
        const size_t end = j.covered.size() - 4;
        const uint32_t sent = (uint32_t)be16(&j.covered[end]) << 16 | be16(&j.covered[end + 2]);
        const bool good = be16(j.covered.data()) == end - 2 && crc32Mpeg2(j.covered.data(), end) == sent;
        if (good) stats.crcOk++;
        if (good || j.trusted) {
            j.pdu.data.assign(j.covered.begin() + (long)j.headerLen, j.covered.begin() + (long)end);
            j.pdu.crcOk = good ? 1 : -1;
            stats.reassembled++;
            out.push_back(std::move(j.pdu));
        } else stats.crcBad++;
    } else stats.crcBad++;
    joining_.erase(it);
}

GseIp::GseIp() {
    for (const Variant& v : kVariants) readers_.push_back({GseDecoder(v), 0, 0, {}});
}

bool GseIp::frameTrailer(const uint8_t* bb, size_t n) {
    if (n < 14) return false;
    const uint32_t sent = (uint32_t)be16(bb + n - 4) << 16 | be16(bb + n - 2);
    return sent != 0 && crc32Msb(bb, n - 4, 0) == sent;
}

void GseIp::bbframe(const uint8_t* bb, size_t n, std::vector<IpPacket>& out) {
    if (n < 10) return;
    const bool trusted = frameTrailer(bb, n);
    if (trusted) trailers_++;
    read(bb + 10, n - 10 - (trusted ? 4 : 0), trusted, out);
}

bool GseIp::ipOf(const Pdu& p, const uint8_t*& ip, IpInfo& info) {
    ip = p.data.data();
    size_t n = p.data.size();
    bool v6 = false, bridged = false;
    if (!ipBehind(p.protocol, ip, n, v6, bridged) || !parseIp(ip, n, info) || info.v6 != v6) return false;
    return bridged || info.len == n;                       // only Ethernet pads
}

size_t GseIp::preferred() const {
    size_t best = 0;
    for (size_t i = 1; i < readers_.size(); i++)
        if (std::make_pair(readers_[i].ip, readers_[i].score) > std::make_pair(readers_[best].ip, readers_[best].score)) best = i;
    return best;
}

int GseIp::chosen() const {
    const size_t best = preferred();
    return readers_[best].ip ? (int)best : -1;
}

void GseIp::read(const uint8_t* field, size_t n, bool trusted, std::vector<IpPacket>& out) {
    const uint8_t* ip = nullptr;
    IpInfo info;
    for (Reader& r : readers_) {
        const GseStats before = r.decoder.stats;
        r.pdus.clear();
        r.decoder.dataField(field, n, trusted, r.pdus);
        const GseStats& now = r.decoder.stats;
        // how well this reading fits: PDUs out and a clean field count for it, anything broken against it
        r.score += (long)r.pdus.size() + (now.packets > before.packets && now.errors == before.errors ? 1 : 0);
        r.score -= (long)(3 * (now.errors - before.errors) + (now.orphans - before.orphans) + (now.crcBad - before.crcBad));
        for (const Pdu& p : r.pdus) if (ipOf(p, ip, info)) r.ip++;
    }
    bool any = false;
    for (const Pdu& p : readers_[preferred()].pdus) {
        const bool isIp = ipOf(p, ip, info);
        if (labels_.size() < 4096 || labels_.count(p.label)) {
            LabelStats& l = labels_[p.label];
            l.pdus++;
            l.bytes += p.data.size();
            l.modcods[modcod_] += p.data.size();
            if (isIp) {
                l.ip++;
                if (l.addrs.size() < 4 && std::find(l.addrs.begin(), l.addrs.end(), info.dst) == l.addrs.end()) {
                    l.addrs.push_back(info.dst);
                    l.addrV6.push_back(info.v6);
                }
            }
        }
        if (isIp) {
            out.push_back({Bytes(ip, ip + info.len), info});
            any = true;
        } else {
            others_[p.protocol]++;
            for (uint8_t b : p.data) histogram_[b]++;
        }
    }
    if (any || chosen() >= 0) { fieldsWithoutIp_ = 0; return; }
    if (++fieldsWithoutIp_ <= 40) return;
    for (const auto& f : blindIpv4Search(field, n)) {
        out.push_back({Bytes(field + f.first, field + f.first + f.second.len), f.second});
        blind_++;
    }
}

std::vector<VariantReport> GseIp::reports() const {
    std::vector<VariantReport> out;
    for (const Reader& r : readers_) out.push_back({r.decoder.variant, r.decoder.stats, r.ip});
    return out;
}

double GseIp::otherEntropy() const {
    uint64_t total = 0;
    for (uint64_t c : histogram_) total += c;
    if (total < 16384) return -1;
    double h = 0;
    for (uint64_t c : histogram_) if (c) { const double q = (double)c / (double)total; h -= q * std::log2(q); }
    return h;
}

void GseEncapsulator::push(uint16_t protocol, const Label& label, Bytes pdu) {
    Item item{label, {}, 0, 0, nextId_++, 0, false};
    put16(item.covered, (unsigned)(2 + label.size() + pdu.size()));
    put16(item.covered, protocol);
    append(item.covered, label.b.data(), label.size());
    item.pduAt = item.covered.size();
    item.covered.insert(item.covered.end(), pdu.begin(), pdu.end());
    queue_.push_back(std::move(item));
}

Bytes GseEncapsulator::packets(size_t room) {
    const size_t counted = variant.length == LengthMode::Standard ? 0 : 2, most = 4095 - counted;
    Bytes out;
    auto head = [&](bool first, bool last, int type, size_t body) {
        put16(out, (first ? 0x8000u : 0u) | (last ? 0x4000u : 0u) | (unsigned)type << 12 | (unsigned)(body + counted));
    };
    while (!queue_.empty() && out.size() + 3 <= room) {
        Item& it = queue_.front();
        const size_t space = std::min(room - out.size() - 2, most);   // body bytes of the next packet
        const unsigned idByte = variant.frag == FragMode::Plain ? (it.id & 0xFF) : ((it.id & 0x3F) << 2 | (it.count & 3));
        if (!it.started) {
            const size_t whole = it.covered.size() - 2;              // no fragment id, no total length
            if (whole <= space) {
                head(true, true, it.label.type, whole);
                append(out, it.covered.data() + 2, whole);
                queue_.pop_front();
                continue;
            }
            if (space < 1 + it.pduAt + 1) break;
            const size_t n = std::min(space - 1, it.covered.size());
            head(true, false, it.label.type, 1 + n);
            out.push_back((uint8_t)idByte);
            append(out, it.covered.data(), n);
            it.sent = n;
            it.started = true;
        } else {
            const size_t left = it.covered.size() - it.sent;
            if (left + 5 <= space) {
                head(false, true, 3, left + 5);
                out.push_back((uint8_t)idByte);
                append(out, it.covered.data() + it.sent, left);
                put32(out, crc32Mpeg2(it.covered.data(), it.covered.size()));
                queue_.pop_front();
                continue;
            }
            const size_t n = std::min(space - 1, left);
            if (space < 2 || n == 0) break;
            head(false, false, 3, 1 + n);
            out.push_back((uint8_t)idByte);
            append(out, it.covered.data() + it.sent, n);
            it.sent += n;
        }
        it.count++;
    }
    return out;
}

Bytes GseEncapsulator::fill(size_t len) {
    Bytes f = packets(len);
    f.resize(len, 0);
    return f;
}

void HemDeframer::dataField(const uint8_t* field, size_t n, uint16_t syncdBits, Bytes& out) {
    stats.fields++;
    const bool noStart = syncdBits == 0xFFFF;
    const size_t first = noStart ? n : (size_t)syncdBits / 8;
    if (first > n) { stats.mismatches++; held_.clear(); synced_ = false; return; }
    auto whole = [](const Bytes& b) { return b.size() >= 2 ? 2 + (size_t)(be16(b.data()) & 0x0FFF) : (size_t)0; };
    if (synced_ && !held_.empty()) {
        append(held_, field, first);
        const size_t want = whole(held_);
        if (want && held_.size() == want) { append(out, held_.data(), want); stats.packets++; stats.joined++; held_.clear(); }
        else if (!noStart || (want && held_.size() > want)) {
            if (held_[0] & 0xF0) stats.mismatches++;                // a lone padding byte is not a lost packet
            held_.clear();
            if (noStart) synced_ = false;
        }
    }
    if (noStart) { if (!synced_) stats.unsynced++; return; }
    if (!synced_) { stats.resyncs++; synced_ = true; }
    held_.clear();
    size_t at = first;
    while (at < n) {
        if (!(field[at] & 0xF0)) return;                            // padding
        const size_t want = at + 2 <= n ? 2 + (size_t)(be16(field + at) & 0x0FFF) : 0;
        if (!want || at + want > n) { held_.assign(field + at, field + n); return; }
        append(out, field + at, want);
        stats.packets++;
        at += want;
    }
}

// ---------------------------------------------------------------- MPE

void MpeExtractor::packet(const uint8_t* ts188, std::vector<Bytes>& datagrams) {
    TsPayload t;
    if (!tsPayload(ts188, t)) return;
    Pid& s = pids_[t.pid];
    if (!s.pes) collect(s, t, [&] { drain(t.pid, s, datagrams); });
}

void MpeExtractor::drain(uint16_t pid, Pid& s, std::vector<Bytes>& out) {
    size_t at = 0;
    while (at + 3 <= s.buf.size()) {
        const uint8_t* p = s.buf.data() + at;
        if (p[0] == 0xFF) { s.synced = false; at = s.buf.size(); break; }      // stuffing
        const size_t len = 3 + (size_t)(be16(p + 1) & 0x0FFF);
        if (at + len > s.buf.size()) break;
        at += len;
        if (p[0] != 0x3E || len < 16) continue;
        // a section without the syntax indicator ends in a checksum, which is not verified: left out
        if (!(p[1] & 0x80) || crc32Mpeg2(p, len) != 0) { stats.badSections++; continue; }
        if (p[5] & 0x30) { stats.skipped++; continue; }                         // scrambled payload
        const uint8_t* d = p + 12;
        size_t n = len - 16;
        Bytes whole;
        const unsigned number = p[6], lastNumber = p[7];
        if (lastNumber) {                                                       // sections 0 to lastNumber, in order
            if (number == 0) { s.parts.clear(); s.nextPart = 0; }
            if (number != s.nextPart || number > lastNumber) { s.parts.clear(); s.nextPart = 0; stats.skipped++; continue; }
            append(s.parts, d, n);
            if (number < lastNumber) { s.nextPart = number + 1; continue; }
            whole.swap(s.parts);
            s.nextPart = 0;
            d = whole.data();
            n = whole.size();
        }
        if (p[5] & 0x02) {                                                      // behind LLC/SNAP
            static const uint8_t snap[6] = {0xAA, 0xAA, 0x03, 0, 0, 0};
            if (n < 8 || memcmp(d, snap, 6) != 0) { stats.skipped++; continue; }
            d += 8;
            n -= 8;
        }
        IpInfo info;
        if (!parseIp(d, n, info)) { stats.skipped++; continue; }
        out.emplace_back(d, d + info.len);
        stats.datagrams++;
        stats.pids[pid]++;
    }
    s.buf.erase(s.buf.begin(), s.buf.begin() + (long)std::min(at, s.buf.size()));
}

Bytes buildMpeSection(const uint8_t mac[6], const Bytes& datagram) {
    Bytes s = {0x3E};
    put16(s, 0xB000u | (unsigned)(9 + datagram.size() + 4));
    s.insert(s.end(), {mac[5], mac[4], 0xC1, 0, 0, mac[3], mac[2], mac[1], mac[0]});
    s.insert(s.end(), datagram.begin(), datagram.end());
    put32(s, crc32Mpeg2(s.data(), s.size()));
    return s;
}

std::vector<Bytes> packetizeSection(uint16_t pid, uint8_t& cc, const Bytes& section) {
    std::vector<Bytes> out;
    for (size_t at = 0; at < section.size();) {
        Bytes t = tsPacket(pid, at == 0, cc);
        if (at == 0) t.push_back(0);
        const size_t n = std::min(188 - t.size(), section.size() - at);
        append(t, section.data() + at, n);
        t.resize(188, 0xFF);
        at += n;
        out.push_back(std::move(t));
    }
    return out;
}

// ---------------------------------------------------------------- ULE

// Reassembly as in RFC 4326 section 7: synced is its Reassembly State, in which buf holds the start of one SNDU.
void UleExtractor::packet(const uint8_t* ts188, std::vector<Bytes>& datagrams) {
    TsPayload t;
    if (!tsPayload(ts188, t)) {
        if (ts188[0] == 0x47 && (ts188[1] & 0x80)) {                            // transport error: drop what is held
            const auto it = pids_.find((uint16_t)(be16(ts188 + 1) & 0x1FFF));
            if (it != pids_.end()) { it->second.buf.clear(); it->second.synced = false; }
        }
        return;
    }
    Pid& s = pids_[t.pid];
    if (s.cc >= 0) {
        if ((unsigned)s.cc == t.cc) return;                                     // repeated packet
        if (t.cc != (((unsigned)s.cc + 1) & 15)) { s.buf.clear(); s.synced = false; }
    }
    s.cc = (int)t.cc;
    if (!t.start) {
        if (s.synced) { append(s.buf, t.p, t.n); drain(t.pid, s, false, datagrams); }
        return;
    }
    const size_t pointer = t.p[0];
    if (pointer > 181 || 1 + pointer > t.n) { s.buf.clear(); s.synced = false; return; }
    // the pointer must be exactly what the open SNDU still lacks
    if (s.synced && s.buf.size() >= 2 && 4 + (size_t)(be16(s.buf.data()) & 0x7FFF) == s.buf.size() + pointer) {
        append(s.buf, t.p + 1, pointer);
        drain(t.pid, s, true, datagrams);
    }
    s.buf.assign(t.p + 1 + pointer, t.p + t.n);
    s.synced = true;
    drain(t.pid, s, true, datagrams);
}

void UleExtractor::drain(uint16_t pid, Pid& s, bool started, std::vector<Bytes>& out) {
    size_t at = 0;
    bool idle = false;
    while (!idle && at + 2 <= s.buf.size()) {
        const uint8_t* p = s.buf.data() + at;
        const unsigned head = be16(p);
        const size_t len = head & 0x7FFF, total = 4 + len;                      // D and Length, Type, then Length bytes
        const bool noAddress = (head & 0x8000) != 0;
        if (head == 0xFFFF || len <= 4 || (!noAddress && len < 10)) { idle = true; break; }   // end indicator, or no such length
        if (at + total > s.buf.size()) break;
        at += total;
        idle = !started;                                                        // nothing may be packed behind it here
        const uint32_t sent = (uint32_t)be16(p + total - 4) << 16 | be16(p + total - 2);
        if (crc32Mpeg2(p, total - 4) != sent) { if (s.good >= 3) stats.badCrc++; idle = true; break; }
        const uint8_t* d = p + (noAddress ? 4 : 10);
        size_t n = total - 4 - (size_t)(d - p);
        bool v6 = false, bridged = false;
        IpInfo info;
        if (!ipBehind(be16(p + 2), d, n, v6, bridged) || !parseIp(d, n, info) || info.v6 != v6) { if (s.good >= 3) stats.other++; continue; }
        if (s.good < 3) s.good++;
        if (s.good < 3) continue;
        stats.sndus++;
        stats.ipDatagrams++;
        stats.pids[pid]++;
        out.emplace_back(d, d + info.len);
    }
    // an SNDU that ends the payload, or leaves one byte of it, ends the reassembly
    if (idle || s.buf.size() - at < 2) { s.buf.clear(); s.synced = false; return; }
    s.buf.erase(s.buf.begin(), s.buf.begin() + (long)at);
}

Bytes buildUleSndu(uint16_t type, const Bytes& pdu, const uint8_t* npa6) {
    Bytes s;
    put16(s, (npa6 ? 0u : 0x8000u) | (unsigned)((npa6 ? 6 : 0) + pdu.size() + 4));
    put16(s, type);
    if (npa6) append(s, npa6, 6);
    s.insert(s.end(), pdu.begin(), pdu.end());
    put32(s, crc32Mpeg2(s.data(), s.size()));
    return s;
}

std::vector<Bytes> packetizeUle(uint16_t pid, uint8_t& cc, const std::vector<Bytes>& sndus) {
    std::vector<Bytes> out;
    size_t i = 0, at = 0;                       // the SNDU being sent and how much of it has gone
    while (i < sndus.size()) {
        const size_t left = at ? sndus[i].size() - at : 0;
        // a start fits when, after the pointer byte and the tail of the last SNDU, two bytes remain
        const bool start = at == 0 || (left <= 181 && i + 1 < sndus.size());
        Bytes t = tsPacket(pid, start, cc);
        if (start) t.push_back((uint8_t)left);
        if (at) {
            const size_t n = std::min(188 - t.size(), left);
            append(t, sndus[i].data() + at, n);
            at += n;
            if (at == sndus[i].size()) { i++; at = 0; }
        }
        while (start && at == 0 && i < sndus.size() && t.size() + 2 <= 188) {
            const size_t n = std::min(188 - t.size(), sndus[i].size());
            append(t, sndus[i].data(), n);
            if (n == sndus[i].size()) i++;
            else at = n;
        }
        t.resize(188, 0xFF);
        out.push_back(std::move(t));
    }
    return out;
}

// ---------------------------------------------------------------- multicast media

bool parseSdp(const std::string& text, SdpSession& out) {
    out = SdpSession();
    bool version = false;
    for (size_t at = 0; at < text.size();) {
        size_t end = text.find('\n', at);
        if (end == std::string::npos) end = text.size();
        std::string line = text.substr(at, end - at);
        at = end + 1;
        while (!line.empty() && (line.back() == '\r' || line.back() == '\0')) line.pop_back();
        if (line.size() < 2 || line[1] != '=') continue;
        const std::string v = line.substr(2);
        SdpMedia* m = out.media.empty() ? nullptr : &out.media.back();
        switch (line[0]) {
        case 'v': version = v == "0"; break;
        case 'o': out.origin = v; break;
        case 's': out.name = v; break;
        case 'i': if (!m) out.info = v; break;
        case 'c': {
            const size_t sp = v.rfind(' ');
            std::string a = v.substr(sp == std::string::npos ? 0 : sp + 1);
            a = a.substr(0, a.find('/'));
            (m ? m->address : out.address) = a;
            break;
        }
        case 'm': {
            if (out.media.size() >= 32) break;
            SdpMedia n;
            char type[32] = {}, proto[32] = {};
            int port = 0, used = 0;
            if (sscanf(v.c_str(), "%31s %d%*[/0-9] %31s%n", type, &port, proto, &used) < 3 &&
                sscanf(v.c_str(), "%31s %d %31s%n", type, &port, proto, &used) < 3) break;
            n.type = type;
            n.proto = proto;
            n.port = port;
            const char* p = v.c_str() + used;
            int pt = 0, step = 0;
            while (n.payloadTypes.size() < 32 && sscanf(p, "%d%n", &pt, &step) == 1) { n.payloadTypes.push_back(pt); p += step; }
            out.media.push_back(std::move(n));
            break;
        }
        case 'a':
            if (!m) break;
            if (v.rfind("rtpmap:", 0) == 0) {
                int pt = 0;
                char name[96] = {};
                if (sscanf(v.c_str() + 7, "%d %95s", &pt, name) == 2 && m->rtpmap.size() < 32) m->rtpmap[pt] = name;
            } else if (v.rfind("control:", 0) == 0) m->control = v.substr(8);
            break;
        default: break;
        }
    }
    if (out.address.empty() && !out.media.empty()) out.address = out.media[0].address;
    return version && !out.origin.empty();
}

const char* rtpPayloadName(int type) {
    switch (type) {
    case 0: return "PCMU";
    case 3: return "GSM";
    case 4: return "G723";
    case 8: return "PCMA";
    case 9: return "G722";
    case 10: case 11: return "L16";
    case 14: return "MPA";
    case 18: return "G729";
    case 26: return "JPEG";
    case 31: return "H261";
    case 32: return "MPV";
    case 33: return "MP2T";
    case 34: return "H263";
    default: return "";
    }
}

static bool isTransport(const uint8_t* p, size_t n) {
    if (n < 188 || n % 188) return false;
    for (size_t i = 0; i < n; i += 188) if (p[i] != 0x47) return false;
    return true;
}

bool IpMedia::udp(const IpInfo& info, const uint8_t* p, size_t n, double now, size_t& tsOffset) {
    tsOffset = 0;
    const std::string dst = addrString(info.dst, info.v6), key = dst + " " + std::to_string(info.dport);
    std::string kind;
    bool ts = false;
    int type = -1, seq = -1;
    uint32_t ssrc = 0;
    if (info.dport == 9875 && n >= 8 && (p[0] >> 5) == 1 && !(p[0] & 3)) {          // SAP, neither encrypted nor compressed
        size_t at = 4 + ((p[0] & 0x10) ? 16u : 4u) + 4u * p[1];
        if (at >= n) return false;
        if (n - at < 3 || memcmp(p + at, "v=0", 3) != 0) {                          // a payload type string comes first
            while (at < n && p[at]) at++;
            at++;
        }
        SdpSession s;
        if (at >= n || !parseSdp(std::string(p + at, p + n), s)) return false;
        if (p[0] & 0x04) announced_.erase(s.origin);                                // deletion
        else if (announced_.size() < 64 || announced_.count(s.origin)) {
            s.source = addrString(info.src, info.v6);
            s.seen = announced_[s.origin].seen + 1;
            announced_[s.origin] = s;
        }
        kind = "SAP";
    } else if (isTransport(p, n)) {
        kind = "MPEG-TS";
        ts = true;
    } else if (n >= 12 && (p[0] >> 6) == 2 && ((p[1] & 0x7F) < 72 || (p[1] & 0x7F) > 76)) {
        size_t at = 12 + 4u * (p[0] & 15);
        if ((p[0] & 0x10) && at + 4 <= n) at += 4 + 4u * be16(p + at + 2);
        if (at >= n) return false;
        type = p[1] & 0x7F;
        seq = (int)be16(p + 2);
        ssrc = (uint32_t)be16(p + 8) << 16 | be16(p + 10);
        ts = isTransport(p + at, n - at);
        if (ts) tsOffset = at;
        kind = ts ? "RTP MPEG-TS" : "RTP";
    } else return false;
    if (tracks_.size() >= 256 && !tracks_.count(key)) return ts;
    Track& t = tracks_[key];
    MediaFlow& f = t.flow;
    if (f.kind != kind || f.ssrc != ssrc) {
        t = Track();
        t.first = now;
        f.dst = dst;
        f.port = info.dport;
        f.kind = kind;
        f.ssrc = ssrc;
    }
    f.src = addrString(info.src, info.v6);
    f.payloadType = type;
    f.packets++;
    f.bytes += n;
    t.last = now;
    if (seq >= 0) {
        const int gap = t.nextSeq < 0 ? -1 : (seq - t.nextSeq) & 0xFFFF;
        if (gap == 0) t.inOrder++;
        else if (gap > 0 && gap < 1000) f.lost += (uint64_t)gap;
        t.nextSeq = (seq + 1) & 0xFFFF;
    }
    return ts;
}

std::vector<MediaFlow> IpMedia::flows() const {
    std::vector<MediaFlow> out;
    for (const auto& kv : tracks_) {
        const Track& t = kv.second;
        MediaFlow f = t.flow;
        if (f.kind == "RTP" && t.inOrder < 2) continue;      // two header bits alone do not make a stream RTP
        if (t.last > t.first) f.kbps = (double)f.bytes * 8.0 / (t.last - t.first) / 1000.0;
        if (f.payloadType >= 0) f.codec = rtpPayloadName(f.payloadType);
        for (const auto& a : announced_)
            for (const SdpMedia& m : a.second.media) {
                const auto name = m.rtpmap.find(f.payloadType);
                if (m.port == f.port && (m.address.empty() ? a.second.address : m.address) == f.dst && name != m.rtpmap.end()) f.codec = name->second;
            }
        out.push_back(std::move(f));
    }
    return out;
}

std::vector<SdpSession> IpMedia::sessions() const {
    std::vector<SdpSession> out;
    for (const auto& a : announced_) out.push_back(a.second);
    return out;
}

// ---------------------------------------------------------------- counts and capture

bool FlowKey::operator<(const FlowKey& o) const {
    return std::tie(v6, protocol, sport, dport, src, dst) < std::tie(o.v6, o.protocol, o.sport, o.dport, o.src, o.dst);
}

void IpStats::add(const IpInfo& p, int udpOk) {
    packets++;
    bytes += p.len;
    (p.v6 ? ipv6 : ipv4)++;
    protocols[p.protocol]++;
    if (p.hasPorts) (p.protocol == kProtoUdp ? udpPorts : tcpPorts)[p.dport]++;
    const FlowKey key{p.v6, p.protocol, p.sport, p.dport, p.src, p.dst};
    if (flows_.size() >= 4096 && !flows_.count(key)) return;
    Flow& f = flows_[key];
    f.key = key;
    f.packets++;
    f.bytes += p.len;
    if (udpOk >= 0) { f.udpChecked++; if (udpOk == 0) f.udpBad++; }
}

std::vector<Flow> IpStats::topFlows(size_t n) const {
    std::vector<Flow> out;
    for (const auto& kv : flows_) out.push_back(kv.second);
    std::stable_sort(out.begin(), out.end(), [](const Flow& a, const Flow& b) { return a.bytes > b.bytes; });
    if (out.size() > n) out.resize(n);
    return out;
}

size_t IpStats::encryptedFlows() const {
    return (size_t)std::count_if(flows_.begin(), flows_.end(), [](const auto& kv) { return kv.second.encrypted(); });
}

// the file is written in little-endian order whatever the host is
static void little(Bytes& b, uint32_t v) { for (int s = 0; s < 32; s += 8) b.push_back((uint8_t)(v >> s)); }

bool PcapWriter::open(const std::string& file) {
    close();
    out_ = u8fopen(file, "wb");
    if (!out_) return false;
    path = file;
    packets = bytes = 0;
    Bytes h;
    little(h, 0xA1B2C3D4u);             // microsecond timestamps
    little(h, 2u | 4u << 16);           // version 2.4
    little(h, 0);
    little(h, 0);
    little(h, 65535);                   // snapshot length
    little(h, 101);                     // LINKTYPE_RAW
    if (fwrite(h.data(), 1, h.size(), out_) != h.size()) { close(); return false; }
    return true;
}

void PcapWriter::close() {
    if (out_) fclose(out_);
    out_ = nullptr;
}

void PcapWriter::write(double unixSeconds, const uint8_t* p, size_t n) {
    if (!out_) return;
    const double t = std::max(0.0, unixSeconds), whole = std::floor(t);
    const size_t kept = std::min<size_t>(n, 65535);
    Bytes h;
    little(h, (uint32_t)whole);
    little(h, std::min<uint32_t>(999999, (uint32_t)((t - whole) * 1e6)));
    little(h, (uint32_t)kept);
    little(h, (uint32_t)n);
    if (fwrite(h.data(), 1, h.size(), out_) != h.size() || fwrite(p, 1, kept, out_) != kept) { close(); return; }
    packets++;
    bytes += kept;
}

void IpSink::push(const uint8_t* ip, size_t n, double now) {
    IpInfo info;
    Bytes whole;
    if (!parseIp(ip, n, info) || !frag.push(ip, info, whole) || !parseIp(whole.data(), whole.size(), info)) return;
    stats.add(info, udpChecksumOk(whole.data(), info));
    pcap.write(now, whole.data(), info.len);
    if (!onUdp || info.protocol != kProtoUdp) return;
    const size_t at = transportOffset(whole.data(), info.len, nullptr);
    if (at + 8 > info.len) return;
    const size_t len = be16(&whole[at + 4]);
    if (len < 8 || at + len > info.len) return;
    onUdp(info, whole.data(), whole.data() + at + 8, len - 8, now);
}

} // namespace dvbsip
} // namespace dect2
