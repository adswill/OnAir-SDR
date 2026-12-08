// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// IP carried by DVB: GSE (ETSI TS 102 606-1) in baseband frames, MPE (ETSI EN 301 192) and ULE (RFC 4326) in the transport stream,
// then IPv4/IPv6 headers, fragment reassembly, flow counts, multicast media (RFC 2974, RFC 8866, RFC 3550) and capture files.
// Scrambled or encrypted content is never decoded, only counted.
#pragma once
#include <array>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <functional>
#include <map>
#include <string>
#include <utility>
#include <vector>

namespace dect2 {
namespace dvbsip {

using Bytes = std::vector<uint8_t>;
using Address = std::array<uint8_t, 16>;   // an IPv4 address fills the first four bytes

// ---- checksums
uint32_t crc32Msb(const uint8_t* p, size_t n, uint32_t seed);   // x^32 + 04C11DB7, most significant bit first, no output inversion
inline uint32_t crc32Mpeg2(const uint8_t* p, size_t n) { return crc32Msb(p, n, 0xFFFFFFFFu); }
uint16_t inetChecksum(const uint8_t* p, size_t n);              // RFC 1071

// ---- IP
constexpr uint8_t kProtoIcmp = 1, kProtoTcp = 6, kProtoUdp = 17, kProtoIcmpV6 = 58;

struct IpInfo {
    bool v6 = false, hasPorts = false;
    uint8_t protocol = 0;                 // for IPv6, the one after the hop-by-hop, routing and destination headers
    uint16_t sport = 0, dport = 0;
    size_t len = 0;                       // packet length as its header states it
    Address src{}, dst{};
};

// True when a packet starts at data: version and lengths consistent, IPv4 header checksum correct. Bytes beyond info.len are ignored.
bool parseIp(const uint8_t* data, size_t n, IpInfo& info);
// UDP over IPv4: 1 the checksum holds, 0 it does not, -1 nothing to check
int udpChecksumOk(const uint8_t* ip, const IpInfo& info);
// IPv4 packets found at any byte offset, as (offset, header); they do not overlap
std::vector<std::pair<size_t, IpInfo>> blindIpv4Search(const uint8_t* data, size_t n);
std::string addrString(const Address& a, bool v6);
const char* protocolName(uint8_t protocol);                     // "other" when unnamed
Bytes buildUdpV4(const uint8_t src[4], const uint8_t dst[4], uint16_t sport, uint16_t dport, const Bytes& payload, bool withUdpChecksum = false);
std::vector<Bytes> fragmentIpv4(const Bytes& datagram, size_t mtu);

// Puts IPv4 fragments back together (RFC 791, any order). Memory is bounded.
class Reassembler {
public:
    // true: out holds a whole packet (the one given, or the datagram this fragment completed)
    bool push(const uint8_t* ip, const IpInfo& info, Bytes& out);
    uint64_t fragments = 0, reassembled = 0, dropped = 0;
private:
    struct Datagram { Bytes key, head, body; std::vector<bool> have; size_t length = 0; };
    std::deque<Datagram> open_;
};

// ---- GSE
enum class LengthMode { Standard, HeaderIncluded };   // GSE_Length counts what follows the two header bytes, or (non-standard) those bytes too
enum class FragMode { Plain, Split };                 // fragment id of 8 bits, or (non-standard) 6 bits of id above a 2-bit running count

struct Variant {
    LengthMode length = LengthMode::Standard;
    FragMode frag = FragMode::Plain;
    const char* label() const;
};
extern const Variant kVariants[4];                    // [0] is the standard

struct Label {
    int type = 2;                                     // label type field: 0 six bytes, 1 three bytes, 2 none
    std::array<uint8_t, 6> b{};
    size_t size() const { return type == 0 ? 6u : type == 1 ? 3u : 0u; }
    std::string text() const;
    bool operator<(const Label& o) const { return std::make_pair(type, b) < std::make_pair(o.type, o.b); }
};

struct Pdu {
    uint16_t protocol = 0;
    Label label;
    Bytes data;
    int crcOk = -1;                                   // 1 a reassembled PDU whose CRC-32 matched; -1 not checked
};

struct GseStats {
    uint64_t packets = 0, errors = 0, reassembled = 0, orphans = 0, collisions = 0, crcOk = 0, crcBad = 0, timeouts = 0;
};

// Reads the GSE packets of one data field after another under one variant.
class GseDecoder {
public:
    explicit GseDecoder(Variant v = Variant()) : variant(v) {}
    // One call is one data field: label re-use does not cross it, and a PDU still open 256 fields after its start is dropped.
    // trusted: the whole field passed a check outside GSE. A PDU built only from trusted fields, with an unbroken running count
    // (Split), is delivered even if its total length or CRC-32 disagrees.
    void dataField(const uint8_t* field, size_t n, bool trusted, std::vector<Pdu>& out);
    Variant variant;
    GseStats stats;
private:
    struct Joining { Pdu pdu; Bytes covered; size_t headerLen = 0; unsigned count = 0; bool trusted = false; uint64_t field = 0; };
    void packet(unsigned head, const uint8_t* body, size_t n, bool trusted, Label& previous, std::vector<Pdu>& out);
    std::map<unsigned, Joining> joining_;
    uint64_t fields_ = 0;
};

struct IpPacket { Bytes data; IpInfo info; };
struct LabelStats {
    uint64_t pdus = 0, bytes = 0, ip = 0;
    std::map<int, uint64_t> modcods;                  // bytes per value given to setModcod
    std::vector<Address> addrs;                       // a few destination addresses, with their family in addrV6
    std::vector<bool> addrV6;
};
struct VariantReport { Variant variant; GseStats stats; uint64_t ipPackets = 0; };

// GSE to IP when the variant is not known: all four read every field and the one that yields IP is used. If none does for a
// long run of fields, the fields are searched for bare IPv4 packets.
class GseIp {
public:
    GseIp();
    // BBHEADER (10 bytes) and data field. A field ending in a CRC-32 over all before it (zero seed; not in the standard) is trusted.
    void bbframe(const uint8_t* bb, size_t n, std::vector<IpPacket>& out);
    void dataField(const uint8_t* field, size_t n, std::vector<IpPacket>& out) { read(field, n, false, out); }
    void setModcod(int modcod) { modcod_ = modcod; }
    int chosen() const;                               // index into kVariants, -1 while no IP has come out of GSE
    int source() const { return chosen() >= 0 ? 1 : blind_ ? 2 : 0; }   // 0 nothing, 1 GSE, 2 search
    std::vector<VariantReport> reports() const;
    uint64_t trailers() const { return trailers_; }
    const std::map<uint16_t, uint64_t>& otherProtocols() const { return others_; }   // PDUs without IP, by protocol type
    double otherEntropy() const;                      // bits per byte of those PDUs, -1 until there are enough
    bool otherEncrypted() const { return otherEntropy() > 7.95; }
    const std::map<Label, LabelStats>& labels() const { return labels_; }
    static bool frameTrailer(const uint8_t* bb, size_t n);
    // the IP packet in a PDU: directly, behind optional extension headers, or inside a bridged Ethernet frame
    static bool ipOf(const Pdu& p, const uint8_t*& ip, IpInfo& info);
private:
    struct Reader { GseDecoder decoder; long score = 0; uint64_t ip = 0; std::vector<Pdu> pdus; };
    void read(const uint8_t* field, size_t n, bool trusted, std::vector<IpPacket>& out);
    size_t preferred() const;
    std::vector<Reader> readers_;
    std::map<uint16_t, uint64_t> others_;
    std::array<uint64_t, 256> histogram_{};
    std::map<Label, LabelStats> labels_;
    uint64_t trailers_ = 0, blind_ = 0, fieldsWithoutIp_ = 0;
    int modcod_ = 0;
};

// Makes data fields from PDUs, for test signals
class GseEncapsulator {
public:
    explicit GseEncapsulator(Variant v = Variant()) : variant(v) {}
    void push(uint16_t protocol, const Label& label, Bytes pdu);
    size_t queued() const { return queue_.size(); }
    Bytes packets(size_t room);                       // whole GSE packets, at most room bytes
    Bytes fill(size_t len);                           // the same, zero padded to len
    Variant variant;
private:
    struct Item { Label label; Bytes covered; size_t pduAt, sent; unsigned id, count; bool started; };
    std::deque<Item> queue_;
    unsigned nextId_ = 0;
};

// GSE in high efficiency mode: packets run across baseband frames and SYNCD (in bits, FFFF for none) marks the first start.
struct HemStats { uint64_t fields = 0, packets = 0, joined = 0, resyncs = 0, unsynced = 0, mismatches = 0; };
class HemDeframer {
public:
    void dataField(const uint8_t* field, size_t n, uint16_t syncdBits, Bytes& out);   // appends whole GSE packets to out
    HemStats stats;
private:
    Bytes held_;
    bool synced_ = false;
};

// ---- MPE and ULE
struct MpeStats { std::map<uint16_t, uint64_t> pids; uint64_t datagrams = 0, badSections = 0, skipped = 0; };

// datagram_section (table_id 3E) on whichever PIDs have them
class MpeExtractor {
public:
    void packet(const uint8_t* ts188, std::vector<Bytes>& datagrams);
    MpeStats stats;
private:
    // parts and nextPart: a datagram split over several sections
    struct Pid { Bytes buf; int cc = -1; bool synced = false, pes = false; Bytes parts; unsigned nextPart = 0; };
    void drain(uint16_t pid, Pid& s, std::vector<Bytes>& out);
    std::map<uint16_t, Pid> pids_;
};

struct UleStats { std::map<uint16_t, uint64_t> pids; uint64_t sndus = 0, badCrc = 0, other = 0, ipDatagrams = 0; };

// A PID is accepted at its third SNDU with a good CRC and IP inside.
class UleExtractor {
public:
    void packet(const uint8_t* ts188, std::vector<Bytes>& datagrams);
    UleStats stats;
private:
    struct Pid { Bytes buf; int cc = -1, good = 0; bool synced = false; };
    // started: the transport packet has the payload unit start indicator, so another SNDU may follow one that ends in it
    void drain(uint16_t pid, Pid& s, bool started, std::vector<Bytes>& out);
    std::map<uint16_t, Pid> pids_;
};

Bytes buildMpeSection(const uint8_t mac[6], const Bytes& datagram);
std::vector<Bytes> packetizeSection(uint16_t pid, uint8_t& cc, const Bytes& section);
Bytes buildUleSndu(uint16_t type, const Bytes& pdu, const uint8_t* npa6 = nullptr);
std::vector<Bytes> packetizeUle(uint16_t pid, uint8_t& cc, const std::vector<Bytes>& sndus);

// ---- multicast media
struct SdpMedia { std::string type, proto, address, control; int port = 0; std::vector<int> payloadTypes; std::map<int, std::string> rtpmap; };
struct SdpSession { std::string name, info, origin, address, source; std::vector<SdpMedia> media; uint64_t seen = 0; };
bool parseSdp(const std::string& text, SdpSession& out);
const char* rtpPayloadName(int type);                 // static types of RFC 3551, "" otherwise

struct MediaFlow {
    std::string dst, src, kind, codec;                // kind: "RTP", "MPEG-TS", "RTP MPEG-TS", "SAP"
    int port = 0, payloadType = -1;
    uint32_t ssrc = 0;
    uint64_t packets = 0, bytes = 0, lost = 0;
    double kbps = 0;
};

class IpMedia {
public:
    // one UDP payload; true when it holds transport stream packets, which then start at tsOffset
    bool udp(const IpInfo& info, const uint8_t* payload, size_t n, double now, size_t& tsOffset);
    std::vector<MediaFlow> flows() const;
    std::vector<SdpSession> sessions() const;
    void clear() { *this = IpMedia(); }
private:
    struct Track { MediaFlow flow; double first = 0, last = 0; int nextSeq = -1, inOrder = 0; };
    std::map<std::string, Track> tracks_;
    std::map<std::string, SdpSession> announced_;
};

// ---- counts and capture
struct FlowKey {
    bool v6 = false;
    uint8_t protocol = 0;
    uint16_t sport = 0, dport = 0;
    Address src{}, dst{};
    bool operator<(const FlowKey& o) const;
};
struct Flow {
    FlowKey key;
    uint64_t packets = 0, bytes = 0, udpChecked = 0, udpBad = 0;
    // good IP headers around UDP checksums that nearly all fail: the payload was changed on the way, taken to be encryption
    bool encrypted() const { return udpChecked >= 8 && udpBad * 20 >= udpChecked * 19; }
};

class IpStats {
public:
    void add(const IpInfo& p, int udpOk);             // udpOk as udpChecksumOk returns it
    uint64_t packets = 0, bytes = 0, ipv4 = 0, ipv6 = 0;
    std::map<uint8_t, uint64_t> protocols;
    std::map<uint16_t, uint64_t> udpPorts, tcpPorts;  // packets by destination port
    std::vector<Flow> topFlows(size_t n) const;       // most bytes first
    size_t flowCount() const { return flows_.size(); }
    size_t encryptedFlows() const;
    void clear() { *this = IpStats(); }
private:
    std::map<FlowKey, Flow> flows_;
};

// pcap capture file with link type 101 (raw IP)
class PcapWriter {
public:
    PcapWriter() = default;
    PcapWriter(const PcapWriter&) = delete;
    PcapWriter& operator=(const PcapWriter&) = delete;
    ~PcapWriter() { close(); }
    bool open(const std::string& file);
    void close();
    bool isOpen() const { return out_ != nullptr; }
    void write(double unixSeconds, const uint8_t* p, size_t n);
    uint64_t packets = 0, bytes = 0;
    std::string path;
private:
    FILE* out_ = nullptr;
};

// Where the packets of every encapsulation end up: reassembly, counts, capture
class IpSink {
public:
    void push(const uint8_t* ip, size_t n, double now);
    std::function<void(const IpInfo&, const uint8_t* ip, const uint8_t* payload, size_t n, double now)> onUdp;
    IpStats stats;
    Reassembler frag;
    PcapWriter pcap;
};

} // namespace dvbsip
} // namespace dect2
