// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// See dect2/net/simtx.h. A small hand-written protobuf writer and reader: only the wire types the messages use.
#include "dect2/net/simtx.h"
#include <cstring>
#include <mutex>
#include <string>

namespace dect2::simtx {

namespace {

enum Wt { Varint = 0, Fixed64 = 1, Len = 2, Fixed32 = 5 };

struct W {
    std::string b;
    void varint(uint64_t v) { while (v >= 0x80) { b += (char)(uint8_t)(v | 0x80); v >>= 7; } b += (char)(uint8_t)v; }
    void tag(int f, Wt t) { varint((uint64_t)f << 3 | (uint64_t)t); }
    void u(int f, uint64_t v) { if (v) { tag(f, Varint); varint(v); } }
    void i64(int f, int64_t v) { if (v) { tag(f, Varint); varint((uint64_t)v); } }
    void boolean(int f, bool v) { if (v) { tag(f, Varint); varint(1); } }
    void str(int f, std::string_view s) { if (!s.empty()) { tag(f, Len); varint(s.size()); b.append(s); } }
    void msg(int f, const W& m) { tag(f, Len); varint(m.b.size()); b += m.b; }   // always sent, also when empty (a set oneof member)
    void dbl(int f, double v) { if (v != 0) { tag(f, Fixed64); uint64_t x; memcpy(&x, &v, 8); for (int i = 0; i < 8; i++) b += (char)(uint8_t)(x >> (8 * i)); } }
    void flt(int f, float v) { if (v != 0) { tag(f, Fixed32); uint32_t x; memcpy(&x, &v, 4); for (int i = 0; i < 4; i++) b += (char)(uint8_t)(x >> (8 * i)); } }
};

std::string frameOf(int member, const W& m) {
    W f; f.msg(member, m);
    W out; out.varint(f.b.size()); out.b += f.b;
    return out.b;
}

struct R {
    const uint8_t* p; const uint8_t* e; bool bad = false;
    explicit R(std::string_view s) : p((const uint8_t*)s.data()), e((const uint8_t*)s.data() + s.size()) {}
    bool more() const { return !bad && p < e; }
    uint64_t varint() {
        uint64_t v = 0;
        for (int sh = 0; sh < 64; sh += 7) {
            if (p >= e) { bad = true; return 0; }
            const uint8_t c = *p++;
            v |= (uint64_t)(c & 0x7f) << sh;
            if (!(c & 0x80)) return v;
        }
        bad = true; return 0;
    }
    uint64_t fixed(int n) {
        if (e - p < n) { bad = true; p = e; return 0; }
        uint64_t v = 0;
        for (int i = 0; i < n; i++) v |= (uint64_t)p[i] << (8 * i);
        p += n; return v;
    }
    std::string_view bytes() {
        const uint64_t n = varint();
        if (bad || n > (uint64_t)(e - p)) { bad = true; p = e; return {}; }
        std::string_view s((const char*)p, (size_t)n); p += n; return s;
    }
    double dbl() { const uint64_t x = fixed(8); double d; memcpy(&d, &x, 8); return d; }
    float flt() { const uint32_t x = (uint32_t)fixed(4); float f; memcpy(&f, &x, 4); return f; }
    bool next(int& f, int& t) {
        if (!more()) return false;
        const uint64_t k = varint();
        f = (int)(k >> 3); t = (int)(k & 7);
        if (bad || f == 0) { bad = true; return false; }
        return true;
    }
    void skip(int t) {
        switch (t) {
        case Varint: varint(); break;
        case Fixed64: fixed(8); break;
        case Len: bytes(); break;
        case Fixed32: fixed(4); break;
        default: bad = true; p = e;   // groups are never used
        }
    }
};

void geo(std::string_view s, double& lat, double& lon, bool& has) {
    R r(s); int f, t;
    while (r.next(f, t)) {
        if (f == 1 && t == Fixed64) lat = r.dbl();
        else if (f == 2 && t == Fixed64) lon = r.dbl();
        else r.skip(t);
    }
    has = !r.bad;
}

bool liveSession(std::string_view s, LiveSession& o) {
    R r(s); int f, t;
    while (r.next(f, t)) {
        if (f == 2 && t == Varint) { const uint64_t v = r.varint(); o.tx = v == 1; o.rx = v == 2; }
        else if (f == 4 && t == Len) o.callsign = std::string(r.bytes());
        else if (f == 5 && t == Fixed64) o.frequencyHz = r.dbl();
        else if (f == 6 && t == Len) o.modulation = std::string(r.bytes());
        else if (f == 7 && t == Fixed32) o.powerW = r.flt();
        else if (f == 8 && t == Fixed32) o.bandwidthHz = r.flt();
        else if (f == 10 && t == Len) geo(r.bytes(), o.latDeg, o.lonDeg, o.hasPos);
        else r.skip(t);
    }
    return !r.bad;
}

bool station(std::string_view s, Station& o) {
    R r(s); int f, t;
    while (r.next(f, t)) {
        if (f == 1 && t == Len) {
            R c(r.bytes()); int g, u;
            while (c.next(g, u)) {
                if (g == 3 && u == Varint) o.kind = (int)c.varint();
                else if (g == 4 && u == Len) o.name = std::string(c.bytes());
                else if (g == 5 && u == Len) o.callsign = std::string(c.bytes());
                else if (g == 6 && u == Len) o.owner = std::string(c.bytes());
                else if (g == 8 && u == Len) geo(c.bytes(), o.latDeg, o.lonDeg, o.hasPos);
                else c.skip(u);
            }
            if (c.bad) return false;
        } else if (f == 2 && t == Len) {
            LiveSession ls;
            if (!liveSession(r.bytes(), ls)) return false;
            o.sessions.push_back(std::move(ls));
        } else r.skip(t);
    }
    return !r.bad;
}

} // namespace

std::string preface() { return std::string("SIMT\0\0\0\x19", 8); }

std::string helloFrame(Role role, const std::string& clientName, const std::string& clientVersion, const std::vector<std::string>& features, int protocolRevision,
                       const std::string& ticket) {
    W h;
    h.u(1, (uint64_t)role);
    if (!ticket.empty()) { h.u(2, 1); h.str(3, ticket); }   // AUTH_KIND_GAME_TICKET; both unset: anonymous
    h.str(4, clientName);
    h.str(5, clientVersion);
    for (const auto& f : features) h.str(6, f);
    h.u(7, (uint64_t)protocolRevision);
    return frameOf(1, h);
}

std::string receiverStartFrame(const ReceiverStart& s) {
    W gp; gp.dbl(1, s.latDeg); gp.dbl(2, s.lonDeg); gp.dbl(3, s.altM);
    W ant; ant.str(1, s.antenna); ant.flt(2, s.antennaHeightM);
    W site;
    if (!s.stationId.empty()) { W b; b.str(1, s.stationId); b.str(2, s.antennaId); site.msg(1, b); }   // StationBinding (empty antenna: the ticket's)
    else { W ad; ad.str(1, s.callsign); ad.msg(2, gp); ad.msg(3, ant); site.msg(2, ad); }
    W rs;
    rs.msg(1, site);
    rs.dbl(3, s.centerHz);
    rs.flt(4, s.bandwidthHz > 0 ? s.bandwidthHz : (float)s.sampleRate);
    rs.u(5, (uint64_t)s.sampleRate);
    rs.u(6, (uint64_t)s.chunkSamples);
    rs.u(11, (uint64_t)s.format);
    return frameOf(10, rs);
}

std::string retuneFrame(double centerHz, int64_t requestId) { W m; m.dbl(1, centerHz); m.i64(2, requestId); return frameOf(11, m); }
std::string pingFrame(int64_t nonce, int64_t clientTimeMs) { W m; m.i64(1, nonce); m.i64(2, clientTimeMs); return frameOf(2, m); }
std::string listStationsFrame(int64_t requestId, bool includeSessions) { W m; m.i64(1, requestId); m.boolean(2, includeSessions); return frameOf(30, m); }

bool parseServerFrame(std::string_view body, ServerMsg& o) {
    o = ServerMsg{};
    R r(body); int f, t;
    while (r.next(f, t)) {
        if (t != Len) { r.skip(t); continue; }
        const std::string_view m = r.bytes();
        if (r.bad) break;
        R s(m); int g, u;
        switch (f) {
        case 1:   // ServerHello
            o.kind = ServerMsg::Hello;
            while (s.next(g, u)) {
                if (g == 1 && u == Varint) o.status = (int)s.varint();
                else if (g == 2 && u == Len) o.text = std::string(s.bytes());
                else s.skip(u);
            }
            break;
        case 2:   // Pong
            o.kind = ServerMsg::Pong;
            while (s.next(g, u)) { if (g == 1 && u == Varint) o.nonce = (int64_t)s.varint(); else s.skip(u); }
            break;
        case 3:   // Error
            o.kind = ServerMsg::Error;
            while (s.next(g, u)) {
                if (g == 1 && u == Varint) o.status = (int)s.varint();
                else if (g == 2 && u == Len) o.text = std::string(s.bytes());
                else if (g == 3 && u == Varint) o.requestId = (int64_t)s.varint();
                else s.skip(u);
            }
            break;
        case 10:  // SessionStatus
            o.kind = ServerMsg::Status;
            while (s.next(g, u)) {
                if (g == 1 && u == Varint) o.status = (int)s.varint();
                else if (g == 2 && u == Len) o.text = std::string(s.bytes());
                else if (g == 3 && u == Varint) o.code = (int)s.varint();
                else if (g == 6 && u == Fixed64) o.frequencyHz = s.dbl();
                else if (g == 9 && u == Varint) o.requestId = (int64_t)s.varint();
                else s.skip(u);
            }
            break;
        case 11:  // IqStreamDescriptor
            o.kind = ServerMsg::Descriptor;
            while (s.next(g, u)) {
                if (g == 1 && u == Varint) o.sampleRate = (int)s.varint();
                else if (g == 2 && u == Fixed64) o.frequencyHz = s.dbl();
                else if (g == 3 && u == Varint) o.chunkSamples = (int)s.varint();
                else if (g == 4 && u == Varint) o.format = (int)s.varint();
                else s.skip(u);
            }
            break;
        case 12:  // IqBlock
            o.kind = ServerMsg::Iq;
            while (s.next(g, u)) {
                if (g == 1 && u == Fixed32) o.scale = s.flt();
                else if (g == 2 && u == Len) o.samples = s.bytes();
                else if (g == 5 && u == Fixed64) o.sequence = s.fixed(8);
                else s.skip(u);
            }
            break;
        case 30:  // StationList
            o.kind = ServerMsg::Stations;
            while (s.next(g, u)) {
                if (g == 1 && u == Varint) o.requestId = (int64_t)s.varint();
                else if (g == 3 && u == Len) {
                    Station st;
                    if (!station(s.bytes(), st)) { s.bad = true; break; }
                    o.stations.push_back(std::move(st));
                } else s.skip(u);
            }
            break;
        default:
            o.kind = ServerMsg::Other;   // a member OnAir does not use
            continue;
        }
        if (s.bad) return false;
    }
    return !r.bad;
}

size_t iqToComplex(std::string_view b, float scale, int format, std::vector<std::complex<float>>& out) {
    const uint8_t* p = (const uint8_t*)b.data();
    if (format == Int8) {
        const size_t n = b.size() / 2;
        const float k = scale / 127.f;
        out.resize(n);
        for (size_t i = 0; i < n; i++) out[i] = {(float)(int8_t)p[2 * i] * k, (float)(int8_t)p[2 * i + 1] * k};
        return n;
    }
    const size_t n = b.size() / 4;
    const float k = scale / 32767.f;
    out.resize(n);
    for (size_t i = 0; i < n; i++) {
        const int16_t re = (int16_t)(uint16_t)(p[4 * i] << 8 | p[4 * i + 1]), im = (int16_t)(uint16_t)(p[4 * i + 2] << 8 | p[4 * i + 3]);
        out[i] = {(float)re * k, (float)im * k};
    }
    return n;
}

void Framer::feed(const void* d, size_t n) {
    if (pos_ > 0 && pos_ >= buf_.size() / 2) { buf_.erase(0, pos_); pos_ = 0; }
    buf_.append((const char*)d, n);
}

int Framer::next(std::string& body) {
    uint64_t len = 0;
    size_t i = pos_;
    for (int sh = 0;; sh += 7) {
        if (i >= buf_.size()) return 0;
        if (sh >= 35) return -1;
        const uint8_t c = (uint8_t)buf_[i++];
        len |= (uint64_t)(c & 0x7f) << sh;
        if (!(c & 0x80)) break;
    }
    if (len > kMaxFrame) return -1;
    if (buf_.size() - i < len) return 0;
    body.assign(buf_, i, (size_t)len);
    pos_ = i + (size_t)len;
    return 1;
}

namespace {
std::mutex gTicketMu;
TicketProvider gTicket;
}
void setTicketProvider(TicketProvider p) { std::lock_guard<std::mutex> lk(gTicketMu); gTicket = std::move(p); }
bool ticketFor(const std::string& host, int port, const std::string& stationId, const std::string& antennaId, std::string& ticket, std::string& err) {
    TicketProvider p;
    { std::lock_guard<std::mutex> lk(gTicketMu); p = gTicket; }
    if (!p) { err = "sign in to SimTX first (the SimTX button, Sign in)"; return false; }
    return p(host, port, stationId, antennaId, ticket, err);
}

std::string helloStatusText(int s) {
    switch (s) {
    case 1: return "accepted";
    case 2: return "this protocol version is not supported (OnAir needs an update)";
    case 3: return "the server wants a login";
    case 4: return "the login was refused";
    case 5: return "the account is restricted";
    case 6: return "this kind of session is not allowed";
    case 7: return "the server is busy, try again later";
    case 8: return "this address is banned";
    default: return "the server is unavailable (" + std::to_string(s) + ")";
    }
}

} // namespace dect2::simtx
