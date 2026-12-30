// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Optional prediction sources for the landing predictor: the Tawhiri API v1 URL and answer, and the network prediction feed's messages and
// MQTT-over-WebSocket connection as a pure state machine (sonde_extpred.h).
#include "dect2/sonde/sonde_extpred.h"
#include "dect2/common/timecompat.h"
#include "dect2/common/str.h"
#include "dect2/integrations/mqtt.h"
#include "dect2/mcp/mcp.h"
#include "dect2/net/net_proto.h"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <utility>

namespace dect2 {
namespace sondepred {
namespace mq = dect2::integrations::mqtt;

namespace {
int64_t daysFromCivil(int64_t y, unsigned m, unsigned d) {
    y -= m <= 2;
    const int64_t era = (y >= 0 ? y : y - 399) / 400;
    const unsigned yoe = (unsigned)(y - era * 400);
    const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + (int64_t)doe - 719468;
}
bool finite(double v) { return std::isfinite(v); }
double wrapLon(double lon) {
    lon = std::fmod(lon, 360.0);
    if (lon > 180) lon -= 360;
    else if (lon < -180) lon += 360;
    return lon;
}
bool plausible(double lat, double lon, double alt) { return std::fabs(lat) <= 90 && std::fabs(lon) <= 360 && std::fabs(alt) <= 1e6; }
}  // namespace

bool parseRfc3339(const std::string& s, double& unixT) {
    int Y, M, D, h, m, sec, n = 0;
    if (std::sscanf(s.c_str(), "%4d-%2d-%2dT%2d:%2d:%2d%n", &Y, &M, &D, &h, &m, &sec, &n) != 6 || n != 19) return false;
    if (M < 1 || M > 12 || D < 1 || D > 31 || h > 23 || m > 59 || sec > 60) return false;
    size_t i = 19;
    double frac = 0;
    if (i < s.size() && s[i] == '.') {
        double scale = 0.1;
        i++;
        const size_t d0 = i;
        for (; i < s.size() && std::isdigit((unsigned char)s[i]); i++, scale *= 0.1) frac += (s[i] - '0') * scale;
        if (i == d0) return false;
    }
    double off = 0;
    if (i < s.size() && (s[i] == 'Z' || s[i] == 'z')) i++;
    else if (i + 6 == s.size() && (s[i] == '+' || s[i] == '-') && s[i + 3] == ':') {
        const int oh = std::atoi(s.substr(i + 1, 2).c_str()), om = std::atoi(s.substr(i + 4, 2).c_str());
        off = (s[i] == '-' ? -1 : 1) * (oh * 3600.0 + om * 60.0);
        i = s.size();
    }
    if (i != s.size()) return false;
    unixT = (double)daysFromCivil(Y, (unsigned)M, (unsigned)D) * 86400.0 + h * 3600.0 + m * 60.0 + sec + frac - off;
    return true;
}

std::string formatRfc3339(double unixT) {
    struct tm g;
    gmTime((time_t)std::floor(unixT), &g);
    char b[40];
    std::snprintf(b, sizeof b, "%04d-%02d-%02dT%02d:%02d:%02dZ", g.tm_year + 1900, g.tm_mon + 1, g.tm_mday, g.tm_hour, g.tm_min, g.tm_sec);
    return b;
}

bool tawhiriBaseAllowed(const std::string& base) {
    const size_t se = base.find("://");
    if (se == std::string::npos) return false;
    const std::string scheme = str::lower(base.substr(0, se));
    if (scheme != "http" && scheme != "https") return false;
    size_t a = se + 3;
    const size_t e = base.find_first_of("/?#", a);
    std::string auth = base.substr(a, e == std::string::npos ? std::string::npos : e - a);
    const size_t at = auth.rfind('@');
    if (at != std::string::npos) auth.erase(0, at + 1);
    std::string host;
    if (!auth.empty() && auth[0] == '[') {
        const size_t rb = auth.find(']');
        if (rb == std::string::npos) return false;
        host = auth.substr(1, rb - 1);
    } else {
        host = auth.substr(0, auth.rfind(':'));
    }
    host = str::lower(host);
    while (!host.empty() && host.back() == '.') host.pop_back();
    if (host.empty() || host.find_first_of(" \t\r\n") != std::string::npos) return false;
    if (host == "api.v2.sondehub.org" || host == "predict.cusf.co.uk" || host == "sondehub.org") return false;
    const std::string sub = ".sondehub.org";
    if (host.size() > sub.size() && host.compare(host.size() - sub.size(), sub.size(), sub) == 0) return false;
    return true;
}

std::string tawhiriUrl(const std::string& serverBase, double lat, double lon, double altM, double unixT, double ascentMs, double burstM, double descentMs) {
    if (!tawhiriBaseAllowed(serverBase) || !finite(lat) || !finite(lon) || !finite(altM) || !finite(unixT)) return std::string();
    std::string base = serverBase;
    while (!base.empty() && base.back() == '/') base.pop_back();
    double l = std::fmod(lon, 360.0);
    if (l < 0) l += 360.0;
    l = std::round(l * 1e5) / 1e5;   // as printed with %.5f
    if (l >= 360.0) l = 0.0;
    char b[400];
    std::snprintf(b, sizeof b, "/api/v1/?profile=standard_profile&launch_latitude=%.5f&launch_longitude=%.5f&launch_datetime=%s&launch_altitude=%.1f&ascent_rate=%.2f&burst_altitude=%.1f&descent_rate=%.2f",
                  lat, l, formatRfc3339(unixT).c_str(), altM, ascentMs, burstM, descentMs);
    return base + b;
}

bool parseTawhiri(const std::string& json, std::vector<PathPoint>& path, std::string& err) {
    path.clear();
    mcp::Json j;
    if (!mcp::parseJson(json, j, err)) { err = "the Tawhiri answer is not JSON (" + err + ")"; return false; }
    if (const mcp::Json* e = j.get("error")) {
        const std::string d = e->isObj() ? e->strOr("description") : e->isStr() ? e->str : std::string();
        err = "the Tawhiri server refused: " + (d.empty() ? std::string("no reason given") : d);
        return false;
    }
    const mcp::Json* pr = j.get("prediction");
    if (!pr || !pr->isArr()) { err = "the Tawhiri answer has no prediction"; return false; }
    for (const mcp::Json& st : pr->arr) {
        const std::string name = st.strOr("stage");
        const mcp::Json* tr = st.get("trajectory");
        if ((name != "ascent" && name != "descent") || !tr || !tr->isArr()) continue;
        for (const mcp::Json& pt : tr->arr) {
            PathPoint p;
            if (!parseRfc3339(pt.strOr("datetime"), p.unixT)) continue;
            const mcp::Json *la = pt.get("latitude"), *lo = pt.get("longitude"), *al = pt.get("altitude");
            if (!la || !lo || !al || !la->isNum() || !lo->isNum() || !al->isNum() || !finite(la->num) || !finite(lo->num) || !finite(al->num) || !plausible(la->num, lo->num, al->num)) continue;
            p.lat = la->num; p.lon = wrapLon(lo->num); p.altM = al->num;
            if (!path.empty() && path.back().unixT == p.unixT && path.back().altM == p.altM) continue;   // the point the two stages share
            path.push_back(p);
        }
    }
    std::stable_sort(path.begin(), path.end(), [](const PathPoint& a, const PathPoint& b) { return a.unixT < b.unixT; });
    if (path.size() < 2) { path.clear(); err = "the Tawhiri answer holds fewer than two points"; return false; }
    return true;
}

bool parseFeedPrediction(const std::string& json, std::string& serial, std::vector<PathPoint>& path, std::string& err) {
    path.clear();
    serial.clear();
    mcp::Json j;
    if (!mcp::parseJson(json, j, err)) { err = "the prediction is not JSON (" + err + ")"; return false; }
    if (!j.isObj()) { err = "the prediction is not an object"; return false; }
    serial = j.strOr("serial");
    if (serial.empty()) { err = "the prediction has no serial"; return false; }
    const mcp::Json* d = j.get("data");
    if (!d || !d->isArr()) { err = "the prediction has no path"; serial.clear(); return false; }
    for (const mcp::Json& pt : d->arr) {
        const mcp::Json *t = pt.get("time"), *la = pt.get("lat"), *lo = pt.get("lon"), *al = pt.get("alt");
        if (!t || !la || !lo || !al || !t->isNum() || !la->isNum() || !lo->isNum() || !al->isNum()) continue;
        if (!finite(t->num) || !finite(la->num) || !finite(lo->num) || !finite(al->num) || !plausible(la->num, lo->num, al->num)) continue;
        PathPoint p;
        p.unixT = t->num; p.lat = la->num; p.lon = wrapLon(lo->num); p.altM = al->num;
        path.push_back(p);
    }
    std::stable_sort(path.begin(), path.end(), [](const PathPoint& a, const PathPoint& b) { return a.unixT < b.unixT; });
    if (path.size() < 2) { path.clear(); serial.clear(); err = "the prediction holds fewer than two usable points"; return false; }
    return true;
}

bool parseWssUrl(const std::string& body, WssTarget& t) {
    size_t a = 0, b = body.size();
    while (a < b && (std::isspace((unsigned char)body[a]) || body[a] == '"')) a++;
    while (b > a && (std::isspace((unsigned char)body[b - 1]) || body[b - 1] == '"')) b--;
    const std::string u = body.substr(a, b - a);
    if (str::lower(u.substr(0, 6)) != "wss://") return false;
    const size_t slash = u.find('/', 6);
    std::string hp = u.substr(6, slash == std::string::npos ? std::string::npos : slash - 6);
    const std::string path = slash == std::string::npos ? "/" : u.substr(slash);
    int port = 443;
    const size_t colon = hp.rfind(':');
    if (colon != std::string::npos) {
        const std::string ps = hp.substr(colon + 1);
        if (ps.empty() || ps.size() > 5 || !std::all_of(ps.begin(), ps.end(), [](char c) { return std::isdigit((unsigned char)c) != 0; })) return false;
        port = std::atoi(ps.c_str());
        hp.resize(colon);
        if (port < 1 || port > 65535) return false;
    }
    if (hp.empty() || hp.find_first_of(" \t\r\n@") != std::string::npos) return false;
    t.host = hp; t.path = path; t.port = port;
    return true;
}

// ---- the feed connection ----------------------------------------------------------------------------------------------------------
PredictionFeed::PredictionFeed(uint64_t seed) : rng_(seed) {
    static const char* hex = "0123456789abcdef";
    clientId_ = "onair-";
    for (int i = 0; i < 16; i++) clientId_ += hex[rng_() & 15];
}

bool PredictionFeed::serialOk(const std::string& s) {
    if (s.empty() || s.size() > 40) return false;
    for (unsigned char c : s) if (c < 0x21 || c > 0x7e || c == '#' || c == '+' || c == '/') return false;
    return true;
}

void PredictionFeed::expire(double nowS) {
    for (auto it = subs_.begin(); it != subs_.end();) {
        if (nowS - it->second.heardS > kIdleS) {
            if (it->second.sent) unsubPending_.push_back(it->first);
            it = subs_.erase(it);
        } else ++it;
    }
}

bool PredictionFeed::heard(const std::string& serial, double nowS) {
    if (!serialOk(serial)) return false;
    auto it = subs_.find(serial);
    if (it != subs_.end()) { it->second.heardS = std::max(it->second.heardS, nowS); return true; }
    const auto rf = refused_.find(serial);
    if (rf != refused_.end()) {
        if (nowS - rf->second < kRefusedS) return false;
        refused_.erase(rf);
    }
    expire(nowS);
    if (subs_.size() >= kMaxSerials) return false;
    Sub s; s.heardS = nowS;
    subs_[serial] = s;
    return true;
}

std::vector<std::string> PredictionFeed::wanted() const {
    std::vector<std::string> v;
    for (const auto& kv : subs_) v.push_back(kv.first);
    return v;
}

std::string PredictionFeed::clientFrame(int opcode, const std::string& payload) {
    std::string o;
    o += char(0x80 | (opcode & 15));
    const size_t n = payload.size();
    if (n < 126) o += char(0x80 | n);
    else if (n < 65536) { o += char(0x80 | 126); o += char(n >> 8); o += char(n & 255); }
    else { o += char(0x80 | 127); for (int i = 7; i >= 0; i--) o += char((uint64_t)n >> (8 * i) & 255); }
    char k[4];
    for (char& c : k) { c = (char)(rng_() & 255); o += c; }
    for (size_t i = 0; i < n; i++) o += char(payload[i] ^ k[i & 3]);
    return o;
}

std::string PredictionFeed::encodeUnsubscribe(uint16_t pid, const std::string& filter) {
    std::string b;
    b += char(pid >> 8); b += char(pid & 255);
    b += char(filter.size() >> 8); b += char(filter.size() & 255);
    b += filter;
    std::string o;
    o += char((10 << 4) | 2);   // UNSUBSCRIBE, the low flag bits fixed at 0010
    mq::putVarInt(o, (uint32_t)b.size());
    return o + b;
}

std::string PredictionFeed::upgradeRequest(const WssTarget& t, double) {
    if (state_ != State::Down) return std::string();
    unsigned char r[16];
    for (auto& c : r) c = (unsigned char)(rng_() & 255);
    wsKey_ = netp::base64(std::string((const char*)r, 16));
    in_.clear(); msg_.clear();
    for (auto& kv : subs_) kv.second.sent = false;
    unsubPending_.clear();
    state_ = State::Handshake;
    const std::string hp = t.host + (t.port == 443 ? std::string() : ":" + std::to_string(t.port));
    return "GET " + t.path + " HTTP/1.1\r\nHost: " + hp + "\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Key: " + wsKey_ +
           "\r\nSec-WebSocket-Version: 13\r\nSec-WebSocket-Protocol: mqtt\r\n\r\n";
}

std::string PredictionFeed::subscribeNew() {
    std::string o;
    for (auto& kv : subs_) {
        if (kv.second.sent) continue;
        if (++pid_ == 0) pid_ = 1;
        kv.second.pid = pid_; kv.second.sent = true;
        o += clientFrame(2, mq::encodeSubscribe(pid_, topicFor(kv.first), 0));
    }
    return o;
}

bool PredictionFeed::onMqtt(double nowS, std::string& toSend, std::string& err) {
    for (;;) {
        mq::Packet pk;
        const int used = mq::parsePacket(msg_, pk);
        if (used < 0) { err = "the feed sent a malformed MQTT packet"; return false; }
        if (used == 0) {
            uint32_t rl = 0;
            if (msg_.size() >= 2 && mq::getVarInt((const uint8_t*)msg_.data() + 1, std::min<size_t>(msg_.size() - 1, 4), rl) > 0 && rl > kMaxMsg) {
                err = "the feed sent an MQTT packet that is too big";
                in_.clear(); msg_.clear();
                return false;
            }
            return true;
        }
        msg_.erase(0, (size_t)used);
        if (pk.type == mq::CONNACK) {
            bool sp; uint8_t rc;
            if (state_ != State::MqttConnect || !mq::decodeConnack(pk.body, sp, rc)) { err = "an unexpected CONNACK from the feed"; return false; }
            if (rc != 0) { err = std::string("the feed refused the connection: ") + mq::connackText(rc); return false; }
            state_ = State::Ready;
            readySinceS_ = nowS;
            toSend += subscribeNew();
        } else if (pk.type == mq::SUBACK) {
            uint16_t pid; uint8_t rc;
            if (mq::decodeSuback(pk.body, pid, rc) && rc == 0x80)
                for (auto it = subs_.begin(); it != subs_.end(); ++it)
                    if (it->second.sent && it->second.pid == pid) {
                        for (auto r = refused_.begin(); r != refused_.end();) { if (nowS - r->second >= kRefusedS) r = refused_.erase(r); else ++r; }
                        refused_[it->first] = nowS;
                        subs_.erase(it);
                        break;
                    }
        } else if (pk.type == mq::PUBLISH) {
            mq::Publish p;
            if (state_ != State::Ready || !mq::decodePublish(pk, p) || p.topic.compare(0, 11, "prediction/") != 0) continue;
            const std::string want = p.topic.substr(11);
            if (!subs_.count(want)) continue;
            Prediction pr;
            std::string e;
            if (!parseFeedPrediction(p.payload, pr.serial, pr.path, e) || pr.serial != want) continue;   // a bad message is skipped, the connection is fine
            pr.receivedS = nowS;
            got_.erase(std::remove_if(got_.begin(), got_.end(), [&](const Prediction& g) { return g.serial == pr.serial; }), got_.end());
            got_.push_back(std::move(pr));
        }
    }
}

bool PredictionFeed::onWsFrames(double nowS, std::string& toSend, std::string& err) {
    for (;;) {
        if (in_.size() < 2) return true;
        const uint8_t b0 = (uint8_t)in_[0], b1 = (uint8_t)in_[1];
        if (b1 & 0x80) { err = "the feed sent a masked WebSocket frame"; return false; }
        size_t hdr = 2;
        uint64_t n = b1 & 0x7f;
        if (n == 126) { if (in_.size() < 4) return true; n = ((uint8_t)in_[2] << 8) | (uint8_t)in_[3]; hdr = 4; }
        else if (n == 127) {
            if (in_.size() < 10) return true;
            n = 0;
            for (int i = 0; i < 8; i++) n = n << 8 | (uint8_t)in_[2 + i];
            hdr = 10;
        }
        if (n > (1u << 20)) { err = "a WebSocket frame of the feed is too big"; return false; }
        if (in_.size() < hdr + n) return true;
        const int op = b0 & 15;
        const std::string payload = in_.substr(hdr, (size_t)n);
        in_.erase(0, hdr + (size_t)n);
        if (op == 8) { err = "the feed closed the connection"; return false; }
        if (op == 9) toSend += clientFrame(10, payload);
        else if (op == 0 || op == 1 || op == 2) {
            if (msg_.size() + payload.size() > kMaxMsg) { err = "the feed sent too much data for one MQTT packet"; in_.clear(); msg_.clear(); return false; }
            msg_ += payload;
            if (!onMqtt(nowS, toSend, err)) return false;
        }
    }
}

bool PredictionFeed::receive(const std::string& bytes, double nowS, std::string& toSend, std::string& err) {
    toSend.clear();
    if (state_ == State::Down) return true;
    in_ += bytes;
    if (state_ == State::Handshake) {
        const size_t e = in_.find("\r\n\r\n");
        if (e == std::string::npos) {
            if (in_.size() > 8192) { err = "not a WebSocket server (the answer is not an HTTP header)"; return false; }
            return true;
        }
        const std::string head = in_.substr(0, e);
        in_.erase(0, e + 4);
        const std::string lh = str::lower(head);
        if (head.compare(0, 5, "HTTP/") != 0 || head.find(" 101") == std::string::npos || head.find(" 101") > 12) {
            err = "the feed refused the WebSocket upgrade: " + head.substr(0, std::min<size_t>(head.find("\r\n"), 60));
            return false;
        }
        const size_t k = lh.find("sec-websocket-accept:");
        std::string acc;
        if (k != std::string::npos) {
            const size_t a = k + 21, z = head.find("\r\n", a);
            acc = head.substr(a, z == std::string::npos ? std::string::npos : z - a);
            while (!acc.empty() && acc.front() == ' ') acc.erase(0, 1);
            while (!acc.empty() && (acc.back() == ' ' || acc.back() == '\r')) acc.pop_back();
        }
        if (acc != netp::wsAcceptKey(wsKey_)) { err = "the feed's WebSocket answer does not match the key"; return false; }
        mq::ConnectOpts o;
        o.clientId = clientId_; o.keepAlive = kKeepAliveS; o.cleanSession = true;
        toSend += clientFrame(2, mq::encodeConnect(o));
        state_ = State::MqttConnect;
        lastWriteS_ = nowS;
    }
    const bool ok = onWsFrames(nowS, toSend, err);
    if (!toSend.empty()) lastWriteS_ = nowS;
    return ok;
}

std::string PredictionFeed::tick(double nowS) {
    if (state_ != State::Ready) return std::string();
    expire(nowS);
    std::string o;
    for (const std::string& s : unsubPending_) {
        if (++pid_ == 0) pid_ = 1;
        o += clientFrame(2, encodeUnsubscribe(pid_, topicFor(s)));
    }
    unsubPending_.clear();
    o += subscribeNew();
    if (o.empty() && nowS - lastWriteS_ >= kKeepAliveS / 2.0) o += clientFrame(2, mq::encodePingreq());
    if (!o.empty()) lastWriteS_ = nowS;
    return o;
}

void PredictionFeed::lost(double nowS) {
    if (state_ == State::Ready && nowS - readySinceS_ >= kStableS) backoffS_ = kBackoffMinS;
    state_ = State::Down;
    in_.clear(); msg_.clear(); unsubPending_.clear();
    for (auto& kv : subs_) kv.second.sent = false;
    nextTryS_ = nowS + backoffS_;
    backoffS_ = std::min(backoffS_ * 2, kBackoffMaxS);
}

std::string PredictionFeed::close(double nowS) {
    std::string o;
    if (state_ == State::Ready || state_ == State::MqttConnect) o = clientFrame(2, mq::encodeDisconnect());
    state_ = State::Down;
    in_.clear(); msg_.clear(); unsubPending_.clear();
    for (auto& kv : subs_) kv.second.sent = false;
    nextTryS_ = nowS;
    return o;
}

std::vector<PredictionFeed::Prediction> PredictionFeed::take() {
    std::vector<Prediction> v;
    for (Prediction& p : got_) if (subs_.count(p.serial)) v.push_back(std::move(p));
    got_.clear();
    return v;
}

}  // namespace sondepred
}  // namespace dect2
