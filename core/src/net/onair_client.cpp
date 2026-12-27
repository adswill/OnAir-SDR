// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// OnAir SDR as a client of onair-server (dect2/net/onair_client.h). Two threads: the WebSocket (spectrum, audio, kept open, reopened
// after a loss) and the commands (one short HTTP request each, then the status once a second).
#include "dect2/net/onair_client.h"
#include "tcp_client.h"
#include "ws_client.h"
#include "dect2/audio/audioout.h"
#include "dect2/common/thread_name.h"
#include "dect2/dab/dab_remote.h"
#include "dect2/net/api_policy.h"
#include "dect2/net/net_proto.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace dect2 {

namespace onairc {

static uint32_t le32(const unsigned char* p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }
static float leF(const unsigned char* p) { const uint32_t u = le32(p); float f; std::memcpy(&f, &u, 4); return f; }

bool parseSpectrum(const unsigned char* p, size_t n, SpecFrame& out) {
    if (n < 21 || p[0] != 0x01) return false;
    const float c = leF(p + 5), r = leF(p + 9), lo = leF(p + 13), hi = leF(p + 17);
    if (!std::isfinite(c) || !std::isfinite(r) || !std::isfinite(lo) || !std::isfinite(hi) || r <= 0 || !(hi > lo)) return false;
    out.seq = le32(p + 1);
    out.centreHz = c; out.rateHz = r;
    const size_t bins = n - 21;
    out.dbfs.resize(bins);
    const float step = (hi - lo) / 255.f;
    for (size_t i = 0; i < bins; i++) out.dbfs[i] = lo + step * (float)p[21 + i];
    return bins > 0;
}

bool parseLevel(const std::string& json, float& rmsDbfs, float& peak, float& clipFraction) {
    auto num = [&](const char* key, float& v) {
        const size_t p = json.find(key);
        if (p == std::string::npos) return false;
        const char* s = json.c_str() + p + std::strlen(key);
        char* e = nullptr;
        const double x = std::strtod(s, &e);
        if (e == s || !std::isfinite(x)) return false;   // null: the server has no level yet
        v = (float)x;
        return true;
    };
    float r = 0, pk = 0, cl = 0;
    if (!num("\"rmsDbfs\":", r) || !num("\"peak\":", pk) || !num("\"clipFraction\":", cl)) return false;
    rmsDbfs = r; peak = pk; clipFraction = cl;
    return true;
}

bool parseStatus(const std::string& json, Status& out) {
    std::map<std::string, JsonVal> j;
    if (!parseFlatJson(json, j)) return false;
    auto num = [&](const char* k, double& v) { auto it = j.find(k); if (it != j.end() && it->second.kind == JsonVal::Num) v = it->second.num; };
    auto str = [&](const char* k, std::string& v) { auto it = j.find(k); v = it != j.end() && it->second.kind == JsonVal::Str ? it->second.str : std::string(); };
    Status s;
    auto r = j.find("running");
    s.running = r != j.end() && r->second.kind == JsonVal::Bool && r->second.b;
    double fam = -1;
    num("frequencyHz", s.freqHz); num("sampleRateHz", s.rateHz); num("gainDb", s.gainDb); num("family", fam); num("radioSeq", s.radioSeq);
    s.family = (int)fam;
    str("sub", s.sub); str("mode", s.mode); str("device", s.device); str("error", s.error);
    s.valid = j.count("family") > 0;
    if (s.valid) out = s;
    return s.valid;
}

void pcmToStereo48k(const unsigned char* pcm, size_t bytes, int rateHz, std::vector<float>& out, float& prev, double& phase) {
    out.clear();
    if (rateHz <= 0 || rateHz > 48000) return;
    const size_t n = bytes / 2;
    // phase counts in 1/48000 of an input sample's span times rateHz: whole numbers only, so nothing drifts (16 kHz: exactly 3 out per sample)
    for (size_t i = 0; i < n; i++) {
        const float cur = (float)(int16_t)((uint16_t)pcm[2 * i] | (uint16_t)pcm[2 * i + 1] << 8) / 32768.f;
        while (phase < 48000.0) {   // between the previous sample (0) and this one (48000)
            const float v = prev + (cur - prev) * (float)(phase / 48000.0);
            out.push_back(v); out.push_back(v);
            phase += rateHz;
        }
        phase -= 48000.0;
        prev = cur;
    }
}

std::string wsPath() { return "/api/v1/ws"; }   // the token goes in the Authorization header (the server does not decode a query)

std::string subscribeJson(bool audio) {
    char b[200];
    std::snprintf(b, sizeof b, "{\"telemetry\":false,\"panel\":true,\"spectrum\":true,\"bins\":%d,\"fps\":%d,\"fmt\":\"u8\",\"audio\":%s,\"arate\":%d}",
                  kSpectrumBins, kSpectrumFps, audio ? "true" : "false", kAudioRateHz);
    return b;
}

bool splitAddress(const std::string& text, std::string& host, int& port) {
    std::string t = text;
    while (!t.empty() && (t.back() == ' ' || t.back() == '/')) t.pop_back();
    size_t a = 0;
    while (a < t.size() && t[a] == ' ') a++;
    t = t.substr(a);
    const size_t sch = t.find("://");
    if (sch != std::string::npos) t = t.substr(sch + 3);
    const size_t slash = t.find('/');
    if (slash != std::string::npos) t = t.substr(0, slash);
    port = 0;
    if (!t.empty() && t[0] == '[') {   // [v6] or [v6]:port
        const size_t e = t.find(']');
        if (e == std::string::npos) return false;
        host = t.substr(1, e - 1);
        if (e + 1 < t.size()) { if (t[e + 1] != ':') return false; port = std::atoi(t.c_str() + e + 2); }
    } else if (std::count(t.begin(), t.end(), ':') == 1) {
        const size_t c = t.find(':');
        host = t.substr(0, c);
        port = std::atoi(t.c_str() + c + 1);
    } else host = t;   // a name, an IPv4 address or a bare IPv6 one
    return !host.empty() && port >= 0 && port < 65536;
}

}  // namespace onairc

namespace {

constexpr int kConnectMs = 4000, kCmdMs = 4000;
const char kDabPath[] = "/api/v1/x/dab";

std::mutex gTokMu;
std::map<std::string, std::string> gTokens;

std::string hostHeader(const std::string& host, int port) { return (host.find(':') != std::string::npos ? "[" + host + "]" : host) + ":" + std::to_string(port); }

// One request on its own connection: the status code and the body. False: no answer (err says why).
bool http(const std::string& host, int port, const std::string& token, const char* method, const std::string& path, const std::string& body,
          int timeoutMs, int& code, std::string& resp, std::string& err) {
    sock_t s = tcpConnect(host, port, timeoutMs, err);
    if (s == kBadSock) return false;
    sockRecvTimeout(s, timeoutMs);
    std::string rq = std::string(method) + " " + path + " HTTP/1.1\r\nHost: " + hostHeader(host, port) + "\r\nConnection: close\r\nUser-Agent: OnAir\r\n";
    if (!token.empty()) rq += "Authorization: Bearer " + token + "\r\n";
    if (std::strcmp(method, "POST") == 0) rq += "Content-Type: application/json\r\nContent-Length: " + std::to_string(body.size()) + "\r\n";
    rq += "\r\n" + body;
    std::string in;
    bool ok = sockSendAll(s, rq.data(), rq.size());
    if (ok) {
        char b[4096];
        for (;;) {
            const long long k = sockRecv(s, b, sizeof b);
            if (k <= 0) break;
            in.append(b, (size_t)k);
            if (in.size() > (4u << 20)) break;   // a run's results are a whole panel (up to 1 MB)
        }
    }
    sockClose(s);
    if (!ok || in.compare(0, 5, "HTTP/") != 0) { err = ok ? "the server did not answer as an OnAir server" : "the request could not be sent"; return false; }
    const size_t sp = in.find(' ');
    code = sp == std::string::npos ? 0 : std::atoi(in.c_str() + sp + 1);
    const size_t h = in.find("\r\n\r\n");
    resp = h == std::string::npos ? std::string() : in.substr(h + 4);
    return true;
}

std::string errorOf(const std::string& body) {   // {"error":"..."} from the server
    std::map<std::string, JsonVal> j;
    if (parseFlatJson(body, j)) { auto it = j.find("error"); if (it != j.end() && it->second.kind == JsonVal::Str) return it->second.str; }
    return std::string();
}

std::string statusText(int code, const std::string& body) {
    if (code == 401) return "the server wants its token: copy it from the server's console or settings file";
    const std::string e = errorOf(body);
    return e.empty() ? "the server answered " + std::to_string(code) : e;
}

}  // namespace

void onairSetToken(const std::string& hostPort, const std::string& token) { std::lock_guard<std::mutex> lk(gTokMu); gTokens[hostPort] = token; }
std::string onairToken(const std::string& hostPort) {
    std::lock_guard<std::mutex> lk(gTokMu);
    auto it = gTokens.find(hostPort);
    return it == gTokens.end() ? std::string() : it->second;
}

bool onairServerProbe(const std::string& host, int port, const std::string& token, int timeoutMs, std::string& err) {
    int code = 0;
    std::string body;
    if (!http(host, port, token, "GET", "/api/v1/status", "", timeoutMs, code, body, err)) return false;
    onairc::Status st;
    if (code != 200) { err = statusText(code, body); return false; }
    if (!onairc::parseStatus(body, st)) { err = "this is not an OnAir server (its status has no mode)"; return false; }
    return true;
}

OnAirClient::OnAirClient(std::string host, int port, std::string token) : host_(std::move(host)), token_(std::move(token)), port_(port > 0 ? port : onairc::kDefaultPort) {}
OnAirClient::~OnAirClient() { stop(); }

bool OnAirClient::start(std::string& err) {
    stop();
    if (!onairServerProbe(host_, port_, token_, kConnectMs, err)) return false;
    quit_ = false;
    audioFailed_ = false;
    ws_ = dect2::namedThread("onair-client-ws", [this] { wsLoop(); });
    cmd_ = dect2::namedThread("onair-client-cmd", [this] { cmdLoop(); });
    return true;
}

void OnAirClient::stop() {
    quit_ = true;
    const long long s = wsSock_.exchange(-1);
    if (s >= 0) sockShutdown((sock_t)s);
    cmdCv_.notify_all();
    if (ws_.joinable()) ws_.join();
    if (cmd_.joinable()) cmd_.join();
    if (audio_) { audio_->stop(); audio_.reset(); }
    wsUp_ = false;
}

bool OnAirClient::latestSpectrum(SpectrumFrame& out, uint64_t lastSeq, double& centreHz, double& rateHz) {
    std::lock_guard<std::mutex> lk(specMu_);
    if (spec_.seq <= lastSeq || spec_.dbfs.empty()) return false;
    out = spec_;
    centreHz = specCentre_; rateHz = specRate_;
    return true;
}

void OnAirClient::showPanel(const std::string& panelJson) {
    std::lock_guard<std::mutex> lk(panelMu_);
    panel_ = panelJson;
    panelSeq_++;
}

bool OnAirClient::latestPanel(std::string& out, uint64_t lastSeq, uint64_t& seq) const {
    std::lock_guard<std::mutex> lk(panelMu_);
    if (panelSeq_ <= lastSeq || panel_.empty()) return false;
    out = panel_;
    seq = panelSeq_;
    return true;
}

onairc::Status OnAirClient::status() const { std::lock_guard<std::mutex> lk(stMu_); return status_; }
std::string OnAirClient::lastError() const { std::lock_guard<std::mutex> lk(stMu_); return err_; }
void OnAirClient::setError(const std::string& e) { std::lock_guard<std::mutex> lk(stMu_); err_ = e; }

void OnAirClient::queue(const std::string& path, const std::string& body) {
    int order = path == "/api/v1/mode" ? 0 : path == "/api/v1/frequency" ? 1 : path == "/api/v1/samplerate" ? 2 : path == "/api/v1/gain" ? 3 : path == kDabPath ? 6 : 4;
    { std::lock_guard<std::mutex> lk(cmdMu_); pending_[order] = {path, body}; }
    cmdCv_.notify_all();
}
void OnAirClient::setFrequency(double hz) { char b[64]; std::snprintf(b, sizeof b, "{\"hz\":%.0f}", hz); queue("/api/v1/frequency", b); }
void OnAirClient::setMode(int family, const std::string& sub) {
    std::string b = "{\"family\":" + std::to_string(family);
    if (!sub.empty()) b += ",\"sub\":\"" + sub + "\"";   // ids are plain words (mode_tuning.h SubMode::id)
    queue("/api/v1/mode", b + "}");
}
void OnAirClient::setGain(double db) { char b[64]; std::snprintf(b, sizeof b, "{\"db\":%.1f}", db); queue("/api/v1/gain", b); }
void OnAirClient::setSampleRate(double hz) {
    if (sentRate_.exchange(hz) == hz) return;   // the server stops and starts its radio for every one it gets
    char b[64]; std::snprintf(b, sizeof b, "{\"hz\":%.0f}", hz); queue("/api/v1/samplerate", b); }
void OnAirClient::watchJobs(bool on) { if (on && !jobsWatch_.exchange(true)) cmdCv_.notify_all(); else if (!on) jobsWatch_ = false; }
bool OnAirClient::jobs(std::string& json, uint64_t lastSeq, uint64_t& seq) const {
    std::lock_guard<std::mutex> lk(jobsMu_);
    if (jobsSeq_ <= lastSeq || jobsJson_.empty()) return false;
    json = jobsJson_;
    seq = jobsSeq_;
    return true;
}
void OnAirClient::jobPost(const std::string& what, const std::string& body) {
    { std::lock_guard<std::mutex> lk(jobsMu_); jobMsg_.clear(); }
    { std::lock_guard<std::mutex> lk(cmdMu_); pending_[jobOrder_++] = {"/api/v1/x/jobs/" + what, body}; }   // after the radio commands, in order
    cmdCv_.notify_all();
}
std::string OnAirClient::jobMessage() const { std::lock_guard<std::mutex> lk(jobsMu_); return jobMsg_; }
bool OnAirClient::takeJobResult(std::string& json) {
    std::lock_guard<std::mutex> lk(jobsMu_);
    if (jobResult_.empty()) return false;
    json.swap(jobResult_);
    jobResult_.clear();
    return true;
}
void OnAirClient::run(bool on) { queue(on ? "/api/v1/start" : "/api/v1/stop", "{}"); }
void OnAirClient::setDevice(int index) { queue("/api/v1/start", "{\"device\":" + std::to_string(index) + "}"); }
bool OnAirClient::radio(RadioInfo& out, uint64_t lastSeq, uint64_t& seq) const {
    std::lock_guard<std::mutex> lk(radioMu_);
    if (!radioFresh_ || radioCount_ <= lastSeq) return false;
    out = radio_;
    seq = radioCount_;
    return true;
}
void OnAirClient::setRadio(const std::string& key, const std::string& value) {
    {
        std::lock_guard<std::mutex> lk(cmdMu_);
        radioTodo_[key] = value;
        pending_[5] = {"/api/v1/radio", std::string()};   // the body is written when it is sent
        std::lock_guard<std::mutex> lr(radioMu_);
        radioFresh_ = false;
    }
    cmdCv_.notify_all();
}
DabEnsemble OnAirClient::dabEnsemble() const { std::lock_guard<std::mutex> lk(dabMu_); return dab_; }
int OnAirClient::dabSelected() const { std::lock_guard<std::mutex> lk(dabMu_); return dabSel_; }
void OnAirClient::setDabStation(int sub) {
    {
        std::lock_guard<std::mutex> lk(dabMu_);
        if (sub == dabSel_) return;   // what the server plays, or what is on its way to it
        dabSel_ = sub; dabPending_ = true;
    }
    queue(kDabPath, "{\"sub\":" + std::to_string(sub) + "}");   // after the mode and the frequency: the station is one of that ensemble
}
void OnAirClient::setAudio(bool on, float volume) {
    audioOn_ = on;
    volume_ = std::max(0.f, std::min(1.f, volume));
}

// On the WebSocket thread, the only one that touches the output: opened with the first sound, so a client without sound opens none
void OnAirClient::playPcm(const unsigned char* p, size_t n) {
    if (!audioOn_ || audioFailed_) { if (audio_) audio_->setMuted(true); return; }
    if (!audio_) {
        audio_ = std::make_unique<AudioOut>();
        audio_->setStartThreshold(48000 / 4);   // a quarter of a second queued before the sound starts, and again after a gap (mobile links are uneven)
        if (!audio_->start(48000)) { audio_.reset(); audioFailed_ = true; setError("this computer has no sound output for the server's audio"); return; }
    }
    audio_->setMuted(false);
    audio_->setVolume(volume_);
    onairc::pcmToStereo48k(p, n, onairc::kAudioRateHz, stereo_, prev_, phase_);
    if (!stereo_.empty()) audio_->write(stereo_.data(), (int)(stereo_.size() / 2));
}

void OnAirClient::wsLoop() {
    std::vector<unsigned char> m;
    onairc::SpecFrame f;
    uint64_t seq = 0;
    auto t0 = std::chrono::steady_clock::now();
    uint64_t bytes = 0;
    while (!quit_) {
        std::string err;
        sock_t s = tcpConnect(host_, port_, kConnectMs, err);
        if (s != kBadSock) {
            wsSock_ = (long long)s;
            if (quit_) { sockClose(s); break; }
            sockRecvTimeout(s, 500);
            WsClient ws;
            ws.attach(s);
            if (!ws.handshake(host_, port_, onairc::wsPath(), err, token_.empty() ? std::string() : "Authorization: Bearer " + token_ + "\r\n")) setError("the server refused the stream: " + err);
            else if (!ws.sendText(onairc::subscribeJson(true))) setError("the stream closed at once");
            else {
                wsUp_ = true;
                setError("");
                while (!quit_) {
                    const WsClient::Kind k = ws.readMessage(m, 1u << 20);
                    const auto now = std::chrono::steady_clock::now();
                    const double dt = std::chrono::duration<double>(now - t0).count();
                    if (dt >= 1.0) { kbps_ = (double)bytes * 8 / 1000 / dt; bytes = 0; t0 = now; }
                    if (k == WsClient::Kind::Timeout) continue;
                    if (k != WsClient::Kind::Text && k != WsClient::Kind::Binary) break;
                    bytes += m.size();
                    if (k == WsClient::Kind::Binary && !m.empty() && m[0] == 0x01 && onairc::parseSpectrum(m.data(), m.size(), f)) {
                        std::lock_guard<std::mutex> lk(specMu_);
                        spec_.dbfs.swap(f.dbfs);
                        spec_.seq = ++seq;
                        specCentre_ = f.centreHz; specRate_ = f.rateHz;
                    } else if (k == WsClient::Kind::Binary && m.size() > 1 && m[0] == 0x02) {
                        playPcm(m.data() + 1, m.size() - 1);
                    } else if (k == WsClient::Kind::Text) {
                        static const char kPanel[] = "{\"type\":\"panel\",\"data\":";
                        const size_t np = sizeof kPanel - 1;
                        if (m.size() > np + 1 && std::memcmp(m.data(), kPanel, np) == 0) {   // the mode's whole results: kept as text, read on the app's thread
                            std::lock_guard<std::mutex> lk(panelMu_);
                            panel_.assign((const char*)m.data() + np, m.size() - np - 1);
                            panelSeq_++;
                        } else {
                            const std::string t(m.begin(), m.end());
                            if (t.find("\"type\":\"error\"") != std::string::npos) setError(errorOf(t));
                        }
                    }
                }
                wsUp_ = false;
                kbps_ = 0;
                if (!quit_) setError("the connection to the server was lost; trying again");
            }
            const long long mine = wsSock_.exchange(-1);
            if (mine >= 0) sockClose((sock_t)mine);
        } else setError("the server cannot be reached: " + err);
        for (int i = 0; i < 20 && !quit_; i++) std::this_thread::sleep_for(std::chrono::milliseconds(100));   // two seconds between tries
    }
}

void OnAirClient::cmdLoop() {
    auto nextStatus = std::chrono::steady_clock::now();
    auto nextJobs = nextStatus;
    double haveRadio = -1;   // the radioSeq whose settings are here
    bool dabKnown = true;    // false: the server has no /api/v1/x/dab (older than 5.8), not asked again
    while (!quit_) {
        std::map<int, std::pair<std::string, std::string>> todo;
        std::map<std::string, std::string> radioTodo;
        {
            std::unique_lock<std::mutex> lk(cmdMu_);
            cmdCv_.wait_until(lk, nextStatus, [&] { return quit_.load() || !pending_.empty(); });
            todo.swap(pending_);
            radioTodo.swap(radioTodo_);
        }
        if (quit_) break;
        bool jobsTouched = false;
        if (auto it = todo.find(5); it != todo.end()) {
            std::string b;
            for (const auto& kv : radioTodo) b += (b.empty() ? "{" : ",") + apipol::jsonString(kv.first) + ":" + apipol::jsonString(kv.second);
            it->second.second = b + "}";
            haveRadio = -1;   // asked for again below: what the server made of it
        }
        for (const auto& kv : todo) {
            int code = 0;
            std::string body, err;
            const bool ok = http(host_, port_, token_, "POST", kv.second.first, kv.second.second, kCmdMs, code, body, err);
            if (kv.first >= 1000) {   // a job post: its answer goes to the Schedule window, not the status bar
                jobsTouched = true;
                std::lock_guard<std::mutex> lk(jobsMu_);
                if (!ok) jobMsg_ = err;
                else if (code != 200) jobMsg_ = code == 404 && errorOf(body) == "no such endpoint" ? "this server has no scheduled jobs (it is older than 5.4)" : statusText(code, body);
                else if (kv.second.first.size() > 7 && kv.second.first.compare(kv.second.first.size() - 7, 7, "/result") == 0) jobResult_ = body;
                continue;
            }
            if (kv.first == 6) {   // the DAB station: the answer is the ensemble with what the server plays now
                if (ok && code == 200) {
                    DabEnsemble e;
                    int sel = -1;
                    std::lock_guard<std::mutex> lk(cmdMu_);   // a newer choice may be waiting already
                    std::lock_guard<std::mutex> ld(dabMu_);
                    if (pending_.count(6) == 0) {
                        dabPending_ = false;
                        if (dabStationsParse(body, e, sel)) { dab_ = std::move(e); dabSel_ = sel; }
                    }
                } else {
                    { std::lock_guard<std::mutex> ld(dabMu_); dabPending_ = false; dabSel_ = -1; }
                    if (ok && code == 404 && errorOf(body) == "no such endpoint") { setError("this server cannot play a DAB station: it is older than 5.8, update it"); continue; }
                }
            }
            if (!ok) setError(err);
            else if (code != 200) setError(statusText(code, body));
            if ((!ok || code != 200) && kv.first == 2) sentRate_ = -1;   // the server does not have this rate: the next call sends it again
        }
        if (jobsWatch_ && (jobsTouched || std::chrono::steady_clock::now() >= nextJobs)) {
            int code = 0;
            std::string body, err;
            if (http(host_, port_, token_, "GET", "/api/v1/scheduler", "", kCmdMs, code, body, err) && code == 200) {
                std::lock_guard<std::mutex> lk(jobsMu_);
                if (body != jobsJson_) { jobsJson_ = body; jobsSeq_++; }
            }
            nextJobs = std::chrono::steady_clock::now() + std::chrono::seconds(3);
        }
        if (!todo.empty() || std::chrono::steady_clock::now() >= nextStatus) {
            int code = 0;
            std::string body, err;
            onairc::Status st;
            if (http(host_, port_, token_, "GET", "/api/v1/status", "", kCmdMs, code, body, err) && code == 200 && onairc::parseStatus(body, st)) {
                { std::lock_guard<std::mutex> lk(stMu_); status_ = st; }
                RadioInfo ri;
                if (st.radioSeq >= 0 && st.radioSeq != haveRadio && http(host_, port_, token_, "GET", "/api/v1/radio", "", kCmdMs, code, body, err) && code == 200 && parseRadioInfo(body, ri)) {
                    std::lock_guard<std::mutex> lk(cmdMu_);
                    if (radioTodo_.empty()) {   // else it is older than what the user has set since
                        std::lock_guard<std::mutex> lr(radioMu_);
                        radio_ = std::move(ri);
                        radioCount_++;
                        radioFresh_ = true;
                        haveRadio = st.radioSeq;
                    }
                }
            }
            {   // the stations of a DAB ensemble, while the server is in that mode
                const bool dabMode = status().valid && status().family == onairc::kDabFamily;
                DabEnsemble e;
                int sel = -1;
                bool have = false;
                if (dabMode && dabKnown) {
                    if (http(host_, port_, token_, "GET", kDabPath, "", kCmdMs, code, body, err)) {
                        if (code == 404) dabKnown = false;
                        else have = code == 200 && dabStationsParse(body, e, sel);
                    }
                }
                std::lock_guard<std::mutex> lk(cmdMu_);
                std::lock_guard<std::mutex> ld(dabMu_);
                if (!dabMode) { dab_ = DabEnsemble(); if (!dabPending_) dabSel_ = -1; }
                else if (have && !dabPending_ && pending_.count(6) == 0) { dab_ = std::move(e); dabSel_ = sel; }
                else if (have) dab_ = std::move(e);
            }
            // the level at the server's ADC: the spectrum frames of the stream carry none, the JSON spectrum does (its fewest bins are asked for)
            float rms = 0, peak = 0, clip = 0;
            if (http(host_, port_, token_, "GET", "/api/v1/spectrum?bins=16", "", kCmdMs, code, body, err) && code == 200 && onairc::parseLevel(body, rms, peak, clip)) {
                std::lock_guard<std::mutex> lk(specMu_);
                spec_.stats.rmsDbfs = rms; spec_.stats.peak = peak; spec_.stats.clipFraction = clip;
            }
            nextStatus = std::chrono::steady_clock::now() + std::chrono::seconds(1);
        }
    }
}

}  // namespace dect2
