// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The headless server: the settings file, and the real engine on the built-in test signal behind the remote-control API with the server's host
// (page, modes, start / stop, tuning, the saved state, the binary spectrum, audio for the browser). No radio is needed.
#include "../../core/src/net/tcp_client.h"
#include "../../server/server_config.h"
#include "../../server/server_host.h"
#include "dect2/codec/codec_registry.h"
#include "dect2/codec/speech_codec.h"
#include "dect2/net/remote_api.h"
#include "dect2/sched/sched.h"
#include "dect2/source/radio_settings.h"
#include <atomic>
#include <chrono>
#include <ctime>
#include <mutex>
#include <map>
#include <cstring>
#include "dect2/dab/dab_remote.h"
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <fstream>
#include <thread>
using namespace dect2;
using namespace onair_server;

#include "../common/test_util.h"

// ---------------------------------------------------------------- client helpers
static std::string readAll(sock_t s, int ms) {
    std::string r;
    const auto t0 = std::chrono::steady_clock::now();
    while (std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count() < ms) {
        fd_set rd; FD_ZERO(&rd); FD_SET(s, &rd);
        timeval tv{0, 50000};
        if (select((int)s + 1, &rd, nullptr, nullptr, &tv) <= 0) continue;
        char b[4096];
        const long long k = sockRecv(s, b, sizeof b);
        if (k <= 0) break;
        r.append(b, (size_t)k);
    }
    return r;
}
struct Resp { int status = 0; std::string head, body; };
static Resp request(int port, const std::string& method, const std::string& path, const std::string& body = "") {
    std::string e;
    sock_t s = tcpConnect("127.0.0.1", port, 2000, e);
    Resp o;
    if (s == kBadSock) return o;
    std::string rq = method + " " + path + " HTTP/1.1\r\nHost: 127.0.0.1:" + std::to_string(port) + "\r\n";
    if (method == "POST") rq += "Content-Type: application/json\r\nContent-Length: " + std::to_string(body.size()) + "\r\n";
    rq += "\r\n" + body;
    sockSendAll(s, rq.data(), rq.size());
    const std::string r = readAll(s, 8000);
    sockClose(s);
    if (r.compare(0, 9, "HTTP/1.1 ") == 0) o.status = atoi(r.c_str() + 9);
    const size_t h = r.find("\r\n\r\n");
    o.head = r.substr(0, h);
    if (h != std::string::npos) o.body = r.substr(h + 4);
    return o;
}
static std::string cframe(const std::string& pl) {
    std::string f;
    f.push_back((char)0x81);
    if (pl.size() < 126) f.push_back((char)(0x80 | pl.size()));
    else { f.push_back((char)(0x80 | 126)); f.push_back((char)(pl.size() >> 8)); f.push_back((char)(pl.size() & 0xFF)); }
    const char key[4] = {0x12, 0x34, 0x56, 0x78};
    f.append(key, 4);
    for (size_t i = 0; i < pl.size(); i++) f.push_back((char)(pl[i] ^ key[i & 3]));
    return f;
}
static bool sframe(sock_t s, std::string& buf, int& op, std::string& pl, int ms = 4000) {
    const auto t0 = std::chrono::steady_clock::now();
    for (;;) {
        if (buf.size() >= 2) {
            size_t len = (uint8_t)buf[1] & 0x7F, hl = 2;
            const bool need = len == 126 && buf.size() < 4;
            if (len == 126 && buf.size() >= 4) { len = ((uint8_t)buf[2] << 8) | (uint8_t)buf[3]; hl = 4; }
            if (!need && buf.size() >= hl + len) { op = (uint8_t)buf[0] & 0x0F; pl = buf.substr(hl, len); buf.erase(0, hl + len); return true; }
        }
        if (std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count() > ms) return false;
        fd_set rd; FD_ZERO(&rd); FD_SET(s, &rd);
        timeval tv{0, 50000};
        if (select((int)s + 1, &rd, nullptr, nullptr, &tv) <= 0) continue;
        char b[8192];
        const long long k = sockRecv(s, b, sizeof b);
        if (k <= 0) return false;
        buf.append(b, (size_t)k);
    }
}
static sock_t wsOpen(int port, std::string& buf) {
    std::string e;
    sock_t s = tcpConnect("127.0.0.1", port, 2000, e);
    if (s == kBadSock) return s;
    const std::string rq = "GET /api/v1/ws HTTP/1.1\r\nHost: 127.0.0.1:" + std::to_string(port) + "\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Version: 13\r\nSec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n\r\n";
    sockSendAll(s, rq.data(), rq.size());
    buf.clear();
    size_t end;
    const auto t0 = std::chrono::steady_clock::now();
    while ((end = buf.find("\r\n\r\n")) == std::string::npos && std::chrono::steady_clock::now() - t0 < std::chrono::seconds(3)) {
        fd_set rd; FD_ZERO(&rd); FD_SET(s, &rd);
        timeval tv{0, 50000};
        if (select((int)s + 1, &rd, nullptr, nullptr, &tv) <= 0) continue;
        char b[1024];
        const long long k = sockRecv(s, b, sizeof b);
        if (k <= 0) break;
        buf.append(b, (size_t)k);
    }
    if (end == std::string::npos) { sockClose(s); return kBadSock; }
    buf.erase(0, end + 4);
    return s;
}

// ---------------------------------------------------------------- the settings file
static void testConfig() {
    ConfigFile c;
    c.parse("# my server\nport = 9000\n\ntoken=abc\nnet_radio=rtltcp,1.2.3.4,1234\nnet_radio=pluto,5.6.7.8,0\nflag=yes\nbroken line\nnum=2.5\n");
    CHECK(c.num("port", 0) == 9000, "port");
    CHECK(c.get("token") == "abc" && c.get("missing", "d") == "d", "get");
    CHECK(c.getAll("net_radio").size() == 2 && c.getAll("net_radio")[1] == "pluto,5.6.7.8,0", "repeated keys");
    CHECK(c.flag("flag", false) && !c.flag("nothere", false) && c.flag("nothere", true), "flags");
    CHECK(c.num("num", 0) == 2.5 && c.num("token", 7) == 7, "numbers; text is not a number");
    c.set("port", "9100");
    c.set("new_key", "v");
    c.set("net_radio", "rtltcp,9.9.9.9,1");
    const std::string t = c.text();
    CHECK(t.find("# my server") == 0 && t.find("broken line") != std::string::npos, "comments and unknown lines survive");
    CHECK(t.find("port=9100") != std::string::npos && t.find("port = 9000") == std::string::npos, "a key is replaced in place");
    CHECK(c.getAll("net_radio").size() == 1, "set() collapses repeated keys");
    CHECK(t.rfind("new_key=v") != std::string::npos && t.size() - t.rfind("new_key=v") <= 10, "a new key is appended");
    const std::filesystem::path dir = std::filesystem::temp_directory_path() / ("onair_srv_cfg_" + std::to_string((long long)std::chrono::steady_clock::now().time_since_epoch().count()));
    const std::string p = (dir / "sub" / "server.conf").string();
    std::string err;
    CHECK(c.save(p, err), "save: %s", err.c_str());
    ConfigFile d;
    CHECK(d.load(p) && d.get("token") == "abc" && d.get("port") == "9100", "round trip");
    CHECK(!std::filesystem::exists(p + ".tmp"), "no temporary file is left");
#ifndef _WIN32
    CHECK((std::filesystem::status(p).permissions() & (std::filesystem::perms::group_read | std::filesystem::perms::others_read)) == std::filesystem::perms::none, "the file holding the token is private");
#endif
    CHECK(!ConfigFile().load((dir / "nothing").string()), "a missing file does not load");
    std::filesystem::remove_all(dir);
}

// ---------------------------------------------------------------- the host on the test signal
static void testHost() {
    const std::filesystem::path dir = std::filesystem::temp_directory_path() / ("onair_srv_host_" + std::to_string((long long)std::chrono::steady_clock::now().time_since_epoch().count()));
    const std::string cfgPath = (dir / "server.conf").string();
    ConfigFile cfg;
    cfg.set("device", "test");
    cfg.set("mode", "fm");
    ServerHost host(cfg);
    host.init();
    RemoteApiServer srv(host);
    RemoteApiConfig rc; rc.on = true; rc.port = 0;
    CHECK(srv.configure(rc), "the API starts: %s", srv.status().lastError.c_str());
    const int port = srv.config().port;

    Resp r = request(port, "GET", "/");
    CHECK(r.status == 200 && r.body.find("<title>OnAir server</title>") != std::string::npos, "the page is served: %d", r.status);
    CHECK(r.body.find("<script src") == std::string::npos && r.body.find("<link") == std::string::npos && r.body.find("http://") == std::string::npos && r.body.find("https://") == std::string::npos && r.body.find("@import") == std::string::npos, "the page loads nothing from outside");
    r = request(port, "GET", "/api/v1/status");
    CHECK(r.status == 200 && r.body.find("\"running\":false") != std::string::npos && r.body.find("\"modeId\":\"fm\"") != std::string::npos && r.body.find("Test signal") != std::string::npos, "status before start: %s", r.body.c_str());
    r = request(port, "GET", "/api/v1/modes");
    CHECK(r.body.find("\"id\":\"fm\"") != std::string::npos && r.body.find("\"id\":\"dvbs\"") != std::string::npos && r.body.find("\"id\":\"adsb\"") != std::string::npos && r.body.find("\"sub\":\"ft8\"") != std::string::npos, "the mode list has the standards, the other modes and the sub modes");
    r = request(port, "GET", "/api/v1/devices");
    CHECK(r.body.find("\"kind\":\"synthetic\"") != std::string::npos, "the test signal is a device");
    CHECK(host.findMode("fm") && host.findMode("7") && host.findMode("7") == host.findMode("fm") && !host.findMode("nonsense"), "mode lookup by id and number");

    r = request(port, "POST", "/api/v1/start", "{}");
    CHECK(r.status == 200, "start: %d %s", r.status, r.body.c_str());
    // spectrum and telemetry arrive from the snapshot thread
    bool spec = false, tel = false;
    for (int i = 0; i < 100 && !(spec && tel); i++) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        spec = request(port, "GET", "/api/v1/spectrum?bins=128").body.find("\"running\":true") != std::string::npos;
        tel = request(port, "GET", "/api/v1/telemetry").body.find("\"running\":true") != std::string::npos;
    }
    CHECK(spec, "a spectrum line is published");
    CHECK(tel, "telemetry is published");
    r = request(port, "GET", "/api/v1/status");
    CHECK(r.body.find("\"running\":true") != std::string::npos && r.body.find("\"wanted\":true") != std::string::npos, "status while running: %s", r.body.c_str());

    // WebSocket: bytes for the spectrum, audio for the browser
    std::string buf, pl;
    int op = 0;
    sock_t s = wsOpen(port, buf);
    CHECK(s != kBadSock, "websocket");
    if (s != kBadSock) {
        const std::string sub = cframe("{\"telemetry\":false,\"spectrum\":true,\"bins\":200,\"fps\":10,\"fmt\":\"u8\",\"audio\":true,\"arate\":16000}");
        sockSendAll(s, sub.data(), sub.size());
        bool bin = false, audio = false;
        size_t audioBytes = 0;
        for (int i = 0; i < 400 && !(bin && audioBytes >= 3200); i++) {
            if (!sframe(s, buf, op, pl, 1500)) break;
            if (op == 2 && !pl.empty() && pl[0] == 1) {
                bin = pl.size() == 1 + 4 + 16 + 200;
                if (bin) { float c, rate; memcpy(&c, pl.data() + 5, 4); memcpy(&rate, pl.data() + 9, 4); bin = rate > 1e5f && c > 1e6f; }
            }
            if (op == 2 && !pl.empty() && pl[0] == 2) { audio = true; audioBytes += pl.size() - 1; }
        }
        CHECK(bin, "a binary spectrum message with the right size, centre and rate");
        CHECK(audio && audioBytes >= 3200, "audio reaches the browser: %zu bytes (16 kHz, 16 bit mono: 3200 bytes = 0.1 s)", audioBytes);
        sockClose(s);
    }

    // tuning and the saved state
    r = request(port, "POST", "/api/v1/frequency", "{\"mhz\":93.9}"); CHECK(r.status == 200, "frequency %d %s", r.status, r.body.c_str());
    r = request(port, "POST", "/api/v1/x/demod", "{\"demod\":\"usb\"}"); CHECK(r.status == 200, "demod %d", r.status);
    r = request(port, "POST", "/api/v1/x/demod", "{\"demod\":\"wrong\"}"); CHECK(r.status == 400, "a bad demodulator is refused %d", r.status);
    r = request(port, "POST", "/api/v1/mode", "{\"family\":13}");   // ADS-B: the receiver restarts by itself
    CHECK(r.status == 200, "mode change while running %d %s", r.status, r.body.c_str());
    r = request(port, "GET", "/api/v1/status");
    CHECK(r.body.find("\"modeId\":\"adsb\"") != std::string::npos && r.body.find("\"running\":true") != std::string::npos && r.body.find("\"frequencyHz\":1090000000") != std::string::npos, "the new mode runs at its own frequency: %s", r.body.c_str());
    r = request(port, "POST", "/api/v1/mode", "{\"family\":99999}"); CHECK(r.status == 400, "an unknown mode is refused %d", r.status);
    host.supervise(cfgPath);
    ConfigFile saved;
    CHECK(saved.load(cfgPath) && saved.get("mode") == "adsb" && saved.get("autostart") == "1" && saved.get("audio_demod") == "usb", "the changes are saved: mode=%s autostart=%s", saved.get("mode").c_str(), saved.get("autostart").c_str());
    r = request(port, "POST", "/api/v1/gain", "{\"db\":20}"); CHECK(r.status == 400, "the test signal has no gain %d", r.status);

    r = request(port, "POST", "/api/v1/stop", "{}");
    CHECK(r.status == 200, "stop");
    r = request(port, "GET", "/api/v1/status");
    CHECK(r.body.find("\"running\":false") != std::string::npos && r.body.find("\"wanted\":false") != std::string::npos, "stopped: %s", r.body.c_str());
    host.supervise(cfgPath);
    CHECK(saved.load(cfgPath) && saved.get("autostart") == "0", "stop is saved as autostart=0");

    // a restart with autostart: comes up running by itself
    srv.configure(RemoteApiConfig());
    host.shutdown();
    std::filesystem::remove_all(dir);
}

// ---------------------------------------------------------------- the radio's own settings (#1021), on a small rtl_tcp server
struct FakeRtlTcp {
    sock_t ls = kBadSock;
    int port = 0;
    std::atomic<bool> run{true};
    std::atomic<int> connections{0};
    std::mutex mu;
    std::vector<std::pair<int, uint32_t>> cmds;
    std::thread th;
    bool start() {
        ls = socket(AF_INET, SOCK_STREAM, 0);
        sockaddr_in a{};
        a.sin_family = AF_INET;
        a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        if (ls == kBadSock || bind(ls, (sockaddr*)&a, sizeof a) != 0 || listen(ls, 2) != 0) return false;
        socklen_t len = sizeof a;
        getsockname(ls, (sockaddr*)&a, &len);
        port = ntohs(a.sin_port);
        th = std::thread([this] { loop(); });
        return true;
    }
    ~FakeRtlTcp() { run = false; if (th.joinable()) th.join(); if (ls != kBadSock) sockClose(ls); }
    static bool ready(sock_t s, int us) { fd_set r; FD_ZERO(&r); FD_SET(s, &r); timeval t{0, us}; return select((int)s + 1, &r, nullptr, nullptr, &t) > 0; }
    void loop() {
        const unsigned char hdr[12] = {'R', 'T', 'L', '0', 0, 0, 0, 5, 0, 0, 0, 29};
        const std::vector<unsigned char> quiet(4096, 127);
        while (run) {
            if (!ready(ls, 50000)) continue;
            const sock_t c = accept(ls, nullptr, nullptr);
            if (c == kBadSock) continue;
            connections++;
            sockSendAll(c, hdr, sizeof hdr);
            std::vector<unsigned char> in;
            while (run) {
                if (ready(c, 1000)) {
                    unsigned char b[256];
                    const long long k = sockRecv(c, b, sizeof b);
                    if (k <= 0) break;
                    in.insert(in.end(), b, b + k);
                    for (; in.size() >= 5; in.erase(in.begin(), in.begin() + 5)) {
                        std::lock_guard<std::mutex> lk(mu);
                        cmds.push_back({in[0], (uint32_t)in[1] << 24 | (uint32_t)in[2] << 16 | (uint32_t)in[3] << 8 | in[4]});
                    }
                }
                if (!sockSendAll(c, quiet.data(), quiet.size())) break;
            }
            sockClose(c);
        }
    }
    bool got(int cmd, uint32_t v) {
        for (int i = 0; i < 300; i++) {
            { std::lock_guard<std::mutex> lk(mu); for (const auto& c : cmds) if (c.first == cmd && c.second == v) return true; }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        return false;
    }
    int count(int cmd) { std::lock_guard<std::mutex> lk(mu); int n = 0; for (const auto& c : cmds) n += c.first == cmd; return n; }
};

static void testRadioSettings() {
    const std::filesystem::path dir = std::filesystem::temp_directory_path() / ("onair_srv_radio_" + std::to_string((long long)std::chrono::steady_clock::now().time_since_epoch().count()));
    const std::string cfgPath = (dir / "server.conf").string();
    FakeRtlTcp radio;
    CHECK(radio.start(), "the fake radio listens");
    const std::string name = "rtl_tcp 127.0.0.1:" + std::to_string(radio.port) + " (network)";
    ConfigFile cfg;
    cfg.set("net_radio", "rtltcp,127.0.0.1," + std::to_string(radio.port));
    cfg.set("device", name);
    cfg.set("mode", "adsb");
    cfg.set("radio.ppm", "7");           // for every radio
    cfg.set("radio.bias_tee", "1");
    ServerHost host(cfg);
    host.init();
    RemoteApiServer srv(host);
    RemoteApiConfig rc; rc.on = true; rc.port = 0;
    CHECK(srv.configure(rc), "the API starts: %s", srv.status().lastError.c_str());
    const int port = srv.config().port;
    const auto info = [&] { RadioInfo ri; const Resp r = request(port, "GET", "/api/v1/radio"); CHECK(r.status == 200 && parseRadioInfo(r.body, ri), "GET radio: %d %s", r.status, r.body.c_str()); return ri; };
    const auto post = [&](const char* body) { return request(port, "POST", "/api/v1/radio", body); };

    RadioInfo ri = info();
    CHECK(ri.device == name && ri.hasBiasTee && ri.biasTee && ri.values["ppm"] == "7" && knownRadioKey(ri.settings, "ds"), "the settings of the radio: %s ppm %s", ri.device.c_str(), ri.values["ppm"].c_str());
    Resp r = request(port, "POST", "/api/v1/start", "{}");
    CHECK(r.status == 200, "start: %d %s", r.status, r.body.c_str());
    CHECK(radio.got(0x05, 7) && radio.got(0x0e, 1), "the saved correction and antenna power reach the radio");

    r = post("{\"key\":\"ppm\",\"value\":-3}");
    CHECK(r.status == 200 && radio.got(0x05, (uint32_t)-3), "a new correction reaches the running radio: %d %s", r.status, r.body.c_str());
    r = post("{\"bias_tee\":false,\"ds\":\"off\"}");
    CHECK(r.status == 200 && radio.got(0x0e, 0), "two at once: %d %s", r.status, r.body.c_str());
    CHECK(radio.connections == 1, "none of them restarts the radio: %d connections", radio.connections.load());
    const int before = radio.count(0x05);
    r = post("{\"ppm\":-3}");
    CHECK(r.status == 200 && radio.count(0x05) == before && radio.count(0x01) >= 1, "the same value again does nothing");
    r = post("{\"ppm\":4,\"ds\":\"sideways\"}");
    CHECK(r.status == 400 && info().values["ppm"] == "-3", "one bad value: nothing changes: %d", r.status);
    CHECK(post("{\"nothing\":1}").status == 400 && post("{}").status == 400 && post("{\"key\":\"ppm\"}").status == 400, "unknown and incomplete requests are refused");
    r = post("{\"decim\":2}");         // the radio runs at another rate: a restart
    CHECK(r.status == 200 && host.engine().running() && radio.connections == 2, "decimation restarts the radio: %d %s, %d connections", r.status, r.body.c_str(), radio.connections.load());

    host.supervise(cfgPath);
    ConfigFile saved;
    CHECK(saved.load(cfgPath) && saved.get("radio@" + name + ".ppm") == "-3" && saved.get("radio.ppm") == "7" && saved.get("radio@" + name + ".bias_tee") == "0", "saved for this radio: %s", saved.get("radio@" + name + ".ppm").c_str());

    // another radio from the list, without a stop in between
    int test = -1;
    for (const auto& d : info().devices) if (d.second.find("Test signal") != std::string::npos) test = d.first;
    r = request(port, "POST", "/api/v1/start", "{\"device\":" + std::to_string(test) + "}");
    ri = info();
    CHECK(test >= 0 && r.status == 200 && host.engine().running() && ri.deviceIndex == test && ri.settings.empty(), "the server changes to the test signal: %d %s", r.status, r.body.c_str());
    CHECK(post("{\"ppm\":1}").status == 400, "the test signal has no settings");
    srv.configure(RemoteApiConfig());
    host.shutdown();
    std::filesystem::remove_all(dir);
}

static void testAutostartAndSupervision() {
    ConfigFile cfg;
    cfg.set("device", "test");
    cfg.set("mode", "fm");
    cfg.set("autostart", "1");
    ServerHost host(cfg);
    host.init();
    CHECK(host.wantRun() && !host.engine().running(), "autostart: wanted, not yet running");
    host.supervise("");
    CHECK(host.engine().running(), "supervise starts a wanted receiver");
    host.engine().stop();   // as if the radio had been unplugged
    CHECK(!host.engine().running(), "stopped from outside");
    host.supervise("");   // inside the 10 s retry window: nothing yet
    CHECK(!host.engine().running(), "no retry before 10 s have passed");
    host.shutdown();
    CHECK(host.wantRun(), "shutdown keeps what is wanted (so the next start brings it back)");
}

// A HackRF's gain from the browser: the amp only with amp=1 in the settings file
static void testHackrfAmp() {
    DeviceInfo d; d.kind = DeviceInfo::HackRF;
    GainSetting g = hackrfGain(d, 70, false);
    CHECK(!g.amp && g.lna + g.vga == 70, "70 dB without the amp: amp %d lna %d vga %d", g.amp, g.lna, g.vga);
    g = hackrfGain(d, 110, false);
    CHECK(!g.amp && g.lna + g.vga == 102, "110 dB without the amp stops at 102: amp %d lna %d vga %d", g.amp, g.lna, g.vga);
    g = hackrfGain(d, 110, true);
    CHECK(g.amp && g.lna + g.vga + 14 == 110, "110 dB with the amp: amp %d lna %d vga %d", g.amp, g.lna, g.vga);
}

// ---------------------------------------------------------------- voice codec plug-ins (no notice dialog on the server)
static void setEnv(const char* k, const std::string& v) {
#ifdef _WIN32
    _putenv_s(k, v.c_str());
#else
    setenv(k, v.c_str(), 1);
#endif
}

// TETRA speech to the browser: a capture's frames come at once and wait for its end (TETRA); TETRA DMO's come at the pace of the air and no capture
// ends, so the hold is let go after a second; speech from before anybody listened is not played to a listener who comes later.
namespace {
class ToneCodec final : public dect2::codec::SpeechCodec {
public:
    int sampleRate() const override { return 8000; }
    std::vector<int16_t> decode(const std::vector<uint8_t>&) override { return std::vector<int16_t>(240, (int16_t)8000); }   // 30 ms
};
struct PlayoutCount { size_t bytes = 0, loud = 0; };
// reads the listener every 20 ms for ms milliseconds; feed (when set) is called every 60 ms, as one TETRA burst each
PlayoutCount listenFor(ServerHost& host, int id, int ms, const std::function<void()>& feed) {
    PlayoutCount c;
    const auto t0 = std::chrono::steady_clock::now();
    auto next = t0;
    while (std::chrono::steady_clock::now() - t0 < std::chrono::milliseconds(ms)) {
        if (feed && std::chrono::steady_clock::now() >= next) { feed(); next += std::chrono::milliseconds(60); }
        std::string pcm;
        host.audioRead(id, pcm);
        c.bytes += pcm.size();
        for (size_t i = 0; i + 1 < pcm.size(); i += 2) if (std::abs((int16_t)((uint8_t)pcm[i] | ((uint8_t)pcm[i + 1] << 8))) > 1000) c.loud++;
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return c;
}
} // namespace

// DAB / DAB+: the stations and the choice of one over /api/v1/x/dab (what the desktop app as a client uses), and its own sound source
static void testDabStations() {
    ConfigFile cfg;
    cfg.set("device", "test");
    cfg.set("mode", "dab");
    cfg.set("autostart", "1");
    ServerHost host(cfg);
    host.init();
    host.supervise("");
    CHECK(host.engine().running() && host.audioSource() == "dab", "DAB runs with the station's sound for the listeners: %s", host.audioSource().c_str());
    std::string out, err;
    DabEnsemble e;
    int sel = 99;
    CHECK(host.handleExtra("GET", "/api/v1/x/dab", {}, out) == 200 && dabStationsParse(out, e, sel) && sel == -1, "the stations are listed, none plays: %s", out.c_str());
    std::map<std::string, JsonVal> b;
    b["sub"].kind = JsonVal::Num; b["sub"].num = 5;
    CHECK(host.handleExtra("POST", "/api/v1/x/dab", b, out) == 200 && dabStationsParse(out, e, sel) && sel == 5 && host.engine().dabSelected() == 5, "a sub-channel is chosen: %s", out.c_str());
    b["sub"].num = 64;
    CHECK(host.handleExtra("POST", "/api/v1/x/dab", b, out) == 400 && host.engine().dabSelected() == 5, "no such sub-channel: %s", out.c_str());
    b["sub"].num = 1.5;
    CHECK(host.handleExtra("POST", "/api/v1/x/dab", b, out) == 400, "whole numbers only");
    CHECK(host.handleExtra("POST", "/api/v1/x/dab", {}, out) == 400, "sub is needed");
    CHECK(host.setFrequencyHz(227.36e6, err) && host.engine().dabSelected() == -1, "another ensemble: the station of the last one is let go");
    b["sub"].num = 5;
    CHECK(host.handleExtra("POST", "/api/v1/x/dab", b, out) == 200 && host.engine().dabSelected() == 5, "chosen again");
    b["sub"].num = -1;
    CHECK(host.handleExtra("POST", "/api/v1/x/dab", b, out) == 200 && host.engine().dabSelected() == -1, "and stopped");
    CHECK(host.setMode(7, "", err) && host.audioSource() == "fm", "FM: %s", err.c_str());
    b["sub"].num = 5;
    CHECK(host.handleExtra("POST", "/api/v1/x/dab", b, out) == 400 && out.find("DAB") != std::string::npos, "not in another mode: %s", out.c_str());
    CHECK(host.handleExtra("GET", "/api/v1/x/dab", {}, out) == 200 && dabStationsParse(out, e, sel) && !e.valid && sel == -1, "and no stations there");
    host.shutdown();
}

static void testTetraPlayout() {
    ConfigFile cfg;
    cfg.set("device", "test");
    cfg.set("mode", "tetradmo");
    cfg.set("autostart", "1");
    ServerHost host(cfg);
    host.init();
    host.supervise("");
    CHECK(host.engine().running() && host.audioSource() == "voice", "TETRA DMO runs with its speech for the browser: %s", host.audioSource().c_str());
    dect2::tetra::TetraVoiceSink& sink = host.tetraVoice();
    sink.setFrameDecoder([](const uint8_t*, size_t) { return std::vector<uint8_t>(2 * 137, 0); });   // a TCH/S burst: two frames
    sink.setCodec(std::make_unique<ToneCodec>());
    const uint8_t bits[432] = {};
    const auto burst = [&sink, &bits] { sink.onCodedFrame(bits, sizeof bits); };

    for (int i = 0; i < 40; i++) burst();   // nobody listens
    const int id = host.audioOpen(16000);
    CHECK(id > 0, "a listener opens");
    PlayoutCount c = listenFor(host, id, 300, nullptr);
    CHECK(c.loud == 0, "speech from before the listener came is not played: %zu loud samples", c.loud);

    // TETRA: a capture decoded at once, held for its end, then played at the pace of the air behind its lead
    for (int i = 0; i < 17; i++) burst();   // about 1 s of speech
    sink.onCaptureEnd();
    c = listenFor(host, id, 3500, nullptr);
    CHECK(c.loud > 14000 && c.loud < 18000, "a capture's speech reaches the listener once: %zu loud samples at 16 kHz", c.loud);

    // TETRA DMO: a burst every 60 ms and never a capture end; the hold is let go after a second and the speech goes out
    c = listenFor(host, id, 4500, burst);
    CHECK(c.loud > 8000, "TETRA DMO speech reaches the listener without a capture end: %zu loud samples", c.loud);
    host.audioClose(id);
    host.shutdown();
}

// fakeDir: the folder of the fake plug-ins built for the codec guard test (CMake passes it); without it only the refusals are checked
static void testCodecs(const char* fakeDir) {
    namespace fs = std::filesystem;
    const fs::path dir = fs::temp_directory_path() / ("onair_srv_codecs_" + std::to_string((long long)std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directories(dir / "codecs");
    setEnv("DECT2_DATA_DIR", dir.string());   // the user's own codecs folder is not looked at
    setEnv("ONAIR_CODEC_DIR", (dir / "codecs").string());
    std::error_code ec;
    const fs::path tetraFile = dir / "codecs" / dect2::codec::speechCodecFileName("tetra");
    bool real = false;
    if (fakeDir) real = fs::copy_file(fs::path(fakeDir) / dect2::codec::speechCodecFileName("fakeok"), tetraFile, ec);
    if (!real) { std::ofstream(tetraFile, std::ios::binary) << "not a library"; }

    ConfigFile cfg;
    cfg.set("device", "test");
    ServerHost host(cfg);
    host.init();   // looks for the plug-ins once
    std::string j = host.codecsJson();
    CHECK(j.find("\"notice\":\"") != std::string::npos && j.find("does not include") != std::string::npos, "the notice text is given to the browser app");
    CHECK(j.find("\"id\":\"tetra\"") != std::string::npos && j.find("\"id\":\"ysf\"") != std::string::npos, "every patented codec is listed");
    CHECK(!dect2::codec::pluginLoaded("tetra") && j.find("\"accepted\":false,\"loaded\":false,\"status\":\"notice\"") != std::string::npos,
          "an installed plug-in is not loaded before its notice is accepted: %s", j.c_str());
    std::string err;
    CHECK(!host.acceptCodecNotice("nonsense", err) && !err.empty(), "an unknown codec id is refused");
    CHECK(!host.acceptCodecNotice("", err), "an empty codec id is refused");
    CHECK(host.acceptCodecNotice("tetra", err), "the notice is accepted: %s", err.c_str());
    CHECK(cfg.flag("codec_notice_tetra", false) && !cfg.flag("codec_notice_ysf", false), "only that codec's key is stored, under the app's name");
    j = host.codecsJson();
    if (real) CHECK(dect2::codec::pluginLoaded("tetra") && j.find("\"accepted\":true,\"loaded\":true,\"status\":\"ready\"") != std::string::npos, "the plug-in is in use at once: %s", j.c_str());
    else CHECK(!dect2::codec::pluginLoaded("tetra") && j.find("\"status\":\"failed\"") != std::string::npos, "a file that is no library is reported as failed: %s", j.c_str());
    host.shutdown();
    dect2::codec::setPluginFactory("tetra", dect2::codec::DecoderFactory());
    fs::remove_all(dir, ec);
}

// Scheduled jobs on the server (server_jobs.h): saved over the API, run with no client, recorded, put back, kept across a restart
static void testJobs() {
    namespace fs = std::filesystem;
    namespace sd = dect2::sched;
    const fs::path dir = fs::temp_directory_path() / ("onair_srv_jobs_" + std::to_string((long long)std::chrono::steady_clock::now().time_since_epoch().count()));
    std::error_code ec;
    fs::create_directories(dir, ec);
    const std::string cfgPath = (dir / "server.conf").string();
    auto body = [](const std::string& k, const std::string& v) { std::map<std::string, JsonVal> m; JsonVal x; x.kind = JsonVal::Str; x.str = v; m[k] = x; return m; };
    sd::Job j;
    j.id = "j1"; j.name = "Test job";
    j.when.kind = sd::Schedule::Once; j.when.at = (int64_t)std::time(nullptr) + 3600;
    j.durationSec = 60;
    j.action.freqHz = 101e6; j.action.mode = "fm";
    j.action.recordAudio = true; j.action.recordLog = true;
    {
        ConfigFile cfg;
        cfg.set("device", "test");
        cfg.set("mode", "fm");
        cfg.set("rec_dir", (dir / "rec").string());
        ServerHost host(cfg);
        host.init();
        std::string out;
        CHECK(host.handleExtra("POST", "/api/v1/x/jobs/save", body("job", sd::toJson({j}, sd::Settings())), out) == 503, "jobs wait for the first tick: %s", out.c_str());
        host.supervise(cfgPath);
        CHECK(host.handleExtra("POST", "/api/v1/x/jobs/save", body("job", sd::toJson({j}, sd::Settings())), out) == 200, "a job is saved: %s", out.c_str());
        sd::Job p = j; p.id = "p"; p.when.kind = sd::Schedule::Pass; p.when.satellite = "ISS";
        CHECK(host.handleExtra("POST", "/api/v1/x/jobs/save", body("job", sd::toJson({p}, sd::Settings())), out) == 400 && out.find("pass") != std::string::npos, "pass jobs are refused: %s", out.c_str());
        CHECK(host.handleExtra("POST", "/api/v1/x/jobs/save", body("job", "{"), out) == 400, "broken JSON is refused");
        CHECK(host.handleExtra("GET", "/api/v1/x/jobs/save", {}, out) == 405, "POST only");
        std::string js = host.schedulerJson();
        std::vector<sd::Job> back;
        sd::Settings st;
        std::string err;
        CHECK(sd::fromJson(js, back, st, err) && back.size() == 1 && back[0].name == "Test job" && back[0].action.freqHz == 101e6, "the list reads back: %s %s", err.c_str(), js.c_str());
        CHECK(js.find("\"upcoming\":[{\"id\":\"j1\"") != std::string::npos, "the run is planned: %s", js.c_str());
        CHECK(fs::exists(dir / "jobs.json"), "the jobs are stored beside the settings file");
        double f0 = 0, g0 = 0;
        bool run0 = true;
        host.radioState(f0, g0, run0);
        CHECK(!run0, "the receiver is off before the job");
        // run it now: it tunes, starts the receiver, records sound and the decoded results
        CHECK(host.handleExtra("POST", "/api/v1/x/jobs/run", body("id", "j1"), out) == 200, "run now: %s", out.c_str());
        double f = 0, g = 0;
        bool running = false;
        host.radioState(f, g, running);
        CHECK(running && f == 101e6, "the job tuned and started the radio: %.0f %d", f, (int)running);
        CHECK(host.schedulerJson().find("\"active\":\"j1\"") != std::string::npos, "the job is shown running");
        for (int i = 0; i < 15; i++) { std::this_thread::sleep_for(std::chrono::milliseconds(100)); host.supervise(cfgPath); }
        CHECK(host.handleExtra("POST", "/api/v1/x/jobs/stop", {}, out) == 200, "stop");
        host.radioState(f, g, running);
        CHECK(!running && f == f0, "the radio is put back: off, %.0f", f);
        js = host.schedulerJson();
        std::vector<sd::RunRecord> h;
        CHECK(sd::historyFromJson(js, h, err) && h.size() == 1 && h[0].result == sd::Result::Stopped, "the run is in the history: %s", js.c_str());
        std::string wav, results;
        if (!h.empty()) for (const sd::FileResult& fr : h[0].files) { if (fr.kind == "audio") wav = fr.path; if (fr.kind == "results") results = fr.path; }
        CHECK(!wav.empty() && fs::file_size(fs::path(wav), ec) >= 44 && fs::path(wav).parent_path() == dir / "rec", "a WAV in the recordings folder: %s", wav.c_str());
        {
            std::ifstream w(wav, std::ios::binary);
            char hd[4] = {};
            w.read(hd, 4);
            CHECK(memcmp(hd, "RIFF", 4) == 0, "the WAV has its header");
        }
        CHECK(!results.empty() && fs::exists(results), "the decoded results file: %s", results.c_str());
        const int rc = host.handleExtra("POST", "/api/v1/x/jobs/result", body("file", results), out);
        CHECK(rc == 200 ? out.find("\"panel\":{") != std::string::npos : (rc == 404 && out.find("nothing was decoded") != std::string::npos), "the run's results: %d %.200s", rc, out.c_str());
        CHECK(host.handleExtra("POST", "/api/v1/x/jobs/result", body("file", cfgPath), out) == 404, "no other file is read");
        CHECK(host.handleExtra("POST", "/api/v1/x/jobs/enable", body("id", "nope"), out) == 404, "an unknown job");
        host.shutdown();
    }
    {   // a restart reads the jobs and the history back
        ConfigFile cfg;
        cfg.set("device", "test");
        cfg.set("rec_dir", (dir / "rec").string());
        ServerHost host(cfg);
        host.init();
        host.supervise(cfgPath);
        const std::string js = host.schedulerJson();
        std::vector<sd::RunRecord> hist;
        std::string herr;
        CHECK(js.find("\"Test job\"") != std::string::npos && sd::historyFromJson(js, hist, herr) && hist.size() == 1, "jobs and history survive a restart: %s %.300s", herr.c_str(), js.c_str());
        std::string out;
        CHECK(host.handleExtra("POST", "/api/v1/x/jobs/delete", body("id", "j1"), out) == 200, "delete");
        CHECK(host.handleExtra("POST", "/api/v1/x/jobs/delete", body("id", "j1"), out) == 404, "deleted once");
        host.shutdown();
    }
    fs::remove_all(dir, ec);
}

int main(int argc, char** argv) {
    testConfig();
    testHackrfAmp();
    testHost();
    testRadioSettings();
    testAutostartAndSupervision();
    testJobs();
    testDabStations();
    testTetraPlayout();
    testCodecs(argc > 1 ? argv[1] : nullptr);   // last: it changes the codec folders of this process
    return testSummary("server_host");
}
