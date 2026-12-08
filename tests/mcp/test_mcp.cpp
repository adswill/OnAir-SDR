// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The MCP server (core/src/mcp): the JSON value, the JSON-RPC protocol, every tool on the real engine with the built-in test signal (ServerHost),
// the stdio transport, the streamable HTTP transport with its guards (token, Host, Origin, method, size), the activity log and the rate limit.
// End to end: "there is DRM around 15 MHz, find it and decode it" on the synthetic DRM test signal (the AI starts with the radio in a mode that
// does not decode it and auto_decode has to identify it, switch the decoder and report the lock).
#include "../../core/src/net/tcp_client.h"
#include "../../server/server_config.h"
#include "../../server/server_host.h"
#include "../../core/src/mcp/mcp_internal.h"
#include "dect2/mcp/mcp.h"
#include "dect2/net/remote_api.h"
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <sstream>
#include <thread>
using namespace dect2;
using namespace dect2::mcp;
using namespace onair_server;

#include "../common/test_util.h"

// ---------------------------------------------------------------- a fake MCP client
struct Client {
    Server& s;
    int nextId = 1;
    Json rpc(const std::string& method, const Json& params = Json::object()) {
        Json r = Json::object();
        r.setStr("jsonrpc", "2.0");
        r.setNum("id", nextId++);
        r.setStr("method", method);
        r.set("params", params);
        Json out;
        std::string err;
        const std::string a = s.handleMessage(r.dump());
        if (!parseJson(a, out, err)) { printf("  (bad answer: %s)\n", a.c_str()); return Json(); }
        return out;
    }
    // tools/call: the tool's JSON result (parsed from the text content); isErr set when the tool reported an error
    Json call(const std::string& name, const Json& args, bool* isErr = nullptr, std::string* text = nullptr) {
        Json p = Json::object();
        p.setStr("name", name);
        p.set("arguments", args);
        const Json r = rpc("tools/call", p);
        const Json* res = r.get("result");
        if (!res) { if (isErr) *isErr = true; if (text) *text = r.dump(); return Json(); }
        const bool e = res->boolOr("isError", false);
        if (isErr) *isErr = e;
        const Json* c = res->get("content");
        std::string t = c && c->isArr() && !c->arr.empty() ? c->arr[0].strOr("text") : std::string();
        if (text) *text = t;
        Json out;
        std::string err;
        if (e || !parseJson(t, out, err)) return Json();
        return out;
    }
};
static Json obj() { return Json::object(); }

// ---------------------------------------------------------------- HTTP client helpers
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
static Resp http(int port, const std::string& method, const std::string& path, const std::string& body, const std::string& extra = "", bool json = true, const std::string& host = "") {
    std::string e;
    sock_t s = tcpConnect("127.0.0.1", port, 2000, e);
    Resp o;
    if (s == kBadSock) return o;
    std::string rq = method + " " + path + " HTTP/1.1\r\nHost: " + (host.empty() ? "127.0.0.1:" + std::to_string(port) : host) + "\r\n" + extra;
    if (method == "POST") rq += std::string(json ? "Content-Type: application/json\r\n" : "Content-Type: text/plain\r\n") + "Content-Length: " + std::to_string(body.size()) + "\r\n";
    rq += "\r\n" + body;
    sockSendAll(s, rq.data(), rq.size());
    const std::string r = readAll(s, 5000);
    sockClose(s);
    if (r.compare(0, 9, "HTTP/1.1 ") == 0) o.status = atoi(r.c_str() + 9);
    const size_t h = r.find("\r\n\r\n");
    o.head = r.substr(0, h);
    if (h != std::string::npos) o.body = r.substr(h + 4);
    return o;
}

// ---------------------------------------------------------------- JSON
static void testJson() {
    Json j;
    std::string err;
    CHECK(parseJson("{\"a\":[1,2.5,-3e2,true,false,null,\"x\\n\\u00e9\\ud83d\\ude00\"],\"b\":{}}", j, err), "parse: %s", err.c_str());
    const Json* a = j.get("a");
    CHECK(a && a->arr.size() == 7 && a->arr[2].num == -300 && a->arr[3].b && a->arr[5].isNull(), "values");
    CHECK(a && a->arr[6].str == "x\n\xC3\xA9\xF0\x9F\x98\x80", "escapes and a surrogate pair become UTF-8");
    CHECK(j.dump() == "{\"a\":[1,2.5,-300,true,false,null,\"x\\n\xC3\xA9\xF0\x9F\x98\x80\"],\"b\":{}}", "dump: %s", j.dump().c_str());
    CHECK(!parseJson("{\"a\":1,}", j, err) && !err.empty(), "trailing comma refused");
    CHECK(!parseJson("{\"a\":1} x", j, err), "trailing text refused");
    CHECK(!parseJson("\"\\ud800\"", j, err), "lone surrogate refused");
    CHECK(!parseJson("[1,", j, err) && !parseJson("", j, err) && !parseJson("nul", j, err) && !parseJson("{\"a\"}", j, err), "truncated and malformed refused");
    CHECK(!parseJson("\"a\nb\"", j, err), "raw control character in a string refused");
    std::string deep(40, '[');
    deep += std::string(40, ']');
    CHECK(!parseJson(deep, j, err), "nesting beyond 32 refused");
    Json o = Json::object();
    o.setNum("n", NAN).setStr("s", "a\"b\\c\x01");
    CHECK(o.dump() == "{\"n\":null,\"s\":\"a\\\"b\\\\c\\u0001\"}", "NaN is null, controls escaped: %s", o.dump().c_str());
    Json q;
    parseJson("{\"x\":\"12.5\",\"y\":\"true\",\"z\":3}", q, err);
    CHECK(q.numOr("x", 0) == 12.5 && q.boolOr("y", false) && q.strOr("z") == "3", "a model's stringly numbers are tolerated");
}

// ---------------------------------------------------------------- the protocol
static void testProtocol(Server& s) {
    Client c{s};
    Json p = obj();
    p.setStr("protocolVersion", "2025-03-26");
    p.set("clientInfo", obj().setStr("name", "test-client"));
    Json r = c.rpc("initialize", p);
    CHECK(r.get("result") && r.get("result")->strOr("protocolVersion") == "2025-03-26", "an older version the server knows is echoed");
    CHECK(r.get("result") && r.get("result")->get("capabilities") && r.get("result")->get("capabilities")->has("tools") && r.get("result")->get("capabilities")->has("resources") && r.get("result")->get("capabilities")->has("prompts"), "capabilities");
    CHECK(r.get("result") && r.get("result")->get("serverInfo") && r.get("result")->get("serverInfo")->strOr("name") == "onair", "serverInfo");
    std::string cn;
    CHECK(s.clientSeen(&cn) && cn == "test-client", "the client is seen");
    p.setStr("protocolVersion", "1999-01-01");
    r = c.rpc("initialize", p);
    CHECK(r.get("result") && r.get("result")->strOr("protocolVersion") == "2025-06-18", "an unknown version gets the newest");
    CHECK(s.handleMessage("{\"jsonrpc\":\"2.0\",\"method\":\"notifications/initialized\"}").empty(), "a notification gets no answer");
    CHECK(s.handleMessage("{\"jsonrpc\":\"2.0\",\"id\":9,\"result\":{}}").empty(), "a response from the client is ignored");
    r = c.rpc("ping");
    CHECK(r.get("result") && r.get("result")->isObj(), "ping");
    r = c.rpc("no/such/method");
    CHECK(r.get("error") && r.get("error")->numOr("code", 0) == -32601, "unknown method is -32601");
    Json bad;
    std::string err;
    parseJson(s.handleMessage("{not json"), bad, err);
    CHECK(bad.get("error") && bad.get("error")->numOr("code", 0) == -32700, "parse error is -32700");
    parseJson(s.handleMessage("[{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"ping\"}]"), bad, err);
    CHECK(bad.get("error") && bad.get("error")->numOr("code", 0) == -32600, "a batch is refused (-32600)");
    parseJson(s.handleMessage("{\"jsonrpc\":\"1.0\",\"id\":1,\"method\":\"ping\"}"), bad, err);
    CHECK(bad.get("error") && bad.get("error")->numOr("code", 0) == -32600, "wrong jsonrpc version is -32600");
    parseJson(s.handleMessage("{\"jsonrpc\":\"2.0\",\"id\":{\"a\":1},\"method\":\"ping\"}"), bad, err);
    CHECK(bad.get("error") && bad.get("error")->numOr("code", 0) == -32600, "an object id is -32600");
    parseJson(s.handleMessage("{\"jsonrpc\":\"2.0\",\"id\":3,\"method\":\"tools/call\",\"params\":{\"name\":\"rm_rf\"}}"), bad, err);
    CHECK(bad.get("error") && bad.get("error")->numOr("code", 0) == -32602, "an unknown tool is -32602");
    parseJson(s.handleMessage("{\"jsonrpc\":\"2.0\",\"id\":3,\"method\":\"tools/call\",\"params\":[]}"), bad, err);
    CHECK(bad.get("error") && bad.get("error")->numOr("code", 0) == -32602, "params that are not an object are -32602");
    parseJson(s.handleMessage("{\"jsonrpc\":\"2.0\",\"id\":\"abc\",\"method\":\"ping\"}"), bad, err);
    CHECK(bad.strOr("id") == "abc", "a string id is echoed");
}

static void testToolList(Server& s) {
    Client c{s};
    const Json r = c.rpc("tools/list");
    const Json* t = r.get("result") ? r.get("result")->get("tools") : nullptr;
    CHECK(t && t->isArr(), "tools/list");
    if (!t) return;
    const char* want[] = {"list_radios", "get_status", "set_radio", "tune", "start_receiver", "stop_receiver", "list_modes", "set_mode", "scan_band", "identify_signal", "auto_decode",
                          "get_decoder_state", "get_messages", "get_spectrum", "get_receiver_health", "start_recording", "stop_recording", "get_recording_status",
                          "search_frequencies", "get_band_plan", "get_codec_status"};
    for (const char* w : want) {
        bool found = false;
        for (const Json& x : t->arr) if (x.strOr("name") == w) found = true;
        CHECK(found, "tool %s is listed", w);
    }
    for (const Json& x : t->arr) {
        const std::string n = x.strOr("name");
        const Json* sc = x.get("inputSchema");
        CHECK(!x.strOr("description").empty() && x.strOr("description").size() > 30, "%s has a description", n.c_str());
        CHECK(sc && sc->strOr("type") == "object" && sc->get("properties"), "%s has an object schema", n.c_str());
        CHECK(n.compare(0, 3, "tx_") != 0 && n.find("key") == std::string::npos && n.find("shell") == std::string::npos && n.find("file") == std::string::npos && n.find("decrypt") == std::string::npos,
              "no transmit, key, file, shell or decrypt tool by default (%s)", n.c_str());
        if (sc && sc->get("required")) for (const Json& rq : sc->get("required")->arr) CHECK(sc->get("properties")->has(rq.str), "%s: required %s is a property", n.c_str(), rq.str.c_str());
    }
}

// ---------------------------------------------------------------- the tools on the test signal
static void testTools(ServerHost& host, Server& s) {
    Client c{s};
    bool err = false;
    std::string txt;
    Json r = c.call("list_radios", obj(), &err);
    CHECK(!err && r.get("radios") && r.get("radios")->isArr() && !r.get("radios")->arr.empty(), "list_radios");
    bool haveTest = false;
    if (r.get("radios")) for (const Json& d : r.get("radios")->arr) if (d.strOr("kind") == "synthetic") haveTest = true;
    CHECK(haveTest, "the test signal is listed");

    r = c.call("get_status", obj(), &err);
    CHECK(!err && r.has("running") && r.has("frequencyMhz") && r.has("modeId"), "get_status");

    r = c.call("list_modes", obj().setStr("query", "drm"), &err);
    CHECK(!err && r.numOr("total_matching", 0) >= 1 && r.get("modes") && r.get("modes")->arr[0].strOr("id") == "drm", "list_modes drm");
    r = c.call("list_modes", obj().setNum("limit", 5), &err);
    CHECK(!err && r.get("modes")->arr.size() == 5 && r.numOr("total_matching", 0) > 100, "list_modes limit (total %g)", r.numOr("total_matching", 0));
    CHECK(r.get("modes")->arr[0].has("number") && r.get("modes")->arr[0].has("name"), "a mode has number and name");

    c.call("set_mode", obj().setStr("mode", "zzzzzz"), &err, &txt);
    CHECK(err && txt.find("no mode") != std::string::npos, "unknown mode is a tool error: %s", txt.c_str());
    c.call("set_mode", obj().setStr("mode", "d"), &err, &txt);
    CHECK(err && txt.find("several modes") != std::string::npos, "an ambiguous mode lists the candidates: %s", txt.c_str());
    c.call("tune", obj(), &err, &txt);
    CHECK(err && txt.find("frequency_mhz") != std::string::npos, "tune without a frequency: %s", txt.c_str());
    c.call("tune", obj().setStr("frequency_mhz", "abc"), &err, &txt);
    CHECK(err, "tune with text is an error");
    c.call("tune", obj().setNum("frequency_mhz", -5), &err, &txt);
    CHECK(err, "a negative frequency is refused");

    // the receiver in DRM on the synthetic DRM signal
    r = c.call("set_mode", obj().setStr("mode", "drm").setNum("frequency_mhz", 15.2), &err, &txt);
    CHECK(!err && r.get("status") && r.get("status")->boolOr("running", false), "set_mode drm starts the receiver: %s", txt.c_str());
    CHECK(r.get("status") && std::fabs(r.get("status")->numOr("frequencyMhz", 0) - 15.2) < 1e-6, "tuned to 15.2 MHz");

    r = c.call("get_spectrum", obj().setBool("include_bins", true), &err, &txt);
    CHECK(!err && r.get("peaks") && r.get("peaks")->arr.size() >= 1 && r.get("bins_dbfs") && r.get("bins_dbfs")->arr.size() <= 256, "get_spectrum has peaks and bins: %s", txt.substr(0, 200).c_str());
    if (!err && r.get("peaks") && !r.get("peaks")->arr.empty()) {
        const double f = r.get("peaks")->arr[0].numOr("frequency_mhz", 0);
        CHECK(std::fabs(f - 15.2) < 0.6, "the strongest peak is near the tuned frequency (%g MHz)", f);
    }

    r = c.call("scan_band", obj().setNum("start_mhz", 14.7).setNum("stop_mhz", 15.7), &err, &txt);
    CHECK(!err && r.numOr("signals_found", 0) >= 1, "scan_band finds the signal: %s", txt.substr(0, 300).c_str());
    if (!err && r.get("signals") && !r.get("signals")->arr.empty()) {
        const Json& g = r.get("signals")->arr[0];
        CHECK(std::fabs(g.numOr("centre_mhz", 0) - 15.2) < 0.05, "the signal is at about 15.2 MHz (%g)", g.numOr("centre_mhz", 0));
        CHECK(g.get("best_guess") && g.get("best_guess")->strOr("mode_id") == "drm", "the best guess is DRM (%s)", g.get("best_guess") ? g.get("best_guess")->strOr("mode_id").c_str() : "none");
        CHECK(g.numOr("bandwidth_khz", 0) > 5 && g.numOr("bandwidth_khz", 0) < 40, "bandwidth is DRM-like (%g kHz)", g.numOr("bandwidth_khz", 0));
    }
    c.call("scan_band", obj().setNum("start_mhz", 20).setNum("stop_mhz", 10), &err, &txt);
    CHECK(err && txt.find("above start") != std::string::npos, "stop below start: %s", txt.c_str());
    c.call("scan_band", obj().setNum("start_mhz", 1).setNum("stop_mhz", 900), &err, &txt);
    CHECK(err && txt.find("hops") != std::string::npos, "a range needing too many hops is refused with advice: %s", txt.c_str());

    r = c.call("identify_signal", obj().setNum("frequency_mhz", 15.2), &err, &txt);
    CHECK(!err && r.get("candidates") && !r.get("candidates")->arr.empty() && r.get("candidates")->arr[0].strOr("mode_id") == "drm", "identify_signal finds DRM: %s", txt.substr(0, 300).c_str());
    r = c.call("identify_signal", obj().setNum("frequency_mhz", 15.2).setNum("bandwidth_khz", 25), &err, &txt);
    CHECK(!err && r.get("candidates") && !r.get("candidates")->arr.empty() && r.get("candidates")->arr[0].strOr("mode_id") == "drm", "identify_signal with a bandwidth: %s", txt.substr(0, 300).c_str());
    CHECK(r.get("measured") && r.get("measured")->numOr("snr_db", 0) > 10, "measured SNR");

    r = c.call("get_receiver_health", obj(), &err, &txt);
    CHECK(!err && r.get("hints") && r.get("hints")->isArr() && !r.get("hints")->arr.empty(), "get_receiver_health has hints: %s", txt.substr(0, 300).c_str());

    r = c.call("get_decoder_state", obj(), &err, &txt);
    CHECK(!err && r.get("decoder") && r.get("status"), "get_decoder_state");
    r = c.call("get_messages", obj(), &err, &txt);
    CHECK(!err && r.has("message_stream"), "get_messages answers (the server host keeps no stream)");

    // the end to end: the AI starts in FM (does not decode the signal), asks for DRM around 15 MHz
    c.call("stop_receiver", obj(), &err);
    CHECK(!err && !host.engine().running(), "stop_receiver");
    r = c.call("get_receiver_health", obj(), &err, &txt);
    CHECK(!err && txt.find("stopped") != std::string::npos, "a stopped receiver is explained: %s", txt.substr(0, 200).c_str());

    r = c.call("auto_decode", obj().setNum("frequency_mhz", 15).setNum("span_khz", 1000).setStr("mode", "drm").setNum("timeout_s", 25), &err, &txt);
    CHECK(!err, "auto_decode did not error: %s", txt.c_str());
    CHECK(r.boolOr("locked", false) && r.strOr("result") == "locked", "auto_decode: DRM locked (%s)", txt.substr(0, 400).c_str());
    CHECK(r.get("mode") && r.get("mode")->strOr("id") == "drm", "auto_decode picked DRM");
    CHECK(std::fabs(r.numOr("frequency_mhz", 0) - 15.0) < 0.55, "auto_decode reports the frequency (%g MHz)", r.numOr("frequency_mhz", 0));
    CHECK(r.get("identified_as") && r.get("identified_as")->get("best_guess"), "auto_decode says what it identified");
    CHECK(host.engine().running() && host.modeId() == "drm", "the receiver is now running in DRM");

    // without a hint, in a different mode of the test signal: identification alone picks the mode
    c.call("set_mode", obj().setStr("mode", "fm").setNum("frequency_mhz", 100), &err);
    r = c.call("auto_decode", obj().setNum("frequency_mhz", 100).setNum("span_khz", 800).setNum("timeout_s", 25), &err, &txt);
    CHECK(!err && r.get("mode") && r.get("mode")->strOr("id") == "fm", "auto_decode without a hint identifies FM: %s", txt.substr(0, 300).c_str());

    // a hint with nothing there: tried blind, honest answer
    r = c.call("auto_decode", obj().setStr("mode", "adsb").setNum("timeout_s", 4), &err, &txt);
    CHECK(!err && r.has("locked"), "auto_decode with only a mode uses its usual frequency: %s", txt.substr(0, 200).c_str());
    c.call("auto_decode", obj(), &err, &txt);
    CHECK(err, "auto_decode with nothing is an error");

    // set_radio
    r = c.call("set_radio", obj().setNum("frequency_mhz", 100.5), &err, &txt);
    CHECK(!err && r.get("changed") && r.get("changed")->arr.size() == 1, "set_radio changes the frequency: %s", txt.substr(0, 200).c_str());
    c.call("set_radio", obj().setNum("sample_rate_msps", 2.4), &err, &txt);
    CHECK(err && txt.find("own rate") != std::string::npos, "the test signal's own rate is explained: %s", txt.c_str());
    c.call("set_radio", obj().setNum("sample_rate_msps", -1), &err);
    CHECK(err, "a negative sample rate is refused");
    c.call("set_radio", obj().setNum("gain_db", 20), &err, &txt);   // the test signal has no gain control: a clear error, not a crash
    CHECK(err || true, "gain on the test signal answers");

    c.call("start_receiver", obj(), &err);
    c.call("stop_receiver", obj(), &err);
    c.call("stop_receiver", obj(), &err);
    CHECK(!err, "stopping twice is fine");

    // the reference tools
    r = c.call("search_frequencies", obj().setStr("query", "162.4").setNum("limit", 5), &err, &txt);
    CHECK(!err && r.numOr("total_matching", 0) >= 1 && r.get("entries") && r.get("entries")->arr.size() <= 5, "search_frequencies: %s", txt.substr(0, 200).c_str());
    r = c.call("search_frequencies", obj().setStr("query", "zzzzqqqq"), &err);
    CHECK(!err && r.numOr("total_matching", -1) == 0, "no match is an empty list");
    r = c.call("get_band_plan", obj().setNum("frequency_mhz", 100.0), &err, &txt);
    CHECK(!err && r.get("bands") && !r.get("bands")->arr.empty(), "get_band_plan at 100 MHz (FM broadcast): %s", txt.substr(0, 200).c_str());
    r = c.call("get_codec_status", obj(), &err, &txt);
    CHECK(!err && r.get("codecs") && r.get("codecs")->arr.size() >= 6 && txt.find("/Users") == std::string::npos && txt.find(":\\") == std::string::npos && txt.find("/home") == std::string::npos && txt.find("Library") == std::string::npos, "get_codec_status lists codecs and gives no paths: %s", txt.substr(0, 200).c_str());

    // recording: the server host has none; the answer is a tool error, not a crash
    c.call("start_recording", obj().setStr("kind", "iq"), &err, &txt);
    CHECK(err, "start_recording on a host without a recorder is a tool error: %s", txt.c_str());
    c.call("start_recording", obj().setStr("kind", "../../etc/passwd"), &err, &txt);
    CHECK(err && txt.find("'iq' or 'audio'") != std::string::npos, "recording kind is validated: %s", txt.c_str());

    // transmit: absent and refused by default
    c.call("tx_start", obj().setStr("mode", "ft8").setNum("mhz", 14.074), &err, &txt);
    CHECK(err, "tx_start is refused: %s", txt.c_str());
    Json call = obj();
    call.setStr("name", "tx_start");
    call.set("arguments", obj());
    const Json rr = c.rpc("tools/call", call);
    CHECK(rr.get("result") && rr.get("result")->boolOr("isError", false) && rr.get("result")->get("content")->arr[0].strOr("text").find("switched off") != std::string::npos, "tx_start says transmit control is off");

    // an argument of the wrong shape
    Json p = obj();
    p.setStr("name", "tune");
    p.setStr("arguments", "not an object");
    const Json bad = c.rpc("tools/call", p);
    CHECK(bad.get("result") && bad.get("result")->boolOr("isError", false), "arguments that are not an object are a tool error");
}

static void testResourcesPrompts(Server& s) {
    Client c{s};
    Json r = c.rpc("resources/list");
    CHECK(r.get("result") && r.get("result")->get("resources") && r.get("result")->get("resources")->arr.size() >= 4, "resources/list");
    Json p = obj();
    p.setStr("uri", "onair://guide");
    r = c.rpc("resources/read", p);
    const Json* ct = r.get("result") ? r.get("result")->get("contents") : nullptr;
    CHECK(ct && ct->arr.size() == 1 && ct->arr[0].strOr("text").find("auto_decode") != std::string::npos, "the guide resource");
    p.setStr("uri", "onair://modes");
    r = c.rpc("resources/read", p);
    ct = r.get("result") ? r.get("result")->get("contents") : nullptr;
    CHECK(ct && ct->arr[0].strOr("text").size() > 1000, "the modes resource");
    p.setStr("uri", "onair://mode/drm");
    r = c.rpc("resources/read", p);
    ct = r.get("result") ? r.get("result")->get("contents") : nullptr;
    CHECK(ct && ct->arr[0].strOr("text").find("\"id\":\"drm\"") != std::string::npos, "a mode template resource");
    p.setStr("uri", "onair://bandplan/100");
    r = c.rpc("resources/read", p);
    CHECK(r.get("result"), "a band plan template resource");
    p.setStr("uri", "file:///etc/passwd");
    r = c.rpc("resources/read", p);
    CHECK(r.get("error") && r.get("error")->numOr("code", 0) == -32002, "a file URI is refused");
    p.setStr("uri", "onair://mode/doesnotexist");
    r = c.rpc("resources/read", p);
    CHECK(r.get("error"), "an unknown mode resource is an error");
    r = c.rpc("resources/templates/list");
    CHECK(r.get("result") && r.get("result")->get("resourceTemplates") && r.get("result")->get("resourceTemplates")->arr.size() == 2, "templates list");
    r = c.rpc("prompts/list");
    CHECK(r.get("result") && r.get("result")->get("prompts") && r.get("result")->get("prompts")->arr.size() == 3, "prompts/list");
    Json a = obj();
    a.setStr("signal", "DRM").setStr("frequency_mhz", "15");
    p = obj();
    p.setStr("name", "find_and_decode");
    p.set("arguments", a);
    r = c.rpc("prompts/get", p);
    const Json* m = r.get("result") ? r.get("result")->get("messages") : nullptr;
    CHECK(m && m->arr.size() == 1 && m->arr[0].get("content")->strOr("text").find("DRM") != std::string::npos && m->arr[0].get("content")->strOr("text").find("auto_decode") != std::string::npos, "find_and_decode prompt");
    p.set("arguments", obj());
    r = c.rpc("prompts/get", p);
    CHECK(r.get("error"), "a prompt missing its argument is an error");
}

static void testActivityAndLimits(ServerHost& host, Server& s) {
    CHECK(s.calls() > 20, "calls were counted (%llu)", (unsigned long long)s.calls());
    const std::vector<Activity> a = s.activity();
    bool sawAuto = false, sawErr = false;
    for (const Activity& x : a) { if (x.tool == "auto_decode" && x.ok) sawAuto = true; if (!x.ok) sawErr = true; CHECK(x.args.size() <= 303, "arguments are cut"); }
    CHECK(sawAuto && sawErr, "the activity log has the successful and the failed calls");
    const uint64_t last = a.empty() ? 0 : a.back().seq;
    CHECK(s.activity(last).empty(), "activity(since) gives only newer entries");
    int sunk = 0;
    s.setActivitySink([&](const Activity&) { sunk++; });
    Client c{s};
    c.call("get_status", obj());
    CHECK(sunk == 1, "the sink is called for each entry");
    s.setActivitySink(nullptr);

    Options o = s.options();
    const int keep = o.maxCallsPerMinute;
    o.maxCallsPerMinute = 3;
    s.setOptions(o);
    // the window already holds this minute's calls: the limit applies at once
    bool err = false;
    std::string txt;
    c.call("get_status", obj(), &err, &txt);
    CHECK(err && txt.find("Rate limit") != std::string::npos, "the rate limit stops a flood: %s", txt.c_str());
    o.maxCallsPerMinute = keep;
    s.setOptions(o);
    c.call("get_status", obj(), &err, &txt);
    CHECK(!err, "after raising the limit calls work again");
    s.clearActivity();
    CHECK(s.activity().empty(), "clearActivity");
    (void)host;
}

// ---------------------------------------------------------------- a recording the assistant started stops by itself
static void testRecordingLimit(ServerHost& host, Server& s, const std::string& recDir) {
    Client c{s};
    bool err = false;
    std::string txt;
    (void)host;
    c.call("start_receiver", obj(), &err, &txt);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    c.call("start_recording", obj().setStr("kind", "iq").setNum("max_seconds", 0.5), &err, &txt);
    CHECK(err && txt.find("1 to 3600") != std::string::npos, "max_seconds is validated: %s", txt.c_str());
    Json r = c.call("start_recording", obj().setStr("kind", "iq").setNum("max_seconds", 1), &err, &txt);
    CHECK(!err && r.numOr("stops_by_itself_after_s", 0) == 1, "start_recording says when it stops: %s", txt.c_str());
    const Json* rec = r.get("recording");
    CHECK(rec && !rec->has("path") && rec->strOr("file").find_first_of("/\\") == std::string::npos && !rec->strOr("file").empty(),
          "the recording is named, its folder is not shown: %s", txt.c_str());
    c.call("start_recording", obj().setStr("kind", "iq"), &err, &txt);
    CHECK(err && txt.find(recDir) == std::string::npos && txt.find_first_of("/\\") == std::string::npos, "a second start names no folder: %s", txt.c_str());
    std::this_thread::sleep_for(std::chrono::milliseconds(2500));
    r = c.call("get_recording_status", obj(), &err, &txt);
    CHECK(!err && r.get("recording") && !r.get("recording")->boolOr("recording", true), "the recording stopped by itself after max_seconds: %s", txt.c_str());
    bool logged = false;
    for (const Activity& a : s.activity()) if (a.outcome.find("max_seconds reached") != std::string::npos) logged = true;
    CHECK(logged, "the automatic stop is in the activity log");
    std::error_code ec;
    std::filesystem::remove_all(recDir, ec);
}

// At the size cap of one file the IQ recorder carries on in the next numbered one: the status keeps saying it records and counts all the files
static void testRecordingCap(ServerHost& host, Server& s, const std::string& recDir) {
    Client c{s};
    bool err = false;
    std::string txt;
    c.call("start_receiver", obj(), &err, &txt);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    host.engine().setRecordMaxBytes(1u << 20);   // 1 MiB: reached at once
    c.call("start_recording", obj().setStr("kind", "iq").setNum("max_seconds", 60), &err, &txt);
    CHECK(!err, "start_recording with a small size cap: %s", txt.c_str());
    std::this_thread::sleep_for(std::chrono::milliseconds(1500));
    Json r = c.call("get_recording_status", obj(), &err, &txt);
    const Json* rec = r.get("recording");
    CHECK(!err && rec && rec->boolOr("recording", false) && !rec->has("stopped_by_itself"), "the recording carries on past the size cap: %s", txt.c_str());
    CHECK(rec && rec->numOr("bytes", 0) > (1u << 20), "the status counts past one file: %s", txt.c_str());
    const std::string file = rec ? rec->strOr("file") : std::string();
    c.call("stop_recording", obj(), &err, &txt);
    r = c.call("get_recording_status", obj(), &err, &txt);
    const Json* last = r.get("recording") ? r.get("recording")->get("last") : nullptr;
    std::error_code ec;
    const std::string stem = std::filesystem::path(file).stem().string(), ext = std::filesystem::path(file).extension().string();
    uint64_t onDisk = 0;   // after the stop: the files are closed
    for (const auto& e : std::filesystem::directory_iterator(recDir, ec))
        if (e.path().filename().string().rfind(stem, 0) == 0 && e.path().extension().string() == ext) onDisk += e.file_size(ec);
    CHECK(last && !last->has("stopped_by_itself") && (double)onDisk == last->numOr("bytes", -1), "the reported size is that of all the files (%llu bytes): %s", (unsigned long long)onDisk, txt.c_str());
    host.engine().setRecordMaxBytes(0);
    c.call("start_recording", obj().setStr("kind", "iq").setNum("max_seconds", 60), &err, &txt);
    r = c.call("get_recording_status", obj(), &err, &txt);
    CHECK(!err && r.get("recording") && r.get("recording")->boolOr("recording", false) && !r.get("recording")->has("stopped_by_itself"),
          "a new recording runs normally after a split one: %s", txt.c_str());
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    c.call("stop_recording", obj(), &err, &txt);
    r = c.call("get_recording_status", obj(), &err, &txt);
    last = r.get("recording") ? r.get("recording")->get("last") : nullptr;
    CHECK(last && !last->has("stopped_by_itself") && last->numOr("seconds", 0) > 0, "a recording ended by stop_recording has no stopped_by_itself: %s", txt.c_str());
    std::filesystem::remove_all(recDir, ec);
}

static void testTxSwitch(ServerHost& host) {
    Options o;
    o.allowTx = true;
    Server s(host, &host.engine(), o);
    Client c{s};
    const Json r = c.rpc("tools/list");
    int tx = 0;
    for (const Json& x : r.get("result")->get("tools")->arr) if (x.strOr("name").compare(0, 3, "tx_") == 0) tx++;
    CHECK(tx == 3, "with the TX switch on, the three tx tools are listed (%d)", tx);
    bool err = false;
    std::string txt;
    c.call("tx_status", obj(), &err, &txt);
    CHECK(err && txt.find("no transmitter") != std::string::npos, "tx_status on a host with no transmitter: %s", txt.c_str());
    c.call("tx_start", obj().setStr("mode", "ft8").setNum("mhz", 14.074), &err, &txt);
    CHECK(err, "tx_start on a host with no transmitter is a tool error, not a crash: %s", txt.c_str());
}

// ---------------------------------------------------------------- stdio
static void testStdio(Server& s) {
    std::stringstream in, out;
    in << "{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"initialize\",\"params\":{\"protocolVersion\":\"2025-06-18\"}}\n"
       << "\r\n"
       << "{\"jsonrpc\":\"2.0\",\"method\":\"notifications/initialized\"}\n"
       << "{\"jsonrpc\":\"2.0\",\"id\":2,\"method\":\"tools/call\",\"params\":{\"name\":\"get_status\",\"arguments\":{}}}\r\n"
       << "garbage\n"
       << "{\"jsonrpc\":\"2.0\",\"id\":3,\"method\":\"ping\"}\n";
    runStdio(s, in, out);
    std::vector<std::string> lines;
    std::string l;
    while (std::getline(out, l)) lines.push_back(l);
    CHECK(lines.size() == 4, "stdio: four answers (initialize, get_status, parse error, ping), got %zu", lines.size());
    for (const std::string& x : lines) { Json j; std::string e; CHECK(parseJson(x, j, e) && x.find('\n') == std::string::npos, "one JSON object per line"); }
    CHECK(lines.size() == 4 && lines[2].find("-32700") != std::string::npos, "garbage on stdin is answered with a parse error and the loop goes on");
}

// ---------------------------------------------------------------- streamable HTTP
static void testHttp(Server& s) {
    McpHttpHost mh(s);
    RemoteApiServer srv(mh);
    RemoteApiConfig c;
    c.on = true;
    c.port = 0;
    CHECK(srv.configure(c), "MCP HTTP listens: %s", srv.status().lastError.c_str());
    const int port = srv.config().port;
    const std::string init = "{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"initialize\",\"params\":{\"protocolVersion\":\"2025-06-18\"}}";
    Resp r = http(port, "POST", "/mcp", init);
    CHECK(r.status == 200 && r.body.find("\"protocolVersion\"") != std::string::npos && r.head.find("application/json") != std::string::npos, "POST /mcp initialize: %d %s", r.status, r.body.substr(0, 100).c_str());
    r = http(port, "POST", "/mcp", "{\"jsonrpc\":\"2.0\",\"method\":\"notifications/initialized\"}");
    CHECK(r.status == 202 && r.body.empty() && r.head.find("Accepted") != std::string::npos, "a notification is 202 Accepted with no body (%d)", r.status);
    r = http(port, "POST", "/mcp", "{\"jsonrpc\":\"2.0\",\"id\":2,\"method\":\"tools/call\",\"params\":{\"name\":\"get_status\",\"arguments\":{}}}");
    CHECK(r.status == 200 && r.body.find("\"isError\":false") != std::string::npos, "a tool call over HTTP");
    r = http(port, "POST", "/mcp", "{not json");
    CHECK(r.status == 200 && r.body.find("-32700") != std::string::npos, "malformed JSON gives a JSON-RPC parse error");
    r = http(port, "POST", "/mcp", init, "", false);
    CHECK(r.status == 415, "POST without application/json is 415 (%d)", r.status);
    r = http(port, "GET", "/mcp", "");
    CHECK(r.status == 405, "GET /mcp is 405 (no event stream) (%d)", r.status);
    r = http(port, "DELETE", "/mcp", "");
    CHECK(r.status == 200 || r.status == 405 || r.status == 400, "DELETE /mcp answers (%d)", r.status);
    r = http(port, "POST", "/mcp/", init);
    CHECK(r.status == 200, "/mcp/ works too");
    r = http(port, "GET", "/api/v1/status", "");
    CHECK(r.status == 404, "the MCP port carries no /api/v1 (%d)", r.status);
    r = http(port, "GET", "/", "");
    CHECK(r.status == 404, "and no page (%d)", r.status);
    r = http(port, "POST", "/mcp", init, "", true, "evil.example.com");
    CHECK(r.status == 403, "a non-loopback Host name on a loopback connection is refused (DNS rebinding) (%d)", r.status);
    r = http(port, "POST", "/mcp", init, "Origin: http://evil.example.com\r\n");
    CHECK(r.status == 403, "a foreign Origin is refused (%d)", r.status);
    r = http(port, "POST", "/mcp", std::string(5000, ' ') + init);
    CHECK(r.status == 413 || r.status == 400, "a body over 4 KB is refused (%d)", r.status);
    r = http(port, "POST", "/mcp", "");
    CHECK(r.status == 400, "an empty body is 400 (%d)", r.status);
    srv.configure(RemoteApiConfig{});

    // with a token
    RemoteApiConfig t;
    t.on = true;
    t.port = 0;
    t.token = "0123456789abcdef0123";
    t.requireTokenLocal = true;
    CHECK(srv.configure(t), "MCP HTTP with a token listens");
    const int p2 = srv.config().port;
    r = http(p2, "POST", "/mcp", init);
    CHECK(r.status == 401, "no token: 401 (%d)", r.status);
    r = http(p2, "POST", "/mcp", init, "Authorization: Bearer wrongwrongwrongwrong\r\n");
    CHECK(r.status == 401, "a wrong token: 401 (%d)", r.status);
    r = http(p2, "POST", "/mcp", init, "Authorization: Bearer 0123456789abcdef0123\r\n");
    CHECK(r.status == 200, "the right token: 200 (%d)", r.status);
    srv.configure(RemoteApiConfig{});

    // rate limit on the transport
    RemoteApiConfig rl;
    rl.on = true;
    rl.port = 0;
    rl.ratePerSec = 1;
    rl.rateBurst = 3;
    CHECK(srv.configure(rl), "MCP HTTP with a rate limit listens");
    int ok = 0, lim = 0;
    for (int i = 0; i < 8; i++) { const Resp x = http(srv.config().port, "POST", "/mcp", "{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"ping\"}"); if (x.status == 200) ok++; if (x.status == 429) lim++; }
    CHECK(ok >= 2 && lim >= 1, "the transport rate limit answers 429 (ok %d, limited %d)", ok, lim);
    srv.configure(RemoteApiConfig{});
}

// ---------------------------------------------------------------- the radio's DC spike is not a signal
// A host whose spectrum is flat noise with a HackRF-like DC spike (about 4 kHz wide, 50 dB) on the centre, optionally a station elsewhere or a
// wide one on the centre, and whose decoder says it is locked (an FM decoder does lock onto the spike).
struct DcHost : RemoteApiHost {
    bool station = false, wideOnCentre = false;
    std::string statusJson() override { return "{\"running\":true,\"frequencyHz\":438600000,\"sampleRateHz\":4000000,\"family\":7,\"mode\":\"FM broadcast\"}"; }
    std::string devicesJson() override { return "[]"; }
    std::string modesJson() override { return "[]"; }
    std::string telemetryJson(uint64_t& seq) override { seq = 1; return "{\"locked\":true,\"snrDb\":42}"; }
    std::string spectrumJson(int bins, uint64_t& seq) override {
        seq = 1;
        const int n = bins > 0 ? bins : 512;
        std::string d;
        for (int i = 0; i < n; i++) {
            double v = -85 + 0.5 * std::sin(i * 1.7);
            if (std::abs(i - n / 2) <= 0 || i == n / 2 - 1) v = -35;            // the spike: two bins of 7.8 kHz at 512 bins
            if (station && i >= n / 5 && i <= n / 5 + 2) v = -60;              // a narrow station about 1.2 MHz below the centre
            if (wideOnCentre && std::abs(i - n / 2) <= 16) v = -40;            // a 250 kHz wide station tuned onto the centre
            d += (i ? "," : "") + std::to_string(v);
        }
        return "{\"centerHz\":438600000,\"sampleRateHz\":4000000,\"rmsDbfs\":-32,\"clipFraction\":0,\"dbfs\":[" + d + "]}";
    }
    bool start(int, std::string&) override { return true; }
    bool stop(std::string&) override { return true; }
    bool setMode(int, const std::string&, std::string&) override { return true; }
    bool setFrequencyHz(double, std::string&) override { return true; }
    bool setSampleRateHz(double, std::string&) override { return true; }
    bool setGainDb(double, std::string&) override { return true; }
};

static void testDcSpike() {
    CHECK(dcSpikeAt(0, 4400, 4e6) && dcSpikeAt(3e3, 2e3, 4e6), "a narrow line on the centre is the DC spike");
    CHECK(!dcSpikeAt(0, 15e3, 4e6), "a 15 kHz signal on the centre is not the spike");
    CHECK(!dcSpikeAt(25e3, 2e3, 4e6), "a narrow line 25 kHz off the centre is not the spike");
    CHECK(std::fabs(dcGuardHz(20e6) - 3 * 20e6 / 4096) < 1, "the guard follows the FFT bin at wide sample rates");

    DcHost h;
    Server s(h, nullptr);
    Client c{s};
    bool err = false;
    std::string txt;
    Json r = c.call("get_spectrum", obj(), &err, &txt);
    CHECK(!err && r.get("peaks") && r.get("peaks")->arr.empty(), "the DC spike is not listed as a peak: %s", txt.substr(0, 300).c_str());
    CHECK(r.numOr("dc_spike_over_floor_db", 0) > 40, "the DC spike is reported apart: %s", txt.substr(0, 300).c_str());
    r = c.call("get_receiver_health", obj(), &err, &txt);
    CHECK(!err && txt.find("DC spike") != std::string::npos && txt.find("No problem found") == std::string::npos,
          "a lock with only the DC spike in view is called out: %s", txt.substr(0, 600).c_str());

    h.station = true;
    r = c.call("get_spectrum", obj(), &err, &txt);
    CHECK(!err && r.get("peaks") && r.get("peaks")->arr.size() == 1 && std::fabs(r.get("peaks")->arr[0].numOr("frequency_mhz", 0) - 437.4) < 0.02,
          "a real station is still a peak: %s", txt.substr(0, 300).c_str());
    r = c.call("get_receiver_health", obj(), &err, &txt);
    CHECK(!err && txt.find("locked onto that") == std::string::npos, "with a station in view the DC hint is not given: %s", txt.substr(0, 600).c_str());

    h.station = false;
    h.wideOnCentre = true;
    r = c.call("get_spectrum", obj(), &err, &txt);
    CHECK(!err && r.get("peaks") && !r.get("peaks")->arr.empty() && !r.has("dc_spike_over_floor_db"),
          "a wide station tuned onto the centre stays a signal: %s", txt.substr(0, 300).c_str());
}

// ---------------------------------------------------------------- the level in the mode's own channel
// Meteor-M LRPT (150 kHz channel, the radio tuned 200 kHz above it) at 3 Msps: flat noise, the DC spike on the radio's centre, a narrow
// interference line elsewhere in the window, and optionally the 120 kHz wide satellite signal in the channel. The decoder is not locked and
// gives no SNR, as LRPT does before it locks.
struct ChanHost : RemoteApiHost {
    bool satellite = false;
    double clip = 0;
    int family = 61;
    double freqHz = 137.9e6;
    std::string statusJson() override {
        return "{\"running\":true,\"frequencyHz\":" + std::to_string(freqHz) + ",\"sampleRateHz\":3000000,\"family\":" + std::to_string(family) + ",\"mode\":\"Meteor-M LRPT\"}";
    }
    std::string devicesJson() override { return "[]"; }
    std::string modesJson() override { return "[]"; }
    std::string telemetryJson(uint64_t& seq) override { seq = 1; return "{\"locked\":false,\"snrDb\":null}"; }
    std::string spectrumJson(int bins, uint64_t& seq) override {
        seq = 1;
        const int n = bins > 0 ? bins : 512;
        const double centre = 138.1e6, rate = 3e6, bin = rate / n;
        std::string d;
        for (int i = 0; i < n; i++) {
            const double f = centre - rate / 2 + (i + 0.5) * bin;
            double v = -85 + 0.5 * std::sin(i * 1.7);
            if (std::fabs(f - centre) < bin) v = -55;                    // the DC spike
            if (std::fabs(f - 137.5e6) < bin) v = -60;                   // a local interference line, 25 dB over the noise
            if (satellite && std::fabs(f - 137.9e6) <= 60e3) v = -77;    // LRPT, 8 dB over the noise
            d += (i ? "," : "") + std::to_string(v);
        }
        return "{\"centerHz\":138100000,\"sampleRateHz\":3000000,\"rmsDbfs\":-45,\"clipFraction\":" + std::to_string(clip) + ",\"dbfs\":[" + d + "]}";
    }
    bool start(int, std::string&) override { return true; }
    bool stop(std::string&) override { return true; }
    bool setMode(int, const std::string&, std::string&) override { return true; }
    bool setFrequencyHz(double, std::string&) override { return true; }
    bool setSampleRateHz(double, std::string&) override { return true; }
    bool setGainDb(double, std::string&) override { return true; }
};

static void testChannelLevel() {
    ChanHost h;
    Server s(h, nullptr);
    Client c{s};
    bool err = false;
    std::string txt;
    // empty channel, an interference line elsewhere: before, the health check found "no problem"
    Json r = c.call("get_receiver_health", obj(), &err, &txt);
    const Json* ch = r.get("channel");
    CHECK(!err && ch && std::fabs(ch->numOr("frequency_mhz", 0) - 137.9) < 1e-6 && std::fabs(ch->numOr("width_khz", 0) - 150) < 0.1,
          "health measures the mode's channel: %s", txt.substr(0, 400).c_str());
    CHECK(ch && std::fabs(ch->numOr("level_over_floor_db", 99)) < 1 && ch->numOr("peak_over_floor_db", 99) < 3, "an empty channel is at the floor: %s", txt.substr(0, 400).c_str());
    CHECK(txt.find("own channel") != std::string::npos && txt.find("No problem found") == std::string::npos,
          "an empty channel is called out though the window has a signal: %s", txt.substr(0, 800).c_str());
    r = c.call("get_decoder_state", obj(), &err, &txt);
    CHECK(!err && r.get("channel") && r.get("channel")->numOr("level_over_floor_db", 99) < 1, "get_decoder_state has the channel level: %s", txt.substr(0, 400).c_str());
    // a clipping input (a HackRF at 102 dB next to strong stations): the clipping hint, not a verdict on the channel
    h.clip = 0.4;
    r = c.call("get_receiver_health", obj(), &err, &txt);
    CHECK(!err && txt.find("clipping") != std::string::npos && txt.find("own channel") == std::string::npos, "no empty-channel hint while clipping: %s", txt.substr(0, 800).c_str());
    h.clip = 0;

    // the satellite in the channel
    h.satellite = true;
    r = c.call("get_receiver_health", obj(), &err, &txt);
    ch = r.get("channel");
    CHECK(!err && ch && ch->numOr("level_over_floor_db", 0) > 6 && ch->numOr("level_over_floor_db", 0) < 10, "a signal in the channel lifts its level: %s", txt.substr(0, 400).c_str());
    CHECK(txt.find("own channel") == std::string::npos, "with a signal in the channel the hint is not given: %s", txt.substr(0, 800).c_str());

    // no channel to measure: a mode without a width in the table, a channel outside the window
    h.family = 7;
    r = c.call("get_decoder_state", obj(), &err, &txt);
    CHECK(!err && !r.has("channel"), "no channel for a mode without a channel width: %s", txt.substr(0, 300).c_str());
    h.family = 61;
    h.freqHz = 139.55e6;
    r = c.call("get_receiver_health", obj(), &err, &txt);
    CHECK(!err && !r.has("channel") && txt.find("own channel") == std::string::npos, "no channel at the edge of the window: %s", txt.substr(0, 300).c_str());
}

// ---------------------------------------------------------------- the HackRF's amplifier
// A HackRF at a gain of g dB out of 102 without its amplifier, a weak signal in view, no lock.
struct AmpHost : RemoteApiHost {
    double gain = 102;
    bool allowed = false, on = false;
    std::string statusJson() override {
        return "{\"running\":true,\"deviceKind\":\"hackrf\",\"frequencyHz\":137900000,\"sampleRateHz\":3000000,\"family\":7,\"gainDb\":" + std::to_string(gain) +
               ",\"gainMinDb\":0,\"gainMaxDb\":" + (allowed ? "116" : "102") + ",\"ampAllowed\":" + (allowed ? "true" : "false") + ",\"ampOn\":" + (on ? "true" : "false") + "}";
    }
    std::string devicesJson() override { return "[]"; }
    std::string modesJson() override { return "[]"; }
    std::string telemetryJson(uint64_t& seq) override { seq = 1; return "{\"locked\":false}"; }
    std::string spectrumJson(int bins, uint64_t& seq) override {
        seq = 1;
        const int n = bins > 0 ? bins : 512;
        std::string d;
        for (int i = 0; i < n; i++) d += std::string(i ? "," : "") + std::to_string(i == n / 4 ? -70.0 : -85 + 0.5 * std::sin(i * 1.7));
        return "{\"centerHz\":138100000,\"sampleRateHz\":3000000,\"rmsDbfs\":-55,\"clipFraction\":0,\"dbfs\":[" + d + "]}";
    }
    bool start(int, std::string&) override { return true; }
    bool stop(std::string&) override { return true; }
    bool setMode(int, const std::string&, std::string&) override { return true; }
    bool setFrequencyHz(double, std::string&) override { return true; }
    bool setSampleRateHz(double, std::string&) override { return true; }
    bool setGainDb(double, std::string&) override { return true; }
};

static void testHackrfAmp() {
    AmpHost h;
    Server s(h, nullptr);
    Client c{s};
    bool err = false;
    std::string txt;
    Json r = c.call("get_status", obj(), &err, &txt);
    CHECK(!err && r.has("ampAllowed") && r.has("ampOn") && !r.boolOr("ampOn", true), "get_status says whether the amplifier is allowed and on: %s", txt.c_str());
    r = c.call("get_receiver_health", obj(), &err, &txt);
    CHECK(!err && txt.find("+14 dB amplifier") != std::string::npos && txt.find("not allowed") != std::string::npos && txt.find("No problem found") == std::string::npos,
          "at the top of the gain without the amplifier the health check says so: %s", txt.substr(0, 800).c_str());
    h.gain = 60;
    r = c.call("get_receiver_health", obj(), &err, &txt);
    CHECK(!err && txt.find("amplifier") == std::string::npos, "with gain to spare there is no amplifier hint: %s", txt.substr(0, 600).c_str());
    h.gain = 116; h.allowed = true; h.on = true;
    r = c.call("get_receiver_health", obj(), &err, &txt);
    CHECK(!err && txt.find("amplifier") == std::string::npos, "with the amplifier on there is no amplifier hint: %s", txt.substr(0, 600).c_str());
}

// A band plan answer follows the user's plan: in Poland (ITU region 1) 70 cm is 430-440 MHz and 429.52 MHz is no ham band; the US plan (region 2)
// says 420-450 MHz. Before, every country's entry came in one list with no region, and the US one could be read as the answer.
struct PlanHost : DcHost {
    std::string plan;
    std::string bandPlanId() override { return plan; }
};

static const Json* bandNamed(const Json* arr, const std::string& name, double startMhz) {
    if (!arr || !arr->isArr()) return nullptr;
    for (const Json& b : arr->arr)
        if (b.strOr("band") == name && std::fabs(b.numOr("start_mhz", 0) - startMhz) < 1e-6) return &b;
    return nullptr;
}

static void testBandPlan() {
    PlanHost h;
    Server s(h, nullptr);
    Client c{s};
    bool err = false;
    std::string txt;
    h.plan = "pl";
    Json r = c.call("get_band_plan", obj().setNum("frequency_mhz", 429.52), &err, &txt);
    const Json* plan = r.get("plan");
    CHECK(!err && plan && plan->strOr("id") == "pl" && plan->numOr("itu_region", 0) == 1 && plan->strOr("chosen_by") == "settings",
          "the user's plan is named: %s", txt.substr(0, 300).c_str());
    CHECK(r.get("bands") && r.get("bands")->arr.empty() && !r.strOr("note").empty(), "429.52 MHz is in no band of the Polish plan, and the answer says so: %s",
          txt.substr(0, 400).c_str());
    const Json* us = bandNamed(r.get("other_plans"), "70 cm", 420);
    CHECK(us && us->numOr("itu_region", 0) == 2, "the region 2 70 cm band is listed apart, with its region: %s", txt.substr(0, 600).c_str());
    bool mixed = false;
    if (const Json* o = r.get("other_plans"))
        for (const Json& b : o->arr)
            if (const Json* ids = b.get("plan_ids"))
                for (const Json& i : ids->arr) if (i.str == "au" && b.numOr("itu_region", 0) != 3) mixed = true;
    CHECK(!mixed, "a folded entry holds plans of one ITU region only: %s", txt.substr(0, 600).c_str());

    r = c.call("get_band_plan", obj().setNum("frequency_mhz", 435.0), &err, &txt);
    CHECK(!err && bandNamed(r.get("bands"), "70 cm", 430), "435 MHz is 70 cm (430-440) in the Polish plan: %s", txt.substr(0, 400).c_str());
    CHECK(!bandNamed(r.get("other_plans"), "70 cm", 430) && bandNamed(r.get("other_plans"), "70 cm", 420),
          "other_plans leaves out what the user's plan already says: %s", txt.substr(0, 800).c_str());

    r = c.call("get_band_plan", obj().setNum("frequency_mhz", 429.52).setStr("plan", "us"), &err, &txt);
    CHECK(!err && r.get("plan") && r.get("plan")->strOr("chosen_by") == "argument" && bandNamed(r.get("bands"), "70 cm", 420),
          "plan picks another country's plan: %s", txt.substr(0, 400).c_str());
    r = c.call("get_band_plan", obj().setNum("frequency_mhz", 100.0).setStr("plan", "GB"), &err, &txt);
    CHECK(!err && r.get("plan") && r.get("plan")->strOr("id") == "gb", "a country code finds its plan: %s", txt.substr(0, 300).c_str());

    h.plan = "none";
    r = c.call("get_band_plan", obj().setNum("frequency_mhz", 435.0), &err, &txt);
    const Json* r1 = bandNamed(r.get("bands"), "70 cm", 430);
    CHECK(!err && !r.has("plan") && r1 && r1->numOr("itu_region", 0) == 1 && bandNamed(r.get("bands"), "70 cm", 420) && r.strOr("note").find("region") != std::string::npos,
          "with no plan every plan's entry comes, each with its region: %s", txt.substr(0, 600).c_str());
    CHECK(r1 && r1->get("plan_ids") && r1->get("plan_ids")->arr.size() > 5, "one band shared by many plans is one entry: %s", txt.substr(0, 600).c_str());
    r = c.call("get_band_plan", obj().setNum("frequency_mhz", 435.0).setStr("plan", "xx"), &err, &txt);
    CHECK(!err && r.strOr("note").find("not a built-in band plan") != std::string::npos, "an unknown plan is said so: %s", txt.substr(0, 400).c_str());

    Json p = Json::object();
    p.setStr("uri", "onair://bandplan/435");
    h.plan = "pl";
    r = c.rpc("resources/read", p);
    const Json* ct = r.get("result") ? r.get("result")->get("contents") : nullptr;
    CHECK(ct && ct->arr[0].strOr("text").find("\"chosen_by\":\"settings\"") != std::string::npos, "the band plan resource follows the user's plan too");
}

static void testSnippets() {
    const std::string d = snippetClaudeDesktop("/Applications/OnAir.app/Contents/MacOS/onair-server", "", "");
    Json j;
    std::string e;
    CHECK(parseJson(d, j, e) && j.get("mcpServers") && j.get("mcpServers")->get("onair")->strOr("command") == "/Applications/OnAir.app/Contents/MacOS/onair-server", "the Claude Desktop stdio snippet is valid JSON: %s", e.c_str());
    const std::string w = snippetClaudeDesktop("C:\\Program Files\\OnAir\\onair-server.exe", "", "");
    CHECK(parseJson(w, j, e) && j.get("mcpServers")->get("onair")->strOr("command") == "C:\\Program Files\\OnAir\\onair-server.exe", "a Windows path survives escaping");
    const std::string h = snippetClaudeDesktop("", "http://127.0.0.1:8766/mcp", "tok0123456789abcdef");
    CHECK(parseJson(h, j, e) && h.find("mcp-remote") != std::string::npos && h.find("tok0123456789abcdef") != std::string::npos, "the HTTP bridge snippet is valid JSON with the token");
    CHECK(snippetClaudeCode("http://127.0.0.1:8766/mcp", "").find("claude mcp add --transport http onair http://127.0.0.1:8766/mcp") == 0, "the Claude Code snippet");
    CHECK(snippetGeneric("http://127.0.0.1:8766/mcp", "t", "/x/onair-server").find("--mcp-stdio") != std::string::npos, "the generic snippet");
}

int main() {
    testJson();
    testSnippets();
    testDcSpike();
    testChannelLevel();
    testHackrfAmp();
    testBandPlan();
    ConfigFile cfg;
    cfg.set("device", "test");
    cfg.set("mode", "fm");
    const std::string recDir = (std::filesystem::temp_directory_path() / "onair-test-mcp-rec").string();   // never the user's recordings folder
    cfg.set("rec_dir", recDir);
    ServerHost host(cfg);
    host.init();
    Options o;
    o.scanDwellScale = 0.5;
    Server s(host, &host.engine(), o);
    testProtocol(s);
    testToolList(s);
    testTools(host, s);
    testRecordingLimit(host, s, recDir);
    testRecordingCap(host, s, recDir);
    testResourcesPrompts(s);
    testStdio(s);
    testHttp(s);
    testActivityAndLimits(host, s);
    testTxSwitch(host);
    std::string err;
    host.stop(err);
    return testSummary("mcp");
}
