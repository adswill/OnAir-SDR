// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// TV picture and sound on the phone (docs/ANDROID-4.0.md): the transport stream of the TV modes, cut down to the packets of the service
// the user picked, for the app's own demultiplexer (tv/TsDemux.kt) and the phone's decoders (MediaCodec). Nothing is decoded here and
// no codec is in this library: the elementary streams go to the decoders Android itself provides.
//
// THREADING: unlike the other bridge calls these may run on the app's TV thread. They touch only the packet ring below (its own lock)
// and the engine's packet tap and service snapshot, which the engine guards itself (tsMu_).
#include <jni.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "dect2/engine/engine.h"
#include "dect2/audio/ac4_dec.h"
#include "dect2/tv/avsplus_dec.h"
#include "dect2/tv/tv_dra.h"
#include "dect2/tv/dvb_text.h"
#include "dect2/tv/dvbsub.h"
#include "dect2/tv/mheg_engine.h"
#include "dect2/tv/playback.h"
#include "dect2/tv/ts.h"
#include "jni_radio.h"

using namespace dect2;

namespace {

constexpr size_t kPkt = 188;
constexpr size_t kRingPackets = 40000;   // ~7.5 MB: about 6 s of a 10 Mbit/s service, so a slow decoder start loses nothing

struct TvRing {
    std::mutex mu;
    std::condition_variable cv;
    std::vector<uint8_t> buf = std::vector<uint8_t>(kRingPackets * kPkt);
    size_t head = 0, count = 0;           // packets: oldest at head
    std::vector<uint8_t> want = std::vector<uint8_t>(8192, 0);
    bool all = false;                     // every PID (no service picked yet: nothing is kept)
    bool open = false;
    uint64_t seen = 0, kept = 0, dropped = 0;
    double streamSecs = 0;

    void push(const uint8_t* pk, size_t n, double secs) {
        std::lock_guard<std::mutex> lk(mu);
        seen += n;
        streamSecs += secs;
        size_t added = 0;
        for (size_t i = 0; i < n; i++) {
            const uint8_t* p = pk + i * kPkt;
            if (p[0] != 0x47) continue;
            const int pid = ((p[1] & 0x1F) << 8) | p[2];
            if (!all && !want[(size_t)pid]) continue;
            if (count == kRingPackets) { head = (head + 1) % kRingPackets; count--; dropped++; }   // the reader is too slow: lose the oldest
            memcpy(&buf[((head + count) % kRingPackets) * kPkt], p, kPkt);
            count++; kept++; added++;
        }
        if (added) cv.notify_one();
    }
    void clear() { head = 0; count = 0; }
};

TvRing gRing;

std::string esc(const std::string& s) {
    std::string o;
    o.reserve(s.size() + 2);
    for (unsigned char c : s) {
        if (c == '"' || c == '\\') { o += '\\'; o += (char)c; }
        else if (c < 0x20) { char b[8]; snprintf(b, sizeof b, "\\u%04x", c); o += b; }
        else o += (char)c;
    }
    return o;
}
size_t utf8PrefixLen(const char* s, size_t n, size_t maxBytes) {
    size_t k = std::min(n, maxBytes);
    if (k == 0) return 0;
    size_t back = 0;
    while (back < 3 && k > back && ((unsigned char)s[k - 1 - back] & 0xC0) == 0x80) back++;
    if (k > back) {
        const size_t leadPos = k - 1 - back;
        const unsigned char lead = (unsigned char)s[leadPos];
        const size_t need = (lead >= 0xF0 && lead < 0xF5) ? 4 : (lead >= 0xE0 && lead < 0xF0) ? 3 : (lead >= 0xC2 && lead < 0xE0) ? 2 : 1;
        if (need > 1 && leadPos + need > k) k = leadPos;
    }
    return k;
}
size_t jsonEscapedLen(const char* s, size_t n) {
    size_t total = 2; // quotes
    for (size_t i = 0; i < n; i++) {
        const unsigned char c = (unsigned char)s[i];
        if (c == '"' || c == '\\') total += 2;
        else if (c < 0x20) total += 6;
        else total += 1;
    }
    return total;
}
std::string q(const std::string& s) { return "\"" + esc(s) + "\""; }
std::string num(double v) { char b[32]; snprintf(b, sizeof b, "%.6g", v); return b; }

jstring mkAscii(JNIEnv* e, const std::string& s) {
    // the service names may hold any bytes: build UTF-16 from UTF-8 by hand (a malformed byte becomes U+FFFD) instead of NewStringUTF
    std::u16string u;
    for (size_t i = 0; i < s.size();) {
        const unsigned char c = (unsigned char)s[i];
        uint32_t cp = 0xFFFD; int n = 1;
        auto cont = [&](size_t k) { return k < s.size() && ((unsigned char)s[k] & 0xC0) == 0x80; };
        if (c < 0x80) cp = c;
        else if (c >= 0xC2 && c < 0xE0 && cont(i + 1)) { cp = ((c & 0x1Fu) << 6) | (s[i + 1] & 0x3F); n = 2; }
        else if (c >= 0xE0 && c < 0xF0 && cont(i + 1) && cont(i + 2)) { cp = ((c & 0x0Fu) << 12) | ((s[i + 1] & 0x3F) << 6) | (s[i + 2] & 0x3F); n = 3; }
        else if (c >= 0xF0 && c < 0xF5 && cont(i + 1) && cont(i + 2) && cont(i + 3)) {
            cp = ((c & 0x07u) << 18) | ((s[i + 1] & 0x3F) << 12) | ((s[i + 2] & 0x3F) << 6) | (s[i + 3] & 0x3F); n = 4;
        }
        i += (size_t)n;
        if (cp >= 0x10000) { cp -= 0x10000; u.push_back((char16_t)(0xD800 + (cp >> 10))); u.push_back((char16_t)(0xDC00 + (cp & 0x3FF))); }
        else u.push_back((char16_t)cp);
    }
    return e->NewString(reinterpret_cast<const jchar*>(u.data()), (jsize)u.size());
}

// A transport stream file played in place of the live multiplex (issue 498): the file's packets (a T2-MI feed is cut down to one PLP by
// TsFileSource) go through a demultiplexer of their own for the service list and into the same packet ring the player reads.
struct TvFile {
    std::mutex mu;                       // guards everything below except the feeder's own state
    std::unique_ptr<TsFileSource> src;
    PlaybackFeeder feeder;
    TsDemux demux;
    TsSnapshot snap;
    std::chrono::steady_clock::time_point snapAt{};
    bool on = false;
};
TvFile gFile;
std::atomic<uint64_t> gFileGen{0};

// ---- MHEG-5 Red Button runtime (one active engine per Android process; guarded strictly by gMhegMu)
// Lock ordering: gMhegMu may acquire gFile.mu, never the reverse.
struct AndroidMheg {
    std::unique_ptr<MhegEngine> eng;
    std::map<std::string, DsmccFile> files;
    std::map<std::string, std::vector<uint8_t>> renderedImages;
    int serviceId = -1;
    bool hasPidFilter = false;
    std::vector<int> pids;
    bool fromFile = false;
    uint64_t fileGen = 0;
    int onid = 0, tsid = 0;
    uint64_t lastPackets = 0;
    std::vector<int> serviceSids;
    std::vector<MhegServiceInfo> services;
    std::chrono::steady_clock::time_point lastRefresh{};
};
std::mutex gMhegMu;
AndroidMheg gMheg;

uint64_t mhegNowMs() {
    return (uint64_t)std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

uint64_t mhegHash(const std::vector<uint8_t>& d) {
    uint64_t h = 14695981039346656037ull;
    for (uint8_t b : d) { h ^= b; h *= 1099511628211ull; }
    return h;
}

std::string mhegNormalizeKey(std::string p) {
    if (p.rfind("DSM:", 0) == 0) p.erase(0, 4);
    size_t i = 0;
    while (i < p.size() && p[i] == '/') i++;
    return p.substr(i);
}

// Caller holds gMhegMu (invoked synchronously by MhegEngine). Exact normalized lookup only.
bool mhegFetch(const std::string& path, std::vector<uint8_t>& out) {
    auto it = gMheg.files.find(mhegNormalizeKey(path));
    if (it == gMheg.files.end()) return false;
    out = it->second.data;
    return true;
}

bool mhegAllowedPid(int pid) {
    return !gMheg.hasPidFilter || std::find(gMheg.pids.begin(), gMheg.pids.end(), pid) != gMheg.pids.end();
}

bool mhegReadSnap(TsSnapshot& snap, bool& isFile, uint64_t& fGen) {
    {
        std::lock_guard<std::mutex> lk(gFile.mu);
        if (gFile.on) {
            if (gFile.feeder.atEnd()) gFile.snap = gFile.demux.snapshot();
            snap = gFile.snap;
            isFile = true;
            fGen = gFileGen.load();
            return true;
        }
    }
    Engine* eng = onair::bridgeEngine();
    if (!eng) return false;
    snap = eng->tsSnapshot();
    isFile = false;
    fGen = gFileGen.load();
    return true;
}

bool mhegReadFiles(bool isFile, std::map<int, std::vector<DsmccFile>>& outFiles) {
    if (isFile) {
        std::lock_guard<std::mutex> lk(gFile.mu);
        if (!gFile.on) return false;
        outFiles = gFile.demux.carouselFiles(32u << 20);
        return true;
    }
    Engine* eng = onair::bridgeEngine();
    if (!eng) return false;
    outFiles = eng->carouselFiles(32u << 20);
    return true;
}

void mhegSyncServices(const TsSnapshot& snap) {
    if (gMheg.onid == 0 && snap.onid != 0) gMheg.onid = snap.onid;
    if (gMheg.tsid == 0 && snap.tsid != 0) gMheg.tsid = snap.tsid;
    gMheg.lastPackets = snap.totalPackets;
    int nid = snap.onid;
    if (snap.si) {
        for (const auto& net : snap.si->networks) if (net.actual) { nid = net.id; break; }
    }
    for (const auto& sv : snap.services) {
        auto it = std::find(gMheg.serviceSids.begin(), gMheg.serviceSids.end(), sv.id);
        const MhegServiceInfo info{snap.onid, snap.tsid, sv.id, nid, sv.lcn};
        if (it != gMheg.serviceSids.end()) gMheg.services[(size_t)(it - gMheg.serviceSids.begin())] = info;
        else { gMheg.serviceSids.push_back(sv.id); gMheg.services.push_back(info); }
    }
    int curIdx = -1;
    if (gMheg.serviceId >= 0) {
        auto it = std::find(gMheg.serviceSids.begin(), gMheg.serviceSids.end(), gMheg.serviceId);
        if (it != gMheg.serviceSids.end()) curIdx = (int)(it - gMheg.serviceSids.begin());
    }
    if (gMheg.eng) gMheg.eng->setServices(gMheg.services, curIdx);
}

void mhegResetLocked() {
    gMheg.eng.reset();
    gMheg.files.clear();
    gMheg.renderedImages.clear();
    gMheg.serviceSids.clear();
    gMheg.services.clear();
    gMheg.pids.clear();
    gMheg.serviceId = -1;
    gMheg.hasPidFilter = false;
    gMheg.fromFile = false;
    gMheg.fileGen = 0;
    gMheg.onid = 0;
    gMheg.tsid = 0;
    gMheg.lastPackets = 0;
    gMheg.lastRefresh = {};
}

void mhegStop() {
    std::lock_guard<std::mutex> lk(gMhegMu);
    mhegResetLocked();
}

// Caller holds gMhegMu.
std::string mhegRenderJson() {
    gMheg.renderedImages.clear();
    if (!gMheg.eng) {
        return "{\"running\":false,\"scene\":\"\",\"w\":720,\"h\":576,\"files\":0,\"events\":0,\"links\":0,\"unsupported\":0,\"focus\":-1,\"fx\":0,\"fy\":0,\"fw\":0,\"fh\":0,\"ops\":[]}";
    }
    const MhegRender r = gMheg.eng->render();
    const MhegStats& st = gMheg.eng->stats();
    std::string o = "{\"running\":";
    o += gMheg.eng->running() ? "true" : "false";
    o += ",\"scene\":" + q(gMheg.eng->scene());
    o += ",\"w\":" + std::to_string(r.width > 0 ? r.width : 720);
    o += ",\"h\":" + std::to_string(r.height > 0 ? r.height : 576);
    o += ",\"files\":" + std::to_string(gMheg.files.size());
    o += ",\"events\":" + std::to_string((unsigned long long)st.events);
    o += ",\"links\":" + std::to_string((unsigned long long)st.linksFired);
    o += ",\"unsupported\":" + std::to_string((unsigned long long)st.unsupported);
    o += ",\"focus\":" + std::to_string(r.focus);
    o += ",\"fx\":" + std::to_string(r.focusX);
    o += ",\"fy\":" + std::to_string(r.focusY);
    o += ",\"fw\":" + std::to_string(r.focusW);
    o += ",\"fh\":" + std::to_string(r.focusH);
    o += ",\"ops\":[";
    constexpr size_t kMaxFrameBytes = 32u << 20;
    constexpr size_t kMaxTextBytes = 64u << 10;
    size_t frameUsed = 0;
    bool first = true;
    for (const auto& op : r.ops) {
        if (op.w <= 0 || op.h <= 0) continue;   // skip 0x0 hidden data-buffer objects
        if (!first) o += ',';
        first = false;
        const int kCode = op.kind == MhegDrawOp::Rectangle ? 0 : op.kind == MhegDrawOp::Text ? 1 : 2;
        o += "{\"k\":" + std::to_string(kCode);
        o += ",\"obj\":" + std::to_string(op.object);
        o += ",\"x\":" + std::to_string(op.x);
        o += ",\"y\":" + std::to_string(op.y);
        o += ",\"w\":" + std::to_string(op.w);
        o += ",\"h\":" + std::to_string(op.h);
        if (op.kind == MhegDrawOp::Rectangle) {
            o += ",\"fill\":" + std::to_string((unsigned long long)op.fill);
            o += ",\"line\":" + std::to_string((unsigned long long)op.line);
            o += ",\"lw\":" + std::to_string(op.lineWidth);
        } else if (op.kind == MhegDrawOp::Bitmap) {
            std::string key;
            bool missing = op.missing;
            if (!op.image.empty()) {
                std::string candKey = std::to_string(op.object) + ":" + op.ref + ":" + std::to_string(mhegHash(op.image));
                const size_t keyLen = jsonEscapedLen(candKey.data(), candKey.size());
                if (op.image.size() <= kMaxFrameBytes - frameUsed &&
                    keyLen <= kMaxFrameBytes - frameUsed - op.image.size()) {
                    frameUsed += op.image.size() + keyLen;
                    key = std::move(candKey);
                    gMheg.renderedImages[key] = op.image;
                } else {
                    missing = true;
                }
            }
            o += ",\"key\":" + q(key);
            o += ",\"missing\":" + std::string(missing ? "true" : "false");
        } else {
            bool missing = op.missing;
            std::string text;
            if (!missing && !op.text.empty()) {
                const size_t take = utf8PrefixLen(op.text.data(), op.text.size(), kMaxTextBytes);
                const size_t escLen = jsonEscapedLen(op.text.data(), take);
                if (escLen <= kMaxFrameBytes - frameUsed) {
                    text.assign(op.text.data(), take);
                    frameUsed += escLen;
                } else {
                    missing = true;
                }
            }
            o += ",\"bg\":" + std::to_string((unsigned long long)op.background);
            o += ",\"fg\":" + std::to_string((unsigned long long)op.textColour);
            o += ",\"fs\":" + std::to_string(op.fontSize);
            o += ",\"hj\":" + std::to_string(op.hJust);
            o += ",\"vj\":" + std::to_string(op.vJust);
            o += ",\"wrap\":" + std::string(op.wrap ? "true" : "false");
            o += ",\"missing\":" + std::string(missing ? "true" : "false");
            o += ",\"text\":" + q(text);
        }
        o += '}';
    }
    o += "]}";
    return o;
}

void fileSink(const uint8_t* p, size_t n) {
    {
        std::lock_guard<std::mutex> lk(gFile.mu);
        if (!gFile.on) return;
        for (size_t i = 0; i < n; i++) gFile.demux.feed(p + i * kPkt);
        bool have = false;
        for (const TsService& sv : gFile.snap.services) if (sv.havePmt) have = true;
        const auto now = std::chrono::steady_clock::now();
        if (!have || now - gFile.snapAt > std::chrono::seconds(1)) { gFile.snap = gFile.demux.snapshot(); gFile.snapAt = now; }
    }
    gRing.push(p, n, 0);
}

void fileStop() {
    gFile.feeder.stop();
    std::lock_guard<std::mutex> lk(gFile.mu);
    gFile.on = false;
    gFile.src.reset();
    gFile.demux.reset();
    gFile.snap = TsSnapshot();
}

bool fileOn() { std::lock_guard<std::mutex> lk(gFile.mu); return gFile.on; }

void installTap(bool on) {
    if (fileOn()) return;   // the file feeds the ring itself; the live tap stays off

    Engine* eng = onair::bridgeEngine();
    if (!eng) return;
    if (on) eng->setPacketTap([](const uint8_t* pk, size_t n, const TsSnapshot*, double secs) { gRing.push(pk, n, secs); });
    else eng->setPacketTap(nullptr);
}

} // namespace


// Character sets for the programme guide and service names. Bionic's iconv has no Big5, GBK or GB 18030, so Chinese DTMB text (Hong Kong Big5, mainland GB 2312)
// came out as raw bytes (issue #517). java.nio.charset on the phone has them: String(bytes, name).getBytes("UTF-8"), from any thread (attached on first use).
namespace {
JavaVM* gTvVm = nullptr;
jclass gStringCls = nullptr;
jmethodID gStrNew = nullptr, gStrBytes = nullptr;

bool javaConvert(const char* charset, const uint8_t* p, int n, std::string& out) {
    if (!gTvVm || !gStringCls || n <= 0) return false;
    JNIEnv* e = nullptr;
    bool attached = false;
    if (gTvVm->GetEnv(reinterpret_cast<void**>(&e), JNI_VERSION_1_6) != JNI_OK) {
        if (gTvVm->AttachCurrentThread(&e, nullptr) != JNI_OK) return false;
        attached = true;
    }
    std::string name = charset;
    if (name == "GB2312") name = "GB18030";
    else if (name == "BIG5") name = "Big5-HKSCS";   // superset of Big5 with the Hong Kong characters
    else if (name == "UCS-2BE") name = "UTF-16BE";
    bool ok = false;
    jbyteArray in = e->NewByteArray(n);
    jstring cs = e->NewStringUTF(name.c_str());
    jstring utf8 = e->NewStringUTF("UTF-8");
    if (in && cs && utf8) {
        e->SetByteArrayRegion(in, 0, n, reinterpret_cast<const jbyte*>(p));
        jobject str = e->NewObject(gStringCls, gStrNew, in, cs);
        if (!e->ExceptionCheck() && str) {
            jbyteArray res = (jbyteArray)e->CallObjectMethod(str, gStrBytes, utf8);
            if (!e->ExceptionCheck() && res) {
                const jsize m = e->GetArrayLength(res);
                out.resize((size_t)m);
                if (m) e->GetByteArrayRegion(res, 0, m, reinterpret_cast<jbyte*>(&out[0]));
                ok = true;
            }
            if (res) e->DeleteLocalRef(res);
        }
        if (str) e->DeleteLocalRef(str);
    }
    if (e->ExceptionCheck()) e->ExceptionClear();   // unknown charset name: iconv gets its turn
    if (in) e->DeleteLocalRef(in);
    if (cs) e->DeleteLocalRef(cs);
    if (utf8) e->DeleteLocalRef(utf8);
    if (attached) gTvVm->DetachCurrentThread();
    return ok;
}
} // namespace

extern "C" JNIEXPORT jint JNICALL JNI_OnLoad(JavaVM* vm, void*) {
    gTvVm = vm;
    JNIEnv* e = nullptr;
    if (vm->GetEnv(reinterpret_cast<void**>(&e), JNI_VERSION_1_6) == JNI_OK && e) {
        jclass c = e->FindClass("java/lang/String");
        if (c) {
            gStringCls = (jclass)e->NewGlobalRef(c);
            gStrNew = e->GetMethodID(c, "<init>", "([BLjava/lang/String;)V");
            gStrBytes = e->GetMethodID(c, "getBytes", "(Ljava/lang/String;)[B");
            e->DeleteLocalRef(c);
        }
        if (e->ExceptionCheck()) { e->ExceptionClear(); gStringCls = nullptr; }
        if (gStringCls && gStrNew && gStrBytes) dect2::dvbsi::setExternalConvert(javaConvert);
    }
    return JNI_VERSION_1_6;
}

#define TFN(ret, name) extern "C" JNIEXPORT ret JNICALL Java_io_github_adswill_onair_tv_TvNative_##name

// The services of the transport stream (PAT, PMT, SDT of the core's demultiplexer) as JSON:
// {"packets":N,"services":[{"id","name","provider","type","pmt","pcr","ca","scrambled","caState","lcn","now","next","streams":[...]}]}
TFN(jstring, nativeTvServices)(JNIEnv* e, jobject) {
    TsSnapshot s;
    bool fromFile = false;
    {
        std::lock_guard<std::mutex> lk(gFile.mu);
        if (gFile.on) {
            const auto now = std::chrono::steady_clock::now();
            if (gFile.feeder.atEnd() || now - gFile.snapAt > std::chrono::seconds(1)) {
                gFile.snap = gFile.demux.snapshot();
                gFile.snapAt = now;
            }
            s = gFile.snap;
            fromFile = true;
        }
    }
    if (!fromFile) {
        Engine* eng = onair::bridgeEngine();
        if (!eng) return mkAscii(e, "{\"packets\":0,\"services\":[],\"carousels\":[]}");
        s = eng->tsSnapshot();
    }
    std::string o = "{\"packets\":" + std::to_string(s.totalPackets) + ",\"network\":" + q(s.networkName) + ",\"tsid\":" + std::to_string(s.tsid) +
                    ",\"onid\":" + std::to_string(s.onid) + ",\"carousels\":[";
    if (s.carousels) {
        for (size_t i = 0; i < s.carousels->size(); i++) {
            const DsmccCarouselInfo& c = (*s.carousels)[i];
            size_t done = 0;
            for (const auto& f : c.files) if (f.complete) done++;
            o += std::string(i ? "," : "") + "{\"pid\":" + std::to_string(c.pid) + ",\"files\":" + std::to_string(c.files.size()) +
                 ",\"done\":" + std::to_string(done) + ",\"object\":" + (c.objectCarousel ? "true" : "false") + "}";
        }
    }
    o += "],\"services\":[";
    bool first = true;
    for (const TsService& sv : s.services) {
        if (!first) o += ','; first = false;
        o += "{\"id\":" + std::to_string(sv.id) + ",\"name\":" + q(sv.name) + ",\"provider\":" + q(sv.provider) + ",\"type\":" + std::to_string(sv.type) +
             ",\"pmt\":" + std::to_string(sv.pmtPid) + ",\"pcr\":" + std::to_string(sv.pcrPid) + ",\"ca\":" + (sv.caFlag ? "true" : "false") +
             ",\"scrambled\":" + (sv.scrambled ? "true" : "false") + ",\"caState\":" + std::to_string((int)sv.caState) + ",\"lcn\":" + std::to_string(sv.lcn) +
             ",\"havePmt\":" + (sv.havePmt ? "true" : "false") + ",\"now\":" + q(sv.now) + ",\"next\":" + q(sv.next) + ",\"streams\":[";
        for (size_t i = 0; i < sv.streams.size(); i++) {
            const TsStream& st = sv.streams[i];
            o += std::string(i ? "," : "") + "{\"pid\":" + std::to_string(st.pid) + ",\"type\":" + std::to_string(st.streamType) + ",\"codec\":" + q(st.codec) +
                 ",\"kind\":" + q(st.kind) + ",\"lang\":" + q(st.lang) + ",\"kbps\":" + num(st.kbps) + ",\"scrambled\":" + (st.scrambled ? "true" : "false") + ",\"subs\":[";
            for (size_t k = 0; k < st.subs.size(); k++) {
                const TsSubEntry& se = st.subs[k];
                bool hi = false;
                const std::string kind = subtitleTypeName(se, &hi);
                o += std::string(k ? "," : "") + "{\"lang\":" + q(se.lang) + ",\"name\":" + q(isoLanguageName(se.lang)) + ",\"kind\":" + q(kind) +
                     ",\"hi\":" + (hi ? "true" : "false") + ",\"ttx\":" + (se.teletext ? "true" : "false") + ",\"page\":" + std::to_string(se.page) +
                     ",\"anc\":" + std::to_string(se.ancPage) + "}";
            }
            o += "]}";
        }
        o += "]}";
    }
    return mkAscii(e, o + "]}");
}

// ATSC 3.0 low-level signaling service list (SLT, A/331) and active service selection (#741):
// {"active":bool,"locked":bool,"selected":id,"ready":bool,"services":[{"id","major","minor","name","category","protocol","hidden"}]}
TFN(jstring, nativeAtsc3Services)(JNIEnv* e, jobject) {
    Engine* eng = onair::bridgeEngine();
    if (!eng || eng->activeStandard() != 4)
        return mkAscii(e, "{\"active\":false,\"locked\":false,\"selected\":-1,\"ready\":false,\"services\":[]}");
    Atsc3Telemetry a3;
    eng->atsc3Telemetry(a3);
    std::string o = "{\"active\":true,\"locked\":" + std::string(a3.locked ? "true" : "false") +
                    ",\"selected\":" + std::to_string(a3.selected) +
                    ",\"ready\":" + std::string(a3.serviceReady ? "true" : "false") + ",\"services\":[";
    for (size_t i = 0; i < a3.services.size(); i++) {
        const atsc3::SltService& s = a3.services[i];
        if (i) o += ',';
        o += "{\"id\":" + std::to_string(s.serviceId) +
             ",\"major\":" + std::to_string(s.majorChannel) +
             ",\"minor\":" + std::to_string(s.minorChannel) +
             ",\"name\":" + q(s.shortName) +
             ",\"category\":" + std::to_string(s.category) +
             ",\"protocol\":" + std::to_string(s.slsProtocol) +
             ",\"hidden\":" + std::string(s.hidden ? "true" : "false") + "}";
    }
    return mkAscii(e, o + "]}");
}

TFN(void, nativeAtsc3Select)(JNIEnv*, jobject, jint serviceId) {
    if (Engine* eng = onair::bridgeEngine()) eng->atsc3Select((int)serviceId);
}

// Keep the packets of these PIDs (comma separated, e.g. "256,257,4096") from now on; "" = keep nothing and take the tap off.
// The ring is emptied: what was kept for an earlier service is not handed out.
TFN(jboolean, nativeTvSelect)(JNIEnv* e, jobject, jstring pids) {
    std::string s;
    if (pids) { const char* c = e->GetStringUTFChars(pids, nullptr); if (c) { s = c; e->ReleaseStringUTFChars(pids, c); } }
    bool any = false;
    {
        std::lock_guard<std::mutex> lk(gRing.mu);
        std::fill(gRing.want.begin(), gRing.want.end(), 0);
        gRing.all = false;
        size_t i = 0;
        while (i < s.size()) {
            size_t j = s.find(',', i);
            if (j == std::string::npos) j = s.size();
            const int pid = atoi(s.substr(i, j - i).c_str());
            if (pid >= 0 && pid < 8192 && j > i) { gRing.want[(size_t)pid] = 1; any = true; }
            i = j + 1;
        }
        gRing.clear();
        gRing.open = any;
        gRing.cv.notify_all();
    }
    installTap(any);
    return any ? JNI_TRUE : JNI_FALSE;
}

// Copies whole packets (188 bytes each) into buf; waits up to timeoutMs for the first one. Returns the bytes copied (0 = none yet,
// -1 = no service selected).
TFN(jint, nativeTvRead)(JNIEnv* e, jobject, jbyteArray out, jint timeoutMs) {
    if (!out) return 0;
    const jsize cap = e->GetArrayLength(out);
    const size_t want = (size_t)std::max<jsize>(0, cap) / kPkt;
    if (want == 0) return 0;
    std::vector<uint8_t> tmp;
    {
        std::unique_lock<std::mutex> lk(gRing.mu);
        if (!gRing.open) return -1;
        if (gRing.count == 0 && timeoutMs > 0)
            gRing.cv.wait_for(lk, std::chrono::milliseconds(timeoutMs), [] { return gRing.count > 0 || !gRing.open; });
        if (!gRing.open) return -1;
        const size_t n = std::min(want, gRing.count);
        tmp.resize(n * kPkt);
        for (size_t k = 0; k < n; k++) memcpy(&tmp[k * kPkt], &gRing.buf[((gRing.head + k) % kRingPackets) * kPkt], kPkt);
        gRing.head = (gRing.head + n) % kRingPackets;
        gRing.count -= n;
    }
    if (!tmp.empty()) e->SetByteArrayRegion(out, 0, (jsize)tmp.size(), reinterpret_cast<const jbyte*>(tmp.data()));
    return (jint)tmp.size();
}

// "seen\tkept\tdropped\tqueued\tstreamSeconds": packets of the whole stream, packets kept for the service, packets lost because the app
// read too slowly, packets waiting now, seconds of stream the receiver delivered since the start
TFN(jstring, nativeTvStats)(JNIEnv* e, jobject) {
    std::lock_guard<std::mutex> lk(gRing.mu);
    return mkAscii(e, std::to_string(gRing.seen) + "\t" + std::to_string(gRing.kept) + "\t" + std::to_string(gRing.dropped) + "\t" +
                          std::to_string(gRing.count) + "\t" + num(gRing.streamSecs));
}

// The newest picture of the analogue TV modes (docs/ANDROID-PLAYER-4.1.md): which = 0 Analog TV (AtvReceiver), 1 MAC (MacReceiver), 2 FPV video
// (FpvReceiver). The receivers already make these pictures for the desktop; nothing is decoded here. meta (at least 6): in meta[0] the number of
// the picture shown last; out: meta = {seq, width, height, colour 0/1, untuned (snow) 0/1, field rate, 16:9 0/1 (when there is room)}. The RGBA goes into out with alpha 255.
// Returns the bytes copied, 0 when there is no newer picture, or -(bytes needed) when out is too small (meta is filled then).
TFN(jint, nativeAnalogFrame)(JNIEnv* e, jobject, jint which, jdoubleArray meta, jbyteArray out) {
    Engine* eng = onair::bridgeEngine();
    if (!eng || !meta || !out || e->GetArrayLength(meta) < 6) return 0;
    jdouble m[7] = {0, 0, 0, 0, 0, 0, 0};
    e->GetDoubleArrayRegion(meta, 0, 1, m);
    uint64_t seq = m[0] > 0 ? (uint64_t)m[0] : 0;
    std::shared_ptr<const AtvFrame> f;
    if (which == 0) f = eng->atv().frame(seq);
    else if (which == 1) f = eng->mac().frame(seq);
    else if (which == 2) f = eng->fpv().frame(seq);
    if (!f || f->width <= 0 || f->height <= 0 || f->rgba.size() < (size_t)f->width * (size_t)f->height * 4) return 0;
    m[0] = (double)f->seq; m[1] = f->width; m[2] = f->height; m[3] = f->colour ? 1 : 0; m[4] = f->untuned ? 1 : 0; m[5] = f->fieldRate; m[6] = f->wide ? 1 : 0;
    e->SetDoubleArrayRegion(meta, 0, std::min<jsize>(7, e->GetArrayLength(meta)), m);
    const size_t bytes = (size_t)f->width * (size_t)f->height * 4;
    if ((size_t)e->GetArrayLength(out) < bytes) return -(jint)bytes;
    jbyte* dst = e->GetByteArrayElements(out, nullptr);
    if (!dst) return 0;
    const uint8_t* src = f->rgba.data();
    for (size_t i = 0; i < bytes; i += 4) { dst[i] = (jbyte)src[i]; dst[i + 1] = (jbyte)src[i + 1]; dst[i + 2] = (jbyte)src[i + 2]; dst[i + 3] = (jbyte)0xFF; }
    e->ReleaseByteArrayElements(out, dst, 0);
    return (jint)bytes;
}

// Select a DVB subtitling stream on the core decoder (pid -1 disables decoding).
TFN(void, nativeTvSubSelect)(JNIEnv*, jobject, jint pid, jint compPage, jint ancPage) {
    if (Engine* eng = onair::bridgeEngine()) eng->dvbSubtitles().setStream((int)pid, (int)compPage, (int)ancPage);
}

// Composited DVB subtitle overlay at the player's current video PTS (seconds); meta (at least 3) holds {seq, dispW, dispH}.
// Returns 0 when nothing should be shown (meta reset), 1 when the currently displayed seq is unchanged, -(bytes needed) when out is too small,
// or bytes copied (premultiplied RGBA matching Android ARGB_8888) when a new display set was rendered.
TFN(jint, nativeTvSubFrame)(JNIEnv* e, jobject, jdouble clockSec, jdoubleArray meta, jbyteArray out) {
    Engine* eng = onair::bridgeEngine();
    if (!eng || !meta || !out || e->GetArrayLength(meta) < 3) return 0;
    if (clockSec < 0.0) {
        jdouble clr[3] = {0, 0, 0};
        e->SetDoubleArrayRegion(meta, 0, 3, clr);
        return 0;
    }
    jdouble m[3] = {0, 0, 0};
    e->GetDoubleArrayRegion(meta, 0, 1, m);
    const uint64_t lastSeq = m[0] > 0 ? (uint64_t)m[0] : 0;
    std::shared_ptr<const DvbSubDisplay> d = eng->dvbSubtitles().displayAt((double)clockSec);
    if (!d || d->regions.empty() || d->dispW <= 0 || d->dispH <= 0) {
        jdouble clr[3] = {0, 0, 0};
        e->SetDoubleArrayRegion(meta, 0, 3, clr);
        return 0;
    }
    m[0] = (double)d->seq; m[1] = (double)d->dispW; m[2] = (double)d->dispH;
    e->SetDoubleArrayRegion(meta, 0, 3, m);
    if (d->seq != 0 && d->seq == lastSeq) return 1;
    const uint64_t totalBytes = (uint64_t)d->dispW * (uint64_t)d->dispH * 4ULL;
    if (totalBytes > (16ULL << 20)) return 0;
    const size_t bytes = (size_t)totalBytes;
    if ((size_t)e->GetArrayLength(out) < bytes) return -(jint)bytes;
    std::vector<uint8_t> rgba;
    dvbSubComposite(*d, rgba);
    if (rgba.size() < bytes) return 0;
    // Android Bitmap.Config.ARGB_8888 expects premultiplied alpha.
    for (size_t i = 0; i < bytes; i += 4) {
        const unsigned a = rgba[i + 3];
        rgba[i]     = (uint8_t)((rgba[i] * a + 127) / 255);
        rgba[i + 1] = (uint8_t)((rgba[i + 1] * a + 127) / 255);
        rgba[i + 2] = (uint8_t)((rgba[i + 2] * a + 127) / 255);
    }
    e->SetByteArrayRegion(out, 0, (jsize)bytes, reinterpret_cast<const jbyte*>(rgba.data()));
    return (jint)bytes;
}


// ---- the user-installed add-on (docs/CODECS.md): AVS+ video and AC-3 / E-AC-3 sound from a stock FFmpeg library the user put in the add-on folder.
// Nothing is bundled. The player thread is the only caller of the open / send / read calls, so the decoders need no lock.
namespace {
std::unique_ptr<AvsPlusDecoder> gAvs(new AvsPlusDecoder);   // a closed decoder is a new one (the class cannot be assigned)
std::unique_ptr<AddonAudioDecoder> gAud(new AddonAudioDecoder);
// DRA sound (#740): the user's DRA add-on through TvDraDecoder, behind the same open / feed / read calls as the Dolby add-ons
std::unique_ptr<TvDraDecoder> gDra;
std::vector<DraPcm> gDraOut;
size_t gDraNext = 0;
struct Ac4Pcm { std::vector<float> stereo; int rate = 48000; int64_t ptsUs = INT64_MIN; };
std::unique_ptr<Ac4Decoder> gAc4;
std::deque<Ac4Pcm> gAc4Out;
std::deque<int64_t> gAc4PtsQ;

inline uint8_t clamp8(int v) { return (uint8_t)(v < 0 ? 0 : v > 255 ? 255 : v); }

// YUV 4:2:0 (limited or full range) to RGBA, BT.601 for pictures up to 576 lines and BT.709 above
bool yuvToRgba(const AvsPicture& p, uint8_t* dst) {
    const bool full = (p.format == 12);   // AV_PIX_FMT_YUVJ420P
    if (p.format != 0 && p.format != 12) return false;   // AV_PIX_FMT_YUV420P
    // a decoder's picture with a flipped or too-narrow stride would read outside its planes (#753): refuse it instead of crashing
    if (p.linesize[0] < p.w || p.linesize[1] < (p.w + 1) / 2 || p.linesize[2] < (p.w + 1) / 2) return false;
    const bool hd = p.h > 576;
    const int crv = hd ? 459 : 409, cgu = hd ? 55 : 100, cgv = hd ? 136 : 208, cbu = hd ? 541 : 516;   // x256
    for (int y = 0; y < p.h; y++) {
        const uint8_t* yp = p.data[0] + (size_t)y * p.linesize[0];
        const uint8_t* up = p.data[1] + (size_t)(y >> 1) * p.linesize[1];
        const uint8_t* vp = p.data[2] + (size_t)(y >> 1) * p.linesize[2];
        uint8_t* o = dst + (size_t)y * p.w * 4;
        for (int x = 0; x < p.w; x++) {
            const int Y = full ? yp[x] * 256 : (yp[x] - 16) * 298;
            const int U = up[x >> 1] - 128, V = vp[x >> 1] - 128;
            o[0] = clamp8((Y + crv * V + 128) >> 8);
            o[1] = clamp8((Y - cgu * U - cgv * V + 128) >> 8);
            o[2] = clamp8((Y + cbu * U + 128) >> 8);
            o[3] = 255; o += 4;
        }
    }
    return true;
}
std::string jstr(JNIEnv* e, jstring s) {
    std::string r;
    if (s) { const char* c = e->GetStringUTFChars(s, nullptr); if (c) { r = c; e->ReleaseStringUTFChars(s, c); } }
    return r;
}
} // namespace

// Is the add-on's decoder there: "avsplus" (AVS+ video), "ac3", "eac3", "dra", or "ac4" (Dolby AC-4 sound).
TFN(jboolean, nativeAddonStatus)(JNIEnv* e, jobject, jstring name) {
    const std::string n = jstr(e, name);
    avsPlusPoll();
    if (n == "dra") return cdr::draAvailable() ? JNI_TRUE : JNI_FALSE;
    if (n == "ac4") return ac4Library(!ac4Available()).hasDecoder ? JNI_TRUE : JNI_FALSE;
    return (n == "avsplus" ? avsPlusAvailable() : addonDecoderAvailable(n)) ? JNI_TRUE : JNI_FALSE;
}
TFN(jboolean, nativeAvsOpen)(JNIEnv*, jobject) { return gAvs->open() ? JNI_TRUE : JNI_FALSE; }
TFN(void, nativeAvsClose)(JNIEnv*, jobject) { gAvs.reset(new AvsPlusDecoder); }
TFN(void, nativeAvsFlush)(JNIEnv*, jobject) { if (gAvs->isOpen()) gAvs->flush(); }
// One access unit in (bytes 0..size of data, presentation time in microseconds, key frame flag).
TFN(jboolean, nativeAvsSend)(JNIEnv* e, jobject, jbyteArray data, jint size, jlong ptsUs, jboolean key) {
    if (!data || size <= 0 || !gAvs->isOpen()) return JNI_FALSE;
    const jsize n = std::min(size, e->GetArrayLength(data));
    std::vector<uint8_t> tmp((size_t)n);
    e->GetByteArrayRegion(data, 0, n, reinterpret_cast<jbyte*>(tmp.data()));
    return gAvs->send(tmp.data(), tmp.size(), ptsUs, key == JNI_TRUE) ? JNI_TRUE : JNI_FALSE;
}
// The next picture as RGBA into out; meta (3) = {width, height, pts}. The bytes copied, 0 when none is ready, -(bytes needed) when out is too small.
TFN(jint, nativeAvsFrame)(JNIEnv* e, jobject, jlongArray meta, jbyteArray out) {
    if (!meta || !out || e->GetArrayLength(meta) < 3 || !gAvs->isOpen()) return 0;
    AvsPicture p;
    if (!gAvs->receive(p) || p.w <= 0 || p.h <= 0 || !p.data[0] || !p.data[1] || !p.data[2]) return 0;
    const size_t bytes = (size_t)p.w * (size_t)p.h * 4;
    jlong m[3] = {p.w, p.h, p.pts};
    e->SetLongArrayRegion(meta, 0, 3, m);
    if ((size_t)e->GetArrayLength(out) < bytes) return -(jint)bytes;   // the picture is lost; the caller sizes the buffer from meta
    std::vector<uint8_t> rgba(bytes);
    if (!yuvToRgba(p, rgba.data())) return 0;
    e->SetByteArrayRegion(out, 0, (jsize)bytes, reinterpret_cast<const jbyte*>(rgba.data()));
    return (jint)bytes;
}

TFN(jboolean, nativeAudOpen)(JNIEnv* e, jobject, jstring name) {
    const std::string n = jstr(e, name);
    gDra.reset(); gDraOut.clear(); gDraNext = 0;
    gAc4.reset(); gAc4Out.clear(); gAc4PtsQ.clear();
    if (n == "dra") {
        std::unique_ptr<TvDraDecoder> d(new TvDraDecoder);
        if (!d->usable()) return JNI_FALSE;
        gDra = std::move(d);
        return JNI_TRUE;
    }
    if (n == "ac4") {
        std::unique_ptr<Ac4Decoder> d(new Ac4Decoder);
        d->setOutputChannels(2);
        if (!d->open()) return JNI_FALSE;
        gAc4 = std::move(d);
        return JNI_TRUE;
    }
    return gAud->open(n) ? JNI_TRUE : JNI_FALSE;
}
TFN(void, nativeAudClose)(JNIEnv*, jobject) {
    gAud.reset(new AddonAudioDecoder);
    gDra.reset(); gDraOut.clear(); gDraNext = 0;
    gAc4.reset(); gAc4Out.clear(); gAc4PtsQ.clear();
}
TFN(jboolean, nativeAudFeed)(JNIEnv* e, jobject, jbyteArray data, jint size, jlong ptsUs) {
    if (gDra) {
        if (!data || size <= 0) return JNI_FALSE;
        const jsize dn = std::min(size, e->GetArrayLength(data));
        std::vector<uint8_t> dt((size_t)dn);
        e->GetByteArrayRegion(data, 0, dn, reinterpret_cast<jbyte*>(dt.data()));
        if (gDraNext >= gDraOut.size()) { gDraOut.clear(); gDraNext = 0; }
        return gDra->feed(dt.data(), dt.size(), (double)ptsUs / 1e6, gDraOut) > 0 ? JNI_TRUE : JNI_FALSE;
    }
    if (gAc4) {
        if (!data || size <= 0) return JNI_FALSE;
        const jsize dn = std::min(size, e->GetArrayLength(data));
        std::vector<uint8_t> dt((size_t)dn);
        e->GetByteArrayRegion(data, 0, dn, reinterpret_cast<jbyte*>(dt.data()));
        gAc4PtsQ.push_back((int64_t)ptsUs);
        if (gAc4PtsQ.size() > 64) gAc4PtsQ.pop_front();
        std::vector<float> pcm;
        int ch = 0, sr = 0;
        const int frames = gAc4->decode(dt.data(), dt.size(), pcm, ch, sr);
        if (frames < 0) return JNI_FALSE;
        if (frames == 0 || pcm.empty() || ch <= 0 || sr <= 0) return JNI_TRUE;
        const int delay = std::max(0, gAc4->delayFrames());
        while (gAc4PtsQ.size() > (size_t)delay + 1) gAc4PtsQ.pop_front();
        int64_t outPts = !gAc4PtsQ.empty() ? gAc4PtsQ.front() : (int64_t)ptsUs;
        if (!gAc4PtsQ.empty()) gAc4PtsQ.pop_front();
        if (outPts != INT64_MIN && gAc4->latencySamples() > 0)
            outPts -= (int64_t)gAc4->latencySamples() * 1000000LL / sr;
        const int safeFrames = std::min(frames, (int)(pcm.size() / (size_t)ch));
        if (safeFrames <= 0) return JNI_TRUE;
        std::vector<float> stereo((size_t)safeFrames * 2);
        for (int i = 0; i < safeFrames; i++) {
            const float l = pcm[(size_t)i * (size_t)ch];
            const float r = ch >= 2 ? pcm[(size_t)i * (size_t)ch + 1] : l;
            stereo[(size_t)i * 2] = l;
            stereo[(size_t)i * 2 + 1] = r;
        }
        if (gAc4Out.size() >= 64) gAc4Out.pop_front();
        gAc4Out.push_back(Ac4Pcm{std::move(stereo), sr, outPts});
        return JNI_TRUE;
    }
    if (!data || size <= 0 || !gAud->isOpen()) return JNI_FALSE;
    const jsize n = std::min(size, e->GetArrayLength(data));
    std::vector<uint8_t> tmp((size_t)n);
    e->GetByteArrayRegion(data, 0, n, reinterpret_cast<jbyte*>(tmp.data()));
    return gAud->send(tmp.data(), tmp.size(), ptsUs) ? JNI_TRUE : JNI_FALSE;
}
// The next block of sound (interleaved stereo S16) into out; meta (2) = {sample rate, pts}. Samples copied (both channels counted), 0 when none yet, -(needed) when out is too small.
TFN(jint, nativeAudRead)(JNIEnv* e, jobject, jshortArray out, jlongArray meta) {
    if (gDra) {
        if (!out || !meta || e->GetArrayLength(meta) < 2 || gDraNext >= gDraOut.size()) return 0;
        const DraPcm& c = gDraOut[gDraNext];
        const size_t cnt = c.stereo.size();
        if ((size_t)e->GetArrayLength(out) < cnt) return -(jint)cnt;
        std::vector<jshort> sh(cnt);
        for (size_t k = 0; k < cnt; k++) { const float v = std::max(-1.0f, std::min(1.0f, c.stereo[k])); sh[k] = (jshort)(v * 32767.0f); }
        jlong m[2] = {c.rate, c.pts < 0 ? (jlong)INT64_MIN : (jlong)(c.pts * 1e6)};
        e->SetLongArrayRegion(meta, 0, 2, m);
        e->SetShortArrayRegion(out, 0, (jsize)cnt, sh.data());
        gDraNext++;
        return (jint)cnt;
    }
    if (gAc4) {
        if (!out || !meta || e->GetArrayLength(meta) < 2 || gAc4Out.empty()) return 0;
        const Ac4Pcm& c = gAc4Out.front();
        const size_t cnt = c.stereo.size();
        if ((size_t)e->GetArrayLength(out) < cnt) return -(jint)cnt;
        std::vector<jshort> sh(cnt);
        for (size_t k = 0; k < cnt; k++) { const float v = std::max(-1.0f, std::min(1.0f, c.stereo[k])); sh[k] = (jshort)(v * 32767.0f); }
        jlong m[2] = {c.rate, c.ptsUs};
        e->SetLongArrayRegion(meta, 0, 2, m);
        e->SetShortArrayRegion(out, 0, (jsize)cnt, sh.data());
        gAc4Out.pop_front();
        return (jint)cnt;
    }
    if (!out || !meta || e->GetArrayLength(meta) < 2 || !gAud->isOpen()) return 0;
    AddonPcm pcm;
    if (!gAud->receive(pcm) || pcm.samples.empty()) return 0;
    jlong m[2] = {pcm.sampleRate, pcm.pts};
    e->SetLongArrayRegion(meta, 0, 2, m);
    if ((size_t)e->GetArrayLength(out) < pcm.samples.size()) return -(jint)pcm.samples.size();
    e->SetShortArrayRegion(out, 0, (jsize)pcm.samples.size(), reinterpret_cast<const jshort*>(pcm.samples.data()));
    return (jint)pcm.samples.size();
}

// Play a transport stream file (.ts, 188 or T2-MI) through the same ring and service list as the live multiplex: the path of the file (a
// /proc/self/fd/N path of the picked document is fine), and a folder for the rebuilt stream of a T2-MI file. Returns
// {"t2mi":bool,"pid":N,"plp":N,"plps":[..],"duration":secs} or "" when the file could not be opened. Slow on a big file (one pass): call it off the UI thread.
TFN(jstring, nativeTvFileOpen)(JNIEnv* e, jobject, jstring path, jstring scratch) {
    mhegStop();
    fileStop();
    gFileGen++;
    installTap(false);
    std::string p, sc;
    if (path) { const char* c = e->GetStringUTFChars(path, nullptr); if (c) { p = c; e->ReleaseStringUTFChars(path, c); } }
    if (scratch) { const char* c = e->GetStringUTFChars(scratch, nullptr); if (c) { sc = c; e->ReleaseStringUTFChars(scratch, c); } }
    auto src = std::make_unique<TsFileSource>();
    if (!sc.empty()) src->setScratchDir(sc);
    if (p.empty() || !src->open(p)) return mkAscii(e, "");
    std::string o = std::string("{\"t2mi\":") + (src->t2mi() ? "true" : "false") + ",\"pid\":" + std::to_string(src->t2miPid()) +
                    ",\"plp\":" + std::to_string(src->t2miPlp()) + ",\"plps\":[";
    bool first = true;
    for (int v : src->t2miPlps()) { if (!first) o += ','; first = false; o += std::to_string(v); }
    o += "],\"duration\":" + num(src->duration()) + "}";
    {
        std::lock_guard<std::mutex> lk(gFile.mu);
        gFile.src = std::move(src);
        gFile.on = true;
        gFile.snapAt = {};
    }
    {
        std::lock_guard<std::mutex> lk(gRing.mu);
        gRing.clear(); gRing.seen = gRing.kept = gRing.dropped = 0;
    }
    gFile.feeder.start(gFile.src.get(), 0, fileSink);
    return mkAscii(e, o);
}

// Stop the file and go back to the live multiplex.
TFN(void, nativeTvFileClose)(JNIEnv*, jobject) {
    mhegStop();
    fileStop();
    gFileGen++;
    std::lock_guard<std::mutex> lk(gRing.mu);
    gRing.clear();
}

// A T2-MI file: play another PLP (the stream is rebuilt, one pass over the file). True when it worked.
TFN(jboolean, nativeTvFilePlp)(JNIEnv*, jobject, jint plp) {
    mhegStop();
    TsFileSource* src;
    {
        std::lock_guard<std::mutex> lk(gFile.mu);
        if (!gFile.on || !gFile.src) return JNI_FALSE;
        src = gFile.src.get();
    }
    gFile.feeder.stop();
    const bool ok = src->selectT2miPlp(plp);
    gFileGen++;
    {
        std::lock_guard<std::mutex> lk(gFile.mu);
        gFile.demux.reset(); gFile.snap = TsSnapshot(); gFile.snapAt = {};
    }
    { std::lock_guard<std::mutex> lk(gRing.mu); gRing.clear(); }
    gFile.feeder.start(src, 0, fileSink);
    return ok ? JNI_TRUE : JNI_FALSE;
}

// ---- MHEG-5 Red Button interactive TV bridge (called from TvController's background scope).
TFN(jboolean, nativeMhegStart)(JNIEnv* e, jobject, jint serviceId, jstring pids) {
    const std::string pstr = jstr(e, pids);
    std::lock_guard<std::mutex> lk(gMhegMu);
    mhegResetLocked();
    TsSnapshot snap;
    bool isFile = false;
    uint64_t fGen = 0;
    if (!mhegReadSnap(snap, isFile, fGen)) return JNI_FALSE;
    std::map<int, std::vector<DsmccFile>> rawFiles;
    if (!mhegReadFiles(isFile, rawFiles)) return JNI_FALSE;
    gMheg.serviceId = (int)serviceId;
    gMheg.fromFile = isFile;
    gMheg.fileGen = fGen;
    gMheg.onid = snap.onid;
    gMheg.tsid = snap.tsid;
    gMheg.lastPackets = snap.totalPackets;
    gMheg.lastRefresh = std::chrono::steady_clock::now();
    size_t i = 0;
    while (i < pstr.size()) {
        size_t j = pstr.find(',', i);
        if (j == std::string::npos) j = pstr.size();
        if (j > i) {
            const int pid = atoi(pstr.substr(i, j - i).c_str());
            if (pid >= 0 && pid < 8192) gMheg.pids.push_back(pid);
        }
        i = j + 1;
    }
    gMheg.hasPidFilter = !gMheg.pids.empty();
    for (const auto& kv : rawFiles) {
        if (!mhegAllowedPid(kv.first)) continue;
        for (const auto& f : kv.second) gMheg.files[mhegNormalizeKey(f.path)] = f;
    }
    if (gMheg.files.empty()) { mhegResetLocked(); return JNI_FALSE; }
    gMheg.eng.reset(new MhegEngine(mhegFetch));
    mhegSyncServices(snap);
    const uint64_t nowMs = mhegNowMs();
    bool ok = false;
    for (const char* entry : {"a", "startup", "//startup", "~//a"}) {
        if (gMheg.eng->start(entry, nowMs)) { ok = true; break; }
    }
    if (!ok) { mhegResetLocked(); return JNI_FALSE; }
    return JNI_TRUE;
}

TFN(void, nativeMhegStop)(JNIEnv*, jobject) {
    mhegStop();
}

TFN(void, nativeMhegKey)(JNIEnv*, jobject, jint code) {
    std::lock_guard<std::mutex> lk(gMhegMu);
    if (gMheg.eng && gMheg.eng->running()) gMheg.eng->key((int)code);
}

TFN(void, nativeMhegClick)(JNIEnv*, jobject, jint x, jint y) {
    std::lock_guard<std::mutex> lk(gMhegMu);
    if (gMheg.eng && gMheg.eng->running()) gMheg.eng->click((int)x, (int)y);
}

TFN(jstring, nativeMhegStep)(JNIEnv* e, jobject) {
    std::lock_guard<std::mutex> lk(gMhegMu);
    if (!gMheg.eng || !gMheg.eng->running()) {
        mhegResetLocked();
        return mkAscii(e, mhegRenderJson());
    }
    TsSnapshot snap;
    bool isFile = false;
    uint64_t fGen = 0;
    if (!mhegReadSnap(snap, isFile, fGen)) {
        mhegResetLocked();
        return mkAscii(e, mhegRenderJson());
    }
    const bool diffMux = (gMheg.fromFile != isFile) || (gMheg.fileGen != fGen) ||
                         (gMheg.onid != 0 && snap.onid != 0 && gMheg.onid != snap.onid) ||
                         (gMheg.tsid != 0 && snap.tsid != 0 && gMheg.tsid != snap.tsid) ||
                         (snap.totalPackets < gMheg.lastPackets);
    if (diffMux) {
        mhegResetLocked();
        return mkAscii(e, mhegRenderJson());
    }
    const auto now = std::chrono::steady_clock::now();
    if (now - gMheg.lastRefresh > std::chrono::seconds(1)) {
        gMheg.lastRefresh = now;
        mhegSyncServices(snap);
        std::map<int, std::vector<DsmccFile>> rawFiles;
        if (mhegReadFiles(isFile, rawFiles)) {
            std::map<std::string, DsmccFile> next;
            for (const auto& kv : rawFiles) {
                if (!mhegAllowedPid(kv.first)) continue;
                for (const auto& f : kv.second) next[mhegNormalizeKey(f.path)] = f;
            }
            bool changed = next.size() != gMheg.files.size();
            if (!changed) {
                auto aIt = next.begin(), bIt = gMheg.files.begin();
                for (; aIt != next.end(); ++aIt, ++bIt) {
                    if (aIt->first != bIt->first || aIt->second.data != bIt->second.data) { changed = true; break; }
                }
            }
            if (changed) {
                gMheg.files = std::move(next);
                gMheg.eng->invalidateFiles();
            }
        }
    }
    gMheg.eng->step(mhegNowMs());
    const std::string json = mhegRenderJson();
    if (!gMheg.eng->running()) mhegResetLocked();
    return mkAscii(e, json);
}

TFN(jbyteArray, nativeMhegBitmap)(JNIEnv* e, jobject, jstring key) {
    const std::string k = jstr(e, key);
    std::vector<uint8_t> bytes;
    {
        std::lock_guard<std::mutex> lk(gMhegMu);
        auto it = gMheg.renderedImages.find(k);
        if (it != gMheg.renderedImages.end()) bytes = it->second;
    }
    jbyteArray out = e->NewByteArray((jsize)bytes.size());
    if (out && !bytes.empty()) e->SetByteArrayRegion(out, 0, (jsize)bytes.size(), reinterpret_cast<const jbyte*>(bytes.data()));
    return out;
}
