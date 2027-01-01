// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DRM data services end to end: the generator's multiplex (audio service 0 and a packet mode data service 1 with MOT objects, TPEG frames or EPG files, segmented,
// with lost, damaged and foreign packets) through the OFDM chain into the receiver's data service view: slide show pictures with their parameters,
// broadcast website objects as text, EPG and TPEG identified, the packet counters, and the application names in the service table.
#include "dect2/drm/drm_gen.h"
#include "dect2/drm/drm_rx.h"
#include "dect2/dab/dab.h"
#include <algorithm>
#include <atomic>
#include <cstdio>
#include <functional>
#include <future>
#include <map>
#include <mutex>
#include <string>
#include <vector>
using namespace dect2;

static std::atomic<int> fails{0};
static std::mutex outMu;
#define CHECK(c, ...) do { if (!(c)) { std::lock_guard<std::mutex> lk(outMu); printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

struct Run {
    DrmDataView view;                       // the last view
    DrmEpgView epg;
    std::map<std::string, DrmSlide> slides; // every picture that came, by name
    std::vector<DrmService> services;
    DrmTelemetry tel;
    double secs = 0;
    bool done = false;
    int newSlides = 0;
};

// Runs the transmitter into the receiver until `until` is true for the view (or maxSecs of signal), looking at the data service after every chunk.
static Run run(DrmTxConfig cfg, double maxSecs, const std::function<bool(const DrmDataView&)>& until, double extraSecs = 0) {
    Run r;
    cfg.dataPacketId = 1;
    DrmTransmitter tx(cfg, nullptr);
    if (!tx.ok()) { CHECK(false, "transmitter configuration rejected"); return r; }
    DrmReceiver rx;
    rx.setSilent(true);
    rx.configure(tx.sampleRate());
    std::vector<cf32> buf;
    uint64_t lastSlide = 0;
    double t = 0, doneAt = -1;
    while (t < maxSecs) {
        buf.clear();
        tx.superFrame(buf);
        for (size_t at = 0; at < buf.size(); at += 4096) {
            const size_t n = std::min<size_t>(4096, buf.size() - at);
            rx.feed(buf.data() + at, n);
            t += (double)n / tx.sampleRate();
            int sid = 0;
            DrmSlide fresh;
            while (rx.takeSlide(sid, fresh)) { CHECK(sid == 1, "slide from service %d", sid); r.slides[fresh.name] = fresh; r.newSlides++; }
            if (rx.dataView(1, r.view)) {
                if (r.view.slide.seq != lastSlide && r.view.slide.seq > 0) lastSlide = r.view.slide.seq;
                if (doneAt < 0 && until(r.view)) { doneAt = t; r.done = true; }
            }
        }
        if (doneAt >= 0 && t >= doneAt + extraSecs) break;
    }
    r.secs = t;
    rx.dataView(1, r.view);
    rx.epgView(0, cfg.serviceId, r.epg);
    DrmTelemetry tel;
    uint64_t seq = 0;
    if (rx.telemetry(tel, seq)) { r.tel = tel; r.services = tel.services; }
    return r;
}

static std::vector<uint8_t> text(const std::string& s) { return std::vector<uint8_t>(s.begin(), s.end()); }

static DrmTxConfig base(int app, std::shared_ptr<DrmDataSource> src) {
    DrmTxConfig c;
    c.mode = 1;              // robustness mode B, 10 kHz, 64-QAM
    c.textMessage = true;
    c.dataApp = app;
    c.dataSource = std::move(src);
    c.dataPackets = 12;
    c.dataPacketLen = 45;
    return c;
}

static const DrmService* dataService(const Run& r) {
    for (const DrmService& s : r.services) if (!s.audio) return &s;
    return nullptr;
}

static void checkServiceTable(const char* what, const Run& r, const char* app) {
    const DrmService* d = dataService(r);
    CHECK(d != nullptr, "%s: no data service in the service table (%zu services)", what, r.services.size());
    if (!d) return;
    CHECK(d->appName == app, "%s: application name '%s' (expected '%s')", what, d->appName.c_str(), app);
    CHECK(d->appMode.find("packet mode, data units, packet id 1") == 0, "%s: mode text '%s'", what, d->appMode.c_str());
    CHECK(d->appDecoded && d->label == "OnAir SDR Data", "%s: decoded %d label '%s'", what, (int)d->appDecoded, d->label.c_str());
    bool audio = false;
    for (const DrmService& s : r.services) audio |= s.audio && s.label == "OnAir SDR DRM";
    CHECK(audio, "%s: the audio service is missing", what);
    CHECK(r.tel.blocksOk > 0 && r.tel.blocksOk >= 3 * r.tel.blocksBad, "%s: audio blocks %llu ok, %llu bad", what, (unsigned long long)r.tel.blocksOk, (unsigned long long)r.tel.blocksBad);
}

// ---------------------------------------------------------------- slide show

static std::vector<DrmMotObject> slides() {
    std::vector<DrmMotObject> v;
    for (int i = 1; i <= 3; i++) {
        DrmMotObject o;
        o.name = "slide" + std::to_string(i) + ".png";
        o.contentType = 2; o.subtype = 3;
        o.body = drmGenPng(32, 24, i);
        o.caption = std::string("Caption of slide ") + std::to_string(i) + " \xC3\xA9";
        o.category = i == 2 ? "Weather" : "News";
        o.categoryId = i; o.slideId = 10 + i;
        o.clickUrl = "http://example.org/" + std::to_string(i);
        o.hasTrigger = i != 3;                     // slide 1: now, slide 2: a date, slide 3: no trigger time
        o.trigMjd = i == 2 ? 61319 : 0; o.trigHour = 12; o.trigMinute = 30;
        v.push_back(o);
    }
    return v;
}

static void checkSlides(const char* what, const Run& r) {
    CHECK(r.slides.size() == 3, "%s: %zu pictures received", what, r.slides.size());
    for (int i = 1; i <= 3; i++) {
        const std::string n = "slide" + std::to_string(i) + ".png";
        auto it = r.slides.find(n);
        if (it == r.slides.end()) { CHECK(false, "%s: %s missing", what, n.c_str()); continue; }
        const DrmSlide& s = it->second;
        std::vector<uint8_t> px;
        drmGenPngPixels(32, 24, i, px);
        CHECK(s.w == 32 && s.h == 24 && s.rgba == px, "%s: %s pixels differ (%dx%d)", what, n.c_str(), s.w, s.h);
        CHECK(s.caption == std::string("Caption of slide ") + std::to_string(i) + " \xC3\xA9", "%s: %s caption '%s'", what, n.c_str(), s.caption.c_str());
        CHECK(s.category == (i == 2 ? "Weather" : "News") && s.categoryId == i && s.slideId == 10 + i, "%s: %s category '%s' %d/%d", what, n.c_str(), s.category.c_str(), s.categoryId, s.slideId);
        CHECK(s.clickUrl == "http://example.org/" + std::to_string(i), "%s: %s url '%s'", what, n.c_str(), s.clickUrl.c_str());
        CHECK(s.trigger == (i == 1 ? "now" : i == 2 ? "2026-10-06 12:30" : ""), "%s: %s trigger '%s'", what, n.c_str(), s.trigger.c_str());
        CHECK(s.type == "image/PNG" && s.bytes > 100, "%s: %s type '%s' %zu bytes", what, n.c_str(), s.type.c_str(), s.bytes);
        CHECK(s.file && *s.file == drmGenPng(32, 24, i), "%s: %s: the file is not the one sent", what, n.c_str());
    }
}

static void testSlideshowLossy() {
    DrmTxConfig c = base(0x002, makeDrmMotSource(slides(), 60, false));
    c.dataLossEvery = 89; c.dataBadCrcEvery = 131; c.dataOtherIdEvery = 53;
    const Run r = run(c, 110, [](const DrmDataView& v) { return v.slide.seq >= 3 && v.objects.size() >= 3; }, 2.0);
    CHECK(r.done, "slide show (lossy): not complete after %.0f s (pictures %zu)", r.secs, r.slides.size());
    checkSlides("slide show (lossy)", r);
    const DrmDataView& v = r.view;
    CHECK(v.appName == "MOT slide show" && v.userApp == 2 && v.decoded && v.packet && v.dataUnit && v.packetLen == 45 && v.packetId == 1, "slide show: view '%s' app %d", v.appName.c_str(), v.userApp);
    CHECK(v.lostPackets > 0 && v.unitsDropped > 0, "lost packets %llu, units dropped %llu", (unsigned long long)v.lostPackets, (unsigned long long)v.unitsDropped);
    CHECK(v.badPackets > 0, "bad CRC packets %llu", (unsigned long long)v.badPackets);
    CHECK(v.otherIdPackets > 0 && v.emptyPackets == 0, "other id %llu empty %llu", (unsigned long long)v.otherIdPackets, (unsigned long long)v.emptyPackets);
    CHECK(v.unitsOk > 50 && v.packets > v.unitsOk, "units %llu packets %llu", (unsigned long long)v.unitsOk, (unsigned long long)v.packets);
    CHECK(v.mot.objects >= 3 && v.mot.headerSegments >= 3 && v.mot.bodySegments > 30, "MOT: %llu objects, %llu header / %llu body segments", (unsigned long long)v.mot.objects, (unsigned long long)v.mot.headerSegments, (unsigned long long)v.mot.bodySegments);
    CHECK(v.objects.size() == 3, "object list: %zu", v.objects.size());
    checkServiceTable("slide show (lossy)", r, "MOT slide show");
    CHECK(r.tel.textMessage == "OnAir SDR DRM test signal", "text message '%s' next to the data service", r.tel.textMessage.c_str());
    CHECK(r.newSlides == 3 && v.slide.seq == 3, "pictures taken: %d, sequence %llu", r.newSlides, (unsigned long long)v.slide.seq);
    printf("slide show lossy: %.0f s of signal, packets %llu (lost %llu, bad CRC %llu, other id %llu), units ok %llu dropped %llu, repeats %llu\n", r.secs, (unsigned long long)v.packets,
           (unsigned long long)v.lostPackets, (unsigned long long)v.badPackets, (unsigned long long)v.otherIdPackets, (unsigned long long)v.unitsOk, (unsigned long long)v.unitsDropped, (unsigned long long)v.mot.repeats);
}

static void testSlideshowDirectory() {
    DrmTxConfig c = base(0x002, makeDrmMotSource(slides(), 70, true));
    const Run r = run(c, 80, [](const DrmDataView& v) { return v.slide.seq >= 3; }, 1.0);
    CHECK(r.done, "slide show (directory mode): not complete (pictures %zu)", r.slides.size());
    checkSlides("slide show (directory mode)", r);
    CHECK(r.view.mot.directories >= 1 && r.view.directory.size() == 3 && r.view.directory[0].name == "slide1.png", "directory: %llu, %zu entries", (unsigned long long)r.view.mot.directories, r.view.directory.size());
    CHECK(r.view.lostPackets == 0 && r.view.badPackets == 0 && r.view.unitsDropped == 0, "clean channel: lost %llu bad %llu dropped %llu", (unsigned long long)r.view.lostPackets, (unsigned long long)r.view.badPackets, (unsigned long long)r.view.unitsDropped);
}

// ---------------------------------------------------------------- broadcast website

static void testWebsite(bool directory) {
    std::vector<DrmMotObject> v;
    DrmMotObject a;
    a.name = "index.html"; a.contentType = 1; a.subtype = 2;
    a.body = text("<html><head><title>OnAir</title></head><body><h1>Hello</h1><p>Page one with an <a href=\"about.html\">about</a> link and <script>alert(1)</script>.</p></body></html>");
    DrmMotObject b;
    b.name = "about.html"; b.contentType = 1; b.subtype = 2;
    b.body = text(std::string("<html><body>") + std::string(300, 'x') + " \xE9t\xE9</body></html>");   // 8 bit text that is not UTF-8
    DrmMotObject cs;
    cs.name = "style.css"; cs.contentType = 0; cs.subtype = 0;
    cs.body = text("body { color: #123456; }\nh1 { margin: 0; }\n");
    DrmMotObject p;
    p.name = "logo.png"; p.contentType = 2; p.subtype = 3; p.body = drmGenPng(24, 16, 5);
    v = {a, b, cs, p};
    DrmTxConfig c = base(0x003, makeDrmMotSource(v, 80, directory));
    if (!directory) { c.dataLossEvery = 97; c.dataOtherIdEvery = 61; }
    const char* what = directory ? "website (directory)" : "website (lossy)";
    const Run r = run(c, 90, [](const DrmDataView& w) { return w.objects.size() >= 4; }, 1.0);
    CHECK(r.done, "%s: only %zu objects", what, r.view.objects.size());
    const DrmDataView& w = r.view;
    CHECK(w.appName == "MOT broadcast website" && w.userApp == 3 && w.decoded, "%s: '%s'", what, w.appName.c_str());
    std::map<std::string, const DrmObjectInfo*> by;
    for (const DrmObjectInfo& o : w.objects) by[o.name] = &o;
    for (const DrmMotObject& m : v) {
        auto it = by.find(m.name);
        if (it == by.end()) { CHECK(false, "%s: %s not listed", what, m.name.c_str()); continue; }
        const DrmObjectInfo& o = *it->second;
        CHECK(o.size == m.body.size(), "%s: %s size %zu (sent %zu)", what, m.name.c_str(), o.size, m.body.size());
        if (m.name == "logo.png") CHECK(!o.text && o.type == "image/PNG", "%s: logo type '%s' text %d", what, o.type.c_str(), (int)o.text);
        else CHECK(o.text, "%s: %s not shown as text", what, m.name.c_str());
    }
    if (by.count("index.html")) {
        const DrmObjectInfo& o = *by["index.html"];
        CHECK(o.type == "text/HTML" && o.content == std::string((const char*)a.body.data(), a.body.size()), "%s: index.html content '%s' type '%s'", what, o.content.c_str(), o.type.c_str());
    }
    if (by.count("about.html")) CHECK(by["about.html"]->content.find("\xC3\xA9t\xC3\xA9") != std::string::npos, "%s: Latin-1 text not turned into UTF-8", what);
    if (by.count("style.css")) CHECK(by["style.css"]->content.find("color: #123456") != std::string::npos, "%s: css content", what);
    CHECK(w.slide.seq == 0, "%s: a website must not fill the slide show", what);
    CHECK(w.website.files.size() == v.size() && w.website.revision, "%s: missing website snapshot", what);
    CHECK(w.website.expected == (directory ? v.size() : 0), "%s: website directory size", what);
    for (const auto& file : w.website.files) {
        auto src = std::find_if(v.begin(), v.end(), [&](const DrmMotObject& m) { return m.name == file.name; });
        CHECK(src != v.end() && *file.bytes == src->body, "%s: changed file %s", what, file.name.c_str());
    }
    if (directory) CHECK(w.mot.directories >= 1 && w.directory.size() == 4, "%s: directory %zu", what, w.directory.size());
    else CHECK(w.lostPackets > 0 && w.otherIdPackets > 0, "%s: lost %llu other %llu", what, (unsigned long long)w.lostPackets, (unsigned long long)w.otherIdPackets);
    checkServiceTable(what, r, "MOT broadcast website");
}

// ---------------------------------------------------------------- EPG and TPEG

class TpegSource : public DrmDataSource {
public:
    std::vector<uint8_t> nextUnit() override {
        std::vector<uint8_t> g = {0x40, 0x00};                    // data group type 0 (general data) with a CRC, no segment and no session field
        for (int f = 0; f < 2; f++) {
            const int len = 20 + 10 * f;
            for (const int v : {0xFF, 0x0F, 0, len, 0, 0, 0}) g.push_back((uint8_t)v);   // TPEG transport frame: sync word, length, header CRC (not checked), type
            for (int i = 0; i < len; i++) g.push_back((uint8_t)(n_ * 3 + i));
        }
        const uint16_t c = dab::crc16(g.data(), (int)g.size());
        g.push_back((uint8_t)(c >> 8)); g.push_back((uint8_t)c);
        n_++;
        return g;
    }
private:
    int n_ = 0;
};

static void testTpeg() {
    DrmTxConfig c = base(0x004, std::make_shared<TpegSource>());
    c.dataLossEvery = 41;
    const Run r = run(c, 60, [](const DrmDataView& v) { return v.tpegFrames >= 20; }, 0.5);
    CHECK(r.done, "TPEG: %llu frames", (unsigned long long)r.view.tpegFrames);
    const DrmDataView& v = r.view;
    CHECK(v.appName == "TPEG" && v.userApp == 4 && v.decoded, "TPEG name '%s'", v.appName.c_str());
    CHECK(v.mot.groups >= 10 && v.tpegBytes >= v.tpegFrames * 20 && v.tpegFrames >= 2 * v.mot.groups - 2 && v.tpegFrames <= 2 * v.mot.groups, "TPEG: %llu groups, %llu frames, %llu bytes", (unsigned long long)v.mot.groups, (unsigned long long)v.tpegFrames, (unsigned long long)v.tpegBytes);
    CHECK(v.objects.empty() && v.slide.seq == 0, "TPEG makes no objects");
    checkServiceTable("TPEG", r, "TPEG");
}

static void testEpg() {
    std::vector<DrmMotObject> v;
    DrmMotObject a;
    a.name = "20261007_E1C0A1.xml"; a.contentType = 0; a.subtype = 0;
    a.body = text("<?xml version=\"1.0\" encoding=\"UTF-8\"?><epg xmlns=\"http://www.worlddab.org/schemas/epgSchedule/14\"><schedule><programme shortId=\"1\"/></schedule></epg>");
    DrmMotObject b;
    b.name = "SI_E1C0A1.bin"; b.contentType = 0; b.subtype = 0;
    for (int i = 0; i < 150; i++) b.body.push_back((uint8_t)(i * 5 + 1));   // binary coded: listed only
    v = {a, b};
    DrmTxConfig c = base(0x007, makeDrmMotSource(v, 64, false));
    const Run r = run(c, 60, [](const DrmDataView& w) { return w.objects.size() >= 2; }, 0.5);
    CHECK(r.done, "EPG: %zu objects", r.view.objects.size());
    const DrmDataView& w = r.view;
    CHECK(w.appName == "EPG" && w.userApp == 7 && w.decoded, "EPG name '%s'", w.appName.c_str());
    bool xml = false, bin = false;
    for (const DrmObjectInfo& o : w.objects) {
        if (o.name == "20261007_E1C0A1.xml") xml = o.note == "XML in the clear" && o.text && o.size == a.body.size() && o.content.find("<programme shortId=\"1\"/>") != std::string::npos;
        if (o.name == "SI_E1C0A1.bin") bin = o.note == "binary coded, not decoded" && !o.text && o.size == 150;
    }
    CHECK(xml && bin, "EPG objects: xml %d binary %d", (int)xml, (int)bin);
    checkServiceTable("EPG", r, "EPG");
}

static void testBinaryEpg() {
    // TS 102 371: binary SI, a programme schedule scoped to DRM service e12345, and a logo referenced by name.
    const DrmMotObject logo = slides().front();
    DrmMotObject si;
    si.name = "service.EIB"; si.contentType = 7;
    si.body = {0x03, 47, 0x26, 45, 0x28, 43,
               0x29, 5, 0x80, 3, 0xe1, 0x23, 0x45,
               0x11, 7, 1, 5, 'R', 'a', 'd', 'i', 'o',
               0x13, 25, 0x2b, 23, 0x82, 10, 's','l','i','d','e','1','.','p','n','g',
               0x83, 1, 0x06, 0x84, 2, 0, 32, 0x85, 2, 0, 24};
    DrmMotObject programme;
    programme.name = "guide.EHB"; programme.contentType = 7; programme.subtype = 1;
    programme.body = {0x02, 38, 0x21, 36,
                      0x24, 7, 0x25, 5, 0x80, 3, 0xe1, 0x23, 0x45,
                      0x1c, 25, 0x81, 3, 0, 0, 1,
                      0x11, 4, 1, 2, 'P', 'M',
                      0x19, 12, 0x2c, 10, 0x80, 4, 0x33, 0xbf, 0xc4, 0x40, 0x81, 2, 0x0e, 0x10};
    DrmMotObject xml;
    xml.name = "guide.xml";
    xml.body = text("<?xml version=\"1.0\"?><epg><schedule><programme shortId=\"2\"/></schedule></epg>");
    DrmTxConfig c = base(0x007, makeDrmMotSource({si, programme, logo, xml}, 64, true));
    // A second Type 5 on short ID 1, stream 1, for packet ID 2. It must not reset packet ID 1.
    c.extraEntities.push_back({5, {0x50, 0xe1, 45, 0x05, 0xe0}});
    const Run r = run(c, 90, [](const DrmDataView& w) { return w.objects.size() >= 4; }, 1.5);
    CHECK(r.epg.expectedObjects == 4 && r.epg.receivedObjects == 4, "EPG carousel %d/%d", r.epg.receivedObjects, r.epg.expectedObjects);
    CHECK(r.epg.serviceName == "Radio" && r.epg.logo == logo.body, "EPG service '%s' and logo (%zu bytes)",
          r.epg.serviceName.c_str(), r.epg.logo.size());
    CHECK(r.epg.programmes.size() == 1, "EPG programmes %zu", r.epg.programmes.size());
    if (!r.epg.programmes.empty()) {
        const auto& p = r.epg.programmes.front();
        CHECK(p.title == "PM" && p.duration == 3600 && p.start == 1071766800, "EPG '%s' at %lld, %d seconds",
              p.title.c_str(), (long long)p.start, p.duration);
    }
}

// single packets (not data units) are named, not decoded
static void testSinglePackets() {
    DrmTxConfig c = base(0x002, makeDrmMotSource(slides(), 60, false));
    c.dataUnitMode = false;
    const Run r = run(c, 25, [](const DrmDataView& v) { return v.packetLen == 45 && v.shortId == 1 && v.seq > 3; }, 3.0);
    const DrmDataView& v = r.view;
    CHECK(v.appName == "MOT slide show" && !v.decoded && v.packets == 0 && v.slide.seq == 0 && v.objects.empty(), "single packets: '%s' decoded %d packets %llu", v.appName.c_str(), (int)v.decoded, (unsigned long long)v.packets);
    CHECK(v.modeText.find("single packets: not decoded") != std::string::npos, "mode text '%s'", v.modeText.c_str());
}

static void testWebsiteBudget() {
    DrmDataService svc;
    drm::SdcApp app;
    app.present = true; app.shortId = 1; app.streamId = 1; app.packet = true; app.dataUnit = true;
    app.packetId = 1; app.packetLen = 45; app.domain = drm::kAppDomainDab;
    app.appData = {0x00, 0x03};
    svc.configure(app);

    std::vector<DrmMotObject> v;
    DrmMotObject home;
    home.name = "index.html"; home.contentType = 1; home.subtype = 2;
    home.body = text("<html><body><h1>Home</h1></body></html>");
    DrmMotObject about;
    about.name = "about.html"; about.contentType = 1; about.subtype = 2;
    about.body = text("<html><body><p>About</p></body></html>");
    v.push_back(home);
    v.push_back(about);
    for (int i = 0; i < 5; ++i) {
        DrmMotObject img;
        img.name = "big" + std::to_string(i) + ".png";
        img.contentType = 2; img.subtype = 3;
        img.body.assign(900u << 10, (uint8_t)('A' + i));
        v.push_back(std::move(img));
    }

    // Feed through MOT header mode with 512-byte segments to exceed the 4 MiB website budget quickly.
    auto src = makeDrmMotSource(v, 512, false);
    DrmDataView view;
    bool sawAll = false;
    for (int i = 0; i < 20000; ++i) {
        auto g = src->nextUnit();
        svc.unit(g.data(), g.size());
        if (i % 500 == 0) {
            svc.fill(view);
            if (view.mot.objects >= v.size()) { sawAll = true; break; }
        }
    }
    svc.fill(view);
    CHECK(sawAll, "website budget: only %llu MOT objects decoded", (unsigned long long)view.mot.objects);
    size_t totalBytes = 0;
    bool hasHome = false, hasAbout = false;
    for (const auto& f : view.website.files) {
        totalBytes += f.bytes->size();
        if (f.name == "index.html") hasHome = true;
        if (f.name == "about.html") hasAbout = true;
    }
    CHECK(totalBytes <= (4u << 20), "website budget exceeded: %zu bytes", totalBytes);
    CHECK(hasHome && hasAbout && view.website.hasHtmlPage(), "website budget evicted HTML pages (home %d about %d)", (int)hasHome, (int)hasAbout);

    // Non-HTML asset that cannot fit without evicting HTML must not discard existing CSS.
    DrmDataService svc2;
    svc2.configure(app);
    std::vector<DrmMotObject> v2;
    for (int i = 0; i < 4; ++i) {
        DrmMotObject page;
        page.name = "p" + std::to_string(i) + ".html";
        page.contentType = 1; page.subtype = 2;
        page.body.assign(900u << 10, 'p');
        v2.push_back(std::move(page));
    }
    DrmMotObject css;
    css.name = "style.css"; css.contentType = 0; css.subtype = 0;
    css.body = text("body { color: #111; }");
    v2.push_back(css);
    DrmMotObject huge;
    huge.name = "huge.png"; huge.contentType = 2; huge.subtype = 3;
    huge.body.assign(900u << 10, 'h');
    v2.push_back(huge);
    auto src2 = makeDrmMotSource(v2, 512, false);
    DrmDataView view2;
    for (int i = 0; i < 20000; ++i) {
        auto g = src2->nextUnit();
        svc2.unit(g.data(), g.size());
        if (i % 500 == 0) {
            svc2.fill(view2);
            if (view2.mot.objects >= v2.size()) break;
        }
    }
    svc2.fill(view2);
    bool keptCss = false, keptHuge = false;
    for (const auto& f : view2.website.files) {
        if (f.name == "style.css") keptCss = true;
        if (f.name == "huge.png") keptHuge = true;
    }
    CHECK(keptCss && !keptHuge, "website budget dropped CSS or kept oversized non-HTML (css %d huge %d)", (int)keptCss, (int)keptHuge);

    // Path validation in hasHtmlPage() matches Android DrmWebsite.valid().
    DrmWebsite ws;
    auto dummy = std::make_shared<const std::vector<uint8_t>>(text("x"));
    ws.files = {{1, "/index.html", dummy}};
    CHECK(!ws.hasHtmlPage(), "hasHtmlPage accepted leading slash");
    ws.files = {{1, "../index.html", dummy}};
    CHECK(!ws.hasHtmlPage(), "hasHtmlPage accepted parent traversal");
    ws.files = {{1, "sub/\xE6\xB5\x8B\xE8\xAF\x95.html", dummy}};
    CHECK(ws.hasHtmlPage(), "hasHtmlPage rejected valid UTF-8 subpath");
}

static void testWebPageText() {
    const std::string bigStyle = "<html><head><style>" + std::string(20u << 10, ' ') +
                                 "body { color: #112233; }</style></head><body><p>After style</p></body></html>";
    const std::string bigOut = drmWebPageText((const uint8_t*)bigStyle.data(), bigStyle.size());
    CHECK(bigOut.find("After style") != std::string::npos, "pageText: big style hid body ('%s')", bigOut.c_str());
    CHECK(bigOut.find("#112233") == std::string::npos, "pageText: style leaked into output");

    const std::string noCloseHead = "<html><head><title>News</title><body><p>Hello</p></body></html>";
    const std::string noCloseOut = drmWebPageText((const uint8_t*)noCloseHead.data(), noCloseHead.size());
    CHECK(noCloseOut.find("Hello") != std::string::npos && noCloseOut.find("News") == std::string::npos,
          "pageText: omitted </head> gave '%s'", noCloseOut.c_str());

    const std::string scriptInHead = "<html><head><script>var s=\"<body>\";</script><title>Hidden</title><body><p>Shown</p></body></html>";
    const std::string scriptOut = drmWebPageText((const uint8_t*)scriptInHead.data(), scriptInHead.size());
    CHECK(scriptOut.find("Shown") != std::string::npos && scriptOut.find("Hidden") == std::string::npos,
          "pageText: script in head gave '%s'", scriptOut.c_str());

    const std::string latin1 = "<html><body>\xE9t\xE9</body></html>";
    const std::string latin1Out = drmWebPageText((const uint8_t*)latin1.data(), latin1.size());
    CHECK(latin1Out.find("\xC3\xA9t\xC3\xA9") != std::string::npos, "pageText: Latin-1 gave '%s'", latin1Out.c_str());

    const std::string scriptLt = "<script>if (a < b) f()</script><p>News</p>";
    const std::string scriptLtOut = drmWebPageText((const uint8_t*)scriptLt.data(), scriptLt.size());
    CHECK(scriptLtOut.find("News") != std::string::npos, "pageText: '<' inside script hid body ('%s')", scriptLtOut.c_str());

    const std::string styleLt = "<style>/* < */ body{}</style><p>Styled</p>";
    const std::string styleLtOut = drmWebPageText((const uint8_t*)styleLt.data(), styleLt.size());
    CHECK(styleLtOut.find("Styled") != std::string::npos, "pageText: '<' inside style hid body ('%s')", styleLtOut.c_str());
}

static void testWebsiteServicePriority() {
    DrmMotObject home;
    home.name = "index.html"; home.contentType = 1; home.subtype = 2;
    home.body = text("<html><body>Ready site</body></html>");
    DrmTxConfig c = base(0x003, makeDrmMotSource({home}, 80, false));
    // Add an unready BWS service on a lower map key (shortId 0, streamId 0, packetId 0).
    drm::SdcApp unready;
    unready.present = true; unready.shortId = 0; unready.streamId = 0;
    unready.packet = true; unready.dataUnit = false; unready.packetId = 0; unready.packetLen = 45;
    unready.domain = drm::kAppDomainDab;
    unready.appData = {0x00, 0x03};
    c.extraEntities.push_back({5, drm::sdcEntityApp(unready)});

    DrmTransmitter tx(c, nullptr);
    if (!tx.ok()) { CHECK(false, "website priority: transmitter rejected"); return; }
    DrmReceiver rx;
    rx.setSilent(true);
    rx.configure(tx.sampleRate());
    std::vector<cf32> buf;
    DrmWebsite site;
    bool ok = false;
    double t = 0;
    while (t < 60.0 && !ok) {
        buf.clear();
        tx.superFrame(buf);
        for (size_t at = 0; at < buf.size(); at += 4096) {
            const size_t n = std::min<size_t>(4096, buf.size() - at);
            rx.feed(buf.data() + at, n);
            t += (double)n / tx.sampleRate();
            if (rx.website(site) && site.hasHtmlPage()) { ok = true; break; }
        }
    }
    CHECK(ok, "website priority: unready lower-key BWS shadowed ready website");
}

static void testWebPageBlocks() {
    const std::string html =
        "<html><head><img src=\"ignored.png\"></head><body>"
        "<p>Hello</p>"
        "<img data-src=\"wrong.png\" src=\"./logo-320x240.png?v=1#top\" alt=\"Station &amp; Logo\"/>"
        "<img src='../pic.jpg' alt='Relative'>"
        "<img src=\"https://example.com/x.png\">"
        "<img src=\"data:image/png;base64,AA==\">"
        "<img src=\"../../escape.png\">"
        "<script><img src=\"in-script.png\"></script>"
        "<p>Footer</p>"
        "<p>CellA</td><a>Link</a></p>"
        "</body></html>";
    const auto blocks = drmWebPageBlocks(reinterpret_cast<const uint8_t*>(html.data()), html.size(), "news/index.html");
    CHECK(blocks.size() == 4, "web blocks count: expected 4, got %zu", blocks.size());
    if (blocks.size() == 4) {
        CHECK(blocks[0].kind == DrmWebBlock::Text && blocks[0].text == "Hello", "block 0 text mismatch: '%s'", blocks[0].text.c_str());
        CHECK(blocks[1].kind == DrmWebBlock::Image && blocks[1].src == "news/logo-320x240.png" && blocks[1].text == "Station & Logo",
              "block 1 img mismatch: src='%s' alt='%s'", blocks[1].src.c_str(), blocks[1].text.c_str());
        CHECK(blocks[2].kind == DrmWebBlock::Image && blocks[2].src == "pic.jpg" && blocks[2].text == "Relative",
              "block 2 img mismatch: src='%s' alt='%s'", blocks[2].src.c_str(), blocks[2].text.c_str());
        CHECK(blocks[3].kind == DrmWebBlock::Text && blocks[3].text.find("Footer") != std::string::npos &&
              blocks[3].text.find("CellA Link") != std::string::npos, "block 3 text mismatch: '%s'", blocks[3].text.c_str());
    }
    const std::string wsImg = "<img src=\"" + std::string(10000, ' ') + "x.png\">";
    const auto wsBlocks = drmWebPageBlocks(reinterpret_cast<const uint8_t*>(wsImg.data()), wsImg.size(), "index.html");
    CHECK(wsBlocks.size() == 1 && wsBlocks[0].src == "x.png", "leading-whitespace src trimmed in O(n)");
    const std::string tooLong = "<img src=\"" + std::string(600, 'a') + ".png\">";
    CHECK(drmWebPageBlocks(reinterpret_cast<const uint8_t*>(tooLong.data()), tooLong.size(), "index.html").empty(),
          "overlong src rejected");
    const std::string selfClose = "<html><head><title>T</title></head><body>Hi<br/>There<img src=\"a.png\"/></body></html>";
    const auto scBlocks = drmWebPageBlocks(reinterpret_cast<const uint8_t*>(selfClose.data()), selfClose.size(), "index.html");
    CHECK(scBlocks.size() == 2 && scBlocks[0].text == "Hi\nThere" && scBlocks[1].src == "a.png", "closing/self-closing tags");
    std::string many;
    for (int i = 0; i < 40; ++i) many += "<img src=\"p" + std::to_string(i) + ".png\">";
    const auto capped = drmWebPageBlocks(reinterpret_cast<const uint8_t*>(many.data()), many.size(), "index.html");
    CHECK(capped.size() == 32, "image block cap expected 32, got %zu", capped.size());

    const uint8_t pngMagic[] = {0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A};
    const uint8_t jpgMagic[] = {0xFF, 0xD8, 0xFF, 0xE0, 0, 16, 'J', 'F'};
    const uint8_t gifMagic[] = {'G', 'I', 'F', '8', '9', 'a', 1, 0};
    const uint8_t bmpMagic[] = {'B', 'M', 0, 0, 0, 0, 0, 0};
    CHECK(drmWebImageSubtype("x.bin", pngMagic, sizeof pngMagic) == 3, "png magic");
    CHECK(drmWebImageSubtype("x.bin", jpgMagic, sizeof jpgMagic) == 1, "jpg magic");
    CHECK(drmWebImageSubtype("x.bin", gifMagic, sizeof gifMagic) == 0, "gif magic");
    CHECK(drmWebImageSubtype("x.bin", bmpMagic, sizeof bmpMagic) == 2, "bmp magic");
    CHECK(drmWebImageSubtype("logo-320x240.PNG", nullptr, 0) == 3, "png ext fallback");
    CHECK(drmWebImageSubtype("photo.jpeg", nullptr, 0) == 1, "jpeg ext fallback");
    CHECK(drmWebImageSubtype("index.html", nullptr, 0) == -1, "html subtype -1");
}

int main() {
    std::vector<std::future<void>> jobs;
    jobs.push_back(std::async(std::launch::async, testSlideshowLossy));
    jobs.push_back(std::async(std::launch::async, testSlideshowDirectory));
    jobs.push_back(std::async(std::launch::async, [] { testWebsite(false); }));
    jobs.push_back(std::async(std::launch::async, [] { testWebsite(true); }));
    jobs.push_back(std::async(std::launch::async, testWebsiteBudget));
    jobs.push_back(std::async(std::launch::async, testWebPageText));
    jobs.push_back(std::async(std::launch::async, testWebPageBlocks));
    jobs.push_back(std::async(std::launch::async, testWebsiteServicePriority));
    jobs.push_back(std::async(std::launch::async, testTpeg));
    jobs.push_back(std::async(std::launch::async, testEpg));
    jobs.push_back(std::async(std::launch::async, testBinaryEpg));
    jobs.push_back(std::async(std::launch::async, testSinglePackets));
    for (auto& j : jobs) j.get();
    if (fails) { printf("%d failures\n", (int)fails.load()); return 1; }
    printf("drm data ok\n");
    return 0;
}
