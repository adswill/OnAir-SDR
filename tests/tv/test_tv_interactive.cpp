// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Interactive data services (UK Freeview service_type 0x0C, red button streams of TV services), hand-built sections, no broadcast material:
// the PMT streams of the AIT and the DSM-CC carousel, the AIT (HbbTV broadband and carousel applications, common and per-application transport
// descriptors, launch URLs), the object carousel through TsDemux, and what its files are (MHEG-5, PNG, JPEG, MPEG-2 I-frame, HTML) with their text.
#include "dect2/dvbs/dvbs_ip.h"
#include "dect2/tv/ts.h"
#include "mheg_gen.h"
#include <cstring>
using namespace dect2;
using mhegtest::bytes;
using mhegtest::cons;
using mhegtest::prim;
#include "../common/test_util.h"

static void put(std::vector<uint8_t>& o, std::initializer_list<int> v) { for (int x : v) o.push_back((uint8_t)x); }
static void put(std::vector<uint8_t>& o, const std::string& s) { o.insert(o.end(), s.begin(), s.end()); }
// a descriptor: tag, length, body
static std::vector<uint8_t> desc(int tag, const std::vector<uint8_t>& body) { std::vector<uint8_t> o = {(uint8_t)tag, (uint8_t)body.size()}; o.insert(o.end(), body.begin(), body.end()); return o; }
static std::vector<uint8_t> cat(std::initializer_list<std::vector<uint8_t>> v) { std::vector<uint8_t> o; for (const auto& x : v) o.insert(o.end(), x.begin(), x.end()); return o; }
// a 12 bit length with the reserved bits set, then the bytes
static void loop(std::vector<uint8_t>& o, const std::vector<uint8_t>& b) { put(o, {0xF0 | (int)(b.size() >> 8), (int)(b.size() & 0xFF)}); o.insert(o.end(), b.begin(), b.end()); }
// the section_length filled in and the CRC_32 appended
static std::vector<uint8_t> section(std::vector<uint8_t> s) {
    const size_t sl = s.size() - 3 + 4;
    s[1] = (uint8_t)(0xB0 | (sl >> 8)); s[2] = (uint8_t)sl;
    const uint32_t crc = mpegCrc32(s.data(), (int)s.size());
    put(s, {(int)(crc >> 24), (int)((crc >> 16) & 255), (int)((crc >> 8) & 255), (int)(crc & 255)});
    return s;
}
static void feed(TsDemux& d, int pid, const std::vector<uint8_t>& sec, std::map<int, uint8_t>& cc) {
    for (const auto& p : dvbsip::packetizeSection((uint16_t)pid, cc[pid], sec)) d.feed(p.data());
}

static std::vector<uint8_t> httpTransport(int label, const std::string& base) { std::vector<uint8_t> b = {0x00, 0x03, (uint8_t)label, (uint8_t)base.size()}; put(b, base); b.push_back(0); return desc(0x02, b); }
static std::vector<uint8_t> appDescriptor(int label) { return desc(0x00, {5, 0x00, 0x00, 1, 1, 1, 0xFF, 1, (uint8_t)label}); }
static std::vector<uint8_t> appName(const std::string& n) { std::vector<uint8_t> b = {'e', 'n', 'g', (uint8_t)n.size()}; put(b, n); return desc(0x01, b); }
static std::vector<uint8_t> application(int appId, int control, const std::vector<uint8_t>& descriptors) {
    std::vector<uint8_t> o = {0, 0, 0, 0x17, (uint8_t)(appId >> 8), (uint8_t)appId, (uint8_t)control};
    loop(o, descriptors);
    return o;
}

int main() {
    // ---- PMT of a data service: the AIT on 0x0300, an object carousel on 0x0301, private sections without signalling on 0x0302
    std::vector<uint8_t> pmt = {0x02, 0, 0, 0x10, 0x64, 0xC1, 0, 0, 0xFF, 0xFF, 0xF0, 0x00};
    put(pmt, {0x05, 0xE3, 0x00}); loop(pmt, desc(0x6F, {0x00, 0x10, 0xE1}));
    put(pmt, {0x0B, 0xE3, 0x01}); loop(pmt, cat({desc(0x52, {0x0A}), desc(0x13, {0, 0, 0, 7}), desc(0x66, {0x01, 0x06, 0x01, 0x01})}));
    put(pmt, {0x05, 0xE3, 0x02}); loop(pmt, {});
    pmt = section(pmt);
    PmtSignalling sig;
    CHECK(parsePmtSignalling(pmt.data(), (int)pmt.size(), sig) && sig.data.size() == 2, "the AIT and the carousel are found in the PMT (%zu)", sig.data.size());
    if (sig.data.size() == 2) {
        const PmtData& a = sig.data[0], & c = sig.data[1];
        CHECK(a.ait && !a.carousel && a.esPid == 0x0300 && a.appTypes == std::vector<int>{0x0010}, "AIT stream: HbbTV on PID 0x0300");
        CHECK(c.carousel && !c.ait && c.esPid == 0x0301 && c.componentTag == 0x0A && c.hasCarouselId && c.carouselId == 7 && c.dataBroadcastId == 0x0106, "carousel stream: tag, carousel id, MHEG-5");
        CHECK(!strcmp(dataBroadcastIdName(c.dataBroadcastId), "MHEG-5"), "data broadcast id name");
    }
    PmtSignalling cut;
    for (size_t n = 0; n < pmt.size(); n++) parsePmtSignalling(pmt.data(), (int)n, cut);   // truncated sections: no read past the end (sanitizer builds)

    // ---- AIT: the HTTP transport (label 1) in the common loop; one broadband application, one from the carousel (label 2), one that prefers
    // the carousel and has the HTTP transport as its second choice
    const std::vector<uint8_t> carouselTransport = desc(0x02, {0x00, 0x01, 2, 0x7F, 0x0A});
    std::vector<uint8_t> ait = {0x74, 0, 0, 0x00, 0x10, 0xC5, 0, 0};
    loop(ait, httpTransport(1, "https://hbbtv.example.test/app/"));
    loop(ait, cat({application(0x0A, 1, cat({appDescriptor(1), appName("Red Button"), desc(0x15, bytes("index.html?ch=100"))})),
                   application(0x0B, 2, cat({appDescriptor(2), carouselTransport, appName("Guide"), desc(0x15, bytes("startup"))})),
                   application(0x0C, 7, cat({desc(0x00, {5, 0x00, 0x00, 1, 1, 1, 0xFF, 1, 2, 1}), carouselTransport, desc(0x15, bytes("a"))}))}));
    ait = section(ait);

    // ---- the carousel: an MHEG-5 scene, pictures and a page
    const std::string longText(65, 'x');   // its BER length byte is 'A': it must not show up in the text
    const std::vector<uint8_t> scene = mhegEncode(cons(2, 1, {prim(0, 4, bytes("Hello Freeview")), prim(0, 2, {0x01, 0x2C}), prim(0, 4, bytes(longText)), prim(0, 4, bytes("caf\xC3\xA9 100"))}));
    std::vector<uint8_t> png = {0x89, 'P', 'N', 'G', 13, 10, 26, 10, 0, 0, 0, 13}, jpg = {0xFF, 0xD8, 0xFF, 0xE0, 0, 16, 'J', 'F', 'I', 'F'}, still = {0, 0, 1, 0xB3, 0x2D, 0x02, 0x40, 0x33};
    const std::vector<DsmccTestFile> files = {{"startup", scene}, {"img/logo.png", png}, {"img/photo.jpg", jpg}, {"img/bg.mpg", still}, {"web/index.html", bytes("<!DOCTYPE html><html><body>Channel 100</body></html>")}, {"info.txt", bytes("Accessible TV Guide")}};
    const auto carousel = buildObjectCarousel(files, 7, 180, true);

    TsDemux d;
    std::map<int, uint8_t> cc;
    feed(d, 0, section({0x00, 0, 0, 0x00, 0x07, 0xC1, 0, 0, 0x10, 0x64, 0xE1, 0x00}), cc);   // PAT: service 0x1064 on PMT PID 0x0100
    feed(d, 0x0100, pmt, cc);
    feed(d, 0x0300, ait, cc);
    for (int round = 0; round < 2; round++) for (const auto& s : carousel) feed(d, 0x0301, s, cc);
    const TsSnapshot snap = d.snapshot();
    CHECK(snap.services.size() == 1 && snap.services[0].interactive.size() == 2, "the service carries its interactive streams");
    CHECK(snap.data && snap.data->ait.size() == 1 && snap.data->ait[0].pid == 0x0300 && snap.data->ait[0].appType == 0x0010 && snap.data->ait[0].apps.size() == 3, "the AIT with its three applications");
    if (snap.data && snap.data->ait.size() == 1 && snap.data->ait[0].apps.size() == 3) {
        const auto& apps = snap.data->ait[0].apps;
        CHECK(apps[0].name == "Red Button" && apps[0].appId == 0x0A && apps[0].orgId == 0x17 && apps[0].controlName == "autostart", "broadband application: name, ids, control code");
        CHECK(aitLaunchUrl(apps[0]) == "https://hbbtv.example.test/app/index.html?ch=100" && aitUrlIsWeb(aitLaunchUrl(apps[0])), "launch URL: %s", aitLaunchUrl(apps[0]).c_str());
        CHECK(apps[1].name == "Guide" && apps[1].controlName == "present" && apps[1].componentTag == 0x0A && aitLaunchUrl(apps[1]) == "startup", "carousel application: component tag and path (%s)", aitLaunchUrl(apps[1]).c_str());
        CHECK(apps[2].componentTag == 0x0A && apps[2].baseUrl.empty() && apps[2].controlName == "disabled", "the first transport label of an application wins");
        CHECK(!aitUrlIsWeb(aitLaunchUrl(apps[1])), "a carousel path is not a web address");
    }
    CHECK(snap.carousels && snap.carousels->size() == 1 && (*snap.carousels)[0].pid == 0x0301 && (*snap.carousels)[0].files.size() == files.size(), "the carousel of the service's PMT stream");
    const auto got = d.carouselFiles(1u << 20);
    const auto it = got.find(0x0301);
    CHECK(it != got.end() && it->second.size() == files.size(), "all files of the carousel are complete");
    if (it != got.end()) {
        std::map<std::string, std::string> kind;
        for (const DsmccFile& f : it->second) kind[f.path] = mhegAssetKind(f.data.data(), f.data.size());
        CHECK(kind["startup"] == "MHEG-5" && kind["img/logo.png"] == "PNG" && kind["img/photo.jpg"] == "JPEG" && kind["img/bg.mpg"] == "MPEG-2 I-frame" && kind["web/index.html"] == "HTML" && kind["info.txt"] == "text", "what the files are");
        const DsmccFile* app = mhegFindFile(it->second, "startup");
        CHECK(app != nullptr, "the start-up file");
        if (app) CHECK(mhegStrings(app->data.data(), app->data.size()) == std::vector<std::string>({"Hello Freeview", longText, "caf\xC3\xA9 100"}), "the text of the MHEG-5 file, value by value");
    }

    // ---- an AIT in two sections lists the applications of both; a new version replaces them all
    {
        auto aitSection = [&](int version, int sec, int last, int appId) {
            std::vector<uint8_t> t = {0x74, 0, 0, 0x00, 0x10, (uint8_t)(0xC1 | version << 1), (uint8_t)sec, (uint8_t)last};
            loop(t, {});
            loop(t, application(appId, 2, cat({appDescriptor(1), httpTransport(1, "http://two.example.test/"), desc(0x15, bytes("p"))})));
            return section(t);
        };
        auto appsOn = [&](int pid) { const TsSnapshot sn = d.snapshot(); std::vector<int> ids; if (sn.data) for (const auto& t : sn.data->ait) if (t.pid == pid) for (const auto& ap : t.apps) ids.push_back(ap.appId); return ids; };
        feed(d, 0x0304, aitSection(3, 1, 1, 0x22), cc);
        feed(d, 0x0304, aitSection(3, 0, 1, 0x21), cc);
        feed(d, 0x0304, aitSection(3, 1, 1, 0x22), cc);
        CHECK(appsOn(0x0304) == std::vector<int>({0x21, 0x22}), "both sections of the AIT, in section order");
        feed(d, 0x0304, aitSection(4, 0, 0, 0x23), cc);
        CHECK(appsOn(0x0304) == std::vector<int>({0x23}), "a new version replaces the sections of the old one");
        std::vector<uint8_t> none = {0x74, 0, 0, 0x00, 0x10, 0xC1 | 5 << 1, 0, 0};
        loop(none, {}); loop(none, {});
        feed(d, 0x0304, section(none), cc);
        CHECK(appsOn(0x0304).empty(), "an AIT without applications withdraws the ones before it");
    }
    const std::vector<uint8_t> sps = {0, 0, 0, 1, 0x67, 0x64, 0x00, 0x28}, aud = {0, 0, 1, 0x09, 0xF0}, slice = {0, 0, 1, 0x41, 0x9A};
    CHECK(!strcmp(mhegAssetKind(sps.data(), sps.size()), "H.264 I-frame") && !strcmp(mhegAssetKind(aud.data(), aud.size()), "H.264 I-frame") && !strcmp(mhegAssetKind(slice.data(), slice.size()), "binary"), "H.264 stills by their first NAL unit");

    // ---- text of a file that is not MHEG-5; addresses that must never reach the system's browser
    const std::vector<uint8_t> bin = {0x00, 'a', 'b', 0x01, 'T', 'e', 'x', 't', 0xC3, 0xA9, 0xFF, 'l', 'o', 'n', 'g', 'e', 'r', 0xC3};
    CHECK(mhegStrings(bin.data(), bin.size()) == std::vector<std::string>({"Text\xC3\xA9", "longer"}), "text runs of a binary file");
    CHECK(mhegStrings(nullptr, 0).empty() && !strcmp(mhegAssetKind(nullptr, 0), "binary"), "an empty file");
    for (const char* bad : {"file:///etc/passwd", "javascript:alert(1)", "http://a b", "https://x/\"$(id)\"", "https://x/`id`", "https://x/\n", "ftp://x/", "HTTP", "", "calc.exe", "https://x/\xC3\xA9"})
        CHECK(!aitUrlIsWeb(bad), "refused: %s", bad);
    CHECK(aitUrlIsWeb("http://example.test/") && aitUrlIsWeb("https://example.test/a?b=c&d=%20#e"), "plain web addresses pass");
    return testSummary("tv_interactive");
}
