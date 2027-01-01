// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Own pictures: SSDV, and the satellite picture formats Meteor-M LRPT, HRPT / AHRPT and GOES HRIT
#include "tx_own.h"
#include "dect2/goes/goes_gen.h"
#include "dect2/goes/goes_rx.h"
#include "dect2/ham/ham_sstv.h"
#include "dect2/hrpt/hrpt_gen.h"
#include "dect2/hrpt/hrpt_rx.h"
#include "dect2/hrpt/hrpt_tel.h"
#include "dect2/meteor/meteor_gen.h"
#include "dect2/meteor/meteor_proto.h"
#include "dect2/meteor/meteor_rx.h"
#include "dect2/ssdv/ssdv_gen.h"
#include "dect2/ssdv/ssdv_proto.h"
#include "dect2/ssdv/ssdv_rx.h"
#include <algorithm>
#include <cmath>

namespace dect2::txown {
namespace {

void ssdvRows(std::vector<TxParamDef>& v) {
    v.push_back(text("ssdv.call", "Callsign", "In every packet, up to 6 characters.", TxPField::Callsign));
    v.push_back(file("ssdv.file", "Picture", "A JPEG, PNG, BMP, GIF or PPM picture. It is made smaller to fit and sent over and over. Empty: a small test picture."));
    v.push_back(choice("ssdv.width", "Picture width", "Smaller pictures arrive sooner.", 1, {"160", "320", "480", "640"}, {160, 320, 480, 640}, 0));
    v.back().unit = "";
    v.back().meta = "only with a picture of your own; tests/tx/test_tx_own.cpp receives it";
    v.push_back(advanced(number("ssdv.quality", "Quality", "0 to 7. Higher is a better picture and more packets.", "", 4, 0, 7, "%.0f", 7), TxPGroup::Payload));
    v.push_back(advanced(number("ssdv.image", "Picture number", "Receivers start a new picture when this number changes.", "", 1, 0, 255, "%.0f", 9), TxPGroup::Payload));
    v.push_back(advanced(number("ssdv.baud", "Speed", "Bits a second. The receiver must be set to the same speed.", "Bd", 1200, 300, 19200, "%.0f", 2400), TxPGroup::Modulation));
    v.push_back(advanced(choice("ssdv.framing", "Framing", "How the bytes are sent: plain bits, or start and stop bits as in RTTY.", 0, {"Plain", "RTTY"}, {0, 1}, 1), TxPGroup::Framing));
}
std::unique_ptr<ModeSynth> ssdvMake(const TxRequest& r, const SynthConfig& s, double rate, std::string& err) {
    if (r.file.empty() && r.callsign.empty()) return nullptr;
    std::vector<uint8_t> jpeg;
    if (r.file.empty()) jpeg = ssdv::testJpeg(96, 64);
    else {
        ham::SstvPicture p;
        if (!ham::sstvLoadPicture(r.file, p, err)) return nullptr;
        if (p.w <= 0 || p.h <= 0) { err = "the picture is empty"; return nullptr; }
        const int w = std::clamp((int)r.o("ssdv.width", 320), 16, 4080) / 16 * 16;
        const int h = std::clamp((int)((double)p.h * w / p.w / 16 + 0.5), 1, 255) * 16;
        const ham::SstvPicture fit = ham::sstvFit(p, w, h, true);
        jpeg = ssdv::makeJpeg(fit.rgb.data(), w, h);
    }
    SsdvGenConfig c;
    c.rate = rate; c.dialOffsetHz = -ssdvTuning().tuneOffsetHz; c.cfoHz = s.cfoHz;
    c.async = r.o("ssdv.framing", 0) > 0.5;
    c.baud = r.o("ssdv.baud", 1200);
    c.gaussBt = c.async ? 0 : 0.5;
    std::string call = r.callsign.empty() ? "N0CALL" : r.callsign.substr(0, 6);
    for (char& ch : call) if (ch >= 'a' && ch <= 'z') ch = (char)(ch - 32);
    c.packets = ssdv::encodePackets(jpeg, call, (int)r.o("ssdv.image", 1), (int)r.o("ssdv.quality", 4), false);
    if (c.packets.empty()) { err = "the picture could not be cut into packets"; return nullptr; }
    return wrap<SsdvGenerator>(c, rate);
}

// ---- satellite pictures: grey, w = the picture's width kept within minW .. maxW, h from its shape (multiple of `step`, minH .. maxH)
void satRow(std::vector<TxParamDef>& v, const char* key) {
    v.push_back(file(key, "Picture", "A JPEG, PNG, BMP, GIF or PPM picture, sent in grey over and over. Empty: the built-in test picture."));
    v.back().meta = "a file; sent and received back in tests/tx/test_tx_own_pics.cpp";
}
bool greyPicture(const std::string& path, int minW, int maxW, int step, int minH, int maxH, std::vector<uint8_t>& out, int& w, int& h, std::string& err) {
    ham::SstvPicture p;
    if (!ham::sstvLoadPicture(path, p, err)) return false;
    if (p.w <= 0 || p.h <= 0) { err = "the picture is empty"; return false; }
    w = std::clamp(p.w, minW, maxW);
    const double exact = (double)p.h * w / p.w;
    h = std::clamp((int)std::min(exact / step + 0.5, 1e6) * step, minH, maxH);
    const ham::SstvPicture fit = ham::sstvFit(p, w, h, std::abs(exact - h) < step);   // very wide or tall: black bars instead of cutting
    out.resize((size_t)w * h);
    for (size_t i = 0; i < out.size(); i++) out[i] = (uint8_t)((77 * fit.rgb[3 * i] + 150 * fit.rgb[3 * i + 1] + 29 * fit.rgb[3 * i + 2]) >> 8);
    return true;
}

void meteorRows(std::vector<TxParamDef>& v) { satRow(v, "meteor.file"); }
std::unique_ptr<ModeSynth> meteorMake(const TxRequest& r, const SynthConfig& s, double rate, std::string& err) {
    if (r.file.empty()) return nullptr;
    MeteorGenConfig c;
    const int line = meteor::kMcuPerLine * 8;
    int w = 0, h = 0;
    if (!greyPicture(r.file, line, line, 8, 8, 3200, c.picture, w, h, err)) return nullptr;
    c.rate = rate; c.snrDb = s.snrDb; c.cfoHz = s.cfoHz - meteorTuning().tuneOffsetHz;
    c.modulation = s.modeOpt[0] == 2 ? 2 : s.modeOpt[0] == 3 ? 3 : 1;
    if (s.modeOpt[1] == 1) c.apids = {64, 65, 68};
    c.rows = h / 8;
    return wrap<MeteorGenerator>(c, rate);
}

void hrptRows(std::vector<TxParamDef>& v) { satRow(v, "hrpt.file"); }
std::unique_ptr<ModeSynth> hrptMake(const TxRequest& r, const SynthConfig& s, double rate, std::string& err) {
    if (r.file.empty()) return nullptr;
    HrptGenConfig c;
    c.variant = s.modeOpt[0] == 2 ? 2 : s.modeOpt[0] == 3 ? 3 : 1;
    if (c.variant == 2) { err = "FY-3 AHRPT cannot send your picture: choose MetOp or NOAA, or remove the picture"; return nullptr; }
    int w = 0;
    if (!greyPicture(r.file, kHrptWidth, kHrptWidth, 1, 16, 2048, c.picture, w, c.lines, err)) return nullptr;
    c.rate = rate; c.snrDb = s.snrDb; c.cfoHz = s.cfoHz - hrptTuning().tuneOffsetHz;
    if (s.modeOpt[1] == 1) c.apid = 104;
    return wrap<HrptGenerator>(c, rate);
}

// GOES HRIT: one uncompressed image file, named after the user's
void goesRows(std::vector<TxParamDef>& v) { satRow(v, "goes.file"); }
std::unique_ptr<ModeSynth> goesMake(const TxRequest& r, const SynthConfig& s, double rate, std::string& err) {
    if (r.file.empty()) return nullptr;
    std::vector<uint8_t> grey;
    int w = 0, h = 0;
    if (!greyPicture(r.file, 64, 800, 1, 16, 800, grey, w, h, err)) return nullptr;
    GoesTestFile f;
    f.vcid = 13; f.apid = 0x30D;
    goes::Headers& d = f.h;
    d.fileType = 0;
    const std::string base = r.file.substr(r.file.find_last_of("/\\") + 1);   // npos + 1: no folder in it
    d.annotation = base.substr(0, std::min<size_t>(base.find_last_of('.'), 60)) + ".lrit";
    d.hasImage = true; d.bpp = 8; d.columns = w; d.lines = h; d.compression = 0;
    d.dataBits = (uint64_t)grey.size() * 8;
    for (size_t i = 0; i < grey.size(); i += 1000) f.dataChunks.emplace_back(grey.begin() + (std::ptrdiff_t)i, grey.begin() + (std::ptrdiff_t)std::min(grey.size(), i + 1000));
    f.file = goes::makeFile(d, grey);
    GoesGenConfig c;
    c.rate = rate; c.snrDb = s.snrDb; c.cfoHz = s.cfoHz; c.sroPpm = s.sroPpm;
    c.files = {std::move(f)};
    return wrap<GoesGenerator>(c, rate);
}

const Mode kModes[] = {
    {"ssdv", ssdvRows, ssdvMake},
    {"meteor", meteorRows, meteorMake},
    {"hrpt", hrptRows, hrptMake},
    {"goes", goesRows, goesMake},
};
} // namespace

Table pictureModes() { return {kModes, sizeof kModes / sizeof kModes[0]}; }

} // namespace dect2::txown
