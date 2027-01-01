// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Own pictures: SSDV
#include "tx_own.h"
#include "dect2/ham/ham_sstv.h"
#include "dect2/ssdv/ssdv_gen.h"
#include "dect2/ssdv/ssdv_proto.h"
#include "dect2/ssdv/ssdv_rx.h"
#include <algorithm>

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

const Mode kModes[] = {
    {"ssdv", ssdvRows, ssdvMake},
};
} // namespace

Table pictureModes() { return {kModes, sizeof kModes / sizeof kModes[0]}; }

} // namespace dect2::txown
