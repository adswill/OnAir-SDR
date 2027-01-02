// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Own text in the keyboard modes with a generator of their own: MT63, FSQ, IFKP, ARDOP and PACTOR-I
#include "tx_own.h"
#include "dect2/ardop/ardop_gen.h"
#include "dect2/ardop/ardop_proto.h"
#include "dect2/ardop/ardop_rx.h"
#include "dect2/engine/mode_tuning.h"
#include "dect2/fsq/fsq_gen.h"
#include "dect2/fsq/fsq_rx.h"
#include "dect2/fsq/kbd33_gen.h"
#include "dect2/ifkp/ifkp_gen.h"
#include "dect2/ifkp/ifkp_rx.h"
#include "dect2/mt63/mt63_gen.h"
#include "dect2/mt63/mt63_rx.h"
#include "dect2/pactor/pactor_gen.h"
#include "dect2/pactor/pactor_rx.h"
#include <algorithm>
#include <cctype>

namespace dect2::txown {
namespace {

std::string lower(std::string s) { for (char& c : s) c = (char)std::tolower((unsigned char)c); return s; }

void mt63Rows(std::vector<TxParamDef>& v) {
    v.push_back(text("mt63.text", "Text", "What is sent, repeated until Stop. Empty: the built-in test texts.", TxPField::Text));
    v.back().probeSec = 8;   // behind the filling of the interleaver (64 symbols, 10 a second)
    v.push_back(advanced(choice("mt63.bw", "Bandwidth", "The wider, the faster: 500 Hz is 5, 1000 Hz 10 and 2000 Hz 20 characters a second.", 1, {"500 Hz", "1000 Hz", "2000 Hz"}, {500, 1000, 2000}, 2), TxPGroup::Modulation));
    v.push_back(advanced(choice("mt63.long", "Interleaver", "Long spreads every character over more time: safer on a fading path, and slower to start.", 1, {"Short", "Long"}, {0, 1}, 0), TxPGroup::Modulation));
    v.push_back(advanced(number("mt63.pauseSec", "Pause", "Idle time between two repeats of the text.", "s", 2, 0, 60, "%.1f", 0), TxPGroup::Timing));
    v.back().meta = "only after the whole text, many seconds into the signal";
}
std::unique_ptr<ModeSynth> mt63Make(const TxRequest& r, const SynthConfig& s, double rate, std::string&) {
    if (r.text.empty()) return nullptr;
    Mt63GenConfig c;
    c.rate = rate; c.dialOffsetHz = -mt63Tuning().tuneOffsetHz; c.cfoHz = s.cfoHz; c.noiseSigma = 0;
    Mt63GenSignal g;
    g.bandwidth = (int)r.o("mt63.bw", 1000);
    g.longInterleave = r.o("mt63.long", 1) > 0.5;
    g.centreHz = 500 + g.bandwidth / 2.0;   // the usual place: the signal starts at 500 Hz of audio
    g.text = r.text + "\n";
    g.pauseSec = r.o("mt63.pauseSec", 2);
    c.signals = {g};
    return wrap<Mt63Generator>(c, rate);
}

// FSQ and IFKP: the same 33 tones at different speeds
std::unique_ptr<ModeSynth> kbd33(const SynthConfig& s, double rate, double tuneOffsetHz, bool ifkp, int speed, const std::string& text, double pauseSec) {
    Kbd33GenConfig c;
    c.rate = rate; c.dialOffsetHz = -tuneOffsetHz; c.cfoHz = s.cfoHz; c.noiseSigma = 0;
    Kbd33GenSignal g;
    g.ifkp = ifkp; g.speed = speed; g.text = text; g.pauseSec = pauseSec; g.amplitude = 0.3;
    c.signals = {g};
    return wrap<Kbd33Generator>(c, rate);
}

void fsqRows(std::vector<TxParamDef>& v) {
    v.push_back(text("fsq.call", "Callsign", "Starts every line, with its check letters. Empty: the text is sent as it is, without a line header.", TxPField::Callsign));
    v.back().probeSec = 4;   // a few characters in, at 3 baud
    v.push_back(text("fsq.to", "To", "The station the message is for. Empty: a message to everybody.", TxPField::Dest));
    v.back().meta = "after the callsign and its check letters, seconds into the signal; tests/tx/test_tx_own.cpp receives it";
    v.push_back(text("fsq.text", "Text", "What is sent, repeated until Stop. Empty: the built-in test line.", TxPField::Text));
    v.back().meta = "after the callsign and its check letters, seconds into the signal; tests/tx/test_tx_own.cpp receives it";
    v.push_back(advanced(choice("fsq.speed", "Speed", "Slower is readable deeper in the noise.", 2, {"1.5 baud", "2 baud", "3 baud", "4.5 baud", "6 baud"}, {0, 1, 2, 3, 4}, 4), TxPGroup::Modulation));
}
std::unique_ptr<ModeSynth> fsqMake(const TxRequest& r, const SynthConfig& s, double rate, std::string&) {
    if (r.text.empty()) return nullptr;
    const std::string call = lower(r.callsign), to = lower(r.dest);
    std::string line = r.text + "\n";
    if (!call.empty()) line = to.empty() ? fsqFrame(call, r.text, false) : fsqFrame(call, to + " " + r.text, true);
    return kbd33(s, rate, fsqTuning().tuneOffsetHz, false, std::clamp((int)r.o("fsq.speed", 2), 0, 4), line, 2);
}

void ifkpRows(std::vector<TxParamDef>& v) {
    v.push_back(text("ifkp.text", "Text", "What is sent, repeated until Stop. Empty: the built-in test texts.", TxPField::Text));
    v.push_back(advanced(choice("ifkp.speed", "Speed", "Half speed is readable deeper in the noise.", 1, {"Half", "Normal", "Double"}, {0, 1, 2}, 2), TxPGroup::Modulation));
}
std::unique_ptr<ModeSynth> ifkpMake(const TxRequest& r, const SynthConfig& s, double rate, std::string&) {
    if (r.text.empty()) return nullptr;
    return kbd33(s, rate, ifkpTuning().tuneOffsetHz, true, std::clamp((int)r.o("ifkp.speed", 1), 0, 2), r.text + "\n", 2);
}

// ARDOP: an ID frame (callsign and grid), then the text as 4FSK.500.100 data frames of up to 64 bytes, even and odd in turn
void ardopRows(std::vector<TxParamDef>& v) {
    v.push_back(text("ardop.call", "Callsign", "Sent in an ID frame before the text. Empty with a grid typed: N0CALL.", TxPField::Callsign));
    v.back().probeSec = 1;   // behind the leader and the frame type
    v.push_back(text("ardop.grid", "Grid", "Your Maidenhead locator, sent in the ID frame. May be empty.", TxPField::Grid));
    v.back().meta = "after the callsign in the ID frame, later than the first half second; tests/tx/test_tx_own_pics.cpp receives it";
    v.push_back(text("ardop.text", "Text", "What is sent, repeated until Stop. Empty: only the ID frame. All three empty: the built-in test frames.", TxPField::Text));
    v.back().meta = "after the ID frame, seconds into the signal; tests/tx/test_tx_own_pics.cpp receives it";
}
std::unique_ptr<ModeSynth> ardopMake(const TxRequest& r, const SynthConfig& s, double rate, std::string&) {
    if (r.callsign.empty() && r.grid.empty() && r.text.empty()) return nullptr;
    ArdopGenConfig c;
    c.rate = rate; c.dialOffsetHz = -ardopTuning().tuneOffsetHz; c.cfoHz = s.cfoHz; c.snrDb = 99; c.startSec = 0.02;
    auto add = [&](int code, std::vector<uint8_t> body) {
        ArdopGenFrame f;
        f.code = code; f.body = std::move(body); f.leaderMs = 100;
        c.frames.push_back(std::move(f));
    };
    if (!r.callsign.empty() || !r.grid.empty()) add(0x30, ardop::makeIdFrame(r.callsign.empty() ? "N0CALL" : r.callsign, r.grid));
    if (s.modeOpt[0] != 1) {   // 1: the ID frame only
        int code = 0x4A;
        for (size_t at = 0; at < r.text.size();) {
            size_t n = std::min<size_t>(64, r.text.size() - at), skip = 0;
            if (at + n < r.text.size()) {   // break at a space: the receiver puts one between two frames
                const size_t sp = r.text.rfind(' ', at + n);
                if (sp != std::string::npos && sp > at) { n = sp - at; skip = 1; }
            }
            std::vector<uint8_t> block;
            ardop::makeDataBlock(code, std::vector<uint8_t>(r.text.begin() + (std::ptrdiff_t)at, r.text.begin() + (std::ptrdiff_t)(at + n)), block);
            add(code, std::move(block));
            at += n + skip;
            code ^= 1;
        }
    }
    if (c.frames.empty()) return nullptr;
    return wrap<ArdopGenerator>(c, rate);
}

// PACTOR-I unproto (FEC): every packet three times, no control signals, the header changing with every new packet
void pactorRows(std::vector<TxParamDef>& v) {
    v.push_back(text("pactor.text", "Text", "Sent without a link (unproto), repeated until Stop. Plain letters and digits. Empty: the built-in test contact.", TxPField::Text));
    v.push_back(advanced(choice("pactor.baud", "Speed", "100 baud is readable deeper in the noise, 200 baud sends more than twice as fast.", 1, {"100 baud", "200 baud"}, {100, 200}, 0), TxPGroup::Modulation));
}
std::unique_ptr<ModeSynth> pactorMake(const TxRequest& r, const SynthConfig& s, double rate, std::string&) {
    if (r.text.empty()) return nullptr;
    const bool fast = r.o("pactor.baud", 200) > 150;
    const size_t cap = fast ? pactor::kDataFast : pactor::kDataSlow;
    std::string text = r.text;
    for (char& ch : text) if ((unsigned char)ch < 32) ch = ' ';
    text.resize((text.size() + 2 * cap - 1) / (2 * cap) * 2 * cap, ' ');   // an even number of packets, so that the header also changes at the repeat
    PactorScriptBuilder b;
    b.t0 = 0.05;
    for (size_t o = 0; o < text.size(); o += cap) {
        const size_t k = o / cap;
        const pactor::Packet p = pactorTextPacket(text.substr(o, cap), false, k & 1 ? pactor::kHeaderB : pactor::kHeaderA, (int)(k & 3), fast);
        for (int n = 0; n < 3; n++) { b.packet(p, fast); b.next(); }
    }
    PactorGenConfig c;
    c.rate = rate; c.dialOffsetHz = -pactorTuning().tuneOffsetHz; c.cfoHz = s.cfoHz; c.snrDb = 99;
    c.events = b.ev;
    return wrap<PactorGenerator>(c, rate);
}

const Mode kModes[] = {
    {"mt63", mt63Rows, mt63Make},
    {"fsq", fsqRows, fsqMake},
    {"ifkp", ifkpRows, ifkpMake},
    {"ardop", ardopRows, ardopMake},
    {"pactor", pactorRows, pactorMake},
};
} // namespace

Table textModes() { return {kModes, sizeof kModes / sizeof kModes[0]}; }

} // namespace dect2::txown
