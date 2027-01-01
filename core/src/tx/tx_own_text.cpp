// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Own text in the keyboard modes with a generator of their own: MT63, FSQ and IFKP
#include "tx_own.h"
#include "dect2/engine/mode_tuning.h"
#include "dect2/fsq/fsq_gen.h"
#include "dect2/fsq/fsq_rx.h"
#include "dect2/fsq/kbd33_gen.h"
#include "dect2/ifkp/ifkp_gen.h"
#include "dect2/ifkp/ifkp_rx.h"
#include "dect2/mt63/mt63_gen.h"
#include "dect2/mt63/mt63_rx.h"
#include <algorithm>
#include <cctype>

namespace dect2::txown {
namespace {

std::string lower(std::string s) { for (char& c : s) c = (char)std::tolower((unsigned char)c); return s; }

void mt63Rows(std::vector<TxParamDef>& v) {
    v.push_back(text("mt63.text", "Text", "What is sent, repeated until Stop. Empty: the built-in test texts.", TxPField::Text));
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

const Mode kModes[] = {
    {"mt63", mt63Rows, mt63Make},
    {"fsq", fsqRows, fsqMake},
    {"ifkp", ifkpRows, ifkpMake},
};
} // namespace

Table textModes() { return {kModes, sizeof kModes / sizeof kModes[0]}; }

} // namespace dect2::txown
