// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Screens of the data radio of the US railroads, ATCS (900 MHz) and PTC (220 MHz): the packets with every field and their bytes, the waysides,
// the radios (PTC only) and the channels. A click on a wayside, a radio or a channel shows its packets alone. Receive only.
#include "app.h"
#include "state/results_export.h"
#include "ui/mode_visibility.h"
#include "ui/table_widths.h"
#include "ui/ui_common.h"
#include "dect2/common/time_fmt.h"
#include "dect2/rail/rail_rx.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <utility>
#include <vector>

namespace {

using dect2::RailTelemetry;
using dect2::rail::AtcsAddress;
using dect2::rail::AtcsKind;
using dect2::rail::AtcsPacket;
using dect2::rail::AtcsWayside;
using dect2::rail::ChannelState;
using dect2::rail::PtcPacket;
using dect2::rail::PtcRadio;
using dect2::rail::PtcWayside;
using dect2::rail::System;
namespace timefmt = dect2::timefmt;

enum View { Packets, Waysides, Radios, Channels };

struct Pick {                      // the packets of one wayside, radio or channel alone
    int view = Packets;            // what it is; Packets: no choice
    std::string key;               // the address digits, the wayside or the radio number
    double hz = 0;                 // of a channel
    std::string shown;
};

struct Row {
    size_t at = 0;                 // in the telemetry's list
    uint64_t id = 0;               // of a packet, else the same as `at`
    bool dim = false;
    int tint = -1;                 // the cell drawn in a status colour
    bool good = false;             // that colour: green or amber
    std::vector<std::string> cells;
};

struct Rows {
    struct Key {
        const App* app = nullptr;
        const void* from = nullptr;   // the second mode's report has its own lists
        uint64_t seq = 0;
        int view = -1, pick = 0, zone = 0;
        std::string filter, pickKey, language;
        double pickHz = 0;
        bool operator==(const Key&) const = default;
    } key;
    size_t total = 0;
    std::vector<std::string> heads;
    std::vector<Row> rows;
};

struct Detail {                    // a copy: the packet stays readable after it has left the list
    uint64_t id = 0;               // 0: none chosen
    AtcsPacket atcs;
    PtcPacket ptc;
    std::string language;
    int zone = 0;
    std::vector<std::pair<const char*, std::string>> fields, bytes;
};

struct State {
    int view = 0;                  // the place in the row of views
    char filter[64] = "";
    Pick pick;
    Rows rows;
    Detail detail;
    std::string note;
};
State S[2];                        // ATCS, PTC

// the second mode's screens are drawn with the first mode's family still set
bool isAtcs(const App& a) { return (a.second.drawing ? kModes[a.second.modeIdx].family : a.family) == 916; }
bool live(const App& a) { return a.rx.standard == (isAtcs(a) ? 917 : 918); }   // the engine reports its standard code minus one
State& state(const App& a) { return S[isAtcs(a) ? 0 : 1]; }
View viewOf(const App& a) { const int v = state(a).view; return isAtcs(a) && v >= Radios ? Channels : (View)v; }

const char* idleText(const App& a) { return a.engine.running() ? tr("starting") : tr("stopped"); }

// ---- texts

template <class... A> std::string text(const char* fmt, A... v) { char b[200]; snprintf(b, sizeof b, fmt, v...); return b; }
std::string mhz(double hz) { return text("%.4f", hz / 1e6); }
std::string number(int64_t v) { return v < 0 ? "-" : std::to_string(v); }

std::string hex(const std::vector<uint8_t>& d, size_t most = SIZE_MAX) {
    static const char* const digit = "0123456789ABCDEF";
    std::string s;
    for (size_t i = 0; i < d.size() && i < most; i++) { if (i) s += ' '; s += digit[d[i] >> 4]; s += digit[d[i] & 15]; }
    if (d.size() > most) s += " ...";
    return s;
}

std::string bitList(const std::vector<int>& bits, size_t most = SIZE_MAX) {
    std::string s;
    for (size_t i = 0; i < bits.size() && i < most; i++) { if (i) s += ", "; s += std::to_string(bits[i]); }
    if (bits.size() > most) s += " ...";
    return s.empty() ? "-" : s;
}

const char* directionText(int d) { return d == 1 ? tr("base to field") : d == 2 ? tr("field to base") : "-"; }
const char* directionRaw(int d) { return d == 1 ? "base_to_field" : d == 2 ? "field_to_base" : ""; }

const char* kindText(AtcsKind k) {
    switch (k) {
    case AtcsKind::Data: return tr("data");
    case AtcsKind::Ack: return tr("acknowledgement");
    case AtcsKind::Nack: return tr("negative acknowledgement");
    case AtcsKind::RfAck: return tr("radio acknowledgement");
    default: return tr("not read");
    }
}
const char* kindRaw(AtcsKind k) {
    switch (k) {
    case AtcsKind::Data: return "data";
    case AtcsKind::Ack: return "ack";
    case AtcsKind::Nack: return "nack";
    case AtcsKind::RfAck: return "rf_ack";
    default: return "raw";
    }
}

std::string labelShown(const AtcsPacket& p) {
    if (p.label < 0) return "-";
    const std::string s = p.labelText();
    const size_t gap = s.find(' ');
    if (gap == std::string::npos) return s;
    const char* word = p.label == dect2::rail::kAtcsControl ? tr("control") : p.label == dect2::rail::kAtcsRecall ? tr("recall") : tr("indication");
    return s.substr(0, gap + 1) + word;
}

// the names ptcTypeName() gives, for the catalogs
[[maybe_unused]] const char* const kPtcNames[] = {N_("slot request"), N_("base beacon"), N_("acknowledgement"), N_("acquisition"), N_("base control"),
                                                  N_("time"), N_("wayside status"), N_("status response"), N_("unicast"), N_("unknown")};
std::string typeText(int type) {
    const std::string name = dect2::rail::ptcTypeName(type);
    return name == "unknown" ? text("%s 0x%02X", tr("unknown"), type) : std::string(tr(name.c_str()));
}
const char* checkText(const PtcPacket& p) { return p.crcOk ? tr("ok") : p.cut ? tr("cut off") : tr("failed"); }
std::string radioText(const PtcPacket& p) { return p.radio < 0 ? "-" : std::to_string(p.radio) + (p.toRadio < 0 ? "" : " > " + std::to_string(p.toRadio)); }

const std::vector<uint8_t>& content(const AtcsPacket& p) { return p.code.valid ? p.code.bytes : !p.user.empty() ? p.user : p.datagram; }
const std::vector<uint8_t>& content(const PtcPacket& p) { return p.status.empty() ? p.payload : p.status; }

const char* helpText(bool atcs) {
    return atcs ? tr("Receive only. Checked with our own test signals only, not yet with a real station.\n\n"
                     "A packet that fails its check is not listed; it is only counted for its channel (see Channels). The meaning of the bits is each location's own.\n\n"
                     "Assumed, because no public text settles it: the deviation is measured on the air; the source address follows the destination without a gap; "
                     "the bit count of the code-line layout with a time stamp. The check on vital messages is not public, so it is not verified.")
                : tr("Receive only. Checked with our own test signals only, not yet with a real station.\n\n"
                     "Bursts that fail their check or are cut off are listed too: only their type and length are known. A burst does not tell its direction.\n\n"
                     "Assumed, because no public text settles it: the pulse shape, the layout of short blocks, the bit order, the positions of the fields, and the split of the wayside number "
                     "into 3 + 3 + 6 digits. The last bytes are an authentication code: it is shown but not verified.");
}

// ---- the rows of the view on screen

size_t sizeOf(const RailTelemetry& t, bool atcs, View v) {
    switch (v) {
    case Packets: return atcs ? t.atcs.size() : t.ptc.size();
    case Waysides: return atcs ? t.atcsWaysides.size() : t.ptcWaysides.size();
    case Radios: return t.ptcRadios.size();
    default: return t.channels.size();
    }
}

std::vector<std::string> headsOf(bool atcs, View v) {
    switch (v) {
    case Packets:
        if (atcs) return {tr(timefmt::headTime()), tr("Channel"), "MHz", tr("Direction"), tr("Type"), tr("From"), tr("To"), tr("Label"), tr("Data"), "SNR"};
        return {tr(timefmt::headTime()), tr("Channel"), "MHz", tr("Type"), tr("Check"), tr("Bytes"), tr("Wayside"), tr("Radio ID"), tr("Sequence"), tr("Data"), "SNR"};
    case Waysides:
        if (atcs) return {tr("Wayside"), "MHz", tr("Packets"), tr("Indications"), tr("Controls"), tr("Recalls"), tr("Last indication"), tr("Bits changed"), tr("Last control"), tr("Last seen")};
        return {tr("Wayside"), "MHz", tr("Packets"), tr("Sequence"), tr("Status bytes"), tr("Bits changed"), tr("Last seen")};
    case Radios: return {tr("Radio ID"), "MHz", tr("Packets"), tr("Last type"), tr("Last seen")};
    default:
        if (atcs) return {tr("Channel"), "MHz", tr("Direction"), tr("State"), tr("Level"), "SNR", tr("Offset"), tr("Bursts"), tr("Good"), tr("Failed checks"), tr("Idle"), tr("Last packet")};
        return {tr("Channel"), "MHz", tr("State"), tr("Level"), "SNR", tr("Offset"), tr("Bursts"), tr("Good"), tr("Failed checks"), tr("Last packet")};
    }
}

// the cells of one line; more: what the filter finds besides them
void fill(const RailTelemetry& t, bool atcs, View v, Row& r, std::string& more) {
    constexpr size_t kBytes = 16, kBits = 12;
    const size_t i = r.at;
    std::vector<std::string>& c = r.cells;
    r.id = i;
    if (v == Packets && atcs) {
        const AtcsPacket& p = t.atcs[i];
        r.id = p.id;
        r.dim = p.kind == AtcsKind::Raw;
        c = {timefmt::clock(p.wallTime), p.channel ? std::to_string(p.channel) : "-", mhz(p.freqHz), directionText(p.direction), kindText(p.kind),
             p.from.text.empty() ? "-" : p.from.text, p.to.text.empty() ? "-" : p.to.text, labelShown(p), hex(content(p), kBytes), text("%.0f", p.snrDb)};
        more = p.from.digits + "\n" + p.to.digits + "\n" + hex(content(p));
    } else if (v == Packets) {
        const PtcPacket& p = t.ptc[i];
        r.id = p.id;
        r.dim = !p.crcOk;
        if (!p.crcOk) r.tint = 4;
        c = {timefmt::clock(p.wallTime), p.channel ? std::to_string(p.channel) : "-", mhz(p.freqHz), typeText(p.type), checkText(p), std::to_string(p.length),
             p.wayside.empty() ? "-" : p.wayside, radioText(p), number(p.sequence), p.crcOk ? hex(content(p), kBytes) : "-", text("%.0f", p.snrDb)};
        if (p.crcOk) more = hex(p.payload);
    } else if (v == Waysides && atcs) {
        const AtcsWayside& w = t.atcsWaysides[i];
        c = {w.address.text, mhz(w.freqHz), std::to_string(w.packets), std::to_string(w.indications), std::to_string(w.controls), std::to_string(w.recalls),
             w.indication.valid ? hex(w.indication.bytes, kBytes) : "-", bitList(w.changed, kBits), w.control.valid ? hex(w.control.bytes, kBytes) : "-", timefmt::clock(w.lastWall)};
        more = w.address.digits;
    } else if (v == Waysides) {
        const PtcWayside& w = t.ptcWaysides[i];
        c = {w.id, mhz(w.freqHz), std::to_string(w.packets), number(w.sequence), hex(w.status, kBytes), bitList(w.changed, kBits), timefmt::clock(w.lastWall)};
    } else if (v == Radios) {
        const PtcRadio& w = t.ptcRadios[i];
        c = {std::to_string(w.id), mhz(w.freqHz), std::to_string(w.packets), typeText(w.lastType), timefmt::clock(w.lastWall)};
    } else {
        const ChannelState& s = t.channels[i];
        c = {s.number ? std::to_string(s.number) : "-", mhz(s.freqHz)};
        if (atcs) c.push_back(directionText(s.direction));
        if (s.active) { r.tint = (int)c.size(); r.good = true; }
        c.push_back(s.active ? tr("active") : tr("quiet"));
        c.push_back(s.levelDb > -199 ? text("%.0f dB", s.levelDb) : "-");
        c.push_back(s.active || s.lastSec >= 0 ? text("%.0f dB", s.snrDb) : "-");
        c.push_back(s.lastSec >= 0 ? text("%+.0f Hz", s.cfoHz) : "-");
        for (uint64_t n : {s.bursts, s.good, s.bad}) c.push_back(std::to_string(n));
        if (atcs) c.push_back(std::to_string(s.idle));
        c.push_back(s.lastSec >= 0 ? text(tr("%.0f s ago"), std::max(0.0, t.timeSec - s.lastSec)) : "-");
    }
}

bool picked(const RailTelemetry& t, bool atcs, const Pick& k, size_t i) {
    if (k.view == Packets) return true;
    if (k.view == Channels) return std::fabs((atcs ? t.atcs[i].freqHz : t.ptc[i].freqHz) - k.hz) < 1;
    if (atcs) return t.atcs[i].from.digits == k.key || t.atcs[i].to.digits == k.key;
    const PtcPacket& p = t.ptc[i];
    if (k.view == Waysides) return p.wayside == k.key;
    return (p.radio >= 0 && std::to_string(p.radio) == k.key) || (p.toRadio >= 0 && std::to_string(p.toRadio) == k.key);
}

// The one place the lines are made: for the table, the filter, Copy and the file. Made again only when something they show has changed.
const Rows& rowsOf(const App& a) {
    State& s = state(a);
    const RailTelemetry& t = a.rx.rail;
    const bool atcs = isAtcs(a);
    const View v = viewOf(a);
    const Pick none, &pick = v == Packets ? s.pick : none;
    Rows::Key key{&a, t.channels.data(), t.seq, v, pick.view, (int)timefmt::zone(), s.filter, pick.key, i18n::current(), pick.hz};
    Rows& o = s.rows;
    if (key == o.key) return o;
    o.key = std::move(key);
    o.heads = headsOf(atcs, v);
    o.total = sizeOf(t, atcs, v);
    o.rows.clear();
    const std::string want = modevis::lowerAscii(s.filter);
    for (size_t i = 0; i < o.total; i++) {
        if (v == Packets && !picked(t, atcs, pick, i)) continue;
        Row r;
        r.at = i;
        std::string all;
        fill(t, atcs, v, r, all);
        if (!want.empty()) {
            for (const std::string& c : r.cells) { all += '\n'; all += c; }
            if (!modevis::containsNoCase(all, want)) continue;
        }
        o.rows.push_back(std::move(r));
    }
    return o;
}

// ---- the file: every field as it is, without rounding for the screen or translation

resexp::Table exportTable(const App& a) {
    const RailTelemetry& t = a.rx.rail;
    const bool atcs = isAtcs(a);
    const View v = viewOf(a);
    resexp::Table x;
    const auto utc = [](int64_t w) { return w > 0 ? timefmt::format(w, timefmt::Zone::Utc, timefmt::Style::DateClock, false) : std::string(); };
    const auto field = [](int64_t n) { return n < 0 ? std::string() : std::to_string(n); };
    const auto flag = [](bool b) { return std::string(b ? "1" : "0"); };
    const auto hz = [](double f) { return resexp::num(f, 0); };
    const Rows& o = rowsOf(a);
    if (v == Packets && atcs) {
        x.cols = {"time_utc", "channel", "frequency_hz", "direction", "kind", "from", "to", "wayside", "label", "message", "part", "parts", "version", "vital", "priority", "logical_channel",
                  "send_seq", "recv_seq", "code_layout", "code_bits", "code_hex", "user_hex", "datagram_hex", "address_type", "blocks", "symbols_repaired", "snr_db", "offset_hz", "deviation_hz", "inverted"};
        for (const Row& r : o.rows) {
            const AtcsPacket& p = t.atcs[r.at];
            x.add({utc(p.wallTime), p.channel ? std::to_string(p.channel) : "", hz(p.freqHz), directionRaw(p.direction), kindRaw(p.kind), p.from.text, p.to.text, p.from.isWayside() ? p.from.wayside : p.to.wayside,
                   p.labelText(), field(p.message), field(p.part), field(p.parts), field(p.version), p.label < 0 ? "" : flag(p.vital), field(p.priority), field(p.logicalChannel), field(p.sendSeq), field(p.recvSeq),
                   p.code.valid ? std::string(1, p.code.layout) : "", p.code.valid ? std::to_string(p.code.bitCount) : "", hex(p.code.bytes), hex(p.user), hex(p.datagram), field(p.addressType),
                   field(p.blocks), field(p.corrected), resexp::num(p.snrDb, 1), resexp::num(p.cfoHz, 1), resexp::num(p.deviationHz, 1), flag(p.inverted)}, (double)p.wallTime);
        }
    } else if (v == Packets) {
        x.cols = {"time_utc", "channel", "frequency_hz", "symbol_rate", "type", "type_name", "check", "length", "wayside", "railroad", "radio", "to_radio", "sequence", "staying_on", "message_type", "version", "time16",
                  "status_hex", "data_hex", "authentication_hex", "layout", "bytes_repaired", "interval_s", "snr_db", "offset_hz", "inverted"};
        for (const Row& r : o.rows) {
            const PtcPacket& p = t.ptc[r.at];
            x.add({utc(p.wallTime), p.channel ? std::to_string(p.channel) : "", hz(p.freqHz), field(p.symbolRate), text("0x%02X", p.type), dect2::rail::ptcTypeName(p.type), p.crcOk ? "ok" : p.cut ? "cut" : "failed",
                   field(p.length), p.wayside, field(p.railroad), field(p.radio), field(p.toRadio), field(p.sequence), field(p.stayingOn), field(p.messageType), field(p.version), field(p.time16),
                   hex(p.status), hex(p.payload), hex(p.trailer), p.crcOk ? field(p.layout) : "", p.crcOk ? field(p.corrected) : "", p.intervalSec > 0 ? resexp::num(p.intervalSec, 3) : "",
                   resexp::num(p.snrDb, 1), resexp::num(p.cfoHz, 1), flag(p.inverted)}, (double)p.wallTime);
        }
    } else if (v == Waysides && atcs) {
        x.cols = {"wayside", "address", "railroad", "line", "group", "device", "frequency_hz", "packets", "indications", "controls", "recalls", "indication_bits", "indication_hex", "changed_bits", "control_bits", "control_hex", "last_utc"};
        for (const Row& r : o.rows) {
            const AtcsWayside& w = t.atcsWaysides[r.at];
            x.add({w.address.wayside, w.address.text, field(w.address.railroad), field(w.address.line), field(w.address.group), field(w.address.device), hz(w.freqHz), std::to_string(w.packets), std::to_string(w.indications),
                   std::to_string(w.controls), std::to_string(w.recalls), w.indication.valid ? std::to_string(w.indication.bitCount) : "", hex(w.indication.bytes), w.changed.empty() ? "" : bitList(w.changed),
                   w.control.valid ? std::to_string(w.control.bitCount) : "", hex(w.control.bytes), utc(w.lastWall)}, (double)w.lastWall);
        }
    } else if (v == Waysides) {
        x.cols = {"wayside", "frequency_hz", "packets", "sequence", "status_hex", "changed_bits", "last_utc"};
        for (const Row& r : o.rows) {
            const PtcWayside& w = t.ptcWaysides[r.at];
            x.add({w.id, hz(w.freqHz), std::to_string(w.packets), field(w.sequence), hex(w.status), w.changed.empty() ? "" : bitList(w.changed), utc(w.lastWall)}, (double)w.lastWall);
        }
    } else if (v == Radios) {
        x.cols = {"radio", "frequency_hz", "packets", "last_type", "last_type_name", "last_utc"};
        for (const Row& r : o.rows) {
            const PtcRadio& w = t.ptcRadios[r.at];
            x.add({std::to_string(w.id), hz(w.freqHz), std::to_string(w.packets), text("0x%02X", w.lastType), dect2::rail::ptcTypeName(w.lastType), utc(w.lastWall)}, (double)w.lastWall);
        }
    } else {
        x.cols = {"channel", "frequency_hz", "direction", "active", "level_db", "snr_db", "offset_hz", "bursts", "good", "failed", "idle", "last_s_ago"};
        for (const Row& r : o.rows) {
            const ChannelState& s = t.channels[r.at];
            x.add({s.number ? std::to_string(s.number) : "", hz(s.freqHz), directionRaw(s.direction), flag(s.active), resexp::num(s.levelDb, 1), resexp::num(s.snrDb, 1), s.lastSec >= 0 ? resexp::num(s.cfoHz, 1) : "",
                   std::to_string(s.bursts), std::to_string(s.good), std::to_string(s.bad), atcs ? std::to_string(s.idle) : "", s.lastSec >= 0 ? resexp::num(t.timeSec - s.lastSec, 1) : ""});
        }
    }
    return x;
}

void copyRows(const Rows& o) {
    std::string all;
    const auto line = [&](const std::vector<std::string>& cells) {
        for (size_t i = 0; i < cells.size(); i++) { if (i) all += '\t'; all += cells[i]; }
        all += '\n';
    };
    line(o.heads);
    for (const Row& r : o.rows) line(r.cells);
    ImGui::SetClipboardText(all.c_str());
}

// ---- one packet in full

std::string addressText(const AtcsAddress& d) {
    std::string s = d.text + " (" + tr("type") + " " + std::to_string(d.type);
    const auto add = [&](const char* name, int v) { if (v >= 0) s += std::string(", ") + name + " " + std::to_string(v); };
    add(tr("railroad"), d.railroad); add(tr("line"), d.line); add(tr("group"), d.group); add(tr("device"), d.device);
    if (d.isWayside()) s += std::string(", ") + tr("wayside") + " " + d.wayside;
    return s + ")";
}

void describe(Detail& d, bool atcs) {
    d.fields.clear(); d.bytes.clear();
    d.language = i18n::current(); d.zone = (int)timefmt::zone();
    const auto add = [&](const char* k, std::string v) { d.fields.emplace_back(k, std::move(v)); };
    const auto num = [&](const char* k, int64_t v) { if (v >= 0) add(k, std::to_string(v)); };   // a field this packet does not have is left out
    const auto raw = [&](const char* k, const std::vector<uint8_t>& b) { if (!b.empty()) d.bytes.emplace_back(k, hex(b)); };
    const auto common = [&](const auto& p) {
        add(N_("time"), timefmt::show(p.wallTime, timefmt::Style::DateClock));
        add(N_("channel"), p.channel ? text("%d, %.4f MHz", p.channel, p.freqHz / 1e6) : text("%.4f MHz", p.freqHz / 1e6));
        add(N_("offset"), text("%+.0f Hz", p.cfoHz));
        add("SNR", text("%.1f dB", p.snrDb));
        add(N_("polarity"), p.inverted ? tr("inverted") : tr("normal"));
    };
    if (atcs) {
        const AtcsPacket& p = d.atcs;
        common(p);
        add(N_("direction"), directionText(p.direction));
        add(N_("deviation"), text(tr("%.0f Hz, measured on the air"), p.deviationHz));
        add(N_("type"), kindText(p.kind));
        if (!p.from.text.empty()) add(N_("from"), addressText(p.from));
        if (!p.to.text.empty()) add(N_("to"), addressText(p.to));
        num(N_("address type"), p.addressType);
        num(N_("priority"), p.priority);
        num(N_("logical channel"), p.logicalChannel);
        num(N_("send number"), p.sendSeq);
        num(N_("receive number"), p.recvSeq);
        num(N_("message"), p.message);
        if (p.part >= 0) add(N_("part"), text(tr("%d of %d"), p.part, p.parts));
        if (p.label >= 0) {
            add(N_("label"), labelShown(p));
            num(N_("version"), p.version);
            add(N_("vital"), p.vital ? tr("yes, its own check is not verified") : tr("no"));
        }
        if (p.code.valid) {
            add(N_("code-line bits"), std::to_string(p.code.bitCount));
            add(N_("bit layout"), std::string(1, p.code.layout) + (p.code.layout == 'd' ? std::string(" (") + tr("with a time stamp, the bit count is assumed") + ")" : std::string()));
        }
        num(N_("blocks"), p.blocks);
        num(N_("symbols repaired"), p.corrected);
        raw(N_("Code-line bytes"), p.code.bytes);
        raw(N_("User data"), p.user);
        raw(N_("Whole datagram"), p.datagram);
    } else {
        const PtcPacket& p = d.ptc;
        common(p);
        add(N_("symbol rate"), text("%d Bd", p.symbolRate));
        if (p.intervalSec > 0) add(N_("since the last one"), text("%.3f s", p.intervalSec));
        add(N_("type"), typeText(p.type) + text(" (0x%02X)", p.type));
        add(N_("length"), text(tr("%d bytes"), p.length));
        add(N_("check"), p.crcOk ? std::string(tr("ok")) : std::string(checkText(p)) + ": " + tr("only the type and the length are known"));
        if (!p.wayside.empty()) add(N_("wayside"), p.wayside);
        num(N_("railroad"), p.railroad);
        num(N_("radio ID"), p.radio);
        num(N_("to radio ID"), p.toRadio);
        num(N_("sequence"), p.sequence);
        num(N_("staying on"), p.stayingOn);
        num(N_("message type"), p.messageType);
        num(N_("version"), p.version);
        num(N_("time field"), p.time16);
        if (p.crcOk) {
            num(N_("bytes repaired"), p.corrected);
            add(N_("data layout"), p.layout ? text(tr("another than expected (%d)"), p.layout) : std::string(tr("as expected")));
        }
        raw(N_("Status bytes"), p.status);
        raw(N_("Data bytes"), p.payload);
        raw(N_("Authentication code (not verified)"), p.trailer);
    }
}

void detailPane(App& a, Detail& d, bool atcs) {
    if (d.language != i18n::current() || d.zone != (int)timefmt::zone()) describe(d, atcs);
    if (ImGui::BeginChild("##raildetail", ImVec2(0, 0), ImGuiChildFlags_Borders)) {
        if (ImGui::SmallButton(tr("Copy"))) {
            std::string all;
            for (const auto& [k, v] : d.fields) all += std::string(tr(k)) + ": " + v + "\n";
            for (const auto& [k, v] : d.bytes) all += std::string(tr(k)) + ": " + v + "\n";
            ImGui::SetClipboardText(all.c_str());
        }
        ImGui::SameLine();
        const bool shut = ImGui::SmallButton(tr("Close"));
        for (const auto& [k, v] : d.fields) kvRow(a, k, "%s", v.c_str());
        for (const auto& [k, v] : d.bytes) {   // not a kvRow: that cuts a value at 512 characters
            ImGui::Spacing();
            ImGui::TextDisabled("%s", tr(k));
            ImGui::PushFont(a.mono, 0); ImGui::PushTextWrapPos(0); ImGui::TextUnformatted(v.c_str()); ImGui::PopTextWrapPos(); ImGui::PopFont();
        }
        if (shut) d.id = 0;
    }
    ImGui::EndChild();
}

// ---- screens

void choose(const App& a, View v, size_t at) {
    State& s = state(a);
    const RailTelemetry& t = a.rx.rail;
    const bool atcs = isAtcs(a);
    if (v == Packets) {
        Detail& d = s.detail;
        if (atcs) { d.atcs = t.atcs[at]; d.id = d.atcs.id; } else { d.ptc = t.ptc[at]; d.id = d.ptc.id; }
        describe(d, atcs);
        return;
    }
    Pick k;
    k.view = v;
    if (v == Channels) { k.hz = t.channels[at].freqHz; k.shown = mhz(k.hz) + " MHz"; }
    else if (v == Radios) k.key = k.shown = std::to_string(t.ptcRadios[at].id);
    else if (atcs) { k.key = t.atcsWaysides[at].address.digits; k.shown = t.atcsWaysides[at].address.text; }
    else k.key = k.shown = t.ptcWaysides[at].id;
    s.pick = std::move(k);
    s.filter[0] = 0;               // typed for the other list
    s.view = 0;
}

void clearAll(App& a) {
    if (isAtcs(a)) a.engine.atcs().clearResults(); else a.engine.ptc().clearResults();
    state(a).detail.id = 0;
    state(a).pick = Pick();
}
void clearButton(App& a) {
    if (ImGui::Button(tr("Clear"))) clearAll(a);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Forgets every packet heard so far"));
}

void bar(App& a) {
    static const char* const kKind[2][4] = {{"atcs_packets", "atcs_waysides", "", "atcs_channels"}, {"ptc_packets", "ptc_waysides", "ptc_radios", "ptc_channels"}};
    State& s = state(a);
    ImGui::SetNextItemWidth(std::min(190 * gUi, ImGui::GetContentRegionAvail().x));
    ImGui::InputTextWithHint("##railf", tr("Filter"), s.filter, sizeof s.filter);
    flowNext(10 * gUi);
    if (viewOf(a) == Packets && s.pick.view != Packets) {
        ImGui::AlignTextToFramePadding();
        ImGui::TextColored(pal::accent(), tr("%s only"), s.pick.shown.c_str());
        ImGui::SameLine(0, 5 * gUi);
        if (ImGui::Button(tr("Show all"))) s.pick = Pick();
        flowNext(10 * gUi);
    }
    clearButton(a); flowNext();
    const Rows& o = rowsOf(a);
    ImGui::BeginDisabled(o.rows.empty());
    if (ImGui::Button(tr("Copy"))) copyRows(o);
    ImGui::EndDisabled();
    flowNext();
    resexp::saveButton([&a] { return exportTable(a); }, kKind[isAtcs(a) ? 0 : 1][viewOf(a)], s.note, "svrail", true);
    flowNext(10 * gUi);
    ImGui::AlignTextToFramePadding();
    ImGui::TextDisabled("%zu / %zu", o.rows.size(), o.total);
    flowNext(10 * gUi);
    ImGui::AlignTextToFramePadding();
    helpHint(tr("Help"), helpText(isAtcs(a)));
    if (!s.note.empty()) { flowNext(10 * gUi); ImGui::AlignTextToFramePadding(); ImGui::TextDisabled("%s", tr(s.note.c_str())); }
    flowBreak();
}

void table(App& a, float height) {
    static const char* const kIds[2][4] = {{"##railap", "##railaw", "", "##railac"}, {"##railpp", "##railpw", "##railpr", "##railpc"}};
    const Rows& o = rowsOf(a);
    const View v = viewOf(a);
    const uint64_t chosen = v == Packets ? state(a).detail.id : 0;
    const Row* hit = nullptr;
    if (!ImGui::BeginTable(kIds[isAtcs(a) ? 0 : 1][v], (int)o.heads.size(), ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_ScrollX | ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_BordersInnerV,
                           ImVec2(0, height)))
        return;
    ImGui::TableSetupScrollFreeze(0, 1);
    for (const std::string& h : o.heads) ImGui::TableSetupColumn(h.c_str());
    tablew::headersRow();
    ImGuiListClipper clip;
    clip.Begin((int)o.rows.size());
    while (clip.Step())
        for (int i = clip.DisplayStart; i < clip.DisplayEnd; i++) {
            const Row& r = o.rows[(size_t)i];
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            ImGui::PushID((int)r.id);
            // at the press, not at the release: new packets move the lines in between
            if (ImGui::Selectable("##row", chosen != 0 && chosen == r.id, ImGuiSelectableFlags_SpanAllColumns | ImGuiSelectableFlags_AllowOverlap) || ImGui::IsItemClicked()) hit = &r;
            ImGui::SameLine(0, 0);
            ImGui::PushFont(a.mono, 0);
            for (size_t c = 0; c < r.cells.size(); c++) {
                if (c) ImGui::TableNextColumn();
                if ((int)c == r.tint) ImGui::TextColored(r.good ? pal::okGreen() : pal::warnAmber(), "%s", r.cells[c].c_str());
                else if (r.dim) ImGui::TextDisabled("%s", r.cells[c].c_str());
                else ImGui::TextUnformatted(r.cells[c].c_str());
            }
            ImGui::PopFont();
            ImGui::PopID();
        }
    ImGui::EndTable();
    if (hit) choose(a, v, hit->at);
}

void tab(App& a) {
    State& s = state(a);
    if (isAtcs(a)) subNav("railatcs", s.view, {tr("Packets"), tr("Waysides"), tr("Channels")});
    else subNav("railptc", s.view, {tr("Packets"), tr("Waysides"), tr("Radios"), tr("Channels")});
    if (!live(a)) { ImGui::TextDisabled("%s", idleText(a)); return; }
    bar(a);
    const View v = viewOf(a);
    if (v == Channels && isAtcs(a)) helpHint(tr("Failed checks"), tr("A packet that fails its check is only counted here: it is not in the list of packets."));
    const bool detail = v == Packets && s.detail.id != 0;
    const float H = ImGui::GetContentRegionAvail().y;
    const float tableH = detail ? std::max(100.f * gUi, H * 0.5f) : H;
    const Rows& o = rowsOf(a);
    if (!o.rows.empty()) table(a, tableH);
    else {
        ImGui::PushTextWrapPos(0);
        ImGui::TextDisabled("%s", a.rx.rail.state == 0 ? tr("No channel can be received: raise the sample rate or tune to the band.")
            : o.total ? tr("Nothing matches. Clear the search or the filters.") : v == Packets ? tr("no packets yet") : tr("nothing heard yet"));
        ImGui::PopTextWrapPos();
    }
    if (detail && s.detail.id != 0) detailPane(a, s.detail, isAtcs(a));
}

// the waysides once more on the right: a click shows the packets of one
void list(App& a) {
    if (!live(a)) { ImGui::TextDisabled("%s", idleText(a)); return; }
    const RailTelemetry& t = a.rx.rail;
    const bool atcs = isAtcs(a);
    clearButton(a);
    const size_t n = sizeOf(t, atcs, Waysides);
    if (!n) { ImGui::TextDisabled("%s", tr("nothing heard yet")); return; }
    if (ImGui::BeginChild("##raillist", ImVec2(0, 0))) {
        const Pick& pick = state(a).pick;
        size_t hit = n;
        ImGui::PushFont(a.mono, 0);
        ImGuiListClipper clip;
        clip.Begin((int)n);
        while (clip.Step())
            for (int i = clip.DisplayStart; i < clip.DisplayEnd; i++) {
                const size_t at = (size_t)i;
                const std::string& name = atcs ? t.atcsWaysides[at].address.text : t.ptcWaysides[at].id;
                const std::string& key = atcs ? t.atcsWaysides[at].address.digits : name;
                const int64_t last = atcs ? t.atcsWaysides[at].lastWall : t.ptcWaysides[at].lastWall;
                ImGui::PushID(i);
                if (ImGui::Selectable("##unit", pick.view == Waysides && pick.key == key, ImGuiSelectableFlags_AllowOverlap)) hit = at;
                ImGui::SameLine(0, 0);
                ImGui::Text("%s  %s", timefmt::clock(last).c_str(), name.c_str());
                ImGui::PopID();
            }
        ImGui::PopFont();
        if (hit < n) choose(a, Waysides, hit);
    }
    ImGui::EndChild();
}

const char* stateText(int state) { return state == 2 ? tr("receiving") : state == 1 ? tr("listening") : tr("waiting for samples"); }

void receiver(App& a) {
    if (!live(a)) { ImGui::TextDisabled("%s", idleText(a)); return; }
    const RailTelemetry& t = a.rx.rail;
    size_t active = 0;
    bool heard = false;
    for (const ChannelState& c : t.channels) { active += c.active; heard |= c.lastSec >= 0; }
    kvRow(a, N_("state"), "%s", stateText(t.state));
    kvRow(a, N_("channels"), N_("%zu received at once, %zu active"), t.channels.size(), active);
    kvRow(a, N_("packets"), N_("%llu good, %llu failed"), (unsigned long long)t.blocksOk, (unsigned long long)t.blocksBad);
    kvRow(a, N_("last packet"), "%s", heard ? text("SNR %.0f dB, %+.0f Hz", t.snrDb, t.cfoHz).c_str() : "-");
    kvRow(a, N_("centre"), "%.4f MHz", t.centerHz / 1e6);
    kvRow(a, N_("input"), "%.3f Msps", t.inputRate / 1e6);
    ImGui::Spacing();
    helpHint(tr("Help"), helpText(isAtcs(a)));
}

void tuner(App& a, bool& retune) {
    static const std::vector<double> kCentres[2] = {dect2::railCentresMhz(System::Atcs), dect2::railCentresMhz(System::Ptc)};
    const bool atcs = isAtcs(a);
    helpHint(tr("Centre"), tr("Tunes to the middle of a band. Every channel that fits the sample rate is received at once."));
    for (const double f : kCentres[atcs ? 0 : 1]) {
        const std::string label = text("%.7g MHz", f);
        sameLineIf(ImGui::CalcTextSize(label.c_str()).x + 2 * ImGui::GetStyle().FramePadding.x, 8 * gUi);
        if (ImGui::SmallButton(label.c_str())) { tuneFreq(a, f); retune = true; }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", !atcs ? tr("The PTC channels at 220 MHz") : f > 930 ? tr("The channels of the base stations") : tr("The channels of the field units"));
    }
}

void status(App& a) {
    const bool on = live(a);
    const RailTelemetry& t = a.rx.rail;
    StatusPanel panel;
    statusIqLamp(a);
    lamp(tr("Packets"), !on ? 0 : t.dataValid ? 1 : 0);
    statusState(a, on, [&] { return dect2::railSummary(t); });
}

void summary(const App& a, std::string& l1, std::string& l2) {
    l1 = isAtcs(a) ? "ATCS" : "PTC";
    if (live(a)) l2 = dect2::railSummary(a.rx.rail);
}

constexpr ModeUi screens(const char* name) {
    return {.sideTitle = N_("WAYSIDES"), .tabName = name, .tabIcon = Ic::Signal, .tab = tab, .receiver = receiver, .list = list, .status = status, .summary = summary, .tuner = tuner};
}

} // namespace

extern const ModeUi kAtcsUi, kPtcUi;
const ModeUi kAtcsUi = screens("ATCS");
const ModeUi kPtcUi = screens("PTC");
