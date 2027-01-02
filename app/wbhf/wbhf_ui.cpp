// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2027 Kristijonas Adomaitis and OnAir contributors

// Screens of the wideband HF data mode (MIL-STD-188-110D Appendix D, 3 to 48 kHz): the messages with their bytes as text and as hex, the
// transmission on the air now, and the signal. Receive only.
#include "app.h"
#include "state/kept.h"
#include "state/results_export.h"
#include "ui/mode_visibility.h"
#include "ui/table_widths.h"
#include "ui/ui_common.h"
#include "dect2/common/incognito.h"
#include "dect2/common/time_fmt.h"
#include "dect2/common/u8file.h"
#include "dect2/wbhf/wbhf_rx.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace {

using dect2::WbhfMessage;
using dect2::WbhfTelemetry;
using Place = dect2::WbhfReceiver::Place;
using Bytes = std::vector<uint8_t>;
namespace timefmt = dect2::timefmt;

enum View { Messages, OnAir, Signal };
constexpr int kBandwidths[] = {0, 3, 6, 9, 12, 15, 18, 21, 24, 30, 36, 42, 48};   // kHz; 0: the receiver finds it
constexpr size_t kHexLine = 16, kTextLine = 96;                                   // bytes in a line of the two views

struct Row {
    std::shared_ptr<const WbhfMessage> m;
    std::vector<std::string> cells;
};
constexpr size_t kResultCell = 9, kDoubtCell = 10;

struct Rows {
    struct Key {
        const WbhfMessage *first = nullptr, *last = nullptr;   // a message in the list never changes
        size_t total = 0;
        int zone = -1;
        std::string filter, language;
        bool operator==(const Key&) const = default;
    } key;
    std::vector<std::string> heads;
    std::vector<Row> rows;
};

struct Detail {                                     // holds the message: it stays readable after it has left the list
    std::shared_ptr<const WbhfMessage> m;           // null: none chosen
    std::string language;
    int zone = 0;
    std::vector<std::pair<const char*, std::string>> fields;
    std::vector<std::pair<uint32_t, uint32_t>> lines;   // of the text view: first byte, number of bytes
};

struct Live {                                       // what the screen makes of one report
    const void* from = nullptr;
    uint64_t seq = 0;
    int hex = -1;
    bool fresh = false;                             // new since the newest bytes were drawn last
    std::string tail;
    std::vector<float> delayMs, levelDb;
};

struct State {
    int view = Messages;
    int hex = 0;                                    // bytes as 0 text, 1 hex
    char filter[64] = "";
    int bandwidthKHz = 0, place = 0;                // the user's choice, remembered
    int appliedKHz = -1, appliedPlace = -1;
    Kept kept;
    Rows rows;
    Detail detail;
    Live now;
    std::string note;
};
State S;

bool live(const App& a) { return a.rx.standard == 920; }   // the engine reports its standard code minus one
const char* idleText(const App& a) { return a.engine.running() ? tr("starting") : tr("stopped"); }

// ---- texts

template <class... A> std::string text(const char* fmt, A... v) { char b[200]; snprintf(b, sizeof b, fmt, v...); return b; }

const char* helpText() {
    return tr("Receive only. The bytes are shown as they were sent. They may be encrypted or belong to a higher protocol; nothing is decrypted.\n\n"
              "A transmission can only be read from its beginning.\n\n"
              "The standard has no check sum, so nothing proves that a block is right. A block is called doubtful when the decoder had to correct too much.\n\n"
              "Checked with our own test signals only, no real recording yet. The preamble lengths above 24 kHz are a guess, because the standard leaves them open.");
}

// the names the receiver gives, for the catalogs
[[maybe_unused]] const char* const kInterleavers[] = {N_("ultra short"), N_("short"), N_("medium"), N_("long")};
std::string interleaverText(const dect2::WbhfMode& m) { return m.interleaver.empty() ? "-" : tr(m.interleaver.c_str()); }
std::string modulationText(const dect2::WbhfMode& m) { return m.codeRate.empty() ? m.modulation : m.modulation + " " + m.codeRate; }

char shownChar(uint8_t c) { return c == '\t' ? ' ' : c >= 32 && c < 127 ? (char)c : '.'; }

std::string hexOf(const uint8_t* d, size_t n) {
    static const char* const digit = "0123456789ABCDEF";
    std::string s;
    s.reserve(n * 3);
    for (size_t i = 0; i < n; i++) { if (i) s += i % kHexLine ? ' ' : '\n'; s += digit[d[i] >> 4]; s += digit[d[i] & 15]; }
    return s;
}
std::string textOf(const uint8_t* d, size_t n) {    // with the line breaks as sent
    std::string s;
    s.reserve(n);
    for (size_t i = 0; i < n; i++) {
        if (d[i] == '\r' && i + 1 < n && d[i + 1] == '\n') continue;
        s += d[i] == '\n' || d[i] == '\r' ? '\n' : shownChar(d[i]);
    }
    return s;
}
std::string textLine(const uint8_t* d, size_t n) {  // on one line
    std::string s(n, ' ');
    for (size_t i = 0; i < n; i++) s[i] = shownChar(d[i]);
    return s;
}

std::vector<std::pair<uint32_t, uint32_t>> linesOf(const Bytes& d) {
    std::vector<std::pair<uint32_t, uint32_t>> v;
    size_t from = 0;
    for (size_t i = 0; i < d.size(); i++) {
        const bool pair = d[i] == '\r' && i + 1 < d.size() && d[i + 1] == '\n';
        if (d[i] == '\n' || d[i] == '\r') { v.emplace_back((uint32_t)from, (uint32_t)(i - from)); i += pair; from = i + 1; }
        else if (i + 1 - from == kTextLine) { v.emplace_back((uint32_t)from, (uint32_t)kTextLine); from = i + 1; }
    }
    if (from < d.size()) v.emplace_back((uint32_t)from, (uint32_t)(d.size() - from));
    return v;
}

bool doubtful(const WbhfMessage& m, size_t from, size_t n) {   // do these bytes touch a doubtful block
    if (!m.blockBytes || m.badBlocks.empty()) return false;
    const auto at = std::lower_bound(m.badBlocks.begin(), m.badBlocks.end(), (uint32_t)(from / m.blockBytes));
    return at != m.badBlocks.end() && *at <= (from + (n ? n - 1 : 0)) / m.blockBytes;
}

// ---- the list of messages

std::vector<std::string> cellsOf(const WbhfMessage& m) {
    return {timefmt::clock(m.wallTime), text("%d kHz", m.mode.bandwidthKHz), std::to_string(m.mode.wid), modulationText(m.mode), std::to_string(m.mode.bitRate), interleaverText(m.mode), text("%.0f dB", m.snrDb),
            std::to_string(m.size), textLine(m.bytes.data(), std::min<size_t>(m.bytes.size(), 32)), m.complete ? tr("complete") : tr("cut off"),
            m.blocksBad ? text("%u / %u", m.blocksBad, m.blocks) : std::string("-")};
}

// The one place the lines are made: for the table, the filter, Copy and the file. Made again only when something they show has changed.
const Rows& rowsOf(const App& a) {
    const auto& list = a.rx.wbhf.messages;
    Rows::Key key{list.empty() ? nullptr : list.front().get(), list.empty() ? nullptr : list.back().get(), list.size(), (int)timefmt::zone(), S.filter, i18n::current()};
    Rows& o = S.rows;
    if (key == o.key) return o;
    o.key = std::move(key);
    o.heads = {tr(timefmt::headTime()), tr("Bandwidth"), tr("Waveform"), tr("Modulation"), tr("Bit/s"), tr("Interleaver"), "SNR", tr("Bytes"), tr("Beginning"), tr("Result"), tr("Doubtful blocks")};
    o.rows.clear();
    const std::string want = modevis::lowerAscii(S.filter);
    for (const auto& m : list) {
        Row r{m, cellsOf(*m)};
        if (!want.empty()) {
            std::string all = textLine(m->bytes.data(), std::min<size_t>(m->bytes.size(), 4096));
            for (const std::string& c : r.cells) { all += '\n'; all += c; }
            if (!modevis::containsNoCase(all, want)) continue;
        }
        o.rows.push_back(std::move(r));
    }
    return o;
}

// the file: every field as it is, without rounding for the screen or translation
resexp::Table exportTable(const App& a) {
    resexp::Table x;
    x.cols = {"time_utc", "bandwidth_khz", "waveform_id", "modulation", "code_rate", "bit_rate", "interleaver", "constraint_length", "snr_db", "offset_hz", "duration_s", "size_bytes", "complete",
              "blocks", "doubtful_blocks", "doubtful_block_numbers", "block_bytes", "channel_errors", "channel_bits"};
    for (const Row& r : rowsOf(a).rows) {
        const WbhfMessage& m = *r.m;
        std::string bad;
        for (const uint32_t b : m.badBlocks) { if (!bad.empty()) bad += ' '; bad += std::to_string(b + 1); }
        x.add({m.wallTime > 0 ? timefmt::format(m.wallTime, timefmt::Zone::Utc, timefmt::Style::DateClock, false) : std::string(), std::to_string(m.mode.bandwidthKHz), std::to_string(m.mode.wid), m.mode.modulation,
               m.mode.codeRate, std::to_string(m.mode.bitRate), m.mode.interleaver, std::to_string(m.mode.constraintLength), resexp::num(m.snrDb, 1), resexp::num(m.cfoHz, 1), resexp::num(m.durationSec, 2),
               std::to_string(m.size), m.complete ? "1" : "0", std::to_string(m.blocks), std::to_string(m.blocksBad), bad, std::to_string(m.blockBytes), std::to_string(m.channelErrors),
               std::to_string(m.channelBits)}, (double)m.wallTime);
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

// ---- one message in full

std::string errorsText(uint64_t errors, uint64_t bits) {
    return bits ? text(tr("%llu of %llu bits (%.2f %%)"), (unsigned long long)errors, (unsigned long long)bits, 100.0 * (double)errors / (double)bits) : std::string("-");
}

std::string doubtfulText(const WbhfMessage& m) {    // counted from 1
    if (!m.blocksBad) return tr("none");
    constexpr size_t kMost = 8;
    std::string s;
    for (size_t i = 0; i < m.badBlocks.size() && i < kMost; i++) {
        const unsigned long long b = m.badBlocks[i], from = b * m.blockBytes;
        if (i) s += ", ";
        s += text(tr("%llu (bytes %llu to %llu)"), b + 1, from, std::max(from + 1, std::min<unsigned long long>(from + m.blockBytes, m.size)) - 1);
    }
    return m.blocksBad > std::min(m.badBlocks.size(), kMost) ? s + " ..." : s;
}

void describe(Detail& d) {
    const WbhfMessage& m = *d.m;
    d.language = i18n::current(); d.zone = (int)timefmt::zone();
    d.fields.clear();
    const auto add = [&](const char* k, std::string v) { d.fields.emplace_back(k, std::move(v)); };
    add(N_("time"), timefmt::show(m.wallTime, timefmt::Style::DateClock));
    add(N_("duration"), text("%.1f s", m.durationSec));
    add(N_("bandwidth"), text("%d kHz", m.mode.bandwidthKHz));
    add(N_("waveform"), text("%d, %s, %d bit/s", m.mode.wid, modulationText(m.mode).c_str(), m.mode.bitRate));
    add(N_("interleaver"), interleaverText(m.mode) + text(", K %d", m.mode.constraintLength));
    add("SNR", text("%.1f dB", m.snrDb));
    add(N_("frequency error"), text("%+.1f Hz", m.cfoHz));
    add(N_("size"), text(tr("%llu bytes"), (unsigned long long)m.size) + ", " + (m.complete ? tr("complete") : tr("cut off")));
    if (m.size > m.bytes.size()) add(N_("kept"), text(tr("only the first %llu bytes"), (unsigned long long)m.bytes.size()));
    add(N_("blocks"), std::to_string(m.blocks));
    add(N_("doubtful blocks"), doubtfulText(m));
    add(N_("channel errors"), errorsText(m.channelErrors, m.channelBits));
}

void choose(const std::shared_ptr<const WbhfMessage>& m) {
    S.view = Messages;
    if (S.detail.m == m) return;
    S.detail.m = m;
    S.detail.lines = linesOf(m->bytes);
    describe(S.detail);
}

void saveBytes(const WbhfMessage& m) {
    const std::string path = saveFileDialog(("hfdata-" + resexp::stamp() + "-" + std::to_string(m.id) + ".bin").c_str());
    if (path.empty()) return;
    dect2::SaveStream o(dect2::u8file(path), std::ios::binary);
    o.write(reinterpret_cast<const char*>(m.bytes.data()), (std::streamsize)m.bytes.size());
    o.flush();
    S.note = (o ? std::string(tr("saved")) : std::string(tr("could not write"))) + " " + path;
}

void textOrHex() {
    ImGui::RadioButton(trw("Text"), &S.hex, 0);
    ImGui::SameLine();
    ImGui::RadioButton(trw("Hex"), &S.hex, 1);
}

// the bytes line by line, only the lines on screen; the lines of a doubtful block in amber
void bytesView(App& a, const Detail& d, float height) {
    const WbhfMessage& m = *d.m;
    ImGui::PushID((int)m.id);                       // each message and each view scrolls on its own
    if (ImGui::BeginChild(S.hex ? "##wbhfhex" : "##wbhftext", ImVec2(0, height), ImGuiChildFlags_Borders, ImGuiWindowFlags_HorizontalScrollbar)) {
        ImGui::PushFont(a.mono, 0);
        ImGuiListClipper clip;
        clip.Begin(S.hex ? (int)((m.bytes.size() + kHexLine - 1) / kHexLine) : (int)d.lines.size());
        while (clip.Step())
            for (int i = clip.DisplayStart; i < clip.DisplayEnd; i++) {
                const size_t from = S.hex ? (size_t)i * kHexLine : d.lines[(size_t)i].first;
                const size_t n = S.hex ? std::min(kHexLine, m.bytes.size() - from) : d.lines[(size_t)i].second;
                const uint8_t* const p = m.bytes.data() + from;
                const std::string line = S.hex ? text("%07llu  %-47s  ", (unsigned long long)from, hexOf(p, n).c_str()) + textLine(p, n) : textLine(p, n);
                if (doubtful(m, from, n)) ImGui::TextColored(pal::warnAmber(), "%s", line.c_str());
                else ImGui::TextUnformatted(line.c_str());
            }
        ImGui::PopFont();
    }
    ImGui::EndChild();
    ImGui::PopID();
}

void detailPane(App& a, Detail& d) {
    if (d.language != i18n::current() || d.zone != (int)timefmt::zone()) describe(d);
    bool shut = false;
    if (ImGui::BeginChild("##wbhfdetail", ImVec2(0, 0), ImGuiChildFlags_Borders)) {
        const Bytes& b = d.m->bytes;
        textOrHex();
        flowNext(10 * gUi);
        ImGui::BeginDisabled(b.empty());
        if (ImGui::Button(trw("Save bytes..."))) saveBytes(*d.m);
        flowNext();
        if (ImGui::Button(trw("Copy"))) ImGui::SetClipboardText((S.hex ? hexOf(b.data(), b.size()) : textOf(b.data(), b.size())).c_str());
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Copies the bytes as they are shown, as text or as hex"));
        ImGui::EndDisabled();
        flowNext();
        shut = ImGui::Button(trw("Close"));
        if (!d.m->badBlocks.empty()) {
            flowNext(10 * gUi);
            ImGui::AlignTextToFramePadding();
            ImGui::TextColored(pal::warnAmber(), "%s", tr("This colour: bytes of a doubtful block"));
        }
        flowBreak();
        const ImVec2 room = ImGui::GetContentRegionAvail();
        const bool beside = room.x > 820 * gUi;     // the fields on the left, else above
        const auto fields = [&] { for (const auto& [k, v] : d.fields) kvRow(a, k, "%s", v.c_str()); };
        if (beside) {
            if (ImGui::BeginChild("##wbhffields", ImVec2(330 * gUi, 0))) fields();
            ImGui::EndChild();
            ImGui::SameLine();
        } else fields();
        if (b.empty()) ImGui::TextDisabled("%s", tr("no bytes"));
        else bytesView(a, d, beside ? 0.f : std::max(160 * gUi, ImGui::GetContentRegionAvail().y));
    }
    ImGui::EndChild();
    if (shut) d.m.reset();
}

// ---- screens

void clearButton(App& a) {
    if (ImGui::Button(trw("Clear"))) { a.engine.wbhf().clearResults(); S.detail.m.reset(); }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Forgets every message received so far"));
}

void bar(App& a) {
    ImGui::SetNextItemWidth(std::min(190 * gUi, ImGui::GetContentRegionAvail().x));
    ImGui::InputTextWithHint("##wbhff", tr("Filter"), S.filter, sizeof S.filter);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Searches the columns and the first 4096 bytes of every message"));
    flowNext(10 * gUi);
    clearButton(a); flowNext();
    const Rows& o = rowsOf(a);
    ImGui::BeginDisabled(o.rows.empty());
    if (ImGui::Button(trw("Copy"))) copyRows(o);
    ImGui::EndDisabled();
    flowNext();
    resexp::saveButton([&a] { return exportTable(a); }, "wbhf_messages", S.note, "svwbhf", true);
    flowNext(10 * gUi);
    ImGui::AlignTextToFramePadding();
    ImGui::TextDisabled("%zu / %zu", o.rows.size(), o.key.total);
    flowNext(10 * gUi);
    ImGui::AlignTextToFramePadding();
    helpHint(tr("Help"), helpText());
    if (!S.note.empty()) { flowNext(10 * gUi); ImGui::AlignTextToFramePadding(); ImGui::TextDisabled("%s", S.note.c_str()); }
    flowBreak();
}

void table(App& a, float height) {
    const Rows& o = rowsOf(a);
    std::shared_ptr<const WbhfMessage> hit;
    if (!ImGui::BeginTable("##wbhfm", (int)o.heads.size(), ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_ScrollX | ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_BordersInnerV, ImVec2(0, height)))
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
            ImGui::PushID((int)r.m->id);
            // at the press, not at the release: a new message moves the lines in between
            if (ImGui::Selectable("##row", S.detail.m == r.m, ImGuiSelectableFlags_SpanAllColumns | ImGuiSelectableFlags_AllowOverlap) || ImGui::IsItemClicked()) hit = r.m;
            ImGui::SameLine(0, 0);
            ImGui::PushFont(a.mono, 0);
            for (size_t c = 0; c < r.cells.size(); c++) {
                if (c) ImGui::TableNextColumn();
                if ((c == kResultCell && !r.m->complete) || (c == kDoubtCell && r.m->blocksBad)) ImGui::TextColored(pal::warnAmber(), "%s", r.cells[c].c_str());
                else ImGui::TextUnformatted(r.cells[c].c_str());
            }
            ImGui::PopFont();
            ImGui::PopID();
        }
    ImGui::EndTable();
    if (hit) choose(hit);
}

void note(const char* t) {
    ImGui::PushTextWrapPos(0);
    ImGui::TextDisabled("%s", t);
    ImGui::PopTextWrapPos();
}

void messagesView(App& a) {
    bar(a);
    const float H = ImGui::GetContentRegionAvail().y;
    const Rows& o = rowsOf(a);
    if (!o.rows.empty()) table(a, S.detail.m ? std::max(100 * gUi, H * 0.4f) : H);
    else note(o.key.total ? tr("Nothing matches. Clear the search or the filters.") : tr("No messages yet. A message appears here when its transmission ends."));
    if (S.detail.m) detailPane(a, S.detail);
}

// made once for every report
const Live& liveOf(const App& a) {
    const WbhfTelemetry& t = a.rx.wbhf;
    Live& o = S.now;
    if (o.from == &a && o.seq == t.seq && o.hex == S.hex) return o;
    o.from = &a; o.seq = t.seq; o.hex = S.hex;
    o.fresh = true;
    const Bytes& b = t.messageTail;
    o.tail = S.hex ? hexOf(b.data(), b.size()) : textOf(b.data(), b.size());
    o.delayMs.clear(); o.levelDb.clear();
    const float top = t.delayProfile.empty() ? 0.f : *std::max_element(t.delayProfile.begin(), t.delayProfile.end());
    if (top > 0)
        for (size_t i = 0; i < t.delayProfile.size(); i++) {
            o.delayMs.push_back((float)(t.delayFirstMs + (double)i * t.delayStepMs));
            o.levelDb.push_back(std::max(-40.f, 10 * std::log10(std::max(1e-9f, t.delayProfile[i] / top))));
        }
    return o;
}

std::string stateText(const WbhfTelemetry& t) {
    if (t.inputRate <= 0) return tr("waiting for samples");
    if (t.state == 2) return tr("receiving data");
    if (t.state == 1) return text(tr("preamble heard, the data begin in %.1f s"), t.dataInSec);
    if (std::max(3, S.bandwidthKHz) * 1e3 > t.inputRate) return tr("the sample rate is too low for this bandwidth");
    return tr("waiting for the beginning of a transmission");
}

void modeRows(const App& a, const dect2::WbhfMode& m) {
    kvRow(a, N_("bandwidth"), "%d kHz", m.bandwidthKHz);
    kvRow(a, N_("waveform"), "%d, %s, %d bit/s", m.wid, modulationText(m).c_str(), m.bitRate);
    kvRow(a, N_("interleaver"), "%s, K %d", interleaverText(m).c_str(), m.constraintLength);
}

void onAirView(App& a) {
    const WbhfTelemetry& t = a.rx.wbhf;
    kvRow(a, N_("state"), "%s", stateText(t).c_str());
    if (t.state == 0) { note(tr("Nothing is being received. What was received before is under Messages.")); return; }
    if (t.mode.bandwidthKHz) modeRows(a, t.mode);
    kvRow(a, "SNR", "%.1f dB", t.snrDb);
    if (t.state != 2) return;
    kvRow(a, N_("so far"), N_("%llu bytes"), (unsigned long long)t.messageBytes);
    ImGui::Spacing();
    ImGui::AlignTextToFramePadding();
    ImGui::TextDisabled("%s", tr("Newest bytes"));
    ImGui::SameLine(0, 10 * gUi);
    textOrHex();
    const Live& o = liveOf(a);
    if (ImGui::BeginChild("##wbhftail", ImVec2(0, 0), ImGuiChildFlags_Borders)) {
        const bool atEnd = ImGui::GetScrollY() >= ImGui::GetScrollMaxY() - 2;   // stays where the user has scrolled to
        ImGui::PushFont(a.mono, 0);
        ImGui::PushTextWrapPos(0);
        ImGui::TextUnformatted(o.tail.c_str());
        ImGui::PopTextWrapPos();
        ImGui::PopFont();
        if (S.now.fresh && atEnd) ImGui::SetScrollHereY(1);
        S.now.fresh = false;
    }
    ImGui::EndChild();
}

void signalRows(App& a) {
    const WbhfTelemetry& t = a.rx.wbhf;
    kvRow(a, N_("state"), "%s", stateText(t).c_str());
    if (t.mode.bandwidthKHz) {                      // of the signal now or last
        modeRows(a, t.mode);
        kvRow(a, "SNR", "%.1f dB", t.snrDb);
        kvRow(a, N_("frequency error"), "%+.1f Hz", t.cfoHz);
        kvRow(a, N_("clock error"), "%+.1f ppm", t.clockPpm);
    }
    kvRow(a, N_("preambles"), "%llu", (unsigned long long)t.preambles);
    kvRow(a, N_("blocks"), N_("%llu good, %llu doubtful"), (unsigned long long)t.blocksOk, (unsigned long long)t.blocksBad);
    kvRow(a, N_("channel errors"), "%s", errorsText(t.channelErrors, t.channelBits).c_str());
    kvRow(a, N_("input"), "%.3f Msps", t.inputRate / 1e6);
}

void delayPlot(const Live& o, ImVec2 size) {
    if (!plt::BeginPlot("##wbhfdelay", size, plt::Flags_NoLegend | plt::Flags_NoTitle)) return;
    plt::SetupAxes(tr("delay (ms)"), "dB");
    if (!o.delayMs.empty()) plt::SetupAxisLimits(plt::X1, o.delayMs.front(), std::max(o.delayMs.back(), o.delayMs.front() + 0.1f), plt::Cond_Always);
    plt::SetupAxisLimits(plt::Y1, -40, 3, plt::Cond_Always);
    if (!o.delayMs.empty()) {
        plt::Spec s;
        s.LineColor = pal::accent(); s.LineWeight = 1.4f;
        plt::PlotLine("delay", o.delayMs.data(), o.levelDb.data(), (int)o.delayMs.size(), s);
    }
    plt::EndPlot();
}

void signalView(App& a) {
    signalRows(a);
    helpHint(tr("Help"), helpText());
    ImGui::Spacing();
    const WbhfTelemetry& t = a.rx.wbhf;
    const float captionH = ImGui::GetTextLineHeightWithSpacing();
    const ImVec2 room = ImGui::GetContentRegionAvail();
    const float side = std::clamp(std::min(room.x, room.y - captionH), 140 * gUi, 260 * gUi);
    ImGui::BeginGroup();
    captionFit(side, "%s", tr("Constellation"));
    scatter("##wbhfcon", t.constellation, ImVec2(side, side), 1.7, pal::accent());
    ImGui::EndGroup();
    sameLineIf(260 * gUi, 12 * gUi);
    const float w = std::clamp(ImGui::GetContentRegionAvail().x, 140 * gUi, 460 * gUi);
    ImGui::BeginGroup();
    captionFit(w, "%s", tr("Echoes: the level by delay, against the strongest path"));
    delayPlot(liveOf(a), ImVec2(w, side));
    ImGui::EndGroup();
}

void tab(App& a) {
    subNav("wbhf", S.view, {tr("Messages"), tr("On air now"), tr("Signal")});
    if (!live(a)) { ImGui::TextDisabled("%s", idleText(a)); return; }
    if (S.view == OnAir) onAirView(a);
    else if (S.view == Signal) signalView(a);
    else messagesView(a);
}

// the messages once more on the right: a click opens one
void list(App& a) {
    if (!live(a)) { ImGui::TextDisabled("%s", idleText(a)); return; }
    clearButton(a);
    const auto& all = a.rx.wbhf.messages;
    if (all.empty()) { ImGui::TextDisabled("%s", tr("no messages yet")); return; }
    if (ImGui::BeginChild("##wbhflist", ImVec2(0, 0))) {
        std::shared_ptr<const WbhfMessage> hit;
        ImGui::PushFont(a.mono, 0);
        ImGuiListClipper clip;
        clip.Begin((int)all.size());
        while (clip.Step())
            for (int i = clip.DisplayStart; i < clip.DisplayEnd; i++) {
                const auto& m = all[(size_t)i];
                ImGui::PushID((int)m->id);
                if (ImGui::Selectable("##message", S.detail.m == m, ImGuiSelectableFlags_AllowOverlap) || ImGui::IsItemClicked()) hit = m;
                ImGui::SameLine(0, 0);
                ImGui::Text("%s  %d kHz  %llu %s", timefmt::clock(m->wallTime).c_str(), m->mode.bandwidthKHz, (unsigned long long)m->size, tr("bytes"));
                ImGui::PopID();
            }
        ImGui::PopFont();
        if (hit) choose(hit);
    }
    ImGui::EndChild();
}

void receiver(App& a) {
    if (!live(a)) { ImGui::TextDisabled("%s", idleText(a)); return; }
    signalRows(a);
    ImGui::Spacing();
    helpHint(tr("Help"), helpText());
}

void tick(App& a) {
    S.kept.sync({{"wbhfBandwidth", &S.bandwidthKHz, 0, 48}, {"wbhfPlace", &S.place, 0, 2}});
    if (std::find(std::begin(kBandwidths), std::end(kBandwidths), S.bandwidthKHz) == std::end(kBandwidths)) S.bandwidthKHz = 0;
    if (S.appliedKHz != S.bandwidthKHz) { a.engine.wbhf().setBandwidthKhz(S.bandwidthKHz); S.appliedKHz = S.bandwidthKHz; }
    if (S.appliedPlace != S.place) { a.engine.wbhf().setPlacement(S.place == 1 ? Place::Upper : S.place == 2 ? Place::Lower : Place::Centred); S.appliedPlace = S.place; }
}

void tuner(App&, bool&) {                           // tick() saves and applies the choice
    helpHint(tr("Bandwidth"), tr("Of the signal. Found by itself: every width that fits the sample rate is tried. Choosing the right one saves work and false starts."));
    sameLineIf(150 * gUi, 5 * gUi);
    ImGui::SetNextItemWidth(150 * gUi);
    const auto name = [](int kHz) { return kHz ? text("%d kHz", kHz) : std::string(tr("Find it by itself")); };
    if (ImGui::BeginCombo("##wbhfbw", name(S.bandwidthKHz).c_str(), ImGuiComboFlags_HeightLarge)) {
        for (const int kHz : kBandwidths) {
            ImGui::PushID(kHz);
            if (ImGui::Selectable("##kHz", kHz == S.bandwidthKHz, ImGuiSelectableFlags_AllowOverlap)) S.bandwidthKHz = kHz;
            ImGui::SameLine(0, 0);
            ImGui::TextUnformatted(name(kHz).c_str());
            ImGui::PopID();
        }
        ImGui::EndCombo();
    }
    flowNext(12 * gUi);
    helpHint(tr("Signal position"), tr("Where the signal lies. Centred: its middle is on the tuned frequency. Upper or lower sideband dial: the tuned frequency is the dial of a sideband radio, and the signal lies above or below it."));
    sameLineIf(210 * gUi, 5 * gUi);
    ImGui::SetNextItemWidth(210 * gUi);
    const char* const places[] = {tr("Centred on the frequency"), tr("Upper sideband dial"), tr("Lower sideband dial")};
    ImGui::Combo("##wbhfplace", &S.place, places, 3);
}

void status(App& a) {
    const bool on = live(a);
    const WbhfTelemetry& t = a.rx.wbhf;
    StatusPanel panel;
    statusIqLamp(a);
    lamp(tr("Signal"), on && t.state > 0 ? 1 : 0); flowNext(10 * gUi);
    lamp(tr("Data"), !on ? 0 : t.dataValid ? 1 : t.state == 2 ? 2 : 0);
    statusState(a, on, [&] { return dect2::wbhfSummary(t); });
}

void summary(const App& a, std::string& l1, std::string& l2) {
    l1 = tr("Wideband HF data (110D)");
    if (live(a)) l2 = dect2::wbhfSummary(a.rx.wbhf);
}

} // namespace

extern const ModeUi kWbhfUi;
const ModeUi kWbhfUi = {.sideTitle = N_("MESSAGES"), .tabName = N_("HF data"), .tabIcon = Ic::Signal, .tab = tab, .receiver = receiver, .list = list, .status = status, .summary = summary, .tuner = tuner, .tick = tick};
