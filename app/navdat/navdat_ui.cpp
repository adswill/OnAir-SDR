// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Screens of NAVDAT, the digital maritime broadcast after NAVTEX: the messages with their text or file, the message on the air now, and the
// signal. Receive only.
#include "app.h"
#include "state/kept.h"
#include "state/per_rx.h"
#include "state/results_export.h"
#include "ui/mode_visibility.h"
#include "ui/table_widths.h"
#include "ui/typography.h"
#include "ui/ui_common.h"
#include "dect2/common/incognito.h"
#include "dect2/common/time_fmt.h"
#include "dect2/navdat/navdat_rx.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string>
#include <utility>
#include <vector>

namespace {

using dect2::NavdatMessage;
using dect2::NavdatTelemetry;
using dect2::navdat::MessageHead;
namespace navdat = dect2::navdat;
namespace timefmt = dect2::timefmt;

enum View { Messages, OnAir, Signal };

struct Row {
    size_t at = 0;                 // in the telemetry's list
    uint32_t id = 0;
    bool complete = false;
    std::vector<std::string> cells;
};
constexpr size_t kStatusCell = 7;  // drawn in a status colour

struct Rows {
    struct Key {
        const App* app = nullptr;
        const void* from = nullptr;   // the second mode's report has its own list
        uint64_t seq = 0;
        int zone = 0;
        std::string filter, language;
        bool operator==(const Key&) const = default;
    } key;
    size_t total = 0;
    std::vector<std::string> heads;
    std::vector<Row> rows;
};

struct Detail {                    // a copy: the message stays readable after it has left the list
    const App* app = nullptr;      // its receiver
    NavdatMessage m;               // id 0: none chosen
    std::vector<uint8_t> data;
    std::string text, language;
    int zone = 0;
    std::vector<std::pair<const char*, std::string>> fields;
};

struct LiveText {                  // of the message on the air, read again only when a packet was added
    const App* app = nullptr;
    int number = -1, received = -1;
    double firstSec = -1;
    std::string text;
};

struct State {
    int view = Messages;
    char filter[64] = "";
    Rows rows;
    Detail detail;
    LiveText onAir;
    std::string note;
    bool autoAssume = true;
};
State S;

bool live(const App& a) { return a.rx.standard == 919; }   // the engine reports its standard code minus one
const char* idleText(const App& a) { return a.engine.running() ? tr("starting") : tr("stopped"); }

// ---- texts

template <class... A> std::string text(const char* fmt, A... v) { char b[300]; snprintf(b, sizeof b, fmt, v...); return b; }

// the names the decoder gives (subjectName, broadcastModeName, priorityName), for the catalogs
[[maybe_unused]] const char* const kNames[] = {
    N_("Reserved"), N_("Sub-area warning"), N_("Coastal warning"), N_("Local warning"), N_("Drifting hazards"), N_("No message on hand"), N_("GNSS malfunction"),
    N_("LORAN or Chayka malfunction"), N_("Differential correction information"), N_("ECDIS anomalies"), N_("Search and rescue areas to avoid"), N_("Piracy and armed robbery"),
    N_("Chart of piracy attacks"), N_("Tsunami or sea level warning"), N_("Security information"), N_("Chart of security levels"), N_("WHO health advice"), N_("Pandemic warning"),
    N_("Meteorological warning"), N_("Meteorological synopsis"), N_("Meteorological forecast"), N_("Current and tide"), N_("Wave height and direction"), N_("Ice chart"), N_("Iceberg"),
    N_("Polar road information"), N_("Icebreaker patrol"), N_("Distress relay (MAYDAY RELAY)"), N_("Ship overdue"), N_("Search and rescue coordination"), N_("Search and rescue pattern"),
    N_("Pilot service"), N_("Tug service"), N_("Time and height of the tide"), N_("Port information"), N_("Hydrographic and environmental information"), N_("Vessel traffic service"),
    N_("Maritime messaging service (MMS)"), N_("Pollution information"), N_("Pollution chart"), N_("AIS"), N_("LRIT"), N_("Nautical chart corrections"), N_("Nautical chart update"),
    N_("Fishing regulations"), N_("Fishing maps"), N_("Fishing quota"), N_("Encrypted message"), N_("Receiver software update"),
    N_("General"), N_("One ship"), N_("Group of ships"), N_("Area"), N_("Routine"), N_("Safety"), N_("Urgency"), N_("Distress"), N_("text")};

bool secret(const NavdatMessage& m) { return !m.fragment && m.head.encrypted(); }
bool isText(const NavdatMessage& m) { return !m.fragment && m.head.type == 0 && !secret(m); }

std::string numberText(const NavdatMessage& m) { return m.fragment ? "-" : std::to_string(m.head.number); }
const char* subjectText(const NavdatMessage& m) { return m.fragment ? tr("unknown, the start was missed") : tr(navdat::subjectName(m.head.subject)); }
const char* kindText(const NavdatMessage& m) { return m.fragment ? "-" : tr(navdat::broadcastModeName(m.head.mode)); }
const char* priorityText(const NavdatMessage& m) { return m.fragment ? "-" : tr(navdat::priorityName(m.head.priority)); }
const char* typeText(const NavdatMessage& m) { return secret(m) ? tr("encrypted") : m.typeName.empty() ? "-" : tr(m.typeName.c_str()); }
std::string sizeText(size_t n) { return n < 10000 ? text("%zu B", n) : text("%.1f kB", (double)n / 1e3); }
std::string packetsText(const NavdatMessage& m) { return m.total ? text("%d / %d", m.received, m.total) : std::to_string(m.received); }
const char* statusText(const NavdatMessage& m) { return m.complete ? tr("complete") : m.fragment ? tr("fragment") : tr("incomplete"); }

std::string areaText(const navdat::Area& z) {
    if (!z.valid) return tr("not readable");
    std::string s = text("%d: ", z.zone);
    for (int i = 0; i < (z.radiusNm ? 1 : 4); i++) s += text("%s%.3f %.3f", i ? ", " : "", z.p[i].lat, z.p[i].lon);
    if (z.radiusNm) s += text(tr(", %d nautical miles around it"), z.radiusNm);
    return s;
}

const char* stateText(NavdatTelemetry::State s) {
    switch (s) {
    case NavdatTelemetry::State::SyncOnly: return tr("sync symbol seen but the pilots do not fit");
    case NavdatTelemetry::State::Tracking: return tr("signal found, its settings are not read yet");
    case NavdatTelemetry::State::Mis: return tr("settings read, no good packets at the moment");
    case NavdatTelemetry::State::Packets: return tr("receiving packets");
    default: return tr("searching");
    }
}

const char* helpText() {
    return tr("Receive only. Checked with our own test signals only: there is no real NAVDAT recording yet.\n\n"
              "A few points of the standard are unclear. The receiver finds them by trying when a good signal does not decode (Signal > Advanced).\n\n"
              "Encrypted messages are only listed.");
}

// ---- the list

const Rows& rowsOf(const App& a) {
    const NavdatTelemetry& t = a.rx.navdat;
    Rows::Key key{&a, t.messages.data(), t.seq, (int)timefmt::zone(), S.filter, i18n::current()};
    Rows& o = S.rows;
    if (key == o.key) return o;
    o.key = std::move(key);
    o.heads = {tr("Number"), tr("Subject"), tr("Kind"), tr("Priority"), tr("Type"), tr("Size"), tr("Packets"), tr("Status"), tr("First heard"), tr("Last heard"), tr("File")};
    o.total = t.messages.size();
    o.rows.clear();
    const std::string want = modevis::lowerAscii(S.filter);
    for (size_t i = 0; i < o.total; i++) {
        const NavdatMessage& m = t.messages[i];
        Row r;
        r.at = i; r.id = m.id; r.complete = m.complete;
        r.cells = {numberText(m), subjectText(m), kindText(m), priorityText(m), typeText(m), sizeText(m.size), packetsText(m), statusText(m),
                   timefmt::clock(m.firstWall), timefmt::clock(m.lastWall), secret(m) ? "-" : m.fileName};
        if (!want.empty()) {
            std::string all = m.preview + "\n" + m.head.mmsi;
            for (const std::string& c : r.cells) { all += '\n'; all += c; }
            if (!modevis::containsNoCase(all, want)) continue;
        }
        o.rows.push_back(std::move(r));
    }
    return o;
}

// the file: every field as it is, without rounding for the screen or translation
resexp::Table exportTable(const App& a) {
    const NavdatTelemetry& t = a.rx.navdat;
    resexp::Table x;
    x.cols = {"number", "subject", "subject_name", "broadcast_mode", "priority", "broadcast", "mmsi", "area", "type", "file_name", "size_bytes", "packets_received", "packets_total", "complete", "fragment", "encrypted",
              "broadcasts_heard", "first_utc", "last_utc", "text_start"};
    const auto utc = [](int64_t w) { return w > 0 ? timefmt::format(w, timefmt::Zone::Utc, timefmt::Style::DateClock, false) : std::string(); };
    const auto flag = [](bool b) { return std::string(b ? "1" : "0"); };
    const auto area = [](const navdat::Area& z) {
        std::string s = std::to_string(z.zone);
        for (int i = 0; i < (z.radiusNm ? 1 : 4); i++) s += " " + resexp::num(z.p[i].lat, 4) + " " + resexp::num(z.p[i].lon, 4);
        return z.radiusNm ? s + " radius_nm " + std::to_string(z.radiusNm) : s;
    };
    for (const Row& r : rowsOf(a).rows) {
        const NavdatMessage& m = t.messages[r.at];
        const MessageHead& h = m.head;
        const auto head = [&](std::string v) { return m.fragment ? std::string() : v; };   // a fragment has none
        x.add({head(std::to_string(h.number)), head(std::to_string(h.subject)), head(navdat::subjectName(h.subject)), head(navdat::broadcastModeName(h.mode)), head(navdat::priorityName(h.priority)),
               head(std::to_string(h.count)), h.mmsi, !m.fragment && h.mode == 3 && h.area.valid ? area(h.area) : std::string(), m.typeName, m.fileName, std::to_string(m.size), std::to_string(m.received),
               m.total ? std::to_string(m.total) : std::string(), flag(m.complete), flag(m.fragment), flag(secret(m)), std::to_string(m.heard), utc(m.firstWall), utc(m.lastWall), m.preview},
              (double)m.lastWall);
    }
    return x;
}

// ---- one message

std::string decoded(const std::vector<uint8_t>& d) { return navdat::decodeText(d.data(), d.size(), navdat::Assumptions::Text::Auto); }

void describe(Detail& d) {
    const NavdatMessage& m = d.m;
    d.fields.clear();
    d.language = i18n::current(); d.zone = (int)timefmt::zone();
    const auto add = [&](const char* k, std::string v) { d.fields.emplace_back(k, std::move(v)); };
    add(N_("number"), numberText(m));
    add(N_("subject"), subjectText(m));
    if (!m.fragment) {
        add(N_("kind"), kindText(m));
        add(N_("priority"), priorityText(m));
        if (!m.head.mmsi.empty()) add("MMSI", m.head.mmsi);
        if (m.head.mode == 3) add(N_("area"), areaText(m.head.area));
        add(N_("broadcast number"), std::to_string(m.head.count));
    }
    add(N_("type"), typeText(m));
    if (!secret(m)) add(N_("file"), m.fileName);
    add(N_("size"), text("%zu B", m.size));
    add(N_("packets"), packetsText(m) + ", " + statusText(m));
    if (m.heard > 1) add(N_("put together from"), text(tr("%d broadcasts"), m.heard));
    add(N_("first heard"), timefmt::show(m.firstWall, timefmt::Style::DateClock));
    add(N_("last heard"), timefmt::show(m.lastWall, timefmt::Style::DateClock));
}

void choose(App& a, const NavdatMessage& m) {
    Detail& d = S.detail;
    d.app = &a;
    d.m = m;
    d.data = secret(m) ? std::vector<uint8_t>() : a.engine.navdat().messageData(m.id);
    d.text = isText(m) ? decoded(d.data) : std::string();
    describe(d);
}

// the open message again when a repeat of its broadcast added to it
void follow(App& a) {
    Detail& d = S.detail;
    if (d.app == &a)
        for (const NavdatMessage& m : a.rx.navdat.messages)
            if (m.id == d.m.id) {
                if (m.received != d.m.received || m.heard != d.m.heard || m.complete != d.m.complete) choose(a, m);
                break;
            }
    if (d.language != i18n::current() || d.zone != (int)timefmt::zone()) describe(d);
}

void saveFile(const Detail& d) {
    const std::string path = saveFileDialog(d.m.fileName.c_str());
    if (path.empty()) return;
    dect2::SaveStream o(std::filesystem::path(reinterpret_cast<const char8_t*>(path.c_str())), std::ios::binary);
    if (o) o.write((const char*)d.data.data(), (std::streamsize)d.data.size());
    o.close();
    S.note = o ? tr("saved %s") : tr("could not write %s");
    if (const size_t at = S.note.find("%s"); at != std::string::npos) S.note.replace(at, 2, path);
}

void wrapped(const std::string& s) { ImGui::PushTextWrapPos(0); ImGui::TextUnformatted(s.c_str()); ImGui::PopTextWrapPos(); }
void wrappedDim(const char* s) { ImGui::PushTextWrapPos(0); ImGui::TextDisabled("%s", s); ImGui::PopTextWrapPos(); }

// messageData() leaves the holes out without telling where they are, so a text with holes says it above
void holesNote(const NavdatMessage& m) {
    if (m.complete || m.received >= m.total) return;
    ImGui::PushTextWrapPos(0);
    ImGui::TextColored(pal::warnAmber(), tr("%d packets are missing. The text runs on over the gaps."), m.total - m.received);
    ImGui::PopTextWrapPos();
}

void detailPane(App& a) {
    Detail& d = S.detail;
    if (ImGui::BeginChild("##navdatdetail", ImVec2(0, 0), ImGuiChildFlags_Borders)) {
        if (!secret(d.m)) {
            ImGui::BeginDisabled(d.data.empty());
            if (ImGui::SmallButton(tr("Save file..."))) saveFile(d);
            ImGui::EndDisabled();
            ImGui::SameLine();
        }
        if (isText(d.m)) {
            ImGui::BeginDisabled(d.text.empty());
            if (ImGui::SmallButton(tr("Copy text"))) ImGui::SetClipboardText(d.text.c_str());
            ImGui::EndDisabled();
            ImGui::SameLine();
        }
        const bool shut = ImGui::SmallButton(tr("Close"));
        for (const auto& [k, v] : d.fields) kvRow(a, k, "%s", v.c_str());
        ImGui::Spacing();
        if (isText(d.m)) { holesNote(d.m); wrapped(d.text); }
        else if (d.m.fragment) wrappedDim(tr("The start of this message was missed, so its kind is not known. The bytes can be saved."));
        else if (!secret(d.m)) wrappedDim(tr("A file. Save it to open it with another program."));
        if (shut) d = Detail();
    }
    ImGui::EndChild();
}

// ---- views

void clearButton(App& a) {
    if (ImGui::Button(tr("Clear"))) { a.engine.navdat().clearResults(); S.detail = Detail(); }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Forgets every message heard so far"));
}

void bar(App& a) {
    ImGui::SetNextItemWidth(std::min(190 * gUi, ImGui::GetContentRegionAvail().x));
    ImGui::InputTextWithHint("##navdatf", tr("Filter"), S.filter, sizeof S.filter);
    flowNext(10 * gUi);
    clearButton(a); flowNext();
    resexp::saveButton([&a] { return exportTable(a); }, "navdat_messages", S.note, "svnavdat", true);
    flowNext(10 * gUi);
    const Rows& o = rowsOf(a);
    ImGui::AlignTextToFramePadding();
    ImGui::TextDisabled("%zu / %zu", o.rows.size(), o.total);
    flowNext(10 * gUi);
    ImGui::AlignTextToFramePadding();
    helpHint(tr("Help"), helpText());
    if (!S.note.empty()) { flowNext(10 * gUi); ImGui::AlignTextToFramePadding(); ImGui::TextDisabled("%s", tr(S.note.c_str())); }
    flowBreak();
}

void table(App& a, float height) {
    const Rows& o = rowsOf(a);
    const Row* hit = nullptr;
    if (!ImGui::BeginTable("##navdatmsgs", (int)o.heads.size(), ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_ScrollX | ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_BordersInnerV,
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
            // at the press, not at the release: new messages move the lines in between
            if (ImGui::Selectable("##row", S.detail.m.id == r.id, ImGuiSelectableFlags_SpanAllColumns | ImGuiSelectableFlags_AllowOverlap) || ImGui::IsItemClicked()) hit = &r;
            ImGui::SameLine(0, 0);
            ImGui::PushFont(a.mono, 0);
            for (size_t c = 0; c < r.cells.size(); c++) {
                if (c) ImGui::TableNextColumn();
                if (c == kStatusCell) ImGui::TextColored(r.complete ? pal::okGreen() : pal::warnAmber(), "%s", r.cells[c].c_str());
                else ImGui::TextUnformatted(r.cells[c].c_str());
            }
            ImGui::PopFont();
            ImGui::PopID();
        }
    ImGui::EndTable();
    if (hit) choose(a, a.rx.navdat.messages[hit->at]);
}

void messagesView(App& a) {
    bar(a);
    if (S.detail.m.id) follow(a);
    const bool detail = S.detail.m.id != 0;
    const float H = ImGui::GetContentRegionAvail().y;
    const Rows& o = rowsOf(a);
    if (!o.rows.empty()) table(a, detail ? std::max(100.f * gUi, H * 0.45f) : H);
    else wrappedDim(o.total ? tr("Nothing matches. Clear the search or the filters.") : tr("no messages yet"));
    if (detail) detailPane(a);
}

void onAirView(App& a) {
    const NavdatTelemetry& t = a.rx.navdat;
    if (!t.onAir) { ImGui::TextDisabled("%s", tr("No message on the air at the moment.")); return; }
    const NavdatMessage& m = t.current;
    kvRow(a, N_("number"), "%s", numberText(m).c_str());
    kvRow(a, N_("subject"), "%s", subjectText(m));
    kvRow(a, N_("kind"), "%s", kindText(m));
    kvRow(a, N_("priority"), "%s", priorityText(m));
    kvRow(a, N_("type"), "%s", typeText(m));
    kvRow(a, N_("size"), "%zu B", m.size);
    kvRow(a, N_("first heard"), "%s", timefmt::clock(m.firstWall).c_str());
    const std::string packets = packetsText(m);
    kvRow(a, N_("packets"), "%s", packets.c_str());
    if (m.total > 0) ImGui::ProgressBar(std::min(1.f, (float)m.received / (float)m.total), ImVec2(std::min(360 * gUi, ImGui::GetContentRegionAvail().x), 0));
    if (!isText(m)) return;
    LiveText& l = S.onAir;
    if (l.app != &a || l.number != m.head.number || l.received != m.received || l.firstSec != m.firstSec) l = {&a, m.head.number, m.received, m.firstSec, decoded(a.engine.navdat().messageData(0))};
    ImGui::Spacing();
    if (ImGui::BeginChild("##navdatnow", ImVec2(0, 0), ImGuiChildFlags_Borders)) wrapped(l.text);
    ImGui::EndChild();
}

void signalRows(const App& a) {
    const NavdatTelemetry& t = a.rx.navdat;
    using ull = unsigned long long;
    kvRow(a, N_("state"), "%s", stateText(t.state));
    if (t.framesReceived) {
        kvRow(a, N_("mode"), "%c", navdat::modeParams(t.mode).name);
        kvRow(a, N_("width"), "%d kHz", navdat::widthKhz(t.width));
    }
    if (t.misValid) {
        kvRow(a, N_("messages sent with"), N_("%d-QAM, code rate %s"), 1 << t.mis.qam, t.mis.rate34 ? "3/4" : "1/2");
        kvRow(a, N_("station data sent with"), "%d-QAM", t.mis.tis16 ? 16 : 4);
        kvRow(a, N_("bit rate"), "%.2f kbit/s", t.bitsPerSec / 1e3);
    }
    if (t.tisValid) {
        kvRow(a, N_("station"), N_("%d, NAVAREA %d"), t.tis.station, t.tis.area);
        kvRow(a, N_("broadcast"), N_("from %02d:%02d UTC, %d minutes"), t.tis.hour, t.tis.minute, t.tis.duration);
    }
    if (t.framesReceived) {
        kvRow(a, "SNR", "%.1f dB", t.snrDb);
        kvRow(a, "MER", "%.1f dB", t.merDb);
        kvRow(a, N_("frequency error"), "%+.1f Hz", t.cfoHz);
        kvRow(a, N_("clock error"), "%+.1f ppm", t.clockPpm);
    }
    kvRow(a, N_("frames"), N_("%llu received, %llu missed"), (ull)t.framesReceived, (ull)t.framesMissing);
    kvRow(a, N_("packets"), N_("%llu good, %llu bad, %llu filler"), (ull)t.packetsGood, (ull)t.packetsBad, (ull)t.packetsFiller);
}

void advanced(App& a) {
    if (!typo::collapsingHeader(trw("Advanced"))) return;
    ImGui::Checkbox(tr("Find unclear points of the standard by trying"), &S.autoAssume);
    if (ImGui::IsItemHovered()) wrapTooltip(380 * gUi, tr("The standard is unclear in a few points. When the signal is good but nothing decodes, the receiver tries the other readings by itself."));
    const NavdatTelemetry& t = a.rx.navdat;
    kvRow(a, N_("reading in use"), "%s", t.assumptions.empty() ? tr("the expected one") : t.assumptions.c_str());
    if (t.assumptionsFound) ImGui::TextDisabled("%s", tr("Found by trying."));
}

void channelPlot(const NavdatTelemetry& t, ImVec2 size) {
    if (!plt::BeginPlot("##navdatch", size, plt::Flags_NoLegend | plt::Flags_NoTitle)) return;
    const int n = (int)t.channelDb.size();
    const float step = (float)navdat::modeParams(t.mode).spacingHz() / 1e3f, edge = n > 1 ? (float)(n / 2) * step : 5.f;
    plt::SetupAxes("kHz", "dB", 0, plt::AxisFlags_AutoFit);
    plt::SetupAxisLimits(plt::X1, -edge, edge, plt::Cond_Always);
    if (n) {
        std::vector<float> x((size_t)n);
        for (int i = 0; i < n; i++) x[(size_t)i] = (float)(i - n / 2) * step;
        plt::Spec sp;
        sp.LineColor = pal::accent(); sp.LineWeight = 1.4f;
        plt::PlotLine("snr", x.data(), t.channelDb.data(), n, sp);
    }
    plt::EndPlot();
}

void signalView(App& a) {
    if (ImGui::BeginChild("##navdatsignal", ImVec2(0, 0))) {
        const NavdatTelemetry& t = a.rx.navdat;
        signalRows(a);
        advanced(a);
        ImGui::Spacing();
        const float W = ImGui::GetContentRegionAvail().x, side = std::min(260 * gUi, W), gap = 10 * gUi;
        const bool beside = W - side - gap > 200 * gUi;
        const float rest = beside ? W - side - gap : W;
        ImGui::BeginGroup();
        captionFit(side, N_("Constellation"));
        scatter("##navdatcells", t.constellation, ImVec2(side, side), 1.8, pal::accent());
        ImGui::EndGroup();
        if (beside) ImGui::SameLine(0, gap);
        ImGui::BeginGroup();
        captionFit(rest, N_("SNR per carrier"));
        channelPlot(t, ImVec2(rest, side));
        ImGui::EndGroup();
    }
    ImGui::EndChild();
}

// ---- hooks

void tab(App& a) {
    subNav("navdat", S.view, {tr("Messages"), tr("On air now"), tr("Signal")});
    if (!live(a)) { ImGui::TextDisabled("%s", idleText(a)); return; }
    if (S.view == Messages) messagesView(a);
    else if (S.view == OnAir) onAirView(a);
    else signalView(a);
}

// the messages once more on the right: a click opens one
void list(App& a) {
    if (!live(a)) { ImGui::TextDisabled("%s", idleText(a)); return; }
    clearButton(a);
    const std::vector<NavdatMessage>& l = a.rx.navdat.messages;
    if (l.empty()) { ImGui::TextDisabled("%s", tr("no messages yet")); return; }
    if (ImGui::BeginChild("##navdatlist", ImVec2(0, 0))) {
        const NavdatMessage* hit = nullptr;
        ImGui::PushFont(a.mono, 0);
        ImGuiListClipper clip;
        clip.Begin((int)l.size());
        while (clip.Step())
            for (int i = clip.DisplayStart; i < clip.DisplayEnd; i++) {
                const NavdatMessage& m = l[(size_t)i];
                ImGui::PushID((int)m.id);
                if (ImGui::Selectable("##msg", S.detail.m.id == m.id, ImGuiSelectableFlags_AllowOverlap)) hit = &m;
                ImGui::SameLine(0, 0);
                ImGui::Text("%s  %s  %s", timefmt::clock(m.lastWall).c_str(), numberText(m).c_str(), subjectText(m));
                ImGui::PopID();
            }
        ImGui::PopFont();
        if (hit) { choose(a, *hit); S.view = Messages; }
    }
    ImGui::EndChild();
}

void receiver(App& a) {
    if (!live(a)) { ImGui::TextDisabled("%s", idleText(a)); return; }
    signalRows(a);
    ImGui::Spacing();
    helpHint(tr("Help"), helpText());
}

void tuner(App& a, bool& retune) {
    static const std::vector<double> kChannels = dect2::navdatChannelsMhz();
    helpHint(tr("Channels"), tr("The frequencies planned for NAVDAT. A station may use another one."));
    for (const double f : kChannels) {
        const std::string label = text("%.7g MHz", f);
        sameLineIf(ImGui::CalcTextSize(label.c_str()).x + 2 * ImGui::GetStyle().FramePadding.x, 8 * gUi);
        if (ImGui::SmallButton(label.c_str())) { tuneFreq(a, f); retune = true; }
    }
}

void tick(App& a) {
    static Kept kept;
    kept.sync({{"navdatAutoAssume", &S.autoAssume}});
    static PerRx<int> pushed{-1};
    if (pushed != (int)S.autoAssume) { pushed = (int)S.autoAssume; a.engine.navdat().setAutoAssume(S.autoAssume); }
}

void status(App& a) {
    const bool on = live(a);
    const NavdatTelemetry& t = a.rx.navdat;
    using St = NavdatTelemetry::State;
    StatusPanel panel;
    statusIqLamp(a);
    lamp(tr("Signal"), !on ? 0 : t.signal ? 1 : t.state == St::SyncOnly ? 2 : 0); flowNext(10 * gUi);
    lamp(tr("Packets"), !on ? 0 : t.state == St::Packets ? 1 : t.state == St::Mis ? 2 : 0);
    statusState(a, on, [&] { return dect2::navdatSummary(t); });
}

void summary(const App& a, std::string& l1, std::string& l2) {
    l1 = "NAVDAT";
    if (live(a)) l2 = dect2::navdatSummary(a.rx.navdat);
}

} // namespace

extern const ModeUi kNavdatUi;
const ModeUi kNavdatUi = {.sideTitle = N_("MESSAGES"), .tabName = "NAVDAT", .tabIcon = Ic::Signal, .tab = tab, .receiver = receiver, .list = list, .status = status, .summary = summary, .tuner = tuner, .tick = tick};
