// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// FIG dispatch (EN 300 401 clause 5.2.2), the labels (5.2.2.2, 5.2.2.3, 8.1.13, 8.1.14) and the summaries over all the FIGs heard.
#include "dab_fig_reader.h"
#include "dect2/common/text_charset.h"
#include <algorithm>
#include <cstdarg>
#include <cstdio>

namespace dect2 {
namespace figdec {

void Fig::line(int level, const char* fmt, ...) {
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    out.lines.push_back({level, buf});
}

} // namespace figdec

namespace {

using figdec::Bytes;
using figdec::Fig;

std::string hexBytes(const std::vector<uint8_t>& v) {
    std::string s;
    char b[4];
    for (uint8_t x : v) { snprintf(b, sizeof b, " %02X", x); s += b; }
    return s;
}

// The identifier field of a label FIG, which FIG 1 and FIG 2 share
struct LabelId {
    uint32_t id = 0;
    int scids = -1, xpad = -1;
    bool wide = false;
};

bool labelId(int ext, Bytes& b, LabelId& out) {
    switch (ext) {
        case 0: case 1: out.id = b.u16(); break;                  // 8.1.13 EId; 8.1.14.1 SId
        case 3: out.id = b.u8() & 0x3F; break;                    // V1.4.1 8.1.16.2 RegionId lower part
        case 5: out.id = b.u32(); out.wide = true; break;         // 8.1.14.2 data SId
        case 4: case 6: {                                         // 8.1.14.3 component; 8.1.14.4 X-PAD application
            const uint32_t h = b.u8();
            out.scids = (int)(h & 0x0F);
            out.wide = (h & 0x80) != 0;
            out.id = b.sid(out.wide);
            if (ext == 6) out.xpad = (int)(b.u8() & 0x1F);
            break;
        }
        default: return false;
    }
    return b.ok();
}

void showLabelId(Fig& f, int ext, const LabelId& l) {
    if (ext == 0) f.line(0, "Ensemble ID=0x%04X", l.id);
    else if (ext == 3) f.line(0, "RegionId lower part=%u", l.id);
    else f.line(0, "Service ID=0x%0*X", l.wide ? 8 : 4, l.id);
    if (l.scids >= 0) f.line(1, "SCIdS=%d", l.scids);
    if (l.xpad >= 0) f.line(1, "X-PAD application type=%d", l.xpad);
}

void trimRight(std::string& s) {
    while (!s.empty() && (s.back() == ' ' || s.back() == '\0')) s.pop_back();
}

// The characters the flag field picks: bit 15 stands for the first character
std::string shortLabel(const std::string& utf8, uint32_t flags) {
    std::string out;
    int index = -1;
    for (char c : utf8) {
        if (((unsigned char)c & 0xC0) != 0x80) index++;
        if (index < 16 && (flags >> (15 - index) & 1)) out += c;
    }
    trimRight(out);
    return out;
}

// Returns the label as shown
std::string showLabel(Fig& f, int charset, const uint8_t* p, size_t n, uint32_t flags) {
    const std::string raw = text::dabCharset(charset, p, n);
    std::string label = text::clean(raw);
    trimRight(label);
    f.line(0, "Label=\"%s\"", label.c_str());
    f.line(0, "Short label=\"%s\"", text::clean(shortLabel(raw, flags)).c_str());
    f.line(1, "character flag field=0x%04X", flags);
    int chosen = 0;
    for (int i = 0; i < 16; i++) chosen += (int)(flags >> i & 1);
    if (chosen > 8) f.error("more than 8 characters flagged for the short label");
    return label;
}

// 5.2.2.2 FIG type 1
bool label(Fig& f, Bytes& b, int charset) {
    LabelId l;
    if (!labelId(f.rec.ext, b, l)) return !b.ok();
    Bytes chars = b.take(16);
    const uint32_t flags = b.u16();
    if (!b.ok()) return true;
    f.line(0, "Charset=%d", charset);
    showLabelId(f, f.rec.ext, l);
    const std::string name = showLabel(f, charset, chars.here(), chars.left(), flags);
    if (f.rec.ext == 3 && f.regionNames) (*f.regionNames)[(int)l.id] = name;
    return true;
}

// The segment field of the record of the same label with the given segment index, the most recent one
const DabFigRecord* findSegment(const Fig& f, size_t idLength, int index) {
    const DabFigRecord* best = nullptr;
    if (!f.ctx.all) return nullptr;
    const auto& me = f.rec.data;
    for (const DabFigRecord& r : *f.ctx.all) {
        if (r.type != 2 || r.ext != f.rec.ext || r.data.size() < 1 + idLength) continue;
        if ((r.data[0] & 0x80) != (me[0] & 0x80) || (r.data[0] >> 4 & 7) != index) continue;
        if (!std::equal(me.begin() + 1, me.begin() + 1 + (std::ptrdiff_t)idLength, r.data.begin() + 1)) continue;
        if (!best || r.lastFrame > best->lastFrame) best = &r;
    }
    return best;
}

// 5.2.2.3 FIG type 2, whose label may be split over two FIGs
bool extendedLabel(Fig& f, Bytes& b, int head) {
    LabelId l;
    const size_t before = b.left();
    if (!labelId(f.rec.ext, b, l)) return !b.ok();
    const size_t idLength = before - b.left();
    const int segment = head >> 4 & 7;
    f.line(0, "Toggle=%d, segment=%d", head >> 7, segment);
    showLabelId(f, f.rec.ext, l);
    if (segment > 1) { f.error("segment index out of range"); return true; }

    const DabFigRecord* part[2] = {segment == 0 ? &f.rec : findSegment(f, idLength, 0), segment == 1 ? &f.rec : findSegment(f, idLength, 1)};
    if (!part[0] || part[0]->data.size() < 1 + idLength + 3) {
        if (segment == 0) f.error("extended label data field cut short");
        else f.line(0, "first segment not received");
        return true;
    }
    std::vector<uint8_t> field(part[0]->data.begin() + 1 + (std::ptrdiff_t)idLength, part[0]->data.end());
    const bool ucs2 = (field[0] & 0x80) != 0;
    const int segments = (field[0] >> 4 & 7) + 1;
    f.line(0, "%s, segments=%d", ucs2 ? "UCS-2" : "UTF-8", segments);
    if (segments == 2) {
        if (!part[1]) { f.line(0, "second segment not received"); return true; }
        field.insert(field.end(), part[1]->data.begin() + 1 + (std::ptrdiff_t)idLength, part[1]->data.end());
    }
    const uint32_t flags = (uint32_t)field[1] << 8 | field[2];
    // TS 101 756 table 1: charset 6 is UCS-2, 15 is UTF-8
    showLabel(f, ucs2 ? 6 : 15, field.data() + 3, field.size() - 3, flags);
    return true;
}

void decode(Fig& f) {
    const DabFigRecord& r = f.rec;
    bool known = false;
    if (!r.data.empty()) {
        const int head = r.data[0];
        Bytes b(r.data.data() + 1, r.data.size() - 1);
        if (r.type == 0) known = figdec::decodeMux(f, b) || figdec::decodeService(f, b);
        else if (r.type == 1) known = label(f, b, head >> 4);
        else if (r.type == 2) known = extendedLabel(f, b, head);
        if (known && !b.ok()) f.error("FIG cut short");
    } else {
        f.error("empty FIG");
    }
    if (!known) f.line(0, "data:%s", hexBytes(r.data).c_str());
}

} // namespace

DabFigDecoded dabFigDecode(const DabFigRecord& r, const DabFigContext& ctx) {
    DabFigDecoded out;
    Fig f{r, ctx, out};
    decode(f);
    return out;
}

DabFigContext dabFigContext(const DabFicAnalysis& a) {
    DabFigContext ctx;
    ctx.all = &a.figs;
    // later FIGs refer to the international table (FIG 0/9) and to the main identifier positions (FIG 0/22): read those two first
    for (const DabFigRecord& r : a.figs) {
        if (r.type != 0 || (r.ext != 9 && r.ext != 22)) continue;
        DabFigDecoded ignored;
        DabFicInfo info;
        Fig f{r, ctx, ignored, &info};
        if (r.ext == 9) {
            decode(f);
            if (info.hasEcc) ctx.intlTable = info.intlTable;
            continue;
        }
        DabFigRecord own = r;   // the summary keeps this ensemble's transmitters only, the context needs the others' too
        own.oe = 0;
        Fig g{own, ctx, ignored, &info};
        decode(g);
        for (const auto& t : info.transmitters) ctx.mainPos[r.oe << 8 | r.pd << 7 | t.mainId] = {t.lat, t.lng};
    }
    return ctx;
}

DabFicInfo dabFicInfo(const DabFicAnalysis& a) {
    const DabFigContext ctx = dabFigContext(a);
    DabFicInfo info;
    std::map<int, std::string> regionNames;
    for (const DabFigRecord& r : a.figs) {
        DabFigDecoded ignored;
        Fig f{r, ctx, ignored, &info, &regionNames};
        decode(f);
    }
    for (auto& g : info.regions) {
        const auto it = regionNames.find(g.id & 0x3F);
        if (it != regionNames.end()) g.label = it->second;
    }
    return info;
}

std::string dabFigHeader(const DabFigRecord& r) {
    char b[48];
    if (r.type == 0) snprintf(b, sizeof b, "0/%d C/N %d OE %d P/D %d", r.ext, r.cn, r.oe, r.pd);
    else snprintf(b, sizeof b, "%d/%d", r.type, r.ext);
    return b;
}

std::string dabFicText(const DabFicAnalysis& a) {
    const DabFigContext ctx = dabFigContext(a);
    char b[160];
    snprintf(b, sizeof b, "FIC: %llu frames, %llu good FIBs, %llu bad FIBs\n", (unsigned long long)a.frames, (unsigned long long)a.fibOk,
             (unsigned long long)a.fibBad);
    std::string s = b;
    int type = -1, ext = -1;
    for (const DabFigRecord& r : a.figs) {   // the records arrive sorted by type and extension
        if (r.type != type || r.ext != ext) {
            type = r.type;
            ext = r.ext;
            snprintf(b, sizeof b, "\nFIG %d/%d  %s\n", type, ext, dabFigName(type, ext));
            s += b;
        }
        snprintf(b, sizeof b, "  [%s]  received %llu times\n", dabFigHeader(r).c_str(), (unsigned long long)r.count);
        s += b;
        const DabFigDecoded d = dabFigDecode(r, ctx);
        for (const DabFigLine& l : d.lines) s += std::string(4 + 2 * (size_t)l.level, ' ') + l.text + "\n";
        for (const std::string& e : d.errors) s += "    ! " + e + "\n";
    }
    return s;
}

} // namespace dect2
