// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// SSTV picture editor, the part without a screen (ham_sstv_editor.h). Text is drawn with stb_truetype (the copy that comes with Dear ImGui,
// compiled here as static functions), into an RGBA box of its own that is then rotated onto the picture.
#include "dect2/ham/ham_sstv_editor.h"
#include "dect2/ham/ham_sstv.h"
#include "dect2/ham/ham_sstv_fonts.h"
#include "dect2/automation/json_mini.h"
#include "dect2/common/u8file.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#define STBI_WRITE_NO_STDIO
#include "../../../third_party/stb/stb_image_write.h"   // compiled in ssdv_proto.cpp

#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wsign-compare"
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#pragma GCC diagnostic ignored "-Wunused-parameter"
#pragma GCC diagnostic ignored "-Wimplicit-fallthrough"
#endif
#define STBTT_STATIC
#define STB_TRUETYPE_IMPLEMENTATION
#include "imstb_truetype.h"
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

namespace dect2::ham::sstved {

namespace {

struct Font {
    std::shared_ptr<const std::vector<uint8_t>> data;
    stbtt_fontinfo info{};
    bool ok = false;
    bool load(std::shared_ptr<const std::vector<uint8_t>> d, int face = 0) {
        data = std::move(d);
        ok = false;
        if (!data || data->size() < 12) return false;
        const int off = stbtt_GetFontOffsetForIndex(data->data(), face);
        ok = off >= 0 && stbtt_InitFont(&info, data->data(), off) != 0;
        return ok;
    }
};

uint32_t nextCp(const std::string& s, size_t& i) {
    const uint8_t c = (uint8_t)s[i++];
    int n = c >= 0xF0 ? 3 : c >= 0xE0 ? 2 : c >= 0xC0 ? 1 : 0;
    uint32_t cp = n == 3 ? (c & 0x07u) : n == 2 ? (c & 0x0Fu) : n == 1 ? (c & 0x1Fu) : c;
    while (n-- > 0 && i < s.size() && ((uint8_t)s[i] & 0xC0) == 0x80) cp = (cp << 6) | ((uint8_t)s[i++] & 0x3Fu);
    return cp;
}

std::vector<std::string> splitLines(const std::string& s) {
    std::vector<std::string> v(1);
    for (char c : s) {
        if (c == '\n') v.emplace_back();
        else if (c != '\r') v.back() += c;
    }
    return v;
}

inline int lerp8(int a, int b, double t) { return (int)std::lround(a + (b - a) * t); }
inline uint32_t mix(uint32_t c1, uint32_t c2, double t) {
    t = std::clamp(t, 0.0, 1.0);
    return ((uint32_t)lerp8((c1 >> 16) & 255, (c2 >> 16) & 255, t) << 16) | ((uint32_t)lerp8((c1 >> 8) & 255, (c2 >> 8) & 255, t) << 8) |
           (uint32_t)lerp8(c1 & 255, c2 & 255, t);
}

// the text of one layer drawn as coverage 0..255 in a box with a margin of m pixels on every side
struct TextMask {
    int w = 0, h = 0;   // the text box (without margin)
    std::vector<uint8_t> a;   // (w + 2m) x (h + 2m)
};

// thick anti-aliased segment, max-combined into the mask
void drawSegment(std::vector<uint8_t>& a, int W, int H, double x0, double y0, double x1, double y1, double thick) {
    const int bx0 = std::max(0, (int)std::floor(std::min(x0, x1) - thick - 1)), bx1 = std::min(W - 1, (int)std::ceil(std::max(x0, x1) + thick + 1));
    const int by0 = std::max(0, (int)std::floor(std::min(y0, y1) - thick - 1)), by1 = std::min(H - 1, (int)std::ceil(std::max(y0, y1) + thick + 1));
    const double dx = x1 - x0, dy = y1 - y0, L2 = dx * dx + dy * dy;
    for (int y = by0; y <= by1; y++)
        for (int x = bx0; x <= bx1; x++) {
            const double px = x + 0.5 - x0, py = y + 0.5 - y0;
            const double t = L2 > 0 ? std::clamp((px * dx + py * dy) / L2, 0.0, 1.0) : 0;
            const double d = std::hypot(px - t * dx, py - t * dy);
            const double c = std::clamp(thick / 2 + 0.5 - d, 0.0, 1.0);
            uint8_t& o = a[(size_t)y * W + x];
            o = (uint8_t)std::max<int>(o, (int)std::lround(c * 255));
        }
}

inline void sampleBilinear(const std::vector<uint8_t>& rgba, int W, int H, double fx, double fy, double out[4]) {
    // premultiplied bilinear; outside the buffer is transparent
    const int x0 = (int)std::floor(fx), y0 = (int)std::floor(fy);
    const double tx = fx - x0, ty = fy - y0;
    out[0] = out[1] = out[2] = out[3] = 0;
    for (int j = 0; j < 2; j++)
        for (int i = 0; i < 2; i++) {
            const int x = x0 + i, y = y0 + j;
            if (x < 0 || y < 0 || x >= W || y >= H) continue;
            const double wgt = (i ? tx : 1 - tx) * (j ? ty : 1 - ty);
            const uint8_t* p = &rgba[((size_t)y * W + x) * 4];
            const double al = p[3] / 255.0;
            out[0] += wgt * p[0] * al; out[1] += wgt * p[1] * al; out[2] += wgt * p[2] * al; out[3] += wgt * al;
        }
}

void halve(SstvPicture& p) {
    SstvPicture o;
    o.w = std::max(1, p.w / 2); o.h = std::max(1, p.h / 2);
    o.rgb.resize((size_t)o.w * o.h * 3);
    for (int y = 0; y < o.h; y++)
        for (int x = 0; x < o.w; x++)
            for (int k = 0; k < 3; k++) {
                const int x1 = std::min(p.w - 1, 2 * x + 1), y1 = std::min(p.h - 1, 2 * y + 1);
                o.rgb[((size_t)y * o.w + x) * 3 + k] = (uint8_t)((p.rgb[((size_t)(2 * y) * p.w + 2 * x) * 3 + k] + p.rgb[((size_t)(2 * y) * p.w + x1) * 3 + k] +
                                                                 p.rgb[((size_t)y1 * p.w + 2 * x) * 3 + k] + p.rgb[((size_t)y1 * p.w + x1) * 3 + k] + 2) / 4);
            }
    p = std::move(o);
}

}  // namespace

void placePicture(int pw, int ph, int boxW, int boxH, const PicAdj& a, double& x, double& y, double& w, double& h) {
    double sx = (double)boxW / pw, sy = (double)boxH / ph;
    if (a.fit == PicAdj::Fill) sx = sy = std::max(sx, sy);
    else if (a.fit == PicAdj::Contain) sx = sy = std::min(sx, sy);
    const double z = std::clamp(a.zoom, 1.0, 8.0);
    w = pw * sx * z; h = ph * sy * z;
    x = (boxW - w) * std::clamp(a.panX, 0.0, 1.0);
    y = (boxH - h) * std::clamp(a.panY, 0.0, 1.0);
}

std::string expandVars(const std::string& text, const Vars& v) {
    const std::pair<const char*, const std::string*> names[] = {{"{mycall}", &v.mycall}, {"{call}", &v.call}, {"{rsv}", &v.rsv},
        {"{grid}", &v.grid}, {"{name}", &v.name}, {"{date}", &v.date}, {"{utc}", &v.utc}};
    std::string out;
    bool dropped = false;
    for (size_t i = 0; i < text.size();) {
        bool hit = false;
        if (text[i] == '{')
            for (const auto& n : names) {
                const size_t len = std::strlen(n.first);
                if (text.compare(i, len, n.first) != 0) continue;
                if (n.second->empty()) {
                    dropped = true;
                    if ((out.empty() || out.back() == ' ') && i + len < text.size() && text[i + len] == ' ') i++;
                } else {
                    out += *n.second;
                }
                i += len;
                hit = true;
                break;
            }
        if (!hit) out += text[i++];
    }
    while (dropped && !out.empty() && out.back() == ' ') out.pop_back();
    return out;
}

struct Renderer::Impl {
    Vars vars;
    Font def;
    std::map<std::string, std::shared_ptr<Font>> fonts;
    std::map<std::string, std::shared_ptr<SstvPicture>> pics;   // null = could not be read

    Font* font(const std::string& path, std::string* warn) {
        if (path.empty()) return def.ok ? &def : nullptr;
        auto it = fonts.find(path);
        if (it == fonts.end()) {
            auto f = std::make_shared<Font>();
            auto bytes = std::make_shared<std::vector<uint8_t>>();
            std::string file;
            int face = 0;
            splitFontSpec(path, file, face);
            if (FILE* fp = u8fopen(file, "rb")) {
                uint8_t b[65536];
                size_t n;
                while ((n = fread(b, 1, sizeof b, fp)) > 0 && bytes->size() < (48u << 20)) bytes->insert(bytes->end(), b, b + n);
                fclose(fp);
            }
            if (!f->load(bytes, face)) f.reset();
            it = fonts.emplace(path, f).first;
        }
        if (it->second) return it->second.get();
        if (warn) *warn += "font " + path + " not usable; ";
        return def.ok ? &def : nullptr;
    }
    std::shared_ptr<SstvPicture> pic(const std::string& path, std::string* warn) {
        auto it = pics.find(path);
        if (it == pics.end()) {
            auto p = std::make_shared<SstvPicture>();
            std::string err;
            if (!sstvLoadPicture(path, *p, err) || p->w <= 0 || p->h <= 0) p.reset();
            while (p && std::max(p->w, p->h) > 2048) halve(*p);   // camera pictures: averaged down so they scale cleanly
            it = pics.emplace(path, p).first;
        }
        if (!it->second && warn) *warn += "picture " + path + " not readable; ";
        return it->second;
    }

    struct Metrics { float asc = 0, lineH = 0, scale = 0; };
    static Metrics metrics(Font& f, int px) {
        Metrics m;
        int a = 0, d = 0, g = 0;
        stbtt_GetFontVMetrics(&f.info, &a, &d, &g);
        m.scale = stbtt_ScaleForMappingEmToPixels(&f.info, (float)px);
        m.asc = a * m.scale;
        m.lineH = std::ceil((a - d + g) * m.scale);
        return m;
    }
    static float adv(Font& f, uint32_t cp, float scale) {
        int a = 0, l = 0;
        stbtt_GetCodepointHMetrics(&f.info, (int)cp, &a, &l);
        return a * scale;
    }

    // size of the text box
    void measureText(Font* f, const std::string& text, int px, bool vertical, int& w, int& h) {
        w = h = 0;
        px = std::clamp(px, 4, 400);
        if (!f) { w = px * (int)text.size() / 2; h = px; return; }
        const Metrics m = metrics(*f, px);
        const auto lines = splitLines(text);
        if (!vertical) {
            float mw = 0;
            for (const auto& ln : lines) {
                float lw = 0;
                for (size_t i = 0; i < ln.size();) lw += adv(*f, nextCp(ln, i), m.scale);
                mw = std::max(mw, lw);
            }
            w = (int)std::ceil(mw);
            h = (int)(m.lineH * lines.size());
        } else {
            int rows = 0;
            float colW = 0;
            for (const auto& ln : lines) {
                int r = 0;
                for (size_t i = 0; i < ln.size();) { colW = std::max(colW, adv(*f, nextCp(ln, i), m.scale)); r++; }
                rows = std::max(rows, r);
            }
            const int cw = (int)std::ceil(colW);
            w = cw * (int)lines.size();
            h = (int)(m.lineH * rows);
        }
        w = std::max(w, 1);
        h = std::max(h, 1);
    }

    // coverage of the text, margin m around the w x h box
    std::vector<uint8_t> drawMask(Font* f, const std::string& text, int px, bool vertical, bool slashed, int w, int h, int m) {
        const int W = w + 2 * m, H = h + 2 * m;
        std::vector<uint8_t> a((size_t)W * H, 0);
        if (!f) return a;
        px = std::clamp(px, 4, 400);
        const Metrics mt = metrics(*f, px);
        const auto lines = splitLines(text);
        int colW = 1;
        if (vertical) {
            for (const auto& ln : lines)
                for (size_t i = 0; i < ln.size();) colW = std::max(colW, (int)std::ceil(adv(*f, nextCp(ln, i), mt.scale)));
        }
        for (size_t li = 0; li < lines.size(); li++) {
            const std::string& ln = lines[li];
            float pen = 0;
            int row = 0;
            for (size_t i = 0; i < ln.size();) {
                const uint32_t cp = nextCp(ln, i);
                const float ad = adv(*f, cp, mt.scale);
                int gw = 0, gh = 0, xo = 0, yo = 0;
                unsigned char* b = stbtt_GetCodepointBitmap(&f->info, mt.scale, mt.scale, (int)cp, &gw, &gh, &xo, &yo);
                int gx, gy;
                if (!vertical) { gx = (int)std::lround(pen) + xo; gy = (int)std::lround(li * mt.lineH + mt.asc) + yo; pen += ad; }
                else { gx = (int)li * colW + (int)std::lround((colW - ad) / 2) + xo; gy = (int)std::lround(row * mt.lineH + mt.asc) + yo; row++; }
                if (b) {
                    for (int r = 0; r < gh; r++)
                        for (int c = 0; c < gw; c++) {
                            const int x = gx + c + m, y = gy + r + m;
                            if (x < 0 || y < 0 || x >= W || y >= H) continue;
                            uint8_t& o = a[(size_t)y * W + x];
                            o = std::max(o, b[(size_t)r * gw + c]);
                        }
                    stbtt_FreeBitmap(b, nullptr);
                }
                if (slashed && cp == '0' && gw > 0 && gh > 0) {
                    const double t = std::max(1.0, px / 14.0);
                    drawSegment(a, W, H, gx + m, gy + gh + m, gx + gw + m, gy + m, t);
                }
            }
        }
        return a;
    }

    struct Text {
        std::string text, fontPath;
        int px = 16;
        uint32_t color = 0xFFFFFF, shadowColor = 0;
        bool shadow = false, gradient = false, gradV = true, vertical = false, slashed = false;
        int dx = 0, dy = 0;
        uint32_t color2 = 0;
        double rot = 0;
        int ow = 0;
        uint32_t outlineColor = 0;
    };

    // draw a text onto an RGB canvas; (x, y) = top-left of the unrotated box
    void drawText(std::vector<uint8_t>& rgb, int W, int H, int x, int y, const Text& t, std::string* warn) {
        Font* f = font(t.fontPath, warn);
        int tw = 0, th = 0;
        measureText(f, t.text, t.px, t.vertical, tw, th);
        const int m = (t.shadow ? std::max(std::abs(t.dx), std::abs(t.dy)) : 0) + t.ow + 2;
        const std::vector<uint8_t> mask = drawMask(f, t.text, t.px, t.vertical, t.slashed, tw, th, m);
        const int BW = tw + 2 * m, BH = th + 2 * m;
        std::vector<uint8_t> loc((size_t)BW * BH * 4, 0);   // straight RGBA
        auto cover = [&](int bx, int by) -> int { return bx < 0 || by < 0 || bx >= BW || by >= BH ? 0 : mask[(size_t)by * BW + bx]; };
        // the outline: the letters grown by ow pixels in every direction (round corners)
        std::vector<uint8_t> grown;
        if (t.ow > 0) {
            grown = mask;
            for (int dy = -t.ow; dy <= t.ow; dy++)
                for (int dx = -t.ow; dx <= t.ow; dx++) {
                    if (dx * dx + dy * dy > t.ow * t.ow + t.ow) continue;
                    for (int by = std::max(0, -dy); by < std::min(BH, BH - dy); by++)
                        for (int bx = std::max(0, -dx); bx < std::min(BW, BW - dx); bx++) {
                            uint8_t& d = grown[(size_t)by * BW + bx];
                            d = std::max(d, mask[(size_t)(by + dy) * BW + bx + dx]);
                        }
                }
        }
        const std::vector<uint8_t>& shape = t.ow > 0 ? grown : mask;
        auto outer = [&](int bx, int by) -> int { return bx < 0 || by < 0 || bx >= BW || by >= BH ? 0 : shape[(size_t)by * BW + bx]; };
        for (int by = 0; by < BH; by++)
            for (int bx = 0; bx < BW; bx++) {
                const int ca = cover(bx, by);
                const int la = t.ow > 0 ? outer(bx, by) : 0;
                const int sa = t.shadow ? outer(bx - t.dx, by - t.dy) : 0;
                uint32_t fill = t.color;
                if (t.gradient) fill = mix(t.color, t.color2, t.gradV ? (by - m + 0.5) / th : (bx - m + 0.5) / tw);
                double a1 = ca / 255.0;
                const double a0 = sa / 255.0;
                if (la > 0) {   // fill over outline
                    const double al = la / 255.0, both = a1 + al * (1 - a1);
                    fill = mix(t.outlineColor, fill, both > 0 ? a1 / both : 0);
                    a1 = both;
                }
                const double ao = a1 + a0 * (1 - a1);
                uint8_t* p = &loc[((size_t)by * BW + bx) * 4];
                if (ao <= 0) continue;
                const int r1 = (fill >> 16) & 255, g1 = (fill >> 8) & 255, b1 = fill & 255;
                const int r0 = (t.shadowColor >> 16) & 255, g0 = (t.shadowColor >> 8) & 255, b0 = t.shadowColor & 255;
                p[0] = (uint8_t)std::lround((r1 * a1 + r0 * a0 * (1 - a1)) / ao);
                p[1] = (uint8_t)std::lround((g1 * a1 + g0 * a0 * (1 - a1)) / ao);
                p[2] = (uint8_t)std::lround((b1 * a1 + b0 * a0 * (1 - a1)) / ao);
                p[3] = (uint8_t)std::lround(ao * 255);
            }
        // onto the canvas, rotated about the centre of the text box
        const double th0 = t.rot * 3.14159265358979323846 / 180.0, cs = std::cos(th0), sn = std::sin(th0);
        const double cx = x + tw / 2.0, cy = y + th / 2.0;
        const double hw = BW / 2.0, hh = BH / 2.0;
        const double ex = std::fabs(hw * cs) + std::fabs(hh * sn), ey = std::fabs(hw * sn) + std::fabs(hh * cs);
        const int x0 = std::max(0, (int)std::floor(cx - ex)), x1 = std::min(W, (int)std::ceil(cx + ex));
        const int y0 = std::max(0, (int)std::floor(cy - ey)), y1 = std::min(H, (int)std::ceil(cy + ey));
        for (int py = y0; py < y1; py++)
            for (int px = x0; px < x1; px++) {
                const double dxp = px + 0.5 - cx, dyp = py + 0.5 - cy;
                const double lx = dxp * cs + dyp * sn, ly = -dxp * sn + dyp * cs;
                double s[4];
                sampleBilinear(loc, BW, BH, lx + tw / 2.0 + m - 0.5, ly + th / 2.0 + m - 0.5, s);
                if (s[3] <= 0.001) continue;
                uint8_t* d = &rgb[((size_t)py * W + px) * 3];
                for (int k = 0; k < 3; k++) d[k] = (uint8_t)std::clamp((int)std::lround(s[k] + d[k] * (1 - s[3])), 0, 255);
            }
    }
};

Renderer::Renderer() : p_(new Impl) {}
Renderer::~Renderer() = default;

bool Renderer::setDefaultFont(std::shared_ptr<const std::vector<uint8_t>> ttf) { return p_->def.load(std::move(ttf)); }
bool Renderer::hasDefaultFont() const { return p_->def.ok; }
void Renderer::clearCaches() { p_->fonts.clear(); p_->pics.clear(); }

bool Renderer::pictureSize(const std::string& path, int quarterTurns, int& w, int& h) {
    if (path.empty()) return false;
    const auto p = p_->pic(path, nullptr);
    if (!p) return false;
    w = quarterTurns & 1 ? p->h : p->w;
    h = quarterTurns & 1 ? p->w : p->h;
    return true;
}

bool Renderer::resize(Layout& l, int w, int h) {
    if (w <= 0 || h <= 0 || (l.canvasW == w && l.canvasH == h)) return false;
    if (l.canvasW > 0 && l.canvasH > 0) {
        const double sx = (double)w / l.canvasW, sy = (double)h / l.canvasH, s = std::min(sx, sy);
        auto sc = [](int v, double k, int lo) { return std::max(lo, (int)std::lround(v * k)); };
        for (Layer& y : l.layers) {
            int bw = 0, bh = 0;
            measure(y, bw, bh);
            const double cx = (y.x + bw / 2.0) * sx, cy = (y.y + bh / 2.0) * sy;
            // a picture that spanned an edge-to-edge width or height still does
            if (y.kind == Layer::Image) {
                y.w = sc(y.w, y.w >= l.canvasW ? sx : s, 1);
                y.h = sc(y.h, y.h >= l.canvasH ? sy : s, 1);
                if (y.borderW > 0) y.borderW = sc(y.borderW, s, 1);
            } else {
                y.sizePx = sc(y.sizePx, s, 4);
                y.shadowDx = (int)std::lround(y.shadowDx * s);
                y.shadowDy = (int)std::lround(y.shadowDy * s);
                y.outlineW = std::clamp((int)std::lround(y.outlineW * s), 1, 8);
            }
            measure(y, bw, bh);
            y.x = (int)std::lround(cx - bw / 2.0);
            y.y = (int)std::lround(cy - bh / 2.0);
        }
        l.header.height = sc(l.header.height, s, 1);
        l.header.sizePx = sc(l.header.sizePx, s, 4);
    }
    l.canvasW = w;
    l.canvasH = h;
    return true;
}

void Renderer::measure(const Layer& l, int& w, int& h) {
    if (l.kind == Layer::Image) { w = std::max(1, l.w); h = std::max(1, l.h); return; }
    p_->measureText(p_->font(l.fontPath, nullptr), expandVars(l.text, p_->vars), l.sizePx, l.vertical, w, h);
}

void Renderer::setVars(const Vars& v) { p_->vars = v; }

void Renderer::applyAnchors(Layout& l, int w, int h) {
    const int top = l.header.enabled ? std::min(l.header.height, h) : 0;
    const int gap = std::max(2, std::min(w, h) / 32);
    for (Layer& y : l.layers) {
        if (y.anchor < 0 || y.anchor > 8) continue;
        const Box b = bounds(y);
        const int bw = b.x1 - b.x0, bh = b.y1 - b.y0, col = y.anchor % 3, row = y.anchor / 3;
        const int tx = col == 0 ? gap : col == 1 ? (w - bw) / 2 : w - gap - bw;
        const int ty = row == 0 ? top + gap : row == 1 ? top + (h - top - bh) / 2 : h - gap - bh;
        y.x += tx - b.x0;
        y.y += ty - b.y0;
    }
}

void Renderer::fitText(Layer& l, int maxW) {
    int w = 0, h = 0;
    measure(l, w, h);
    while (l.kind == Layer::Text && w > maxW && l.sizePx > 8) {
        l.sizePx = std::max(8, std::min(l.sizePx - 1, l.sizePx * maxW / std::max(1, w)));
        measure(l, w, h);
    }
}

static Box rotBox(int x, int y, int w, int h, double deg) {
    const double r = deg * 3.14159265358979323846 / 180.0, cs = std::cos(r), sn = std::sin(r);
    const double ex = (std::fabs(w * cs) + std::fabs(h * sn)) / 2, ey = (std::fabs(w * sn) + std::fabs(h * cs)) / 2;
    const double cx = x + w / 2.0, cy = y + h / 2.0;
    return {(int)std::floor(cx - ex), (int)std::floor(cy - ey), (int)std::ceil(cx + ex), (int)std::ceil(cy + ey)};
}

Box Renderer::bounds(const Layer& l) {
    int w = 0, h = 0;
    measure(l, w, h);
    return rotBox(l.x, l.y, w, h, l.kind == Layer::Text ? l.rotation : 0);
}

Box Renderer::headerBounds(const Header& h, int w) { return {0, 0, w, std::max(1, h.height)}; }

void Renderer::render(const Layout& in, int W, int H, std::vector<uint8_t>& rgb, std::string* warn) {
    Layout l = in;
    applyAnchors(l, W, H);
    rgb.assign((size_t)W * H * 3, 0);
    for (size_t i = 0; i < (size_t)W * H; i++) {
        rgb[i * 3] = (l.backgroundColor >> 16) & 255; rgb[i * 3 + 1] = (l.backgroundColor >> 8) & 255; rgb[i * 3 + 2] = l.backgroundColor & 255;
    }
    auto blit = [&](const SstvPicture& pic, int x, int y, int w, int h, const PicAdj& a) {
        const int q = a.quarterTurns & 3;
        const int pw = q & 1 ? pic.h : pic.w, ph = q & 1 ? pic.w : pic.h;
        auto at = [&](int u, int v, int k) {   // the picture after turning
            const int sx = q == 0 ? u : q == 1 ? v : q == 2 ? pic.w - 1 - u : pic.w - 1 - v;
            const int sy = q == 0 ? v : q == 1 ? pic.h - 1 - u : q == 2 ? pic.h - 1 - v : u;
            return (double)pic.rgb[((size_t)sy * pic.w + sx) * 3 + k];
        };
        uint8_t lut[256];
        for (int v = 0; v < 256; v++)
            lut[v] = (uint8_t)std::clamp((int)std::lround((v - 128) * (100 + std::clamp(a.contrast, -100, 100)) / 100.0 + 128 + std::clamp(a.brightness, -100, 100) * 2.55), 0, 255);
        double ox, oy, dw, dh;
        placePicture(pw, ph, w, h, a, ox, oy, dw, dh);
        const double kx = pw / dw, ky = ph / dh;   // picture pixels per box pixel
        const int nx = std::clamp((int)std::ceil(kx - 1e-9), 1, 4), ny = std::clamp((int)std::ceil(ky - 1e-9), 1, 4);   // several samples when shrinking
        for (int dy = std::max(0, -y); dy < h && y + dy < H; dy++) {
            const double cy = dy + 0.5 - oy;
            if (cy < 0 || cy >= dh) continue;
            for (int dx = std::max(0, -x); dx < w && x + dx < W; dx++) {
                const double cx = dx + 0.5 - ox;
                if (cx < 0 || cx >= dw) continue;
                double sum[3] = {0, 0, 0};
                for (int j = 0; j < ny; j++) {
                    const double sy = std::clamp((cy - 0.5 + (j + 0.5) / ny) * ky - 0.5, 0.0, ph - 1.0);
                    const int y0 = (int)sy, y1 = std::min(ph - 1, y0 + 1);
                    const double ty = sy - y0;
                    for (int i = 0; i < nx; i++) {
                        const double sx = std::clamp((cx - 0.5 + (i + 0.5) / nx) * kx - 0.5, 0.0, pw - 1.0);
                        const int x0 = (int)sx, x1 = std::min(pw - 1, x0 + 1);
                        const double tx = sx - x0;
                        for (int k = 0; k < 3; k++)
                            sum[k] += (at(x0, y0, k) * (1 - tx) + at(x1, y0, k) * tx) * (1 - ty) + (at(x0, y1, k) * (1 - tx) + at(x1, y1, k) * tx) * ty;
                    }
                }
                for (int k = 0; k < 3; k++) rgb[((size_t)(y + dy) * W + x + dx) * 3 + k] = lut[std::clamp((int)std::lround(sum[k] / (nx * ny)), 0, 255)];
            }
        }
    };
    if (!l.background.empty())
        if (auto pic = p_->pic(l.background, warn)) blit(*pic, 0, 0, W, H, l.bgAdj);

    for (const Layer& ly : l.layers) {
        if (ly.kind == Layer::Image) {
            auto pic = p_->pic(ly.path, warn);
            if (!pic && !ly.path.empty()) continue;   // an empty path is a border-only box (MMSSTV import): draw the border, no placeholder
            const int w = std::max(1, ly.w), h = std::max(1, ly.h);
            if (pic) blit(*pic, ly.x, ly.y, w, h, ly.adj);
            for (int by = 0; by < h && ly.borderW > 0; by++)
                for (int bx = 0; bx < w; bx++) {
                    if (bx >= ly.borderW && bx < w - ly.borderW && by >= ly.borderW && by < h - ly.borderW) { bx = w - ly.borderW - 1; continue; }
                    const int px = ly.x + bx, py = ly.y + by;
                    if (px < 0 || py < 0 || px >= W || py >= H) continue;
                    uint8_t* d = &rgb[((size_t)py * W + px) * 3];
                    d[0] = (ly.borderColor >> 16) & 255; d[1] = (ly.borderColor >> 8) & 255; d[2] = ly.borderColor & 255;
                }
        } else {
            Impl::Text t;
            t.text = ly.text; t.fontPath = ly.fontPath; t.px = ly.sizePx; t.color = ly.color; t.shadow = ly.shadow; t.shadowColor = ly.shadowColor;
            t.dx = ly.shadowDx; t.dy = ly.shadowDy; t.gradient = ly.gradient; t.color2 = ly.color2; t.gradV = ly.gradientVertical;
            t.rot = ly.rotation; t.vertical = ly.vertical; t.slashed = ly.slashedZero;
            t.text = expandVars(ly.text, p_->vars);
            t.ow = ly.outline ? ly.outlineW : 0; t.outlineColor = ly.outlineColor;
            p_->drawText(rgb, W, H, ly.x, ly.y, t, warn);
        }
    }

    // the header is drawn last, so it stays visible over the pictures
    const Header& hd = l.header;
    if (hd.enabled && hd.height > 0) {
        const int hh = std::min(hd.height, H);
        for (int y = 0; y < hh; y++)
            for (int x = 0; x < W; x++) {
                const uint32_t c = mix(hd.color1, hd.color2, hd.vertical ? (hh > 1 ? (double)y / (hh - 1) : 0) : (W > 1 ? (double)x / (W - 1) : 0));
                uint8_t* d = &rgb[((size_t)y * W + x) * 3];
                d[0] = (c >> 16) & 255; d[1] = (c >> 8) & 255; d[2] = c & 255;
            }
        Impl::Text t;
        t.text = expandVars(hd.text, p_->vars); t.fontPath = hd.fontPath; t.px = hd.sizePx; t.color = hd.textColor; t.slashed = hd.slashedZero;
        int tw = 0, th = 0;
        p_->measureText(p_->font(t.fontPath, warn), t.text, t.px, false, tw, th);
        p_->drawText(rgb, W, hh, 4, (hh - th) / 2, t, warn);   // clipped to the bar
    }
}

std::string headerText(const std::string& version, const std::string& callsign) {
    std::string s = "OnAir";
    if (!version.empty()) s += " " + version;
    if (!callsign.empty()) s += " " + callsign;
    return s;
}

Layout defaultLayout(const std::string& version, const std::string& callsign) {
    Layout l;
    l.header.text = headerText(version, callsign);
    return l;
}

std::string ppmBytes(int w, int h, const std::vector<uint8_t>& rgb) {
    char hd[64];
    const int n = snprintf(hd, sizeof hd, "P6\n%d %d\n255\n", w, h);
    std::string o(hd, (size_t)n);
    o.append((const char*)rgb.data(), rgb.size());
    return o;
}

// ---- JSON ----
namespace J = dect2::automation::json;

std::vector<uint8_t> pngBytes(int w, int h, const std::vector<uint8_t>& rgb) {
    std::vector<uint8_t> out;
    if (w <= 0 || h <= 0 || rgb.size() < (size_t)w * h * 3) return out;
    stbi_write_png_to_func([](void* ctx, void* data, int n) {
        auto* o = (std::vector<uint8_t>*)ctx;
        o->insert(o->end(), (const uint8_t*)data, (const uint8_t*)data + n);
    }, &out, w, h, 3, rgb.data(), w * 3);
    return out;
}

bool isPictureName(const std::string& path) {
    const auto dot = path.find_last_of('.');
    if (dot == std::string::npos) return false;
    std::string e = path.substr(dot + 1);
    for (char& c : e) c = (char)(c >= 'A' && c <= 'Z' ? c + 32 : c);
    return e == "png" || e == "jpg" || e == "jpeg" || e == "bmp" || e == "ppm" || e == "gif";
}

std::string pastedPicturePath(const std::string& text) {
    std::string s = text.substr(0, text.find_first_of("\r\n"));
    while (!s.empty() && (s.back() == ' ' || s.back() == '\t')) s.pop_back();
    while (!s.empty() && (s.front() == ' ' || s.front() == '\t')) s.erase(s.begin());
    if (s.size() >= 2 && (s.front() == '"' || s.front() == '\'') && s.back() == s.front()) s = s.substr(1, s.size() - 2);
    if (s.rfind("file://", 0) == 0) {
        s.erase(0, 7);
        if (s.rfind("localhost/", 0) == 0) s.erase(0, 9);
        std::string d;
        auto hex = [](char c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1; };
        for (size_t i = 0; i < s.size(); i++) {
            if (s[i] == '%' && i + 2 < s.size() && hex(s[i + 1]) >= 0 && hex(s[i + 2]) >= 0) { d += (char)(hex(s[i + 1]) * 16 + hex(s[i + 2])); i += 2; }
            else d += s[i];
        }
        s = d;
        if (s.size() > 2 && s[0] == '/' && s[2] == ':') s.erase(0, 1);   // file:///C:/x.png
    }
    if (!isPictureName(s)) return {};
    FILE* f = u8fopen(s, "rb");
    if (!f) return {};
    fclose(f);
    return s;
}

static J::Value col(uint32_t c) { return J::Value::number((double)c); }

static J::Value adjJson(const PicAdj& a) {
    J::Value o = J::Value::object();
    o.set("fit", J::Value::number(a.fit));
    o.set("zoom", J::Value::number(a.zoom));
    o.set("panX", J::Value::number(a.panX));
    o.set("panY", J::Value::number(a.panY));
    o.set("turns", J::Value::number(a.quarterTurns));
    o.set("brightness", J::Value::number(a.brightness));
    o.set("contrast", J::Value::number(a.contrast));
    return o;
}

static PicAdj adjFrom(const J::Value* o, int fitWhenMissing) {
    PicAdj a;
    a.fit = fitWhenMissing;
    if (!o) return a;
    a.fit = std::clamp((int)o->num("fit", fitWhenMissing), 0, 2);
    a.zoom = std::clamp(o->num("zoom", 1), 1.0, 8.0);
    a.panX = std::clamp(o->num("panX", 0.5), 0.0, 1.0);
    a.panY = std::clamp(o->num("panY", 0.5), 0.0, 1.0);
    a.quarterTurns = (int)o->num("turns", 0) & 3;
    a.brightness = std::clamp((int)o->num("brightness", 0), -100, 100);
    a.contrast = std::clamp((int)o->num("contrast", 0), -100, 100);
    return a;
}

std::string toJson(const Layout& l) {
    J::Value r = J::Value::object();
    r.set("format", J::Value::string("onair-sstv-layout"));
    r.set("version", J::Value::number(1));
    r.set("background", J::Value::string(l.background));
    r.set("backgroundColor", col(l.backgroundColor));
    r.set("backgroundAdjust", adjJson(l.bgAdj));
    r.set("canvasW", J::Value::number(l.canvasW));
    r.set("canvasH", J::Value::number(l.canvasH));
    J::Value h = J::Value::object();
    h.set("enabled", J::Value::boolean(l.header.enabled));
    h.set("text", J::Value::string(l.header.text));
    h.set("height", J::Value::number(l.header.height));
    h.set("size", J::Value::number(l.header.sizePx));
    h.set("textColor", col(l.header.textColor));
    h.set("color1", col(l.header.color1));
    h.set("color2", col(l.header.color2));
    h.set("vertical", J::Value::boolean(l.header.vertical));
    h.set("slashedZero", J::Value::boolean(l.header.slashedZero));
    h.set("font", J::Value::string(l.header.fontPath));
    r.set("header", h);
    J::Value arr = J::Value::array();
    for (const Layer& y : l.layers) {
        J::Value o = J::Value::object();
        o.set("kind", J::Value::string(y.kind == Layer::Image ? "image" : "text"));
        o.set("x", J::Value::number(y.x));
        o.set("y", J::Value::number(y.y));
        if (y.kind == Layer::Image) {
            o.set("path", J::Value::string(y.path));
            o.set("adjust", adjJson(y.adj));
            o.set("w", J::Value::number(y.w));
            o.set("h", J::Value::number(y.h));
            o.set("borderW", J::Value::number(y.borderW));
            o.set("borderColor", col(y.borderColor));
        } else {
            o.set("text", J::Value::string(y.text));
            o.set("font", J::Value::string(y.fontPath));
            o.set("size", J::Value::number(y.sizePx));
            o.set("color", col(y.color));
            o.set("shadow", J::Value::boolean(y.shadow));
            o.set("shadowColor", col(y.shadowColor));
            o.set("shadowDx", J::Value::number(y.shadowDx));
            o.set("shadowDy", J::Value::number(y.shadowDy));
            o.set("gradient", J::Value::boolean(y.gradient));
            o.set("color2", col(y.color2));
            o.set("gradientVertical", J::Value::boolean(y.gradientVertical));
            o.set("rotation", J::Value::number(y.rotation));
            o.set("vertical", J::Value::boolean(y.vertical));
            o.set("slashedZero", J::Value::boolean(y.slashedZero));
            o.set("outline", J::Value::boolean(y.outline));
            o.set("outlineColor", col(y.outlineColor));
            o.set("outlineW", J::Value::number(y.outlineW));
        }
        o.set("anchor", J::Value::number(y.anchor));
        arr.push(o);
    }
    r.set("layers", arr);
    return J::dump(r, true);
}

bool fromJson(const std::string& json, Layout& out, std::string& err) {
    J::Value r;
    if (!J::parse(json, r, err)) return false;
    if (r.type != J::Value::Obj || r.str("format") != "onair-sstv-layout") { err = "not an OnAir SDR SSTV layout"; return false; }
    auto c = [](const J::Value& v, const char* k, uint32_t d) { return (uint32_t)((long long)v.num(k, d) & 0xFFFFFF); };
    auto ci = [](const J::Value& v, const char* k, int d, int lo, int hi) { return std::clamp((int)v.num(k, d), lo, hi); };
    Layout l;
    l.background = r.str("background");
    l.bgAdj = adjFrom(r.get("backgroundAdjust"), PicAdj::Fill);
    l.backgroundColor = c(r, "backgroundColor", l.backgroundColor);
    l.canvasW = ci(r, "canvasW", 0, 0, 4000);
    l.canvasH = ci(r, "canvasH", 0, 0, 4000);
    if (const J::Value* h = r.get("header")) {
        l.header.enabled = h->flag("enabled", true);
        l.header.text = h->str("text");
        l.header.height = ci(*h, "height", 24, 1, 400);
        l.header.sizePx = ci(*h, "size", 16, 4, 400);
        l.header.textColor = c(*h, "textColor", l.header.textColor);
        l.header.color1 = c(*h, "color1", l.header.color1);
        l.header.color2 = c(*h, "color2", l.header.color2);
        l.header.vertical = h->flag("vertical");
        l.header.slashedZero = h->flag("slashedZero");
        l.header.fontPath = h->str("font");
    } else l.header.enabled = false;
    if (const J::Value* a = r.get("layers"); a && a->type == J::Value::Arr) {
        for (const J::Value& o : a->a) {
            if (l.layers.size() >= 200) break;
            Layer y;
            y.kind = o.str("kind") == "image" ? Layer::Image : Layer::Text;
            y.x = ci(o, "x", 0, -4000, 4000);
            y.y = ci(o, "y", 0, -4000, 4000);
            if (y.kind == Layer::Image) {
                y.path = o.str("path");
                y.adj = adjFrom(o.get("adjust"), PicAdj::Stretch);   // layouts saved before the choice stretched
                y.w = ci(o, "w", 64, 1, 4000);
                y.h = ci(o, "h", 48, 1, 4000);
                y.borderW = ci(o, "borderW", 0, 0, 100);
                y.borderColor = c(o, "borderColor", y.borderColor);
            } else {
                y.text = o.str("text");
                y.fontPath = o.str("font");
                y.sizePx = ci(o, "size", 24, 4, 400);
                y.color = c(o, "color", y.color);
                y.shadow = o.flag("shadow");
                y.shadowColor = c(o, "shadowColor", y.shadowColor);
                y.shadowDx = ci(o, "shadowDx", 2, -50, 50);
                y.shadowDy = ci(o, "shadowDy", 2, -50, 50);
                y.gradient = o.flag("gradient");
                y.color2 = c(o, "color2", y.color2);
                y.gradientVertical = o.flag("gradientVertical", true);
                y.rotation = std::clamp(o.num("rotation", 0), -360.0, 360.0);
                y.vertical = o.flag("vertical");
                y.slashedZero = o.flag("slashedZero");
                y.outline = o.flag("outline");
                y.outlineColor = c(o, "outlineColor", y.outlineColor);
                y.outlineW = ci(o, "outlineW", 2, 1, 8);
            }
            y.anchor = ci(o, "anchor", -1, -1, 8);
            l.layers.push_back(std::move(y));
        }
    }
    out = std::move(l);
    return true;
}

Layer textLayer(const std::string& text, int anchor, int size, uint32_t color) {
    Layer l;
    l.kind = Layer::Text;
    l.text = text;
    l.anchor = anchor;
    l.sizePx = std::max(8, size);
    l.color = color;
    l.outline = true;
    l.outlineColor = (((color >> 16) & 255) * 3 + ((color >> 8) & 255) * 6 + (color & 255)) < 600 ? 0xFFFFFF : 0x000000;
    l.outlineW = std::clamp(l.sizePx / 16, 1, 8);
    return l;
}

void addReply(Layout& l, const std::string& picturePath, int picW, int picH, int w, int h) {
    auto isReply = [](const Layer& y) { return y.kind == Layer::Image && y.path.find("reply_inset") != std::string::npos; };
    const bool again = std::any_of(l.layers.begin(), l.layers.end(), isReply);
    l.layers.erase(std::remove_if(l.layers.begin(), l.layers.end(), isReply), l.layers.end());
    Layer in;
    in.kind = Layer::Image;
    in.path = picturePath;
    in.w = std::max(1, w * 2 / 5);
    in.h = std::max(1, picW > 0 ? in.w * picH / picW : h * 2 / 5);
    in.borderW = std::max(1, w / 160);
    in.anchor = 2;
    l.layers.push_back(in);
    if (!again) l.layers.push_back(textLayer("{call} de {mycall} {rsv}", 7, h / 9, 0xFFFF00));
}

void History::note(const Layout& l) {
    std::string now = toJson(l);
    if (now == cur_) return;
    if (!cur_.empty()) {
        past_.push_back(std::move(cur_));
        if (past_.size() > 100) past_.erase(past_.begin());
        future_.clear();
    }
    cur_ = std::move(now);
}

bool History::step(std::vector<std::string>& from, std::vector<std::string>& to, Layout& l) {
    Layout got;
    std::string err;
    if (from.empty() || !fromJson(from.back(), got, err)) return false;
    to.push_back(std::move(cur_));
    cur_ = std::move(from.back());
    from.pop_back();
    l = std::move(got);
    return true;
}

bool History::undo(Layout& l) {
    note(l);   // an edit not recorded yet is the first thing taken back
    return step(past_, future_, l);
}

bool History::redo(Layout& l) {
    note(l);
    return step(future_, past_, l);
}

}  // namespace dect2::ham::sstved
