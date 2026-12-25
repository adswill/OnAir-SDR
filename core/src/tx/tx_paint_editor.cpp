// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// RF painting's picture editor without a screen: see tx_paint_editor.h.
#include "dect2/tx/tx_paint_editor.h"
#include "dect2/automation/json_mini.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>

namespace dect2::painted {

namespace J = dect2::automation::json;

namespace {

const double kPi = 3.14159265358979323846;

int g8(int v) { return std::clamp(v, 0, 255); }
uint32_t rgbOf(int grey) { return (uint32_t)g8(grey) * 0x010101u; }

// The item as the SSTV renderer's layer (texts and pictures only). A negative picture is turned over after drawing, so its border
// goes in turned over already.
sv::Layer layerOf(const Item& it) {
    sv::Layer l;
    l.x = it.x; l.y = it.y;
    if (it.kind == Item::Picture) {
        l.kind = sv::Layer::Image;
        l.path = it.path;
        l.adj = it.adj;
        l.w = std::max(1, it.w); l.h = std::max(1, it.h);
        l.borderW = std::max(0, it.borderW);
        l.borderColor = rgbOf(it.negative ? 255 - it.borderGrey : it.borderGrey);
    } else {
        l.kind = sv::Layer::Text;
        l.text = it.text;
        l.fontPath = it.fontPath;
        l.sizePx = std::max(4, it.sizePx);
        l.color = rgbOf(it.grey);
        l.rotation = it.rotation;
        l.vertical = it.vertical;
        l.slashedZero = it.slashedZero;
        l.outline = it.outline;
        l.outlineColor = rgbOf(it.outlineGrey);
        l.outlineW = std::clamp(it.outlineW, 1, 8);
    }
    return l;
}

// ---- shapes ----
// A shape is closed outlines (filled, or stroked) and open lines (always stroked), in the unit square of its box.
struct ShapeGeo {
    std::vector<std::vector<std::pair<double, double>>> closed, open;
    bool ellipse = false;
};
ShapeGeo shapeGeo(int shape) {
    ShapeGeo g;
    auto polar = [&](double r, double deg) { return std::make_pair(0.5 + r * std::sin(deg * kPi / 180), 0.5 - r * std::cos(deg * kPi / 180)); };
    switch (shape) {
    case Item::Ellipse: g.ellipse = true; break;
    case Item::Line: g.open.push_back({{0, 0.5}, {1, 0.5}}); break;
    case Item::Triangle: g.closed.push_back({{0.5, 0}, {1, 1}, {0, 1}}); break;
    case Item::Star: {
        std::vector<std::pair<double, double>> p;
        for (int i = 0; i < 10; i++) p.push_back(polar(i & 1 ? 0.2 : 0.5, i * 36));
        g.closed.push_back(p);
        break;
    }
    case Item::Heart: {
        std::vector<std::pair<double, double>> p;
        for (int i = 0; i < 48; i++) {
            const double t = i * 2 * kPi / 48, s = std::sin(t);
            const double x = 16 * s * s * s, y = 13 * std::cos(t) - 5 * std::cos(2 * t) - 2 * std::cos(3 * t) - std::cos(4 * t);
            p.push_back({0.5 + x / 34.0, 0.47 - y / 34.0});
        }
        g.closed.push_back(p);
        break;
    }
    case Item::Snowflake:
        for (int a = 0; a < 6; a++) {
            const double d = a * 60;
            g.open.push_back({polar(0, d), polar(0.5, d)});
            for (double r : {0.22, 0.36}) {   // two pairs of twigs on every arm
                const auto base = polar(r, d);
                for (int sgn : {-1, 1}) {
                    const double td = d + sgn * 55, len = r < 0.3 ? 0.13 : 0.1;
                    g.open.push_back({base, {base.first + len * std::sin(td * kPi / 180), base.second - len * std::cos(td * kPi / 180)}});
                }
            }
        }
        break;
    case Item::Tree:   // a fir: three tiers and a trunk
        g.closed.push_back({{0.5, 0}, {0.72, 0.3}, {0.62, 0.3}, {0.85, 0.58}, {0.7, 0.58}, {1, 0.86}, {0.58, 0.86}, {0.58, 1}, {0.42, 1}, {0.42, 0.86},
                            {0, 0.86}, {0.3, 0.58}, {0.15, 0.58}, {0.38, 0.3}, {0.28, 0.3}});
        break;
    case Item::Burst:   // fireworks: rays from the centre, every other one short
        for (int a = 0; a < 16; a++) g.open.push_back({polar(a & 1 ? 0.14 : 0.1, a * 22.5), polar(a & 1 ? 0.32 : 0.5, a * 22.5)});
        break;
    default: g.closed.push_back({{0, 0}, {1, 0}, {1, 1}, {0, 1}}); break;
    }
    return g;
}

double segDist(double px, double py, double ax, double ay, double bx, double by) {
    const double dx = bx - ax, dy = by - ay, l2 = dx * dx + dy * dy;
    const double t = l2 > 0 ? std::clamp(((px - ax) * dx + (py - ay) * dy) / l2, 0.0, 1.0) : 0;
    return std::hypot(px - ax - t * dx, py - ay - t * dy);
}

// the box around a w x h rectangle at (x, y) turned by deg about its centre
sv::Box rotBox(int x, int y, int w, int h, double deg, double grow = 0) {
    const double rad = deg * kPi / 180.0, cs = std::fabs(std::cos(rad)), sn = std::fabs(std::sin(rad));
    const double cx = x + w / 2.0, cy = y + h / 2.0, ex = (w * cs + h * sn) / 2 + grow, ey = (w * sn + h * cs) / 2 + grow;
    sv::Box b;
    b.x0 = (int)std::floor(cx - ex); b.x1 = (int)std::ceil(cx + ex);
    b.y0 = (int)std::floor(cy - ey); b.y1 = (int)std::ceil(cy + ey);
    return b;
}

void drawShape(std::vector<uint8_t>& out, int W, int H, const Item& it) {
    const int w = std::max(1, it.w), h = std::max(1, it.h);
    ShapeGeo g = shapeGeo(it.shape);
    for (auto* set : {&g.closed, &g.open})
        for (auto& poly : *set)
            for (auto& pt : poly) { pt.first *= w; pt.second *= h; }
    const double half = std::clamp(it.strokeW, 1, 40) / 2.0;
    const double rad = it.rotation * kPi / 180.0, cs = std::cos(rad), sn = std::sin(rad);
    const double cx = it.x + w / 2.0, cy = it.y + h / 2.0;
    const sv::Box bb = rotBox(it.x, it.y, w, h, it.rotation, half + 1);
    const int x0 = std::max(0, bb.x0), x1 = std::min(W, bb.x1), y0 = std::max(0, bb.y0), y1 = std::min(H, bb.y1);
    auto inside = [&](double u, double v) {   // u, v in the box's own points
        if (g.ellipse) {
            const double a = w / 2.0, b = h / 2.0, nx = (u - a) / a, ny = (v - b) / b, r = std::hypot(nx, ny);
            if (it.filled) return r <= 1;
            return std::fabs(r - 1) * std::min(a, b) <= half;   // close enough to a constant width for a picture this coarse
        }
        if (it.filled) {
            for (const auto& p : g.closed) {
                bool in = false;
                for (size_t i = 0, j = p.size() - 1; i < p.size(); j = i++)
                    if ((p[i].second > v) != (p[j].second > v) && u < (p[j].first - p[i].first) * (v - p[i].second) / (p[j].second - p[i].second) + p[i].first) in = !in;
                if (in) return true;
            }
        } else {
            for (const auto& p : g.closed)
                for (size_t i = 0, j = p.size() - 1; i < p.size(); j = i++)
                    if (segDist(u, v, p[j].first, p[j].second, p[i].first, p[i].second) <= half) return true;
        }
        for (const auto& p : g.open)
            for (size_t i = 1; i < p.size(); i++)
                if (segDist(u, v, p[i - 1].first, p[i - 1].second, p[i].first, p[i].second) <= half) return true;
        return false;
    };
    const int N = 4;   // samples a side: the edge is smooth, which a waterfall shows as grey
    const double op = std::clamp(it.opacity, 0.0, 1.0), grey = g8(it.grey);
    for (int py = y0; py < y1; py++)
        for (int px = x0; px < x1; px++) {
            int hitN = 0;
            for (int j = 0; j < N; j++)
                for (int i = 0; i < N; i++) {
                    const double dx = px + (i + 0.5) / N - cx, dy = py + (j + 0.5) / N - cy;
                    if (inside(dx * cs + dy * sn + w / 2.0, -dx * sn + dy * cs + h / 2.0)) hitN++;
                }
            if (!hitN) continue;
            const double a = op * hitN / (N * N);
            uint8_t& d = out[(size_t)py * W + px];
            d = (uint8_t)std::lround(d + (grey - d) * a);
        }
}

// ---- JSON ----
int ci(const J::Value& o, const char* k, int def, int lo, int hi) { return (int)std::clamp(std::lround(o.num(k, def)), (long)lo, (long)hi); }

const char* kindName(int k) { return k == Item::Picture ? "picture" : k == Item::Shape ? "shape" : "text"; }

// what an item is drawn from, without where it lies in the stack: the key of the drawn items kept
std::string drawKey(const Item& it) {
    char b[256];
    snprintf(b, sizeof b, "%d|%d|%d|%d|%d|%.3f|%d|%d|%d|%d|%d|%d|%d|%d|%d|%.4f|%.4f|%.4f|%d|%d|%d|%d|", it.kind, it.x, it.y, it.w, it.h, it.rotation, it.grey, it.sizePx,
             it.vertical, it.slashedZero, it.outline, it.outlineGrey, it.outlineW, it.negative, it.adj.fit, it.adj.zoom, it.adj.panX, it.adj.panY, it.adj.quarterTurns,
             it.adj.brightness * 1000 + it.adj.contrast, it.borderW, it.borderGrey);
    return std::string(b) + it.text + "\x1f" + it.fontPath + "\x1f" + it.path;
}

}  // namespace

// ---- items ----
Item textItem(const std::string& text, int sizePx, int grey) {
    Item it;
    it.kind = Item::Text;
    it.text = text;
    it.sizePx = std::max(4, sizePx);
    it.grey = g8(grey);
    return it;
}

Item pictureItem(const std::string& path, int x, int y, int w, int h) {
    Item it;
    it.kind = Item::Picture;
    it.path = path;
    it.x = x; it.y = y; it.w = std::max(1, w); it.h = std::max(1, h);
    return it;
}

Item shapeItem(int shape, int x, int y, int w, int h, int grey, bool filled) {
    Item it;
    it.kind = Item::Shape;
    it.shape = std::clamp(shape, 0, (int)Item::ShapeCount - 1);
    it.x = x; it.y = y; it.w = std::max(1, w); it.h = std::max(1, h);
    it.grey = g8(grey);
    it.filled = filled;
    it.strokeW = std::clamp(std::min(it.w, it.h) / 12, 1, 40);
    return it;
}

const char* shapeName(int shape) {
    static const char* n[] = {"Rectangle", "Ellipse", "Line", "Triangle", "Star", "Heart", "Snowflake", "Fir tree", "Fireworks"};
    return shape >= 0 && shape < Item::ShapeCount ? n[shape] : "";
}

std::string itemLabel(const Item& it) {
    if (!it.name.empty()) return it.name;
    if (it.kind == Item::Shape) return shapeName(it.shape);
    if (it.kind == Item::Picture) {
        const size_t s = it.path.find_last_of("/\\");
        return s == std::string::npos ? it.path : it.path.substr(s + 1);
    }
    std::string t = it.text.substr(0, it.text.find('\n'));
    if (t.size() > 24) {   // cut between characters, not inside a UTF-8 one
        size_t n = 24;
        while (n > 0 && ((unsigned char)t[n] & 0xC0) == 0x80) n--;
        t.resize(n);
        t += "...";
    }
    return t;
}

std::string toJson(const Doc& d) {
    J::Value root = J::Value::object();
    root.set("kind", J::Value::string("rfpaint-picture"));
    root.set("version", J::Value::number(1));
    root.set("w", J::Value::number(d.w));
    root.set("h", J::Value::number(d.h));
    root.set("background", J::Value::number(g8(d.background)));
    J::Value arr = J::Value::array();
    for (const Item& y : d.items) {
        J::Value o = J::Value::object();
        o.set("kind", J::Value::string(kindName(y.kind)));
        if (!y.name.empty()) o.set("name", J::Value::string(y.name));
        if (!y.visible) o.set("visible", J::Value::boolean(false));
        if (y.locked) o.set("locked", J::Value::boolean(true));
        o.set("x", J::Value::number(y.x));
        o.set("y", J::Value::number(y.y));
        if (y.opacity < 1) o.set("opacity", J::Value::number(std::clamp(y.opacity, 0.0, 1.0)));
        if (y.kind == Item::Text) {
            o.set("text", J::Value::string(y.text));
            if (!y.fontPath.empty()) o.set("font", J::Value::string(y.fontPath));
            o.set("size", J::Value::number(y.sizePx));
            o.set("grey", J::Value::number(g8(y.grey)));
            o.set("rotation", J::Value::number(y.rotation));
            if (y.vertical) o.set("vertical", J::Value::boolean(true));
            if (y.slashedZero) o.set("slashedZero", J::Value::boolean(true));
            if (y.outline) {
                o.set("outline", J::Value::boolean(true));
                o.set("outlineGrey", J::Value::number(g8(y.outlineGrey)));
                o.set("outlineW", J::Value::number(y.outlineW));
            }
        } else if (y.kind == Item::Picture) {
            o.set("path", J::Value::string(y.path));
            o.set("w", J::Value::number(y.w));
            o.set("h", J::Value::number(y.h));
            o.set("fit", J::Value::number(y.adj.fit));
            o.set("zoom", J::Value::number(y.adj.zoom));
            o.set("panX", J::Value::number(y.adj.panX));
            o.set("panY", J::Value::number(y.adj.panY));
            o.set("turns", J::Value::number(y.adj.quarterTurns));
            o.set("brightness", J::Value::number(y.adj.brightness));
            o.set("contrast", J::Value::number(y.adj.contrast));
            if (y.negative) o.set("negative", J::Value::boolean(true));
            if (y.borderW > 0) {
                o.set("borderW", J::Value::number(y.borderW));
                o.set("borderGrey", J::Value::number(g8(y.borderGrey)));
            }
        } else {
            o.set("shape", J::Value::number(y.shape));
            o.set("w", J::Value::number(y.w));
            o.set("h", J::Value::number(y.h));
            o.set("grey", J::Value::number(g8(y.grey)));
            o.set("filled", J::Value::boolean(y.filled));
            o.set("strokeW", J::Value::number(y.strokeW));
            o.set("rotation", J::Value::number(y.rotation));
        }
        arr.push(std::move(o));
    }
    root.set("items", std::move(arr));
    return J::dump(root, true);
}

bool fromJson(const std::string& json, Doc& out, std::string& err) {
    J::Value root;
    if (!J::parse(json, root, err)) return false;
    if (root.str("kind") != "rfpaint-picture") { err = "not an RF painting picture"; return false; }
    Doc d;
    d.w = ci(root, "w", 0, 0, 16384);
    d.h = ci(root, "h", 0, 0, 16384);
    d.background = ci(root, "background", 0, 0, 255);
    if (const J::Value* arr = root.get("items"); arr && arr->type == J::Value::Arr) {
        for (const J::Value& o : arr->a) {
            if (o.type != J::Value::Obj) continue;
            if (d.items.size() >= 200) break;
            Item y;
            const std::string k = o.str("kind");
            y.kind = k == "picture" ? Item::Picture : k == "shape" ? Item::Shape : Item::Text;
            y.name = o.str("name");
            y.visible = o.flag("visible", true);
            y.locked = o.flag("locked", false);
            y.x = ci(o, "x", 0, -20000, 20000);
            y.y = ci(o, "y", 0, -20000, 20000);
            y.opacity = std::clamp(o.num("opacity", 1), 0.0, 1.0);
            y.rotation = std::clamp(o.num("rotation", 0), -360.0, 360.0);
            if (y.kind == Item::Text) {
                y.text = o.str("text");
                y.fontPath = o.str("font");
                y.sizePx = ci(o, "size", 24, 4, 2000);
                y.grey = ci(o, "grey", 255, 0, 255);
                y.vertical = o.flag("vertical");
                y.slashedZero = o.flag("slashedZero");
                y.outline = o.flag("outline");
                y.outlineGrey = ci(o, "outlineGrey", 0, 0, 255);
                y.outlineW = ci(o, "outlineW", 2, 1, 8);
            } else if (y.kind == Item::Picture) {
                y.path = o.str("path");
                y.w = ci(o, "w", 32, 1, 16384);
                y.h = ci(o, "h", 32, 1, 16384);
                y.adj.fit = ci(o, "fit", 0, 0, 2);
                y.adj.zoom = std::clamp(o.num("zoom", 1), 1.0, 8.0);
                y.adj.panX = std::clamp(o.num("panX", 0.5), 0.0, 1.0);
                y.adj.panY = std::clamp(o.num("panY", 0.5), 0.0, 1.0);
                y.adj.quarterTurns = ci(o, "turns", 0, 0, 3);
                y.adj.brightness = ci(o, "brightness", 0, -100, 100);
                y.adj.contrast = ci(o, "contrast", 0, -100, 100);
                y.negative = o.flag("negative");
                y.borderW = ci(o, "borderW", 0, 0, 200);
                y.borderGrey = ci(o, "borderGrey", 255, 0, 255);
            } else {
                y.shape = ci(o, "shape", 0, 0, Item::ShapeCount - 1);
                y.w = ci(o, "w", 32, 1, 16384);
                y.h = ci(o, "h", 32, 1, 16384);
                y.grey = ci(o, "grey", 255, 0, 255);
                y.filled = o.flag("filled", true);
                y.strokeW = ci(o, "strokeW", 2, 1, 40);
            }
            d.items.push_back(std::move(y));
        }
    }
    out = std::move(d);
    return true;
}

// ---- drawing ----
// A text or picture as drawn alone: its brightness and its coverage, cut to the points it touches.
struct Drawn {
    int x0 = 0, y0 = 0, w = 0, h = 0;
    std::vector<uint8_t> v, a;
};

struct Painter::Impl {
    sv::Renderer rend;
    sv::Vars vars;
    std::string varsKey;
    std::map<std::string, Drawn> kept;

    const Drawn& drawn(const Item& it, int W, int H, std::string* warn) {
        char sz[40];
        snprintf(sz, sizeof sz, "%dx%d|", W, H);
        const std::string key = sz + varsKey + drawKey(it);
        const auto f = kept.find(key);
        if (f != kept.end()) return f->second;
        if (kept.size() > 96) kept.clear();   // texts with the time in them come and go every second
        sv::Layout lay;
        lay.canvasW = W; lay.canvasH = H;
        lay.header.enabled = false;
        lay.layers.push_back(layerOf(it));
        std::vector<uint8_t> onBlack, onWhite;
        lay.backgroundColor = 0x000000;
        rend.render(lay, W, H, onBlack, warn);
        lay.backgroundColor = 0xFFFFFF;
        rend.render(lay, W, H, onWhite, nullptr);
        Drawn d;
        if (onBlack.size() == (size_t)W * H * 3 && onWhite.size() == onBlack.size()) {
            auto lum = [](const uint8_t* p) { return (p[0] * 77 + p[1] * 150 + p[2] * 29) >> 8; };
            std::vector<uint8_t> v((size_t)W * H), a((size_t)W * H);
            int bx0 = W, by0 = H, bx1 = 0, by1 = 0;
            for (int y = 0; y < H; y++)
                for (int x = 0; x < W; x++) {
                    const size_t i = (size_t)y * W + x;
                    const int lb = lum(&onBlack[i * 3]), lw = lum(&onWhite[i * 3]);
                    const int al = g8(255 - (lw - lb));   // on white the uncovered part adds 255 * (1 - coverage)
                    if (!al) continue;
                    a[i] = (uint8_t)al;
                    const int val = g8((lb * 255 + al / 2) / al);
                    v[i] = (uint8_t)(it.kind == Item::Picture && it.negative ? 255 - val : val);
                    bx0 = std::min(bx0, x); bx1 = std::max(bx1, x + 1);
                    by0 = std::min(by0, y); by1 = std::max(by1, y + 1);
                }
            if (bx1 > bx0 && by1 > by0) {
                d.x0 = bx0; d.y0 = by0; d.w = bx1 - bx0; d.h = by1 - by0;
                d.v.resize((size_t)d.w * d.h); d.a.resize(d.v.size());
                for (int y = 0; y < d.h; y++)
                    for (int x = 0; x < d.w; x++) {
                        d.v[(size_t)y * d.w + x] = v[(size_t)(y + by0) * W + x + bx0];
                        d.a[(size_t)y * d.w + x] = a[(size_t)(y + by0) * W + x + bx0];
                    }
            }
        }
        return kept[key] = std::move(d);
    }
};

Painter::Painter() : p_(new Impl) {}
Painter::~Painter() = default;

bool Painter::setDefaultFont(std::shared_ptr<const std::vector<uint8_t>> ttf) { p_->kept.clear(); return p_->rend.setDefaultFont(std::move(ttf)); }
bool Painter::hasDefaultFont() const { return p_->rend.hasDefaultFont(); }

void Painter::setVars(const sv::Vars& v) {
    p_->vars = v;
    p_->varsKey = v.mycall + "\x1e" + v.call + "\x1e" + v.rsv + "\x1e" + v.grid + "\x1e" + v.name + "\x1e" + v.date + "\x1e" + v.utc + "|";
    p_->rend.setVars(v);
}

void Painter::render(const Doc& d, std::vector<uint8_t>& grey, std::string* warn) {
    const int W = std::max(1, d.w), H = std::max(1, d.h);
    grey.assign((size_t)W * H, (uint8_t)g8(d.background));
    for (const Item& it : d.items) {
        if (!it.visible || it.opacity <= 0) continue;
        if (it.kind == Item::Shape) { drawShape(grey, W, H, it); continue; }
        const double op = std::clamp(it.opacity, 0.0, 1.0);
        if (it.kind == Item::Picture && std::fabs(std::fmod(it.rotation, 360.0)) > 1e-6) {
            // a turned picture: drawn upright on a canvas of its own size, then each point of this canvas looks up where it comes from
            const int w = std::max(1, it.w), h = std::max(1, it.h);
            Item up = it;
            up.x = 0; up.y = 0; up.rotation = 0;
            const Drawn& dr = p_->drawn(up, w, h, warn);
            if (dr.w <= 0 || dr.h <= 0) continue;
            const double rad = it.rotation * kPi / 180.0, cs = std::cos(rad), sn = std::sin(rad);
            const double cx = it.x + w / 2.0, cy = it.y + h / 2.0;
            const sv::Box bb = rotBox(it.x, it.y, w, h, it.rotation, 1);
            auto at = [&](int x, int y, double& v, double& a) {   // the upright picture's point: its value and how much it covers
                x -= dr.x0; y -= dr.y0;
                if (x < 0 || y < 0 || x >= dr.w || y >= dr.h) { v = 0; a = 0; return; }
                v = dr.v[(size_t)y * dr.w + x]; a = dr.a[(size_t)y * dr.w + x] / 255.0;
            };
            for (int py = std::max(0, bb.y0); py < std::min(H, bb.y1); py++)
                for (int px = std::max(0, bb.x0); px < std::min(W, bb.x1); px++) {
                    const double dx = px + 0.5 - cx, dy = py + 0.5 - cy;
                    const double u = dx * cs + dy * sn + w / 2.0 - 0.5, v = -dx * sn + dy * cs + h / 2.0 - 0.5;
                    const int ui = (int)std::floor(u), vi = (int)std::floor(v);
                    const double fu = u - ui, fv = v - vi;
                    double sa = 0, sva = 0;   // between four points, weighted by what each covers
                    for (int k = 0; k < 4; k++) {
                        double val, al;
                        at(ui + (k & 1), vi + (k >> 1), val, al);
                        const double wgt = ((k & 1) ? fu : 1 - fu) * ((k >> 1) ? fv : 1 - fv) * al;
                        sa += wgt; sva += wgt * val;
                    }
                    if (sa <= 1e-6) continue;
                    uint8_t& o = grey[(size_t)py * W + px];
                    o = (uint8_t)std::lround(o + (sva / sa - o) * (op * sa));
                }
            continue;
        }
        const Drawn& dr = p_->drawn(it, W, H, warn);
        for (int y = 0; y < dr.h; y++)
            for (int x = 0; x < dr.w; x++) {
                const int al = dr.a[(size_t)y * dr.w + x];
                if (!al) continue;
                uint8_t& o = grey[(size_t)(y + dr.y0) * W + x + dr.x0];
                o = (uint8_t)std::lround(o + (dr.v[(size_t)y * dr.w + x] - o) * (op * al / 255.0));
            }
    }
}

PaintImage Painter::image(const Doc& d, std::string* warn) {
    std::vector<uint8_t> g;
    render(d, g, warn);
    PaintImage im;
    im.w = std::max(1, d.w); im.h = std::max(1, d.h);
    im.px.resize(g.size());
    for (size_t i = 0; i < g.size(); i++) im.px[i] = g[i] / 255.f;
    return im;
}

void Painter::measure(const Item& it, int& w, int& h) {
    if (it.kind != Item::Text) { w = std::max(1, it.w); h = std::max(1, it.h); return; }
    p_->rend.measure(layerOf(it), w, h);
}

sv::Box Painter::bounds(const Item& it) {
    if (it.kind != Item::Text) return rotBox(it.x, it.y, std::max(1, it.w), std::max(1, it.h), it.rotation);
    return p_->rend.bounds(layerOf(it));
}

void Painter::fitText(Item& it, int maxW) {
    if (it.kind != Item::Text) return;
    sv::Layer l = layerOf(it);
    p_->rend.fitText(l, maxW);
    it.sizePx = l.sizePx;
}

int Painter::hit(const Doc& d, int x, int y) {
    for (int i = (int)d.items.size() - 1; i >= 0; i--) {
        const Item& it = d.items[(size_t)i];
        if (!it.visible || it.locked) continue;
        const sv::Box b = bounds(it);
        if (x >= b.x0 && x < b.x1 && y >= b.y0 && y < b.y1) return i;
    }
    return -1;
}

bool Painter::resize(Doc& d, int w, int h) {
    w = std::max(1, w); h = std::max(1, h);
    if (d.w == w && d.h == h) return false;
    if (d.w <= 0 || d.h <= 0) { d.w = w; d.h = h; return true; }
    const double sx = (double)w / d.w, sy = (double)h / d.h, s = std::min(sx, sy);
    auto sc = [](int v, double f, int lo) { return std::max(lo, (int)std::lround(v * f)); };
    for (Item& y : d.items) {
        int bw = 0, bh = 0;
        measure(y, bw, bh);
        const double cx = (y.x + bw / 2.0) * sx, cy = (y.y + bh / 2.0) * sy;   // the centre keeps its relative place
        if (y.kind == Item::Text) {
            y.sizePx = sc(y.sizePx, s, 4);
            y.outlineW = std::clamp(sc(y.outlineW, s, 1), 1, 8);
        } else if (y.kind == Item::Picture) {
            y.w = sc(y.w, sx, 1); y.h = sc(y.h, sy, 1);   // a picture's box follows the canvas, its picture is fitted anew
            y.borderW = y.borderW > 0 ? sc(y.borderW, s, 1) : 0;
        } else {
            y.w = sc(y.w, s, 1); y.h = sc(y.h, s, 1);
            y.strokeW = std::clamp(sc(y.strokeW, s, 1), 1, 40);
        }
        measure(y, bw, bh);
        y.x = (int)std::lround(cx - bw / 2.0); y.y = (int)std::lround(cy - bh / 2.0);
    }
    d.w = w; d.h = h;
    return true;
}

bool Painter::fitAll(Doc& d) {
    int x0 = 1 << 30, y0 = 1 << 30, x1 = -(1 << 30), y1 = -(1 << 30);
    for (const Item& y : d.items) {
        if (!y.visible) continue;
        const sv::Box b = bounds(y);
        x0 = std::min(x0, b.x0); y0 = std::min(y0, b.y0); x1 = std::max(x1, b.x1); y1 = std::max(y1, b.y1);
    }
    if (x1 <= x0 || y1 <= y0 || d.w <= 0 || d.h <= 0) return false;
    const double k = std::min(0.94 * d.w / (x1 - x0), 0.94 * d.h / (y1 - y0));
    const double ux = (x0 + x1) / 2.0, uy = (y0 + y1) / 2.0;
    auto sc = [&](int v, int lo) { return std::max(lo, (int)std::lround(v * k)); };
    const std::string before = toJson(d);
    for (Item& y : d.items) {
        if (!y.visible) continue;
        int bw = 0, bh = 0;
        measure(y, bw, bh);
        const double cx = d.w / 2.0 + (y.x + bw / 2.0 - ux) * k, cy = d.h / 2.0 + (y.y + bh / 2.0 - uy) * k;
        if (y.kind == Item::Text) {
            y.sizePx = sc(y.sizePx, 4);
            y.outlineW = std::clamp(sc(y.outlineW, 1), 1, 8);
        } else {
            y.w = sc(y.w, 1); y.h = sc(y.h, 1);
            if (y.kind == Item::Shape) y.strokeW = std::clamp(sc(y.strokeW, 1), 1, 40);
            else if (y.borderW > 0) y.borderW = sc(y.borderW, 1);
        }
        measure(y, bw, bh);
        y.x = (int)std::lround(cx - bw / 2.0); y.y = (int)std::lround(cy - bh / 2.0);
    }
    return toJson(d) != before;
}

bool Painter::pictureSize(const std::string& path, int quarterTurns, int& w, int& h) { return p_->rend.pictureSize(path, quarterTurns, w, h); }

void Painter::clearCaches() { p_->kept.clear(); p_->rend.clearCaches(); }

// ---- ready-made pictures ----
const char* templateName(int which) {
    static const char* n[] = {"Happy New Year", "Merry Christmas", "CQ card", "73", "Empty"};
    return which >= 0 && which < kTemplateCount ? n[which] : "";
}

Doc templateDoc(Painter& p, int which, int W, int H, int year, const std::string& boldFont) {
    Doc d;
    d.w = W = std::max(8, W); d.h = H = std::max(8, H);
    d.background = 0;
    // a text centred on (cx, cy), fractions of the picture: hFrac of its height tall, no wider than wFrac of its width
    auto text = [&](const std::string& t, double cx, double cy, double hFrac, double wFrac) {
        Item y = textItem(t, std::max(8, (int)(H * hFrac)));
        y.fontPath = boldFont;
        p.fitText(y, (int)(W * wFrac));
        int tw = 0, th = 0;
        p.measure(y, tw, th);
        y.x = (int)std::lround(W * cx - tw / 2.0); y.y = (int)std::lround(H * cy - th / 2.0);
        d.items.push_back(y);
    };
    // a shape centred on (cx, cy), `size` of the picture's smaller side across
    auto shape = [&](int k, double cx, double cy, double size, bool filled = true, double aspect = 1) {
        const int s = std::max(6, (int)(std::min(W, H) * size)), sw = std::max(4, (int)(s * aspect));
        d.items.push_back(shapeItem(k, (int)std::lround(W * cx - sw / 2.0), (int)std::lround(H * cy - s / 2.0), sw, s, 255, filled));
    };
    if (which == 0) {
        shape(Item::Burst, 0.12, 0.2, 0.36);
        shape(Item::Burst, 0.88, 0.24, 0.42);
        shape(Item::Burst, 0.1, 0.78, 0.26);
        shape(Item::Burst, 0.9, 0.8, 0.3);
        text("HAPPY", 0.5, 0.15, 0.24, 0.5);
        text("NEW YEAR", 0.5, 0.42, 0.26, 0.74);
        text(std::to_string(year), 0.5, 0.68, 0.24, 0.5);
        text("{mycall}", 0.5, 0.9, 0.16, 0.5);
    } else if (which == 1) {
        shape(Item::Tree, 0.14, 0.58, 0.72, true, 0.7);
        shape(Item::Star, 0.14, 0.13, 0.2);
        shape(Item::Snowflake, 0.88, 0.2, 0.3);
        shape(Item::Snowflake, 0.9, 0.78, 0.24);
        shape(Item::Snowflake, 0.34, 0.14, 0.18);
        text("MERRY", 0.6, 0.22, 0.24, 0.42);
        text("CHRISTMAS", 0.6, 0.5, 0.24, 0.6);
        text("{mycall}", 0.6, 0.8, 0.18, 0.5);
    } else if (which == 2) {
        d.items.push_back(shapeItem(Item::Rect, 1, 1, W - 2, H - 2, 255, false));
        d.items.back().strokeW = std::max(2, std::min(W, H) / 40);
        text("CQ CQ CQ", 0.5, 0.22, 0.26, 0.8);
        text("DE {mycall}", 0.5, 0.52, 0.28, 0.86);
        text("{grid}", 0.5, 0.82, 0.18, 0.5);
    } else if (which == 3) {
        shape(Item::Heart, 0.16, 0.5, 0.5);
        shape(Item::Heart, 0.84, 0.5, 0.5);
        text("73", 0.5, 0.3, 0.44, 0.4);
        text("DE {mycall}", 0.5, 0.76, 0.2, 0.5);
    }
    return d;
}

// ---- undo ----
void History::note(const Doc& d) {
    const std::string j = toJson(d);
    if (j == cur_) return;
    if (!cur_.empty()) {
        past_.push_back(cur_);
        if (past_.size() > 100) past_.erase(past_.begin());
    }
    cur_ = j;
    future_.clear();
}

bool History::step(std::vector<std::string>& from, std::vector<std::string>& to, Doc& d) {
    if (from.empty()) return false;
    Doc x;
    std::string err;
    if (!fromJson(from.back(), x, err)) { from.pop_back(); return false; }
    to.push_back(cur_);
    cur_ = from.back();
    from.pop_back();
    d = std::move(x);
    return true;
}

bool History::undo(Doc& d) { return step(past_, future_, d); }
bool History::redo(Doc& d) { return step(future_, past_, d); }

}  // namespace dect2::painted
