// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/tv/videogen_overlay.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <locale>
#include <map>
#include <sstream>
#include <utility>

#include "dect2/common/diag.h"
#include "dect2/common/png.h"
#include "dect2/common/u8file.h"

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libswscale/swscale.h>
}

#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#pragma GCC diagnostic ignored "-Wsign-compare"
#pragma GCC diagnostic ignored "-Wtype-limits"
#endif
#define STBTT_STATIC
#define STB_TRUETYPE_IMPLEMENTATION
#include "imstb_truetype.h"
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

namespace dect2::vgen {

namespace {

constexpr size_t kMaxGlyphs = 4096;
constexpr size_t kMaxPictures = 16;
constexpr size_t kMaxScaled = 8;
constexpr size_t kMaxFileBytes = size_t(64) << 20;
constexpr int kMaxSide = 8192;

// A byte that does not start a valid sequence counts as one character.
std::vector<int> codePoints(const std::string& s) {
    std::vector<int> out;
    for (size_t i = 0; i < s.size();) {
        const uint8_t c = uint8_t(s[i]);
        const int n = c < 0x80 ? 1 : (c >> 5) == 6 ? 2 : (c >> 4) == 14 ? 3 : (c >> 3) == 30 ? 4 : 0;
        int cp = n == 1 ? c : n ? c & (0x7F >> n) : 0xFFFD;
        bool ok = n > 0 && i + n <= s.size();
        for (int k = 1; ok && k < n; ++k) {
            const uint8_t d = uint8_t(s[i + k]);
            if ((d & 0xC0) != 0x80) ok = false;
            else cp = (cp << 6) | (d & 0x3F);
        }
        out.push_back(ok ? cp : 0xFFFD);
        i += ok ? size_t(n) : 1;
    }
    return out;
}

std::vector<std::string> splitLines(const std::string& s) {
    std::vector<std::string> out(1);
    for (char c : s) {
        if (c == '\n') out.emplace_back();
        else out.back() += c;
    }
    return out;
}

struct Canvas {
    uint8_t* data;
    int W, H;
};

struct Clip {
    int x0, y0, x1, y1;
};

Clip clipTo(const Rect& r, int W, int H) {
    const auto lim = [](float v, int hi) { return int(std::clamp(v, 0.0f, float(hi))); };
    return {lim(std::floor(r.x), W), lim(std::floor(r.y), H), lim(std::ceil(r.x + r.w), W), lim(std::ceil(r.y + r.h), H)};
}

// Straight-alpha "over".
void over(uint8_t* d, int r, int g, int b, int a) {
    if (a <= 0) return;
    const int keep = (d[3] * (255 - a) + 127) / 255;
    const int outA = a + keep;
    d[0] = uint8_t((r * a + d[0] * keep + outA / 2) / outA);
    d[1] = uint8_t((g * a + d[1] * keep + outA / 2) / outA);
    d[2] = uint8_t((b * a + d[2] * keep + outA / 2) / outA);
    d[3] = uint8_t(outA);
}

struct Picture {
    int w = 0, h = 0;
    std::vector<uint8_t> rgba;    // empty: could not be loaded
};

bool decodeWithFfmpeg(const std::string& path, Picture& out) {
    AVFormatContext* format = nullptr;
    const std::string url = "file:" + path;
    if (avformat_open_input(&format, url.c_str(), nullptr, nullptr) < 0) return false;
    AVCodecContext* ctx = nullptr;
    AVPacket* pkt = av_packet_alloc();
    AVFrame* frame = av_frame_alloc();
    auto run = [&]() {
        if (!pkt || !frame || avformat_find_stream_info(format, nullptr) < 0) return false;
        const int stream = av_find_best_stream(format, AVMEDIA_TYPE_VIDEO, -1, -1, nullptr, 0);
        if (stream < 0) return false;
        const AVCodecParameters* par = format->streams[stream]->codecpar;
        if (par->width > kMaxSide || par->height > kMaxSide) return false;
        const AVCodec* codec = avcodec_find_decoder(par->codec_id);
        if (!codec) return false;
        ctx = avcodec_alloc_context3(codec);
        if (!ctx || avcodec_parameters_to_context(ctx, par) < 0 || avcodec_open2(ctx, codec, nullptr) < 0) return false;

        bool got = false;
        while (!got && av_read_frame(format, pkt) >= 0) {
            if (pkt->stream_index == stream && avcodec_send_packet(ctx, pkt) >= 0)
                got = avcodec_receive_frame(ctx, frame) >= 0;
            av_packet_unref(pkt);
        }
        if (!got) {
            avcodec_send_packet(ctx, nullptr);
            got = avcodec_receive_frame(ctx, frame) >= 0;
        }
        const int w = frame->width, h = frame->height;
        if (!got || w <= 0 || h <= 0 || w > kMaxSide || h > kMaxSide) return false;

        SwsContext* sws = sws_getContext(w, h, AVPixelFormat(frame->format), w, h, AV_PIX_FMT_RGBA, SWS_BILINEAR,
                                         nullptr, nullptr, nullptr);
        if (!sws) return false;
        out.w = w;
        out.h = h;
        out.rgba.resize(size_t(w) * h * 4);
        uint8_t* dst[4] = {out.rgba.data(), nullptr, nullptr, nullptr};
        const int stride[4] = {w * 4, 0, 0, 0};
        sws_scale(sws, frame->data, frame->linesize, 0, h, dst, stride);
        sws_freeContext(sws);
        return true;
    };
    const bool ok = run();
    av_frame_free(&frame);
    av_packet_free(&pkt);
    avcodec_free_context(&ctx);
    avformat_close_input(&format);
    return ok;
}

Picture loadPicture(const std::string& path) {
    std::vector<uint8_t> file;
    if (FILE* f = u8fopen(path, "rb")) {
        uint8_t buf[65536];
        size_t n;
        while (file.size() <= kMaxFileBytes && (n = std::fread(buf, 1, sizeof buf, f)) > 0)
            file.insert(file.end(), buf, buf + n);
        std::fclose(f);
    }
    if (file.empty()) {
        DIAG_DEBUG(390907, "The overlay picture file is missing or empty: %s.", path.c_str());
        return {};
    }
    Picture p;
    if (file.size() <= kMaxFileBytes && decodePng(file.data(), file.size(), p.w, p.h, p.rgba) && p.w > 0 && p.h > 0 &&
        p.w <= kMaxSide && p.h <= kMaxSide && p.rgba.size() >= size_t(p.w) * p.h * 4)
        return p;
    p = {};
    if (!decodeWithFfmpeg(path, p)) {
        DIAG_DEBUG(575313, "FFmpeg cannot open the overlay picture: %s.", path.c_str());
        return {};
    }
    return p;
}

// Area filter on premultiplied colour, so transparent pixels do not darken the edges. The result has straight alpha.
Picture scalePicture(const Picture& src, int dw, int dh) {
    Picture out;
    out.w = dw;
    out.h = dh;
    out.rgba.assign(size_t(dw) * dh * 4, 0);
    const double sx = double(src.w) / dw, sy = double(src.h) / dh;
    for (int y = 0; y < dh; ++y) {
        const double top = y * sy, bottom = std::min<double>((y + 1) * sy, src.h);
        for (int x = 0; x < dw; ++x) {
            const double left = x * sx, right = std::min<double>((x + 1) * sx, src.w);
            double r = 0, g = 0, b = 0, a = 0, area = 0;
            for (int j = int(top); j < bottom; ++j) {
                const double hy = std::min<double>(j + 1, bottom) - std::max<double>(j, top);
                for (int i = int(left); i < right; ++i) {
                    const double wt = hy * (std::min<double>(i + 1, right) - std::max<double>(i, left));
                    const uint8_t* s = &src.rgba[(size_t(j) * src.w + i) * 4];
                    const double wa = wt * s[3];
                    r += wa * s[0];
                    g += wa * s[1];
                    b += wa * s[2];
                    a += wa;
                    area += wt;
                }
            }
            if (a <= 0 || area <= 0) continue;
            uint8_t* d = &out.rgba[(size_t(y) * dw + x) * 4];
            d[0] = uint8_t(std::lround(r / a));
            d[1] = uint8_t(std::lround(g / a));
            d[2] = uint8_t(std::lround(b / a));
            d[3] = uint8_t(std::lround(a / area));
        }
    }
    return out;
}

struct Glyph {
    int w = 0, h = 0, x = 0, y = 0;
    std::vector<uint8_t> coverage;
};

std::string escapeText(const std::string& s) {
    std::string out;
    for (char c : s) {
        if (c == '\\') out += "\\\\";
        else if (c == '\n') out += "\\n";
        else out += c;
    }
    return out;
}

std::string unescapeText(const std::string& s) {
    std::string out;
    for (size_t i = 0; i < s.size(); ++i) {
        if (s[i] == '\\' && i + 1 < s.size()) {
            const char c = s[++i];
            out += c == 'n' ? '\n' : c;
        } else {
            out += s[i];
        }
    }
    return out;
}

} // namespace

struct OverlayRenderer::Impl {
    std::shared_ptr<const std::vector<uint8_t>> font;
    stbtt_fontinfo info{};
    std::map<std::pair<int, float>, Glyph> glyphs;
    std::map<std::string, Picture> pictures;    // failures are kept too, so a bad file is read once
    std::map<std::pair<std::string, std::pair<int, int>>, Picture> scaled;

    void metrics(float px, float& ascent, float& line) const {
        ascent = px;
        line = 1.2f * px;
        if (!font) return;
        int a = 0, d = 0, gap = 0;
        stbtt_GetFontVMetrics(&info, &a, &d, &gap);
        const float s = stbtt_ScaleForMappingEmToPixels(&info, px);
        ascent = a * s;
        line = (a - d + gap) * s;
    }

    float width(const std::string& text, float px) const {
        const std::vector<int> cps = codePoints(text);
        if (!font) return 0.55f * px * cps.size();
        const float s = stbtt_ScaleForMappingEmToPixels(&info, px);
        float w = 0;
        for (size_t i = 0; i < cps.size(); ++i) {
            int advance = 0, bearing = 0;
            stbtt_GetCodepointHMetrics(&info, cps[i], &advance, &bearing);
            if (i + 1 < cps.size()) advance += stbtt_GetCodepointKernAdvance(&info, cps[i], cps[i + 1]);
            w += advance * s;
        }
        return w;
    }

    const Glyph& glyph(int cp, float px) {
        const auto key = std::make_pair(cp, px);
        const auto it = glyphs.find(key);
        if (it != glyphs.end()) return it->second;
        if (glyphs.size() >= kMaxGlyphs) glyphs.clear();
        Glyph g;
        const float s = stbtt_ScaleForMappingEmToPixels(&info, px);
        if (unsigned char* bits = stbtt_GetCodepointBitmap(&info, s, s, cp, &g.w, &g.h, &g.x, &g.y)) {
            g.coverage.assign(bits, bits + size_t(g.w) * g.h);
            stbtt_FreeBitmap(bits, nullptr);
        } else {
            g.w = g.h = 0;
        }
        return glyphs.emplace(key, std::move(g)).first->second;
    }

    void drawLine(Canvas& c, const Clip& clip, const std::string& text, float left, float baseline, float px, uint32_t color) {
        if (!font) return;
        const int r = color & 0xFF, g = (color >> 8) & 0xFF, b = (color >> 16) & 0xFF, a = color >> 24;
        const float s = stbtt_ScaleForMappingEmToPixels(&info, px);
        const std::vector<int> cps = codePoints(text);
        float pen = left;
        const int base = int(std::lround(baseline));
        for (size_t i = 0; i < cps.size(); ++i) {
            if (pen > clip.x1 + px) break;
            if (pen > clip.x0 - 4 * px) {
                const Glyph& gl = glyph(cps[i], px);
                const int gx = int(std::lround(pen)) + gl.x, gy = base + gl.y;
                for (int y = std::max(gy, clip.y0); y < std::min(gy + gl.h, clip.y1); ++y)
                    for (int x = std::max(gx, clip.x0); x < std::min(gx + gl.w, clip.x1); ++x) {
                        const int cov = gl.coverage[size_t(y - gy) * gl.w + (x - gx)];
                        over(c.data + (size_t(y) * c.W + x) * 4, r, g, b, (cov * a + 127) / 255);
                    }
            }
            int advance = 0, bearing = 0;
            stbtt_GetCodepointHMetrics(&info, cps[i], &advance, &bearing);
            if (i + 1 < cps.size()) advance += stbtt_GetCodepointKernAdvance(&info, cps[i], cps[i + 1]);
            pen += advance * s;
        }
    }

    void drawLogo(Canvas& c, const std::string& path, const Rect& box) {
        if (path.empty()) return;
        auto src = pictures.find(path);
        if (src == pictures.end()) {
            if (pictures.size() >= kMaxPictures) pictures.clear();
            src = pictures.emplace(path, loadPicture(path)).first;
        }
        const Picture& p = src->second;
        if (p.rgba.empty() || box.w < 1 || box.h < 1) return;
        const float fit = std::min(box.w / p.w, box.h / p.h);
        const int dw = std::clamp(int(std::lround(p.w * fit)), 1, kMaxSide);
        const int dh = std::clamp(int(std::lround(p.h * fit)), 1, kMaxSide);
        const auto key = std::make_pair(path, std::make_pair(dw, dh));
        auto it = scaled.find(key);
        if (it == scaled.end()) {
            if (scaled.size() >= kMaxScaled) scaled.clear();
            it = scaled.emplace(key, scalePicture(p, dw, dh)).first;
        }
        const Picture& s = it->second;
        const int ox = int(std::lround(box.x + (box.w - dw) / 2)), oy = int(std::lround(box.y + (box.h - dh) / 2));
        for (int y = std::max(oy, 0); y < std::min(oy + dh, c.H); ++y)
            for (int x = std::max(ox, 0); x < std::min(ox + dw, c.W); ++x) {
                const uint8_t* q = &s.rgba[(size_t(y - oy) * dw + (x - ox)) * 4];
                over(c.data + (size_t(y) * c.W + x) * 4, q[0], q[1], q[2], q[3]);
            }
    }
};

OverlayRenderer::OverlayRenderer() : impl_(std::make_unique<Impl>()) {}
OverlayRenderer::~OverlayRenderer() = default;

bool OverlayRenderer::setFont(std::shared_ptr<const std::vector<uint8_t>> ttf) {
    impl_->glyphs.clear();
    impl_->font.reset();
    bool ok = ttf && ttf->size() >= 12;
    if (ok) {
        // The sfnt tags are checked first: stb_truetype trusts its input.
        const uint8_t* d = ttf->data();
        ok = !std::memcmp(d, "\0\1\0\0", 4) || !std::memcmp(d, "true", 4) || !std::memcmp(d, "ttcf", 4) ||
             !std::memcmp(d, "OTTO", 4);
        if (ok) {
            const int offset = stbtt_GetFontOffsetForIndex(d, 0);
            ok = offset >= 0 && stbtt_InitFont(&impl_->info, d, offset);
        }
    }
    if (!ok) {
        DIAG_DEBUG(313899, "The overlay font data cannot be used as a font (%zu bytes).", ttf ? ttf->size() : size_t(0));
        return false;
    }
    impl_->font = std::move(ttf);
    return true;
}

bool OverlayRenderer::hasFont() const { return impl_->font != nullptr; }

std::string OverlayRenderer::blockText(const Block& b, const Settings& s) {
    if (b.kind == BlockKind::Logo) return "";
    if (b.kind != BlockKind::Param) return b.text;
    const std::string value = paramValue(b.param, s);
    return b.text.empty() ? value : b.text + ": " + value;
}

float OverlayRenderer::textWidth(const std::string& utf8, float px) { return impl_->width(utf8, px); }

Rect OverlayRenderer::blockRect(const Block& b, const Settings& s, int W, int H) {
    Rect r{b.x * W, b.y * H, b.w * W, b.h * H};
    if (b.kind == BlockKind::Logo) return r;
    const float pad = std::round(0.25f * b.fontPx);
    float ascent = 0, line = 0;
    impl_->metrics(b.fontPx, ascent, line);
    if (b.kind == BlockKind::Rolling) {
        r.h = line + 2 * pad;
        return r;
    }
    const std::vector<std::string> lines = splitLines(blockText(b, s));
    float widest = b.fontPx;
    for (const std::string& l : lines) widest = std::max(widest, impl_->width(l, b.fontPx));
    r.w = widest + 2 * pad;
    r.h = lines.size() * line + 2 * pad;
    return r;
}

void OverlayRenderer::render(const Layout& layout, const Settings& s, double t, int W, int H, std::vector<uint8_t>& rgba) {
    W = std::max(W, 0);
    H = std::max(H, 0);
    rgba.assign(size_t(W) * H * 4, 0);
    Canvas c{rgba.data(), W, H};
    for (const Block& b : layout.blocks) {
        const Rect r = blockRect(b, s, W, H);
        if (b.kind == BlockKind::Logo) {
            impl_->drawLogo(c, b.text, r);
            continue;
        }
        const Clip clip = clipTo(r, W, H);
        if (b.background)
            for (int y = clip.y0; y < clip.y1; ++y)
                for (int x = clip.x0; x < clip.x1; ++x) over(c.data + (size_t(y) * W + x) * 4, 0, 0, 0, 0x99);

        const float pad = std::round(0.25f * b.fontPx);
        float ascent = 0, line = 0;
        impl_->metrics(b.fontPx, ascent, line);
        const float baseline = r.y + pad + ascent;
        std::string text = blockText(b, s);
        if (b.kind != BlockKind::Rolling) {
            const std::vector<std::string> lines = splitLines(text);
            for (size_t i = 0; i < lines.size(); ++i)
                impl_->drawLine(c, clip, lines[i], r.x + pad, baseline + i * line, b.fontPx, b.color);
            continue;
        }
        std::replace(text.begin(), text.end(), '\n', ' ');
        const size_t count = codePoints(text).size();
        if (!count) continue;
        const double textW = impl_->width(text, b.fontPx);
        const double speed = std::max(0.1f, b.charsPerSec) * textW / count;
        const double period = r.w + textW;
        if (period <= 0) continue;
        double offset = std::fmod(t * speed, period);
        if (offset < 0) offset += period;
        const double left = b.direction == 0 ? r.x - textW + offset : r.x + r.w - offset;
        impl_->drawLine(c, clip, text, float(left), baseline, b.fontPx, b.color);
    }
}

void OverlayRenderer::blendYuv420(const uint8_t* rgba, int W, int H, uint8_t* y, int ys, uint8_t* u, int us, uint8_t* v, int vs) {
    const auto mix = [](int under, int top, int a) { return uint8_t((under * (255 - a) + top * a + 127) / 255); };
    for (int j = 0; j < H; ++j)
        for (int i = 0; i < W; ++i) {
            const uint8_t* p = rgba + (size_t(j) * W + i) * 4;
            if (!p[3]) continue;
            uint8_t& d = y[ptrdiff_t(j) * ys + i];
            d = mix(d, ((66 * p[0] + 129 * p[1] + 25 * p[2] + 128) >> 8) + 16, p[3]);
        }
    for (int j = 0; j < H; j += 2)
        for (int i = 0; i < W; i += 2) {
            int r = 0, g = 0, b = 0, a = 0;
            // On an odd edge the last row or column stands in for the missing one.
            for (int dy = 0; dy < 2; ++dy)
                for (int dx = 0; dx < 2; ++dx) {
                    const uint8_t* p = rgba + (size_t(std::min(j + dy, H - 1)) * W + std::min(i + dx, W - 1)) * 4;
                    r += p[0] * p[3];
                    g += p[1] * p[3];
                    b += p[2] * p[3];
                    a += p[3];
                }
            if (!a) continue;
            r = (r + a / 2) / a;
            g = (g + a / 2) / a;
            b = (b + a / 2) / a;
            const int alpha = (a + 2) / 4;
            uint8_t& du = u[ptrdiff_t(j / 2) * us + i / 2];
            uint8_t& dv = v[ptrdiff_t(j / 2) * vs + i / 2];
            du = mix(du, ((-38 * r - 74 * g + 112 * b + 128) >> 8) + 128, alpha);
            dv = mix(dv, ((112 * r - 94 * g - 18 * b + 128) >> 8) + 128, alpha);
        }
}

std::string saveLayout(const Layout& layout) {
    std::ostringstream o;
    o.imbue(std::locale::classic());
    o.precision(9);
    for (const Block& b : layout.blocks)
        o << "[block]\nkind=" << int(b.kind) << "\nparam=" << int(b.param) << "\ntext=" << escapeText(b.text)
          << "\nx=" << b.x << "\ny=" << b.y << "\nw=" << b.w << "\nh=" << b.h << "\nfont=" << b.fontPx
          << "\ncolor=" << b.color << "\nbg=" << int(b.background) << "\ndir=" << b.direction
          << "\ncps=" << b.charsPerSec << "\n";
    return o.str();
}

Layout loadLayout(const std::string& text) {
    Layout out;
    std::istringstream in(text);
    std::string line;
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line == "[block]") {
            out.blocks.emplace_back();
            continue;
        }
        const size_t eq = line.find('=');
        if (out.blocks.empty() || eq == std::string::npos) continue;
        Block& b = out.blocks.back();
        const std::string k = line.substr(0, eq), v = line.substr(eq + 1);
        std::istringstream num(v);
        num.imbue(std::locale::classic());
        double d = 0;
        if (!(num >> d)) d = 0;
        const auto real = [d](float lo, float hi) { return std::clamp(float(d), lo, hi); };
        const auto whole = [d](int lo, int hi) { return int(std::clamp(d, double(lo), double(hi))); };

        if (k == "kind") b.kind = BlockKind(whole(0, 3));
        else if (k == "param") b.param = Param(whole(0, int(Param::Count) - 1));
        else if (k == "text") b.text = unescapeText(v);
        else if (k == "x") b.x = real(-1, 2);
        else if (k == "y") b.y = real(-1, 2);
        else if (k == "w") b.w = real(0.01f, 1);
        else if (k == "h") b.h = real(0.01f, 1);
        else if (k == "font") b.fontPx = real(6, 200);
        else if (k == "color") b.color = uint32_t(std::clamp(d, 0.0, 4294967295.0));
        else if (k == "bg") b.background = d != 0;
        else if (k == "dir") b.direction = whole(0, 1);
        else if (k == "cps") b.charsPerSec = real(0.1f, 100);
    }
    return out;
}

Rect snapRect(Rect r, const std::vector<Rect>& others, float W, float H, float dist) {
    const auto snap = [dist](float at, const std::vector<float>& targets) {
        float best = at, bestGap = dist;
        for (float t : targets) {
            const float gap = std::fabs(t - at);
            if (gap <= bestGap) {
                best = t;
                bestGap = gap;
            }
        }
        return best;
    };
    std::vector<float> xs{0, W - r.w, (W - r.w) / 2}, ys{0, H - r.h, (H - r.h) / 2};
    for (const Rect& o : others) {
        xs.insert(xs.end(), {o.x, o.x + o.w - r.w, o.x - r.w, o.x + o.w, o.x + (o.w - r.w) / 2});
        ys.insert(ys.end(), {o.y, o.y + o.h - r.h, o.y - r.h, o.y + o.h, o.y + (o.h - r.h) / 2});
    }
    r.x = snap(r.x, xs);
    r.y = snap(r.y, ys);
    return r;
}

} // namespace dect2::vgen
