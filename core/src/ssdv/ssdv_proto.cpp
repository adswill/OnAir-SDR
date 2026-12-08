// SSDV packet check, picture assembly and the test-signal side, see ssdv_proto.h. Uses stb_image / stb_image_write.
#include "dect2/ssdv/ssdv_proto.h"
#include "ssdv_jpeg.h"
#include "ssdv_rs.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>

#define STB_IMAGE_IMPLEMENTATION
#define STBI_ONLY_JPEG
#define STBI_ONLY_GIF   // also used by decodePicture (hdr_maps.cpp): HD Radio pictures are PNG, JPEG or GIF
#define STBI_NO_STDIO
#define STBI_NO_LINEAR
#define STBI_NO_HDR
#include "../../../third_party/stb/stb_image.h"
#define STB_IMAGE_WRITE_IMPLEMENTATION
#define STBI_WRITE_NO_STDIO
#include "../../../third_party/stb/stb_image_write.h"

namespace dect2 {
namespace ssdv {

namespace {

// Packet layout: sync, type, callsign (4), image id, packet number (2), width / 16, height / 16, flags, MCU offset, MCU number (2), payload,
// CRC-32 over everything after the sync, and for the normal type 32 Reed-Solomon bytes over the same plus the CRC
constexpr uint8_t kSync = 0x55, kTypeFec = 0x66, kTypeNoFec = 0x67;
constexpr int kHeader = 15, kPayloadFec = 205, kPayloadNoFec = 237;

int payloadSize(const uint8_t* pkt) { return pkt[1] == kTypeNoFec ? kPayloadNoFec : kPayloadFec; }

uint32_t crc32(const uint8_t* d, int n) {
    uint32_t c = 0xFFFFFFFFu;
    for (int i = 0; i < n; i++) {
        c ^= d[i];
        for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1)));
    }
    return ~c;
}

uint32_t be32(const uint8_t* p) { return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3]; }
void putBe32(uint8_t* p, uint32_t v) { p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16); p[2] = (uint8_t)(v >> 8); p[3] = (uint8_t)v; }

bool crcGood(const uint8_t* pkt) {
    const int end = kHeader + payloadSize(pkt);
    return crc32(pkt + 1, end - 1) == be32(pkt + end) && pkt[9] && pkt[10];
}

// Callsign: up to six characters in base 40, the first one in the lowest digit; 0 is '-', 1 .. 10 the digits, 14 .. 39 the letters
uint32_t packCall(const std::string& call) {
    uint32_t v = 0;
    for (int i = (int)std::min<size_t>(call.size(), 6) - 1; i >= 0; i--) {
        const char c = call[(size_t)i];
        int d = 0;
        if (c >= '0' && c <= '9') d = c - '0' + 1;
        else if (c >= 'A' && c <= 'Z') d = c - 'A' + 14;
        else if (c >= 'a' && c <= 'z') d = c - 'a' + 14;
        v = v * 40 + (uint32_t)d;
    }
    return v;
}

std::string unpackCall(uint32_t v) {
    std::string s;
    for (; v && s.size() < 6; v /= 40) {
        const int d = (int)(v % 40);
        s += d >= 14 ? (char)('A' + d - 14) : d >= 1 && d <= 10 ? (char)('0' + d - 1) : '-';
    }
    return s;
}

} // namespace

Info header(const uint8_t* p) {
    Info i;
    i.type = p[1] == kTypeNoFec ? 1 : 0;
    i.call = unpackCall(be32(p + 2));
    i.imageId = p[6];
    i.packetId = (p[7] << 8) | p[8];
    i.width = p[9] * 16; i.height = p[10] * 16;
    i.quality = ((p[11] >> 3) & 7) ^ 4;
    i.eoi = (p[11] & 4) != 0;
    i.mcuMode = p[11] & 3;
    i.mcuOffset = p[12];
    i.mcuId = (p[13] << 8) | p[14];
    i.mcuCount = (i.width / (8 * lumaH(i.mcuMode))) * (i.height / (8 * lumaV(i.mcuMode)));
    return i;
}

bool check(uint8_t* pkt, int* rsErrors, Info* info) {
    uint8_t c[kPktSize];
    std::memcpy(c, pkt, kPktSize);
    c[0] = kSync;
    int errors = 0;
    if (!(c[1] == kTypeNoFec && crcGood(c))) {
        errors = rsCorrect(c + 1);
        if (errors < 0 || c[1] != kTypeFec || !crcGood(c)) return false;
    }
    std::memcpy(pkt, c, kPktSize);
    if (rsErrors) *rsErrors = errors;
    if (info) *info = header(pkt);
    return true;
}

bool Assembler::add(const uint8_t* pkt) {
    const Info i = header(pkt);
    if (pk_.count(i.packetId)) return false;
    std::array<uint8_t, kPktSize> a;
    std::memcpy(a.data(), pkt, kPktSize);
    pk_[i.packetId] = a;
    w_ = i.width; h_ = i.height; q_ = i.quality; mcuCount_ = i.mcuCount;
    if (i.eoi) eoiId_ = i.packetId;
    return true;
}

bool Assembler::complete() const { return eoiId_ >= 0 && missing() == 0; }

int Assembler::missing() const {
    if (pk_.empty()) return 0;
    const int last = eoiId_ >= 0 ? eoiId_ : pk_.rbegin()->first;
    return last + 1 - (int)std::count_if(pk_.begin(), pk_.end(), [&](const auto& kv) { return kv.first <= last; });
}

std::vector<std::pair<int, int>> Assembler::gapMcus() const {
    std::vector<std::pair<int, int>> v;
    if (pk_.empty() || mcuCount_ <= 0) return v;
    auto mcu = [](const std::array<uint8_t, kPktSize>& p) { return ((int)p[13] << 8) | p[14]; };   // the first MCU that starts in the packet; 0xFFFF: none
    int prevId = -1, lastMcu = 0;
    for (const auto& kv : pk_) {
        const int m = mcu(kv.second);
        if (kv.first != prevId + 1 && m != 0xFFFF && m > lastMcu) v.push_back({lastMcu, m - 1});
        if (m != 0xFFFF) lastMcu = m;
        prevId = kv.first;
    }
    if (eoiId_ < 0 || prevId != eoiId_) { if (lastMcu < mcuCount_ - 1) v.push_back({lastMcu, mcuCount_ - 1}); }
    return v;
}

int fillGaps(Rgb& im, const std::vector<std::pair<int, int>>& gaps, int mcu) {
    if (im.w <= 0 || im.h <= 0 || mcu <= 0) return 0;
    const int cols = im.w / mcu, rows = im.h / mcu;
    std::vector<char> hole((size_t)rows * cols, 0);
    int n = 0;
    auto at = [&](int x, int y) { return &im.rgb[((size_t)y * im.w + x) * 3]; };
    for (const auto& g : gaps) for (int m = g.first; m <= g.second && m < rows * cols; m++) {
        if (m < 0) continue;
        const int cx = m % cols, cy = m / cols;
        // only what the decoder really left empty: flat (a damaged neighbour keeps its detail)
        double sum = 0, sq = 0; int c = 0;
        for (int y = cy * mcu; y < (cy + 1) * mcu; y++) for (int x = cx * mcu; x < (cx + 1) * mcu; x++) { const uint8_t* p = at(x, y); const double v = 0.3 * p[0] + 0.6 * p[1] + 0.1 * p[2]; sum += v; sq += v * v; c++; }
        const double var = sq / c - (sum / c) * (sum / c);
        if (var < 9.0) { hole[(size_t)cy * cols + cx] = 1; n++; }
    }
    for (int cx = 0; cx < cols; cx++) for (int cy = 0; cy < rows; cy++) {
        if (!hole[(size_t)cy * cols + cx]) continue;
        int top = cy; while (top >= 0 && hole[(size_t)top * cols + cx]) top--;
        int bot = cy; while (bot < rows && hole[(size_t)bot * cols + cx]) bot++;
        for (int x = cx * mcu; x < (cx + 1) * mcu; x++) for (int y = cy * mcu; y < (cy + 1) * mcu; y++) {
            const int y0 = top >= 0 ? (top + 1) * mcu - 1 : -1, y1 = bot < rows ? bot * mcu : -1;
            uint8_t* p = at(x, y);
            for (int k = 0; k < 3; k++) {
                if (y0 >= 0 && y1 >= 0) { const double f = (double)(y - y0) / (y1 - y0); p[k] = (uint8_t)std::lround(at(x, y0)[k] * (1 - f) + at(x, y1)[k] * f); }
                else if (y0 >= 0) p[k] = at(x, y0)[k];
                else if (y1 >= 0) p[k] = at(x, y1)[k];
            }
        }
    }
    return n;
}

// The packets of an unbroken run of packet numbers form one bit stream. Decoding starts at the first MCU that begins in the run, and at the
// first MCU of every packet the stream is on a byte boundary and the DC prediction starts from zero. What no run covers stays grey.
std::vector<uint8_t> Assembler::jpeg() const {
    if (pk_.empty()) return {};
    const Info first = header(pk_.begin()->second.data());
    const int mode = first.mcuMode, count = first.mcuCount, luma = lumaH(mode) * lumaV(mode), per = luma + 2;
    if (count <= 0 || count > 0xFFFF) return {};

    std::vector<uint8_t> out = jpegHeaders(first.width, first.height, mode, first.quality);
    BitWriter w;
    w.stuff = true;
    int done = 0, dcOut[3] = {};
    auto emit = [&](const Block* mcu) {   // DC absolute in, differences out
        for (int k = 0; k < per; k++) {
            const int c = k < luma ? 0 : k - luma + 1;
            Block b = mcu[k];
            b[0] = std::min(2047, std::max(-2047, mcu[k][0] - dcOut[c]));
            dcOut[c] += b[0];
            writeBlock(w, standardTables(c != 0), b);
        }
        done++;
    };
    const std::vector<Block> grey((size_t)per, Block{});

    for (auto it = pk_.begin(); it != pk_.end();) {
        std::vector<uint8_t> stream;
        std::map<int, size_t> starts;   // MCU number -> byte of the stream
        for (int id = it->first; it != pk_.end() && it->first == id; ++it, ++id) {
            const uint8_t* p = it->second.data();
            const Info i = header(p);
            if (i.width != first.width || i.height != first.height || i.mcuMode != mode || i.quality != first.quality) break;
            if (i.mcuId != 0xFFFF && i.mcuOffset < payloadSize(p)) starts[i.mcuId] = stream.size() + (size_t)i.mcuOffset;
            stream.insert(stream.end(), p + kHeader, p + kHeader + payloadSize(p));
        }
        if (it != pk_.end()) {   // a packet that does not belong to this picture is passed over
            const Info i = header(it->second.data());
            if (i.width != first.width || i.height != first.height || i.mcuMode != mode || i.quality != first.quality) ++it;
        }
        auto s = starts.lower_bound(done);
        if (s == starts.end() || s->first >= count) continue;
        while (done < s->first) emit(grey.data());

        BitReader r{stream.data(), stream.size(), s->second * 8};
        int dc[3] = {};
        std::vector<Block> mcu((size_t)per);
        while (done < count) {
            const auto here = starts.find(done);
            if (here != starts.end()) { r.pos = here->second * 8; dc[0] = dc[1] = dc[2] = 0; }
            bool ok = true;
            for (int k = 0; k < per && ok; k++) {
                const int c = k < luma ? 0 : k - luma + 1;
                const Tables t = standardTables(c != 0);
                ok = readBlock(r, *t.dc, *t.ac, mcu[(size_t)k]);
                dc[c] = std::min(2047, std::max(-2047, dc[c] + mcu[(size_t)k][0]));
                mcu[(size_t)k][0] = dc[c];
            }
            if (!ok) break;
            emit(mcu.data());
        }
    }
    while (done < count) emit(grey.data());
    w.align();
    out.insert(out.end(), w.out.begin(), w.out.end());
    out.push_back(0xFF); out.push_back(0xD9);
    return out;
}

bool decodeJpeg(const uint8_t* data, size_t n, Rgb& o) {
    int w = 0, h = 0, c = 0;
    unsigned char* px = stbi_load_from_memory(data, (int)n, &w, &h, &c, 3);
    if (!px) return false;
    o.w = w; o.h = h;
    o.rgb.assign(px, px + (size_t)w * h * 3);
    stbi_image_free(px);
    return true;
}

static void jpegSink(void* ctx, void* data, int size) {
    auto* v = static_cast<std::vector<uint8_t>*>(ctx);
    v->insert(v->end(), (uint8_t*)data, (uint8_t*)data + size);
}

std::vector<uint8_t> testJpeg(int w, int h) {
    std::vector<uint8_t> px((size_t)w * h * 3);
    for (int y = 0; y < h; y++)
        for (int x = 0; x < w; x++) {
            uint8_t* p = &px[((size_t)y * w + x) * 3];
            p[0] = (uint8_t)(255 * x / (w - 1)); p[1] = (uint8_t)(255 * y / (h - 1)); p[2] = (uint8_t)(128 + 100 * std::sin(0.3 * x) * std::cos(0.25 * y));
            const double dx = x - 0.65 * w, dy = y - 0.4 * h;
            if (dx * dx + dy * dy < (0.2 * h) * (0.2 * h)) { p[0] = 250; p[1] = 230; p[2] = 40; }
            if (x > w / 8 && x < w / 4 && y > h / 2 && y < h * 7 / 8) { p[0] = 20; p[1] = 40; p[2] = 200; }
        }
    std::vector<uint8_t> out;
    stbi_write_jpg_to_func(jpegSink, &out, w, h, 3, px.data(), 80);
    return out;
}

// The source coefficients are quantised again with the tables of the quality level and written with the standard Huffman tables. An MCU may
// run over into the next packet; the first one that begins in a packet is aligned to a byte and has its DC terms in full.
std::vector<std::array<uint8_t, kPktSize>> encodePackets(const std::vector<uint8_t>& jpeg, const std::string& call, int imageId, int quality, bool noFec) {
    std::vector<std::array<uint8_t, kPktSize>> out;
    Source src;
    if (!readJpeg(jpeg.data(), jpeg.size(), src)) return out;
    quality = std::min(7, std::max(0, quality));
    const int luma = lumaH(src.mode) * lumaV(src.mode), per = luma + 2, count = (int)src.blocks.size() / per;
    const int size = noFec ? kPayloadNoFec : kPayloadFec;
    const std::array<uint8_t, 64> q[2] = {quantTable(quality, false), quantTable(quality, true)};

    BitWriter w;
    std::map<int, std::pair<int, int>> starts;   // packet -> offset, MCU
    int dc[3] = {};
    for (int m = 0; m < count; m++) {
        const bool fresh = starts.empty() || starts.rbegin()->first < (int)(w.out.size() / (size_t)size);
        if (fresh) {
            w.align();
            starts[(int)(w.out.size() / (size_t)size)] = {(int)(w.out.size() % (size_t)size), m};
            dc[0] = dc[1] = dc[2] = 0;
        }
        for (int k = 0; k < per; k++) {
            const int c = k < luma ? 0 : k - luma + 1;
            const Block& in = src.blocks[(size_t)m * per + k];
            Block b;
            for (int i = 0; i < 64; i++) {
                const int step = q[c ? 1 : 0][(size_t)i];
                const int level = std::min(1023, (std::abs(in[i]) + step / 2) / step);   // nearest, halves away from zero
                b[i] = in[i] < 0 ? -level : level;
            }
            const int abs = b[0];
            b[0] -= dc[c];
            dc[c] = abs;
            writeBlock(w, standardTables(c != 0), b);
        }
    }
    w.align();

    const int packets = (int)((w.out.size() + (size_t)size - 1) / (size_t)size);
    if (packets > 0x10000) return out;
    // what is left of the last payload is filled with the CCSDS pseudo-random sequence, so the signal keeps its transitions
    unsigned lfsr = 0xFF;
    while (w.out.size() < (size_t)packets * size) {
        unsigned byte = 0;
        for (int i = 0; i < 8; i++) {
            byte = (byte << 1) | (lfsr >> 7);
            lfsr = ((lfsr << 1) | (((lfsr >> 7) ^ (lfsr >> 4) ^ (lfsr >> 2) ^ lfsr) & 1)) & 0xFF;
        }
        w.out.push_back((uint8_t)byte);
    }
    const uint32_t cs = packCall(call);
    for (int n = 0; n < packets; n++) {
        std::array<uint8_t, kPktSize> p{};
        const auto s = starts.find(n);
        const int offset = s == starts.end() ? 0xFF : s->second.first;
        const int mcu = s == starts.end() ? 0xFFFF : s->second.second;
        p[0] = kSync;
        p[1] = noFec ? kTypeNoFec : kTypeFec;
        putBe32(&p[2], cs);
        p[6] = (uint8_t)imageId;
        p[7] = (uint8_t)(n >> 8); p[8] = (uint8_t)n;
        p[9] = (uint8_t)(src.width / 16); p[10] = (uint8_t)(src.height / 16);
        p[11] = (uint8_t)((((quality ^ 4) & 7) << 3) | (n + 1 == packets ? 4 : 0) | src.mode);
        p[12] = (uint8_t)offset;
        p[13] = (uint8_t)(mcu >> 8); p[14] = (uint8_t)mcu;
        std::memcpy(&p[kHeader], &w.out[(size_t)n * size], (size_t)size);
        putBe32(&p[kHeader + size], crc32(&p[1], kHeader + size - 1));
        if (!noFec) rsParity(&p[1], &p[1 + kRsData]);
        out.push_back(p);
    }
    return out;
}

} // namespace ssdv
} // namespace dect2
