// CMMB GY/T 220.2 / 220.3 multiplex frame → MPEG-TS (with CLCH NIT/CMCT and ESG SDT/NIT). See cmmb_mfs.h.
#include "dect2/cmmb/cmmb_mfs.h"
#include "dect2/common/crc.h"
#include "dect2/common/inflate.h"
#include "dect2/common/text_charset.h"
#include "dect2/common/xmlmini.h"
#include "dect2/tv/dvb_text.h"
#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <cstring>
#include <vector>

namespace dect2::cmmb {
int cmmbAacCoreSrIdx(int code);
namespace {

uint32_t crc32Mpeg2(const uint8_t* data, size_t n) { return crc::crc32Mpeg2(data, n); }

// GY/Z 234 multiplex-block header CRC: x^8+x^5+x^4+1, init 0, MSB first.
uint8_t crc8Mux(const uint8_t* d, size_t n) { return (uint8_t)crc::msbBytes<8, 0x31>(d, n, 0); }

// Reads past `limit` (in bits) fail: bitPos is pushed past the limit and 0 is returned, so callers
// check `bp > limit` once at the end.
int takeBits(const uint8_t* p, int& bitPos, int nbits, int limit = 0x3FFFFFFF) {
    if (bitPos + nbits > limit) {
        bitPos = limit + 1;
        return 0;
    }
    int v = 0;
    for (int i = 0; i < nbits; i++) {
        const int bi = bitPos++;
        v = (v << 1) | ((p[bi >> 3] >> (7 - (bi & 7))) & 1);
    }
    return v;
}

void putPts(std::vector<uint8_t>& p, int marker, int64_t pts) {
    p.push_back((uint8_t)((marker << 4) | (((pts >> 30) & 7) << 1) | 1));
    p.push_back((uint8_t)((pts >> 22) & 0xFF));
    p.push_back((uint8_t)((((pts >> 15) & 0x7F) << 1) | 1));
    p.push_back((uint8_t)((pts >> 7) & 0xFF));
    p.push_back((uint8_t)(((pts & 0x7F) << 1) | 1));
}

struct MfsHead {
    int total = 0, mfId = -1, payload = 0;
};
MfsHead parseMfs(const uint8_t* p, size_t n) {
    MfsHead h;
    if (n < 9 || p[0] || p[1] || p[2] || p[3] != 1) return h;
    const int hdrLen = p[4];
    if (hdrLen < 12 || hdrLen > 80 || n < (size_t)hdrLen + 4) return h;
    const uint32_t stored = (uint32_t)p[hdrLen] << 24 | (uint32_t)p[hdrLen + 1] << 16 |
                            (uint32_t)p[hdrLen + 2] << 8 | (uint32_t)p[hdrLen + 3];
    if (crc32Mpeg2(p, (size_t)hdrLen) != stored) return h;
    int bp = 40;
    const int lim = hdrLen * 8;
    takeBits(p, bp, 5, lim);
    takeBits(p, bp, 5, lim);
    const int mfId = takeBits(p, bp, 6, lim);
    takeBits(p, bp, 2, lim);
    const int next = takeBits(p, bp, 1, lim);
    takeBits(p, bp, 3, lim);
    takeBits(p, bp, 2, lim);
    for (int i = 0; i < 6; i++) takeBits(p, bp, 4, lim);
    takeBits(p, bp, 4, lim);
    const int nsf = takeBits(p, bp, 4, lim);
    if (nsf < 1 || nsf > 15 || bp > lim) return h;
    int payload = 0;
    for (int s = 0; s < nsf; s++) payload += takeBits(p, bp, 24, lim);
    if (next) takeBits(p, bp, 40, lim);
    if (bp > lim) return h;
    h.total = hdrLen + 4;
    h.mfId = mfId;
    h.payload = payload;
    return h;
}

struct SubHead {
    bool ok = false;
    int headerBytes = 0;   // including CRC
    uint32_t startTime = 0;
    int vidLen = 0, audLen = 0, dataLen = 0;
    int vidAlgo = -1, audAlgo = -1;
    int audSrCode = -1;   // sample-rate code of the first audio stream (-1 = not signalled)
};
SubHead parseSub(const uint8_t* sf, size_t n) {
    SubHead h;
    if (n < 6) return h;
    const int hdrLen = sf[0];
    if (hdrLen < 2 || hdrLen + 4 > (int)n) return h;
    if (crc32Mpeg2(sf, (size_t)hdrLen) !=
        ((uint32_t)sf[hdrLen] << 24 | (uint32_t)sf[hdrLen + 1] << 16 | (uint32_t)sf[hdrLen + 2] << 8 |
         (uint32_t)sf[hdrLen + 3]))
        return h;
    const int flags = sf[1];
    const int startInd = (flags >> 7) & 1, vidInd = (flags >> 6) & 1, audInd = (flags >> 5) & 1;
    const int dataInd = (flags >> 4) & 1, extInd = (flags >> 3) & 1;
    int bp = 16;
    const int lim = hdrLen * 8;
    if (startInd) h.startTime = (uint32_t)takeBits(sf, bp, 32, lim);
    int nVid = 0, nAud = 0;
    if (vidInd) {
        h.vidLen = takeBits(sf, bp, 21, lim);
        nVid = takeBits(sf, bp, 3, lim);
    }
    if (audInd) {
        h.audLen = takeBits(sf, bp, 21, lim);
        nAud = takeBits(sf, bp, 3, lim);
    }
    if (dataInd) {
        h.dataLen = takeBits(sf, bp, 21, lim);
        takeBits(sf, bp, 3, lim);
    }
    if (extInd) {
        for (int i = 0; i < nVid; i++) {
            const int algo = takeBits(sf, bp, 3, lim);
            if (i == 0) h.vidAlgo = algo;
            const int br = takeBits(sf, bp, 1, lim), disp = takeBits(sf, bp, 1, lim), res = takeBits(sf, bp, 1, lim),
                      fr = takeBits(sf, bp, 1, lim);
            takeBits(sf, bp, 1, lim);
            if (br) takeBits(sf, bp, 16, lim);
            if (disp) {
                takeBits(sf, bp, 6, lim);
                takeBits(sf, bp, 6, lim);
                takeBits(sf, bp, 3, lim);
                takeBits(sf, bp, 1, lim);
            }
            if (res) {
                takeBits(sf, bp, 4, lim);
                takeBits(sf, bp, 10, lim);
                takeBits(sf, bp, 10, lim);
            }
            if (fr) {
                takeBits(sf, bp, 4, lim);
                takeBits(sf, bp, 4, lim);
            }
        }
        for (int j = 0; j < nAud; j++) {
            const int algo = takeBits(sf, bp, 4, lim);
            if (j == 0) h.audAlgo = algo;
            const int br = takeBits(sf, bp, 1, lim), sr = takeBits(sf, bp, 1, lim), desc = takeBits(sf, bp, 1, lim);
            takeBits(sf, bp, 1, lim);
            if (br) {
                takeBits(sf, bp, 14, lim);
                takeBits(sf, bp, 2, lim);
            }
            if (sr) {
                const int code = takeBits(sf, bp, 4, lim);
                if (j == 0) h.audSrCode = code;
                takeBits(sf, bp, 4, lim);
            }
            if (desc) takeBits(sf, bp, 24, lim);
        }
    }
    if (bp > lim) {
        h.vidLen = h.audLen = h.dataLen = 0;
        return h;
    }
    h.ok = true;
    h.headerBytes = hdrLen + 4;
    return h;
}

struct VidUnit {
    int len = 0, ftype = 0;
    int64_t pts = -1;   // 90 kHz, -1 unknown
};
bool parseVideoSection(const uint8_t* sec, size_t n, uint32_t startTime, std::vector<VidUnit>& units,
                       std::vector<std::vector<uint8_t>>& parts) {
    if (n < 6) return false;
    int bp = 0;
    const int hlen = takeBits(sec, bp, 12);
    takeBits(sec, bp, 4);
    if (hlen < 2 || hlen + 4 > (int)n) return false;
    if (crc32Mpeg2(sec, (size_t)hlen) !=
        ((uint32_t)sec[hlen] << 24 | (uint32_t)sec[hlen + 1] << 16 | (uint32_t)sec[hlen + 2] << 8 |
         (uint32_t)sec[hlen + 3]))
        return false;
    units.clear();
    while (bp + 24 <= hlen * 8) {
        VidUnit u;
        u.len = takeBits(sec, bp, 16);
        u.ftype = takeBits(sec, bp, 3);
        takeBits(sec, bp, 3);   // stream
        takeBits(sec, bp, 1);   // end
        const int rti = takeBits(sec, bp, 1);
        int rt = 0;
        if (rti) rt = takeBits(sec, bp, 16);
        // GY/T 220.2: times are 1/22500 s → 90 kHz PTS = *4
        u.pts = ((int64_t)startTime + rt) * 4;
        units.push_back(u);
    }
    const uint8_t* payload = sec + hlen + 4;
    size_t off = 0, payN = n - (size_t)hlen - 4;
    parts.clear();
    for (const VidUnit& u : units) {
        if (off + (size_t)u.len > payN) return false;
        parts.emplace_back(payload + off, payload + off + u.len);
        off += (size_t)u.len;
    }
    return true;
}

// Audio section header on this IQ is byte-aligned: unit count, then count × (16-bit length + 8-bit
// flags + 16-bit relative time at 1/22500 s), then CRC-32. Verified on real MF2/MF3: the middle byte
// is constant (0x1F) and the low 16 bits step by 960 (= one HE-AAC AU at 48 kHz). Treating all 24
// bits as relative time pushed audio PTS ~90 s ahead of video (slideshow / A/V −87 s).
struct AudUnit {
    int len = 0;
    int64_t pts = -1;
};
bool parseAudioSection(const uint8_t* sec, size_t n, uint32_t startTime, std::vector<AudUnit>& units,
                       std::vector<std::vector<uint8_t>>& parts) {
    units.clear();
    parts.clear();
    if (n < 6) return false;
    int hlen = -1;
    if (sec[0] >= 1 && sec[0] <= 60) {
        const int trial = 1 + (int)sec[0] * 5;
        if (trial + 4 <= (int)n &&
            crc32Mpeg2(sec, (size_t)trial) ==
                ((uint32_t)sec[trial] << 24 | (uint32_t)sec[trial + 1] << 16 | (uint32_t)sec[trial + 2] << 8 |
                 (uint32_t)sec[trial + 3]))
            hlen = trial;
    }
    if (hlen < 0) {
        for (int trial = 2; trial + 4 <= (int)n && trial < 400; trial++) {
            if (crc32Mpeg2(sec, (size_t)trial) ==
                ((uint32_t)sec[trial] << 24 | (uint32_t)sec[trial + 1] << 16 | (uint32_t)sec[trial + 2] << 8 |
                 (uint32_t)sec[trial + 3])) {
                hlen = trial;
                break;
            }
        }
    }
    if (hlen < 2) return false;
    const int nUnits = (hlen - 1) / 5;
    if (nUnits < 1 || 1 + nUnits * 5 != hlen) return false;
    size_t off = 0;
    const uint8_t* payload = sec + hlen + 4;
    const size_t payN = n - (size_t)hlen - 4;
    for (int i = 0; i < nUnits; i++) {
        const int p = 1 + i * 5;
        AudUnit u;
        u.len = ((int)sec[p] << 8) | sec[p + 1];
        // byte p+2: flags (0x1F on this stream); bytes p+3..p+4: relative time (1/22500 s)
        const uint32_t rt = ((uint32_t)sec[p + 3] << 8) | sec[p + 4];
        u.pts = ((int64_t)startTime + rt) * 4;   // → 90 kHz
        if (off + (size_t)u.len > payN) return false;
        units.push_back(u);
        parts.emplace_back(payload + off, payload + off + u.len);
        off += (size_t)u.len;
    }
    return !units.empty();
}

// ADTS header for one raw AAC/HE-AAC access unit (profile AAC-LC=1; srIdx 6 = 24 kHz HE-AAC core).
// Signalled output rate code (0 8k, 1 22.05k, 2 24k, 3 32k, 4 44.1k, 5 48k) to the ADTS index of the HE-AAC core (half the output rate); anything else keeps the 24 kHz core of a 48 kHz stream.
std::vector<uint8_t> adtsFrame(const uint8_t* au, size_t n, int srIdx, int channels) {
    std::vector<uint8_t> out;
    if (!au || n < 1 || n > 8184) return out;   // the 13 bit ADTS length holds n + 7
    const int full = (int)n + 7;
    out.resize(7 + n);
    out[0] = 0xFF;
    out[1] = 0xF1;
    out[2] = (uint8_t)(((1 & 3) << 6) | ((srIdx & 0xF) << 2) | ((channels >> 2) & 1));
    out[3] = (uint8_t)(((channels & 3) << 6) | ((full >> 11) & 3));
    out[4] = (uint8_t)((full >> 3) & 0xFF);
    out[5] = (uint8_t)(((full & 7) << 5) | 0x1F);
    out[6] = 0xFC;
    std::memcpy(out.data() + 7, au, n);
    return out;
}

// Mode-2 audio RTP payload → one elementary-stream buffer for the TS.
// HE-AAC/AAC (algo 1/2): first byte is an AU length-minus-1 prefix on this stream; rest is the AAC AU.
// DRA (algo 0): GY/Z 234 Annex A 16-bit payload header, then DRA frames (0x7FFF…).
std::vector<uint8_t> audioEsFromMode2(const uint8_t* pay, size_t n, int audAlgo, int srCode) {
    std::vector<uint8_t> out;
    if (!pay || n < 2) return out;
    if (audAlgo == 1 || audAlgo == 2) {
        size_t off = 0;
        // length-minus-1 prefix when it matches the rest of the payload
        if (pay[0] + 1 == (int)n) off = 1;
        if (off >= n) return out;
        // HE-AAC: GY/Z 234 — when the signalled rate is 48 kHz the core is 24 kHz (ADTS idx 6).
        return adtsFrame(pay + off, n - off, cmmbAacCoreSrIdx(srCode), 2);
    }
    if (audAlgo == 0) {
        // Annex A: 2-byte DRA RTP payload header, then DRA frame(s)
        if (n <= 2) return out;
        out.assign(pay + 2, pay + n);
        return out;
    }
    return out;
}

// Mode-2 multiplex blocks → RTP payloads (type 0 = video).
bool muxPayloads(const uint8_t* unit, size_t n, int wantType, std::vector<std::vector<uint8_t>>& out) {
    size_t off = 0;
    while (off + 4 <= n) {
        if (unit[off] != 0x55) {
            const void* p = memchr(unit + off, 0x55, n - off);
            if (!p) break;
            off = (size_t)((const uint8_t*)p - unit);
            continue;
        }
        const uint8_t b1 = unit[off + 1], b2 = unit[off + 2];
        const int typ = (b1 >> 4) & 3;
        const int plen = ((b1 & 0xF) << 8) | b2;
        size_t hdrLen = typ == 2 ? 5 : 4;
        if (off + hdrLen + (size_t)plen > n) break;
        if (crc8Mux(unit + off, hdrLen - 1) != unit[off + hdrLen - 1]) {
            off++;
            continue;
        }
        if (typ == wantType) out.emplace_back(unit + off + hdrLen, unit + off + hdrLen + plen);
        off += hdrLen + (size_t)plen;
    }
    return !out.empty();
}

// RFC 3984 payloads → one Annex-B access unit (AU may contain several NALs).
std::vector<uint8_t> depacketizeH264(const std::vector<std::vector<uint8_t>>& rtp) {
    std::vector<uint8_t> out;
    for (const auto& pay : rtp) {
        if (pay.empty()) continue;
        const int nalType = pay[0] & 0x1F;
        if (nalType <= 23) {
            out.insert(out.end(), {0, 0, 0, 1});
            out.insert(out.end(), pay.begin(), pay.end());
        } else if (nalType == 24) {   // STAP-A
            size_t i = 1;
            while (i + 2 <= pay.size()) {
                const size_t sz = ((size_t)pay[i] << 8) | pay[i + 1];
                i += 2;
                if (i + sz > pay.size()) break;
                out.insert(out.end(), {0, 0, 0, 1});
                out.insert(out.end(), pay.begin() + (long)i, pay.begin() + (long)(i + sz));
                i += sz;
            }
        } else if (nalType == 28 && pay.size() >= 2) {   // FU-A
            const uint8_t fu = pay[1];
            const int s = (fu >> 7) & 1, nt = fu & 0x1F;
            if (s) {
                out.insert(out.end(), {0, 0, 0, 1});
                out.push_back((uint8_t)((pay[0] & 0xE0) | nt));
            }
            out.insert(out.end(), pay.begin() + 2, pay.end());
        }
    }
    return out;
}

std::string toLowerAscii(std::string s) {
    for (char& c : s) {
        if (c >= 'A' && c <= 'Z') c = (char)(c - 'A' + 'a');
    }
    return s;
}

// Clean and UTF-8-safe truncate to at most maxBytes without splitting a multi-byte sequence.
std::string truncateUtf8(const std::string& s, size_t maxBytes) {
    std::string t = dect2::text::clean(s);
    if (t.size() > maxBytes) {
        size_t n = maxBytes;
        while (n > 0 && ((uint8_t)t[n] & 0xC0) == 0x80) n--;
        t.resize(n);
    }
    return t;
}

// DVB UTF-8 text: clean, UTF-8-safe truncate to 240 bytes, and prepend 0x15 when non-ASCII or control-led.
std::string dvbUtf8(const std::string& s) {
    std::string t = truncateUtf8(s, 240);
    if (t.empty()) return t;
    const bool needsPrefix = (uint8_t)t[0] < 0x20 ||
                             std::any_of(t.begin(), t.end(), [](char c) { return (uint8_t)c >= 0x80; });
    if (needsPrefix) t.insert(t.begin(), (char)0x15);
    return t;
}

bool parseSubframeLengths(const uint8_t* mfs, int hdrTotal, std::vector<int>& lens) {
    lens.clear();
    if (hdrTotal < 16) return false;
    int bp = 40;
    const int lim = (hdrTotal - 4) * 8;
    takeBits(mfs, bp, 5, lim);
    takeBits(mfs, bp, 5, lim);
    takeBits(mfs, bp, 6, lim);
    takeBits(mfs, bp, 2, lim);
    const int next = takeBits(mfs, bp, 1, lim);
    takeBits(mfs, bp, 3, lim);
    takeBits(mfs, bp, 2, lim);
    for (int i = 0; i < 6; i++) takeBits(mfs, bp, 4, lim);
    takeBits(mfs, bp, 4, lim);
    const int nsf = takeBits(mfs, bp, 4, lim);
    if (nsf < 1 || nsf > 15 || bp > lim) return false;
    lens.reserve((size_t)nsf);
    for (int s = 0; s < nsf; s++) lens.push_back(takeBits(mfs, bp, 24, lim));
    if (next) takeBits(mfs, bp, 40, lim);
    return bp <= lim;
}

bool parseDecimalServiceId(const std::string& s, int& out) {
    if (s.empty()) return false;
    unsigned long v = 0;
    for (char c : s) {
        if (c < '0' || c > '9') return false;
        v = v * 10 + (unsigned long)(c - '0');
        if (v > 65534) return false;
    }
    if (v < 1) return false;
    out = (int)v;
    return true;
}

bool isPreferredLang(const std::string& lang) {
    const std::string l = toLowerAscii(lang);
    return l.empty() || l == "zho" || l == "zh" || l == "chi" || l == "chs" || l == "cht";
}

bool isGbXmlEncoding(const std::vector<uint8_t>& xmlBytes) {
    const size_t headN = std::min<size_t>(256, xmlBytes.size());
    std::string head = toLowerAscii(std::string((const char*)xmlBytes.data(), headN));
    const size_t endDecl = head.find("?>");
    if (endDecl != std::string::npos) head.resize(endDecl);
    auto isXmlWs = [](char c) { return c == ' ' || c == '\t' || c == '\r' || c == '\n'; };
    size_t pos = 0;
    while ((pos = head.find("encoding", pos)) != std::string::npos) {
        if (pos > 0 && isXmlWs(head[pos - 1])) {
            size_t p = pos + 8;
            while (p < head.size() && isXmlWs(head[p])) p++;
            if (p < head.size() && head[p] == '=') {
                p++;
                while (p < head.size() && isXmlWs(head[p])) p++;
                if (p < head.size() && (head[p] == '"' || head[p] == '\'')) {
                    const char q = head[p++];
                    const size_t close = head.find(q, p);
                    if (close != std::string::npos) {
                        const std::string val = head.substr(p, close - p);
                        return val == "gb2312" || val == "gbk" || val == "gb18030";
                    }
                }
            }
        }
        pos += 8;
    }
    return false;
}

void collectXmlServices(const std::shared_ptr<dect2::XmlNode>& node, int depth,
                        std::vector<std::shared_ptr<dect2::XmlNode>>& out) {
    if (!node || depth > 64) return;
    if (node->local() == "Service") {
        out.push_back(node);
        return;
    }
    for (const auto& c : node->children) collectXmlServices(c, depth + 1, out);
}

} // namespace

int byteInterleaverRowsMode(int interleaveMode, LdpcRate rate) {
    const int idx = std::clamp(interleaveMode, 1, 3) - 1;
    static const int kRows[2][3] = {{72, 144, 288}, {108, 216, 432}};
    return kRows[rate == LdpcRate::ThreeQuarters ? 1 : 0][idx];
}

bool parseClchFrame(const uint8_t* mfs, size_t n, ClchInfo& out) {
    out = {};
    if (!mfs) return false;
    const MfsHead head = parseMfs(mfs, n);
    if (!head.total || head.mfId != 0 || (size_t)head.total + (size_t)head.payload > n) return false;
    std::vector<int> lens;
    if (!parseSubframeLengths(mfs, head.total, lens)) return false;

    size_t off = (size_t)head.total;
    for (int L : lens) {
        if (L < 0 || off + (size_t)L > n) break;
        const uint8_t* t = mfs + off;
        off += (size_t)L;
        if (L < 5 || crc32Mpeg2(t, (size_t)L) != 0) continue;

        const int tid = t[0];
        const int lim = (L - 4) * 8;
        int bp = 8;
        if (tid == 0x01) {   // NIT
            takeBits(t, bp, 4, lim);   // version
            takeBits(t, bp, 4, lim);   // reserved
            takeBits(t, bp, 8, lim);   // MJD+BCD time (40 bits total)
            takeBits(t, bp, 32, lim);
            takeBits(t, bp, 24, lim);  // country
            takeBits(t, bp, 4, lim);   // level
            const int netId = takeBits(t, bp, 12, lim);
            const int nameLen = takeBits(t, bp, 8, lim);
            if (bp > lim || nameLen < 0 || bp + nameLen * 8 > lim) continue;
            std::vector<uint8_t> raw((size_t)nameLen);
            for (int i = 0; i < nameLen; i++) raw[(size_t)i] = (uint8_t)takeBits(t, bp, 8, lim);
            if (bp > lim) continue;
            std::string name;
            if (!raw.empty()) {
                name = dect2::text::clean(dect2::dvbsi::convertCharset("GB2312", raw.data(), (int)raw.size()));
            }
            out.hasNit = true;
            out.networkId = netId;
            out.networkName = std::move(name);
        } else if (tid == 0x02) {   // CMCT
            const int freqNo = takeBits(t, bp, 8, lim);
            const int ver = takeBits(t, bp, 4, lim);
            takeBits(t, bp, 6, lim);
            const int nmf = takeBits(t, bp, 6, lim);
            if (bp > lim) continue;
            std::vector<CmctMf> mfsParsed;
            bool ok = true;
            for (int i = 0; i < nmf; i++) {
                CmctMf mf;
                mf.mfId = takeBits(t, bp, 6, lim);
                const int rsCode = takeBits(t, bp, 2, lim);
                static const RsCode kRsMap[4] = {RsCode::R240, RsCode::R224, RsCode::R192, RsCode::R176};
                mf.rs = kRsMap[rsCode & 3];
                mf.interleave = takeBits(t, bp, 2, lim);
                if (mf.interleave == 0) mf.interleave = 1;
                const int ldpcCode = takeBits(t, bp, 2, lim);
                if (ldpcCode == 0) mf.ldpc = LdpcRate::Half;
                else if (ldpcCode == 1) mf.ldpc = LdpcRate::ThreeQuarters;
                else mf.ldpcValid = false;
                const int modCode = takeBits(t, bp, 2, lim);
                if (modCode == 0) mf.mod = Modulation::Bpsk;
                else if (modCode == 1) mf.mod = Modulation::Qpsk;
                else if (modCode == 2) mf.mod = Modulation::Qam16;
                else mf.modValid = false;
                takeBits(t, bp, 1, lim);
                mf.scrambler = takeBits(t, bp, 3, lim);
                const int nSlots = takeBits(t, bp, 6, lim);
                if (bp > lim) { ok = false; break; }
                for (int j = 0; j < nSlots; j++) {
                    const int s = takeBits(t, bp, 6, lim);
                    takeBits(t, bp, 2, lim);
                    if (bp > lim) { ok = false; break; }
                    if (s >= 0 && s < 40 && std::find(mf.slots.begin(), mf.slots.end(), s) == mf.slots.end()) {
                        mf.slots.push_back(s);
                    }
                }
                if (!ok) break;
                takeBits(t, bp, 4, lim);
                const int nSubs = takeBits(t, bp, 4, lim);
                if (bp > lim) { ok = false; break; }
                for (int j = 0; j < nSubs; j++) {
                    const int sfId = takeBits(t, bp, 4, lim);
                    takeBits(t, bp, 4, lim);
                    const int sid = takeBits(t, bp, 16, lim);
                    if (bp > lim) { ok = false; break; }
                    mf.subframes.push_back({sfId, sid});
                }
                if (!ok) break;
                mfsParsed.push_back(std::move(mf));
            }
            if (ok && bp <= lim) {
                out.hasCmct = true;
                out.freqNo = freqNo;
                out.cmctVersion = ver;
                out.mfs = std::move(mfsParsed);
            }
        }
    }
    return out.hasNit || out.hasCmct;
}

int cmmbAacCoreSrIdx(int code) {
    switch (code) {
    case 2: return 9;    // 24 kHz out, 12 kHz core
    case 3: return 8;    // 32 kHz out, 16 kHz core
    case 4: return 7;    // 44.1 kHz out, 22.05 kHz core
    default: return 6;   // 48 kHz out, 24 kHz core
    }
}
std::vector<uint8_t> cmmbAdtsFrame(const uint8_t* au, size_t n, int srIdx, int channels) { return adtsFrame(au, n, srIdx, channels); }

uint32_t mfsCrc32(const uint8_t* data, size_t n) { return crc32Mpeg2(data, n); }

bool mfsHeaderOk(const uint8_t* p, size_t n, int* mfId, int* headerBytes, int* payloadBytes) {
    const MfsHead h = parseMfs(p, n);
    if (!h.total) return false;
    if (mfId) *mfId = h.mfId;
    if (headerBytes) *headerBytes = h.total;
    if (payloadBytes) *payloadBytes = h.payload;
    return true;
}

void MfsToTs::reset() {
    st_ = {};
    std::fill(cc_, cc_ + 8192, 0);
    patVersion_ = 0;
    pmtVersion_ = 0;
    sdtVersion_ = 0;
    nitVersion_ = 0;
    tsid_ = 1;
    onid_ = 0x434D;
    cmctActive_ = false;
    cmctFreqNo_ = -1;
    tsidGen_ = 0;
    nitNetworkId_ = 0;
    haveNit_ = false;
    networkName_.clear();
    cmctSubs_.clear();
    esgServices_.clear();
    esgBlocks_.clear();
    esgBlockOrder_.clear();
    programs_.clear();
    nextExtraPid_ = 0;
    lastTableAus_ = 0;
}

bool MfsToTs::applyClch(const ClchInfo& info, bool& muxInvalidated) {
    bool changed = false;
    bool nitVersionBumped = false;
    muxInvalidated = false;
    const int incomingNetId = info.hasNit ? (info.networkId > 0 ? info.networkId : 1) : 0;
    const bool netIdChanged = info.hasNit && nitNetworkId_ > 0 && incomingNetId != nitNetworkId_;
    if (info.hasCmct) {
        std::map<int, std::vector<int>> newSubs;
        for (const CmctMf& mf : info.mfs) {
            if (mf.mfId < 1) continue;
            int maxId = 0;
            for (const CmctSubframe& sf : mf.subframes) {
                if (sf.subframeId >= 1 && sf.subframeId <= 15 && sf.subframeId > maxId) maxId = sf.subframeId;
            }
            if (maxId == 0) continue;
            std::vector<int> list((size_t)maxId, 0);
            std::vector<bool> seen((size_t)maxId, false);
            for (const CmctSubframe& sf : mf.subframes) {
                if (sf.subframeId < 1 || sf.subframeId > 15) continue;
                const size_t idx = (size_t)(sf.subframeId - 1);
                if (seen[idx]) list[idx] = -1;   // ambiguous duplicate subframe id
                else {
                    seen[idx] = true;
                    list[idx] = sf.serviceId;
                }
            }
            newSubs[mf.mfId] = std::move(list);
        }
        const int freq = info.freqNo & 0xFF;
        const bool switchingMux = (cmctActive_ && freq != cmctFreqNo_) || netIdChanged;
        if (!cmctActive_ || switchingMux) {
            const bool hadPrograms = !programs_.empty();
            if (switchingMux && cmctActive_ && freq == cmctFreqNo_) {
                tsidGen_ = (tsidGen_ + 1) & 0x0F;
                tsid_ = 0x1000 | (tsidGen_ << 8) | freq;
            } else {
                tsidGen_ = 0;
                tsid_ = 0x1000 | freq;
            }
            cmctActive_ = true;
            cmctFreqNo_ = freq;
            cmctSubs_ = std::move(newSubs);
            programs_.clear();
            nextExtraPid_ = 0;
            if (switchingMux) {
                // Switching to a different multiplex: drop stale NIT, ESG names and partial blocks.
                networkName_.clear();
                nitNetworkId_ = 0;
                haveNit_ = false;
                esgServices_.clear();
                esgBlocks_.clear();
                esgBlockOrder_.clear();
                st_.esgServices = 0;
            }
            patVersion_ = (patVersion_ + 1) & 31;
            pmtVersion_ = (pmtVersion_ + 1) & 31;
            sdtVersion_ = (sdtVersion_ + 1) & 31;
            nitVersion_ = (nitVersion_ + 1) & 31;
            nitVersionBumped = true;
            if (hadPrograms) muxInvalidated = true;
            changed = true;
        } else if (newSubs != cmctSubs_) {
            bool remapped = false;
            for (const auto& kv : programs_) {
                const int mfId = kv.first >> 4;
                const int subIdx = kv.first & 15;
                auto it = newSubs.find(mfId);
                if (it == newSubs.end() || subIdx >= (int)it->second.size() ||
                    it->second[(size_t)subIdx] != kv.second.progNum) {
                    remapped = true;
                    break;
                }
            }
            cmctSubs_ = std::move(newSubs);
            if (remapped) {
                const bool hadPrograms = !programs_.empty();
                // Advance TSID generation so downstream TsDemux flushes removed/replaced ServiceIDs.
                tsidGen_ = (tsidGen_ + 1) & 0x0F;
                tsid_ = 0x1000 | (tsidGen_ << 8) | freq;
                programs_.clear();
                nextExtraPid_ = 0;
                patVersion_ = (patVersion_ + 1) & 31;
                pmtVersion_ = (pmtVersion_ + 1) & 31;
                sdtVersion_ = (sdtVersion_ + 1) & 31;
                nitVersion_ = (nitVersion_ + 1) & 31;
                nitVersionBumped = true;
                if (hadPrograms) muxInvalidated = true;
            } else {
                bool promoted = false;
                for (auto& kv : programs_) {
                    if (kv.second.fromCmct) continue;
                    const int mfId = kv.first >> 4;
                    const int subIdx = kv.first & 15;
                    auto it = cmctSubs_.find(mfId);
                    if (it != cmctSubs_.end() && subIdx < (int)it->second.size() &&
                        it->second[(size_t)subIdx] == kv.second.progNum) {
                        kv.second.fromCmct = true;
                        promoted = true;
                    }
                }
                if (promoted) sdtVersion_ = (sdtVersion_ + 1) & 31;
            }
            changed = true;
        }
    } else if (netIdChanged) {
        const bool hadPrograms = !programs_.empty();
        const int curFreq = cmctActive_ ? cmctFreqNo_ : (tsid_ & 0xFF);
        cmctSubs_.clear();
        cmctActive_ = false;
        cmctFreqNo_ = -1;
        programs_.clear();
        nextExtraPid_ = 0;
        esgServices_.clear();
        esgBlocks_.clear();
        esgBlockOrder_.clear();
        st_.esgServices = 0;
        networkName_.clear();
        nitNetworkId_ = 0;
        haveNit_ = false;
        tsidGen_ = (tsidGen_ + 1) & 0x0F;
        tsid_ = 0x1000 | (tsidGen_ << 8) | curFreq;
        patVersion_ = (patVersion_ + 1) & 31;
        pmtVersion_ = (pmtVersion_ + 1) & 31;
        sdtVersion_ = (sdtVersion_ + 1) & 31;
        nitVersion_ = (nitVersion_ + 1) & 31;
        nitVersionBumped = true;
        if (hadPrograms) muxInvalidated = true;
        changed = true;
    }
    if (info.hasNit) {
        if (!haveNit_ || info.networkName != networkName_ || incomingNetId != nitNetworkId_) {
            haveNit_ = true;
            networkName_ = info.networkName;
            nitNetworkId_ = incomingNetId;
            if (!nitVersionBumped) nitVersion_ = (nitVersion_ + 1) & 31;
            changed = true;
        }
    }
    return changed;
}

void MfsToTs::parseDataSection(const uint8_t* d, size_t n, bool& esgChanged) {
    if (!d || n < 5) return;
    const int cnt = d[0];
    if (cnt <= 0) return;
    const size_t hl = 1 + 3 * (size_t)cnt;
    if (hl + 4 > n || crc32Mpeg2(d, hl + 4) != 0) return;
    size_t off = hl + 4;
    for (int i = 0; i < cnt; i++) {
        const int type = d[1 + 3 * i];
        const size_t ulen = ((size_t)d[2 + 3 * i] << 8) | d[3 + 3 * i];
        if (off + ulen > n) break;
        if (type == 0 && ulen >= 10) {   // GY/T 220.5 Table 1: ESG data section
            std::vector<std::vector<uint8_t>> payloads;
            if (muxPayloads(d + off, ulen, 2, payloads)) {
                for (const auto& pay : payloads) parseEsgSection(pay.data(), pay.size(), esgChanged);
            } else {
                parseEsgSection(d + off, ulen, esgChanged);
            }
        }
        off += ulen;
    }
}

bool MfsToTs::parseEsgSection(const uint8_t* s, size_t L, bool& esgChanged) {
    if (!s || L < 10) return false;
    const int blk = s[0];
    const int typ = s[1] >> 4;
    const int cod = s[1] & 7;
    const int sec = s[2];
    const int tot = s[3];
    const size_t plen = ((size_t)s[4] << 8) | s[5];
    if (typ != 1 || tot < 1 || tot > 64 || sec >= tot || 6 + plen + 4 > L) return false;
    if (crc32Mpeg2(s, 6 + plen + 4) != 0) return false;

    auto it = esgBlocks_.find(blk);
    if (it == esgBlocks_.end()) {
        if (esgBlocks_.size() >= 32 && !esgBlockOrder_.empty()) {
            const int old = esgBlockOrder_.front();
            esgBlockOrder_.erase(esgBlockOrder_.begin());
            esgBlocks_.erase(old);
        }
        it = esgBlocks_.emplace(blk, EsgBlock{}).first;
        esgBlockOrder_.push_back(blk);
    }
    EsgBlock& b = it->second;
    if (b.total != tot || b.coding != cod) {
        b.total = tot;
        b.coding = cod;
        b.bytes = 0;
        b.sections.clear();
    }
    auto secIt = b.sections.find(sec);
    const size_t oldSz = (secIt != b.sections.end()) ? secIt->second.size() : 0;
    if (b.bytes - oldSz + plen > 512u * 1024u) return false;
    b.bytes = b.bytes - oldSz + plen;
    b.sections[sec].assign(s + 6, s + 6 + plen);

    if ((int)b.sections.size() != b.total) return true;
    std::vector<uint8_t> raw;
    raw.reserve(b.bytes);
    for (int i = 0; i < b.total; i++) {
        auto si = b.sections.find(i);
        if (si == b.sections.end()) return false;
        raw.insert(raw.end(), si->second.begin(), si->second.end());
    }
    const int coding = b.coding;
    b.sections.clear();
    b.bytes = 0;

    std::vector<uint8_t> xmlBytes;
    if (coding == 1) {
        if (!dect2::gunzip(raw.data(), raw.size(), xmlBytes, 1u << 20)) return false;
    } else if (coding == 0) {
        xmlBytes = std::move(raw);
    } else {
        return false;
    }
    if (xmlBytes.empty()) return false;

    std::string xml;
    if (isGbXmlEncoding(xmlBytes)) {
        xml = dect2::dvbsi::convertCharset("GB2312", xmlBytes.data(), (int)xmlBytes.size());
    } else {
        xml.assign((const char*)xmlBytes.data(), xmlBytes.size());
    }
    const auto root = dect2::parseXml(xml);
    if (!root) return false;

    std::vector<std::shared_ptr<dect2::XmlNode>> svcs;
    collectXmlServices(root, 0, svcs);
    for (const auto& svc : svcs) {
        int sid = 0;
        if (!parseDecimalServiceId(dect2::text::clean(svc->attr("ServiceID")), sid)) continue;
        std::string bestName;
        std::string fallbackName;
        for (const auto& sn : svc->all("ServiceName")) {
            const auto strNode = sn->first("ServiceNameStr");
            if (!strNode) continue;
            const std::string nm = truncateUtf8(strNode->text, 240);
            if (nm.empty()) continue;
            if (isPreferredLang(sn->attr("lang"))) {
                bestName = nm;
                break;
            }
            if (fallbackName.empty()) fallbackName = nm;
        }
        if (bestName.empty()) bestName = fallbackName;
        if (bestName.empty()) {
            if (const auto direct = svc->first("ServiceNameStr")) {
                bestName = truncateUtf8(direct->text, 240);
            }
        }
        bool hasFreeCa = false;
        bool freeCa = false;
        if (const auto ff = svc->first("forFree")) {
            const std::string val = toLowerAscii(dect2::text::clean(ff->text));
            if (val == "false" || val == "0") {
                hasFreeCa = true;
                freeCa = true;
            } else if (val == "true" || val == "1") {
                hasFreeCa = true;
                freeCa = false;
            }
        }
        auto existing = esgServices_.find(sid);
        if (bestName.empty()) {
            if (hasFreeCa && existing != esgServices_.end() && existing->second.freeCa != freeCa) {
                existing->second.freeCa = freeCa;
                esgChanged = true;
            }
            continue;
        }
        if (existing == esgServices_.end()) {
            constexpr size_t kMaxEsgServices = 256;
            if (esgServices_.size() >= kMaxEsgServices) {
                auto isReferenced = [&](int id) {
                    for (const auto& kv : programs_) if (kv.second.progNum == id) return true;
                    for (const auto& kv : cmctSubs_) {
                        for (int s : kv.second) if (s == id) return true;
                    }
                    return false;
                };
                auto evict = esgServices_.end();
                for (auto it = esgServices_.begin(); it != esgServices_.end(); ++it) {
                    if (!isReferenced(it->first)) { evict = it; break; }
                }
                if (evict != esgServices_.end()) esgServices_.erase(evict);
                else continue;
            }
            esgServices_[sid] = {bestName, hasFreeCa ? freeCa : false};
            esgChanged = true;
        } else {
            const bool nextFreeCa = hasFreeCa ? freeCa : existing->second.freeCa;
            if (existing->second.name != bestName || existing->second.freeCa != nextFreeCa) {
                existing->second = {bestName, nextFreeCa};
                esgChanged = true;
            }
        }
    }
    st_.esgServices = esgServices_.size();
    return true;
}

MfsToTs::ProgramInfo* MfsToTs::ensureProgram(int mfId, int subIdx, bool& changed) {
    const int key = (mfId << 4) | (subIdx & 15);
    auto it = programs_.find(key);
    if (it != programs_.end()) return &it->second;

    int progNum = 0;
    bool fromCmct = false;
    auto isUsedInPrograms = [&](int candidate) {
        if (candidate < 1 || candidate > 65534) return true;
        for (const auto& kv : programs_) {
            if (kv.second.progNum == candidate) return true;
        }
        return false;
    };
    auto isFallbackTaken = [&](int candidate) {
        if (isUsedInPrograms(candidate)) return true;
        for (const auto& kv : cmctSubs_) {
            for (int s : kv.second) {
                if (s == candidate) return true;
            }
        }
        return false;
    };
    auto subIt = cmctSubs_.find(mfId);
    if (subIt != cmctSubs_.end() && subIdx >= 0 && subIdx < (int)subIt->second.size()) {
        const int sid = subIt->second[(size_t)subIdx];
        if (sid >= 1 && sid <= 65534 && !isUsedInPrograms(sid)) {
            progNum = sid;
            fromCmct = true;
        }
    }
    if (!fromCmct) {
        progNum = (subIdx == 0) ? mfId : (1000 + mfId * 16 + subIdx);
        while (isFallbackTaken(progNum) && progNum < 65534) progNum++;
        if (isFallbackTaken(progNum)) {
            progNum = 1;
            while (progNum <= 65534 && isFallbackTaken(progNum)) progNum++;
            if (progNum > 65534) return nullptr;
        }
    }

    ProgramInfo info;
    info.progNum = progNum;
    info.fromCmct = fromCmct;
    if (subIdx == 0 && mfId >= 1 && mfId <= 39) {
        info.pmtPid = 0x20 + mfId;
        info.vPid = 0x100 + mfId;
        info.aPid = 0x180 + mfId;
    } else {
        if (nextExtraPid_ >= 0x1FF) return nullptr;
        const int extra = nextExtraPid_++;
        info.pmtPid = 0x200 + extra;
        info.vPid = 0x400 + extra;
        info.aPid = 0x600 + extra;
    }
    auto res = programs_.emplace(key, info);
    patVersion_ = (patVersion_ + 1) & 31;
    pmtVersion_ = (pmtVersion_ + 1) & 31;
    sdtVersion_ = (sdtVersion_ + 1) & 31;
    changed = true;
    return &res.first->second;
}

void MfsToTs::emit(int pid, const uint8_t* d, size_t n, int64_t pcr) {
    if (!sink_) return;
    size_t off = 0;
    do {
        uint8_t o[188];
        const bool start = off == 0;
        const size_t af = pcr >= 0 && start ? 8 : 0;
        const size_t pay = std::min(n - off, (size_t)184 - af);
        const size_t afTotal = 184 - pay;
        o[0] = 0x47;
        o[1] = (uint8_t)((start ? 0x40 : 0) | (pid >> 8));
        o[2] = (uint8_t)pid;
        o[3] = (uint8_t)((afTotal ? 0x30 : 0x10) | (cc_[pid]++ & 15));
        uint8_t* p = o + 4;
        if (afTotal) {
            p[0] = (uint8_t)(afTotal - 1);
            if (afTotal > 1) {
                std::memset(p + 1, 0xFF, afTotal - 1);
                p[1] = af ? 0x10 : 0x00;
                if (af) {
                    const uint64_t base = (uint64_t)pcr >> 9, ext = (uint64_t)pcr & 0x1FF;
                    p[2] = (uint8_t)(base >> 25);
                    p[3] = (uint8_t)(base >> 17);
                    p[4] = (uint8_t)(base >> 9);
                    p[5] = (uint8_t)(base >> 1);
                    p[6] = (uint8_t)(((base & 1) << 7) | 0x7E | (ext >> 8));
                    p[7] = (uint8_t)ext;
                }
            }
            p += afTotal;
        }
        if (pay) std::memcpy(p, d + off, pay);
        off += pay;
        sink_(o);
        st_.tsPackets++;
    } while (off < n);
}

void MfsToTs::emitPsi(int pid, int tableId, int ext, int version, const std::vector<uint8_t>& body, int secNum,
                      int lastSecNum, uint8_t flagsHi) {
    std::vector<uint8_t> s{0x00, (uint8_t)tableId, 0, 0, (uint8_t)(ext >> 8), (uint8_t)ext,
                           (uint8_t)(0xC1 | ((version & 31) << 1)), (uint8_t)secNum, (uint8_t)lastSecNum};
    s.insert(s.end(), body.begin(), body.end());
    // section_length covers everything after the length field through the CRC (pointer byte excluded).
    const size_t len = s.size();   // before CRC: equals (section without pointer) - 3 + 4
    s[2] = (uint8_t)(flagsHi | ((len >> 8) & 0x0F));
    s[3] = (uint8_t)len;
    const uint32_t crc = crc32Mpeg2(s.data() + 1, s.size() - 1);
    s.push_back((uint8_t)(crc >> 24));
    s.push_back((uint8_t)(crc >> 16));
    s.push_back((uint8_t)(crc >> 8));
    s.push_back((uint8_t)crc);
    emit(pid, s.data(), s.size());
}

void MfsToTs::emitSdt() {
    std::vector<std::vector<uint8_t>> entries;
    for (const auto& kv : programs_) {
        const ProgramInfo& pr = kv.second;
        if (!pr.fromCmct) continue;
        auto it = esgServices_.find(pr.progNum);
        if (it == esgServices_.end() || it->second.name.empty()) continue;
        const std::string enc = dvbUtf8(it->second.name);
        if (enc.empty()) continue;
        const int serviceType = pr.hasVideo ? 0x01 : 0x02;
        const size_t descLen = 3 + enc.size();   // service_type + prov_len(0) + name_len + name
        const size_t loopLen = 2 + descLen;
        std::vector<uint8_t> e;
        e.reserve(5 + loopLen);
        e.push_back((uint8_t)(pr.progNum >> 8));
        e.push_back((uint8_t)pr.progNum);
        e.push_back(0xFC);   // no EIT
        e.push_back((uint8_t)(0x80 | (it->second.freeCa ? 0x10 : 0x00) | ((loopLen >> 8) & 0x0F)));
        e.push_back((uint8_t)loopLen);
        e.push_back(0x48);   // service_descriptor
        e.push_back((uint8_t)descLen);
        e.push_back((uint8_t)serviceType);
        e.push_back(0);      // provider name length
        e.push_back((uint8_t)enc.size());
        e.insert(e.end(), enc.begin(), enc.end());
        entries.push_back(std::move(e));
    }
    if (entries.empty()) return;

    std::vector<std::vector<uint8_t>> sections;
    std::vector<uint8_t> cur;
    for (const auto& e : entries) {
        // 3 bytes header after length (onid + reserved) + body + 4 CRC <= 1021 -> 1009 bytes max entries
        if (cur.size() > 3 && cur.size() - 3 + e.size() > 1009) {
            sections.push_back(std::move(cur));
            cur.clear();
        }
        if (cur.empty()) {
            cur.push_back((uint8_t)(onid_ >> 8));
            cur.push_back((uint8_t)onid_);
            cur.push_back(0xFF);
        }
        cur.insert(cur.end(), e.begin(), e.end());
    }
    if (!cur.empty()) sections.push_back(std::move(cur));
    const int last = (int)sections.size() - 1;
    for (int i = 0; i <= last; i++) {
        emitPsi(0x11, 0x42, tsid_, sdtVersion_, sections[(size_t)i], i, last, 0xF0);
    }
}

void MfsToTs::emitNit() {
    if (!haveNit_) return;
    const std::string enc = networkName_.empty() ? std::string() : dvbUtf8(networkName_);
    if (!networkName_.empty() && enc.empty()) return;
    const size_t ndl = 2 + enc.size();
    std::vector<uint8_t> body;
    body.reserve(4 + ndl);
    body.push_back((uint8_t)(0xF0 | ((ndl >> 8) & 0x0F)));
    body.push_back((uint8_t)ndl);
    body.push_back(0x40);   // network_name_descriptor
    body.push_back((uint8_t)enc.size());
    body.insert(body.end(), enc.begin(), enc.end());
    body.push_back(0xF0);   // empty transport_stream_loop
    body.push_back(0x00);
    emitPsi(0x10, 0x40, nitNetworkId_ > 0 ? nitNetworkId_ : 1, nitVersion_, body, 0, 0, 0xF0);
}

void MfsToTs::emitTables() {
    if (programs_.empty()) return;
    lastTableAus_ = st_.videoAus + st_.audioAus;

    // PAT: one entry per active programme (split cleanly if > 1009 bytes)
    std::vector<std::vector<uint8_t>> patSections;
    std::vector<uint8_t> cur;
    for (const auto& kv : programs_) {
        const ProgramInfo& pr = kv.second;
        if (cur.size() + 4 > 1009) {
            patSections.push_back(std::move(cur));
            cur.clear();
        }
        cur.push_back((uint8_t)(pr.progNum >> 8));
        cur.push_back((uint8_t)pr.progNum);
        cur.push_back((uint8_t)(0xE0 | (pr.pmtPid >> 8)));
        cur.push_back((uint8_t)pr.pmtPid);
    }
    if (!cur.empty()) patSections.push_back(std::move(cur));
    const int lastPat = (int)patSections.size() - 1;
    for (int i = 0; i <= lastPat; i++) {
        emitPsi(0, 0x00, tsid_, patVersion_, patSections[(size_t)i], i, lastPat, 0xB0);
    }

    for (const auto& kv : programs_) {
        const ProgramInfo& pr = kv.second;
        const int pcrPid = pr.hasVideo ? pr.vPid : pr.aPid;
        std::vector<uint8_t> b{(uint8_t)(0xE0 | (pcrPid >> 8)), (uint8_t)pcrPid, 0xF0, 0x00};
        if (pr.hasVideo) {
            b.push_back(0x1B);   // H.264
            b.push_back((uint8_t)(0xE0 | (pr.vPid >> 8)));
            b.push_back((uint8_t)pr.vPid);
            b.push_back(0xF0);
            b.push_back(0);
        }
        if (pr.hasAudio) {
            const int stype = pr.audioStreamType ? pr.audioStreamType : 0x0F;
            b.push_back((uint8_t)stype);
            b.push_back((uint8_t)(0xE0 | (pr.aPid >> 8)));
            b.push_back((uint8_t)pr.aPid);
            if (stype == 0x14) {   // DRA: registration descriptor "DRA1"
                b.push_back(0xF0);
                b.push_back(6);
                b.push_back(0x05);
                b.push_back(4);
                b.push_back('D');
                b.push_back('R');
                b.push_back('A');
                b.push_back('1');
            } else {
                b.push_back(0xF0);
                b.push_back(0);
            }
        }
        emitPsi(pr.pmtPid, 0x02, pr.progNum, pmtVersion_, b, 0, 0, 0xB0);
    }
    emitSdt();
    emitNit();
}

void MfsToTs::emitPes(int pid, int streamId, const std::vector<uint8_t>& es, int64_t pts) {
    std::vector<uint8_t> p{0x00, 0x00, 0x01, (uint8_t)streamId, 0, 0, 0x84, 0, 0};
    if (pts >= 0) {
        p[7] = 0x80;
        p[8] = 5;
        putPts(p, 2, pts);
    }
    p.insert(p.end(), es.begin(), es.end());
    const size_t len = p.size() - 6;
    if (len <= 0xFFFF) {
        p[4] = (uint8_t)(len >> 8);
        p[5] = (uint8_t)len;
    } else {
        p[4] = p[5] = 0;   // unbounded
    }
    emit(pid, p.data(), p.size(), pts >= 0 ? (pts << 9) : -1);
}

bool MfsToTs::feedMetadataOnly(const uint8_t* mfs, size_t n) {
    const MfsHead head = parseMfs(mfs, n);
    if (!head.total) return false;
    if ((size_t)head.total + (size_t)head.payload > n) return false;
    if (head.mfId == 0) {
        ClchInfo info;
        if (parseClchFrame(mfs, n, info)) {
            st_.clchFrames++;
            bool muxInvalidated = false;
            applyClch(info, muxInvalidated);
        }
        return true;
    }
    std::vector<int> lens;
    if (!parseSubframeLengths(mfs, head.total, lens)) return false;
    const uint8_t* cur = mfs + head.total;
    bool esgChanged = false;
    for (int s = 0; s < (int)lens.size(); s++) {
        const int L = lens[(size_t)s];
        if (L <= 0) continue;
        const SubHead sh = parseSub(cur, (size_t)L);
        if (sh.ok && sh.vidLen >= 0 && sh.audLen >= 0 && sh.dataLen > 0 &&
            (int64_t)sh.vidLen + sh.audLen + sh.dataLen <= (int64_t)L - sh.headerBytes) {
            const uint8_t* body = cur + sh.headerBytes;
            parseDataSection(body + sh.vidLen + sh.audLen, (size_t)sh.dataLen, esgChanged);
        }
        cur += L;
    }
    if (esgChanged) sdtVersion_ = (sdtVersion_ + 1) & 31;
    return true;
}

bool MfsToTs::feedFrame(const uint8_t* mfs, size_t n) {
    const MfsHead head = parseMfs(mfs, n);
    if (!head.total) return false;
    if ((size_t)head.total + (size_t)head.payload > n) return false;

    if (head.mfId == 0) {   // control tables (NIT/CMCT): always parsed regardless of mfFilter_
        ClchInfo info;
        if (parseClchFrame(mfs, n, info)) {
            st_.clchFrames++;
            bool muxInvalidated = false;
            if (applyClch(info, muxInvalidated)) {
                if (!programs_.empty()) {
                    emitTables();
                } else if (muxInvalidated) {
                    emitPsi(0, 0x00, tsid_, patVersion_, {}, 0, 0, 0xB0);
                    emitNit();
                }
            }
        }
        return true;
    }

    std::vector<int> lens;
    if (!parseSubframeLengths(mfs, head.total, lens)) return false;
    const bool allowMedia = (mfFilter_ < 0 || head.mfId == mfFilter_);
    if (allowMedia) {
        st_.frames++;
        if (head.mfId >= 0 && head.mfId < 64) st_.mfIdMask |= (1ull << head.mfId);
    }

    const uint8_t* cur = mfs + head.total;
    bool tablesDue = false;
    bool esgChanged = false;
    for (int s = 0; s < (int)lens.size(); s++) {
        const int L = lens[(size_t)s];
        if (L <= 0) continue;
        const SubHead sh = parseSub(cur, (size_t)L);
        if (!sh.ok) {
            cur += L;
            continue;
        }
        if (sh.vidLen < 0 || sh.audLen < 0 || sh.dataLen < 0 ||
            (int64_t)sh.vidLen + sh.audLen + sh.dataLen > (int64_t)L - sh.headerBytes) {
            cur += L;   // lengths claim more than the subframe holds
            continue;
        }
        const uint8_t* body = cur + sh.headerBytes;
        if (sh.dataLen > 0) {
            parseDataSection(body + sh.vidLen + sh.audLen, (size_t)sh.dataLen, esgChanged);
        }
        if (!allowMedia) {
            cur += L;
            continue;
        }
        st_.subframes++;
        const bool haveVid = sh.vidLen > 0 && (sh.vidAlgo < 0 || sh.vidAlgo == 1);
        const bool haveAud = sh.audLen > 0 && sh.audAlgo >= 0 && sh.audAlgo <= 2;
        if (!haveVid && !haveAud) {
            cur += L;
            continue;
        }
        bool emitted = false;
        if (haveVid) {
            std::vector<VidUnit> units;
            std::vector<std::vector<uint8_t>> parts;
            if (parseVideoSection(body, (size_t)sh.vidLen, sh.startTime, units, parts)) {
                ProgramInfo* pr = ensureProgram(head.mfId, s, tablesDue);
                if (pr) {
                    if (!pr->hasVideo) {
                        const bool hadAudio = pr->hasAudio;
                        pr->hasVideo = true;
                        pmtVersion_ = (pmtVersion_ + 1) & 31;
                        if (hadAudio && pr->fromCmct && esgServices_.count(pr->progNum)) {
                            sdtVersion_ = (sdtVersion_ + 1) & 31;   // service_type changes 0x02 -> 0x01
                        }
                        tablesDue = true;
                    }
                    if (tablesDue) {
                        emitTables();
                        tablesDue = false;
                    }
                    for (size_t ui = 0; ui < units.size(); ui++) {
                        std::vector<std::vector<uint8_t>> rtp;
                        if (!muxPayloads(parts[ui].data(), parts[ui].size(), 0, rtp)) continue;
                        std::vector<uint8_t> au = depacketizeH264(rtp);
                        if (au.empty()) continue;
                        emitPes(pr->vPid, 0xE0, au, units[ui].pts);
                        st_.videoAus++;
                        emitted = true;
                    }
                }
            }
        }
        if (haveAud) {
            std::vector<AudUnit> units;
            std::vector<std::vector<uint8_t>> parts;
            if (parseAudioSection(body + sh.vidLen, (size_t)sh.audLen, sh.startTime, units, parts)) {
                const int stype = (sh.audAlgo == 0) ? 0x14 : 0x0F;
                for (size_t ui = 0; ui < units.size(); ui++) {
                    std::vector<std::vector<uint8_t>> rtp;
                    if (!muxPayloads(parts[ui].data(), parts[ui].size(), 1, rtp)) continue;
                    for (const auto& pay : rtp) {
                        std::vector<uint8_t> es = audioEsFromMode2(pay.data(), pay.size(), sh.audAlgo, sh.audSrCode);
                        if (es.empty()) continue;
                        // DRA elementary stream must contain 0x7FFF sync; skip empty/non-sync scraps
                        if (stype == 0x14 && (es.size() < 6 || es[0] != 0x7F || es[1] != 0xFF)) continue;
                        ProgramInfo* pr = ensureProgram(head.mfId, s, tablesDue);
                        if (!pr) continue;
                        if (!pr->hasAudio || pr->audioStreamType != stype) {
                            pr->hasAudio = true;
                            pr->audioStreamType = stype;
                            pmtVersion_ = (pmtVersion_ + 1) & 31;
                            tablesDue = true;
                        }
                        if (tablesDue) {
                            emitTables();
                            tablesDue = false;
                        }
                        emitPes(pr->aPid, 0xC0, es, units[ui].pts);
                        st_.audioAus++;
                        emitted = true;
                    }
                }
            }
        }
        // Re-emit PAT/PMT/SDT/NIT periodically so a late-joining player finds them.
        constexpr uint64_t kTableRepeatAus = 32;
        if (emitted && (st_.videoAus + st_.audioAus) - lastTableAus_ >= kTableRepeatAus) emitTables();
        cur += L;
    }
    if (esgChanged) {
        sdtVersion_ = (sdtVersion_ + 1) & 31;
        if (!programs_.empty()) emitTables();
    }
    return true;
}

} // namespace dect2::cmmb
