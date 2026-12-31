#include "dect2/ccsds/ccsds_tm.h"
#include "dect2/common/crc.h"
#include <algorithm>
#include <cstdio>
#include <cstring>

namespace dect2 {
namespace ccsds {
namespace {

// GF(256) with F(x) = x^8 + x^7 + x^2 + x + 1 (131.0-B 4.3.3). The code works in powers of beta = alpha^11.
constexpr int kBetaStep = 11;

// 4.3.9.3: the dual basis symbol is the XOR of these rows for the set bits u7 .. u0 of the conventional symbol
constexpr uint8_t kDualRows[8] = {0x8D, 0xEF, 0xEC, 0x86, 0xFA, 0x99, 0xAF, 0x7B};

struct Tables {
    uint8_t exp[510];
    int log[256];
    uint8_t toDual[256], fromDual[256];

    Tables() {
        int v = 1;
        for (int i = 0; i < 255; i++) {
            exp[i] = exp[i + 255] = (uint8_t)v;
            log[v] = i;
            v <<= 1;
            if (v & 0x100) v ^= 0x187;
        }
        log[0] = -1;
        for (int u = 0; u < 256; u++) {
            uint8_t z = 0;
            for (int b = 0; b < 8; b++)
                if (u & (0x80 >> b)) z ^= kDualRows[b];
            toDual[u] = z;
            fromDual[z] = (uint8_t)u;
        }
    }
    uint8_t mul(uint8_t a, uint8_t b) const { return a && b ? exp[log[a] + log[b]] : 0; }
    uint8_t div(uint8_t a, uint8_t b) const { return a ? exp[log[a] + 255 - log[b]] : 0; }
    // beta^p for any integer p
    uint8_t beta(int p) const { return exp[((p % 255) * kBetaStep % 255 + 255) % 255]; }
    // value at x of c[0] + c[1] x + ... + c[count - 1] x^(count - 1)
    uint8_t eval(const uint8_t* c, int count, uint8_t x) const {
        uint8_t v = 0;
        for (int i = count - 1; i >= 0; i--) v = (uint8_t)(mul(v, x) ^ c[i]);
        return v;
    }
};

const Tables& gf() {
    static const Tables t;
    return t;
}

constexpr int kMaxChecks = 32;

// The remainder of a word divided by the generator of 2e = 8W check bytes: zero for a word without errors, and otherwise all the syndromes need
// (the generator is zero at their points). One table lookup for each byte of the word instead of one for each byte and syndrome.
template <int W> struct Divider {
    uint64_t row[256][W];   // f times the generator below its leading term; the coefficient of the highest degree is the lowest byte
    Divider() {
        const Tables& t = gf();
        const int checks = 8 * W;
        uint8_t gen[8 * W + 1] = {1};
        for (int j = 128 - checks / 2, len = 1; j <= 127 + checks / 2; j++, len++)
            for (int i = len; i > 0; i--) gen[i] ^= t.mul(gen[i - 1], t.beta(j));
        for (int f = 0; f < 256; f++)
            for (int w = 0; w < W; w++) {
                row[f][w] = 0;
                for (int b = 0; b < 8; b++) row[f][w] |= (uint64_t)t.mul((uint8_t)f, gen[1 + 8 * w + b]) << (8 * b);
            }
    }
    // false when there is no remainder
    bool operator()(const uint8_t* word, int n, uint8_t* rem) const {
        uint64_t r[W] = {0};
        for (int i = 0; i < n; i++) {
            const uint64_t* f = row[r[0] & 0xFF];
            for (int w = 0; w < W - 1; w++) r[w] = (r[w] >> 8 | r[w + 1] << 56) ^ f[w];
            r[W - 1] = (r[W - 1] >> 8 | (uint64_t)word[i] << 56) ^ f[W - 1];
        }
        uint64_t any = 0;
        for (int w = 0; w < W; w++) {
            any |= r[w];
            for (int b = 0; b < 8; b++) rem[8 * w + b] = (uint8_t)(r[w] >> (8 * b));
        }
        return any != 0;
    }
};

} // namespace

std::vector<uint8_t> randomiser(size_t n) {
    std::vector<uint8_t> out(n);
    unsigned state = 0xFF;    // the next eight output bits, the first in bit 7
    for (size_t i = 0; i < n; i++) {
        uint8_t byte = 0;
        for (int b = 0; b < 8; b++) {
            byte = (uint8_t)(byte << 1 | (state >> 7));
            // a[t + 8] = a[t + 7] + a[t + 5] + a[t + 3] + a[t]
            const unsigned next = (state ^ state >> 2 ^ state >> 4 ^ state >> 7) & 1u;
            state = (state << 1 | next) & 0xFF;
        }
        out[i] = byte;
    }
    return out;
}

uint16_t crcCcitt(const uint8_t* p, size_t n) { return dect2::crc::crc16CcittFalse(p, n); }

Rs::Rs(int e, int n) : e_(std::min(std::max(e, 1), kMaxChecks / 2)), n_(std::min(std::max(n, 2 * e_ + 1), 255)) {
    const Tables& t = gf();
    gen_.assign(1, 1);
    for (int j = 128 - e_; j <= 127 + e_; j++) {    // 4.3.4
        const uint8_t root = t.beta(j);
        gen_.push_back(0);
        for (size_t i = gen_.size() - 1; i > 0; i--) gen_[i] ^= t.mul(gen_[i - 1], root);
    }
}

void Rs::encode(uint8_t* cw, bool dual) const {
    const Tables& t = gf();
    const int checks = 2 * e_;
    uint8_t rem[kMaxChecks] = {0};
    for (int i = 0; i < k(); i++) {
        const uint8_t feedback = (uint8_t)((dual ? t.fromDual[cw[i]] : cw[i]) ^ rem[0]);
        for (int j = 0; j < checks - 1; j++) rem[j] = (uint8_t)(rem[j + 1] ^ t.mul(feedback, gen_[(size_t)j + 1]));
        rem[checks - 1] = t.mul(feedback, gen_[(size_t)checks]);
    }
    for (int j = 0; j < checks; j++) cw[k() + j] = dual ? t.toDual[rem[j]] : rem[j];
}

int Rs::decode(uint8_t* cw, bool dual) const {
    const Tables& t = gf();
    const int checks = 2 * e_, first = 128 - e_;

    uint8_t word[255];
    for (int i = 0; i < n_; i++) word[i] = dual ? t.fromDual[cw[i]] : cw[i];

    // for the usual codes the syndromes come from the remainder, 2e bytes, which a word without errors does not have
    uint8_t rem[kMaxChecks];
    const uint8_t* poly = word;
    int terms = n_;
    if (e_ == 16) { static const Divider<4> by; if (!by(word, n_, rem)) return 0; poly = rem; terms = checks; }
    else if (e_ == 8) { static const Divider<2> by; if (!by(word, n_, rem)) return 0; poly = rem; terms = checks; }

    uint8_t syn[kMaxChecks];
    int rootLog[kMaxChecks];
    for (int s = 0; s < checks; s++) {
        rootLog[s] = t.log[t.beta(first + s)];
        syn[s] = 0;
    }
    for (int i = 0; i < terms; i++)
        for (int s = 0; s < checks; s++)
            syn[s] = (uint8_t)(poly[i] ^ (syn[s] ? t.exp[t.log[syn[s]] + rootLog[s]] : 0));
    if (std::all_of(syn, syn + checks, [](uint8_t v) { return v == 0; })) return 0;

    // Berlekamp-Massey: the shortest recursion that generates the syndromes
    uint8_t loc[kMaxChecks + 1] = {1}, prev[kMaxChecks + 1] = {1};
    int len = 0, gap = 1;
    uint8_t prevDelta = 1;
    for (int r = 0; r < checks; r++) {
        uint8_t delta = syn[r];
        for (int i = 1; i <= len; i++) delta ^= t.mul(loc[i], syn[r - i]);
        if (!delta) { gap++; continue; }
        const uint8_t scale = t.div(delta, prevDelta);
        uint8_t old[kMaxChecks + 1];
        std::memcpy(old, loc, sizeof old);
        for (int i = gap; i <= checks; i++) loc[i] ^= t.mul(scale, prev[i - gap]);
        if (2 * len <= r) {
            len = r + 1 - len;
            std::memcpy(prev, old, sizeof prev);
            prevDelta = delta;
            gap = 1;
        } else {
            gap++;
        }
    }
    if (len > e_) return -1;

    // evaluator = syndromes * locator mod x^checks
    uint8_t eval[kMaxChecks] = {0};
    for (int i = 0; i < checks; i++)
        for (int j = 0; j <= std::min(i, len); j++) eval[i] ^= t.mul(loc[j], syn[i - j]);
    uint8_t deriv[kMaxChecks] = {0};
    for (int i = 1; i <= len; i += 2) deriv[i - 1] = loc[i];

    // search the transmitted positions for the roots (Chien), then the error values (Forney)
    int at[kMaxChecks / 2];
    uint8_t value[kMaxChecks / 2];
    int found = 0;
    for (int degree = 0; degree < n_ && found < len; degree++) {
        const uint8_t xinv = t.beta(-degree);
        if (t.eval(loc, len + 1, xinv)) continue;
        const uint8_t den = t.eval(deriv, len, xinv);
        if (!den) return -1;
        at[found] = n_ - 1 - degree;
        value[found] = t.mul(t.beta(degree * (1 - first)), t.div(t.eval(eval, checks, xinv), den));
        found++;
    }
    if (found != len) return -1;    // a root in the virtual fill, or a repeated one
    for (int i = 0; i < found; i++) {
        const uint8_t fixed = (uint8_t)(word[at[i]] ^ value[i]);
        cw[at[i]] = dual ? t.toDual[fixed] : fixed;
    }
    return found;
}

std::string Format::describe() const {
    char text[128];
    if (rs)
        std::snprintf(text, sizeof text, "RS(255,%d) I = %d, %s basis%s%s", 255 - 2 * layout.e, layout.interleave,
                      layout.dual ? "dual" : "conventional", layout.n < 255 ? ", shortened" : "", randomised ? ", randomised" : ", not randomised");
    else
        std::snprintf(text, sizeof text, "no Reed-Solomon code%s", randomised ? ", randomised" : ", not randomised");
    return text;
}

bool Format::decode(const uint8_t* block, size_t n, std::vector<uint8_t>& frame, int& corrected) const {
    corrected = 0;
    frame.clear();
    const size_t depth = (size_t)std::max(layout.interleave, 1);
    const size_t length = rs ? depth * (size_t)layout.n : (blockBytes ? blockBytes : n);
    if (!length || n < length) return false;
    std::vector<uint8_t> data(block, block + length);
    if (randomised) {
        const std::vector<uint8_t> pn = randomiser(length);
        for (size_t i = 0; i < length; i++) data[i] ^= pn[i];
    }
    bool ok = true;
    if (rs) {
        const Rs code(layout.e, layout.n);
        std::vector<uint8_t> word((size_t)layout.n);
        for (size_t w = 0; w < depth; w++) {
            for (size_t j = 0; j < word.size(); j++) word[j] = data[j * depth + w];
            const int fixed = code.decode(word.data(), layout.dual);
            if (fixed < 0) { ok = false; continue; }
            corrected += fixed;
            for (size_t j = 0; j < word.size(); j++) data[j * depth + w] = word[j];
        }
        data.resize(frameBytes());
    }
    frame = std::move(data);
    return ok;
}

std::vector<uint8_t> encodeBlock(const Format& f, const std::vector<uint8_t>& frame) {
    std::vector<uint8_t> block = frame;
    if (f.rs) {
        const size_t depth = (size_t)std::max(f.layout.interleave, 1);
        block.resize(f.frameBytes(), 0);
        block.resize(depth * (size_t)f.layout.n, 0);
        const Rs code(f.layout.e, f.layout.n);
        std::vector<uint8_t> word((size_t)f.layout.n);
        for (size_t w = 0; w < depth; w++) {
            for (size_t j = 0; j < (size_t)code.k(); j++) word[j] = block[j * depth + w];
            code.encode(word.data(), f.layout.dual);
            for (size_t j = 0; j < word.size(); j++) block[j * depth + w] = word[j];
        }
    } else if (f.blockBytes) {
        block.resize(f.blockBytes, 0);
    }
    if (f.randomised) {
        const std::vector<uint8_t> pn = randomiser(block.size());
        for (size_t i = 0; i < block.size(); i++) block[i] ^= pn[i];
    }
    return block;
}

namespace {

// One spacecraft and legal fixed header fields in every block that decodes.
bool headersAgree(const Format& f, const std::vector<std::vector<uint8_t>>& blocks) {
    Header first;
    for (const auto& b : blocks) {
        std::vector<uint8_t> frame;
        int corrected = 0;
        Header h;
        if (!f.decode(b.data(), b.size(), frame, corrected)) continue;
        if (!parseHeader(frame.data(), frame.size(), h)) return false;
        // 132.0-B: without the synchronisation flag the packet order flag is 0 and the segment length identifier 11
        if (h.version == 0 && !(frame[4] & 0x40) && (frame[4] & 0x38) != 0x18) return false;
        if (first.version < 0) first = h;
        else if (h.version != first.version || h.scid != first.scid) return false;
    }
    return first.version >= 0;
}

// At least three blocks in four must decode in every word.
bool codeFits(const Format& f, const std::vector<std::vector<uint8_t>>& blocks) {
    size_t good = 0, bad = 0;
    for (const auto& b : blocks) {
        std::vector<uint8_t> frame;
        int corrected = 0;
        if (f.decode(b.data(), b.size(), frame, corrected)) good++;
        else if (++bad * 4 > blocks.size()) return false;
    }
    return good > 0;
}

} // namespace

bool findFormat(const std::vector<std::vector<uint8_t>>& blocks, Format& out) {
    if (blocks.empty()) return false;
    const size_t length = blocks.front().size();
    for (const auto& b : blocks)
        if (b.size() != length) return false;
    // a constant block is a code word of every format and says nothing
    for (const auto& b : blocks)
        if (b.empty() || std::all_of(b.begin(), b.end(), [&](uint8_t v) { return v == b.front(); })) return false;

    std::vector<Format> coded;    // the codes that fit, E = 16 first: its words are also words of the E = 8 code
    for (int e : {16, 8})
        for (int depth : {1, 2, 3, 4, 5, 8}) {
            if (length % (size_t)depth) continue;
            const size_t n = length / (size_t)depth;
            if (n > 255 || n <= (size_t)(2 * e)) continue;
            for (bool randomised : {true, false})
                for (bool dual : {true, false}) {
                    Format f;
                    f.blockBytes = length;
                    f.rs = true;
                    f.randomised = randomised;
                    f.layout.e = e;
                    f.layout.interleave = depth;
                    f.layout.n = (int)n;
                    f.layout.dual = dual;
                    if (codeFits(f, blocks)) coded.push_back(f);
                }
        }
    // The code alone does not settle the format: the pseudo-random sequence can itself be a code word, and a sparse
    // uncoded frame lies within correcting distance of the zero word. A believable frame header decides.
    for (const Format& f : coded)
        if (headersAgree(f, blocks)) { out = f; return true; }
    if (blocks.size() >= 3)
        for (bool randomised : {true, false}) {
            Format f;
            f.blockBytes = length;
            f.randomised = randomised;
            if (headersAgree(f, blocks)) { out = f; return true; }
        }
    if (coded.empty()) return false;
    out = coded.front();    // a code that fits, around frames of another kind
    return true;
}

bool parseHeader(const uint8_t* f, size_t n, Header& h) {
    h = Header();
    if (n < 6) return false;
    const int version = f[0] >> 6;
    if (version == 0) {
        h.scid = (f[0] & 0x3F) << 4 | f[1] >> 4;
        h.vcid = (f[1] >> 1) & 7;
        h.ocf = f[1] & 1;
        h.mcCount = f[2];
        h.vcCount = f[3];
        h.firstHeader = (f[4] & 7) << 8 | f[5];
    } else if (version == 1) {
        h.scid = (f[0] & 0x3F) << 2 | f[1] >> 6;
        h.vcid = f[1] & 0x3F;
        h.vcCount = (uint32_t)f[2] << 16 | (uint32_t)f[3] << 8 | f[4];
    } else {
        return false;
    }
    h.version = version;
    return true;
}

std::vector<uint8_t> buildTmFrame(size_t len, int scid, int vcid, int mc, int vc, const std::vector<uint8_t>& data) {
    std::vector<uint8_t> f(len, 0);
    if (len < 8) return f;
    f[0] = (uint8_t)((scid >> 4) & 0x3F);
    f[1] = (uint8_t)((scid & 0x0F) << 4 | (vcid & 7) << 1);
    f[2] = (uint8_t)mc;
    f[3] = (uint8_t)vc;
    f[4] = 0x18;    // segment length identifier 11, first header pointer 0
    std::copy_n(data.begin(), std::min(data.size(), len - 8), f.begin() + 6);
    const uint16_t crc = crcCcitt(f.data(), len - 2);
    f[len - 2] = (uint8_t)(crc >> 8);
    f[len - 1] = (uint8_t)crc;
    return f;
}

} // namespace ccsds
} // namespace dect2
