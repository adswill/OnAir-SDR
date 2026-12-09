// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/muse/muse_audio.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace dect2::muse {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr int kBranches = 25, kRows = 16, kColumns = 82, kInfoColumns = 67;
constexpr int kSoundN = 360;   // samples of a line at 12.15 MHz
constexpr int kHistory = kSoundBlockBits * kBranches;
constexpr char kSyncWord[] = "0001001101011110";
constexpr const char* kModeWords[2][3] = {
    {"0110010000000010100001", "0110011001000010101001", "0110010000000010100011"},
    {"1001100000000010100001", "1001100000000010100011", nullptr}};
// the three bits of a symbol (first sent = high bit) by the levels of its two samples (0 low, 1 middle, 2 high)
constexpr int kPoints[8][2] = {{0, 0}, {0, 1}, {1, 2}, {0, 2}, {1, 0}, {2, 0}, {2, 2}, {2, 1}};
constexpr float kLevel[3] = {28, 128, 228};

bool shortRow(int row) { return (row >= 42 && row <= 45) || (row >= 604 && row <= 607); }
int soundRow(int i) { return i < 44 ? 2 + i : 564 + i - 44; }
int firstPair(int row) { return shortRow(row) ? 87 : 9; }

// ---- conversion between the line rate (16.2 MHz) and the symbol rate (12.15 MHz), both on a 48.6 MHz grid
double bessel0(double x) {
    double sum = 1, term = 1;
    for (int k = 1; k < 24; k++) { term *= (x / (2 * k)) * (x / (2 * k)); sum += term; }
    return sum;
}
std::vector<float> lowpass(int half, double cutoff, double gain) {
    std::vector<float> h(2 * half + 1);
    double sum = 0;
    for (int m = -half; m <= half; m++) {
        const double s = m ? std::sin(2 * kPi * cutoff * m) / (kPi * m) : 2 * cutoff;
        const double r = (double)m / half;
        h[m + half] = (float)(s * bessel0(7 * std::sqrt(std::max(0.0, 1 - r * r))) / bessel0(7));
        sum += h[m + half];
    }
    for (float& v : h) v = (float)(v * gain / sum);
    return h;
}

// ---- BCH (82,67): generator (x+1) m1 m3 over GF(128) with x^7 + x^3 + 1
struct Field128 {
    int exp[254], log[128];
    Field128() {
        int v = 1;
        log[0] = 0;
        for (int i = 0; i < 127; i++) {
            exp[i] = exp[i + 127] = v;
            log[v] = i;
            v <<= 1;
            if (v & 128) v ^= 0x89;
        }
    }
    int mul(int a, int b) const { return a && b ? exp[log[a] + log[b]] : 0; }
};
const Field128& gf() {
    static const Field128 f;
    return f;
}

uint32_t generator15() {
    std::vector<int> poly = {1};   // coefficients in GF(128), low degree first
    auto times = [&](int root) {
        std::vector<int> r(poly.size() + 1, 0);
        for (size_t i = 0; i < poly.size(); i++) { r[i + 1] ^= poly[i]; r[i] ^= gf().mul(poly[i], root); }
        poly = std::move(r);
    };
    times(1);
    for (int base : {1, 3})
        for (int k = 0, e = base; k < 7; k++, e = e * 2 % 127) times(gf().exp[e]);
    uint32_t g = 0;
    for (size_t i = 0; i < poly.size(); i++) g |= (uint32_t)(poly[i] & 1) << i;
    return g;
}

// row[0] is the highest degree; fills the 15 check bits
void bchEncode(uint8_t* row) {
    static const uint32_t g = generator15();
    uint32_t rem = 0;
    for (int i = 0; i < kInfoColumns; i++) {
        const uint32_t fb = ((rem >> 14) & 1) ^ row[i];
        rem = (rem << 1) & 0x7fff;
        if (fb) rem ^= g & 0x7fff;
    }
    for (int i = 0; i < 15; i++) row[kInfoColumns + i] = (rem >> (14 - i)) & 1;
}

// Corrects up to two wrong bits; false when the row cannot be trusted
bool bchDecode(uint8_t* row) {
    const Field128& f = gf();
    int s1 = 0, s3 = 0, parity = 0;
    for (int i = 0; i < kColumns; i++) {
        if (!row[i]) continue;
        const int p = kColumns - 1 - i;
        s1 ^= f.exp[p];
        s3 ^= f.exp[3 * p % 127];
        parity ^= 1;
    }
    if (!s1 && !s3 && !parity) return true;
    if (!s1) return false;
    const int cube = f.mul(s1, f.mul(s1, s1));
    if (parity) {
        const int p = f.log[s1];
        if (s3 != cube || p >= kColumns) return false;
        row[kColumns - 1 - p] ^= 1;
        return true;
    }
    if (s3 == cube) return false;
    const int product = f.mul(s3 ^ cube, f.exp[127 - f.log[s1]]);
    int found[2], n = 0;
    for (int p = 0; p < kColumns && n < 2; p++) {
        const int x = f.exp[p];
        if ((f.mul(x, x) ^ f.mul(s1, x) ^ product) == 0) found[n++] = p;
    }
    if (n != 2) return false;
    for (int k = 0; k < 2; k++) row[kColumns - 1 - found[k]] ^= 1;
    return true;
}

// ---- (7,3) range code, generator x^4 + x^3 + x^2 + 1; bit 6 is sent first
unsigned rangeWord(int r) {
    const unsigned info = (unsigned)(((r & 1) << 2) | (r & 2) | ((r >> 2) & 1));
    unsigned rem = info << 4;
    for (int d = 6; d >= 4; d--)
        if (rem & (1u << d)) rem ^= 0x1du << (d - 4);
    return (info << 4) | (rem & 15);
}
int rangeDecode(unsigned w) {
    for (int r = 0; r < 8; r++) {
        const unsigned diff = rangeWord(r) ^ w;
        if ((diff & (diff - 1)) == 0) return r;
    }
    return -1;
}

struct Layout { int channels, bits, groups, maxRange, step, limit, gain; int start[4][3]; };
const Layout& layout(int mode) {
    static const Layout a = {4, 8, 2, 7, 128, 16384, 2, {{1, 9}, {17, 25}, {34, 42}, {50, 58}}};
    static const Layout b = {2, 11, 3, 5, 32, 32768, 1, {{1, 12, 23}, {34, 45, 56}}};
    return mode == 1 ? a : b;
}
int rangeColumn(int ch) { return ch < 2 ? 0 : 33; }
int rangeRow(int ch) { return (ch & 1) * 8; }

int predict(const Layout& l, int v, int d, int range) {
    return std::clamp(v - v / 16 + d * (l.step >> range), -l.limit, l.limit - 1);
}

} // namespace

std::vector<uint8_t> encodeSound(int mode, const std::vector<std::vector<int16_t>>& pcm) {
    const Layout& l = layout(mode);
    const int perBlock = 16 * l.groups;
    const int blocks = (int)pcm[0].size() / perBlock;
    std::vector<uint8_t> stream((size_t)blocks * kSoundBlockBits, 0);
    const int dmax = (1 << (l.bits - 1)) - 1;
    int state[4] = {};
    // the first pass only settles the predictor so that the end of the loop meets its start
    for (int pass = 0; pass < 2; pass++) {
        for (int b = 0; b < blocks; b++) {
            uint8_t m[kRows][kColumns] = {};
            for (int ch = 0; ch < l.channels; ch++) {
                const int16_t* in = pcm[ch].data() + (size_t)b * perBlock;
                int range = l.maxRange;
                for (; range > 0; range--) {
                    int v = state[ch];
                    bool fits = true;
                    for (int i = 0; i < perBlock && fits; i++) {
                        const int d = (int)std::lround((double)(in[i] / l.gain - (v - v / 16)) / (l.step >> range));
                        fits = d >= -dmax - 1 && d <= dmax;
                        v = predict(l, v, std::clamp(d, -dmax - 1, dmax), range);
                    }
                    if (fits) break;
                }
                const unsigned w = rangeWord(range);
                for (int i = 0; i < 7; i++) m[rangeRow(ch) + i][rangeColumn(ch)] = (w >> (6 - i)) & 1;
                int v = state[ch];
                for (int i = 0; i < perBlock; i++) {
                    int d = (int)std::lround((double)(in[i] / l.gain - (v - v / 16)) / (l.step >> range));
                    d = std::clamp(d, -dmax - 1, dmax);
                    v = predict(l, v, d, range);
                    for (int k = 0; k < l.bits; k++) m[i % 16][l.start[ch][i / 16] + k] = ((unsigned)d >> (l.bits - 1 - k)) & 1;
                }
                state[ch] = v;
            }
            uint8_t* out = stream.data() + (size_t)b * kSoundBlockBits;
            for (int i = 0; i < 16; i++) *out++ = kSyncWord[i] - '0';
            for (int i = 0; i < 22; i++) *out++ = kModeWords[mode - 1][0][i] - '0';
            for (int r = 0; r < kRows; r++) bchEncode(m[r]);
            for (int c = 0; c < kColumns; c++)
                for (int r = 0; r < kRows; r++) *out++ = m[r][c];
        }
    }
    std::vector<uint8_t> sent(stream.size());
    for (size_t s = 0; s < sent.size(); s++) sent[s] = stream[(s + kSoundBlockBits * (s % kBranches)) % stream.size()];
    return sent;
}

void writeSound(const uint8_t* bits, float* frame) {
    // Nyquist filter at 6.075 MHz, so that the receiver reads the symbol values back
    static const std::vector<float> h = lowpass(64, 0.125, 4.0);
    for (int i = 0; i < 88; i++) {
        const int row = soundRow(i);
        float s[kSoundN] = {};
        for (int c = firstPair(row); c + 1 < kSoundN && c <= 355; c += 2) {
            const unsigned v = (unsigned)(bits[0] << 2 | bits[1] << 1 | bits[2]);
            bits += 3;
            s[c] = kLevel[kPoints[v][0]] - 128;
            s[c + 1] = kLevel[kPoints[v][1]] - 128;
        }
        float* line = frame + row * kCols;
        const int from = shortRow(row) ? kChromaCol + kChromaN : kSyncCols;
        for (int col = from; col < kCols; col++) {
            const int t = 3 * col;
            float acc = 0;
            for (int c = std::max(0, (t - 64 + 3) / 4); c < kSoundN && 4 * c <= t + 64; c++) acc += h[t - 4 * c + 64] * s[c];
            line[col] = 128 + acc;
        }
    }
}

SoundDecoder::SoundDecoder() : history_(kHistory, 0) { reset(); }

void SoundDecoder::reset() {
    std::fill(history_.begin(), history_.end(), 0);
    stream_.clear();
    count_ = 0;
    synced_ = false;
    misses_ = 0;
    mode_ = 0;
    modes_.fill(0);
    modePos_ = 0;
    std::fill(std::begin(state_), std::end(state_), 0);
}

void SoundDecoder::frame(const float* levels, std::array<std::vector<int16_t>, 4>& out) {
    static const std::vector<float> h = lowpass(32, 0.145, 3.0);
    for (int i = 0; i < 88; i++) {
        const int row = soundRow(i);
        const int from = shortRow(row) ? kChromaCol + kChromaN : kSyncCols;   // what is not sound reads as 128
        const float* line = levels + row * kCols;
        auto sample = [&](int c) {
            const int t = 4 * c;
            float acc = 0;
            for (int col = std::max(from, (t - 32 + 2) / 3); col < kCols && 3 * col <= t + 32; col++) acc += h[t - 3 * col + 32] * (line[col] - 128);
            return 128 + acc;
        };
        for (int c = firstPair(row); c <= 355; c += 2) {
            const float a = sample(c), b = sample(c + 1);
            int best = 0;
            float bestD = 1e30f;
            for (int v = 0; v < 8; v++) {
                const float da = a - kLevel[kPoints[v][0]], db = b - kLevel[kPoints[v][1]];
                if (da * da + db * db < bestD) { bestD = da * da + db * db; best = v; }
            }
            for (int k = 2; k >= 0; k--) bit((best >> k) & 1, out);
        }
    }
}

// De-interleaver and block synchroniser
void SoundDecoder::bit(uint8_t b, std::array<std::vector<int16_t>, 4>& out) {
    history_[count_ % kHistory] = b;
    const uint64_t delay = (uint64_t)kSoundBlockBits * (count_ % kBranches);
    const bool have = count_ >= delay;
    const uint8_t v = have ? history_[(count_ - delay) % kHistory] : 0;
    count_++;
    if (count_ <= (uint64_t)kSoundBlockBits * (kBranches - 1)) return;   // the interleaver is still filling
    stream_.push_back(v);
    auto syncErrors = [this](size_t at) {
        int e = 0;
        for (int i = 0; i < 16; i++) e += stream_[at + i] != kSyncWord[i] - '0';
        return e;
    };
    if (!synced_) {
        if (stream_.size() < kSoundBlockBits + 16) return;
        if (syncErrors(0) == 0 && syncErrors(kSoundBlockBits) == 0) { synced_ = true; misses_ = 0; }
        else { stream_.erase(stream_.begin()); return; }
    }
    while (synced_ && stream_.size() >= kSoundBlockBits) {
        const bool ok = syncErrors(0) <= 1;
        misses_ = ok ? 0 : misses_ + 1;
        block(stream_.data(), !ok, out);
        stream_.erase(stream_.begin(), stream_.begin() + kSoundBlockBits);
        if (misses_ >= 3) synced_ = false;
    }
}

void SoundDecoder::block(const uint8_t* bits, bool lost, std::array<std::vector<int16_t>, 4>& out) {
    if (!lost) {
        int seen = 0;
        for (int m = 0; m < 2 && !seen; m++)
            for (int w = 0; w < 3 && kModeWords[m][w]; w++) {
                int i = 0;
                while (i < 22 && bits[16 + i] == kModeWords[m][w][i] - '0') i++;
                if (i == 22) { seen = m + 1; break; }
            }
        modes_[modePos_++ % 16] = seen;
        const int a = (int)std::count(modes_.begin(), modes_.end(), 1), b = (int)std::count(modes_.begin(), modes_.end(), 2);
        const int now = a > b ? 1 : b > a ? 2 : mode_;
        if (now != mode_) {
            for (auto& o : out) o.clear();
            std::fill(std::begin(state_), std::end(state_), 0);
            mode_ = now;
        }
    }
    if (!mode_) return;
    const Layout& l = layout(mode_);

    uint8_t m[kRows][kColumns];
    const uint8_t* in = bits + 38;
    for (int c = 0; c < kColumns; c++)
        for (int r = 0; r < kRows; r++) m[r][c] = *in++;
    bool rowOk[kRows];
    for (int r = 0; r < kRows; r++) {
        rowOk[r] = !lost && bchDecode(m[r]);
        if (!rowOk[r]) errors_++;
    }
    for (int ch = 0; ch < l.channels; ch++) {
        unsigned w = 0;
        for (int i = 0; i < 7; i++) w = w << 1 | m[rangeRow(ch) + i][rangeColumn(ch)];
        const int range = lost ? -1 : rangeDecode(w);
        for (int i = 0; i < 16 * l.groups; i++) {
            const bool ok = rowOk[i % 16] && range >= 0 && range <= l.maxRange;
            int d = 0;
            if (ok) {
                for (int k = 0; k < l.bits; k++) d = d << 1 | m[i % 16][l.start[ch][i / 16] + k];
                if (d >= 1 << (l.bits - 1)) d -= 1 << l.bits;
            } else errors_++;
            state_[ch] = predict(l, state_[ch], d, ok ? range : 0);
            out[ch].push_back((int16_t)(state_[ch] * l.gain));
        }
    }
}

} // namespace dect2::muse
