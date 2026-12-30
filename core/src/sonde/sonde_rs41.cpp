// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// RS41 frame decoder and builder (see sonde_rs41.h for the sources).
#include "dect2/sonde/sonde_rs41.h"
#include "dect2/common/endian.h"
#include "dect2/common/bits.h"
#include "dect2/sonde/sonde_geo.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace dect2 {

namespace {

// rs1729/RS demod/mod/rs41mod.c: mask[MASK_LEN]
const uint8_t kMask[64] = {
    0x96, 0x83, 0x3E, 0x51, 0xB1, 0x49, 0x08, 0x98, 0x32, 0x05, 0x59, 0x0E, 0xF9, 0x44, 0xC6, 0x26,
    0x21, 0x60, 0xC2, 0xEA, 0x79, 0x5D, 0x6D, 0xA1, 0x54, 0x69, 0x47, 0x0C, 0xDC, 0xE8, 0x5C, 0xF1,
    0xF7, 0x76, 0x82, 0x7F, 0x07, 0x99, 0xA2, 0x2C, 0x93, 0x7C, 0x30, 0x63, 0xF5, 0x10, 0x2E, 0x61,
    0xD0, 0xBC, 0xB4, 0xB6, 0x06, 0xAA, 0xF4, 0x23, 0x78, 0x6E, 0x3B, 0xAE, 0xBF, 0x7B, 0x4C, 0xC1};
// rs41_header_bytes (the frame bytes before whitening)
const uint8_t kHeader[8] = {0x86, 0x35, 0xF4, 0x40, 0x93, 0xDF, 0x1A, 0x60};

// ---- GF(256), x^8 + x^4 + x^3 + x^2 + 1 ----
struct Gf {
    uint8_t exp[512], log[256];
    uint8_t gen[25];       // generator polynomial, ascending powers, monic
    Gf() {
        int x = 1;
        for (int i = 0; i < 255; i++) {
            exp[i] = (uint8_t)x; log[x] = (uint8_t)i;
            x <<= 1;
            if (x & 0x100) x ^= 0x11D;
        }
        for (int i = 255; i < 512; i++) exp[i] = exp[i - 255];
        log[0] = 0;
        std::memset(gen, 0, sizeof gen);
        gen[0] = 1;
        int deg = 0;
        for (int r = 0; r < 24; r++) {                  // multiply by (x + alpha^r)
            for (int j = deg + 1; j >= 1; j--) gen[j] = (uint8_t)(gen[j - 1] ^ mul(gen[j], exp[r]));
            gen[0] = mul(gen[0], exp[r]);
            deg++;
        }
    }
    uint8_t mul(uint8_t a, uint8_t b) const { return (a && b) ? exp[log[a] + log[b]] : 0; }
    uint8_t div(uint8_t a, uint8_t b) const { return a ? exp[log[a] + 255 - log[b]] : 0; }
};
const Gf& gf() { static const Gf g; return g; }

float f32le(const uint8_t* p) { float f; std::memcpy(&f, p, 4); return f; }       // hosts are little endian
void putF32(uint8_t* p, float f) { std::memcpy(p, &f, 4); }

// Calibration offsets inside the 816 byte calibration area (calibytes[subframe * 16 + i]); rs41mod.c get_CalData
constexpr int kOfRf1 = 61, kOfRf2 = 65, kOfCo1 = 77, kOfCalT1 = 89, kOfCalH = 117;

constexpr int kOfCf1 = 69, kOfCf2 = 73, kOfMtxH = 125, kOfCo2 = 293, kOfCalT2 = 305, kOfCalP = 606, kOfCorHp = 678, kOfCorHt = 698;
constexpr int kOfType = 0x218;                         // "RS41-SG", "RS41-SGP", "RS41-SGPE", "RS41-SGM" (8 characters in subframe 0x21, the 9th in 0x22)
// calibytes[606 + 4 i] is ptu_calP[kCalPIdx[i]]: the terms a0^j a1^k at index 4 j + k, and the scale of the pressure ratio at 24
const uint8_t kCalPIdx[18] = {0, 4, 8, 12, 16, 20, 24, 1, 5, 9, 13, 2, 6, 10, 14, 3, 7, 11};

struct TCal {
    double rf1, rf2, cf1, cf2;
    double co[3], ca[3];                               // air temperature sensor
    double co2[3], ca2[3];                             // temperature sensor of the heated humidity sensor
    double calH[2], mtxH[42], corHp[3], corHt[12], calP[25];
};
TCal readCal(const uint8_t* c) {
    TCal t{};
    t.rf1 = f32le(c + kOfRf1); t.rf2 = f32le(c + kOfRf2);
    t.cf1 = f32le(c + kOfCf1); t.cf2 = f32le(c + kOfCf2);
    for (int i = 0; i < 3; i++) {
        t.co[i] = f32le(c + kOfCo1 + 4 * i); t.ca[i] = f32le(c + kOfCalT1 + 4 * i);
        t.co2[i] = f32le(c + kOfCo2 + 4 * i); t.ca2[i] = f32le(c + kOfCalT2 + 4 * i);
        t.corHp[i] = f32le(c + kOfCorHp + 4 * i);
    }
    t.calH[0] = f32le(c + kOfCalH); t.calH[1] = f32le(c + kOfCalH + 4);
    for (int i = 0; i < 42; i++) t.mtxH[i] = f32le(c + kOfMtxH + 4 * i);
    for (int i = 0; i < 12; i++) t.corHt[i] = f32le(c + kOfCorHt + 4 * i);
    for (int i = 0; i < 18; i++) t.calP[kCalPIdx[i]] = f32le(c + kOfCalP + 4 * i);
    return t;
}

// rs41mod.c get_T: f, f1, f2 are the 24 bit counts of the sensor and of the two reference resistors
bool calcT(const TCal& k, const double co[3], const double ca[3], double f, double f1, double f2, double& T) {
    if (!(f1 > 0 && f2 > f1 && f > 0) || !(k.rf2 > k.rf1)) return false;
    const double g = (f2 - f1) / (k.rf2 - k.rf1);
    const double Rb = (f1 * k.rf2 - f2 * k.rf1) / (f2 - f1);
    const double Rc = f / g - Rb;
    const double R = Rc * ca[0];
    T = (co[0] + co[1] * R + co[2] * R * R + ca[1]) * (1.0 + ca[2]);
    return std::isfinite(T) && T > -150 && T < 100;
}
// rs41mod.c vaporSatP: saturation vapour pressure of water in Pa (Hyland and Wexler)
double vaporSatP(double Tc) {
    const double T = Tc + 273.15;
    return std::exp(-5800.2206 / T + 1.3914993 + 6.5459673 * std::log(T) - 4.8640239e-2 * T + 4.1764768e-5 * T * T - 1.4452093e-8 * T * T * T);
}
// rs41mod.c get_RH2adv (from the work of DF9DQ): the capacitance of the humidity sensor through the sonde's own calibration matrix, at the
// temperature TH of that (heated) sensor and corrected for the air pressure P (hPa), then converted to the air temperature T.
// P <= 0: not known, an empirical correction below -40 C instead. Not limited to 0..100 %.
double rawRH(const TCal& k, double f, double f1, double f2, double T, double TH, double P) {
    const double cfh = (f - f1) / (f2 - f1);
    const double cap = k.cf1 + (k.cf2 - k.cf1) * cfh;
    double Cp = (cap / k.calH[0] - 1.0) * k.calH[1];
    const double t = (TH - 20.0) / 180.0;
    double b[6] = {1, 0, 0, 0, 0, 0};
    for (int i = 1; i < 6; i++) b[i] = b[i - 1] * t;
    if (P > 0) {
        const double p = P / 1000.0;                   // bar
        double cpj = 1.0, corr = 0.0;
        for (int j = 0; j < 3; j++) {
            const double bp = k.corHp[j] * (p / (1.0 + k.corHp[j] * p) - cpj / (1.0 + k.corHp[j]));
            cpj *= Cp;
            double bt = 0.0;
            for (int i = 0; i < 4; i++) bt += k.corHt[4 * j + i] * b[i];
            corr += bp * bt;
        }
        Cp -= corr;
    }
    double rh = 0.0, aj = 1.0;
    for (int j = 0; j < 7; j++) {
        for (int i = 0; i < 6; i++) rh += aj * b[i] * k.mtxH[6 * j + i];
        aj *= Cp;
    }
    if (!(P > 0) && T < -40) rh += (T + 40) / 12.0;
    return rh * vaporSatP(TH) / vaporSatP(T);
}
// rs41mod.c get_P: hPa; tp is the pressure sensor's temperature in 0.01 C. 0 when it cannot be worked out
double calcP(const TCal& k, double f, double f1, double f2, double tp) {
    if (f1 == f2 || f == f1) return 0;
    const double a0 = k.calP[24] / ((f - f1) / (f2 - f1)), a1 = tp * 0.01;
    double p = 0.0, a0j = 1.0;
    for (int j = 0; j < 6; j++) {
        double a1k = 1.0;
        for (int i = 0; i < 4; i++) { p += a0j * a1k * k.calP[4 * j + i]; a1k *= a1; }
        a0j *= a0;
    }
    return std::isfinite(p) ? p : 0;
}
// rs41mod.c Ph: pressure (hPa) of the standard atmosphere at height h (m), for the sondes without a pressure sensor
double stdPressure(double h) {
    const double gMR = 9.80665 * 0.0289644 / 8.31446;
    double Pb = 1013.25, Tb = 288.15, Lb = -0.0065, hb = 0;
    if (h > 32000) { Pb = 8.6802; Tb = 228.65; Lb = 0.0028; hb = 32000; }
    else if (h > 20000) { Pb = 54.7489; Tb = 216.65; Lb = 0.001; hb = 20000; }
    else if (h > 11000) { Pb = 226.321; Tb = 216.65; Lb = 0; hb = 11000; }
    return Lb == 0 ? Pb * std::exp(-gMR * (h - hb) / Tb) : Pb * std::pow(1.0 + Lb * (h - hb) / Tb, -gMR / Lb);
}

// days since 1970-01-01 of a calendar date
int64_t daysFromCivil(int y, int m, int d) {
    y -= m <= 2;
    const int era = y / 400, yoe = y - era * 400, doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1, doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return (int64_t)era * 146097 + doe - 719468;
}

const uint64_t kHeaderBits = [] {      // first bit sent in the top bit
    uint64_t v = 0;
    for (int i = 0; i < 8; i++) {
        const uint8_t b = (uint8_t)(kHeader[i] ^ kMask[i]);
        for (int k = 0; k < 8; k++) v = (v << 1) | ((b >> k) & 1);
    }
    return v;
}();

} // namespace

const uint8_t* rs41Mask() { return kMask; }

Rs41Ptu rs41Ptu(const uint8_t* cal, const uint32_t m[12], int pTemp, bool haveHum, bool havePress, double altM) {
    Rs41Ptu o;
    const TCal k = readCal(cal);
    double T, TH;
    if (calcT(k, k.co, k.ca, m[0], m[1], m[2], T)) { o.hasTemp = true; o.tempC = T; }
    double P = 0;
    if (havePress) {
        P = calcP(k, m[9], m[10], m[11], pTemp);
        if (P > 0 && P < 1200) { o.hasPressure = true; o.pressureHpa = P; }
    } else if (std::isfinite(altM)) P = stdPressure(altM);
    if (haveHum && o.hasTemp && m[4] > 0 && m[5] > m[4] && k.calH[0] > 1 && calcT(k, k.co2, k.ca2, m[6], m[7], m[8], TH)) {
        const double rh = rawRH(k, m[3], m[4], m[5], T, TH, P);
        if (std::isfinite(rh)) { o.hasHumidity = true; o.humidity = std::clamp(rh, 0.0, 100.0); }
    }
    return o;
}

uint16_t rs41Crc16(const uint8_t* p, int n) {
    uint32_t rem = 0xFFFF;
    for (int i = 0; i < n; i++) {
        rem ^= (uint32_t)p[i] << 8;
        for (int j = 0; j < 8; j++) rem = (rem & 0x8000) ? ((rem << 1) ^ 0x1021) & 0xFFFF : (rem << 1) & 0xFFFF;
    }
    return (uint16_t)rem;
}

void rs41RsParity(const uint8_t* data, int k, uint8_t* parity24) {
    const Gf& g = gf();
    std::vector<uint8_t> r((size_t)(24 + k), 0);
    for (int i = 0; i < k; i++) r[(size_t)(24 + i)] = data[i];
    for (int i = 24 + k - 1; i >= 24; i--) {
        const uint8_t c = r[(size_t)i];
        if (!c) continue;
        for (int j = 0; j <= 24; j++) r[(size_t)(i - 24 + j)] ^= g.mul(c, g.gen[j]);
    }
    for (int i = 0; i < 24; i++) parity24[i] = r[(size_t)i];
}

int rs41RsDecode(uint8_t* cw, int n) {
    const Gf& g = gf();
    if (n <= 24 || n > 255) return -1;
    uint8_t S[24];
    bool any = false;
    for (int j = 0; j < 24; j++) {
        uint8_t s = 0;
        for (int i = n - 1; i >= 0; i--) s = (uint8_t)(g.mul(s, g.exp[j]) ^ cw[i]);
        S[j] = s;
        any |= s != 0;
    }
    if (!any) return 0;
    // Berlekamp-Massey
    uint8_t C[25] = {1}, B[25] = {1}, T[25];
    int L = 0, m = 1;
    uint8_t b = 1;
    for (int nn = 0; nn < 24; nn++) {
        uint8_t d = S[nn];
        for (int i = 1; i <= L; i++) d ^= g.mul(C[i], S[nn - i]);
        if (d == 0) { m++; continue; }
        const uint8_t coef = g.div(d, b);
        if (2 * L <= nn) {
            std::memcpy(T, C, sizeof C);
            for (int i = 0; i + m <= 24; i++) C[i + m] ^= g.mul(coef, B[i]);
            L = nn + 1 - L;
            std::memcpy(B, T, sizeof B);
            b = d; m = 1;
        } else {
            for (int i = 0; i + m <= 24; i++) C[i + m] ^= g.mul(coef, B[i]);
            m++;
        }
    }
    if (L > 12 || L == 0) return -1;
    // roots of C(x) at x = alpha^-pos
    int pos[12], np = 0;
    for (int p = 0; p < 255; p++) {
        const int e = (255 - p) % 255;
        uint8_t v = 0;
        for (int i = L; i >= 0; i--) v = (uint8_t)(g.mul(v, g.exp[e]) ^ C[i]);
        if (v == 0) {
            if (np >= 12) return -1;
            pos[np++] = p;
        }
    }
    if (np != L) return -1;
    for (int i = 0; i < np; i++) if (pos[i] >= n) return -1;
    // error values: e = X * Omega(1/X) / C'(1/X), Omega = S * C mod x^24 (first consecutive root 0)
    uint8_t Om[24] = {};
    for (int i = 0; i < 24; i++) {
        uint8_t v = 0;
        for (int j = 0; j <= i && j <= L; j++) v ^= g.mul(C[j], S[i - j]);
        Om[i] = v;
    }
    uint8_t fix[12];
    for (int k = 0; k < np; k++) {
        const int p = pos[k];
        const int ex = (255 - p) % 255;                    // x = alpha^-p
        uint8_t om = 0;
        for (int i = 23; i >= 0; i--) om = (uint8_t)(g.mul(om, g.exp[ex]) ^ Om[i]);
        uint8_t dv = 0;                                    // C'(x): odd powers only
        for (int i = 1; i <= L; i += 2) dv ^= g.mul(C[i], g.exp[(ex * (i - 1)) % 255]);
        if (!dv) return -1;
        fix[k] = g.div(g.mul(g.exp[p], om), dv);
    }
    for (int k = 0; k < np; k++) cw[pos[k]] ^= fix[k];
    for (int j = 0; j < 24; j++) {                         // the result must be a codeword
        uint8_t s = 0;
        for (int i = n - 1; i >= 0; i--) s = (uint8_t)(g.mul(s, g.exp[j]) ^ cw[i]);
        if (s) { for (int k = 0; k < np; k++) cw[pos[k]] ^= fix[k]; return -1; }
    }
    return np;
}

// ------------------------------------------------------------------------------------------------ decoder

struct Rs41Decoder::Impl {
    // bit stage
    uint64_t sr = 0;
    bool collecting = false, inverted = false;
    int bitCount = 0, wantBits = 0;
    uint8_t cur = 0;
    std::vector<uint8_t> frame;
    double lastTime = -1;
    uint64_t badHeaderOk = 0;
    // calibration, per sonde
    std::string serial;
    uint8_t cal[kRs41CalFrames * 16] = {};
    bool chk[kRs41CalFrames] = {};
    int calDone = 0;
    double freqHz = 0;
    int killS = -1;

    void clearCal() {
        std::memset(cal, 0, sizeof cal);
        std::memset(chk, 0, sizeof chk);
        calDone = 0; freqHz = 0; killS = -1;
    }
    bool have(int a, int b) const { for (int i = a; i <= b; i++) if (!chk[i]) return false; return true; }
    // the type the sonde itself reports, empty until both of its subframes arrived
    std::string typeText() const {
        std::string t;
        if (chk[0x21] && chk[0x22]) for (int i = 0; i < 9 && cal[kOfType + i] > 32 && cal[kOfType + i] < 127; i++) t.push_back((char)cal[kOfType + i]);
        return t;
    }
};

Rs41Decoder::Rs41Decoder() : p_(std::make_unique<Impl>()) { p_->frame.assign(kRs41FrameLenExt, 0); }
Rs41Decoder::~Rs41Decoder() = default;
double Rs41Decoder::announcedFreqHz() const { return p_->freqHz; }
int Rs41Decoder::calibrationDone() const { return p_->calDone; }

void Rs41Decoder::reset() {
    p_->sr = 0; p_->collecting = false; p_->bitCount = 0; p_->lastTime = -1;
}

bool Rs41Decoder::decodeFrame(uint8_t* f, int len, SondeFix& fix) {
    Impl& s = *p_;
    if (len != kRs41FrameLen && len != kRs41FrameLenExt) return false;
    if (std::memcmp(f, kHeader, 8) != 0) return false;
    fix = SondeFix();
    fix.type = "RS41";
    // Reed-Solomon: two interleaved codewords
    const int k = (len - 56) / 2, n = 24 + k;
    int corrected = 0;
    bool rsFail = false;
    for (int w = 0; w < 2; w++) {
        uint8_t cw[255];
        for (int i = 0; i < 24; i++) cw[i] = f[8 + 24 * w + i];
        for (int i = 0; i < k; i++) cw[24 + i] = f[56 + 2 * i + w];
        const int r = rs41RsDecode(cw, n);
        if (r < 0) { rsFail = true; continue; }
        if (r > 0) {
            corrected += r;
            for (int i = 0; i < 24; i++) f[8 + 24 * w + i] = cw[i];
            for (int i = 0; i < k; i++) f[56 + 2 * i + w] = cw[24 + i];
        }
    }
    fix.corrected = corrected;
    // blocks
    const uint8_t* st = nullptr; const uint8_t* ptu = nullptr; const uint8_t* g1 = nullptr; const uint8_t* g3 = nullptr;
    const uint8_t* pdt = nullptr; const uint8_t* sat2 = nullptr;
    bool encrypted = false;
    int stLen = 0, ptuLen = 0, goodBlocks = 0, badBlocks = 0;
    int pos = 0x39;
    while (pos + 4 <= len) {
        const int id = f[pos], bl = f[pos + 1];
        if (id < 0x76 || id > 0x9F) break;                 // 0x96 stands before the position in firmware 0x50DD
        if (pos + 4 + bl > len) { badBlocks++; break; }
        const bool ok = endian::loadLe16(f + pos + 2 + bl) == rs41Crc16(f + pos + 2, bl);
        if (!ok) { badBlocks++; pos += bl + 4; continue; }
        goodBlocks++;
        if (id == 0x79) { st = f + pos + 2; stLen = bl; }
        else if ((id == 0x7A && bl >= 42) || (id == 0x7F && bl >= 27)) { ptu = f + pos + 2; ptuLen = bl; }   // 0x7F: no pressure (RS41-SGM)
        else if (id == 0x82 && bl >= 26) pdt = f + pos + 2;  // position, velocity, date and time (firmware 0x50DD, instead of 0x7C and 0x7B)
        else if (id == 0x83 && bl >= 41) sat2 = f + pos + 2; // its satellites
        else if (id == 0x80) encrypted = true;               // RS41-SGM with an encrypted payload: only the status block is readable
        else if (id == 0x7C && bl >= 6) g1 = f + pos + 2;
        else if (id == 0x7B && bl >= 21) g3 = f + pos + 2;
        pos += bl + 4;
    }
    fix.crcOk = st != nullptr && stLen >= 40 && badBlocks == 0 && goodBlocks >= 3 && !rsFail;
    if (!fix.crcOk && st == nullptr) { s.badHeaderOk++; return true; }
    if (st && stLen >= 40) {
        fix.frame = endian::loadLe16(st);
        std::string ser;
        for (int i = 0; i < 8; i++) { const char c = (char)st[2 + i]; if (c >= 32 && c < 127) ser.push_back(c); }
        while (!ser.empty() && ser.back() == ' ') ser.pop_back();
        fix.serial = ser;
        fix.batteryV = st[10] / 10.0;
        if (ser != s.serial) { s.clearCal(); s.serial = ser; }
        const int calfr = st[23];
        if (calfr < kRs41CalFrames && !s.chk[calfr]) {
            std::memcpy(s.cal + calfr * 16, st + 24, 16);
            s.chk[calfr] = true;
            s.calDone++;
            // rs41mod.c: 400 MHz + 40 kHz * byte 1 + the top two bits of byte 0 in 10 kHz steps
            if (calfr == 0) s.freqHz = (400000.0 + 40.0 * s.cal[3] + 10.0 * (s.cal[2] >> 6)) * 1000.0;
            if (calfr == 2) { const int kt = endian::loadLe16(s.cal + 32 + 7); s.killS = (kt == 0xFFFF) ? -1 : kt; }
        }
        fix.burstKillS = s.killS;
    }
    const std::string type = s.typeText();
    fix.subtype = encrypted ? "RS41-SGM" : type.compare(0, 5, "RS41-") == 0 ? type : "";
    if (g1) {
        const int week = endian::loadLe16(g1);
        const uint32_t tow = endian::loadLe32(g1 + 2);
        if (week > 0 && tow < 604800000u) { fix.hasTime = true; fix.unixTime = sondegeo::gpsToUnix(week, tow / 1000.0); fix.sondeAheadS = sondegeo::kGpsMinusUtcS; }
    }
    if (pdt) {                                               // UTC, no leap seconds to take off (rs41mod.c get_posdatetime)
        const int y = endian::loadLe16(pdt + 18), mo = pdt[20], d = pdt[21], hh = pdt[22], mi = pdt[23], ss = pdt[24], cs = pdt[25];
        if (y >= 2000 && y < 2200 && mo >= 1 && mo <= 12 && d >= 1 && d <= 31 && hh < 24 && mi < 60 && ss <= 60) {
            fix.hasTime = true;
            fix.unixTime = (double)daysFromCivil(y, mo, d) * 86400.0 + hh * 3600 + mi * 60 + ss + (cs < 100 ? cs / 100.0 : 0.0);
            fix.sondeAheadS = 0;
        }
    }
    if (g3 || pdt) {
        const bool own = g3 != nullptr;                      // both blocks start with the same position and velocity fields
        if (!own) g3 = pdt;
        const double X = (int32_t)endian::loadLe32(g3) / 100.0, Y = (int32_t)endian::loadLe32(g3 + 4) / 100.0, Z = (int32_t)endian::loadLe32(g3 + 8) / 100.0;
        const double r = std::sqrt(X * X + Y * Y + Z * Z);
        if (own) fix.sats = g3[18];
        if (r > 6.3e6 && r < 6.5e6) {
            sondegeo::ecefToLla(X, Y, Z, fix.lat, fix.lon, fix.altM);
            fix.hasPos = true;
            const double vx = (int16_t)endian::loadLe16(g3 + 12) / 100.0, vy = (int16_t)endian::loadLe16(g3 + 14) / 100.0, vz = (int16_t)endian::loadLe16(g3 + 16) / 100.0;
            double e, nn, u;
            sondegeo::ecefVelToEnu(fix.lat, fix.lon, vx, vy, vz, e, nn, u);
            fix.hasVel = true;
            fix.hSpeed = std::hypot(e, nn);
            fix.vSpeed = u;
            double h = std::atan2(e, nn) * 180 / sondegeo::kPi;
            if (h < 0) h += 360;
            fix.headingDeg = h;
        }
    }
    if (sat2) {                                              // 168 satellite bits after 4 bytes, then a 4 bit status for each satellite heard
        int n = 0;
        for (int i = 25; i < 41; i++) n += (sat2[i] & 15 ? 1 : 0) + (sat2[i] >> 4 ? 1 : 0);
        fix.sats = n;
    }
    // temperature, pressure (RS41-SGP) and humidity from the calibration collected so far. The humidity waits for the whole of the sensor's
    // calibration, so that every value shown and uploaded is the exact one.
    if (ptu && s.chk[3] && s.chk[4] && s.chk[5] && s.chk[6]) {
        uint32_t m[12] = {};
        for (int i = 0; i < ptuLen / 3 && i < 12; i++) m[i] = endian::loadLe24(ptu + 3 * i);
        const bool hum = s.have(0x07, 0x13) && s.have(0x2A, 0x2E);
        const bool press = ptuLen >= 40 && type.compare(0, 8, "RS41-SGP") == 0 && s.have(0x25, 0x2A);
        const Rs41Ptu q = rs41Ptu(s.cal, m, ptuLen >= 40 ? (int16_t)endian::loadLe16(ptu + 38) : 0, hum, press, fix.hasPos ? fix.altM : NAN);
        fix.hasTemp = q.hasTemp; fix.tempC = q.tempC;
        fix.hasHumidity = q.hasHumidity; fix.humidity = q.humidity;
        fix.hasPressure = q.hasPressure; fix.pressureHpa = q.pressureHpa;
    }
    if (s.calDone < kRs41CalFrames) fix.note = "calibrating " + std::to_string(s.calDone) + "/" + std::to_string(kRs41CalFrames);
    if (!fix.crcOk) s.badHeaderOk++;
    return true;
}

void Rs41Decoder::push(const uint8_t* sym, size_t n, double timeSec, std::vector<SondeFix>& out) {
    Impl& s = *p_;
    const double dt = 1.0 / 4800.0;
    if (s.lastTime >= 0 && timeSec - s.lastTime > 4 * dt) { s.collecting = false; s.sr = 0; }     // a gap: whatever was half received is lost
    s.lastTime = timeSec + (double)n * dt;
    for (size_t i = 0; i < n; i++) {
        const uint8_t bit = sym[i] & 1;
        s.sr = (s.sr << 1) | bit;
        if (!s.collecting) {
            const int dn = bits::popcount64(s.sr ^ kHeaderBits), di = bits::popcount64(s.sr ^ ~kHeaderBits);
            if (dn <= 1 || di <= 1) {
                s.collecting = true;
                s.inverted = di < dn;
                s.bitCount = 0; s.cur = 0;
                s.wantBits = (kRs41FrameLen - 8) * 8;
                std::memcpy(s.frame.data(), kHeader, 8);
            }
            continue;
        }
        const uint8_t b = s.inverted ? (uint8_t)(bit ^ 1) : bit;
        s.cur = (uint8_t)(s.cur | (b << (s.bitCount & 7)));            // LSB first
        s.bitCount++;
        if ((s.bitCount & 7) == 0) {
            const int idx = 8 + (s.bitCount >> 3) - 1;
            s.frame[(size_t)idx] = (uint8_t)(s.cur ^ kMask[idx & 63]);
            s.cur = 0;
            if (idx == 0x38 && s.frame[0x38] == 0xF0) s.wantBits = (kRs41FrameLenExt - 8) * 8;
        }
        if (s.bitCount == s.wantBits) {
            s.collecting = false;
            s.sr = 0;
            SondeFix fx;
            const int len = 8 + (s.bitCount >> 3);
            if (decodeFrame(s.frame.data(), len, fx)) out.push_back(fx);
        }
    }
}

// ------------------------------------------------------------------------------------------------ builder

Rs41Cal rs41MakeCal(double freqHz, int killTimerS, const char* type) {
    Rs41Cal c;
    // subframe 0: announced frequency in 10 kHz steps: 400 MHz + 40 kHz * k1 + 10 kHz * (top two bits of k0)
    const int steps = (int)std::lround((freqHz / 1000.0 - 400000.0) / 10.0);
    c.bytes[2] = (uint8_t)((steps & 3) << 6); c.bytes[3] = (uint8_t)(steps >> 2);
    // subframe 2: kill timer
    const int kt = killTimerS < 0 ? 0xFFFF : std::min(killTimerS, 0xFFFE);
    c.bytes[32 + 7] = (uint8_t)(kt & 255); c.bytes[32 + 8] = (uint8_t)(kt >> 8);
    // temperature: reference resistors, T(R) polynomial (Pt1000 fit over -95..+50 C), scale, offset, gain
    putF32(c.bytes + kOfRf1, 750.f); putF32(c.bytes + kOfRf2, 1100.f);
    putF32(c.bytes + kOfCo1, -245.38665f); putF32(c.bytes + kOfCo1 + 4, 0.234898627f); putF32(c.bytes + kOfCo1 + 8, 1.04790903e-5f);
    putF32(c.bytes + kOfCalT1, 1.0f); putF32(c.bytes + kOfCalT1 + 4, 0.f); putF32(c.bytes + kOfCalT1 + 8, 0.f);
    // humidity: reference capacitors, the sensor's capacitance, its matrix (powers of the capacitance change x powers of the temperature),
    // its own temperature sensor (here the same as the other), the pressure correction
    putF32(c.bytes + kOfCf1, 0.f); putF32(c.bytes + kOfCf2, 47.f);
    putF32(c.bytes + kOfCalH, 45.9f); putF32(c.bytes + kOfCalH + 4, 4.8f);
    static const float kMtx[3][6] = {{-0.4f, 0.9f, -0.5f, 0.2f, 0.f, 0.f}, {118.f, -24.f, 11.f, -4.f, 1.5f, -0.6f}, {-9.f, 3.f, -1.f, 0.4f, 0.f, 0.f}};
    for (int j = 0; j < 3; j++) for (int k = 0; k < 6; k++) putF32(c.bytes + kOfMtxH + 4 * (6 * j + k), kMtx[j][k]);
    for (int k = 0; k < 24; k++) c.bytes[kOfCo2 + k] = c.bytes[(k < 12 ? kOfCo1 : kOfCalT1 - 12) + k];
    static const float kHp[3] = {0.18f, 0.35f, 0.6f};
    static const float kHt[12] = {0.12f, -0.03f, 0.01f, 0.f, 0.08f, 0.02f, 0.f, 0.f, 0.05f, 0.f, 0.f, 0.f};
    for (int k = 0; k < 3; k++) putF32(c.bytes + kOfCorHp + 4 * k, kHp[k]);
    for (int k = 0; k < 12; k++) putF32(c.bytes + kOfCorHt + 4 * k, kHt[k]);
    // pressure: -180 + 420 / ratio, with a small temperature term
    putF32(c.bytes + kOfCalP, -180.f); putF32(c.bytes + kOfCalP + 4, 420.f); putF32(c.bytes + kOfCalP + 24, 1.f); putF32(c.bytes + kOfCalP + 28, 0.05f);
    for (int k = 0; k < 9 && type && type[k]; k++) c.bytes[kOfType + k] = (uint8_t)type[k];
    return c;
}

namespace {
constexpr uint32_t kTf1 = 132630, kTf2 = 193349, kHf1 = 464547, kHf2 = 532098;     // reference counts of the example frame in rs41.txt
constexpr uint32_t kPf1 = 280000, kPf2 = 460000;
}

void rs41PtuCounts(const Rs41Cal& cal, double tempC, double rh, double pressureHpa, double altM, uint32_t meas[12]) {
    const TCal k = readCal(cal.bytes);
    for (int i = 0; i < 12; i++) meas[i] = 0;
    // temperature: invert p0 + p1 R + p2 R^2 + c1 = T / (1 + c2) for R (the root near the sensor's range)
    const double target = tempC / (1.0 + k.ca[2]) - k.ca[1] - k.co[0];
    double R = (target) / k.co[1];
    for (int i = 0; i < 20; i++) R -= (k.co[1] * R + k.co[2] * R * R - target) / (k.co[1] + 2 * k.co[2] * R);
    const double Rc = R / k.ca[0];
    const double g = (double)(kTf2 - kTf1) / (k.rf2 - k.rf1);
    const double Rb = ((double)kTf1 * k.rf2 - (double)kTf2 * k.rf1) / (double)(kTf2 - kTf1);
    const double fT = g * (Rc + Rb);
    meas[0] = (uint32_t)std::lround(fT); meas[1] = kTf1; meas[2] = kTf2;
    meas[6] = meas[0]; meas[7] = kTf1; meas[8] = kTf2;      // the humidity sensor's own temperature: the same here
    // pressure: the count that gives pressureHpa (falls with the count), at a sensor temperature of 0 C
    const auto solve = [](double lo, double hi, bool rising, double want, auto&& value) {
        for (int i = 0; i < 40; i++) { const double mid = 0.5 * (lo + hi); if ((value(mid) < want) == rising) lo = mid; else hi = mid; }
        return (uint32_t)std::lround(0.5 * (lo + hi));
    };
    const bool sgp = cal.bytes[kOfType + 7] == 'P';
    if (sgp) { meas[10] = kPf1; meas[11] = kPf2; meas[9] = solve(kPf1 + 1, kPf1 + 20.0 * (kPf2 - kPf1), false, pressureHpa, [&](double f) { return calcP(k, f, kPf1, kPf2, 0); }); }
    // humidity: the count that gives rh with the pressure the receiver will use
    const double P = sgp ? calcP(k, meas[9], kPf1, kPf2, 0) : stdPressure(altM);
    double T = 0;
    calcT(k, k.co, k.ca, meas[0], meas[1], meas[2], T);
    meas[4] = kHf1; meas[5] = kHf2;
    meas[3] = solve(kHf1 + 0.8 * (kHf2 - kHf1), kHf1 + 1.4 * (kHf2 - kHf1), true, rh, [&](double f) { return rawRH(k, f, kHf1, kHf2, T, T, P); });
}

std::vector<uint8_t> rs41Frame(const SondeTruth& t, const Rs41Cal& cal, int subframe, bool fw50dd) {
    std::vector<uint8_t> f(kRs41FrameLen, 0);
    std::memcpy(f.data(), kHeader, 8);
    f[0x38] = 0x0F;
    auto block = [&](int pos, int id, int len) {            // data is written by the caller at pos + 2; returns the CRC fixer
        f[(size_t)pos] = (uint8_t)id; f[(size_t)pos + 1] = (uint8_t)len;
    };
    auto seal = [&](int pos) {
        const int len = f[(size_t)pos + 1];
        const uint16_t c = rs41Crc16(f.data() + pos + 2, len);
        f[(size_t)pos + 2 + len] = (uint8_t)(c & 255); f[(size_t)pos + 3 + len] = (uint8_t)(c >> 8);
    };
    // 0x79 status
    block(0x39, 0x79, 0x28);
    uint8_t* d = &f[0x3B];
    d[0] = (uint8_t)(t.frame & 255); d[1] = (uint8_t)((t.frame >> 8) & 255);
    for (int i = 0; i < 8; i++) d[2 + i] = i < (int)t.serial.size() ? (uint8_t)t.serial[(size_t)i] : (uint8_t)' ';
    d[10] = (uint8_t)std::lround(std::clamp(t.batteryV, 0.0, 25.0) * 10);
    static const uint8_t kMid[12] = {0x00, 0x00, 0x03, 0x00, 0x00, 0x0a, 0x00, 0x00, 0x2f, 0x00, 0x07, 0x32};   // as in the example frame
    std::memcpy(d + 11, kMid, 12);
    d[23] = (uint8_t)(subframe % kRs41CalFrames);
    std::memcpy(d + 24, cal.bytes + (subframe % kRs41CalFrames) * 16, 16);
    seal(0x39);
    // 0x7A PTU
    block(0x65, 0x7A, 42);
    uint32_t m[12];
    rs41PtuCounts(cal, t.tempC, t.humidity, t.pressureHpa, t.altM, m);
    for (int i = 0; i < 12; i++) { f[0x67 + 3 * (size_t)i] = (uint8_t)m[i]; f[0x68 + 3 * (size_t)i] = (uint8_t)(m[i] >> 8); f[0x69 + 3 * (size_t)i] = (uint8_t)(m[i] >> 16); }
    seal(0x65);
    const auto posVel = [&](size_t at) {                     // ECEF position (cm) and velocity (cm/s): the same fields in 0x7B and 0x82
        double x, y, z;
        sondegeo::llaToEcef(t.lat, t.lon, t.altM, x, y, z);
        double vx, vy, vz;
        const double hd = t.headingDeg * sondegeo::kPi / 180;
        sondegeo::enuVelToEcef(t.lat, t.lon, t.hSpeed * std::sin(hd), t.hSpeed * std::cos(hd), t.vSpeed, vx, vy, vz);
        const int32_t pos3[3] = {(int32_t)std::llround(x * 100), (int32_t)std::llround(y * 100), (int32_t)std::llround(z * 100)};
        for (int a = 0; a < 3; a++) for (int i = 0; i < 4; i++) f[at + 4 * (size_t)a + (size_t)i] = (uint8_t)((uint32_t)pos3[a] >> (8 * i));
        const int16_t v3[3] = {(int16_t)std::clamp(std::lround(vx * 100), -32767L, 32767L), (int16_t)std::clamp(std::lround(vy * 100), -32767L, 32767L), (int16_t)std::clamp(std::lround(vz * 100), -32767L, 32767L)};
        for (int a = 0; a < 3; a++) { f[at + 12 + 2 * (size_t)a] = (uint8_t)((uint16_t)v3[a] & 255); f[at + 13 + 2 * (size_t)a] = (uint8_t)((uint16_t)v3[a] >> 8); }
    };
    if (fw50dd) {
        // firmware 0x50DD: 0x96, then position, velocity, date and time in one block, the satellites, padding
        block(0x93, 0x96, 10); seal(0x93);
        block(0xA1, 0x82, 38);
        posVel(0xA3);
        const int64_t cs = (int64_t)std::llround(t.unixTime * 100.0), day = cs / 8640000;
        const int64_t s = cs / 100 % 86400;
        int y = 1970, mo = 1;
        while (daysFromCivil(y + 1, 1, 1) <= day) y++;
        while (mo < 12 && daysFromCivil(y, mo + 1, 1) <= day) mo++;
        const uint8_t dt[8] = {(uint8_t)(y & 255), (uint8_t)(y >> 8), (uint8_t)mo, (uint8_t)(day - daysFromCivil(y, mo, 1) + 1), (uint8_t)(s / 3600), (uint8_t)(s / 60 % 60), (uint8_t)(s % 60), (uint8_t)(cs % 100)};
        std::memcpy(&f[0xB5], dt, 8);
        seal(0xA1);
        block(0xCB, 0x83, 41);
        for (int i = 0; i < t.sats && i < 32; i++) { f[0xD1 + (size_t)(5 * i / 8)] |= (uint8_t)(1 << (5 * i % 8)); f[0xE6 + (size_t)(i / 2)] |= (uint8_t)(i & 1 ? 0x70 : 0x07); }
        seal(0xCB);
        block(0xF8, 0x76, 68); seal(0xF8);
    } else {
        // 0x7C GPS time and satellite table
        block(0x93, 0x7C, 30);
        const double gps = t.unixTime + sondegeo::kGpsMinusUtcS - sondegeo::kGpsEpochUnix;
        const int week = (int)std::floor(gps / 604800.0);
        const uint32_t towMs = (uint32_t)std::llround((gps - week * 604800.0) * 1000.0);
        f[0x95] = (uint8_t)(week & 255); f[0x96] = (uint8_t)(week >> 8);
        for (int i = 0; i < 4; i++) f[0x97 + (size_t)i] = (uint8_t)(towMs >> (8 * i));
        for (int i = 0; i < 12; i++) {
            if (i < t.sats) { f[0x9B + 2 * (size_t)i] = (uint8_t)(1 + 2 * i); f[0x9C + 2 * (size_t)i] = (uint8_t)(0xB0 + i); }
            else { f[0x9B + 2 * (size_t)i] = 0xFF; f[0x9C + 2 * (size_t)i] = 0x00; }
        }
        seal(0x93);
        // 0x7D raw measurements: not used by the receiver, zeros
        block(0xB5, 0x7D, 89);
        seal(0xB5);
        // 0x7B position and velocity
        block(0x112, 0x7B, 21);
        posVel(0x114);
        f[0x126] = (uint8_t)t.sats; f[0x127] = 0x04; f[0x128] = 0x10;
        seal(0x112);
        // 0x76 padding block
        block(0x12B, 0x76, 17);
        seal(0x12B);
    }
    // Reed-Solomon parity
    const int k = (kRs41FrameLen - 56) / 2;
    for (int w = 0; w < 2; w++) {
        uint8_t data[231];
        for (int i = 0; i < k; i++) data[i] = f[(size_t)(56 + 2 * i + w)];
        rs41RsParity(data, k, &f[(size_t)(8 + 24 * w)]);
    }
    return f;
}

std::vector<uint8_t> rs41Symbols(const std::vector<uint8_t>& frame, bool preamble) {
    std::vector<uint8_t> s;
    s.reserve(frame.size() * 8 + 320);
    if (preamble) for (int i = 0; i < 320; i++) s.push_back((uint8_t)(i & 1));
    for (size_t i = 0; i < frame.size(); i++) {
        const uint8_t b = (uint8_t)(frame[i] ^ kMask[i & 63]);
        for (int k = 0; k < 8; k++) s.push_back((uint8_t)((b >> k) & 1));
    }
    return s;
}

} // namespace dect2
