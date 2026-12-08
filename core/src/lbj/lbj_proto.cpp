// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// LBJ message layer: the numeric pages of the five railway addresses.
#include "dect2/lbj/lbj_proto.h"
#include "dect2/railway/railway_proto.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <iconv.h>
#endif

namespace dect2::lbj {
namespace {

constexpr double kPairSec = 5.0, kNever = -1e9;
constexpr size_t kBasicChars = 15, kDetailChars = 50, kDetailMin = 47;

bool allDigits(const std::string& s) {
    return !s.empty() && std::all_of(s.begin(), s.end(), [](char c) { return c >= '0' && c <= '9'; });
}

bool blank(const std::string& s) { return s.find_first_not_of(" -*?") == std::string::npos; }

std::string trimmed(const std::string& s) {
    const size_t a = s.find_first_not_of(' ');
    return a == std::string::npos ? std::string() : s.substr(a, s.find_last_not_of(' ') - a + 1);
}

int nibble(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    switch (c) {
    case '*': case '.': return 10;
    case 'U': return 11;
    case ' ': return 12;
    case '-': return 13;
    case ')': case ']': return 14;
    case '(': case '[': return 15;
    default: return -1;
    }
}

// pairs of numeric characters -> bytes; false when one of them has no binary value
bool bytesOf(const std::string& s, std::string& out) {
    out.clear();
    for (size_t i = 0; i + 1 < s.size(); i += 2) {
        const int hi = nibble(s[i]), lo = nibble(s[i + 1]);
        if (hi < 0 || lo < 0) return false;
        out += char((hi << 4) | lo);
    }
    return true;
}

std::string gbkToUtf8(const std::string& in) {
    if (in.empty()) return {};
#ifdef _WIN32
    const int wn = MultiByteToWideChar(936, MB_ERR_INVALID_CHARS, in.data(), (int)in.size(), nullptr, 0);
    if (wn <= 0) return {};
    std::wstring w((size_t)wn, L'\0');
    MultiByteToWideChar(936, MB_ERR_INVALID_CHARS, in.data(), (int)in.size(), w.data(), wn);
    const int un = WideCharToMultiByte(CP_UTF8, 0, w.data(), wn, nullptr, 0, nullptr, nullptr);
    if (un <= 0) return {};
    std::string out((size_t)un, '\0');
    WideCharToMultiByte(CP_UTF8, 0, w.data(), wn, out.data(), un, nullptr, nullptr);
    return out;
#else
    iconv_t cd = iconv_open("UTF-8", "GBK");
    if (cd == (iconv_t)-1) return {};
    std::string source = in, out(in.size() * 4 + 8, '\0');
    char* from = source.data();
    char* to = out.data();
    size_t fromLeft = source.size(), toLeft = out.size();
    const bool ok = iconv(cd, &from, &fromLeft, &to, &toLeft) != (size_t)-1 && fromLeft == 0;
    iconv_close(cd);
    if (!ok) return {};
    out.resize(out.size() - toLeft);
    return out;
#endif
}

bool hasControl(const std::string& utf8) {
    for (size_t i = 0; i < utf8.size(); i++) {
        const auto c = (unsigned char)utf8[i];
        if (c < 0x20 || c == 0x7F) return true;
        if (c == 0xC2 && i + 1 < utf8.size() && (unsigned char)utf8[i + 1] < 0xA0) return true;
    }
    return false;
}

std::string routeName(const std::string& digits) {
    std::string raw;
    if (!bytesOf(digits, raw)) return {};
    while (!raw.empty() && (raw.back() == '\0' || raw.back() == '\xFF')) raw.pop_back();
    const std::string name = gbkToUtf8(raw);
    return hasControl(name) ? std::string() : trimmed(name);
}

std::string trainPrefix(const std::string& digits) {
    std::string raw, out;
    if (!bytesOf(digits, raw)) return {};
    for (char c : raw) {
        if (c == '\0') continue;
        if ((unsigned char)c < 0x20 || (unsigned char)c > 0x7E) return {};
        out += c;
    }
    return trimmed(out);
}

enum class Basic { Ok, Empty, Bad };

Basic parseBasic(const std::string& text, LbjMessage& m) {
    if (blank(text)) return Basic::Empty;
    std::vector<std::string> field;
    if (text.size() == kBasicChars) {
        for (size_t i = 0; i < kBasicChars; i += 5) field.push_back(trimmed(text.substr(i, 5)));
    } else {
        for (size_t a = text.find_first_not_of(' '); a != std::string::npos;) {
            const size_t b = text.find(' ', a);
            field.push_back(text.substr(a, b == std::string::npos ? b : b - a));
            a = b == std::string::npos ? b : text.find_first_not_of(' ', b);
        }
        if (field.size() != 3) return Basic::Bad;
    }
    const std::string& train = field[0];
    if (!allDigits(train) || train.size() > 5) return Basic::Bad;
    m.trainBase = std::to_string(std::stoi(train));
    m.train = m.trainBase;
    m.direction = (train.back() - '0') % 2 == 0 ? "up" : "down";
    if (!blank(field[1])) {
        if (!allDigits(field[1]) || field[1].size() > 3 || std::stoi(field[1]) > 400) return Basic::Bad;
        m.speedKmh = std::to_string(std::stoi(field[1]));
    }
    if (!blank(field[2])) {
        const bool negative = field[2][0] == '-';
        const std::string digits = field[2].substr(negative ? 1 : 0);
        if (!allDigits(digits) || digits.size() > 5) return Basic::Bad;
        const int tenths = std::stoi(digits);
        m.kmMarker = (negative ? "-" : "") + std::to_string(tenths / 10) + "." + std::to_string(tenths % 10);
    }
    return Basic::Ok;
}

bool parseDetail(const std::string& text, LbjMessage& m) {
    if (text.size() < kDetailMin) return false;
    m.detailed = true;
    m.prefix = trainPrefix(text.substr(0, 4));
    const std::string code = text.substr(4, 4), serial = text.substr(8, 4);
    if (allDigits(code)) m.locoCode = code;
    if (allDigits(serial)) m.locoSerial = serial;
    if (!m.locoCode.empty() && !m.locoSerial.empty()) m.loco = railway::lbjLocomotive(code + serial);
    m.cabEnd = text.substr(12, 2);
    m.route = routeName(text.substr(14, 16));
    m.unknownTail = text.substr(kDetailMin, 3);
    if (allDigits(text.substr(30, 17))) {
        const double lonMin = std::stoi(text.substr(33, 6)) / 10000.0, latMin = std::stoi(text.substr(41, 6)) / 10000.0;
        const double lon = std::stoi(text.substr(30, 3)) + lonMin / 60.0, lat = std::stoi(text.substr(39, 2)) + latMin / 60.0;
        if (lonMin < 60 && latMin < 60 && lon >= 70 && lon <= 140 && lat > 0 && lat <= 60) {
            m.longitude = lon;
            m.latitude = lat;
            m.positionValid = true;
        }
    }
    return true;
}

LbjMessage combine(const LbjMessage& basic, const LbjMessage& detail, double timeSec) {
    LbjMessage m = detail;
    m.trainBase = basic.trainBase;
    m.train = detail.prefix + basic.trainBase;
    m.speedKmh = basic.speedKmh;
    m.kmMarker = basic.kmMarker;
    m.direction = basic.direction;
    m.paired = true;
    m.crcOk = basic.crcOk && detail.crcOk;
    m.correctedBits = basic.correctedBits + detail.correctedBits;
    m.timeSec = timeSec;
    return m;
}

void forget(LbjSessionState& st) { st.basicSec = st.detailSec = kNever; }

bool reject(LbjSessionState& st) {
    st.rejected++;
    forget(st);
    return false;
}

} // namespace

bool isLbjAddress(uint32_t ric) {
    return ric == kAddrBasic || ric == kAddrBasicAlt || ric == kAddrDetail || ric == kAddrDetailAlt || ric == kAddrTime;
}

bool parsePage(const Page& p, double timeSec, LbjSessionState& st, LbjMessage& out) {
    if (!isLbjAddress(p.ric)) {
        forget(st);
        return false;
    }
    LbjMessage m;
    m.timeSec = timeSec;
    m.address = p.ric;
    m.correctedBits = p.fixed;
    m.crcOk = p.missing == 0 && p.digits.find('?') == std::string::npos && p.fixed <= 2;

    if (p.ric == kAddrTime) {
        m.timeSync = true;
        if (p.digits.size() >= 5) {
            const std::string hhmm = p.digits.substr(1, 4);
            if (allDigits(hhmm) && std::stoi(hhmm.substr(0, 2)) < 24 && std::stoi(hhmm.substr(2)) < 60) m.networkTime = hhmm.substr(0, 2) + ":" + hhmm.substr(2);
        }
        out = std::move(m);
        return true;
    }

    if (p.ric == kAddrDetail || p.ric == kAddrDetailAlt) {
        if (p.missing != 0 || !parseDetail(p.digits, m)) return reject(st);
        if (std::fabs(timeSec - st.basicSec) <= kPairSec) {
            out = combine(st.pendingBasic, m, timeSec);
            out.address = m.address;
            forget(st);
        } else {
            st.pendingDetail = m;
            st.detailSec = timeSec;
            st.basicSec = kNever;
            out = std::move(m);
        }
        return true;
    }

    // a basic address, possibly with the detail message in the same page
    const bool both = p.digits.size() >= kBasicChars + kDetailChars;
    const Basic result = parseBasic(both ? p.digits.substr(0, kBasicChars) : p.digits, m);
    if (result == Basic::Empty) {
        st.emptyFrames++;
        forget(st);
        return false;
    }
    if (result == Basic::Bad) return reject(st);
    if (both) {
        LbjMessage detail;
        detail.address = kAddrDetail;
        detail.crcOk = m.crcOk;
        if (p.missing == 0 && parseDetail(p.digits.substr(p.digits.size() - kDetailChars), detail)) out = combine(m, detail, timeSec);
        else {
            st.rejected++;
            out = std::move(m);
        }
        forget(st);
        return true;
    }
    if (std::fabs(timeSec - st.detailSec) <= kPairSec) {
        out = combine(m, st.pendingDetail, timeSec);
        forget(st);
    } else {
        st.pendingBasic = m;
        st.basicSec = timeSec;
        st.detailSec = kNever;
        out = std::move(m);
    }
    return true;
}

std::string formatBasic(const std::string& train, int speedKmh, int kmTenths) {
    char b[64];
    snprintf(b, sizeof b, "%-5s %3d %5d", train.c_str(), speedKmh, kmTenths);
    return b;
}

} // namespace dect2::lbj
