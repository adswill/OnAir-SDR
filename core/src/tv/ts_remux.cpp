// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/tv/ts_remux.h"

#include "dect2/tv/ts_proto.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace dect2 {
namespace {

constexpr size_t kPsiCap = 64;      // own PSI packets that may wait for a free slot
constexpr size_t kNameMax = 60;

int get12(const uint8_t* p) { return ((p[0] & 0x0F) << 8) | p[1]; }
int get13(const uint8_t* p) { return ((p[0] & 0x1F) << 8) | p[1]; }
int get16(const uint8_t* p) { return (p[0] << 8) | p[1]; }

void put13(uint8_t* p, int v) {     // keeps the three bits above the PID
    p[0] = uint8_t((p[0] & 0xE0) | ((v >> 8) & 0x1F));
    p[1] = uint8_t(v);
}

void push16(std::vector<uint8_t>& s, int v) {
    s.push_back(uint8_t(v >> 8));
    s.push_back(uint8_t(v));
}

// A section that starts and ends inside this packet and has a good CRC.
const uint8_t* wholeSection(const uint8_t* pk, int& len) {
    if (!(pk[1] & 0x40) || !(pk[3] & 0x10)) return nullptr;
    int off = 4;
    if (pk[3] & 0x20) off += 1 + pk[4];
    if (off >= 188) return nullptr;
    off += 1 + pk[off];             // pointer_field
    if (off + 3 > 188) return nullptr;
    len = 3 + get12(pk + off + 1);
    if (len < 8 || off + len > 188 || tsp::crc32(pk + off, len) != 0) return nullptr;
    return pk + off;
}

// section_length and CRC of a section built without them.
void finishSection(std::vector<uint8_t>& s) {
    const int n = int(s.size()) - 3 + 4;
    s[1] = uint8_t((s[1] & 0xF0) | ((n >> 8) & 0x0F));
    s[2] = uint8_t(n);
    const uint32_t c = tsp::crc32(s.data(), int(s.size()));
    push16(s, int(c >> 16));
    push16(s, int(c & 0xFFFF));
}

std::string cut(const std::string& s) {
    if (s.size() <= kNameMax) return s;
    size_t n = kNameMax;
    while (n > 0 && (uint8_t(s[n]) & 0xC0) == 0x80) n--;   // not inside a UTF-8 character
    return s.substr(0, n);
}

// A configured text is UTF-8; DVB marks that with a leading 0x15.
std::string dvbText(const std::string& s) {
    std::string t = cut(s);
    if (std::any_of(t.begin(), t.end(), [](char c) { return uint8_t(c) >= 0x80; })) t.insert(t.begin(), char(0x15));
    return t;
}

} // namespace

int TsRemux::Table::update(const std::vector<uint8_t>& now) {
    if (!body.empty() && body != now) version = (version + 1) & 31;
    body = now;
    return version;
}

TsRemux::TsRemux(std::vector<TsRemuxInput> inputs, const TsRemuxConfig& config)
    : in_(std::move(inputs)), st_(in_.size()), cfg_(config) {
    const double perSec = (cfg_.outBitrate > 0 ? cfg_.outBitrate : 1e6) / (188 * 8);
    patEvery_ = std::max(1L, std::lround(perSec * 0.1));
    sdtEvery_ = std::max(1L, std::lround(perSec * 0.5));
}

void TsRemux::forget(State& s) {
    s.credit = 0;
    s.programme = 0;
    s.pmtInPid = -1;
    s.havePmt = false;
    s.pids.clear();
    s.serviceType = 1;
    s.name.clear();
    s.provider.clear();
}

void TsRemux::updateShares() {
    double sum = 0;
    for (size_t k = 0; k < in_.size(); k++) {
        State& s = st_[k];
        const double rate = in_[k].rate ? in_[k].rate() : 0.0;
        const bool running = rate > 0;
        if (running != s.running) {
            forget(s);
            s.running = running;
            if (running && in_[k].flush) in_[k].flush();
        }
        s.share = 0;
        if (!running) continue;
        s.share = rate * 1.005 / (cfg_.outBitrate > 0 ? cfg_.outBitrate : 1.0);
        if (in_[k].queued && double(in_[k].queued()) * 188 * 8 > 0.3 * rate) s.share *= 1.1;
        sum += s.share;
    }
    if (sum > 0.98)
        for (State& s : st_) s.share *= 0.98 / sum;
}

void TsRemux::next(uint8_t* pk) {
    updateShares();
    if (patIn_-- <= 0) { queuePat(); patIn_ = patEvery_ - 1; }
    if (sdtIn_-- <= 0) { queueSdt(); sdtIn_ = sdtEvery_ - 1; }

    std::vector<int> due;
    for (size_t k = 0; k < st_.size(); k++) {
        State& s = st_[k];
        if (!s.running) continue;
        s.credit = std::min(2.0, s.credit + s.share);
        if (s.credit >= 1.0) due.push_back(int(k));
    }
    std::stable_sort(due.begin(), due.end(), [this](int a, int b) { return st_[a].credit > st_[b].credit; });

    uint8_t got[188];
    for (int k : due) {
        if (!in_[k].pop || !in_[k].pop(got)) continue;     // keeps its (capped) credit
        st_[k].credit -= 1.0;
        if (take(k, got, pk)) return;
        break;                                             // its slot is free for our tables
    }
    if (!psi_.empty()) {
        std::memcpy(pk, psi_.front().data(), 188);
        psi_.pop_front();
        return;
    }
    std::memset(pk, 0xFF, 188);
    pk[0] = 0x47;
    pk[1] = 0x1F;
    pk[2] = 0xFF;
    pk[3] = 0x10;
}

bool TsRemux::take(int k, const uint8_t* in, uint8_t* out) {
    State& s = st_[k];
    if (in[0] != 0x47) return false;
    const int pid = get13(in + 1);
    int len = 0;
    if (pid == 0) {
        const uint8_t* sec = wholeSection(in, len);
        if (!sec || sec[0] != 0x00) return false;
        for (int i = 8; i + 4 <= len - 4; i += 4) {
            const int programme = get16(sec + i);
            if (programme == 0) continue;
            s.programme = programme;
            s.pmtInPid = get13(sec + i + 2);
            break;
        }
        return false;
    }
    if (pid == 0x11) {
        const uint8_t* sec = wholeSection(in, len);
        if (!sec || sec[0] != 0x42 || len < 20) return false;
        const int end = std::min(16 + get12(sec + 14), len - 4);   // first service's descriptors
        for (int i = 16; i + 2 <= end; i += 2 + sec[i + 1]) {
            const int n = sec[i + 1];
            if (sec[i] != 0x48 || n < 3 || i + 2 + n > end) continue;
            const uint8_t* d = sec + i + 2;
            const int np = d[1];
            if (3 + np > n) break;
            const int nn = d[2 + np];
            if (3 + np + nn > n) break;
            s.serviceType = d[0];
            s.provider.assign(reinterpret_cast<const char*>(d + 2), size_t(np));
            s.name.assign(reinterpret_cast<const char*>(d + 3 + np), size_t(nn));
            break;
        }
        return false;
    }
    if (pid < 0x20 || pid == 0x1FFF) return false;
    if (pid == s.pmtInPid) return takePmt(k, in, out);
    const auto it = s.pids.find(pid);
    if (it == s.pids.end()) return false;
    std::memcpy(out, in, 188);
    put13(out + 1, it->second);
    return true;
}

bool TsRemux::takePmt(int k, const uint8_t* in, uint8_t* out) {
    State& s = st_[k];
    int len = 0;
    const uint8_t* sec = wholeSection(in, len);
    if (!sec || sec[0] != 0x02 || len < 16 || len > 183 || get16(sec + 3) != s.programme) return false;

    std::vector<uint8_t> m(sec, sec + len - 4);
    std::map<int, int> pids;
    const int end = len - 4;
    int i = 12 + get12(sec + 10);
    int streams = 0;
    while (i + 5 <= end && streams < 240) {
        const int outPid = esPidBase(k) + streams;
        pids[get13(sec + i + 1)] = outPid;
        put13(m.data() + i + 1, outPid);
        i += 5 + get12(sec + i + 3);
        streams++;
    }
    if (i != end || streams == 0 || streams >= 240) return false;

    const int pcr = get13(sec + 8);
    if (pcr != 0x1FFF) {
        const auto it = pids.emplace(pcr, esPidBase(k) + 0xFF).first;
        put13(m.data() + 8, it->second);
    }
    const int programme = cfg_.firstServiceId + k;
    m[3] = uint8_t(programme >> 8);
    m[4] = uint8_t(programme);
    m[5] = 0xC1;                                    // version 0 while comparing
    const int version = s.pmt.update(m);
    m[5] = uint8_t(0xC1 | (version << 1));
    finishSection(m);

    s.pids = std::move(pids);
    s.havePmt = true;
    std::memset(out, 0xFF, 188);
    out[0] = 0x47;
    out[1] = uint8_t(0x40 | (pmtPid(k) >> 8));
    out[2] = uint8_t(pmtPid(k));
    out[3] = uint8_t(0x10 | (in[3] & 0x0F));
    out[4] = 0;
    std::memcpy(out + 5, m.data(), m.size());
    return true;
}

void TsRemux::queuePat() {
    std::vector<uint8_t> s = {0x00, 0xB0, 0};
    push16(s, cfg_.tsid);
    s.insert(s.end(), {0xC1, 0, 0});
    for (size_t k = 0; k < st_.size(); k++) {
        if (!st_[k].running || !st_[k].havePmt) continue;
        push16(s, cfg_.firstServiceId + int(k));
        push16(s, 0xE000 | pmtPid(int(k)));
    }
    s[5] = uint8_t(0xC1 | (pat_.update(s) << 1));
    finishSection(s);
    queueSection(s, 0, patCc_);
}

void TsRemux::queueSdt() {
    std::vector<uint8_t> s = {0x42, 0xF0, 0};
    push16(s, cfg_.tsid);
    s.insert(s.end(), {0xC1, 0, 0});
    push16(s, cfg_.onid);
    s.push_back(0xFF);
    for (size_t k = 0; k < st_.size(); k++) {
        const State& st = st_[k];
        if (!st.running || !st.havePmt) continue;
        std::string name = !in_[k].name.empty() ? dvbText(in_[k].name) : cut(st.name);
        if (name.empty()) name = "Generator " + std::to_string(k + 1);
        const std::string provider = !in_[k].provider.empty() ? dvbText(in_[k].provider) : cut(st.provider);
        const int desc = int(3 + provider.size() + name.size());
        push16(s, cfg_.firstServiceId + int(k));
        s.push_back(0xFC);                          // no EIT
        push16(s, 0x8000 | (desc + 2));             // running, free to air, loop length
        s.insert(s.end(), {0x48, uint8_t(desc), uint8_t(st.serviceType), uint8_t(provider.size())});
        s.insert(s.end(), provider.begin(), provider.end());
        s.push_back(uint8_t(name.size()));
        s.insert(s.end(), name.begin(), name.end());
    }
    s[5] = uint8_t(0xC1 | (sdt_.update(s) << 1));
    finishSection(s);
    queueSection(s, 0x11, sdtCc_);
}

void TsRemux::queueSection(const std::vector<uint8_t>& section, int pid, int& cc) {
    const size_t packets = (section.size() + 1 + 183) / 184;
    if (psi_.size() + packets > kPsiCap) return;
    size_t at = 0;
    while (at < section.size()) {
        Packet p;
        p.fill(0xFF);
        p[0] = 0x47;
        p[1] = uint8_t((at == 0 ? 0x40 : 0) | (pid >> 8));
        p[2] = uint8_t(pid);
        p[3] = uint8_t(0x10 | cc);
        cc = (cc + 1) & 0x0F;
        size_t off = 4;
        if (at == 0) p[off++] = 0;                  // pointer_field
        const size_t n = std::min(section.size() - at, size_t(188) - off);
        std::memcpy(p.data() + off, section.data() + at, n);
        at += n;
        psi_.push_back(p);
    }
}

} // namespace dect2
