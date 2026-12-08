// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// BGAN forward-bearer user data (bgan_data.h). The PDU layout is the one bgan_sig.cpp reads (ETSI TS 102 744-3-1), the IPv4 header is RFC 791.
#include "dect2/bgan/bgan_data.h"
#include "dect2/bgan/bgan_sig.h"
#include "dect2/common/incognito.h"
#include <algorithm>
#include <cstdio>

namespace dect2::bgan {

namespace {

constexpr double kStaleSeconds = 5.0;     // a partly received packet older than this is given up
constexpr size_t kMaxHostPairs = 4096;

// At the start of `d`: the length of a whole IPv4 packet, 0 when more bytes are needed to tell or to finish it, -1 when none starts here.
int probeIpv4(const uint8_t* d, size_t n) {
    if (n == 0) return 0;
    if (d[0] >> 4 != 4 || (d[0] & 15) < 5) return -1;
    const size_t hl = size_t(d[0] & 15) * 4;
    if (n < hl) return 0;
    const size_t len = size_t(d[2] << 8 | d[3]);
    if (len < hl || dvbsip::inetChecksum(d, hl) != 0) return -1;
    if (n < len) return 0;
    dvbsip::IpInfo info;
    return dvbsip::parseIp(d, len, info) ? int(len) : -1;
}

void le32(std::string& s, uint32_t v) { for (int i = 0; i < 4; i++) s.push_back(char(v >> (8 * i) & 255)); }
void le16(std::string& s, uint16_t v) { s.push_back(char(v & 255)); s.push_back(char(v >> 8)); }

} // namespace

std::vector<Carved> carveIpv4(const uint8_t* d, size_t n) {
    std::vector<Carved> out;
    for (size_t i = 0; i < n;) {
        const int len = probeIpv4(d + i, n - i);
        if (len > 0) { out.push_back({ i, size_t(len) }); i += size_t(len); }
        else i++;
    }
    return out;
}

std::vector<ConnPdu> connectionPdus(const uint8_t* d, size_t n, uint64_t* pdus, uint64_t* bad) {
    std::vector<ConnPdu> out;
    size_t p = 0;
    while (p + 2 < n) {
        const int b0 = d[p];
        if (b0 == 0) {                                        // padding to the end of the block
            if (std::any_of(d + p, d + n, [](uint8_t v) { return v != 0; }) && bad) ++*bad;
            break;
        }
        const bool follows = b0 & 0x80, lenFlag = b0 & 0x40;
        const int addr = b0 >> 4 & 3;
        size_t hdr;
        if (addr == 0) hdr = 1;
        else if (addr == 1) hdr = 2;
        else if (addr == 2 && !(b0 & 8)) hdr = 4;
        else if (addr == 2) break;                            // addressed common signalling: not read
        else { if (bad) ++*bad; break; }
        size_t end;
        if (lenFlag) {
            if (p + hdr >= n) break;
            end = p + hdr + 1 + d[p + hdr];
            hdr += 1;
        } else end = std::min(n - 2, p + hdr + 256);
        if (end + 2 > n || crcX25(d + p, end - p) != uint16_t(d[end] | d[end + 1] << 8)) { if (bad) ++*bad; break; }
        if (pdus) ++*pdus;
        if (addr == 1) {
            size_t q = p + hdr;
            bool more = follows;
            while (more && q < end) {                         // step over the BCtSDUs
                const int sb = d[q];
                more = sb & 0x80;
                if (!(sb & 0x40)) q += 2 + size_t(sb & 7);
                else if (q + 1 < end) q += 3 + size_t(d[q + 1]);
                else q = end;
            }
            if (q < end) out.push_back({ (b0 & 15) << 8 | d[p + 1], std::vector<uint8_t>(d + q, d + end) });
        }
        p = end + 2;
    }
    return out;
}

void DataSink::setEnabled(bool on) {
    std::lock_guard<std::mutex> lk(mu_);
    on_ = on;
    if (!on) streams_.clear();
}

bool DataSink::enabled() const {
    std::lock_guard<std::mutex> lk(mu_);
    return on_;
}

void DataSink::clear() {
    std::lock_guard<std::mutex> lk(mu_);
    streams_.clear();
    pkts_.clear();
    hosts_.clear();
    stats_.clear();
    pktBytes_ = 0;
    pdus_ = bad_ = connPdus_ = payloadBytes_ = dropped_ = 0;
}

void DataSink::addBlock(int carrierId, const uint8_t* d, size_t n, double now) {
    std::lock_guard<std::mutex> lk(mu_);
    if (!on_) return;
    const uint64_t badBefore = bad_;
    const std::vector<ConnPdu> found = connectionPdus(d, n, &pdus_, &bad_);
    const int64_t base = int64_t(carrierId) * 65536;
    for (const ConnPdu& c : found) {
        connPdus_++;
        payloadBytes_ += c.payload.size();
        Stream& s = streams_[base + c.tbcn];
        if (now - s.last > kStaleSeconds) s.buf.clear();
        s.last = now;
        s.buf.insert(s.buf.end(), c.payload.begin(), c.payload.end());
        size_t i = 0;
        while (i < s.buf.size()) {
            const uint8_t* at = s.buf.data() + i;
            const int len = probeIpv4(at, s.buf.size() - i);
            if (len == 0) break;                              // the rest comes in a later PDU
            if (len < 0) { i++; continue; }
            dvbsip::IpInfo info;
            dvbsip::parseIp(at, size_t(len), info);
            stats_.add(info, dvbsip::udpChecksumOk(at, info));
            const std::string pair = dvbsip::addrString(info.src, false) + " -> " + dvbsip::addrString(info.dst, false);
            if (hosts_.size() < kMaxHostPairs || hosts_.count(pair)) hosts_[pair]++;
            if (pktBytes_ + size_t(len) <= memoryLimitBytes) { pkts_.push_back({ now, std::vector<uint8_t>(at, at + len) }); pktBytes_ += size_t(len); }
            else dropped_++;
            i += size_t(len);
        }
        s.buf.erase(s.buf.begin(), s.buf.begin() + long(i));
    }
    // a damaged PDU leaves a hole in some connection of this carrier: do not join across it
    if (bad_ != badBefore) streams_.erase(streams_.lower_bound(base), streams_.lower_bound(base + 65536));
}

uint64_t DataSink::packets() const {
    std::lock_guard<std::mutex> lk(mu_);
    return pkts_.size();
}

std::string DataSink::summary() const {
    std::lock_guard<std::mutex> lk(mu_);
    char b[256];
    std::snprintf(b, sizeof b, "%llu IPv4 packets (%llu bytes) from %llu connection PDUs, %llu PDUs read, %llu damaged.",
                  (unsigned long long)stats_.packets, (unsigned long long)stats_.bytes, (unsigned long long)connPdus_,
                  (unsigned long long)pdus_, (unsigned long long)bad_);
    std::string s = b;
    for (const auto& pr : stats_.protocols) {
        std::snprintf(b, sizeof b, " %s %llu.", dvbsip::protocolName(pr.first), (unsigned long long)pr.second);
        s += b;
    }
    auto top = [&](const char* title, const auto& m, auto name) {
        std::vector<std::pair<uint64_t, std::string>> v;
        for (const auto& e : m) v.push_back({ e.second, name(e.first) });
        std::stable_sort(v.begin(), v.end(), [](const auto& x, const auto& y) { return x.first > y.first; });
        if (v.size() > 4) v.resize(4);
        for (size_t i = 0; i < v.size(); i++) s += (i ? std::string(", ") : std::string(title)) + v[i].second + " (" + std::to_string(v[i].first) + ")";
        if (!v.empty()) s += ".";
    };
    auto port = [](uint16_t p) { return std::to_string(p); };
    top(" UDP ports: ", stats_.udpPorts, port);
    top(" TCP ports: ", stats_.tcpPorts, port);
    top(" Hosts: ", hosts_, [](const std::string& h) { return h; });
    if (dropped_) s += " " + std::to_string(dropped_) + " packets not kept (memory limit).";
    return s;
}

std::string DataSink::pcapBytes(double t0) const {
    std::lock_guard<std::mutex> lk(mu_);
    std::string s;
    s.reserve(24 + pktBytes_ + 16 * pkts_.size());
    le32(s, 0xA1B2C3D4u); le16(s, 2); le16(s, 4); le32(s, 0); le32(s, 0); le32(s, 65535); le32(s, 101);
    for (const Pkt& p : pkts_) {
        const double t = std::max(0.0, t0 + p.t);
        const uint32_t sec = uint32_t(t);
        le32(s, sec);
        le32(s, uint32_t((t - sec) * 1e6));
        le32(s, uint32_t(p.ip.size()));
        le32(s, uint32_t(p.ip.size()));
        s.append(p.ip.begin(), p.ip.end());
    }
    return s;
}

int DataSink::savePcap(const std::string& path, double t0) const {
    const std::string s = pcapBytes(t0);
    FILE* f = dect2::saveFopen(path.c_str(), "wb");
    if (!f) return -1;
    const bool ok = std::fwrite(s.data(), 1, s.size(), f) == s.size();
    if (std::fclose(f) != 0 || !ok) return -1;
    int count = 0;
    for (size_t o = 24; o + 16 <= s.size(); count++) {
        uint32_t len = 0;
        for (int i = 0; i < 4; i++) len |= uint32_t(uint8_t(s[o + 8 + size_t(i)])) << (8 * i);
        o += 16 + len;
    }
    return count;
}

} // namespace dect2::bgan
