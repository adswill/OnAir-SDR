// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Hermes Lite 2 and Red Pitaya (SDR transceiver app) over openHPSDR protocol 1 (UDP port 1024). Receive only: MOX is never set and the
// transmit samples are always zero. The receivers of one radio share one socket and one sample stream (class Link); each is its own source.
// Protocol: the openHPSDR Metis documents, the Hermes-Lite2 wiki page "Protocol", and the server in red-pitaya-notes sdr_transceiver_hpsdr.
#include "native_common.h"
#include "../net/netcompat.h"
#include "dect2/common/diag.h"
#include "dect2/common/endian.h"
#include "dect2/net/netradio.h"
#include <array>
#include <map>
#ifndef _WIN32
#include <ifaddrs.h>
#include <net/if.h>
#endif

namespace dect2 {
namespace native {
namespace {

using Clock = std::chrono::steady_clock;
using std::chrono::milliseconds;

constexpr int kPort = 1024;
constexpr size_t kPacket = 1032;
constexpr int kMaxRx = 12;

struct Model {
    const char* name;
    const char* board;
    int boardId;
    double maxHz;
    int maxRx;
    int listRx;   // receivers listed while the radio has not said how many it has
    bool lna;     // a hardware LNA (register 0x0a) and the filter board; without it the gain is applied to the samples
};
const Model kHermes{"Hermes Lite 2", "hermeslite2", 6, 38.4e6, 12, 4, true};
const Model kPitaya{"Red Pitaya", "redpitaya", 1, 61.44e6, 3, 3, false};

int slotsPerFrame(int n) { return 504 / (6 * n + 2); }
int rateCode(double want) {
    if (want > 0)
        for (int c = 0; c < 3; c++)
            if (48000.0 * (1 << c) >= want - 1) return c;
    return 3;
}
double rateOfCode(int c) { return 48000.0 * (1 << c); }
uint8_t filterBits(uint32_t hz) {
    const struct { uint32_t below; uint8_t bits; } t[] = {{2000000, 0x02}, {4000000, 0x04}, {8000000, 0x08}, {16000000, 0x10}, {24000000, 0x20}, {30000000, 0x40}};
    for (const auto& e : t)
        if (hz < e.below) return e.bits;
    return 0;
}
float be24(const uint8_t* p) {
    const int32_t v = (int32_t)((uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8) / 256;
    return (float)v / 8388608.0f;
}

// ---- sockets ----

sock_t openUdp() {
    netInit();
    sock_t s = socket(AF_INET, SOCK_DGRAM, 0);
    if (s == kBadSock) return s;
    const int buf = 1 << 21;
    setsockopt(s, SOL_SOCKET, SO_RCVBUF, (const char*)&buf, sizeof buf);
    sockaddr_in a{};
    a.sin_family = AF_INET;
    if (dect2::netgate::bind(s, (const sockaddr*)&a, sizeof a) != 0) { sockClose(s); return kBadSock; }
#ifdef _WIN32
    // an ICMP "port unreachable" must not make the next receive fail
    BOOL off = FALSE;
    DWORD got = 0;
    WSAIoctl(s, _WSAIOW(IOC_VENDOR, 12), &off, sizeof off, nullptr, 0, &got, nullptr, nullptr);
#endif
    return s;
}
bool resolve4(const std::string& host, int port, sockaddr_in& out) {
    netInit();
    addrinfo hints{};
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_DGRAM;
    addrinfo* res = nullptr;
    if (dect2::netgate::resolve(host.c_str(), std::to_string(port).c_str(), &hints, &res) != 0 || !res) return false;
    out = *(const sockaddr_in*)res->ai_addr;
    freeaddrinfo(res);
    return true;
}
// one datagram within ms, or 0
size_t receive(sock_t s, uint8_t* buf, size_t cap, sockaddr_in& from, int ms) {
    if (sockWait(s, false, ms) <= 0) return 0;
    socklen_t len = sizeof from;
    const auto n = recvfrom(s, (char*)buf, (int)cap, 0, (sockaddr*)&from, &len);
    return n > 0 ? (size_t)n : 0;
}
void sendDiscovery(sock_t s, const sockaddr_in& to) {
    uint8_t p[63] = {0xEF, 0xFE, 0x02};
    sockSendTo(s, p, sizeof p, to);
}
void sendStartStop(sock_t s, const sockaddr_in& to, bool start) {
    uint8_t p[64] = {0xEF, 0xFE, 0x04, (uint8_t)(start ? 1 : 0)};
    sockSendTo(s, p, sizeof p, to);
}

// ---- discovery replies ----

std::mutex gCountMu;
std::map<std::string, int> gCounts;   // "host:port" -> receivers the radio said it has

struct Reply { bool busy = false; int boardId = 0, version = 0, minor = 0, receivers = 0; uint8_t mac[6] = {}; };
bool parseReply(const uint8_t* b, size_t n, Reply& r) {
    if (n < 11 || n == kPacket || b[0] != 0xEF || b[1] != 0xFE || (b[2] != 2 && b[2] != 3)) return false;
    r.busy = b[2] == 3;
    std::copy(b + 3, b + 9, r.mac);
    r.version = b[9];
    r.boardId = b[10];
    if (r.boardId == kHermes.boardId) {
        if (n > 0x13 && b[0x13] >= 1 && b[0x13] <= kMaxRx) r.receivers = b[0x13];
        if (n > 0x15) r.minor = b[0x15];
    }
    return true;
}
void rememberCount(const std::string& addr, int n) {
    if (n <= 0) return;
    std::lock_guard<std::mutex> lk(gCountMu);
    gCounts[addr] = n;
}
// a discovery to one radio; true when a reply came within ms (of the given board, if wanted >= 0)
bool askRadio(sock_t s, const sockaddr_in& to, int ms, int wanted, Reply& out) {
    sendDiscovery(s, to);
    const auto end = Clock::now() + milliseconds(ms);
    uint8_t buf[2048];
    while (Clock::now() < end) {
        sockaddr_in from{};
        const size_t n = receive(s, buf, sizeof buf, from, 20);
        if (n && from.sin_addr.s_addr == to.sin_addr.s_addr && parseReply(buf, n, out) && (wanted < 0 || out.boardId == wanted)) return true;
    }
    return false;
}

// ---- one radio's stream ----

class Receiver : public NativeSource {
public:
    void deliver(const cf32* p, size_t n) { push(p, n); }
    void lost(uint64_t n) { if (ring_ && n) ring_->noteLost(n); }
};

struct Slot {
    Receiver* src = nullptr;
    uint32_t hz = 0;
    float gain = 1;
    bool filter = false, swapIq = false, hadData = false;
};

struct Link {
    const Model* model = nullptr;
    sock_t sock = kBadSock;
    sockaddr_in addr{};
    int radioRx = 0;   // from discovery, 0 = unknown

    std::mutex mu;   // everything below
    std::condition_variable cv;
    std::array<Slot, kMaxRx> slot;
    int code = 3, lnaDb = 0;
    int wantRx = 1, layoutRx = 1;
    bool switching = true;
    Clock::time_point switchStart = Clock::now();
    bool gotData = false;
    Clock::time_point lastData = Clock::now();
    uint32_t txSeq = 0, nextSeq = 0;
    size_t cursor = 0;
    bool haveSeq = false;

    std::atomic<bool> run{true}, dead{false};
    std::thread th;
    std::vector<cf32> tmp;

    ~Link() { shutdownLink(); }
    void shutdownLink() {
        run = false;
        if (th.joinable()) th.join();
        if (sock != kBadSock) {
            if (!dead) sendStartStop(sock, addr, false);   // a lost link stays quiet: a newer one may be streaming from this radio
            sockClose(sock);
            sock = kBadSock;
        }
    }
    int openCount() const {
        int n = 0;
        for (const auto& s : slot) n += s.src != nullptr;
        return n;
    }
    void updateWanted() {   // mu held
        int n = 1;
        for (int i = 0; i < kMaxRx; i++)
            if (slot[i].src) n = i + 1;
        if (n != wantRx) {
            wantRx = n;
            switching = true;
            switchStart = Clock::now();
        }
    }

    void sendControl() {   // mu held: two registers of the cycle per packet
        uint32_t base = 0, highest = 0;
        for (int i = kMaxRx - 1; i >= 0; i--)
            if (slot[i].src) {
                base = slot[i].hz;
                if (slot[i].filter) highest = std::max(highest, slot[i].hz);
            }
        bool anyFilter = false;
        for (const auto& s : slot) anyFilter |= s.src && s.filter;
        std::vector<std::pair<int, uint32_t>> regs;
        const uint32_t oc = model->lna && anyFilter ? filterBits(highest) : 0;
        regs.emplace_back(0x00, (uint32_t)code << 24 | oc << 16 | (uint32_t)(wantRx - 1) << 3 | 0x04);
        regs.emplace_back(0x01, base);
        for (int i = 0; i < wantRx; i++) regs.emplace_back(i < 7 ? 0x02 + i : 0x12 + (i - 7), slot[i].src ? slot[i].hz : base);
        if (model->lna) regs.emplace_back(0x0a, 0x40u | (uint32_t)(lnaDb + 12));

        uint8_t p[kPacket] = {0xEF, 0xFE, 0x01, 0x02};
        endian::storeBe32(p + 4, txSeq++);
        for (int f = 0; f < 2; f++) {
            uint8_t* fr = p + 8 + 512 * f;
            const auto& r = regs[cursor % regs.size()];
            cursor = (cursor + 1) % regs.size();
            fr[0] = fr[1] = fr[2] = 0x7F;
            fr[3] = (uint8_t)(r.first << 1);
            endian::storeBe32(fr + 4, r.second);
        }
        sockSendTo(sock, p, sizeof p, addr);
    }

    static bool synced(const uint8_t* fr) { return fr[0] == 0x7F && fr[1] == 0x7F && fr[2] == 0x7F; }
    static bool matchesLayout(const uint8_t* p, int n) {
        const int step = 6 * n + 2;
        for (int f = 0; f < 2; f++) {
            const uint8_t* fr = p + 8 + 512 * f;
            if (!synced(fr)) return false;
            for (int k = 0; k < slotsPerFrame(n); k++) {
                const uint8_t* mic = fr + 8 + k * step + 6 * n;
                if (mic[0] || mic[1]) return false;
            }
        }
        return true;
    }
    void loseAll(uint64_t samples) {
        for (auto& s : slot)
            if (s.src && s.hadData) s.src->lost(samples);
    }

    void handle(const uint8_t* p) {   // mu held
        const uint32_t seq = endian::loadBe32(p + 4);
        const uint32_t gap = haveSeq ? seq - nextSeq : 0;
        nextSeq = seq + 1;
        haveSeq = true;
        if (switching) {
            if (!matchesLayout(p, wantRx) && Clock::now() - switchStart < milliseconds(300)) {
                loseAll(2u * slotsPerFrame(layoutRx));
                return;
            }
            layoutRx = wantRx;
            switching = false;
        }
        const int n = layoutRx, slots = slotsPerFrame(n), step = 6 * n + 2;
        if (gap > 0 && gap < 100000) loseAll((uint64_t)gap * 2 * slots);
        for (int rx = 0; rx < n; rx++) {
            Slot& s = slot[rx];
            if (!s.src) continue;
            tmp.clear();
            for (int f = 0; f < 2; f++) {
                const uint8_t* fr = p + 8 + 512 * f;
                if (!synced(fr)) continue;
                for (int k = 0; k < slots; k++) {
                    const uint8_t* v = fr + 8 + k * step + 6 * rx;
                    const float first = be24(v) * s.gain, second = be24(v + 3) * s.gain;
                    // the second word is I (as the Hermes Lite 2 sends it); "swapiq" reverses
                    tmp.emplace_back(s.swapIq ? first : second, s.swapIq ? second : first);
                }
            }
            if (!tmp.empty()) {
                s.src->deliver(tmp.data(), tmp.size());
                s.hadData = true;
            }
        }
        gotData = true;
        cv.notify_all();
    }

    void loop() {
        uint8_t buf[2048];
        auto lastStart = Clock::now();
        while (run) {
            sockaddr_in from{};
            const size_t n = receive(sock, buf, sizeof buf, from, 50);
            const auto now = Clock::now();
            std::lock_guard<std::mutex> lk(mu);
            if (n == kPacket && from.sin_addr.s_addr == addr.sin_addr.s_addr && buf[0] == 0xEF && buf[1] == 0xFE && buf[2] == 0x01 && buf[3] == 0x06) {
                lastData = now;
                handle(buf);
                sendControl();   // one per received packet keeps the radio's watchdog fed
                continue;
            }
            const auto quiet = now - lastData;
            const auto again = milliseconds(gotData ? 500 : 400);
            if (gotData && quiet >= milliseconds(3000)) {
                DIAG_ERROR(625315, "The openHPSDR radio sent no samples for 3 seconds, so the link is given up and opened again.");
                dead = true;
                cv.notify_all();
                return;
            }
            if ((!gotData || quiet >= again) && now - lastStart >= again) {
                sendStartStop(sock, addr, true);
                lastStart = now;
            }
        }
    }
};

std::mutex gLinksMu;   // the table, and the attaching and detaching of receivers
std::map<std::string, std::shared_ptr<Link>> gLinks;   // "board|host:port"

// ---- one receiver ----

class HpsdrSource : public Receiver {
public:
    HpsdrSource(const Model& m, const DeviceInfo& d) : model_(m), args_(d.nativeArgs) {}
    ~HpsdrSource() override { stop(); }
    void stop() override {
        NativeSource::stop();
        outage_ = false;
    }

protected:
    bool restartForRate() const override { return false; }

    bool openDevice(const TuneSettings& s, std::string& err) override {
        std::string addr = args_;
        index_ = 0;
        const size_t slash = addr.find("/rx");
        if (slash != std::string::npos) {
            index_ = atoi(addr.c_str() + slash + 3) - 1;
            addr.resize(slash);
        }
        if (index_ < 0 || index_ >= model_.maxRx) return fail(err, std::string(model_.name) + ": there is no receiver " + std::to_string(index_ + 1), true);
        const size_t colon = addr.rfind(':');
        const int port = colon == std::string::npos ? 0 : atoi(addr.c_str() + colon + 1);
        if (colon == std::string::npos || colon == 0 || port <= 0 || port > 65535) return fail(err, std::string(model_.name) + ": the address must be host:port, not " + addr, true);

        std::unique_lock<std::mutex> table(gLinksMu);
        const std::string key = std::string(model_.board) + "|" + addr;
        std::shared_ptr<Link> link = gLinks[key];
        const bool fresh = !link || link->dead;
        if (fresh) {
            link = std::make_shared<Link>();
            link->model = &model_;
            if (!resolve4(addr.substr(0, colon), port, link->addr)) return fail(err, std::string(model_.name) + ": no IPv4 address for " + addr, false);
            link->sock = openUdp();
            if (link->sock == kBadSock) return fail(err, std::string(model_.name) + ": no UDP socket", false);
            link->dead = true;   // until it has streamed, closing it sends no stop
            Reply r;
            if (askRadio(link->sock, link->addr, 300, -1, r)) {
                link->radioRx = r.receivers;
                rememberCount(addr, r.receivers);
            }
        }
        if (link->radioRx > 0 && index_ >= link->radioRx)
            return fail(err, std::string(model_.name) + ": this radio has only " + std::to_string(link->radioRx) + " receiver(s)", true);
        {
            std::lock_guard<std::mutex> lk(link->mu);
            if (link->slot[index_].src) return fail(err, std::string(model_.name) + " RX" + std::to_string(index_ + 1) + " is open already", true);
            link->slot[index_] = Slot{};
            link->slot[index_].src = this;
            link->updateWanted();
            link_ = link;
        }
        std::string note;
        if (!configure(s, note, false)) return false;
        if (fresh) {
            std::lock_guard<std::mutex> lk(link->mu);
            link->dead = false;
            link->sendControl();
            link->sendControl();
            sendStartStop(link->sock, link->addr, true);
            link->sendControl();
            link->sendControl();
            link->lastData = link->switchStart = Clock::now();
            Link* l = link.get();
            link->th = dect2::namedThread("onair-hpsdr", [l] { l->loop(); });
            gLinks[key] = link;
        }
        const auto end = Clock::now() + milliseconds(fresh ? 1500 : 3000);
        bool ready = false;
        {
            std::unique_lock<std::mutex> lk(link->mu);
            while (!(ready = link->gotData && !link->switching && link->layoutRx > index_) && !link->dead && !openCancelled() && Clock::now() < end)
                link->cv.wait_for(lk, milliseconds(20));
        }
        if (!ready) {
            DIAG_ERROR(349741, "No samples came from the openHPSDR radio at %s, so receiver %d was not opened.", addr.c_str(), index_ + 1);
            return fail(err, std::string(model_.name) + ": no samples from " + addr + "; is it on, or is another program using it?", false);
        }
        err = note;
        if (outage_) {
            lost((uint64_t)(std::chrono::duration<double>(Clock::now() - outageStart_).count() * rate_));
            outage_ = false;
        }
        return true;
    }

    bool configure(const TuneSettings& s, std::string& err, bool) override {
        if (!link_) return false;
        std::lock_guard<std::mutex> lk(link_->mu);
        // after an outage the link comes back at the rate it had, whichever receiver opens first: else the one that had joined at another
        // receiver's rate would now set its own for all of them
        const int want = rateCode(outage_ && s.sampleRate == requested_ ? rate_ : s.sampleRate);
        if (link_->openCount() == 1) {
            link_->code = want;
        } else if (want != link_->code) {
            char b[160];
            snprintf(b, sizeof b, "the receivers of one radio share the sample rate: staying at %.0f ksps", rateOfCode(link_->code) / 1e3);
            addNote(err, b);
        }
        requested_ = s.sampleRate;
        rate_ = rateOfCode(link_->code);
        Slot& sl = link_->slot[index_];
        sl.hz = (uint32_t)std::llround(std::min(std::max(ppmCorrectedHz(s.centerHz, radioPpm(s)), 0.0), 4.29e9));
        sl.swapIq = radioFlag(s, "swapiq");
        if (model_.lna) {
            link_->lnaDb = (int)std::lround(std::min(std::max(s.gainDb, -12.0), 48.0));
            sl.filter = radioFlag(s, "filters", true);
        } else {
            sl.gain = (float)std::pow(10.0, std::min(std::max(s.gainDb, 0.0), 40.0) / 20.0);
        }
        addNote(err, freqSpecNote(model_.name, s.centerHz, 10e3, model_.maxHz));
        return true;
    }

    void closeDevice() override {
        if (!link_) return;
        std::shared_ptr<Link> link = std::move(link_);
        link_.reset();
        std::lock_guard<std::mutex> table(gLinksMu);   // openDevice() releases it before it returns; closing is the base's call
        bool last;
        {
            std::lock_guard<std::mutex> lk(link->mu);
            link->slot[index_] = Slot{};
            last = link->openCount() == 0;
            if (!last) link->updateWanted();
        }
        if (!last) return;
        link->shutdownLink();
        for (auto it = gLinks.begin(); it != gLinks.end();) it = it->second == link || !it->second ? gLinks.erase(it) : std::next(it);
    }

    void streamLoop() override {
        const std::shared_ptr<Link> link = link_;
        if (!link) return;
        while (run_ && !link->dead) std::this_thread::sleep_for(milliseconds(20));
        if (run_) {
            std::lock_guard<std::mutex> lk(link->mu);
            outage_ = true;
            outageStart_ = link->lastData;
        }
    }

private:
    bool fail(std::string& err, const std::string& text, bool final) {
        err = text;
        openFailure_ = final ? OpenFailure::Final : OpenFailure::Retry;
        return false;
    }

    const Model& model_;
    const std::string args_;
    int index_ = 0;
    std::shared_ptr<Link> link_;
    bool outage_ = false;
    Clock::time_point outageStart_;
};

// ---- device entries, probe and discovery ----

DeviceInfo entry(const Model& m, const std::string& host, int port, int rx) {
    DeviceInfo d;
    d.kind = DeviceInfo::Native;
    d.board = m.board;
    d.nativeArgs = host + ":" + std::to_string(port) + (rx > 1 ? "/rx" + std::to_string(rx) : "");
    d.serial = d.nativeArgs;
    d.name = std::string(m.name) + " RX" + std::to_string(rx) + " " + host + (port != kPort ? ":" + std::to_string(port) : "") + " (network)";
    for (int c = 0; c < 4; c++) d.rateRanges.emplace_back(rateOfCode(c), rateOfCode(c));
    d.minRateHz = rateOfCode(0);
    d.maxRateHz = rateOfCode(3);
    d.minFreqHz = 10e3;
    d.maxFreqHz = m.maxHz;
    d.settings = {ppmSetting(0.1)};
    if (m.lna) {
        d.gainMinDb = -12;
        d.gainMaxDb = 48;
        d.settings.push_back(boolSetting("filters", "Filter board", "Switch the N2ADR filter board to the tuned band.", true));
    } else {
        d.gainMinDb = 0;
        d.gainMaxDb = 40;
        d.gainNote = "Digital gain: this radio has no analog gain control.";
        d.settings.push_back(boolSetting("swapiq", "Swap I and Q", "Use when the spectrum shows up mirrored."));
    }
    return d;
}
std::vector<DeviceInfo> entries(const Model& m, const std::string& host, int port) {
    int n = m.listRx;
    if (m.lna) {
        std::lock_guard<std::mutex> lk(gCountMu);
        const auto it = gCounts.find(host + ":" + std::to_string(port));
        if (it != gCounts.end()) n = std::min(it->second, m.maxRx);
    }
    std::vector<DeviceInfo> out;
    for (int rx = 1; rx <= n; rx++) out.push_back(entry(m, host, port, rx));
    return out;
}

bool probe(const Model& m, const std::string& host, int port, int timeoutMs, std::string& err) {
    const std::string addr = host + ":" + std::to_string(port);
    sockaddr_in to{};
    if (!resolve4(host, port, to)) { err = std::string(m.name) + ": no IPv4 address for " + addr; return false; }
    const sock_t s = openUdp();
    if (s == kBadSock) { err = std::string(m.name) + ": no UDP socket for " + addr; return false; }
    Reply r;
    const bool ok = askRadio(s, to, timeoutMs, m.boardId, r);
    sockClose(s);
    if (ok) { rememberCount(addr, r.receivers); err.clear(); return true; }
    DIAG_ERROR(723923, "No openHPSDR discovery reply of the expected board type came from %s.", addr.c_str());
    err = "no " + std::string(m.name) + " answers at " + addr + (m.lna ? "" : "; is the SDR transceiver app running on it?");
    return false;
}

std::vector<uint32_t> broadcastAddresses() {
    std::vector<uint32_t> out{htonl(INADDR_BROADCAST)};
#ifdef _WIN32
    ULONG size = 16384;
    std::vector<uint8_t> mem;
    ULONG rc = ERROR_BUFFER_OVERFLOW;
    for (int i = 0; i < 3 && rc == ERROR_BUFFER_OVERFLOW; i++) {
        mem.resize(size);
        rc = GetAdaptersAddresses(AF_INET, GAA_FLAG_SKIP_ANYCAST | GAA_FLAG_SKIP_MULTICAST | GAA_FLAG_SKIP_DNS_SERVER, nullptr, (IP_ADAPTER_ADDRESSES*)mem.data(), &size);
    }
    for (auto* a = rc == NO_ERROR ? (IP_ADAPTER_ADDRESSES*)mem.data() : nullptr; a; a = a->Next) {
        if (a->OperStatus != IfOperStatusUp || a->IfType == IF_TYPE_SOFTWARE_LOOPBACK) continue;
        for (auto* u = a->FirstUnicastAddress; u; u = u->Next) {
            const int bits = u->OnLinkPrefixLength;
            if (u->Address.lpSockaddr->sa_family != AF_INET || bits <= 0 || bits >= 32) continue;
            out.push_back(((const sockaddr_in*)u->Address.lpSockaddr)->sin_addr.s_addr | htonl(0xFFFFFFFFu >> bits));
        }
    }
#elif !defined(__EMSCRIPTEN__)
    ifaddrs* list = nullptr;
    if (getifaddrs(&list) == 0) {
        for (ifaddrs* i = list; i; i = i->ifa_next) {
            if (!(i->ifa_flags & IFF_UP) || (i->ifa_flags & IFF_LOOPBACK) || !(i->ifa_flags & IFF_BROADCAST)) continue;
            if (i->ifa_addr && i->ifa_addr->sa_family == AF_INET && i->ifa_broadaddr) out.push_back(((const sockaddr_in*)i->ifa_broadaddr)->sin_addr.s_addr);
        }
        freeifaddrs(list);
    }
#endif
    return out;
}

std::vector<FoundNetRadio> discover(const Model& m, int timeoutMs) {
    std::vector<FoundNetRadio> out;
    const sock_t s = openUdp();
    if (s == kBadSock) return out;
    const int yes = 1;
    setsockopt(s, SOL_SOCKET, SO_BROADCAST, (const char*)&yes, sizeof yes);
    for (uint32_t a : broadcastAddresses()) {
        sockaddr_in to{};
        to.sin_family = AF_INET;
        to.sin_port = htons(kPort);
        to.sin_addr.s_addr = a;
        sendDiscovery(s, to);
    }
    const auto end = Clock::now() + milliseconds(timeoutMs);
    uint8_t buf[2048];
    while (Clock::now() < end) {
        sockaddr_in from{};
        const size_t n = receive(s, buf, sizeof buf, from, 20);
        Reply r;
        if (!n || !parseReply(buf, n, r) || r.boardId != m.boardId) continue;
        char ip[64] = {};
        inet_ntop(AF_INET, &from.sin_addr, ip, sizeof ip);
        bool seen = false;
        for (const auto& f : out) seen |= f.host == ip;
        if (seen) continue;
        FoundNetRadio f;
        f.host = ip;
        f.busy = r.busy;
        f.receivers = r.receivers;
        char d[160];
        snprintf(d, sizeof d, "MAC %02x:%02x:%02x:%02x:%02x:%02x, gateware %d", r.mac[0], r.mac[1], r.mac[2], r.mac[3], r.mac[4], r.mac[5], r.version);
        f.detail = d;
        if (r.minor) f.detail += "." + std::to_string(r.minor);
        if (r.receivers) f.detail += ", " + std::to_string(r.receivers) + " receiver(s)";
        rememberCount(std::string(ip) + ":" + std::to_string(kPort), r.receivers);
        out.push_back(f);
    }
    sockClose(s);
    return out;
}

}  // namespace

DeviceInfo hermesLite2Device(const std::string& host, int port) { return entry(kHermes, host, port, 1); }
std::vector<DeviceInfo> hermesLite2Devices(const std::string& host, int port) { return entries(kHermes, host, port); }
bool hermesLite2Probe(const std::string& host, int port, int timeoutMs, std::string& err) { return probe(kHermes, host, port, timeoutMs, err); }
std::unique_ptr<IqSource> makeHermesLite2(const DeviceInfo& d) { return std::make_unique<HpsdrSource>(kHermes, d); }
DeviceInfo redPitayaDevice(const std::string& host, int port) { return entry(kPitaya, host, port, 1); }
std::vector<DeviceInfo> redPitayaDevices(const std::string& host, int port) { return entries(kPitaya, host, port); }
bool redPitayaProbe(const std::string& host, int port, int timeoutMs, std::string& err) { return probe(kPitaya, host, port, timeoutMs, err); }
std::unique_ptr<IqSource> makeRedPitaya(const DeviceInfo& d) { return std::make_unique<HpsdrSource>(kPitaya, d); }

}  // namespace native

std::vector<FoundNetRadio> discoverHermesLite2(int timeoutMs) { return native::discover(native::kHermes, timeoutMs); }
std::vector<FoundNetRadio> discoverRedPitaya(int timeoutMs) { return native::discover(native::kPitaya, timeoutMs); }

}  // namespace dect2
