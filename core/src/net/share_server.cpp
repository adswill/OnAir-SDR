// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// "Share my radio": see dect2/net/share.h. One thread accepts, sends and reads commands with poll() (no descriptor limit as with select());
// the engine only converts and queues.
#include "dect2/common/thread_name.h"
#include "dect2/net/share.h"
#include "dect2/net/remote_api.h"
#include "netcompat.h"
#include <cerrno>
#include <chrono>
#include <cmath>
#include <thread>
#ifndef _WIN32
#include <fcntl.h>
#include <poll.h>
#include <sys/time.h>
#endif

#ifdef _WIN32
using pollfd = WSAPOLLFD;
#endif

namespace dect2 {

namespace {
// the greeting: "RTL0", tuner type 0 (not an RTL-SDR tuner: an OnAir client then takes any rate), 0 gains
constexpr unsigned char kGreeting[12] = {'R', 'T', 'L', '0', 0, 0, 0, 0, 0, 0, 0, 0};
constexpr size_t kMaxClients = 8;                // more are closed at once: each may queue kMaxPending
constexpr int kAuthMs = 5000;                    // a LAN client must have sent its token by then
constexpr size_t kMaxPending = 8u << 20;   // bytes waiting for one client: 8 MB is about 2 s of 2 Msps; more is thrown away
int pollSockets(std::vector<pollfd>& v, int ms) {
#ifdef _WIN32
    return WSAPoll(v.data(), (ULONG)v.size(), ms);
#else
    return poll(v.data(), (nfds_t)v.size(), ms);
#endif
}
bool tokenEq(const std::string& a, const std::string& b) {   // constant time
    unsigned d = a.size() != b.size();
    for (size_t i = 0; i < a.size() && i < b.size(); i++) d |= (unsigned char)a[i] ^ (unsigned char)b[i];
    return d == 0;
}
bool wouldBlockNow() {
#ifdef _WIN32
    return WSAGetLastError() == WSAEWOULDBLOCK;
#else
    return errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR;
#endif
}
void setNonBlock(sock_t s) {
#ifdef _WIN32
    u_long m = 1; ioctlsocket(s, FIONBIO, &m);
#else
    const int fl = fcntl(s, F_GETFL, 0); fcntl(s, F_SETFL, fl | O_NONBLOCK);
#endif
}
} // namespace

void shareToU8(const cf32* x, size_t n, std::vector<unsigned char>& out) {
    out.resize(n * 2);
    for (size_t i = 0; i < n; i++) {
        const float v[2] = {x[i].real(), x[i].imag()};
        for (int k = 0; k < 2; k++) {
            const float b = std::nearbyint(v[k] * 128.f + 127.4f);
            out[2 * i + k] = (unsigned char)(b < 0.f ? 0.f : b > 255.f ? 255.f : b);
        }
    }
}

struct ShareServer::Impl {
    // pending holds what is still to send from sentOff on; the sent front is cut off only once it is the larger part
    struct Client { sock_t s = kBadSock; std::string name; std::string pending; size_t sentOff = 0; unsigned char in[5] = {}; int inN = 0;
                    bool authed = true; std::string tok; std::chrono::steady_clock::time_point since;
                    size_t queued() const { return pending.size() - sentOff; }
                    void sent(size_t k) {
                        sentOff += k;
                        if (sentOff >= queued()) { pending.erase(0, sentOff); sentOff = 0; }
                    } };
    mutable std::mutex mu;
    ShareConfig cfg, live;
    std::vector<Client> clients;
    std::vector<ShareCommand> cmds;
    ShareStatus st;
    // the engines' side: offer() only takes stageMu, which the server thread holds just to swap the buffer out
    std::mutex stageMu;
    std::vector<unsigned char> stage, taken;   // stage: under stageMu; taken: the server thread's
    std::atomic<int> listeners{0};                    // clients that get samples
    std::atomic<uint64_t> stageDropped{0};
    std::thread th;
    std::atomic<bool> quit{false};

    void stopThread() {
        quit = true;
        if (th.joinable()) th.join();
        quit = false;
        std::lock_guard<std::mutex> lk(mu);
        for (Client& c : clients) sockClose(c.s);
        clients.clear();
        listeners = 0;
        { std::lock_guard<std::mutex> sl(stageMu); stage.clear(); }
        st.listening = false;
        st.clients.clear();
    }
    void publishClients() {   // under mu
        st.clients.clear();
        for (const Client& c : clients) st.clients.push_back(c.name);
    }
    void distribute() {   // under mu: the samples offer() staged go to every client
        taken.clear();
        { std::lock_guard<std::mutex> sl(stageMu); taken.swap(stage); }
        st.droppedBytes += stageDropped.exchange(0);
        if (taken.empty()) return;
        for (Client& c : clients) {
            if (!c.authed) continue;
            if (c.queued() + taken.size() > kMaxPending) { st.droppedBytes += taken.size(); continue; }
            c.pending.append((const char*)taken.data(), taken.size());
        }
    }
    void run(ShareConfig c) {
        netInit();
        sock_t ls = socket(AF_INET, SOCK_STREAM, 0);
        if (ls == kBadSock) { std::lock_guard<std::mutex> lk(mu); st.lastError = "cannot open a socket"; return; }
#ifndef _WIN32
        { int one = 1; setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one); }
#endif
        sockaddr_in a{};
        a.sin_family = AF_INET;
        a.sin_addr.s_addr = htonl(c.lan ? INADDR_ANY : INADDR_LOOPBACK);
        a.sin_port = htons((uint16_t)c.port);
        if (c.port < 0 || c.port > 65535 || dect2::netgate::bind(ls, (sockaddr*)&a, sizeof a) != 0 || listen(ls, 8) != 0) {
            std::lock_guard<std::mutex> lk(mu);
            st.lastError = "cannot listen on TCP port " + std::to_string(c.port) + " (in use by another program?)";
            sockClose(ls);
            return;
        }
        {
            sockaddr_in b{}; socklen_t bl = sizeof b;
            std::lock_guard<std::mutex> lk(mu);
            if (getsockname(ls, (sockaddr*)&b, &bl) == 0) live.port = ntohs(b.sin_port);
        }
        setNonBlock(ls);
        { std::lock_guard<std::mutex> lk(mu); st.listening = true; st.lastError.clear(); }
        const bool needToken = c.lan && !c.token.empty() && !c.lanNoToken;
        while (!quit) {
            std::vector<pollfd> fds;
            fds.push_back({ls, POLLIN, 0});
            bool anyClient = false;
            {
                std::lock_guard<std::mutex> lk(mu);
                distribute();
                anyClient = !clients.empty();
                for (const Client& cl : clients) fds.push_back({cl.s, (short)(POLLIN | (cl.queued() ? POLLOUT : 0)), 0});
            }
            // nobody connected: 4 wakeups a second, a new connection wakes poll at once
            const int r = pollSockets(fds, anyClient ? 20 : 250);
            if (r < 0) { if (wouldBlockNow()) continue; break; }
            std::lock_guard<std::mutex> lk(mu);
            if (fds[0].revents & POLLIN) {
                sockaddr_in pa{}; socklen_t pl = sizeof pa;
                const sock_t k = accept(ls, (sockaddr*)&pa, &pl);
                if (k != kBadSock && clients.size() >= kMaxClients) sockClose(k);   // a full house: the rest are turned away at once
                else if (k != kBadSock) {
                    setNonBlock(k);
#ifdef SO_NOSIGPIPE
                    { int one = 1; setsockopt(k, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof one); }
#endif
                    Client cl;
                    cl.s = k;
                    cl.since = std::chrono::steady_clock::now();
                    char ip[64] = "?";
                    inet_ntop(AF_INET, &pa.sin_addr, ip, sizeof ip);
                    cl.name = std::string(ip) + ":" + std::to_string(ntohs(pa.sin_port));
                    // a client of another computer proves the token first (loopback clients are this computer's own programs)
                    cl.authed = !needToken || (ntohl(pa.sin_addr.s_addr) >> 24) == 127;
                    if (cl.authed) cl.pending.assign((const char*)kGreeting, sizeof kGreeting);
                    clients.push_back(std::move(cl));
                    publishClients();
                }
            }
            bool changed = false;
            const size_t polled = fds.size() - 1;   // the clients that were in the poll set (a new one is only looked at next round)
            for (size_t i = 0; i < clients.size();) {
                Client& cl = clients[i];
                bool dead = false;
                const short rev = i < polled && fds[i + 1].fd == cl.s ? fds[i + 1].revents : (short)0;
                if (!cl.authed && std::chrono::steady_clock::now() - cl.since > std::chrono::milliseconds(kAuthMs)) dead = true;
                if (!dead && (rev & (POLLIN | POLLHUP | POLLERR))) {
                    unsigned char b[256];
                    const long long k = sockRecv(cl.s, b, sizeof b);
                    if (k == 0 || (k < 0 && !wouldBlockNow())) dead = true;
                    else for (long long j = 0; j < k && !dead; j++) {
                        cl.in[cl.inN++] = b[j];
                        if (cl.inN == 5) {
                            cl.inN = 0;
                            if (!cl.authed) {   // command 0xF0 carries four characters of the token (the last group is padded with zeros)
                                if (cl.in[0] != 0xF0 || cl.tok.size() >= c.token.size()) { dead = true; break; }
                                cl.tok.append((const char*)cl.in + 1, 4);
                                if (cl.tok.size() >= c.token.size()) {
                                    if (tokenEq(cl.tok.substr(0, c.token.size()), c.token)) { cl.authed = true; cl.pending.assign((const char*)kGreeting, sizeof kGreeting); }
                                    else dead = true;
                                }
                                continue;
                            }
                            if (live.allowControl && cmds.size() < 1000)
                                cmds.push_back({cl.in[0], (uint32_t)cl.in[1] << 24 | (uint32_t)cl.in[2] << 16 | (uint32_t)cl.in[3] << 8 | cl.in[4]});
                        }
                    }
                }
                if (!dead && (rev & POLLOUT) && cl.queued()) {
#if defined(MSG_NOSIGNAL)
                    const int fl = MSG_NOSIGNAL;
#else
                    const int fl = 0;
#endif
                    const long long k = send(cl.s, cl.pending.data() + cl.sentOff, cl.queued(), fl);
                    if (k > 0) { cl.sent((size_t)k); st.sentBytes += (uint64_t)k; }
                    else if (k < 0 && !wouldBlockNow()) dead = true;
                }
                if (dead) { sockClose(cl.s); clients.erase(clients.begin() + (long)i); changed = true; }
                else i++;
            }
            if (changed) publishClients();
            int n = 0;
            for (const Client& cl : clients) n += cl.authed;
            listeners = n;
        }
        sockClose(ls);
    }
};

ShareServer::ShareServer() : p_(new Impl) {}
ShareServer::~ShareServer() { p_->stopThread(); }
ShareServer& ShareServer::get() { static ShareServer s; return s; }

void ShareServer::configure(const ShareConfig& cIn) {
    ShareConfig c = cIn;
    Impl& p = *p_;
    bool restart;
    {
        std::lock_guard<std::mutex> lk(p.mu);
        const int cur = p.cfg.on && p.cfg.port == 0 ? p.live.port : p.cfg.port;   // port 0 was asked for: the one it got
        if (c.lan && c.token.empty() && !c.lanNoToken) c.token = p.cfg.token.empty() ? remoteApiNewToken() : p.cfg.token;   // a LAN share always has a token
        restart = c.on != p.cfg.on || c.port != cur || c.lan != p.cfg.lan || c.token != p.cfg.token || c.lanNoToken != p.cfg.lanNoToken;
        if (!restart) c.port = p.cfg.port;
        p.cfg = c;
        p.live.allowControl = c.allowControl;
    }
    if (!restart) return;
    p.stopThread();
    active_ = false;
    if (!c.on) return;
    { std::lock_guard<std::mutex> lk(p.mu); p.live = c; p.st.lastError.clear(); p.st.sentBytes = 0; p.st.droppedBytes = 0; }
    active_ = true;
    if (!kBrowserNoNet) p.th = dect2::namedThread("onair-share", [this, c] { p_->run(c); });
    // wait until it listens (or failed), so that port 0 can be read back
    for (int i = 0; i < 400; i++) {
        { std::lock_guard<std::mutex> lk(p.mu); if (p.st.listening || !p.st.lastError.empty()) break; }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
}

ShareConfig ShareServer::config() const {
    std::lock_guard<std::mutex> lk(p_->mu);
    ShareConfig c = p_->cfg;
    if (c.on && c.port == 0) c.port = p_->live.port;
    return c;
}

void ShareServer::offer(const cf32* x, size_t n) {
    if (!active_.load(std::memory_order_relaxed) || n == 0) return;
    Impl& p = *p_;
    if (p.listeners.load() == 0) return;
    // one buffer per calling thread: a second engine (the TX studio's decode check) offers at the same time
    static thread_local std::vector<unsigned char> block;
    shareToU8(x, n, block);
    std::lock_guard<std::mutex> lk(p.stageMu);   // the engine never waits for the network: this lock is not held across a socket call
    if (p.stage.size() + block.size() > kMaxPending) { p.stageDropped += block.size(); return; }
    p.stage.insert(p.stage.end(), block.begin(), block.end());
}

std::vector<ShareCommand> ShareServer::takeCommands() {
    std::lock_guard<std::mutex> lk(p_->mu);
    std::vector<ShareCommand> v;
    v.swap(p_->cmds);
    return v;
}

ShareStatus ShareServer::status() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->st; }

} // namespace dect2
