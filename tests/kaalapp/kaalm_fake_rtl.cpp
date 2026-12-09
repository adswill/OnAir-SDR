// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Developer tool: a fake rtl_tcp server (250 kHz) that plays one row of the KAAL-M rate list the way a tuner would deliver it (profile rate -> optional link rate -> 250 kHz with
// 30 ppm, a carrier offset, noise, 8 bit), in a loop, so the app's Receive tab can be run and photographed headless:
//   kaalm_fake_rtl PORT [N=5] [KBPS=16] [strong|weak] [MARGIN_DB=4] [LINK_HZ=96000] [CFO_HZ=1200] [SUPERFRAMES=16]
//   ONAIR_KAAL_CONFIG_DIR=/tmp/kaaldecode2 ONAIR_KAAL_RX_CONNECT=127.0.0.1:PORT onair-kaal --hidden --mute --tab 2 --shot f.png
#include "../../core/src/net/tcp_client.h"
#include "kaalm_testsig.h"
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <thread>
#include <vector>

using namespace kaalsig;

int main(int argc, char** argv) {
    const int port = argc > 1 ? std::atoi(argv[1]) : 1250;
    const int n = argc > 2 ? std::atoi(argv[2]) : 5;
    const int kbps = argc > 3 ? std::atoi(argv[3]) : 16;
    const bool strong = !(argc > 4 && !std::strcmp(argv[4], "weak"));
    const double margin = argc > 5 ? std::atof(argv[5]) : 4;
    const int link = argc > 6 ? std::atoi(argv[6]) : 96000;
    const double cfo = argc > 7 ? std::atof(argv[7]) : 1200;
    const int sf = argc > 8 ? std::atoi(argv[8]) : 16;
    int ri = 0;
    while (ri < kNumWidthRates && kWidthRates[ri] != kbps) ri++;
    if (ri >= kNumWidthRates || n < 1 || n > kMaxVariantStations) { std::fprintf(stderr, "no such row: %d x %d kbit/s\n", n, kbps); return 1; }
    const ProfileId id = widthProfileId(n, ri, strong ? SignalVariant::Strong : SignalVariant::Weak);
    const BroadcastProfile& p = profileById(id);
    if (!p.available) { std::fprintf(stderr, "row not available: %s\n", p.unavailableReason); return 1; }
    double rate = 0;
    std::string err;
    const std::vector<cf32> bb = cleanSignal(id, sf, link, rate, err);
    if (bb.empty()) { std::fprintf(stderr, "signal: %s\n", err.c_str()); return 1; }
    const double need = kaalapp::kaalmNeedDb(p);
    const std::vector<cf32> q = toTuner(bb, rate, p, need + margin + 3.5, cfo, 30, true);
    std::vector<unsigned char> iq(q.size() * 2);
    for (size_t i = 0; i < q.size(); i++) {
        iq[2 * i] = (unsigned char)std::lround(127.5f + 127.5f * q[i].real());
        iq[2 * i + 1] = (unsigned char)std::lround(127.5f + 127.5f * q[i].imag());
    }
    netInit();
    sock_t ls = socket(AF_INET, SOCK_STREAM, 0);
    int one = 1;
    setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, (const char*)&one, sizeof one);
    sockaddr_in a{};
    a.sin_family = AF_INET; a.sin_addr.s_addr = htonl(INADDR_LOOPBACK); a.sin_port = htons((uint16_t)port);
    if (bind(ls, (sockaddr*)&a, sizeof a) != 0 || listen(ls, 2) != 0) { std::fprintf(stderr, "bind failed\n"); return 1; }
    std::printf("fake rtl_tcp on 127.0.0.1:%d: %d x %d kbit/s %s (%s), %.2f kHz wide, input SNR %.1f dB, link %d Hz, offset %.0f Hz\n", port, n, kbps, strong ? "strong" : "weak", p.name, p.widthHz() / 1e3, need + margin + 3.5, link, cfo);
    std::fflush(stdout);
    const unsigned char hdr[12] = {'R', 'T', 'L', '0', 0, 0, 0, 5, 0, 0, 0, 29};
    const size_t chunk = (size_t)(kRtl * 0.02) * 2;
    for (;;) {
        sock_t c = accept(ls, nullptr, nullptr);
        if (c == kBadSock) continue;
        sockSendAll(c, hdr, sizeof hdr);
        size_t pos = 0;
        for (;;) {
            fd_set r2; FD_ZERO(&r2); FD_SET(c, &r2);
            timeval t0{0, 0};
            if (select((int)c + 1, &r2, nullptr, nullptr, &t0) > 0) {
                unsigned char b[256];
                if (sockRecv(c, b, sizeof b) <= 0) break;   // the commands are ignored
            }
            if (pos + chunk > iq.size()) pos = 0;
            if (!sockSendAll(c, iq.data() + pos, chunk)) break;
            pos += chunk;
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        sockShutdown(c);
        sockClose(c);
    }
}
