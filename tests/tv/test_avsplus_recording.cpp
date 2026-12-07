// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 OnAir contributors

// Optional real AVS+ regression: no GUI, sound device or broadcast fixture required in the repository.
// test_avsplus_recording multiplex.ts /path/to/avsplus-libraries
#include "dect2/tv/avsplus_dec.h"
extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
}
#include <cstdio>
#include <cstdlib>
#include <map>
#include <set>
#include <vector>

using namespace dect2;

struct Packet { std::vector<uint8_t> data; int64_t pts; bool key; };
struct Stream { int pid, w, h; std::vector<Packet> packets; bool avsPlus = false; };

int main(int argc, char** argv) {
    const char* path = argc > 1 ? argv[1] : std::getenv("ONAIR_AVSPLUS_TEST_TS");
    const char* dir = argc > 2 ? argv[2] : std::getenv("DECT2_AVSPLUS_DIR");
    if (!path || !*path || !dir || !*dir) {
        printf("SKIP: supply a TS with AVS+ programs of different sizes and its add-on folder\n");
        return 77;
    }
    avsPlusSetLibraryDir(dir);
    const auto lib = avsPlusLibrary();
    if (!lib.hasDecoder) { printf("FAIL: %s\n", lib.message.c_str()); return 1; }
    AVFormatContext* fmt = nullptr;
    if (avformat_open_input(&fmt, path, av_find_input_format("mpegts"), nullptr) < 0) return 1;
    if (avformat_find_stream_info(fmt, nullptr) < 0) { avformat_close_input(&fmt); return 1; }
    std::map<int, Stream> streams;
    for (unsigned i = 0; i < fmt->nb_streams; i++) {
        const auto* cp = fmt->streams[i]->codecpar;
        if (cp->codec_id == AV_CODEC_ID_CAVS) streams.emplace((int)i, Stream{fmt->streams[i]->id, cp->width, cp->height, {}, false});
    }
    AVPacket* pkt = av_packet_alloc();
    while (pkt && av_read_frame(fmt, pkt) >= 0) {
        auto it = streams.find(pkt->stream_index);
        if (it != streams.end() && pkt->size > 0) {
            auto& s = it->second;
            for (int i = 0; i + 4 < pkt->size; i++) {
                const auto* p = pkt->data + i;
                if (!p[0] && !p[1] && p[2] == 1 && p[3] == 0xB0 && p[4] == 0x48) s.avsPlus = true;
            }
            s.packets.push_back({{pkt->data, pkt->data + pkt->size}, pkt->pts == AV_NOPTS_VALUE ? INT64_MIN : pkt->pts, (pkt->flags & AV_PKT_FLAG_KEY) != 0});
        }
        av_packet_unref(pkt);
    }
    av_packet_free(&pkt);
    avformat_close_input(&fmt);
    std::vector<const Stream*> order;
    std::set<std::pair<int, int>> sizes;
    for (const auto& [idx, s] : streams) if (s.avsPlus && s.w > 0 && s.h > 0) { order.push_back(&s); sizes.insert({s.w, s.h}); }
    if (sizes.size() < 2) { printf("FAIL: recording needs at least two AVS+ picture sizes\n"); return 1; }

    int failures = 0;
    auto play = [&](AvsPlusDecoder& dec, const Stream& s) {
        if (!dec.open()) { printf("FAIL: %s\n", dec.error().c_str()); failures++; return; }
        size_t pictures = 0, rejected = 0, wrongSize = 0;
        for (const auto& p : s.packets) {
            if (!dec.send(p.data.data(), p.data.size(), p.pts, p.key)) rejected++;
            AvsPicture pic;
            while (dec.receive(pic)) {
                pictures++;
                if (pic.w != s.w || pic.h != s.h || !pic.data[1] || !pic.data[2]) wrongSize++;
            }
        }
        printf("PID %d (%dx%d): %zu pictures, %zu rejected packets, %zu wrong sizes\n", s.pid, s.w, s.h, pictures, rejected, wrongSize);
        // Captures may contain transport gaps; require real pictures of the expected size, rather than a particular frame count.
        if (!pictures || wrongSize) failures++;
    };
    size_t warmPool = 0;
    for (int cycle = 0; cycle < 2; cycle++) {
        for (const Stream* s : order) { AvsPlusDecoder dec; play(dec, *s); }
        for (auto it = order.rbegin(); it != order.rend(); ++it) { AvsPlusDecoder dec; play(dec, **it); }
        const size_t pool = avsPlusParkedContexts();
        if (!cycle) warmPool = pool;
        else if (pool != warmPool) { printf("FAIL: parked contexts grew on repeated switching (%zu -> %zu)\n", warmPool, pool); failures++; }
    }
    // Also cover size changes in both directions within one decoder, e.g. the selected service changes format.
    { AvsPlusDecoder dec; for (const Stream* s : order) play(dec, *s); play(dec, *order.front()); }
    printf("avsplus_recording: %s\n", failures ? "FAILED" : "OK");
    return failures ? 1 : 0;
}
