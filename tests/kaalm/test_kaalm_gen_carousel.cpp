// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The picture carousel (and the metadata schedule) continue across render() calls: a programme rendered in short segments must still
// deliver a picture that needs more records than one segment carries. 3 segments of 2 superframes, a picture of 4 records.
#include "dect2/kaalm/generator.h"
#include "dect2/kaalm/receiver.h"
#include <cmath>
#include <cstdio>

using namespace dect2::kaalm;
static int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL %s:%d ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); g_fail++; } } while (0)

static SlotInput tone(double seconds, int ch, const char* name) {
    SlotInput s;
    s.channels = ch;
    s.name = name;
    s.callsign = "ABC123";
    const size_t n = (size_t)(seconds * 48000);
    s.pcm.resize(n * ch);
    for (size_t i = 0; i < n; i++)
        for (int c = 0; c < ch; c++) s.pcm[i * ch + c] = (float)(0.25 * std::sin(2 * M_PI * 330 * i / 48000.0));
    return s;
}

int main() {
    const int segSf = 2, segments = 3;
    Generator g;
    g.setProfile(ProfileId::Layered2x24);
    Picture pic;
    pic.id = 9; pic.title = "Cover"; pic.displaySeconds = 8;
    for (int i = 0; i < 700; i++) pic.data.push_back((uint8_t)(i * 31 + 7));
    g.setPictures({pic});
    std::vector<float> all;
    for (int k = 0; k < segments; k++) {
        g.setSlot(0, tone(2.4 * segSf, 2, "One"));
        g.setSlot(1, tone(2.4 * segSf, 1, "Two"));
        const std::vector<float> x = g.render();
        CHECK(g.stats().superframes == segSf, "segment %d: %d superframes", k, g.stats().superframes);
        CHECK(g.carouselPosition() == (uint64_t)k * segSf, "segment %d starts at carousel position %llu", k, (unsigned long long)g.carouselPosition());
        all.insert(all.end(), x.begin(), x.end());
    }
    KaalmReceiver rx(ProfileId::Layered2x24);
    rx.selectSlot(0);
    all.insert(all.end(), (size_t)(2.4 * 48000), 0.f);
    for (size_t i = 0; i < all.size(); i += 4800) rx.feed(all.data() + i, std::min<size_t>(4800, all.size() - i));
    const auto pics = rx.pictures();
    printf("segments %d x %d superframes: pictures received %zu\n", segments, segSf, pics.size());
    CHECK(pics.size() == 1 && pics[0].data == pic.data, "picture split over segments arrived intact (%zu)", pics.size());
    g.resetCarousel();
    CHECK(g.carouselPosition() == 0, "reset");
    if (g_fail) { printf("FAILED (%d)\n", g_fail); return 1; }
    printf("OK\n");
    return 0;
}
