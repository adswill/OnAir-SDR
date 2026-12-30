// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A stand-in for the user's DRA+ encoder add-on (libonair_draenc), for the tests of the runtime loader and the feed only: the four entry points
// OnAir looks up, no codec. Built several times from this file (FAKE_VARIANT, CMakeLists.txt):
//   0  a good library: every frame of 1024 samples per channel gives a unit of 40 bytes: 0x7FFF sync, a header whose frame size is 8 words
//      (32 bytes), then the first PCM sample (low byte, high byte) of the block as the recognisable payload, zeros, and 8 extension bytes 0xEE.
//      Rate, channel count and bit rate are kept in the unit: byte 6 = rate/1000, byte 7 = channels.
//   1  not an add-on: DRAEncEncode is missing
//   2  DRAEncCreate gives no encoder
//   3  fails on the 5th block (returns -1) and on every one after it
//   4  gives a unit whose length header does not fit (frame size 100 words in 40 bytes)
#ifdef _WIN32
#define FAKE_API __declspec(dllexport)
#else
#define FAKE_API __attribute__((visibility("default")))
#endif
#include <stdlib.h>
#include <string.h>

#ifndef FAKE_VARIANT
#define FAKE_VARIANT 0
#endif

typedef struct { int rate, ch, blocks; } Enc;

#if FAKE_VARIANT == 2
FAKE_API void* DRAEncCreate(int rate, int ch, int br) { (void)rate; (void)ch; (void)br; return 0; }
#else
FAKE_API void* DRAEncCreate(int rate, int ch, int br) {
    (void)br;
    Enc* e = (Enc*)calloc(1, sizeof(Enc));
    if (e) { e->rate = rate; e->ch = ch; }
    return e;
}
#endif
FAKE_API int DRAEncFrameSize(void* h) { (void)h; return 1024; }
FAKE_API void DRAEncDestroy(void* h) { free(h); }
#if FAKE_VARIANT != 1
FAKE_API int DRAEncEncode(void* h, const short* pcm, int frames, unsigned char* out, int cap) {
    Enc* e = (Enc*)h;
    if (frames != 1024 || cap < 40) return -2;
    e->blocks++;
#if FAKE_VARIANT == 3
    if (e->blocks >= 5) return -1;
#endif
    memset(out, 0, 40);
    out[0] = 0x7F; out[1] = 0xFF;
#if FAKE_VARIANT == 4
    /* frame size field 100 words (bits 30..21 of the header word) */
    out[2] = (unsigned char)((100u << 21) >> 24); out[3] = (unsigned char)((100u << 21) >> 16); out[4] = 0; out[5] = 0;
#else
    out[2] = (unsigned char)((8u << 21) >> 24); out[3] = (unsigned char)((8u << 21) >> 16); out[4] = 0; out[5] = 0;
#endif
    out[6] = (unsigned char)(e->rate / 1000); out[7] = (unsigned char)e->ch;
    out[8] = (unsigned char)(pcm[0] & 0xFF); out[9] = (unsigned char)((pcm[0] >> 8) & 0xFF);
    memset(out + 32, 0xEE, 8);
    return 40;
}
#endif
