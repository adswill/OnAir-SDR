// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A stand-in for a user-installed fdk-aac with the HDC encoder, for the tests of the runtime loader and the transmitter: the entry points OnAir
// looks up, no codec. FAKE_VARIANT 0: a "packet" is an ADTS header and bytes; the first byte is 40 for sound, 30 for sound in the first of two
// channels only, 35 in the second only and 20 for silence, the length is
// what the bit rate gives (one byte less in every second packet). It takes only the MPEG
// channel order (0): the real one turns the channels round in the WAV order, but not in every version. 1: a plain fdk-aac, which refuses the HDC object type.
#ifdef _WIN32
#define FAKE_API __declspec(dllexport)
#else
#define FAKE_API __attribute__((visibility("default")))
#endif
#include <stdlib.h>
#include <string.h>

typedef struct { int bitrate, channels, frames; } Enc;
typedef struct { int numBufs; void** bufs; int* ids; int* sizes; int* elSizes; } BufDesc;
typedef struct { int numInSamples, numAncBytes; } InArgs;
typedef struct { int numOutBytes, numInSamples, numAncBytes; } OutArgs;
typedef struct { unsigned maxOut, maxAnc, fill, channels, frameLength, delay; unsigned char conf[64]; unsigned confSize; } Info;

FAKE_API int aacEncOpen(void** h, unsigned modules, unsigned channels) { (void)modules; (void)channels; *h = calloc(1, sizeof(Enc)); return *h ? 0 : 0x21; }
FAKE_API int aacEncClose(void** h) { free(*h); *h = 0; return 0; }
FAKE_API int aacEncoder_SetParam(void* h, int key, unsigned v) {
    Enc* e = (Enc*)h;
    if (key == 0x0100) return FAKE_VARIANT == 0 && v == 127 ? 0 : 0x23;
    if (key == 0x0101) e->bitrate = (int)v;
    if (key == 0x0103 && v != 44100) return 0x23;
    if (key == 0x0106) e->channels = (int)v;
    if (key == 0x0107 && v != 0) return 0x23;
    return 0;
}
FAKE_API int aacEncInfo(void* h, Info* i) {
    memset(i, 0, sizeof *i);
    i->maxOut = 1536; i->channels = (unsigned)((Enc*)h)->channels; i->frameLength = 2048;
    return 0;
}
FAKE_API int aacEncEncode(void* h, const BufDesc* in, const BufDesc* out, const InArgs* ia, OutArgs* oa) {
    Enc* e = (Enc*)h;
    if (!in) return 0;
    if (ia->numInSamples != 2048 * e->channels) return 0x60;
    oa->numInSamples = ia->numInSamples;
    oa->numOutBytes = 0;
    if (e->frames++ == 0) return 0;      // the first frame only fills the encoder
    const short* s = (const short*)in->bufs[0];
    int peak[2] = {0, 0};
    for (int i = 0; i < ia->numInSamples; i++) { const int c = i % e->channels; if (s[i] > peak[c]) peak[c] = s[i]; }
    const int first = peak[0] > 1000, second = e->channels == 1 ? first : peak[1] > 1000;
    const int n = e->bitrate * 2048 / 44100 / 8 - (e->frames & 1), total = n + 7;
    unsigned char* d = (unsigned char*)out->bufs[0];
    memset(d, 0x55, (size_t)total);
    d[0] = 0xFF; d[1] = 0xF1; d[2] = 0x5C; d[3] = (unsigned char)(0x80 | (total >> 11)); d[4] = (unsigned char)(total >> 3); d[5] = (unsigned char)((total << 5) | 0x1F); d[6] = 0xFC;
    d[7] = first && second ? 40 : first ? 30 : second ? 35 : 20;
    oa->numOutBytes = total;
    return 0;
}
