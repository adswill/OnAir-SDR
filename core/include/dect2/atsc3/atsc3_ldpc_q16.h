// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Layered normalised min-sum LDPC decoder in 16-bit integers that works on up to 16 code words of one code at once (one AVX2 vector holds one
// value from each word). Any parity check matrix, given as check -> variable lists.
#ifndef DECT2_ATSC3_LDPC_Q16_H
#define DECT2_ATSC3_LDPC_Q16_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// 1 when the decoder can run here (x86-64 processor with AVX2 and FMA, GCC or Clang build), else 0
int32_t dect2_ldpc_q16_available(void);

// llr: nblk (1..16) consecutive words of n values, positive means bit 0. Check c uses the variables cidx[cptr[c] .. cptr[c+1]-1]; nedges = cptr[nc].
// scale: integer units per 1.0 of LLR. At most `iters` sweeps; the check messages are multiplied by `alpha` (below 1).
// corr != 0 applies the two-minimum correction (dect2/dsp/minsum_corr.h).
// Giving up, only when abort_k > 0: from sweep abort_k on, a word still failing is dropped if abort_t > 0 and at least abort_t checks fail, or if
// abort_stall > 0 and the number of failing checks has not gone down for abort_stall sweeps in a row.
// Per word: bits (n values 0/1, words back to back), conv (1 = every check holds), its (sweeps done), bad (failing checks).
// work: at least n*16 + nc*48 + nedges values.
// Returns 0, or -1 for a check of degree above 128, -2 for nblk outside 1..16, -3 when not available; nothing is written then.
int32_t dect2_ldpc_layered_q16(const float* llr, int32_t nblk, int32_t n, int32_t nc, int32_t nedges, const int32_t* cptr, const int32_t* cidx,
                               int32_t iters, float alpha, float scale, int32_t corr, int32_t abort_k, int32_t abort_t, int32_t abort_stall,
                               uint8_t* bits, uint8_t* conv, int32_t* its, int32_t* bad, int16_t* work);

#ifdef __cplusplus
}
#endif

#endif
