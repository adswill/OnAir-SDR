// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The loops of xband_kernels.cpp, included once for each instruction set, inside a namespace that defines XB_FN and the eight-lane type F
// with its functions. No include guard: that is the point.

// The matched filter at p: 1/128 of a sample with 32 more bits below, half a step already added. Two by two interleaved sums are left.
// VECS: the filter's length in vectors of four samples, 0 when it is only known at run time (vecs).
template<int VECS> XB_FN F strobe(const float* h, int vecs, const float* xf, int64_t p) {
    const int nv = VECS ? VECS : vecs;
    const float* s = xf + 2 * (p >> 39);
    const float* t = h + (p >> 32 & (dsp::StrobeBank::kPhases - 1)) * (8 * nv);
    F a = mul(load(t), load(s));
    for (int v = 1; v < nv; v++) a = madd(load(t + 8 * v), load(s + 8 * v), a);
    return a;
}

// One block's strobes: 2 * kTrackBlock values of the matched filter, dq apart, the even ones into mr / mi, the odd ones into ar / ai.
template<int VECS> XB_FN void strobes(const float* h, int vecs, const float* xf, int64_t q, int64_t dq, F& mr, F& mi, F& ar, F& ai) {
    F m[4], e[4];
    for (int k = 0; k < 4; k++) {   // strobes 2k and 2k + 8: the two halves of the result
        const int64_t p = q + 2 * k * dq;
        m[k] = fold(strobe<VECS>(h, vecs, xf, p), strobe<VECS>(h, vecs, xf, p + 8 * dq));
        e[k] = fold(strobe<VECS>(h, vecs, xf, p + dq), strobe<VECS>(h, vecs, xf, p + 9 * dq));
    }
    const F m0 = pairSum(m[0], m[1]), m1 = pairSum(m[2], m[3]), e0 = pairSum(e[0], e[1]), e1 = pairSum(e[2], e[3]);
    mr = evens(m0, m1); mi = odds(m0, m1); ar = evens(e0, e1); ai = odds(e0, e1);
}

template<XbMod MOD, int VECS> XB_FN size_t trackLoop(TrackState& st, const dsp::StrobeBank& bank, const cf32* x, size_t len, float* outI, float* outQ) {
    constexpr int M = kTrackBlock;
    TrackState t = st;
    const FastSinCos& trig = FastSinCos::get();
    const float* const xf = reinterpret_cast<const float*>(x - bank.half + 1);
    const float* const h = bank.h2.data();
    const int vecs = bank.len / 4;
    const double end = (double)len - (bank.half + 1), scale = dsp::StrobeBank::kPhases * 4294967296.0;
    const F one = all(1.f), minusOne = all(-1.f), zero = all(0.f);
    const F even = ramp(0.f, 2.f);
    F lastR = all(t.lastRe), lastI = all(t.lastIm), lastM = all(t.midIm);   // the last lane counts
    size_t n = 0;
    while (t.pos + (M + 1) * t.sps < end) {
        const double hs = t.sps * 0.5;
        F mr, mi, ar, ai;
        strobes<VECS>(h, vecs, xf, (int64_t)(t.pos * scale) + (int64_t(1) << 31), (int64_t)(hs * scale), mr, mi, ar, ai);
        // the carrier: at most a few degrees from the start of the block, the series is exact to 1e-7
        const cf32 base = trig.polar(1.f, -t.phase);
        const float dw = (float)(-t.freq * hs), dw2 = dw * dw;
        const float hc = 1 - dw2 * (0.5f - dw2 * (1.f / 24)), hsn = dw * (1 - dw2 * (1.f / 6 - dw2 * (1.f / 120)));
        const F w = mul(all(dw), even), w2 = mul(w, w);
        const F c = nmadd(w2, nmadd(w2, all(1.f / 24), all(0.5f)), one);
        const F s = mul(w, nmadd(w2, nmadd(w2, all(1.f / 120), all(1.f / 6)), one));
        const F br = all(base.real()), bi = all(base.imag());
        const F tr = nmadd(bi, s, mul(br, c)), ti = madd(bi, c, mul(br, s));
        const F ur = nmadd(ti, all(hsn), mul(tr, all(hc))), ui = madd(ti, all(hc), mul(tr, all(hsn)));   // half a symbol on
        const F mR = nmadd(mi, ti, mul(mr, tr)), mI = madd(mi, tr, mul(mr, ti));
        const F aR = nmadd(ai, ui, mul(ar, ur)), aI = madd(ai, ur, mul(ar, ui));

        const float gain = 1 / t.agc;
        const F g = all(gain), ge = all(1 / std::max(1e-6f, t.agc * t.agc));
        const F pR = shiftIn(lastR, aR), pI = shiftIn(lastI, aI);
        F I, Q, et;
        if (MOD == kXbOqpsk) {   // I of the last strobe and Q of the half symbol after it
            const F pM = shiftIn(lastM, mI);
            I = mul(pR, g); Q = mul(mI, g);
            et = madd(sub(pM, mI), pI, mul(sub(pR, aR), mR));
        } else {
            I = mul(aR, g); Q = mul(aI, g);
            et = mul(sub(pR, aR), mR);
            if (MOD == kXbQpsk) et = madd(sub(pI, aI), mI, et);
        }
        lastR = aR; lastI = aI; lastM = mI;
        et = least(most(mul(et, ge), minusOne), one);
        F ec, ab, mag;
        if (MOD == kXbBpsk) {
            ec = signOf(I, Q);
            ab = size(I); mag = root(madd(I, I, mul(Q, Q)));
        } else {
            ec = sub(signOf(I, Q), signOf(Q, I));
            ab = mul(all(0.5f), add(size(I), size(Q))); mag = root(mul(all(0.5f), madd(I, I, mul(Q, Q))));
        }
        ec = least(most(ec, minusOne), one);
        const F dev = sub(ab, all(t.meanAbs));
        float a4[4], b4[4];   // the sums over the block
        sums(et, ec, size(ec), mag, a4);
        sums(ab, mul(dev, dev), zero, zero, b4);
        const double es = a4[0], cs = a4[1];
        t.agc = std::max(3e-5f, t.agc + 0.002f * t.agc * (a4[3] - M));
        t.carrierLock += 0.002f * ((M - a4[2]) - M * t.carrierLock);
        t.varAbs += 0.003f * (b4[1] - M * t.varAbs);
        t.meanAbs += 0.003f * (b4[0] - M * t.meanAbs);

        t.pos += M * t.sps + t.tA * es * t.spsNom * 0.5;
        t.phase += M * t.sps * t.freq + t.cA * cs;
        if (t.phase > 2 * math::kPi) t.phase -= 2 * math::kPi; else if (t.phase < -2 * math::kPi) t.phase += 2 * math::kPi;
        t.sps = std::clamp(t.sps + t.tB * es * t.spsNom, t.spsNom * 0.992, t.spsNom * 1.008);
        t.freq += t.cB * cs / t.spsNom;
        store(outI + n, I); store(outQ + n, Q);
        n += M;
    }
    float l[8];
    store(l, lastR); t.lastRe = l[7]; store(l, lastI); t.lastIm = l[7]; store(l, lastM); t.midIm = l[7];
    st = t;
    return n;
}

template<XbMod MOD> XB_FN size_t trackLength(TrackState& st, const dsp::StrobeBank& bank, const cf32* x, size_t len, float* I, float* Q) {
    if (bank.len == 12) return trackLoop<MOD, 3>(st, bank, x, len, I, Q);   // up to 1.5 samples a symbol: the widest links
    if (bank.len == 16) return trackLoop<MOD, 4>(st, bank, x, len, I, Q);   // up to 2
    return trackLoop<MOD, 0>(st, bank, x, len, I, Q);
}

XB_FN size_t track(TrackState& st, const dsp::StrobeBank& bank, const cf32* x, size_t len, float* I, float* Q) {
    switch (st.mod) {
    case kXbBpsk: return trackLength<kXbBpsk>(st, bank, x, len, I, Q);
    case kXbQpsk: return trackLength<kXbQpsk>(st, bank, x, len, I, Q);
    default: return trackLength<kXbOqpsk>(st, bank, x, len, I, Q);
    }
}
