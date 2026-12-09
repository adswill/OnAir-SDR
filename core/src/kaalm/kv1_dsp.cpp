// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/kaalm/kv1_dsp.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace dect2::kaalm::kv1 {

static const double kPi = 3.14159265358979323846;

void lpcFromFrame(const float* x, int n, float a[kOrder + 1]) {
    std::vector<double> xw((size_t)n);
    for (int i = 0; i < n; i++) xw[(size_t)i] = (double)x[i] * (0.54 - 0.46 * std::cos(2.0 * kPi * i / (n - 1)));
    double r[kOrder + 1];
    for (int k = 0; k <= kOrder; k++) {
        double s = 0;
        for (int i = 0; i + k < n; i++) s += xw[(size_t)i] * xw[(size_t)(i + k)];
        r[k] = s;
    }
    r[0] = r[0] * 1.0001 + 1.0;
    for (int k = 1; k <= kOrder; k++) {
        const double u = 2.0 * kPi * 60.0 / 8000.0 * k;
        r[k] *= std::exp(-0.5 * u * u);
    }
    double aa[kOrder + 1] = {1.0}, tmp[kOrder + 1];
    double err = r[0];
    for (int i = 1; i <= kOrder; i++) {
        double acc = r[i];
        for (int j = 1; j < i; j++) acc += aa[j] * r[i - j];
        const double k = -acc / err;
        for (int j = 1; j < i; j++) tmp[j] = aa[j];
        for (int j = 1; j < i; j++) aa[j] = tmp[j] + k * tmp[i - j];
        aa[i] = k;
        err *= (1.0 - k * k);
        if (err <= 1e-9) break;
    }
    double g = 1.0;
    a[0] = 1.0f;
    for (int i = 1; i <= kOrder; i++) {
        g *= 0.998;
        a[i] = (float)(aa[i] * g);
    }
}

namespace {
// the symmetric polynomial of degree 10 (coefficients c[0..10], c[k] = c[10-k]) at angle w
inline double symEval(const double c[kOrder + 1], double w) {
    double s = c[kOrder / 2];
    for (int k = 0; k < kOrder / 2; k++) s += 2.0 * c[k] * std::cos((kOrder / 2 - k) * w);
    return s;
}
int findRoots(const double c[kOrder + 1], double* out) {
    const int grid = 400;
    int n = 0;
    double w0 = 1e-4, f0 = symEval(c, w0);
    for (int i = 1; i <= grid && n < kOrder / 2; i++) {
        const double w1 = kPi * i / grid;
        const double f1 = symEval(c, w1);
        if ((f0 < 0) != (f1 < 0) || f1 == 0.0) {
            double lo = w0, hi = w1, flo = f0;
            for (int it = 0; it < 24; it++) {
                const double m = 0.5 * (lo + hi), fm = symEval(c, m);
                if ((fm < 0) == (flo < 0)) { lo = m; flo = fm; } else hi = m;
            }
            out[n++] = 0.5 * (lo + hi);
        }
        w0 = w1; f0 = f1;
    }
    return n;
}
}  // namespace

bool lpcToLsf(const float a[kOrder + 1], float lsf[kOrder]) {
    double f1[kOrder + 1], f2[kOrder + 1];
    // A(z) +- z^-11 A(1/z), divided by (1 + z^-1) and (1 - z^-1)
    double prev1 = 0.0, prev2 = 0.0;
    for (int i = 0; i <= kOrder; i++) {
        const double ai = a[i], aj = (i == 0) ? 0.0 : (double)a[kOrder + 1 - i];
        f1[i] = (ai + aj) - prev1;
        f2[i] = (ai - aj) + prev2;
        prev1 = f1[i];
        prev2 = f2[i];
    }
    double r1[kOrder / 2], r2[kOrder / 2];
    const int n1 = findRoots(f1, r1), n2 = findRoots(f2, r2);
    if (n1 != kOrder / 2 || n2 != kOrder / 2) return false;
    for (int i = 0; i < kOrder / 2; i++) { lsf[2 * i] = (float)r1[i]; lsf[2 * i + 1] = (float)r2[i]; }
    return true;
}

void lsfToLpc(const float lsf[kOrder], float a[kOrder + 1]) {
    double P[kOrder + 2] = {1.0, 1.0}, Q[kOrder + 2] = {1.0, -1.0};
    int lp = 1, lq = 1;
    for (int i = 0; i < kOrder; i++) {
        double* A = (i % 2 == 0) ? P : Q;
        int& l = (i % 2 == 0) ? lp : lq;
        const double c = -2.0 * std::cos((double)lsf[i]);
        double t[kOrder + 2] = {0};
        for (int k = 0; k <= l + 2 && k <= kOrder + 1; k++) {
            double v = 0;
            if (k <= l) v += A[k];
            if (k >= 1 && k - 1 <= l) v += c * A[k - 1];
            if (k >= 2 && k - 2 <= l) v += A[k - 2];
            t[k] = v;
        }
        l += 2;
        for (int k = 0; k <= l && k <= kOrder + 1; k++) A[k] = t[k];
    }
    for (int i = 0; i <= kOrder; i++) a[i] = (float)(0.5 * (P[i] + Q[i]));
    a[0] = 1.0f;
}

void stabilizeLsf(float lsf[kOrder]) {
    std::sort(lsf, lsf + kOrder);
    const float gap = 0.025f;
    for (int i = 0; i < kOrder; i++) {
        const float lo = (i == 0) ? 0.02f : lsf[i - 1] + gap;
        if (lsf[i] < lo) lsf[i] = lo;
    }
    if (lsf[kOrder - 1] > (float)kPi - 0.02f) {
        lsf[kOrder - 1] = (float)kPi - 0.02f;
        for (int i = kOrder - 2; i >= 0; i--)
            if (lsf[i] > lsf[i + 1] - gap) lsf[i] = lsf[i + 1] - gap;
    }
}

double lpcPowerGain(const float a[kOrder + 1]) {
    double y[160] = {0};
    double e = 0;
    for (int n = 0; n < 160; n++) {
        double v = (n == 0) ? 1.0 : 0.0;
        for (int i = 1; i <= kOrder && i <= n; i++) v -= (double)a[i] * y[n - i];
        y[n] = v;
        e += v * v;
    }
    return e;
}

void lsfWeights(const float lsf[kOrder], float w[kOrder]) {
    for (int i = 0; i < kOrder; i++) {
        const float lo = (i == 0) ? 0.0f : lsf[i - 1];
        const float hi = (i == kOrder - 1) ? (float)kPi : lsf[i + 1];
        const float d1 = std::max(lsf[i] - lo, 0.02f), d2 = std::max(hi - lsf[i], 0.02f);
        w[i] = 1.0f / d1 + 1.0f / d2;
    }
}

}  // namespace dect2::kaalm::kv1
