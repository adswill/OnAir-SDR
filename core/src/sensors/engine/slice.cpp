// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Slicers: pulse and gap widths to bit rows, one per coding.
#include "dect2/sensors/subghz.h"
#include <algorithm>
#include <cstdlib>
#include <utility>

namespace dect2::subghz {

namespace {
struct Widths { int s = 0, l = 0, reset = 0, gap = 0, sync = 0, tol = 0; };

// whole samples by truncation; false when a non zero timing is shorter than one sample
bool toSamples(const Timing& t, uint32_t rate, Widths& w) {
    const std::pair<float, int*> all[] = {{t.shortUs, &w.s}, {t.longUs, &w.l}, {t.resetUs, &w.reset},
                                          {t.gapUs, &w.gap}, {t.syncUs, &w.sync}, {t.toleranceUs, &w.tol}};
    for (const auto& [us, out] : all) {
        if (us <= 0) continue;
        *out = (int)std::min((double)us * rate / 1e6, 1e9);
        if (*out == 0) return false;
    }
    return true;
}

// collects the rows of one message and hands them over when it ends
struct Message {
    const std::function<void(BitRows&)>& deliver;
    BitRows rows;
    void bit(int b) { rows.addBit(b); }
    void bits(int b, int n) { while (n-- > 0) rows.addBit(b); }
    void newRow() { if (!rows.empty()) rows.addRow(); }
    void breakRow() { if (rows.rowHasBits()) rows.addRow(); }
    void end() {
        if (rows.hasData()) deliver(rows);
        rows.clear();
    }
};

bool near(int width, int nominal, int tol) { return std::abs(width - nominal) < tol; }          // exclusive window
bool within(int width, int nominal, int tol) { return std::abs(width - nominal) <= tol; }       // inclusive
int rounded(double v) { return v <= 0 ? 0 : (int)(v + 0.5); }

// the widths actually sent, measured from the package: {pulse unit, bit period}
std::pair<double, double> pcmClock(const Package& p, const Widths& w, int tol) {
    const size_t n = p.pulse.size();
    if (w.s != w.l) {
        auto good = [&](size_t i) { return within(p.pulse[i], w.s, tol) && within(p.pulse[i] + p.gap[i], w.l, tol); };
        double sumP = 0, sumB = 0, bestP = 0, bestB = 0, allP = 0, allB = 0;
        int run = 0, best = 0, count = 0;
        for (size_t i = 0; i < n; i++) {
            if (!good(i)) {
                run = 0;
                sumP = sumB = 0;
                continue;
            }
            const double period = (double)p.pulse[i] + p.gap[i];
            sumP += p.pulse[i];
            sumB += period;
            allP += p.pulse[i];
            allB += period;
            count++;
            if (++run > best) {
                best = run;
                bestP = sumP;
                bestB = sumB;
            }
        }
        if (best >= 4) return {bestP / best, bestB / best};
        if (count > 8) return {allP / count, allB / count};
        return {(double)w.s, (double)w.l};
    }

    auto element = [&](size_t i) { return i % 2 ? p.gap[i / 2] : p.pulse[i / 2]; };
    double sum = 0, bestSum = 0, allSum = 0;
    int run = 0, best = 0, bits = 0;
    for (size_t i = 0; i < 2 * n; i++) {
        const int e = element(i);
        for (int k = 1; k <= 2; k++)
            if (within(e, k * w.l, tol)) {
                allSum += e;
                bits += k;
                break;
            }
        if (rounded((double)e / w.l) != 1) {
            run = 0;
            sum = 0;
            continue;
        }
        sum += e;
        if (++run > best) {
            best = run;
            bestSum = sum;
        }
    }
    if (best >= 12) return {bestSum / best, bestSum / best};
    if (bits > 20) return {allSum / bits, allSum / bits};
    return {(double)w.l, (double)w.l};
}

void slicePcm(const Package& p, const Widths& w, Message& m) {
    if (!w.s || !w.l) return;
    const int tol = w.tol ? w.tol : w.l / 4;
    const auto [unit, period] = pcmClock(p, w, tol);
    const int rowGap = w.gap ? w.gap : w.reset;
    const int maxZeros = rowGap / w.l;
    for (size_t i = 0; i < p.pulse.size(); i++) {
        const int pulse = p.pulse[i], gap = p.gap[i];
        if (w.s != w.l && !within(pulse, w.s, tol)) {
            m.rows.clear();            // return to zero: a wrong pulse spoils the message so far
        } else {
            m.bits(1, rounded(pulse / unit));
            const int zeros = rounded((gap + unit - period) / period);
            m.bits(0, w.reset ? std::min(zeros, maxZeros) : zeros);
        }
        if (i + 1 == p.pulse.size() || gap > w.reset) m.end();
        else if (gap > rowGap) m.newRow();
    }
}

void slicePpm(const Package& p, const Widths& w, Message& m) {
    if (!w.s || !w.l) return;
    const int limit = w.gap ? w.gap : w.reset;
    for (size_t i = 0; i < p.pulse.size(); i++) {
        const int gap = p.gap[i];
        if (i + 1 == p.pulse.size()) { m.end(); break; }   // the closing silence is never a bit
        if (w.tol && near(gap, w.s, w.tol)) m.bit(0);
        else if (w.tol && near(gap, w.l, w.tol)) m.bit(1);
        else if (w.tol && w.sync && near(gap, w.sync, w.tol)) m.rows.addSync();
        else if (!w.tol && gap < (w.s + w.l) / 2) m.bit(0);
        else if (!w.tol && gap < limit) m.bit(1);
        else if (gap < w.reset) m.newRow();
        else m.end();
    }
}

void slicePwm(const Package& p, const Widths& w, Message& m) {
    if (!w.s || !w.l) return;
    enum { One, Zero, Sync, Spurious, Break };
    // without a tolerance: the nearest nominal width wins
    std::vector<std::pair<int, int>> classes = {{w.s, One}, {w.l, Zero}};
    if (w.sync) classes.emplace_back(w.sync, Sync);
    std::sort(classes.begin(), classes.end());
    for (size_t i = 0; i < p.pulse.size(); i++) {
        const int pulse = p.pulse[i], gap = p.gap[i];
        int kind;
        if (w.tol) {
            kind = near(pulse, w.s, w.tol) ? One : near(pulse, w.l, w.tol) ? Zero : w.sync && near(pulse, w.sync, w.tol) ? Sync
                 : pulse <= w.s - w.tol ? Spurious : Break;
        } else {
            size_t c = 0;
            while (c + 1 < classes.size() && pulse >= (classes[c].first + classes[c + 1].first) / 2) c++;
            kind = classes[c].second;
        }
        if (kind == One) m.bit(1);
        else if (kind == Zero) m.bit(0);
        else if (kind == Sync) m.rows.addSync();
        else if (kind == Break) m.newRow();
        if (i + 1 == p.pulse.size() || gap > w.reset) m.end();
        else if (w.gap && gap > w.gap) m.breakRow();
    }
}

void sliceManchester(const Package& p, const Widths& w, Message& m) {
    if (!w.s) return;
    auto bad = [&](int width) { return w.tol && (width < w.s - w.tol || width > 2 * w.s + w.tol); };
    bool start = true;
    int since = 0;                     // time since the last edge that gave a bit
    for (size_t i = 0; i < p.pulse.size(); i++) {
        const int pulse = p.pulse[i], gap = p.gap[i];
        if (start) {                   // the first rising edge of a row stands for a 0
            m.breakRow();
            m.bit(0);
            since = 0;
            start = false;
        }
        // the falling edge at the end of this pulse comes first
        const bool badPulse = bad(pulse);
        if (!badPulse) {
            since += pulse;
            if (2 * (int64_t)since > 3 * (int64_t)w.s) {
                m.bit(1);
                since = 0;
            }
        }
        if (i + 1 == p.pulse.size() || gap > w.reset) {
            m.end();
            start = true;
        } else if (badPulse || bad(gap)) {
            start = true;
        } else {                       // the rising edge after the gap
            since += gap;
            if (2 * (int64_t)since > 3 * (int64_t)w.s) {
                m.bit(0);
                since = 0;
            }
        }
    }
}

// pulses and gaps as one sequence; the closing silence of the package ends the message and is never read
std::vector<int> merged(const Package& p) {
    std::vector<int> out;
    for (size_t i = 0; i < p.pulse.size(); i++) {
        out.push_back(p.pulse[i]);
        out.push_back(p.gap[i]);
    }
    return out;
}

void sliceDmc(const Package& p, const Widths& w, Message& m) {
    if (!w.s || !w.l || !w.tol) return;
    const std::vector<int> seq = merged(p);
    auto ends = [&](size_t i) { return i + 1 >= seq.size() || seq[i] >= w.reset - w.tol; };
    for (size_t i = 0; i < seq.size(); i++) {
        if (ends(i)) m.end();
        else if (within(seq[i], w.s, w.tol)) {
            if (i + 1 < seq.size() && within(seq[i + 1], w.s, w.tol)) {
                m.bit(1);
                i++;
                if (i + 1 >= seq.size()) m.end();
            } else if (!ends(i + 1)) {
                m.breakRow();
            }
        } else if (within(seq[i], w.l, w.tol)) m.bit(0);
        else m.breakRow();
    }
}

void slicePiwm(const Package& p, const Widths& w, Message& m, bool raw) {
    if (!w.s || !w.l || !w.tol) return;
    const std::vector<int> seq = merged(p);
    for (size_t i = 0; i < seq.size(); i++) {
        const int width = seq[i];
        if (i + 1 == seq.size() || width > w.reset) {
            m.end();
        } else if (raw) {
            const int n = rounded((double)width / w.s);
            if (n >= 1 && within(width, n * w.s, w.tol) && n * w.s <= w.l + w.tol) m.bits(i % 2 == 0, n);
            else m.breakRow();
        } else if (within(width, w.s, w.tol)) m.bit(1);
        else if (within(width, w.l, w.tol)) m.bit(0);
        else m.breakRow();
    }
}

void sliceNrzs(const Package& p, const Widths& w, Message& m) {
    if (!w.s) return;
    for (size_t i = 0; i < p.pulse.size(); i++) {
        if (p.pulse[i] >= w.s) m.bits(1, p.pulse[i] / w.s);
        m.bit(0);
        if (i + 1 == p.pulse.size() || p.gap[i] >= w.reset) m.end();
    }
}

void sliceRzi(const Package& p, const Widths& w, Message& m) {
    if (!w.s || !w.l) return;
    bool first = true;
    for (size_t i = 0; i < p.pulse.size(); i++) {
        const int width = first ? p.pulse[i] : p.pulse[i] - (w.l - w.s);
        m.bits(1, rounded((double)width / w.l));
        first = i + 1 == p.pulse.size() || p.gap[i] > w.reset;
        if (first) m.end();
        else m.bit(0);
    }
}

// Oregon Scientific version 1: 12 preamble pairs, a long sync pair, then Manchester with the bit given by its first half
void sliceOsv1(const Package& p, const Widths& w, Message& m) {
    const int s = w.s;
    if (!s || p.pulse.size() < 13) return;
    for (size_t i = 0; i < 12; i++)
        if (p.pulse[i] <= s / 2 || p.gap[i] <= s / 2) return;
    if (2 * p.gap[11] <= 3 * s || p.pulse[12] < 3 * s || p.gap[12] < 3 * s) return;
    int halves = 0;
    auto add = [&](int width, int level) {
        for (int n = 2 * width > 3 * s ? 2 : 1; n > 0; n--)
            if (halves++ % 2 == 0) m.bit(level);
    };
    if (p.gap[12] > p.pulse[12]) add(s, 0);   // the first bit began inside the sync gap
    for (size_t i = 13; i < p.pulse.size(); i++) {
        add(p.pulse[i], 1);
        if (i + 1 == p.pulse.size() || p.gap[i] > w.reset) break;
        add(p.gap[i], 0);
    }
    m.end();
}
}

void slice(const Package& p, Coding coding, const Timing& timing, const std::function<void(BitRows&)>& deliver) {
    Widths w;
    if (!p.rate || p.pulse.size() != p.gap.size() || !toSamples(timing, p.rate, w)) return;
    Message m{deliver, {}};
    switch (coding) {
    case Coding::OokPcm:
    case Coding::FskPcm: slicePcm(p, w, m); break;
    case Coding::OokPpm: slicePpm(p, w, m); break;
    case Coding::OokPwm:
    case Coding::FskPwm: slicePwm(p, w, m); break;
    case Coding::OokMcZerobit:
    case Coding::FskMcZerobit: sliceManchester(p, w, m); break;
    case Coding::OokDmc: sliceDmc(p, w, m); break;
    case Coding::OokPiwmRaw: slicePiwm(p, w, m, true); break;
    case Coding::OokPiwmDc: slicePiwm(p, w, m, false); break;
    case Coding::OokNrzs: sliceNrzs(p, w, m); break;
    case Coding::OokMcOsv1: sliceOsv1(p, w, m); break;
    case Coding::OokRzi: sliceRzi(p, w, m); break;
    }
}

}  // namespace dect2::subghz
