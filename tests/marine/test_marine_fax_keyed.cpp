// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// #390: stations send the 300 Hz start tone and the 450 Hz stop tone keyed: the carrier switches between black (1500 Hz)
// and white (2300 Hz) at the tone rate, so the audio has no line at 450 Hz. The picture must still end on the stop tone.
#include "../data/marine/fax/fax_util.h"
using namespace faxt;

static void run(const char* name, Opts o, double minCorr) {
    o.keyedTones = true;
    const auto a = makeAudio(o);
    FaxDecoder d;
    d.configure(o.rate);
    feedAll(d, a, 4096);
    FaxImage im; uint64_t seq = 0;
    d.latestImage(im, seq);
    const FaxStatus st = d.status();
    const FaxImage ref = faxTestChart(faxImageWidth(o.ioc), o.lines, o.seed);
    const Quality q = compare(im, ref, 1);
    printf("%-26s height %d (want %d) state %d corr %.3f\n", name, im.height, o.lines + 1, st.state, q.meanCorr);
    printf("  lines %d phasing %d lpm %d toneHz %.1f snr %.1f black %.1f\n", st.lines, st.phasingLines, st.lpm, st.toneHz, st.snrDb, st.blackHz);
    FCHECK(im.height == o.lines + 1, "%s: height %d, want %d (the stop tone ends the picture)", name, im.height, o.lines + 1);
    FCHECK(st.state == 3, "%s: state %d, want stopped", name, st.state);
    FCHECK(q.ok && q.meanCorr > minCorr, "%s: row correlation %.3f", name, q.meanCorr);
}

int main() {
    { Opts o; o.lines = 100; run("keyed tones lpm120", o, 0.97); }
    { Opts o; o.lines = 100; o.mistuneHz = 40; run("keyed tones, tuned 40 Hz off", o, 0.95); }
    { Opts o; o.lines = 80; o.rate = 8000; o.snrDb = 20; run("keyed tones 8k, 20 dB SNR", o, 0.9); }
    if (fails) { printf("%d failures\n", fails); return 1; }
    printf("OK\n");
    return 0;
}
