Standalone experiment, not part of the normal build. From the repo root:

    nice -n 10 clang++ -std=c++17 -O3 -ffast-math -Icore/include tests/kaal_sweep_exp/sweep_exp.cpp core/src/kaal/kaal_sweepid.cpp -o /tmp/sweep_exp && /tmp/sweep_exp [q]

`q` = quick (fewer trials). Prints one table (BER for 1/2/3 overlaid sweeps, AWGN and moderate fading) and sync detection vs SNR.
