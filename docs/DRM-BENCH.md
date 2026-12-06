# DRM benchmark

`drm-bench.yml` (GitHub Actions, manual) measures the DRM receiver so every DRM change has numbers:

- real recordings from the draft release `ci-drm-recordings` (CNR-1 xHE-AAC at 250 ksps, DRM+ mode E at 2 Msps): time to first FAC, SDC and
  audio, FAC/SDC/audio frames ok and bad, SNR, services, audio info, length and RMS of the decoded WAV;
- a synthetic matrix from `drmtool gen`: per mode A to E the lowest SNR with at least 99 % good audio frames on AWGN and ITU channels 3 and 5,
  and lock checks at CFO +-1 kHz and SRO +-100 ppm.

Run: `gh workflow run drm-bench.yml -R adswill/OnAir-SDR --ref <branch> [-f ref=<branch or tag>]`. With `ref` both builds are measured and the
table shows the difference. Output: the step summary table and the artifact `drm-bench.json`. The runner is `tools/drm_bench.sh`
(`real`, `synth`, `report`; python3 standard library only), the program is `drmtool` (existing CMake target, `tools/drmtool.cpp`).
The draft release is read with the workflow token, or the secret `BENCH_RELEASE_TOKEN` when set. xHE-AAC needs `libfdk-aac` at run time
(installed in the job).
