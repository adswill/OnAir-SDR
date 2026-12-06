#!/usr/bin/env bash
# DRM benchmark runner (docs/DRM-BENCH.md). Thin wrapper: the work is in tools/drm_bench.py (python3, standard library only).
#   tools/drm_bench.sh real   <drmtool> <recording-dir> <out.json>
#   tools/drm_bench.sh synth  <drmtool> <mode A-E> <out.json>
#   tools/drm_bench.sh report <out.json> <summary.md> new=<dir> [ref=<dir>]
exec python3 "$(dirname "$0")/drm_bench.py" "$@"
