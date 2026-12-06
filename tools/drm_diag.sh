#!/usr/bin/env bash
# temporary: per-symbol receiver statistics on ITU channel 5 (drmbench/d7)
T=$1
for m in B C D; do for ch in 5 3; do
  $T gen /tmp/d.cf32 --secs 20 --rate 48000 --mode $m --qam 64 --occ 3 --snr 40 --channel $ch >/dev/null 2>&1
  echo "=== mode $m channel $ch"
  DECT2_DRM_DIAG=1 $T rx /tmp/d.cf32 --rate 48000 --format cf32 --verbose > /tmp/o.txt 2> /tmp/e.txt
  grep -E "audio frames|^state" /tmp/o.txt | tail -3
  awk 'NR%3==1' /tmp/e.txt | head -14
done; done
