#!/usr/bin/env bash
# temporary: channel estimate against the true channel on ITU channel 5 (drmbench/d7)
T=$1
for m in B C D; do for ch in 5; do
  DECT2_DRM_TRUTH_OUT=/tmp/truth.bin $T gen /tmp/d.cf32 --secs 20 --rate 48000 --mode $m --qam 64 --occ 3 --snr 40 --channel $ch > /tmp/g.txt 2>&1; echo "gen rc=$? $(tail -c 200 /tmp/g.txt) $(ls -l /tmp/truth.bin /tmp/d.cf32 | awk '{print $5}' | tr '\n' ' ')"
  echo "=== mode $m channel $ch"
  DECT2_DRM_TRUTH=/tmp/truth.bin DECT2_DRM_DIAG=1 $T rx /tmp/d.cf32 --rate 48000 --format cf32 --verbose > /tmp/o.txt 2> /tmp/e.txt; echo "rx rc=$?"; tail -n 3 /tmp/o.txt | cut -c1-300; wc -l /tmp/e.txt
  grep -E "audio frames|^state" /tmp/o.txt | tail -3
  grep -E "^TRUTH" /tmp/e.txt | tail -4
  grep -E "^DIAG" /tmp/e.txt | awk 'NR%8==1' | head -4
done; done
