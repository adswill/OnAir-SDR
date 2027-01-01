#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# What the window costs while it sits there: processor time, memory and frame rate of the running program, idle and receiving the test
# signal, for one or more builds one after the other (.github/workflows/ui-shots.yml, job "Power"). OpenGL is drawn in software there, so
# the processor time holds the work a graphics card would do: the columns "drawing" (Mesa's llvmpipe threads) and "program" (all the others)
# keep the two apart, and the busiest threads of each state follow the table.
#   tools/ui_power.sh <label>=<program> [<label>=<program>...]
# Needs an X display (xvfb-run). Prints a Markdown table. PROFILE=1 (Linux perf): the busiest functions of each state too.
set -u
SETTLE=${SETTLE:-25}; SPAN=${SPAN:-30}
STATES=(
  "idle|"
  "FM|--pick FM --autostart"
  "DRM|--pick DRM --autostart"
  "DVB-T2|--pick DVB --autostart"
  "ADS-B|--pick ADS-B --autostart"
  "FT8|--pick FT8 --autostart"
)
ticks() { awk '{print $14 + $15}' "/proc/$1/stat" 2>/dev/null || echo 0; }
kb() { awk -v k="$2:" '$1 == k {print $2}' "/proc/$1/status" 2>/dev/null; }
HZ=$(getconf CLK_TCK)
busy=$(mktemp)
# ticks of every thread of a process: "<tid> <ticks> <name>"
threads() { for f in /proc/"$1"/task/*/stat; do sed -E 's/^([0-9]+) \((.*)\) (.*)$/\1\t\2\t\3/' "$f" 2>/dev/null; done | awk -F'\t' '{split($3, s, " "); print $1, s[12] + s[13], $2}' | LC_ALL=C sort -k1,1; }
echo "| state | build | processor % | program % | drawing % | memory MB | peak MB | threads | frames |"
echo "| --- | --- | --- | --- | --- | --- | --- | --- | --- |"
for st in "${STATES[@]}"; do
  name=${st%%|*}; args=${st#*|}
  for b in "$@"; do
    label=${b%%=*}; bin=${b#*=}
    home=$(mktemp -d); mkdir -p "$home/.config/onair"; echo "lowPowerDraw=2" > "$home/.config/onair/settings.conf"
    # shellcheck disable=SC2086
    HOME=$home XDG_CONFIG_HOME=$home/.config XDG_DATA_HOME=$home/.local/share LIBGL_ALWAYS_SOFTWARE=1 DECT2_PERF=1 DECT2_WINSIZE=1600x1000 \
      "$bin" --mute --no-first-run $args > "$home/out.log" 2>&1 &
    pid=$!
    sleep "$SETTLE"
    if ! kill -0 $pid 2>/dev/null; then echo "| $name | $label | stopped | | | | | | |"; tail -5 "$home/out.log" >&2; rm -rf "$home"; continue; fi
    if [ -n "${PROFILE:-}" ]; then perf record -F 499 -g -o "$home/perf.data" -p $pid -- sleep 12 > /dev/null 2>&1   # before the figures: recording costs time too
      perf record -F 249 --call-graph dwarf,16384 -o "$home/ui.data" -t $pid -- sleep 8 > /dev/null 2>&1; fi   # the window's thread, with its callers
    threads $pid > "$home/a"; t0=$(ticks $pid); sleep "$SPAN"; t1=$(ticks $pid); threads $pid > "$home/b"
    # shellcheck disable=SC2016
    LC_ALL=C join -j 1 "$home/a" "$home/b" -o 1.2,2.2,2.3,2.4,2.5 | awk -v k="$HZ" -v s="$SPAN" '{p = ($2 - $1) * 100 / k / s; $1 = $2 = ""; sub(/^ +/, ""); sub(/ +$/, ""); if (p >= 0.5) printf "%.1f\t%s\n", p, $0}' | sort -rn > "$home/t"
    draw=$(awk -F'\t' '$2 ~ /llvmpipe/ {n += $1} END {printf "%d", n}' "$home/t")
    { echo; echo "$name, $label:"; head -12 "$home/t" | awk -F'\t' '{printf "  %5.1f %%  %s\n", $1, $2}'; grep -a '^painted:' "$home/out.log" | tail -1; } >> "$busy"
    if [ -s "$home/perf.data" ]; then   # which functions, per thread, without the software drawing
      { echo; echo "$name, $label: functions (share of all samples)"; perf report -i "$home/perf.data" --stdio --no-children -g none --percent-limit 0.4 --sort comm,symbol 2>/dev/null | grep -v '^#' | grep -v '^$' | grep -v llvmpipe | head -70 | cut -c1-170; } >> "$busy"
      # each thread by itself (100 % = that thread): what the window, the receiver, the input path and the spectrum spend their time on
      for c in $(awk -F'\t' '$2 !~ /llvmpipe|onair-src/ && $1 >= 1 {print $2}' "$home/t" | sort -u); do
        { echo; echo "$name, $label: inside $c"; perf report -i "$home/perf.data" --stdio --no-children -g none --comm "$c" --percentage relative --percent-limit 0.8 --sort dso,symbol 2>/dev/null | grep -v '^#' | grep -v '^$' | head -40 | cut -c1-170; } >> "$busy"
      done
    fi
    if [ -s "$home/ui.data" ]; then   # which part of the window: each function with everything it calls (100 % = the window's thread)
      { echo; echo "$name, $label: the window's thread, with callees"; timeout 240 perf report -i "$home/ui.data" --stdio --children -g none --percent-limit 1.2 --sort symbol 2>/dev/null | grep -v '^#' | grep -v '^$' | grep '\[\.\]' | grep -v ' 0x0000' | head -110 | cut -c1-150; } >> "$busy"
    fi
    if [ -n "${PROFILE:-}" ]; then   # where the memory is: the program file, the libraries, the heaps (one line each, largest first)
      { echo; echo "$name, $label: memory in MB (resident)"; awk '/^[0-9a-f]+-[0-9a-f]+ / {n = $6 == "" ? "(anonymous)" : $6; sub(/.*\//, "", n); k = n " " $2} /^Rss:/ {r[k] += $2; t += $2} END {printf "%8.1f total\n", t / 1024; for (k in r) if (r[k] >= 1500) printf "%8.1f %s\n", r[k] / 1024, k}' "/proc/$pid/smaps" 2>/dev/null | sort -rn | head -16; } >> "$busy"
    fi
    frames=$(grep -a '^perf:' "$home/out.log" | tail -1 | sed -E 's/^perf: ([^;]*), process.*/\1/')
    echo "| $name | $label | $(( (t1 - t0) * 100 / HZ / SPAN )) | $(( (t1 - t0) * 100 / HZ / SPAN - draw )) | $draw | $(( $(kb $pid VmRSS) / 1024 )) | $(( $(kb $pid VmHWM) / 1024 )) | $(kb $pid Threads) | $frames |"
    kill $pid 2>/dev/null
    for _ in $(seq 20); do kill -0 $pid 2>/dev/null || break; sleep 0.5; done
    kill -9 $pid 2>/dev/null; wait $pid 2>/dev/null
    rm -rf "$home"
  done
done
echo; echo "Busiest threads:"; echo '```'; cat "$busy"; echo '```'; rm -f "$busy"
