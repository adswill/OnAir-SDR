#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
#
# Starts each given command-line program of a package with --version, then --help if that did not succeed. A program passes when one of
# them exits 0, or exits with a plain usage error (1 or 2) without a loader error: the point is that it loads and runs. A signal, a
# timeout, "command not found" (126, 127) or a loader message (dyld, "error while loading shared libraries") fails.
#   tools/release/cli_start_check.sh <program>...
set -u
fail=0
run() { perl -e 'alarm 60; exec @ARGV or exit 127' -- "$@" 2>&1 </dev/null | head -c 4000; return "${PIPESTATUS[0]}"; }
for p in "$@"; do
  ok=""
  for flag in --version --help; do
    out=$(run "$p" "$flag"); rc=$?
    if echo "$out" | grep -qiE 'dyld|error while loading shared libraries|cannot open shared object|Library not loaded|Symbol not found'; then ok=""; echo "FAILED: $p $flag: loader error: $(echo "$out" | head -3)"; rc=999; fi
    [ "$rc" -eq 0 ] && { ok="$flag exit 0"; break; }
    if [ "$rc" -eq 1 ] || [ "$rc" -eq 2 ]; then ok="$flag usage exit $rc"; fi
  done
  if [ -n "$ok" ]; then echo "OK: $p ($ok)"; else echo "FAILED: $p did not start (last exit $rc)"; fail=1; fi
done
exit $fail
