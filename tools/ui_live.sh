#!/bin/bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
#
# The interface, live (macOS): save a .cpp file under app/ and the change appears in the running OnAir, without a restart
# (app/ui/hot_reload.h). A changed header, or a file the running program cannot take, builds the program and starts it again.
# The copy keeps its settings and data to itself: an installed OnAir is not touched.
#   tools/ui_live.sh [arguments for OnAir, e.g. --pick DVB --tab tv]      environment: BUILD (build-ui), JOBS (6)
set -u
cd "$(dirname "$0")/.." || exit 1
ROOT=$PWD
BUILD=${BUILD:-build-ui}
JOBS=${JOBS:-6}
if [ ! -f "$BUILD/build.ninja" ] || ! grep -q 'ONAIR_HOT_RELOAD:BOOL=ON' "$BUILD/CMakeCache.txt"; then
    cmake -S . -B "$BUILD" -G Ninja -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DCMAKE_CXX_FLAGS_RELEASE="-O2 -g0" -DONAIR_HOT_RELOAD=ON || exit 1
fi
export DECT2_DATA_DIR="$ROOT/$BUILD/live-data"
export DECT2_PREFS_SUITE="onair-ui-live"
export ONAIR_HOT_DIR="$ROOT/$BUILD/live-code"
mkdir -p "$DECT2_DATA_DIR" "$ONAIR_HOT_DIR"
app_pid=""
patch=0
stop_app() { if [ -n "$app_pid" ] && kill -0 "$app_pid" 2>/dev/null; then kill "$app_pid" 2>/dev/null; wait "$app_pid" 2>/dev/null; fi; app_pid=""; }
trap 'stop_app; exit 0' INT TERM
say() { echo "$(date +%H:%M:%S)  $*"; }
errors() { grep -E 'error:' "$BUILD/live.log" | head -10; }
full() {
    local t0=$SECONDS
    if ! nice ninja -C "$BUILD" -j"$JOBS" dect2 > "$BUILD/live.log" 2>&1; then say "does not compile (the running copy stays):"; errors; return 1; fi
    say "built in $((SECONDS - t0)) s, starting"
    stop_app
    find "$ONAIR_HOT_DIR" -name '*.dylib' -delete
    patch=0
    "$BUILD/dect2" "${ARGS[@]}" > "$BUILD/live-app.log" 2>&1 &
    app_pid=$!
    headers
}
PCH="$ROOT/$BUILD/live-code/live.pch"
flags() { local c; c=$(ninja -C "$BUILD" -t commands "$1" 2>/dev/null | grep -F -- "-o $1" | tail -1); c=${c#ccache }; echo "${c/ -O3 / -O0 }"; }
headers() {   # nearly all of the compile time is reading the shared headers: they are read once
    local obj=CMakeFiles/dect2.dir/app/ui/ui2_shell.cpp.o cmd
    cmd=$(flags "$obj")
    { echo '#include "app.h"'; echo '#include "ui/ui2_internal.h"'; echo '#include "imgui_internal.h"'; echo '#include <algorithm>'; echo '#include <cmath>'; echo '#include <functional>'; echo '#include <map>'; echo '#include <set>'; } > "$ONAIR_HOT_DIR/live.h"
    cmd=${cmd%% -o "$obj"*}   # the compiler and its flags
    (cd "$BUILD" && eval "$cmd -I'$ROOT/app' -x c++-header '$ONAIR_HOT_DIR/live.h' -o '$PCH.tmp'") > "$BUILD/live-pch.log" 2>&1 && mv "$PCH.tmp" "$PCH" && say "headers prepared"
}
swap() {   # one .cpp file into the running program
    local src=$1 obj cmd name t0 whole
    t0=$(perl -MTime::HiRes=time -e 'printf "%.2f", time')
    obj="CMakeFiles/dect2.dir/$src.o"
    cmd=$(flags "$obj")
    [ -n "$cmd" ] || return 1
    [ -f "$PCH" ] && cmd=${cmd/ -O0 / -O0 -include-pch \"$PCH\" }
    patch=$((patch + 1)); name=$(printf 'p%05d' $patch)
    whole=${cmd//"$obj"/live-code/$name.o}
    (cd "$BUILD" && eval "$whole") > "$BUILD/live.log" 2>&1 || { say "$src does not compile (the running copy stays):"; errors; return 0; }
    clang++ -dynamiclib -undefined dynamic_lookup -Wl,-interposable -Wl,-w "$ONAIR_HOT_DIR/$name.o" -o "$ONAIR_HOT_DIR/$name.tmp" >> "$BUILD/live.log" 2>&1 || return 1
    mv "$ONAIR_HOT_DIR/$name.tmp" "$ONAIR_HOT_DIR/$name.dylib"
    rm -f "$ONAIR_HOT_DIR/$name.o" "$ONAIR_HOT_DIR/$name.o.d"
    say "$src: in the running program after $(perl -MTime::HiRes=time -e "printf '%.1f', time - $t0") s"
}
ARGS=("$@")
touch "$BUILD/.live-stamp"
full
say "watching app/ (Ctrl-C ends it)"
while sleep 0.2; do
    changed=$(find app third_party/imgui core/include -type f \( -name '*.cpp' -o -name '*.h' -o -name '*.mm' -o -name '*.txt' \) -newer "$BUILD/.live-stamp")
    [ -n "$changed" ] || { [ -n "$app_pid" ] && ! kill -0 "$app_pid" 2>/dev/null && { say "OnAir was closed"; exit 0; }; continue; }
    touch "$BUILD/.live-stamp"
    if [ -n "$app_pid" ] && ! grep -qvE '^app/.*\.cpp$' <<< "$changed"; then
        ok=1
        while IFS= read -r f; do swap "$f" || ok=0; done <<< "$changed"
        [ $ok = 1 ] && continue
    fi
    full
done
