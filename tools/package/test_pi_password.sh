#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
# Test the image launcher and a built server in a temporary state directory. No board or listeners needed.
set -eu
server=${1:?usage: test_pi_password.sh /path/to/onair-server}
here=$(dirname "$0")
state=$(mktemp -d)
trap 'rm -rf "$state"' EXIT
umask 077
pending="$state/app-password.pending"
config="$state/server.conf"
printf 'sample with spaces %s' "$$" > "$pending"

# Substitute the state directory and a server that records only its arguments.
sed -e 's|^STATE=.*|STATE=.|' -e 's|^exec /usr/bin/onair-server |printf "%s\\n" |' \
    "$here/../../packaging/pi-image/onair-image-start" > "$state/start"
(cd "$state" && sh ./start > args)
grep -qx -- '--consume-app-password' "$state/args"
if grep -Fq -f "$pending" "$state/args"; then exit 1; fi

consume() {
    "$server" --config "$config" --consume-app-password --mcp-stdio </dev/null >"$state/out" 2>"$state/err"
}
# A failed save leaves the pending file for a retry.
mkdir "$config"
if consume; then exit 1; fi
test -s "$pending"
rmdir "$config"
cp "$pending" "$state/expected"
consume
test ! -e "$pending"
grep -q '^app_password_hash=.' "$config"
if grep -Fq -f "$state/expected" "$config" "$state/out" "$state/err"; then exit 1; fi
(cd "$state" && sh ./start > args)
if grep -qx -- '--consume-app-password' "$state/args"; then exit 1; fi

# Refuse an oversized password instead of silently truncating it.
printf '%0129d' 0 > "$pending"
if consume; then exit 1; fi
test -s "$pending"

# onair-firstboot hands over only a password the server accepts: its password part, run on a temporary state directory.
sed -n '/^# password of the web page/,/^# the console shows/p' "$here/../../packaging/pi-image/onair-firstboot" > "$state/firstboot"
command -v sha256sum >/dev/null 2>&1 || sha256sum() { shasum -a 256; }
first() {
    rm -f "$state/password.applied" "$pending" "$state/onair-password.txt"
    (STATE=$state; BOOTDIR=$state; h=onair; p=8073; want=$1; log() { :; }; get() { printf "%s" "$want"; }; . "$state/firstboot")
}
first 'good password'
test "$(cat "$pending")" = 'good password'
for bad in short "$(printf 'tab\there tab')" "$(printf '%0129d' 0)"; do
    first "$bad"   # a password is made instead, so the page is never left without one
    test -s "$state/onair-password.txt"
    test "$(cat "$pending")" != "$bad"
done
