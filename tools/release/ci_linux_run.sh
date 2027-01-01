#!/bin/bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

# Compile once (5.4, docs/CI-FAST.md): which ci.yml release-check run built this commit's Linux packages? release.yml then packages those
# instead of compiling again. Prints one line for $GITHUB_OUTPUT:  run=<id>  (take that run's packages)  or  run=  (compile here).
# A run counts only when it ran on <sha> and still has all four artifacts of release-linux.yml for <version>: linux-x86_64, linux-arm64,
# symbols_v<version>_linux-x86_64 and symbols_v<version>_linux-arm64. Both runs build with release-linux.yml from the same commit, so the
# compiler, the flags and the dependencies are the same; the version is checked through the symbols artifact's name.
#
#   tools/release/ci_linux_run.sh <owner/repo> <sha> <version> [<run id> | none | ""] [<src ref>]
set -euo pipefail
REPO=${1:?usage}; SHA=${2:?usage}; VER=${3:?usage}; WANT=${4:-}; SRC=${5:-}
TITLE="CI full long (release check)"   # ci.yml run-name for workflow_dispatch with scope=full long=true (tools/release/ci_full_state.sh)
compile() { echo "::warning::Linux packages are COMPILED in this run, not taken from CI: $1" >&2; echo "run="; exit 0; }

[ "${GITHUB_EVENT_NAME:-}" != schedule ] || compile "the nightly run builds the newest integration branch and saves the warm cache"
[ -z "$SRC" ] || compile "this run builds $SRC, not its own commit"
[ "$WANT" != none ] || compile "ci_run=none"

if [ -n "$WANT" ]; then
  case $WANT in *[!0-9]*) compile "ci_run '$WANT' is not a run id";; esac
  IDS=$WANT
else
  IDS=$(gh run list --repo "$REPO" --workflow ci.yml --commit "$SHA" --limit 50 --json databaseId,displayTitle \
        --jq ".[]|select(.displayTitle==\"$TITLE\")|.databaseId")
fi
[ -n "$IDS" ] || compile "no '$TITLE' run on $SHA"

# The check and the release packages are usually started together: a check still at work is waited for, one small job in place of ten that
# compile the same programs again beside it. Given up when its package jobs failed, or after ONAIR_CI_WAIT_MIN minutes.
working() { # run id: true while its Linux packages can still come
  [ "$(gh api "repos/$REPO/actions/runs/$1" --jq .status)" != completed ] || return 1
  ! gh api --paginate "repos/$REPO/actions/runs/$1/jobs?per_page=100" --jq '.jobs[]|select(.name|startswith("release-linux / "))|.conclusion // "-"' | grep -qE 'failure|cancelled|timed_out'
}
END=$((SECONDS + ${ONAIR_CI_WAIT_MIN:-60} * 60))
while :; do
left=""
for id in $IDS; do
  head=$(gh api "repos/$REPO/actions/runs/$id" --jq .head_sha)
  if [ "$head" != "$SHA" ]; then echo "run $id: built $head, not $SHA" >&2; continue; fi
  have=$(gh api --paginate "repos/$REPO/actions/runs/$id/artifacts?per_page=100" --jq '.artifacts[]|select(.expired|not)|.name')
  miss=""
  for a in linux-x86_64 linux-arm64 "symbols_v${VER}_linux-x86_64" "symbols_v${VER}_linux-arm64"; do
    grep -qxF "$a" <<<"$have" || miss="$miss $a"
  done
  if [ -z "$miss" ]; then echo "Linux packages of CI run $id ($SHA, version $VER) are taken: nothing is compiled" >&2; echo "run=$id"; exit 0; fi
  echo "run $id: missing artifacts:$miss" >&2
  if working "$id"; then left="$left $id"; fi
done
[ -n "$left" ] && [ $SECONDS -lt $END ] || break
echo "waiting for the Linux packages of:$left" >&2
sleep "${ONAIR_CI_WAIT_STEP:-60}"
done
compile "no '$TITLE' run on $SHA has the Linux packages of version $VER (runs checked: $(echo $IDS))"
