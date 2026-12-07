#!/usr/bin/env bash
# Make build/src the new truth: pin upstream/ to the commit it was cut from, and rewrite
# overlay/ + patches/ so they apply to that commit without a merge.
. "$(dirname "$0")/common.sh"
"$ROOT/scripts/save.sh"
base="$(cat "$BASE")"
git -C "$UP" checkout -q --detach "$base"
git -C "$ROOT" add upstream overlay patches
echo "pinned   upstream @ $(git -C "$UP" log -1 --format='%h %ad' --date=short)"
echo "review with  git status / git diff --cached , then commit."
