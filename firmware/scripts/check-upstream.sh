#!/usr/bin/env bash
# Is official ahead of the pin, and do our topics still apply to it? Changes nothing we keep:
# the trial runs in build/probe. Exit 0 = up to date or applies cleanly, 2 = conflicts.
# usage: scripts/check-upstream.sh [rev]      (default origin/main)
. "$(dirname "$0")/common.sh"
git -C "$UP" fetch -q origin
target="$(git -C "$UP" rev-parse --verify "${1:-origin/main}^{commit}")"
pin="$(git -C "$UP" rev-parse HEAD)"
n="$(git -C "$UP" rev-list --count "$pin..$target")"
echo "pin      $(git -C "$UP" log -1 --format='%h %ad' --date=short "$pin")"
echo "official $(git -C "$UP" log -1 --format='%h %ad' --date=short "$target")   ($n new commits)"
[ "$n" = 0 ] && { echo "up to date"; exit 0; }
ours="$( { for t in $(topics); do [ -f "$ROOT/patches/$t.patch" ] && grep -E '^diff --git ' "$ROOT/patches/$t.patch" | sed -E 's|^diff --git a/(.*) b/.*$|\1|'; done; } | sort -u)"
touched="$(git -C "$UP" diff --name-only "$pin" "$target" | sort -u | comm -12 - <(echo "$ours"))"
if [ -n "$touched" ]; then echo "official changed files we patch:"; echo "$touched" | sed 's/^/    /'; fi
WT="$ROOT/build/probe"; STATE="$WT.state"; BASE="$WT.base"
fresh_worktree "$target"
rc=0; apply_after "" || rc=$?
git -C "$UP" worktree remove --force "$WT" 2>/dev/null || true
rm -f "$WT.state" "$WT.base" "$WT.log"
if [ "$rc" = 0 ]; then echo "result   applies cleanly -> scripts/bump.sh"; else echo "result   CONFLICTS -> scripts/bump.sh and resolve"; exit 2; fi
