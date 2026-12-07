#!/usr/bin/env bash
# Rebuild build/src: the pinned official tree (or <rev>) with our topics applied.
# usage: scripts/apply.sh [upstream-rev]
. "$(dirname "$0")/common.sh"
rev="$(git -C "$UP" rev-parse --verify "${1:-HEAD}^{commit}")"
fresh_worktree "$rev"
echo "base     $(git -C "$UP" log -1 --format='%h %ad %s' --date=short "$rev" | cut -c1-90)"
apply_after "" || { conflict_help; exit 2; }
echo "ok: $WT"
