#!/usr/bin/env bash
# Move to a newer official commit: apply our topics on it, test, and re-pin.
# usage: scripts/bump.sh [rev]      (default origin/main)
. "$(dirname "$0")/common.sh"
git -C "$UP" fetch -q origin
target="$(git -C "$UP" rev-parse --verify "${1:-origin/main}^{commit}")"
"$ROOT/scripts/apply.sh" "$target"
"$ROOT/scripts/build.sh" test
"$ROOT/scripts/accept.sh"
