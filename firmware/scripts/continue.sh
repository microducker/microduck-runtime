#!/usr/bin/env bash
# After resolving a conflict in build/src: commit that topic, then apply the remaining ones.
. "$(dirname "$0")/common.sh"
[ -f "$STATE" ] || { echo "nothing to continue" >&2; exit 1; }
t="$(cat "$STATE")"
if [ -n "$(gitc diff --name-only --diff-filter=U)" ]; then
  echo "still unmerged (git add them once resolved):" >&2
  gitc diff --name-only --diff-filter=U | sed 's/^/    /' >&2; exit 1
fi
gitc add -A
if gitc grep --cached -l -E '^(<<<<<<<|>>>>>>>) ' >/dev/null 2>&1; then
  echo "conflict markers are still in:" >&2
  gitc grep --cached -l -E '^(<<<<<<<|>>>>>>>) ' | sed 's/^/    /' >&2; exit 1
fi
gitc commit -q -m "topic: $t"
rm -f "$STATE"
echo "applied  $t (resolved)"
apply_after "$t" || { conflict_help; exit 2; }
echo "ok: all topics applied. Build it (scripts/build.sh), then scripts/accept.sh"
