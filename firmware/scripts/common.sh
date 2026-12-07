# Shared by every script here. Source it; do not run it.
#
# Layout:
#   upstream/        official pollen-robotics/microduck, a submodule. Never edited. Its HEAD is the pin.
#   overlay/<topic>/ files we add, at the path they take in the official tree.
#   patches/<topic>.patch  our edits to official files.
#   patches/series   which topics are applied, in order.
#   build/src        a throwaway git worktree of upstream with the topics applied, one commit each.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
UP="$ROOT/upstream"
WT="${WT:-$ROOT/build/src}"
STATE="$WT.state"   # topic that stopped on a conflict
BASE="$WT.base"     # upstream commit the worktree was cut from

gitc() { git -C "$WT" -c user.name="microducker" -c user.email="364883066+microducker@users.noreply.github.com" "$@"; }

topics() { grep -v -E '^[[:space:]]*(#|$)' "$ROOT/patches/series"; }

fresh_worktree() { # <upstream commit>
  if [ ! -e "$UP/.git" ]; then
    echo "upstream/ is empty: run  git submodule update --init" >&2; exit 1
  fi
  git -C "$UP" worktree remove --force "$WT" 2>/dev/null || rm -rf "$WT"
  git -C "$UP" worktree prune
  mkdir -p "$(dirname "$WT")"
  git -C "$UP" worktree add -q --detach "$WT" "$1"
  echo "$1" > "$BASE"
  rm -f "$STATE"
}

# Apply one topic and commit it. Returns 2 with the worktree left mid-merge on a conflict.
apply_topic() { # <topic>
  local t="$1" ok=1
  if [ -d "$ROOT/overlay/$t" ]; then
    rsync -a "$ROOT/overlay/$t/" "$WT/"
    gitc add -A
  fi
  if [ -f "$ROOT/patches/$t.patch" ]; then
    gitc apply --3way --index "$ROOT/patches/$t.patch" >"$WT.log" 2>&1 || ok=0
  fi
  if [ "$ok" = 0 ]; then
    echo "$t" > "$STATE"
    echo "CONFLICT in topic '$t':" >&2
    gitc diff --name-only --diff-filter=U | sed 's/^/    /' >&2
    grep -E '^error:' "$WT.log" | sed 's/^/    /' >&2 || true
    return 2
  fi
  gitc commit -q -m "topic: $t"
  echo "applied  $t"
}

# Apply every topic listed after <topic> in the series (all of them when <topic> is empty).
apply_after() { # <topic-or-empty>
  local seen=0 t
  [ -z "$1" ] && seen=1
  for t in $(topics); do
    if [ "$seen" = 1 ]; then apply_topic "$t" || return $?; fi
    [ "$t" = "$1" ] && seen=1
  done
  return 0
}

conflict_help() {
  cat >&2 <<MSG

Resolve it in $WT :
  1. edit the files listed above (look for <<<<<<< markers), then  git -C build/src add <file>
  2. scripts/continue.sh        commits the topic and applies the rest
  3. scripts/accept.sh          moves the pin and rewrites overlay/ + patches/ against it
MSG
}
