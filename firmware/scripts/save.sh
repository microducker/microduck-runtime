#!/usr/bin/env bash
# Rewrite overlay/ and patches/ from the commits in build/src.
#
# build/src is where our changes are edited. Each topic is the run of commits whose subject is
# "topic: <name>"; commit further work under the same subject (or amend) and run this.
. "$(dirname "$0")/common.sh"
[ -f "$STATE" ] && { echo "a conflict is still open; run scripts/continue.sh first" >&2; exit 1; }
base="$(cat "$BASE")"
series="$(mktemp)"; sed -n '/^#/p' "$ROOT/patches/series" > "$series"
prev="$base"; cur=""; first=""; done_topics=" "

flush() { # <topic> <first-parent> <last>
  local t="$1" from="$2" to="$3" f mode
  rm -rf "$ROOT/overlay/$t" "$ROOT/patches/$t.patch"
  while IFS= read -r f; do
    [ -z "$f" ] && continue
    mkdir -p "$ROOT/overlay/$t/$(dirname "$f")"
    gitc show "$to:$f" > "$ROOT/overlay/$t/$f"
    mode="$(gitc ls-tree "$to" -- "$f" | cut -c1-6)"
    [ "$mode" = 100755 ] && chmod +x "$ROOT/overlay/$t/$f"
  done < <(gitc diff --no-renames --diff-filter=A --name-only "$from" "$to")
  gitc diff --no-renames --binary --full-index --diff-filter=MD "$from" "$to" > "$ROOT/patches/$t.patch"
  [ -s "$ROOT/patches/$t.patch" ] || rm -f "$ROOT/patches/$t.patch"
  echo "$t" >> "$series"
  echo "saved    $t"
}

for c in $(gitc rev-list --reverse "$base..HEAD"); do
  subject="$(gitc log -1 --format=%s "$c")"
  case "$subject" in
    "topic: "*) t="${subject#topic: }" ;;
    *) echo "commit $(gitc rev-parse --short "$c") has no 'topic: <name>' subject: $subject" >&2; exit 1 ;;
  esac
  if [ "$t" != "$cur" ]; then
    [ -n "$cur" ] && flush "$cur" "$first" "$prev"
    case "$done_topics" in *" $t "*) echo "topic '$t' appears twice, not adjacent; squash or reorder" >&2; exit 1 ;; esac
    done_topics="$done_topics$t "
    cur="$t"; first="$prev"
  fi
  prev="$c"
done
[ -n "$cur" ] && flush "$cur" "$first" "$prev"
mv "$series" "$ROOT/patches/series"
