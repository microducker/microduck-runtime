#!/bin/sh
# Start and stop robotd's per-tick recording (docs/实机测量.md in the source repo).
#
#   sudo ./duck-record.sh start NAME     # ticks go to /var/lib/robot/measure/NAME.jsonl
#   sudo ./duck-record.sh stop
#   ./duck-record.sh status
#   ./duck-record.sh header NAME         # the settings robotd was running with, pretty-printed
#   sudo ./duck-record.sh run NAME SECONDS   # start, wait, stop
#
# robotd watches the file /var/lib/robot/measure/current: while it names a recording, every
# control tick is appended to NAME.jsonl. Nothing is restarted and the robot is not touched.
# NAME is letters, digits, '-', '_' and '.', e.g. 1-stand-30s or 4-walk-0.3-run1.
set -eu
DIR="${ROBOTD_MEASURE_DIR:-/var/lib/robot/measure}"

die() { echo "error: $*" >&2; exit 1; }
name_ok() { case "$1" in ""|.*|*[!A-Za-z0-9._-]*) die "NAME must be letters, digits, '-', '_' or '.', got: '$1'" ;; esac; }

start() {
    name_ok "$1"
    mkdir -p "$DIR" || die "cannot create $DIR (run with sudo)"
    [ ! -e "$DIR/$1.jsonl" ] || die "$DIR/$1.jsonl already exists: pick another name"
    printf '%s\n' "$1" > "$DIR/.current.tmp" && mv "$DIR/.current.tmp" "$DIR/current"
    # robotd polls ten times a second; the file appearing is the confirmation.
    i=0
    while [ ! -s "$DIR/$1.jsonl" ]; do
        i=$((i + 1))
        [ "$i" -le 30 ] || { rm -f "$DIR/current"; die "robotd did not start recording within 3 s. Is it running (systemctl status robotd), and is it this package's build?"; }
        sleep 0.1
    done
    echo "recording to $DIR/$1.jsonl"
}

stop() {
    [ -e "$DIR/current" ] || { echo "not recording"; return 0; }
    name="$(head -1 "$DIR/current")"
    rm -f "$DIR/current"
    sleep 0.5
    lines="$(wc -l < "$DIR/$name.jsonl" 2>/dev/null || echo 0)"
    echo "stopped: $DIR/$name.jsonl, $((lines - 1)) ticks"
}

case "${1:-}" in
    start) [ $# -eq 2 ] || die "usage: $0 start NAME"; start "$2" ;;
    stop) stop ;;
    status)
        if [ -e "$DIR/current" ]; then echo "recording: $(head -1 "$DIR/current")"; else echo "not recording"; fi
        ls -l "$DIR"/*.jsonl 2>/dev/null || true ;;
    header)
        [ $# -eq 2 ] || die "usage: $0 header NAME"
        [ -r "$DIR/$2.jsonl" ] || die "no $DIR/$2.jsonl"
        if command -v python3 >/dev/null 2>&1; then head -1 "$DIR/$2.jsonl" | python3 -m json.tool
        else head -1 "$DIR/$2.jsonl"; fi ;;
    run)
        [ $# -eq 3 ] || die "usage: $0 run NAME SECONDS"
        start "$2"; sleep "$3"; stop ;;
    *) sed -n '2,9p' "$0" | sed 's/^# \{0,1\}//'; exit 2 ;;
esac
