#!/usr/bin/env bash
# Build what is in build/src.
#   scripts/build.sh test    host: unit tests of the crates we touch + type-check robotd  (default)
#   scripts/build.sh board   aarch64 release binaries for the robot (needs zig + cargo-zigbuild)
. "$(dirname "$0")/common.sh"
[ -d "$WT" ] || "$ROOT/scripts/apply.sh"
[ -f "$STATE" ] && { echo "a conflict is still open in build/src" >&2; exit 1; }
for d in "$HOME/.cargo/bin" /opt/homebrew/opt/rustup/bin; do [ -x "$d/cargo" ] && PATH="$d:$PATH"; done
command -v cargo >/dev/null || { echo "cargo not found: install Rust (https://rustup.rs) first" >&2; exit 3; }
export CARGO_TARGET_DIR="$ROOT/build/target"   # survives build/src being recreated
cd "$WT"
case "${1:-test}" in
  test)
    cargo test -p duck-control -p robotd-params
    cargo check -p robotd -p robotctl
    ;;
  board)
    cargo board -p robotd -p robotctl
    # padd, the gamepad client (official pads; the CodexPad S10 through package/s10-pad.py)
    eval "$("$ROOT/scripts/udev-sysroot.sh")"
    cargo board -p padd
    cargo board -p duck-control --example feetech-bench --example feetech-measure --example feetech-regs
    echo "binaries: $CARGO_TARGET_DIR/aarch64-unknown-linux-gnu/release/  (bench tool under examples/)"
    ;;
  *) echo "usage: $0 [test|board]" >&2; exit 1 ;;
esac
