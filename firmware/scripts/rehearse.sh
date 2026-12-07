#!/bin/sh
# Offline rehearsal: the real robotd (built from build/src) driving the HD1910 training plant in
# MuJoCo, our policy set loaded the way the robot loads it. See docs/仿真预演.md.
#
#   scripts/rehearse.sh                      # build, baseline, configs A B C D, all tests
#   scripts/rehearse.sh quick                # 4 tests (stand, fwd_0.15, turnL_0.5, sit_stand)
#   CONFIGS="A C" scripts/rehearse.sh stand fwd_0.30
#   RUN=myrun scripts/rehearse.sh ...        # results in build/rehearse/myrun (default: date-time)
#   NO_BASELINE=1 / NO_BUILD=1               # skip those steps
#   VIN=8.0                                  # plant battery voltage (default 7.7)
#   CONFIGS="C M"                            # A B C D E M are defined in scripts/rehearse_run.py
#   POLICY_SET=openmd-v2                     # policies/<set>/manifest.json + <train>/exports/<dir>
#                                            # (default hd1910-m835 with exports/m835)
#
# Needs: the training project next door (REHEARSE_TRAIN, default ../microduck-training) with its
# .venv already synced (`uv sync` there; nothing is installed or changed by this script), and rustup.
set -eu

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
TRAIN="${REHEARSE_TRAIN:-$(cd "$ROOT/../.." && pwd)/microduck-training}"
PY="$TRAIN/.venv/bin/python"
REH="$ROOT/build/rehearse"
RUN="${RUN:-$(date +%Y%m%d-%H%M%S)}"
OUT="$REH/$RUN"
PORT="${PORT:-7811}"
VIN="${VIN:-7.7}"   # the plant's battery voltage (training range 7.4-8.0)
CONFIGS="${CONFIGS:-A B C D}"
POLICY_SET="${POLICY_SET:-hd1910-m835}"
case "$POLICY_SET" in hd1910-m835) EXPORTS="${EXPORTS:-$TRAIN/exports/m835}" ;; *) EXPORTS="${EXPORTS:-$TRAIN/exports/$POLICY_SET}" ;; esac
export REHEARSE_TRAIN="$TRAIN" REHEARSE_MANIFEST="$ROOT/policies/$POLICY_SET/manifest.json"
export PATH="/opt/homebrew/opt/rustup/bin:$PATH"
export CARGO_TARGET_DIR="$ROOT/build/target-rehearse"

say() { printf '\033[36m==\033[0m %s\n' "$*"; }
die() { printf 'error: %s\n' "$*" >&2; exit 1; }

[ -x "$PY" ] || die "no $PY — run \`uv sync\` in $TRAIN first"
[ -d "$ROOT/build/src/robotd" ] || die "no build/src — run scripts/apply.sh first"
ORT="$(find "$TRAIN"/.venv/lib/python*/site-packages/onnxruntime/capi -name 'libonnxruntime*.dylib' -o -name 'libonnxruntime.so*' 2>/dev/null | head -1)"
[ -n "$ORT" ] || die "no libonnxruntime in $TRAIN/.venv"

if [ -z "${NO_BUILD:-}" ]; then
    say "building robotd + robotctl (release) from build/src into build/target-rehearse"
    (cd "$ROOT/build/src" && cargo build --release --quiet -p robotd -p robotctl)
fi

# The policy set, copied (not linked) so a run records exactly what it loaded.
# Per run, so two sets never mix.
POL="$OUT/policies"
mkdir -p "$POL"
cp "$EXPORTS"/*.onnx "$EXPORTS"/SOURCES.txt "$POL/"
shasum -a 256 "$POL"/*.onnx > "$OUT/policies.sha256"
echo "$POLICY_SET $EXPORTS" > "$OUT/policy_set.txt"

TESTS="$*"
[ "$TESTS" = "quick" ] && TESTS="stand fwd_0.15 turnL_0.5 sit_stand"

if [ -z "${NO_BASELINE:-}" ]; then
    say "training-env baseline (in-process, no robotd)"
    # shellcheck disable=SC2086
    "$PY" "$ROOT/scripts/rehearse_baseline.py" --vin "$VIN" --policies "$POL" --out "$OUT/baseline" --save-records $TESTS 2>&1 \
        | grep -E '^\[baseline|^== ' | tee "$OUT/baseline.log"
fi

# One plant process for every config: reset between tests, never restarted.
"$PY" "$ROOT/scripts/rehearse_sim.py" --port "$PORT" --vin "$VIN" > "$OUT/body.log" 2>&1 &
BODY=$!
trap 'kill $BODY 2>/dev/null || true' EXIT INT TERM
i=0
until grep -q "rehearse body" "$OUT/body.log" 2>/dev/null; do
    i=$((i + 1)); [ $i -lt 120 ] || die "plant did not come up; see $OUT/body.log"
    kill -0 $BODY 2>/dev/null || die "plant exited; see $OUT/body.log"
    sleep 1
done
grep '^== ' "$OUT/body.log" > "$OUT/plant.txt" || true

for c in $CONFIGS; do
    say "config $c"
    # shellcheck disable=SC2086
    "$PY" "$ROOT/scripts/rehearse_run.py" --config "$c" --port "$PORT" --vin "$VIN" --ort "$ORT" --policies "$POL" --out "$OUT/$c" $TESTS \
        | tee "$OUT/$c.log"
done

"$PY" "$ROOT/scripts/rehearse_report.py" "$OUT"
say "results: $OUT/summary.md"
