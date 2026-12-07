#!/usr/bin/env bash
# Package the aarch64 build and the HD1910 policy set for the robot (FeeTech HD1910 MicroDuck).
#
#   scripts/package.sh [POLICY_DIR]
#
# Takes the binaries `scripts/build.sh board` left in build/target/aarch64-unknown-linux-gnu/release/,
# the unit files from the source tree they were built from (build/src), and the policy set: the
# .onnx files from the training project's export directory plus our manifest for them. Writes
#   build/dist/microduck-runtime-<version>-<policy set>.tar.gz
# to copy to the robot, unpack, and run `sudo ./install-on-robot.sh --port <servo port>`.
#
# robotd and robotctl are required. padd (the gamepad) is included when it has been built; it is not
# in `build.sh board` yet because it links libudev and needs a target sysroot (docs/板端部署.md).
# Nothing official is packaged that this robot must not run: no updaterd, no XL330 policies, no models.
# duck-drive.py (driving without a gamepad, docs/策略与上机配置.md §4) rides along in the package root.
#
# The policy set (docs/策略与上机配置.md §2): every file the manifest lists must be in POLICY_DIR
# with exactly the SHA-256 the manifest records, or this stops — a manifest describing other
# weights is a mislabelled set. The .onnx files are copied into the package, never into this repo.
#
#   POLICY_DIR / $POLICIES  the exported .onnx files      (default: ../microduck-training/exports/m835)
#   POLICY_MANIFEST=<file>  the set's manifest.json        (default: policies/hd1910-m835/manifest.json)
#   SRC=<tree>     source tree the binaries were built from   (default: build/src)
#   BIN=<dir>      where the aarch64 binaries are             (default: build/target/aarch64-unknown-linux-gnu/release)
#   OUT=<dir>      where the tarball goes                     (default: build/dist)
. "$(dirname "$0")/common.sh"

MARK="microduck-runtime"
SRC="${SRC:-$WT}"
BIN="${BIN:-$ROOT/build/target/aarch64-unknown-linux-gnu/release}"
OUT="${OUT:-$ROOT/build/dist}"
PKG="$ROOT/package"
POLICY_DIR="${1:-${POLICIES:-$ROOT/../../microduck-training/exports/m835}}"
POLICY_MANIFEST="${POLICY_MANIFEST:-$ROOT/policies/hd1910-m835/manifest.json}"

die()  { echo "error: $*" >&2; exit 1; }
warn() { echo "warning: $*" >&2; }

sha256() { if command -v sha256sum >/dev/null; then sha256sum "$@"; else shasum -a 256 "$@"; fi; }
mtime()  { stat -c %Y "$1" 2>/dev/null || stat -f %m "$1"; }

[ -d "$SRC" ] || die "no source tree at $SRC: run scripts/apply.sh (and scripts/build.sh board) first"
for f in robotd/systemd/robotd.service updater/systemd/sysusers.d/robot.conf deploy/feetech-calibration.toml; do
    [ -f "$SRC/$f" ] || die "$SRC/$f missing: is $SRC an applied tree with the feetech-bus topic?"
done

bins="robotd robotctl"
for b in $bins; do
    [ -f "$BIN/$b" ] || die "$BIN/$b missing: run scripts/build.sh board"
done
if [ -f "$BIN/padd" ]; then
    bins="$bins padd"
else
    warn "no padd in $BIN: the package will have no gamepad daemon"
fi

for b in $bins; do
    desc="$(file -b "$BIN/$b")"
    case "$desc" in
        *ELF*64-bit*aarch64*) ;;
        *) die "$BIN/$b is not an aarch64 ELF: $desc" ;;
    esac
done

# The binaries should be newer than the tree's last commit; otherwise they were built from something else.
# Then the version below names a source commit the binaries were not built from, so it says ".stale".
head_time="$(git -C "$SRC" log -1 --format=%ct)"
stale=""
for b in $bins; do
    [ "$(mtime "$BIN/$b")" -ge "$head_time" ] || { stale=".stale"; warn "$BIN/$b is older than $SRC's last commit: rebuild with scripts/build.sh board"; }
done
dirty=""
[ -z "$(git -C "$SRC" status --porcelain --untracked-files=no)" ] || { dirty=".dirty"; warn "$SRC has uncommitted changes"; }

# ---------------------------------------------------------------- the policy set, checked before anything is staged

[ -d "$POLICY_DIR" ] || die "no policy directory at $POLICY_DIR (pass one: scripts/package.sh <dir>, or POLICIES=<dir>)"
POLICY_DIR="$(cd "$POLICY_DIR" && pwd)"
[ -f "$POLICY_MANIFEST" ] || die "no policy manifest at $POLICY_MANIFEST"
command -v python3 >/dev/null || die "python3 is needed to read $POLICY_MANIFEST"

# One line per entry: <file> <sha256> <training.run>. Also refuses a manifest the robot could not use:
# robotd reads it with serde, and a manifest that fails to parse is silently treated as absent
# (robotd-params set_manifest), which brings back the XL330 timings for the kicks, roulade, pick and rise.
entries="$(python3 -I - "$POLICY_MANIFEST" <<'PY'
import json, re, sys
m = json.load(open(sys.argv[1]))
if m.get("obs_len") != 61 or m.get("action_len") != 14:
    sys.exit("manifest obs_len/action_len must be 61/14")
if (m.get("robot") or {}).get("servos") != "hd1910":
    sys.exit("manifest robot.servos must be hd1910: this package is only for the FeeTech robot")
seen = set()
for e in m["policies"]:
    f = e.get("file", "")
    if not re.fullmatch(r"[A-Za-z0-9_.-]+\.onnx", f) or f.startswith("."):
        sys.exit(f"bad file name in manifest: {f!r}")
    if f in seen:
        sys.exit(f"{f} listed twice")
    seen.add(f)
    if not re.fullmatch(r"[0-9a-f]{64}", e.get("sha256", "")):
        sys.exit(f"{f}: manifest has no sha256")
    for k in ("duration_s", "unwind_s", "ramp_s", "action_scale"):
        if k in e and e[k] is not None and not isinstance(e[k], (int, float)):
            sys.exit(f"{f}: {k} must be a number")
    if "chain" in e and not isinstance(e["chain"], bool):
        sys.exit(f"{f}: chain must be true/false")
    if "mode" in e:
        sys.exit(f"{f}: no mode field here (an unknown mode makes robotd drop the whole manifest)")
    run = (e.get("training") or {}).get("run", "")
    print(f, e["sha256"], run or "-")
PY
)" || die "$POLICY_MANIFEST is not a manifest this package can ship"
[ -n "$entries" ] || die "$POLICY_MANIFEST lists no policies"

while read -r file want run; do
    [ -f "$POLICY_DIR/$file" ] || die "$POLICY_DIR/$file missing (the manifest lists it)"
    got="$(sha256 "$POLICY_DIR/$file" | cut -d' ' -f1)"
    [ "$got" = "$want" ] || die "$POLICY_DIR/$file has SHA-256 $got, but the manifest describes $want.
  These are not the weights the manifest's provenance and timings are for. Write a manifest for
  this set (POLICY_MANIFEST=...) rather than shipping it under the wrong one."
    # The export embeds its checkpoint path in the ONNX metadata; a second, independent check that
    # each file is the training run the manifest says.
    if [ "$run" != "-" ] && ! LC_ALL=C grep -a -F -q "$run" "$POLICY_DIR/$file"; then
        die "$POLICY_DIR/$file does not carry its manifest's training run ($run) in its metadata"
    fi
done <<< "$entries"
for f in "$POLICY_DIR"/*.onnx; do
    [ -e "$f" ] || continue
    printf '%s\n' "$entries" | cut -d' ' -f1 | grep -qxF "$(basename "$f")" || warn "$(basename "$f") is in $POLICY_DIR but not in the manifest: not packaged"
done
[ -f "$POLICY_DIR/SOURCES.txt" ] || warn "no SOURCES.txt in $POLICY_DIR: the package will carry only the manifest's provenance"

set_name="$(python3 -I -c 'import json,sys; print(json.load(open(sys.argv[1])).get("set") or "")' "$POLICY_MANIFEST")"
case "$set_name" in ""|*[!A-Za-z0-9._-]*) die "manifest field \"set\" must be a plain name, got: '$set_name'" ;; esac

# ---------------------------------------------------------------- version

ws_version="$(sed -n '/^\[workspace.package\]/,/^\[/s/^version *= *"\(.*\)"/\1/p' "$SRC/Cargo.toml" | head -1)"
[ -n "$ws_version" ] || die "cannot read the workspace version from $SRC/Cargo.toml"
src_rev="$(git -C "$SRC" rev-parse --short=8 HEAD)"
bin_rev="$(cat "$BIN/robotd" "$BIN/robotctl" $([ -x "$BIN/padd" ] && echo "$BIN/padd") | sha256 | cut -c1-8)"   # every daemon binary in release/
VERSION="${ws_version}-g${src_rev}.b${bin_rev}${dirty}${stale}"

stage="$(mktemp -d "${TMPDIR:-/tmp}/microduck-pkg.XXXXXX")"
trap 'rm -rf "$stage"' EXIT

# The policy set, staged first so its id (a hash of its own checksums) can name the package.
pstage="$stage/policies"
mkdir -p "$pstage"
while read -r file _ _; do install -m 644 "$POLICY_DIR/$file" "$pstage/$file"; done <<< "$entries"
install -m 644 "$POLICY_MANIFEST" "$pstage/manifest.json"
[ -f "$POLICY_DIR/SOURCES.txt" ] && install -m 644 "$POLICY_DIR/SOURCES.txt" "$pstage/SOURCES.txt"
# A third-party set ships its licence text beside the weights (Apache-2.0 asks for a copy).
for lic in "$POLICY_DIR"/LICENSE*; do [ -f "$lic" ] && install -m 644 "$lic" "$pstage/$(basename "$lic")"; done
(cd "$pstage" && for f in *; do sha256 "$f"; done) > "$stage/POLICY-SHA256SUMS"
SET_ID="${set_name}-$(sha256 "$stage/POLICY-SHA256SUMS" | cut -c1-8)"

NAME="microduck-runtime-$VERSION-$SET_ID"
d="$stage/$NAME"
mkdir -p "$d/release/bin" "$d/release/systemd/sysusers.d" "$d/etc"
mv "$pstage" "$d/policies"
mv "$stage/POLICY-SHA256SUMS" "$d/policies/SHA256SUMS"
echo "$SET_ID" > "$d/policies/SET"

for b in $bins; do install -m 755 "$BIN/$b" "$d/release/bin/$b"; done
# The bus timing tool (docs/总线时序测试.md), when it has been built. Not a daemon: no unit.
[ -f "$BIN/examples/feetech-bench" ] && install -m 755 "$BIN/examples/feetech-bench" "$d/release/bin/feetech-bench"
# The measurement tool (docs/实机测量.md): one joint on a timetable, every tick recorded.
[ -f "$BIN/examples/feetech-measure" ] && install -m 755 "$BIN/examples/feetech-measure" "$d/release/bin/feetech-measure"
# The read-only register dump (docs/实机测量.md).
[ -f "$BIN/examples/feetech-regs" ] && install -m 755 "$BIN/examples/feetech-regs" "$d/release/bin/feetech-regs"

# Official unit files, unchanged apart from a header naming this package: the binaries are
# official ones and expect exactly these (paths, Group=robot, RuntimeDirectory=).
src_desc="$(git -C "$SRC" log -1 --format='%h %s')"
unit() { # <path in SRC> <name>
    {
        echo "# $MARK: installed by install-on-robot.sh. Copied unchanged from $1"
        echo "# in the tree at $src_desc. uninstall-on-robot.sh removes it."
        cat "$SRC/$1"
    } > "$d/release/systemd/$2"
}
unit robotd/systemd/robotd.service robotd.service
install -m 644 "$SRC/updater/systemd/sysusers.d/robot.conf" "$d/release/systemd/sysusers.d/robot.conf"
if [[ " $bins " == *" padd "* ]]; then
    unit padd/systemd/padd.service padd.service
    install -m 644 "$SRC/padd/systemd/sysusers.d/padd.conf" "$d/release/systemd/sysusers.d/padd.conf"
    mkdir -p "$d/release/systemd/udev"
    install -m 644 "$SRC/padd/systemd/udev/70-robot-pad-hidraw.rules" "$d/release/systemd/udev/"
fi

install -m 644 "$PKG/robotd.toml" "$d/etc/robotd.toml"
install -m 644 "$ROOT/package/hd1910-calibration.toml" "$d/etc/feetech-calibration.toml"
install -m 755 "$PKG/install-on-robot.sh" "$PKG/uninstall-on-robot.sh" "$PKG/duck-drive.py" "$PKG/duck-record.sh" "$PKG/apply-hd1910-profile.sh" "$PKG/pad-pair.sh" "$d/"
install -m 644 "$PKG/extra/alpha_sitstand_rbb1499.onnx" "$d/"   # loaded into the sitstand slot by apply-hd1910-profile.sh
echo "$VERSION" > "$d/VERSION"

# ONNX Runtime for aarch64, so a board that never had it (a new head board) can run policies
# straight after install. Microsoft's own build, taken from its PyPI wheel (the GitHub release
# download is not reachable from here), pinned by hash. 1.28.0 is what the official boards use.
ORT_VER=1.28.0
ORT_WHL_URL="https://files.pythonhosted.org/packages/ea/97/b7ce1bc8bb6048b5fe9129f55d6506dc19499068ef2e0a0af1ae3c8aa4e7/onnxruntime-1.28.0-cp311-cp311-manylinux_2_27_aarch64.manylinux_2_28_aarch64.whl"
ORT_WHL_SHA=8d66f9ceb29909c70839e4e4fb3435c7b490050d8f162bd5f3aba4ca01ee517f
ORT_LIB_SHA=23a37c2994bc273e1d59a4f49af6cba5bf1cfbc29f04907ec27df375aba50a7d
ort_cache="$ROOT/build/ort"
if [ ! -f "$ort_cache/libonnxruntime.so.$ORT_VER" ] || [ "$(sha256 "$ort_cache/libonnxruntime.so.$ORT_VER" | cut -d' ' -f1)" != "$ORT_LIB_SHA" ]; then
    mkdir -p "$ort_cache"
    curl -fsSL -o "$ort_cache/ort.whl" "$ORT_WHL_URL" || die "cannot download ONNX Runtime $ORT_VER"
    [ "$(sha256 "$ort_cache/ort.whl" | cut -d' ' -f1)" = "$ORT_WHL_SHA" ] || die "ONNX Runtime wheel hash mismatch"
    unzip -o -q -j "$ort_cache/ort.whl" "onnxruntime/capi/libonnxruntime.so.$ORT_VER" onnxruntime/LICENSE -d "$ort_cache"
fi
[ "$(sha256 "$ort_cache/libonnxruntime.so.$ORT_VER" | cut -d' ' -f1)" = "$ORT_LIB_SHA" ] || die "ONNX Runtime library hash mismatch"
mkdir -p "$d/ort"
install -m 644 "$ort_cache/libonnxruntime.so.$ORT_VER" "$ort_cache/LICENSE" "$d/ort/"

# The Bluetooth services (package/ble: the CodexPad-S10 bridge, duck-ble for the phone, the virtual
# pad both feed) and the pure-Python BLE stack they run on, vendored so the
# robot needs no pip or apt: bleak (MIT), dbus-fast (MIT; its Cython speed-ups are optional and
# not built, the pure-Python modules are what runs) and typing_extensions (PSF). Pinned by hash.
s10_cache="$ROOT/build/s10-vendor"
mkdir -p "$s10_cache"
while read -r url sha; do
    f="$s10_cache/${url##*/}"
    if [ ! -f "$f" ] || [ "$(sha256 "$f" | cut -d' ' -f1)" != "$sha" ]; then
        curl -fsSL -o "$f" "$url" || die "cannot download $url"
        [ "$(sha256 "$f" | cut -d' ' -f1)" = "$sha" ] || die "hash mismatch: $f"
    fi
done <<'L'
https://files.pythonhosted.org/packages/4d/f4/25642dbebe4d7aff3b36f95eae40c46a31f40b0f30f8c87b057456534ae3/bleak-3.1.0-py3-none-any.whl 3cb08e03039f6e477c276252540416b287d4e3de63a86732780ff93a2f6e73ef
https://files.pythonhosted.org/packages/4c/5b/ce64b8788c10a8bd313c8638b28be5dccdd5c2daf14839f23aff37e0b39d/dbus_fast-5.2.0.tar.gz a4a5dddc04b1ade5eb7650d791e2f6fb7c1334595593473914e78a2526ecddda
https://files.pythonhosted.org/packages/49/d3/b8441a820a491ddfc024b0b0cf0393375b75ea13866d9c66727e54c2fc80/typing_extensions-4.16.0-py3-none-any.whl 481caa481374e813c1b176ada14e97f1f67a4539ce9cfeb3f350d78d6370c2e8
L
v="$d/ble/vendor"
mkdir -p "$v"
install -m 755 "$PKG/ble/s10-pad.py" "$PKG/ble/duck-ble.py" "$d/ble/"
install -m 644 "$PKG/ble/vpad.py" "$PKG/ble/s10-pad.service" "$PKG/ble/duck-ble.service" "$d/ble/"
(cd "$v" && unzip -q -o "$s10_cache/bleak-3.1.0-py3-none-any.whl" 'bleak/*' \
    && unzip -q -o "$s10_cache/typing_extensions-4.16.0-py3-none-any.whl" typing_extensions.py)
tar -xzf "$s10_cache/dbus_fast-5.2.0.tar.gz" -C "$s10_cache"
(cd "$s10_cache/dbus_fast-5.2.0/src" && find dbus_fast -name '*.py' -o -name 'py.typed' | while read -r f; do
    mkdir -p "$v/$(dirname "$f")"; install -m 644 "$f" "$v/$f"; done)
cp "$s10_cache/dbus_fast-5.2.0/LICENSE" "$v/dbus_fast.LICENSE"
unzip -p "$s10_cache/bleak-3.1.0-py3-none-any.whl" bleak-3.1.0.dist-info/licenses/LICENSE > "$v/bleak.LICENSE"
unzip -p "$s10_cache/typing_extensions-4.16.0-py3-none-any.whl" typing_extensions-4.16.0.dist-info/licenses/LICENSE > "$v/typing_extensions.LICENSE"

{
    echo "package   $NAME"
    echo "made      $(date -u +%Y-%m-%dT%H:%M:%SZ)"
    echo "source    $SRC"
    echo "upstream  $(git -C "$SRC" log -1 --format='%h %s' "$(cat "$SRC.base" 2>/dev/null || echo HEAD)" 2>/dev/null || echo unknown)"
    echo "topics:"
    git -C "$SRC" log --format='  %h %s' "$(cat "$SRC.base" 2>/dev/null || echo HEAD~1)..HEAD" 2>/dev/null || true
    [ -z "$dirty" ] || echo "WARNING   built from a tree with uncommitted changes"
    [ -z "$stale" ] || echo "WARNING   binaries older than the source tree's last commit: not built from the commit named above"
    echo "binaries:"
    (cd "$d/release/bin" && for b in *; do echo "  $(sha256 "$b")"; done)
    echo "policy set $SET_ID  (from $POLICY_DIR, manifest $POLICY_MANIFEST)"
    sed 's/^/  /' "$d/policies/SHA256SUMS"
} > "$d/BUILD-INFO"

(cd "$d/release" && find . -type f | sed 's|^\./||' | LC_ALL=C sort | while read -r f; do sha256 "$f"; done) > "$d/SHA256SUMS"

mkdir -p "$OUT"
tarball="$OUT/$NAME.tar.gz"
# COPYFILE_DISABLE: no AppleDouble ._ files from a macOS tar.
(cd "$stage" && COPYFILE_DISABLE=1 tar --no-xattrs --no-mac-metadata -czf "$tarball.tmp" "$NAME") && mv "$tarball.tmp" "$tarball"

echo "package: $tarball"
echo "policy set: $SET_ID ($(printf '%s\n' "$entries" | wc -l | tr -d ' ') files)"
echo "on the robot:"
echo "  tar -xzf $NAME.tar.gz && cd $NAME && sudo ./install-on-robot.sh --port <servo port>   # find it with the web workbench scan"
