#!/usr/bin/env bash
# Install this package on the robot (FeeTech HD1910 MicroDuck).
#
#   sudo ./install-on-robot.sh [--port <servo port>] [--no-start] [--no-policies] [--replace-policies]
#
# Run from the unpacked package directory. Safe to re-run: it never overwrites
# /etc/robot/robotd.toml, /etc/robot/feetech-calibration.toml or anything under /var/lib/robot,
# and a release directory that is already installed is left as it is.
#
# What it does (docs/板端部署.md and docs/策略与上机配置.md in the source repo have the reasons):
#   - copies the binaries to /opt/robot/daemon/releases/<version>/ and points
#     /opt/robot/daemon/current at it — the paths the official binaries are compiled against;
#   - copies the HD1910 policy set to /opt/robot/policies/releases/<set>/ and points
#     /opt/robot/policies/current at it — where robotd looks for its policies and manifest.json.
#     A policy set this package did not install (an official XL330 set, say) is never replaced
#     unless --replace-policies is given; it is then left on disk and put back by the uninstaller.
#     --no-policies leaves /opt/robot/policies alone;
#   - installs robotd.service (and padd.service when the package has padd) to /etc/systemd/system;
#   - creates the `robot` group (and the `padd` user) with systemd-sysusers;
#   - installs robotd.toml and the HD1910 calibration only where none exists yet (an old
#     calibration example with no zero set counts as none);
#   - masks updaterd and robot-boot-check, which this package does not ship, so nothing can
#     start an official updater under those names;
#   - starts robotd only when the servo port has been set.
#
# It refuses to run over an official installation (an updaterd unit or an official release in
# /opt/robot/daemon/current): mixing the two is how an official build would get back in.
set -euo pipefail

MARK="microduck-runtime"               # marker file in our release dirs, header in our units
OLD_MARK="microduck-ds3566"             # what packages before 2026-12-06 marked theirs with: still ours
ours() { [ -f "$1/.$MARK" ] || [ -f "$1/.$OLD_MARK" ]; }            # <dir>
ours_unit() { grep -qE "$MARK|$OLD_MARK" "$1"; }                    # <unit file>
INSTALL_DIR=/opt/robot/daemon
POLICY_ROOT=/opt/robot/policies         # robotd-params POLICY_DIR is $POLICY_ROOT/current
POLICY_PREVIOUS="$POLICY_ROOT/.$MARK-previous"  # what `current` pointed at before we replaced it
OLD_PREVIOUS="$POLICY_ROOT/.$OLD_MARK-previous"
UNIT_DIR=/etc/systemd/system
CONFIG_DIR=/etc/robot
STATE_DIR=/var/lib/robot
PLACEHOLDER=/dev/SET-SERVO-UART-HERE
MASKED_UNITS="updaterd.service robot-boot-check.service robot-boot-check.timer"

say()  { printf '==> %s\n' "$*"; }
warn() { printf 'warning: %s\n' "$*" >&2; }
die()  { printf 'error: %s\n' "$*" >&2; exit 1; }

usage() {
    sed -n '2,6p' "$0" | sed 's/^# \{0,1\}//'
    exit "${1:-0}"
}

PORT=""
NO_START=""
NO_POLICIES=""
REPLACE_POLICIES=""
while [ $# -gt 0 ]; do
    case "$1" in
        --port) [ $# -ge 2 ] || die "--port needs a device"; PORT="$2"; shift 2 ;;
        --port=*) PORT="${1#--port=}"; shift ;;
        --no-start) NO_START=1; shift ;;
        --no-policies) NO_POLICIES=1; shift ;;
        --replace-policies) REPLACE_POLICIES=1; shift ;;
        -h|--help) usage 0 ;;
        *) warn "unknown argument: $1"; usage 2 ;;
    esac
done

[ -z "$NO_POLICIES" ] || [ -z "$REPLACE_POLICIES" ] || die "--no-policies and --replace-policies contradict each other"

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG_RELEASE="$HERE/release"
PKG_POLICIES="$HERE/policies"
VERSION="$(cat "$HERE/VERSION" 2>/dev/null || true)"

# ---------------------------------------------------------------- checks, before any change

[ "$(id -u)" = 0 ] || die "run as root: sudo $0 $*"
[ "$(uname -m)" = aarch64 ] || die "this package holds aarch64 binaries and this machine is $(uname -m)"
[ -n "$VERSION" ] && [ -d "$PKG_RELEASE/bin" ] || die "run this from the unpacked package directory (no VERSION or release/bin next to it)"
case "$VERSION" in
    *[!A-Za-z0-9._+-]*|.*) die "VERSION file holds an unexpected value: $VERSION" ;;
esac
[ -x "$PKG_RELEASE/bin/robotd" ] && [ -x "$PKG_RELEASE/bin/robotctl" ] || die "the package has no robotd/robotctl"

[ -d /run/systemd/system ] || die "this OS is not running systemd. The units here need it; see docs/板端部署.md (OS unknowns)."
for tool in systemctl systemd-sysusers install sha256sum getent readlink mv ln; do
    command -v "$tool" >/dev/null 2>&1 || die "$tool is required"
done

# The kernel console (console= on the command line, and every ttyFIQ*): never the servo bus.
# Which UART that is differs from board to board, so ask this one instead of naming a device.
is_console() {
    dev="${1#/dev/}"
    case "$dev" in console|ttyFIQ*) return 0 ;; esac
    for w in $(cat /proc/cmdline 2>/dev/null); do
        case "$w" in console=*) c="${w#console=}"; [ "${c%%,*}" = "$dev" ] && return 0 ;; esac
    done
    return 1
}

if [ -n "$PORT" ]; then
    is_console "$PORT" && die "$PORT is this board's kernel console (see /proc/cmdline), not a servo bus"
    case "$PORT" in
        /dev/*) ;;
        *) die "--port must be a /dev path, got: $PORT" ;;
    esac
    case "$PORT" in *[!A-Za-z0-9._/-]*) die "--port has characters this script will not write into a config: $PORT" ;; esac
fi

# glibc: the official board build pins 2.31 (upstream .cargo/config.toml, `cargo board`).
glibc="$(getconf GNU_LIBC_VERSION 2>/dev/null | awk '{print $2}')" || true
if [ -n "$glibc" ]; then
    major="${glibc%%.*}"; minor="${glibc#*.}"; minor="${minor%%.*}"
    if [ "$major" -lt 2 ] || { [ "$major" -eq 2 ] && [ "$minor" -lt 31 ]; }; then
        die "glibc $glibc is older than 2.31, which the binaries are built against"
    fi
else
    warn "could not read the glibc version; the binaries need 2.31 or newer"
fi

# Refuse to run over an official installation.
if [ -e "$INSTALL_DIR/current" ] || [ -L "$INSTALL_DIR/current" ]; then
    live="$(readlink -f "$INSTALL_DIR/current" || true)"
    if [ -z "$live" ] || ! ours "$live"; then
        die "$INSTALL_DIR/current points at ${live:-nothing readable}, which this package did not install.
  That looks like an official installation. Remove it by hand first (stop and disable its units,
  including updaterd), then run this again. Nothing has been changed."
    fi
fi
for unit in $MASKED_UNITS; do
    f="$UNIT_DIR/$unit"
    if [ -e "$f" ] && [ "$(readlink "$f" 2>/dev/null || true)" != /dev/null ]; then
        die "$f exists: an official updater is installed on this robot.
  Stop, disable and remove it by hand first:  systemctl disable --now ${unit}
  Nothing has been changed."
    fi
done
for unit in robotd.service padd.service s10-pad.service duck-ble.service; do
    f="$UNIT_DIR/$unit"
    if [ -e "$f" ] && ! ours_unit "$f"; then
        die "$f exists and was not installed by this package. Nothing has been changed."
    fi
done

HAS_PADD=""
[ -x "$PKG_RELEASE/bin/padd" ] && HAS_PADD=1
if [ -n "$HAS_PADD" ] && ! ldconfig -p 2>/dev/null | grep -q 'libudev\.so\.1'; then
    warn "libudev.so.1 not found; padd (the gamepad daemon) links against it and will not start without it"
fi

# The policy set: decide everything before changing anything.
SET_ID=""
policy_current=""       # what $POLICY_ROOT/current resolves to now, if anything
policy_foreign=""       # 1 when that is a set this package did not install
if [ -z "$NO_POLICIES" ]; then
    [ -d "$PKG_POLICIES" ] && [ -f "$PKG_POLICIES/SET" ] && [ -f "$PKG_POLICIES/SHA256SUMS" ] \
        && [ -f "$PKG_POLICIES/manifest.json" ] \
        || die "the package has no complete policies/ directory (SET, SHA256SUMS, manifest.json). Use --no-policies to install without."
    SET_ID="$(cat "$PKG_POLICIES/SET")"
    case "$SET_ID" in ""|*[!A-Za-z0-9._-]*|.*) die "policies/SET holds an unexpected value: $SET_ID" ;; esac
    (cd "$PKG_POLICIES" && sha256sum --quiet -c SHA256SUMS) || die "the package's policy files do not match policies/SHA256SUMS"
    if [ -e "$POLICY_ROOT/current" ] || [ -L "$POLICY_ROOT/current" ]; then
        policy_current="$(readlink -f "$POLICY_ROOT/current" || true)"
        if [ -z "$policy_current" ] || ! ours "$policy_current"; then
            policy_foreign=1
            [ -n "$REPLACE_POLICIES" ] || die "$POLICY_ROOT/current points at ${policy_current:-nothing readable}, a policy set this package did not install
  (an official XL330 set, if it has a .source naming pollen-robotics). Those policies must not run on
  this robot. Re-run with --replace-policies to switch current to the HD1910 set (the other set stays on
  disk, and uninstall-on-robot.sh points current back at it), or --no-policies to leave it alone.
  Nothing has been changed."
        fi
    fi
    [ ! -L "$POLICY_ROOT" ] || die "$POLICY_ROOT is a symlink; refusing to install through it"
fi

# ---------------------------------------------------------------- release tree

dest="$INSTALL_DIR/releases/$VERSION"
if [ -d "$dest" ]; then
    ours "$dest" || die "$dest exists and is not ours. Nothing has been changed."
    if (cd "$dest" && sha256sum --quiet -c "$HERE/SHA256SUMS" >/dev/null 2>&1); then
        say "release $VERSION already installed, unchanged"
    else
        die "$dest exists with different contents. Package a new version rather than overwrite one."
    fi
else
    say "installing release $VERSION"
    mkdir -p "$INSTALL_DIR/releases"
    tmp="$INSTALL_DIR/releases/.$VERSION.tmp"
    rm -rf "$tmp"
    cp -a "$PKG_RELEASE" "$tmp"
    (cd "$tmp" && sha256sum --quiet -c "$HERE/SHA256SUMS") || { rm -rf "$tmp"; die "checksum mismatch after copy"; }
    cp "$HERE/BUILD-INFO" "$tmp/BUILD-INFO"
    printf '%s\n' "installed by install-on-robot.sh; uninstall-on-robot.sh removes directories carrying this file" > "$tmp/.$MARK"
    chown -R root:root "$tmp"
    mv "$tmp" "$dest"
fi

previous="$(readlink "$INSTALL_DIR/current" 2>/dev/null || true)"
if [ "$previous" != "releases/$VERSION" ]; then
    # Atomic switch: a new symlink renamed over the old one.
    ln -sfn "releases/$VERSION" "$INSTALL_DIR/.current.new"
    mv -T "$INSTALL_DIR/.current.new" "$INSTALL_DIR/current"
    say "current -> releases/$VERSION${previous:+ (was $previous; kept on disk)}"
fi

ln -sfn "$INSTALL_DIR/current/bin/robotctl" /usr/local/bin/robotctl

# ---------------------------------------------------------------- policy set

if [ -n "$SET_ID" ]; then
    pdest="$POLICY_ROOT/releases/$SET_ID"
    if [ -d "$pdest" ]; then
        ours "$pdest" || die "$pdest exists and is not ours. Nothing more has been changed."
        if (cd "$pdest" && sha256sum --quiet -c "$PKG_POLICIES/SHA256SUMS" >/dev/null 2>&1); then
            say "policy set $SET_ID already installed, unchanged"
        else
            die "$pdest exists with different contents. A set id names its contents; something edited it."
        fi
    else
        say "installing policy set $SET_ID"
        mkdir -p "$POLICY_ROOT/releases"
        ptmp="$POLICY_ROOT/releases/.$SET_ID.tmp"
        rm -rf "$ptmp"
        mkdir -p "$ptmp"
        cp -p "$PKG_POLICIES"/* "$ptmp/"
        (cd "$ptmp" && sha256sum --quiet -c "$PKG_POLICIES/SHA256SUMS") || { rm -rf "$ptmp"; die "policy checksum mismatch after copy"; }
        printf '%s\n' "installed by install-on-robot.sh ($VERSION); uninstall-on-robot.sh removes directories carrying this file" > "$ptmp/.$MARK"
        # Where it came from, in the shape the official tooling reads (scripts/seed-policies.sh):
        # a repo that is not pollen-robotics/microduck-policies and a version that is not vN, so
        # nothing official ever counts this set as one of its own to move forward or back.
        printf 'repo=local/microduck-training-hd1910\nversion=%s\nfetched=%s\n' "$SET_ID" "$(date -u +%Y-%m-%dT%H:%M:%SZ)" > "$ptmp/.source"
        chmod 644 "$ptmp"/* "$ptmp/.source" "$ptmp/.$MARK"
        chmod 755 "$ptmp"
        chown -R root:root "$ptmp"
        mv "$ptmp" "$pdest"
    fi
    pprev="$(readlink "$POLICY_ROOT/current" 2>/dev/null || true)"
    if [ "$pprev" != "releases/$SET_ID" ]; then
        if [ -n "$policy_foreign" ]; then
            # Remembered once: the first foreign set we displaced is the one to give back.
            [ -f "$POLICY_PREVIOUS" ] || [ -f "$OLD_PREVIOUS" ] || printf '%s\n' "$pprev" > "$POLICY_PREVIOUS"
            if [ -n "$pprev" ]; then
                warn "replacing $POLICY_ROOT/current -> $pprev (kept on disk; recorded in $POLICY_PREVIOUS)"
            else
                warn "$POLICY_ROOT/current was not a symlink; moving it aside to $POLICY_ROOT/current.$MARK-displaced"
                mv "$POLICY_ROOT/current" "$POLICY_ROOT/current.$MARK-displaced"
                printf '%s\n' "current.$MARK-displaced" > "$POLICY_PREVIOUS"
            fi
        fi
        ln -sfn "releases/$SET_ID" "$POLICY_ROOT/.current.new"
        mv -T "$POLICY_ROOT/.current.new" "$POLICY_ROOT/current"
        say "policies: current -> releases/$SET_ID${pprev:+ (was $pprev; kept on disk)}"
    fi
fi

# ---------------------------------------------------------------- users, groups

mkdir -p /usr/lib/sysusers.d
for conf in "$PKG_RELEASE"/systemd/sysusers.d/*.conf; do
    [ -f "$conf" ] || continue
    target="/usr/lib/sysusers.d/$(basename "$conf")"
    if [ -f "$target" ] && ! cmp -s "$conf" "$target"; then
        warn "keeping the existing $target (it differs from the package's)"
    else
        install -m 644 "$conf" "$target"
    fi
    systemd-sysusers "$target"
done
getent group robot >/dev/null || die "the robot group was not created"
if [ -n "$HAS_PADD" ]; then
    getent passwd padd >/dev/null || die "the padd user was not created"
    getent group input >/dev/null || warn "there is no input group; padd.service asks for it and will not start"
fi

# ---------------------------------------------------------------- per-robot config (never overwritten)

install -d -m 755 "$CONFIG_DIR" "$STATE_DIR"

if [ -f "$CONFIG_DIR/robotd.toml" ]; then
    say "keeping the existing $CONFIG_DIR/robotd.toml"
    [ -z "$PORT" ] || warn "--port ignored: $CONFIG_DIR/robotd.toml already exists. Edit its [bus] port by hand."
    # Never overwritten, so a robot installed from an older package keeps that package's tuning.
    # Leave this package's version beside it for a diff, and say so below if the tuning is off.
    existing_sans_port="$(grep -v '^port *=' "$CONFIG_DIR/robotd.toml" || true)"
    package_sans_port="$(grep -v '^port *=' "$HERE/etc/robotd.toml" || true)"
    if [ "$existing_sans_port" != "$package_sans_port" ]; then
        install -m 644 "$HERE/etc/robotd.toml" "$CONFIG_DIR/robotd.toml.pkg-new"
        warn "$CONFIG_DIR/robotd.toml differs from this package's; the package's is at $CONFIG_DIR/robotd.toml.pkg-new
  compare:  diff $CONFIG_DIR/robotd.toml $CONFIG_DIR/robotd.toml.pkg-new"
    fi
else
    say "installing $CONFIG_DIR/robotd.toml"
    tmpc="$CONFIG_DIR/.robotd.toml.new"
    if [ -n "$PORT" ]; then
        sed "s|^port = \"$PLACEHOLDER\"|port = \"$PORT\"|" "$HERE/etc/robotd.toml" > "$tmpc"
    else
        cp "$HERE/etc/robotd.toml" "$tmpc"
    fi
    chmod 644 "$tmpc"
    mv "$tmpc" "$CONFIG_DIR/robotd.toml"
fi

CAL="$CONFIG_DIR/feetech-calibration.toml"
if [ -f "$CAL" ] && grep -qE '^[[:space:]]*zero[[:space:]]*=' "$CAL"; then
    say "keeping the existing $CAL"
else
    if [ -f "$CAL" ]; then
        cp -p "$CAL" "$CAL.example-$(date +%Y%m%d-%H%M%S)"
        say "$CAL is only the old format example (no zero is set): replacing it with the HD1910 calibration"
    else
        say "installing the HD1910 calibration to $CAL"
    fi
    install -m 644 "$HERE/etc/feetech-calibration.toml" "$CAL"
fi

# The user layer. robotd, on its first start with no user layer, moves every non-template value
# out of /etc/robot/robotd.toml into this file (robotd-params edit::adopt_base_edits). Our
# feetech keys must stay in the base — see the header of robotd.toml — so the user layer is
# created empty, which makes that move a no-op. `robotctl configure` writes here later.
if [ ! -e "$STATE_DIR/robotd.toml" ]; then
    printf '%s\n' \
        "# Settings changed on this robot, layered over $CONFIG_DIR/robotd.toml key by key." \
        "# Change them with \`robotctl configure\`. Created empty by install-on-robot.sh so robotd" \
        "# leaves the base file as written (docs/板端部署.md)." > "$STATE_DIR/robotd.toml"
    chmod 644 "$STATE_DIR/robotd.toml"
fi

port_now="$(sed -n 's/^port *= *"\(.*\)".*/\1/p' "$CONFIG_DIR/robotd.toml" | head -1)"
PORT_OK=1
case "$port_now" in
    ""|"$PLACEHOLDER") PORT_OK=""; warn "the servo port is not set in $CONFIG_DIR/robotd.toml ([bus] port)" ;;
    *) if is_console "$port_now"; then
           PORT_OK=""; warn "[bus] port is $port_now, this board's kernel console. Fix it before starting robotd."
       else [ -e "$port_now" ] || warn "$port_now does not exist (yet). robotd will wait for it."; fi ;;
esac
grep -q '^servo *= *"feetech"' "$CONFIG_DIR/robotd.toml" || warn "$CONFIG_DIR/robotd.toml does not say servo = \"feetech\""

# How the HD1910 policies must be fed (docs/策略与上机配置.md §1): each key's effective value, the
# user layer over the base, against what training did. Absent means robotd's XL330 default, which
# is the mismatch. A heuristic read of TOML (the [policy] table's own lines), so it only warns.
policy_key() { # <file> <key>: the key's value inside [policy], or nothing
    [ -f "$1" ] || return 0
    awk -v k="$2" '
        /^[[:space:]]*\[/ { t = $0; gsub(/[[:space:]]/, "", t); inpol = (t == "[policy]"); next }
        inpol {
            line = $0; sub(/#.*/, "", line)
            if (match(line, "^[[:space:]]*" k "[[:space:]]*=")) {
                v = substr(line, RLENGTH + 1); gsub(/[[:space:]"]/, "", v); print v
            }
        }' "$1" | tail -1
}
tuning_bad=""
for pair in action_scale=1 standing_action_scale=1 head_lowpass=1 legs_lowpass=1 voltage_adapt=false; do
    key="${pair%%=*}"; want="${pair#*=}"
    have="$(policy_key "$STATE_DIR/robotd.toml" "$key")"
    [ -n "$have" ] || have="$(policy_key "$CONFIG_DIR/robotd.toml" "$key")"
    case "$want" in
        false) [ "$have" = false ] && continue ;;
        *) [ -n "$have" ] && awk -v a="$have" -v b="$want" 'BEGIN { exit !(a + 0 == b + 0) }' && continue ;;
    esac
    tuning_bad="$tuning_bad
    policy.$key = ${have:-<unset: official default>}   (training: $want)"
done
if [ -n "$tuning_bad" ]; then
    warn "the config feeds the HD1910 policies differently from how they were trained:$tuning_bad
  Fix it before any policy runs: see $CONFIG_DIR/robotd.toml.pkg-new (or this package's etc/robotd.toml)
  and docs/策略与上机配置.md. robot init (no policy) is unaffected."
fi

# ONNX Runtime: robotd opens libonnxruntime.so.1 (robotd.service ORT_DYLIB_PATH) only when it loads a
# policy; ort needs >= 1.23. This package carries Microsoft's 1.28.0 for aarch64 (what the official
# boards use) and installs it into /usr/local/lib when the board has none, or one older than 1.23.
ORT_LIB_DIR=/usr/local/lib
ort_have() { # the version behind libonnxruntime.so.1, if any
    for dir in "$ORT_LIB_DIR" /usr/lib /usr/lib/aarch64-linux-gnu; do
        f="$(readlink -f "$dir/libonnxruntime.so.1" 2>/dev/null)" || continue
        [ -f "$f" ] || continue
        case "$f" in */libonnxruntime.so.1.*) echo "${f##*/libonnxruntime.so.}"; return ;; *) echo unknown; return ;; esac
    done
}
ort_now="$(ort_have)"
ort_pkg="$(ls "$HERE"/ort/libonnxruntime.so.1.* 2>/dev/null | head -n 1)"
case "$ort_now" in
    "") ort_old=1 ;;
    unknown) ort_old="" ;;
    *) ort_old="$(printf '%s\n1.23\n' "$ort_now" | sort -V | head -n 1)"; [ "$ort_old" = 1.23 ] && ort_old="" || ort_old=1 ;;
esac
if [ -z "$ort_old" ]; then
    say "ONNX Runtime $ort_now already on this board"
elif [ -n "$ort_pkg" ]; then
    name="${ort_pkg##*/}"
    say "installing ONNX Runtime ${name#libonnxruntime.so.} to $ORT_LIB_DIR${ort_now:+ (replacing $ort_now)}"
    mkdir -p "$ORT_LIB_DIR"
    install -m 644 "$ort_pkg" "$ORT_LIB_DIR/$name"
    ln -sf "$name" "$ORT_LIB_DIR/libonnxruntime.so.1"
    ln -sf "$name" "$ORT_LIB_DIR/libonnxruntime.so"
    install -m 644 "$HERE/ort/LICENSE" "$ORT_LIB_DIR/libonnxruntime.LICENSE" 2>/dev/null || true
    if command -v ldconfig >/dev/null 2>&1; then ldconfig; elif [ -x /usr/sbin/ldconfig ]; then /usr/sbin/ldconfig; fi
else
    warn "ONNX Runtime (libonnxruntime.so.1, >= 1.23) not found and this package has none: policies cannot run."
fi

# ---------------------------------------------------------------- units

say "installing systemd units"
units="robotd.service"
[ -n "$HAS_PADD" ] && units="$units padd.service"
for unit in $units; do
    install -m 644 "$PKG_RELEASE/systemd/$unit" "$UNIT_DIR/$unit"
done
if [ -n "$HAS_PADD" ] && [ -f "$PKG_RELEASE/systemd/udev/70-robot-pad-hidraw.rules" ]; then
    install -m 644 "$PKG_RELEASE/systemd/udev/70-robot-pad-hidraw.rules" /etc/udev/rules.d/70-robot-pad-hidraw.rules
    udevadm control --reload 2>/dev/null || true
fi

# Bluetooth services, from the package's ble/ into /opt/robot/ble:
#   duck-ble   the phone: drive (a virtual pad for padd), commands, wifi setup, status
#   s10-pad    the CodexPad-S10: BLE in, the same virtual pad out (only with padd)
# Only where BlueZ is: without it they have nothing to talk to.
HAS_BLE=""; HAS_S10=""
if [ -f "$HERE/ble/duck-ble.py" ]; then
    if command -v bluetoothctl >/dev/null 2>&1 || [ -e /usr/lib/systemd/system/bluetooth.service ] || [ -e /lib/systemd/system/bluetooth.service ]; then
        HAS_BLE=1
        say "installing the Bluetooth services to /opt/robot/ble"
        rm -rf /opt/robot/ble.new
        mkdir -p /opt/robot/ble.new
        cp -R "$HERE/ble/." /opt/robot/ble.new/
        touch "/opt/robot/ble.new/.$MARK"
        rm -rf /opt/robot/ble.old
        [ -d /opt/robot/ble ] && mv /opt/robot/ble /opt/robot/ble.old
        mv /opt/robot/ble.new /opt/robot/ble
        rm -rf /opt/robot/ble.old
        # The folder this lived in before (0.23.1 packages up to 12-07): ours, so it goes.
        [ -f "/opt/robot/s10/.$MARK" ] && rm -rf /opt/robot/s10
        printf 'uinput\n' > /etc/modules-load.d/microduck-s10-pad.conf
        modprobe uinput 2>/dev/null || true
        install -m 644 /opt/robot/ble/duck-ble.service "$UNIT_DIR/duck-ble.service"
        units="$units duck-ble.service"
        command -v nmcli >/dev/null 2>&1 || warn "no NetworkManager (nmcli): the phone can drive the robot, but cannot set up its wifi. apt install network-manager"
        if [ -n "$HAS_PADD" ]; then
            HAS_S10=1
            install -m 644 /opt/robot/ble/s10-pad.service "$UNIT_DIR/s10-pad.service"
            units="$units s10-pad.service"
        else
            warn "no padd in this package: the phone's joystick and the CodexPad-S10 have nothing to drive"
        fi
        for u in /etc/systemd/system/codexpad-s10.service /lib/systemd/system/codexpad-s10.service; do
            [ -e "$u" ] && warn "$u is another S10 program; it and s10-pad would fight over the pad: systemctl disable --now codexpad-s10"
        done
    else
        warn "no BlueZ (bluetoothctl) on this board: the phone and CodexPad-S10 services are not installed. apt install bluez, then re-run."
    fi
fi

# Command-line helpers, on the PATH so they outlive the unpacked package in /tmp:
# duck-drive (walk without a pad), duck-record (recordings), pad-pair (pair a standard pad).
mkdir -p /opt/robot/tools
for t in duck-drive.py duck-record.sh pad-pair.sh; do
    [ -f "$HERE/$t" ] || continue
    install -m 755 "$HERE/$t" "/opt/robot/tools/$t"
    ln -sf "/opt/robot/tools/$t" "/usr/local/bin/${t%.*}"
done

for unit in $MASKED_UNITS; do
    if [ ! -e "$UNIT_DIR/$unit" ]; then
        if systemctl mask "$unit" >/dev/null 2>&1; then
            say "masked $unit (not shipped; nothing may start it)"
        else
            warn "could not mask $unit"
        fi
    fi
done

systemctl daemon-reload
# shellcheck disable=SC2086 # a list of unit names, split on purpose
systemctl enable $units >/dev/null

if [ -n "$NO_START" ]; then
    say "--no-start: units enabled for the next boot, nothing started now"
elif [ -z "$PORT_OK" ]; then
    say "not starting robotd until [bus] port is set; then: sudo systemctl restart robotd"
    [ -n "$HAS_PADD" ] && systemctl restart padd.service || true
    [ -n "$HAS_S10" ] && systemctl restart s10-pad.service || true
    [ -n "$HAS_BLE" ] && systemctl restart duck-ble.service || true
else
    # restart, not start: a re-install must run the binaries it just installed. robotd does not
    # move the robot on start (robotd-design.md §3.3).
    systemctl restart robotd.service
    [ -n "$HAS_PADD" ] && systemctl restart padd.service || true
    [ -n "$HAS_S10" ] && systemctl restart s10-pad.service || true
    [ -n "$HAS_BLE" ] && systemctl restart duck-ble.service || true
fi

cat <<EOF

Installed $VERSION.
  config        $CONFIG_DIR/robotd.toml        (servo port: ${port_now:-unset})
  calibration   $CONFIG_DIR/feetech-calibration.toml
  release       $INSTALL_DIR/current -> $(readlink "$INSTALL_DIR/current")
  policies      $( [ -n "$SET_ID" ] && echo "$POLICY_ROOT/current -> $(readlink "$POLICY_ROOT/current")" || echo "not touched (--no-policies)")
  units         $units   (updaterd and robot-boot-check masked)

Next (docs/策略与上机配置.md has the whole first-power-on sequence):
  sudo robotctl health            (or add yourself to the robot group: sudo usermod -aG robot \$USER, then log in again)
  journalctl -u robotd -f         robotd waits, retrying each second, until every servo, the IMU node
                                  and a complete calibration are there.
  sudo robotctl robot init        stand to the home pose (no policy needed). Relax: sudo robotctl robot relax --yes
EOF
enabled_now="$(policy_key "$STATE_DIR/robotd.toml" enabled)"
[ -n "$enabled_now" ] || enabled_now="$(policy_key "$CONFIG_DIR/robotd.toml" enabled)"
case "$enabled_now" in
    false) echo "  policy.enabled is false: robotd loads no policy. For standing/walking:"
           echo "                                  sudo robotctl configure   (policy.enabled -> true, save, restart)" ;;
    *)     echo "  policy.enabled is ${enabled_now:-unset (official default: true)}: robotd loads the set in $POLICY_ROOT/current at start."
           echo "                                  Nothing moves until robotctl robot init / robot enable." ;;
esac
