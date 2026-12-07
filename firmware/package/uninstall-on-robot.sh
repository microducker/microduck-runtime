#!/usr/bin/env bash
# Remove what install-on-robot.sh installed.
#
#   sudo ./uninstall-on-robot.sh
#
# Removes only what carries this package's marker: our units, our release directories, the
# /opt/robot/daemon/current link when it points at one of them, our policy sets under
# /opt/robot/policies/releases and that tree's current link when it points at one of them (a set
# the installer displaced with --replace-policies gets current back), the robotctl link, and the
# masks on updaterd/robot-boot-check. It never removes per-robot data — /etc/robot/ and
# /var/lib/robot/ are listed at the end for you to keep or delete — nor the `robot` group or the
# `padd` user, which other files may already be owned by.
set -euo pipefail

MARK="microduck-runtime"
OLD_MARK="microduck-ds3566"     # packages before 2026-12-06 marked theirs with this: still ours
INSTALL_DIR=/opt/robot/daemon
POLICY_ROOT=/opt/robot/policies
POLICY_PREVIOUS="$POLICY_ROOT/.$MARK-previous"
[ -f "$POLICY_PREVIOUS" ] || [ ! -f "$POLICY_ROOT/.$OLD_MARK-previous" ] || POLICY_PREVIOUS="$POLICY_ROOT/.$OLD_MARK-previous"
ours() { [ -f "$1/.$MARK" ] || [ -f "$1/.$OLD_MARK" ]; }
ours_unit() { grep -qE "$MARK|$OLD_MARK" "$1"; }
UNIT_DIR=/etc/systemd/system
MASKED_UNITS="updaterd.service robot-boot-check.service robot-boot-check.timer"

say()  { printf '==> %s\n' "$*"; }
warn() { printf 'warning: %s\n' "$*" >&2; }
die()  { printf 'error: %s\n' "$*" >&2; exit 1; }

[ "$(id -u)" = 0 ] || die "run as root: sudo $0"
[ $# -eq 0 ] || die "no arguments expected"

reload=""
for unit in duck-ble.service s10-pad.service padd.service robotd.service; do
    f="$UNIT_DIR/$unit"
    [ -f "$f" ] || continue
    if ours_unit "$f"; then
        say "stopping and removing $unit"
        systemctl disable --now "$unit" >/dev/null 2>&1 || warn "could not stop $unit"
        rm -f "$f"
        reload=1
    else
        warn "leaving $f: not installed by this package"
    fi
done
for t in duck-drive duck-record pad-pair; do
    [ "$(readlink "/usr/local/bin/$t" 2>/dev/null)" = "/opt/robot/tools/$t.py" ] || [ "$(readlink "/usr/local/bin/$t" 2>/dev/null)" = "/opt/robot/tools/$t.sh" ] && rm -f "/usr/local/bin/$t"
done
rm -rf /opt/robot/tools
for dir in /opt/robot/ble /opt/robot/s10; do
    if [ -d "$dir" ] && [ ! -f "$UNIT_DIR/s10-pad.service" ] && [ ! -f "$UNIT_DIR/duck-ble.service" ] \
        && { [ -f "$dir/.$MARK" ] || [ -f "$dir/s10-pad.py" ]; }; then
        say "removing the Bluetooth services ($dir; the remembered S10 and paired phones stay)"
        rm -rf "$dir"
        rm -f /etc/modules-load.d/microduck-s10-pad.conf
    fi
done
if [ -f /etc/udev/rules.d/70-robot-pad-hidraw.rules ] && [ ! -f "$UNIT_DIR/padd.service" ]; then
    rm -f /etc/udev/rules.d/70-robot-pad-hidraw.rules
fi

for unit in $MASKED_UNITS; do
    if [ "$(readlink "$UNIT_DIR/$unit" 2>/dev/null || true)" = /dev/null ]; then
        systemctl unmask "$unit" >/dev/null 2>&1 || warn "could not unmask $unit"
        say "unmasked $unit"
        reload=1
    fi
done
[ -z "$reload" ] || systemctl daemon-reload

if [ -L /usr/local/bin/robotctl ] && [ "$(readlink /usr/local/bin/robotctl)" = "$INSTALL_DIR/current/bin/robotctl" ]; then
    live="$(readlink -f "$INSTALL_DIR/current" 2>/dev/null || true)"
    if [ -z "$live" ] || ours "$live"; then
        rm -f /usr/local/bin/robotctl
    fi
fi

if [ -L "$INSTALL_DIR/current" ]; then
    live="$(readlink -f "$INSTALL_DIR/current" 2>/dev/null || true)"
    if [ -n "$live" ] && ours "$live"; then
        rm -f "$INSTALL_DIR/current"
        say "removed $INSTALL_DIR/current"
    else
        warn "leaving $INSTALL_DIR/current: it does not point at a release this package installed"
    fi
fi

for dir in "$INSTALL_DIR"/releases/*/; do
    [ -d "$dir" ] || continue
    dir="${dir%/}"
    if ours "$dir"; then
        rm -rf -- "$dir"
        say "removed $dir"
    fi
done
rmdir "$INSTALL_DIR/releases" "$INSTALL_DIR" 2>/dev/null || true

# The policy set: only directories carrying our marker, and `current` only while it points at one
# of them. A set we displaced with --replace-policies gets `current` back.
if [ -L "$POLICY_ROOT/current" ]; then
    live="$(readlink -f "$POLICY_ROOT/current" 2>/dev/null || true)"
    if [ -n "$live" ] && ours "$live"; then
        rm -f "$POLICY_ROOT/current"
        say "removed $POLICY_ROOT/current"
        prev="$(cat "$POLICY_PREVIOUS" 2>/dev/null || true)"
        case "$prev" in
            "") ;;
            /*|*..*) warn "not restoring $POLICY_ROOT/current to '$prev' (recorded in $POLICY_PREVIOUS): not a path under $POLICY_ROOT" ;;
            current.*)
                if [ -d "$POLICY_ROOT/$prev" ] && [ ! -L "$POLICY_ROOT/$prev" ]; then
                    mv "$POLICY_ROOT/$prev" "$POLICY_ROOT/current"
                    say "restored the policy set that was at $POLICY_ROOT/current before this package"
                else
                    warn "$POLICY_ROOT/$prev is gone; $POLICY_ROOT/current left absent"
                fi ;;
            *)
                if [ -d "$POLICY_ROOT/$prev" ]; then
                    ln -sfn "$prev" "$POLICY_ROOT/current"
                    say "restored $POLICY_ROOT/current -> $prev (the set this package had replaced)"
                else
                    warn "$POLICY_ROOT/$prev is gone; $POLICY_ROOT/current left absent"
                fi ;;
        esac
        rm -f "$POLICY_PREVIOUS"
    else
        warn "leaving $POLICY_ROOT/current: it does not point at a policy set this package installed"
    fi
fi
for dir in "$POLICY_ROOT"/releases/*/; do
    [ -d "$dir" ] || continue
    dir="${dir%/}"
    if ours "$dir"; then
        rm -rf -- "$dir"
        say "removed $dir"
    fi
done
rmdir "$POLICY_ROOT/releases" "$POLICY_ROOT" /opt/robot 2>/dev/null || true

cat <<'EOF'

Done. Left in place on purpose (this robot's own data):
  /etc/robot/robotd.toml  /etc/robot/feetech-calibration.toml  /var/lib/robot/
  the `robot` group, the `padd` user and their /usr/lib/sysusers.d/*.conf
Delete them by hand if you really want them gone.
EOF
