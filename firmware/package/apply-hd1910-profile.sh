#!/bin/sh
# Put this robot on the HD1910 settings validated on the robot up to 2026-12-06, in one step.
#
#   sudo ./apply-hd1910-profile.sh            # back up, write, restart robotd, check the header
#   sudo ./apply-hd1910-profile.sh --check    # only check what robotd is running with now
#   sudo ./apply-hd1910-profile.sh --enable-policies   # also turn [policy] enabled on (stand, walk...)
#
# What it writes (base layer /etc/robot/robotd.toml) and why, briefly:
#   [bus]    feetech_kp 5, feetech_kd 0             what every policy was trained with
#            feetech_kp_boost 6                     the roulade only (gain_ratio 1.2 in the set): rolls at P 6, stalls at P 5
#            feetech_goal_clears_torque_speed false tested 12-01/12-05, clearing did not help
#   [policy] action_scale / standing_* 1.0          the training contract
#            legs/head low-pass 0.7 / 0.5           the user's W7 settings
#            voltage_adapt true at 7.4 V            the user's W7 settings
#            walk_standing_scale 0.7                stops the standing oscillation (W7)
#            stand_for_rising_only true             alpha_stand gets the robot up, velstand stands and walks
#            skill_lowpass false                    roulade / kicks on raw targets (rolls over that way)
#            sitstand_rise = the set's alpha_sitstand  the old sitstand stands up (well, on the robot)
#            sitstand = the retrained sitstand shipped next to this script (alpha_sitstand_rbb1499.onnx,
#                       12-06: sits down without throwing its head), copied to /var/lib/robot/policies/local;
#                       written into the config rather than loaded live, so it works with policies off too
# policy.enabled is left alone unless --enable-policies is given (a fresh install has it off).
# It deletes the same keys from the user layer /var/lib/robot/robotd.toml (which would override
# them), plus test leftovers: stand/walk/sitstand path overrides, obs_*_alpha, feetech_torque_limit,
# feetech_imu_separate_read. policy.enabled and everything else stay as they are. Both files are
# backed up next to themselves first. Nothing is written to any servo's EEPROM.
set -eu
HERE="$(cd "$(dirname "$0")" && pwd)"
BASE="${ROBOTD_CONFIG:-/etc/robot/robotd.toml}"
USER_LAYER="${ROBOTD_USER_CONFIG:-/var/lib/robot/robotd.toml}"
MEASURE="${ROBOTD_MEASURE_DIR:-/var/lib/robot/measure}"
die() { echo "error: $*" >&2; exit 1; }
command -v python3 >/dev/null 2>&1 || die "needs python3"

check() {
    name="profile-check-$(date +%Y%m%d-%H%M%S)"
    if ! "$HERE/duck-record.sh" run "$name" 1 >/dev/null 2>&1; then
        # robotd records only once the servo bus is open: say why it is not, from its own log.
        echo "cannot check yet: robotd has not opened the servo bus, so it records nothing."
        echo "the settings above are written; what robotd last said about the bus:"
        journalctl -u robotd -n 80 --no-pager -o cat 2>/dev/null | grep -E "ERROR|WARN" | tail -n 3 | cut -c1-400
        echo "fix that (calibration, servo port, servo power), then re-run: $0 --check"
        return 1
    fi
    python3 - "$MEASURE/$name.jsonl" <<'EOF'
import json, os, sys
h = json.loads(open(sys.argv[1]).readline())["header"]
bus, pol = h.get("bus", {}), h.get("policy", {})
want = [
    ("bus.feetech_kp", bus.get("feetech_kp"), 5),
    ("bus.feetech_kd", bus.get("feetech_kd"), 0),
    ("bus.feetech_kp_boost", bus.get("feetech_kp_boost"), 6),
    ("bus.feetech_goal_clears_torque_speed", bus.get("feetech_goal_clears_torque_speed"), False),
    ("policy.action_scale", pol.get("action_scale"), 1.0),
    ("policy.standing_action_scale", pol.get("standing_action_scale"), 1.0),
    ("policy.standing_gain_ratio", pol.get("standing_gain_ratio"), 1.0),
    ("policy.legs_lowpass", pol.get("legs_lowpass"), 0.7),
    ("policy.head_lowpass", pol.get("head_lowpass"), 0.5),
    ("policy.voltage_adapt", pol.get("voltage_adapt"), True),
    ("policy.walk_standing_scale", pol.get("walk_standing_scale"), 0.7),
    ("policy.stand_for_rising_only", pol.get("stand_for_rising_only"), True),
    ("policy.skill_lowpass", pol.get("skill_lowpass"), False),
    ("policy.sitstand_rise", pol.get("sitstand_rise"), "/opt/robot/policies/current/alpha_sitstand.onnx"),
]
if os.environ.get("WANT_ENABLED") == "1":
    want.append(("policy.enabled", pol.get("enabled"), True))
bad = [w for w in want if w[1] != w[2]]
stand = pol.get("stand") or ""
walk = pol.get("walk") or ""
roulade = [s for s in pol.get("skills", []) if s.get("name") == "roulade"]
if not stand.endswith("/alpha_stand.onnx"):
    bad.append(("policy.stand", stand or None, ".../alpha_stand.onnx"))
sit = pol.get("sitstand") or ""
if sit != "/var/lib/robot/policies/local/sitstand-rbb1499/alpha_sitstand.onnx":
    bad.append(("policy.sitstand", sit or None, "/var/lib/robot/policies/local/sitstand-rbb1499/alpha_sitstand.onnx"))
if not walk.startswith("/opt/robot/policies/current/"):
    bad.append(("policy.walk", walk, "/opt/robot/policies/current/velstand.onnx"))
if not roulade or roulade[0].get("gain_ratio") != 1.2:
    bad.append(("policy.skills[roulade].gain_ratio", roulade[0].get("gain_ratio") if roulade else None, 1.2))
for k, got, exp in want:
    print(f"  {k:42} {got!r}")
print(f"  {'policy.stand':42} {stand}")
print(f"  {'policy.walk':42} {walk}")
print(f"  {'policy.sitstand':42} {sit}")
print(f"  {'policy.enabled':42} {pol.get('enabled')!r}")
if bad:
    print("\nNOT OK:")
    for k, got, exp in bad:
        print(f"  {k}: is {got!r}, should be {exp!r}")
    sys.exit(1)
print("\nOK: robotd is running the HD1910 profile.")
if pol.get("enabled") is False:
    print("NOTE: [policy] enabled = false: the models are installed but not running (no standing or walking).\n"
          "      Turn them on with:  sudo ./apply-hd1910-profile.sh --enable-policies   (or sudo robotctl configure)")
EOF
}

ENABLE=""
case "${1:-}" in
    --check) check; exit $? ;;
    --enable-policies) ENABLE=1 ;;
    "") ;;
    *) die "unknown argument: $1 (use --check or --enable-policies)" ;;
esac
[ "$(id -u)" -eq 0 ] || die "run with sudo"
[ -f "$BASE" ] || die "no $BASE: install the package first"

stamp="$(date +%Y%m%d-%H%M%S)"
cp -p "$BASE" "$BASE.bak-$stamp"
[ -f "$USER_LAYER" ] && cp -p "$USER_LAYER" "$USER_LAYER.bak-$stamp"
echo "backed up: $BASE.bak-$stamp${USER_LAYER:+ and $USER_LAYER.bak-$stamp}"

# The retrained sitstand goes in place before the config names it, so robotd never looks for a
# file that is not there yet.
SIT=/var/lib/robot/policies/local/sitstand-rbb1499/alpha_sitstand.onnx
install -D -m 0644 "$HERE/alpha_sitstand_rbb1499.onnx" "$SIT"

ENABLE="$ENABLE" python3 - "$BASE" "$USER_LAYER" <<'EOF'
import os, re, sys
base, user = sys.argv[1], sys.argv[2]
SET = {
    "bus": [("feetech_kp", "5"), ("feetech_kd", "0"), ("feetech_kp_boost", "6"),
            ("feetech_goal_clears_torque_speed", "false")],
    "policy": [("action_scale", "1.0"), ("standing_action_scale", "1.0"), ("standing_gain_ratio", "1.0"),
               ("legs_lowpass", "0.7"), ("head_lowpass", "0.5"), ("voltage_adapt", "true"),
               ("nominal_voltage", "7.4"), ("walk_standing_scale", "0.7"),
               ("stand_for_rising_only", "true"), ("skill_lowpass", "false"),
               # robotd loads no standing network by default; stand_for_rising_only needs one.
               ("stand", '"/opt/robot/policies/current/alpha_stand.onnx"'),
               ("sitstand_rise", '"/opt/robot/policies/current/alpha_sitstand.onnx"'),
               ("sitstand", '"/var/lib/robot/policies/local/sitstand-rbb1499/alpha_sitstand.onnx"')],
}
if os.environ.get("ENABLE") == "1":
    SET["policy"].append(("enabled", "true"))
DROP = {
    "bus": {"feetech_torque_limit", "feetech_imu_separate_read"},
    "policy": {"walk", "obs_gyro_alpha", "obs_vel_alpha"},
}
HEADER = re.compile(r"^\s*\[([A-Za-z0-9_.]+)\]\s*(#.*)?$")
KEY = re.compile(r"^\s*([A-Za-z0-9_]+)\s*=")

def edit(path, set_keys, drop_keys):
    lines = open(path).read().splitlines() if os.path.exists(path) else []
    out, section, seen = [], None, {s: set() for s in set_keys}
    for line in lines:
        m = HEADER.match(line)
        if m:
            # before leaving a section, append the keys it did not have
            if section in set_keys:
                out += [f"{k} = {v}" for k, v in set_keys[section] if k not in seen[section]]
                seen[section] = {k for k, _ in set_keys[section]}
            section = m.group(1)
            out.append(line)
            continue
        k = KEY.match(line)
        if k and section is not None:
            key = k.group(1)
            if key in drop_keys.get(section, ()):
                continue
            if section in set_keys:
                vals = dict(set_keys[section])
                if key in vals:
                    if key not in seen[section]:
                        out.append(f"{key} = {vals[key]}")
                        seen[section].add(key)
                    continue
        out.append(line)
    if section in set_keys:
        out += [f"{k} = {v}" for k, v in set_keys[section] if k not in seen[section]]
        seen[section] = {k for k, _ in set_keys[section]}
    for s, kv in set_keys.items():
        missing = [f"{k} = {v}" for k, v in kv if k not in seen[s]]
        if missing:
            out += ["", f"[{s}]"] + missing
    tmp = path + ".tmp"
    open(tmp, "w").write("\n".join(out) + "\n")
    os.chmod(tmp, os.stat(path).st_mode if os.path.exists(path) else 0o644)
    os.replace(tmp, path)

edit(base, SET, DROP)
if os.path.exists(user):
    every = {s: {k for k, _ in kv} | DROP.get(s, set()) for s, kv in SET.items()}
    edit(user, {}, every)
print(f"wrote {base}; cleared the same keys from {user}")
EOF

# No `robotctl policy reset` here: resetting a slot puts it back to the policy set's default,
# and the set has no stand, so it would empty the stand this file just named until the next restart.
systemctl restart robotd
sleep 4
echo "checking what robotd runs with:"
WANT_ENABLED="$ENABLE" check
