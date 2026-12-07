"""Runtime-in-the-loop harness: robotd (built from build/src) driving the rehearsal plant.

    $TRAIN/.venv/bin/python scripts/rehearse_run.py --config A --out build/rehearse/<run>/A [tests...]

Per test: reset the plant (home pose, held) -> start robotd with this config's robotd.toml ->
`robotctl robot enable` -> play the schedule in *simulated* seconds -> dump the plant's ground
truth -> stop robotd. The operator side uses only what a person without a gamepad has:
  * `robotctl --robot-socket S robot enable`             (hand the robot to the policy)
  * `robotctl --robot-socket S robot do <skill>`         (sit_toggle, ground_pick, kick_*, roulade)
  * robot.move {vx,vy,vyaw} JSON-RPC on the same socket, re-sent every 0.1 s — robotctl has no
    twist subcommand; this is the call the console/pad clients make (`scripts/duck-sim drive` too).
  * `robotctl --robot-socket S health` at the end, for the loop rate.
"""
from __future__ import annotations

import argparse
import json
import os
import signal
import socket
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from rehearse_tests import QUICK, TESTS, metrics  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
REH = ROOT / "build" / "rehearse"

# [policy] overrides per configuration. Everything not named is robotd's built-in default
# (deploy/robotd.toml; control.rs Tuning::default: action_scale 0.9, legs 0.7, head 0.5,
# voltage_adapt true at nominal 7.4 V, gain 200, standing_gain_ratio 0.8).
CONFIGS = {
    "A": {},
    "B": {"action_scale": 1.0, "legs_lowpass": 1.0, "head_lowpass": 1.0},
    "C": {"action_scale": 1.0, "legs_lowpass": 1.0, "head_lowpass": 1.0, "voltage_adapt": False},
    "D": {"voltage_adapt": False},
    "E": {"action_scale": 1.0, "legs_lowpass": 1.0, "head_lowpass": 1.0, "voltage_adapt": False,
          "idle.enabled": False},
    # robotd reads the set's manifest only from /opt/robot/policies/current, which a rehearsal does
    # not have, so A-E run the kicks and roulade on the built-in windows (0.5 s, 1.0 s chained).
    # M is C with the windows our manifest declares, written out as [[policy.skill]] entries.
    "M": {"action_scale": 1.0, "legs_lowpass": 1.0, "head_lowpass": 1.0, "voltage_adapt": False,
          "_manifest_skills": True},
    # W is M with the walking network scaled to 0.7 only while standing still (2026-12-04).
    "W": {"action_scale": 1.0, "legs_lowpass": 1.0, "head_lowpass": 1.0, "voltage_adapt": False,
          "walk_standing_scale": 0.7, "_manifest_skills": True},
    # WL is W with the board's 2026-12-04 evening settings: smoothing 0.7 / 0.5, voltage_adapt on.
    "WL": {"action_scale": 1.0, "legs_lowpass": 0.7, "head_lowpass": 0.5, "voltage_adapt": True,
           "walk_standing_scale": 0.7, "_manifest_skills": True},
    # WS is WL with alpha_stand in the stand slot, used only to get up (2026-12-05).
    "WS": {"action_scale": 1.0, "legs_lowpass": 0.7, "head_lowpass": 0.5, "voltage_adapt": True,
           "walk_standing_scale": 0.7, "_manifest_skills": True, "_stand_alpha": True,
           "stand_for_rising_only": True},
    # WR is WS with the skills off the low-pass and the roulade at its manifest gain ratio (2026-12-05).
    "WR": {"action_scale": 1.0, "legs_lowpass": 0.7, "head_lowpass": 0.5, "voltage_adapt": True,
           "walk_standing_scale": 0.7, "_manifest_skills": True, "_stand_alpha": True,
           "stand_for_rising_only": True, "skill_lowpass": False},
    # WT is WR with the rise on a network of its own: alpha_sitstand_old.onnx in the policy dir
    # (the set's sitstand) stands up, alpha_sitstand.onnx (the retrained one) sits (2026-12-06).
    "WT": {"action_scale": 1.0, "legs_lowpass": 0.7, "head_lowpass": 0.5, "voltage_adapt": True,
           "walk_standing_scale": 0.7, "_manifest_skills": True, "_stand_alpha": True,
           "stand_for_rising_only": True, "skill_lowpass": False, "_rise_old": True},
}
CONFIG_DOC = {
    "A": "official defaults (scale 0.9, legs LP 0.7, head LP 0.5, voltage_adapt on)",
    "B": "user proposal: scale 1.0, low-pass off (voltage_adapt left on)",
    "C": "training contract: scale 1.0, low-pass off, voltage_adapt off",
    "D": "official defaults but voltage_adapt off",
    "E": "C plus the idle look-around off ([idle] enabled = false)",
    "M": "C plus the kick / roulade windows from the set's manifest (REHEARSE_MANIFEST, default hd1910-m835)",
    "W": "M plus walk_standing_scale 0.7 (walking network scaled only while standing still)",
    "WL": "W plus legs/head low-pass 0.7/0.5 and voltage_adapt on (the board's settings)",
    "WS": "WL plus alpha_stand in the stand slot with stand_for_rising_only (it only gets the robot up)",
    "WR": "WS plus skill_lowpass false (roulade and kicks on raw targets)",
    "WT": "WR plus sitstand_rise = alpha_sitstand_old.onnx (rise on the old sitstand)",
}


class Plant:
    def __init__(self, port):
        s = socket.create_connection(("127.0.0.1", port), timeout=30)
        s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.f = s.makefile("rw")

    def call(self, op, **kw):
        self.f.write(json.dumps({"op": op, **kw}) + "\n")
        self.f.flush()
        r = json.loads(self.f.readline())
        if isinstance(r, dict) and r.get("error"):
            raise RuntimeError(r["error"])
        return r


class Rpc:
    def __init__(self, path):
        self.s = socket.socket(socket.AF_UNIX)
        self.s.connect(str(path))
        self.f = self.s.makefile("rw")

    def call(self, method, params=None, id_=1):
        self.f.write(json.dumps({"jsonrpc": "2.0", "id": id_, "method": method, "params": params or {}}) + "\n")
        self.f.flush()
        while True:
            r = json.loads(self.f.readline())
            if r.get("id") == id_:
                return r.get("result", r)

    def notify(self, method, params):
        self.f.write(json.dumps({"jsonrpc": "2.0", "method": method, "params": params}) + "\n")
        self.f.flush()


def write_toml(path: Path, overrides: dict, policies: Path):
    lines = ["[policy]", "enabled = true",
             f'walk = "{policies}/velstand.onnx"', 'stand = "none"',
             f'sitstand = "{policies}/alpha_sitstand.onnx"',
             f'ground_pick = "{policies}/alpha_ground_pick.onnx"',
             f'kick_left = "{policies}/ball_kick_left.onnx"',
             f'kick_right = "{policies}/ball_kick_right.onnx"',
             f'roulade = "{policies}/roulade.onnx"']
    val = lambda v: str(v).lower() if isinstance(v, bool) else json.dumps(v)  # noqa: E731
    sections: dict[str, list[str]] = {"audio": ["enabled = false"],
                                      "emotions": [f'dir = "{ROOT}/build/src/robotd/emotions"']}
    skills: list[str] = []
    if overrides.get("_stand_alpha"):
        lines[lines.index('stand = "none"')] = f'stand = "{policies}/alpha_stand.onnx"'
    for k, v in overrides.items():
        if k == "_stand_alpha":
            continue
        if k == "_rise_old":
            lines.append(f'sitstand_rise = "{policies}/alpha_sitstand_old.onnx"')
            continue
        if k == "_manifest_skills":
            mf = os.environ.get("REHEARSE_MANIFEST") or str(ROOT / "policies" / "hd1910-m835" / "manifest.json")
            manifest = json.loads(Path(mf).read_text())
            for e in manifest["policies"]:
                if e.get("kind") != "episodic" or e["command"].get("encoding") != "constant":
                    continue
                skills += ["", "[[policy.skill]]", f'name = "{e.get("name") or e["file"][:-5]}"',
                           f'path = "{policies}/{e["file"]}"', f'duration = {float(e["duration_s"])}',
                           f'chain = {val(bool(e.get("chain", False)))}']
                if e.get("gain_ratio") is not None:
                    skills += ["[policy.skill.params]", f'gain_ratio = {float(e["gain_ratio"])}']
        elif "." in k:  # "idle.enabled" -> [idle] enabled
            sec, key = k.split(".", 1)
            sections.setdefault(sec, []).append(f"{key} = {val(v)}")
        else:
            lines.append(f"{k} = {val(v)}")
    for sec, body in sections.items():
        lines += ["", f"[{sec}]", *body]
    lines += skills
    lines.append("")
    path.write_text("\n".join(lines))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("tests", nargs="*")
    ap.add_argument("--config", required=True)
    ap.add_argument("--extra", default="{}", help="JSON [policy] overrides on top of --config")
    ap.add_argument("--out", required=True)
    ap.add_argument("--port", type=int, default=7811)
    ap.add_argument("--bin", default=str(ROOT / "build/target-rehearse/release"))
    ap.add_argument("--policies", default=str(REH / "policies"))
    ap.add_argument("--ort", required=True)
    ap.add_argument("--vin", type=float, default=7.7, help="the plant's battery voltage (for the record)")
    a = ap.parse_args()
    names = a.tests or list(TESTS)
    if names == ["quick"]:
        names = QUICK
    overrides = dict(CONFIGS.get(a.config, {}))
    overrides.update(json.loads(a.extra))
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    run = out / "run"
    run.mkdir(exist_ok=True)
    toml = run / "robotd.toml"
    write_toml(toml, overrides, Path(a.policies))
    # A unix socket path is capped near 104 bytes on macOS: inside the run dir when it fits.
    sock = run / "r.sock"
    if len(str(sock)) > 100:
        sock = Path("/tmp") / f"rehearse-{os.getpid()}.sock"
    robotctl = [f"{a.bin}/robotctl", "--robot-socket", str(sock)]
    env = dict(os.environ, ORT_DYLIB_PATH=a.ort, RUST_LOG="warn")
    plant = Plant(a.port)
    results = {}
    for name in names:
        test = TESTS[name.split("#")[0]]  # "sit_stand#2": a repeat of sit_stand
        plant.call("reset", label=name)
        log = open(run / f"{name}.robotd.log", "w")
        proc = subprocess.Popen([f"{a.bin}/robotd", "--sim", f"127.0.0.1:{a.port}", "--params", str(toml),
                                 "--socket", str(sock)], stdout=log, stderr=subprocess.STDOUT, env=env)
        try:
            for _ in range(100):
                if sock.exists():
                    break
                time.sleep(0.1)
            time.sleep(1.5)
            en = subprocess.run(robotctl + ["robot", "enable"], capture_output=True, text=True, timeout=20)
            rpc = Rpc(sock)
            t_enable = plant.call("truth")["t"]
            # robot.enable from Limp is torque on + a 2 s (wall-clock) ramp to the home pose
            # (robotd/src/main.rs:136 HOME_RAMP, Bringup::Homing); the policy drives, and
            # robot.do is accepted, only once `homed` (robot.policies) is true. The schedule's
            # t = 0 is that moment, which is where the baseline's t = 0 is too.
            homed_wall = time.time()
            while not rpc.call("robot.policies").get("homed"):
                if time.time() - homed_wall > 30:
                    raise RuntimeError("robot never reported homed")
                time.sleep(0.02)
            t0 = plant.call("truth")["t"]
            ops_log = [("enable", t_enable, en.stdout.strip() + en.stderr.strip()), ("homed", t0, "")]
            events = sorted(test["events"], key=lambda e: e[0])
            i = 0
            twist = (0.0, 0.0, 0.0)
            last_send = 0.0
            end = events[-1][0]
            wall0 = time.time()
            while True:
                tr = plant.call("truth")
                t = tr["t"] - t0
                while i < len(events) and events[i][0] <= t:
                    e = events[i]
                    if e[1] == "move":
                        twist = tuple(e[2:5])
                        last_send = 0.0
                    elif e[1] == "do":
                        r = subprocess.run(robotctl + ["robot", "do", e[2]], capture_output=True, text=True, timeout=20)
                        ops_log.append(("do " + e[2], t, (r.stdout + r.stderr).strip()))
                    elif e[1] == "push":
                        plant.call("push", vx=e[2], vy=e[3])
                        ops_log.append(("push", t, e[2:4]))
                    i += 1
                if t >= end:
                    break
                now = time.time()
                if now - last_send > 0.1:
                    rpc.notify("robot.move", {"vx": twist[0], "vy": twist[1], "vyaw": twist[2]})
                    last_send = now
                if time.time() - wall0 > 6 * end + 60:
                    ops_log.append(("timeout", t, ""))
                    break
                time.sleep(0.01)
            health = subprocess.run(robotctl + ["health"], capture_output=True, text=True, timeout=20).stdout
            stats = plant.call("stats")
            recf = run / f"{name}.records.json"
            plant.call("dump", path=str(recf))
            records = json.loads(recf.read_text())
            m = metrics(records, test, t0, a.vin * 0.6238 / 4.9102, a.vin)
            m["t0"] = t0
            m["t_enable"] = t_enable
            m["ops"] = ops_log
            m["realtime"] = stats["ticks"] * 0.02 / max(stats["wall"], 1e-9)
            m["plant_step_ms_p95"] = stats["step_ms_p95"]
            m["gains_seen"] = stats["gains_seen"]
            m["health_loop"] = next((l.strip() for l in health.splitlines() if l.strip().startswith("loop")), "")
            results[name] = m
            print(f"[{a.config}] {name}: " + json.dumps({k: m.get(k) for k in
                  ("fell", "t_fall", "end_upright", "v_disp", "err_lin_step", "err_yaw_step", "win_z_mean",
                   "tilt_max", "tau_max", "realtime")}), flush=True)
        finally:
            proc.send_signal(signal.SIGTERM)
            try:
                proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                proc.kill()
            log.close()
            try:
                sock.unlink()
            except FileNotFoundError:
                pass
    (out / "results.json").write_text(json.dumps({"config": a.config, "doc": CONFIG_DOC.get(a.config, ""),
                                                  "overrides": overrides, "vin": a.vin, "results": results}, indent=1))


if __name__ == "__main__":
    main()
