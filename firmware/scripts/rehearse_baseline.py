"""Training-environment baseline: the same tests, the same plant, the policy run in-process the way
the training env runs it — no robotd.

    $TRAIN/.venv/bin/python scripts/rehearse_baseline.py --out build/rehearse/<run>/baseline [tests...]

Ideal controller = the training contract (microduck_rl @8d0db749):
  * observation = the env's own actor observation group (rehearse_plant), with `actions` = the raw
    previous policy output and the 13 command slots set the way training sets them
    ([twist(3), head(4), body(6)]; sitstand flag in vx; ground pick phase (cos, sin, 0));
  * target = home + 1.0 x action (JointPositionActionCfg.scale = 1.0 in every task cfg), no filter;
  * commands are steps (no EMA).
Skill scheduling (which network when, and for how long) mirrors robotd's controller
(robotd/src/control.rs) so the sequences are comparable: kick 0.5 s, roulade 1.0 s, ground pick
period 4.0 s ending at phase 0.7, sit: flag 1 for the 2.5 s settle then held, stand: flag 0 for 1.5 s.

`--emulate` knobs reproduce runtime post-processing offline (action scale, low-pass, scale
multiplier, command EMA), which is how a runtime-vs-training gap is attributed to a cause.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from rehearse_plant import RUNTIME_HOME, Plant  # noqa: E402
from rehearse_tests import QUICK, TESTS, metrics  # noqa: E402

HEAD = slice(5, 9)


class Ideal:
    def __init__(self, plant: Plant, policies: dict, scale=1.0, legs_lp=None, head_lp=None,
                 scale_mult=1.0, cmd_alpha=1.0, kick_s=0.5, roulade_s=1.0, gp_period=4.0,
                 gp_end=0.7, sit_ramp=2.5, rise_s=1.5, sit_head=None):
        import onnxruntime as ort

        self.p = plant
        self.sess = {k: ort.InferenceSession(str(v), providers=["CPUExecutionProvider"]) for k, v in policies.items()}
        self.scale, self.legs_lp, self.head_lp, self.mult = scale, legs_lp, head_lp, scale_mult
        self.cmd_alpha = cmd_alpha
        self.kick_s, self.roulade_s, self.gp_period, self.gp_end = kick_s, roulade_s, gp_period, gp_end
        self.sit_ramp, self.rise_s = sit_ramp, rise_s
        # A constant head command (neck, head_pitch, yaw, roll) while in the seat: what robotd's
        # idle look-around feeds the sitstand network (its head slots are live in training).
        self.sit_head = np.array(sit_head) if sit_head is not None else None
        self.last = np.zeros(14, dtype=np.float32)
        self.prev = None
        self.twist_target = np.zeros(3)
        self.twist = np.zeros(3)
        self.skill = None  # (name, remaining)
        self.gp = None
        self.sit = "up"  # up | sitting | rising
        self.sit_t = 0.0
        self.labels = []

    def do(self, name):
        if name == "sit_toggle":
            if self.sit == "up":
                self.sit, self.sit_t = "sitting", self.sit_ramp
            elif self.sit == "sitting" and self.sit_t <= 0:
                self.sit, self.sit_t = "rising", self.rise_s
        elif name == "ground_pick":
            self.gp = 0.0
        elif name in ("kick_left", "kick_right"):
            self.skill = [name, self.kick_s]
        elif name == "roulade":
            self.skill = [name, self.roulade_s]

    def step(self, dt=0.02):
        if self.skill and self.skill[1] <= 0:
            self.skill = None
        if self.sit == "rising" and self.sit_t <= 0:
            self.sit = "up"
        self.twist += self.cmd_alpha * (self.twist_target - self.twist)
        cmd = np.zeros(13)
        scale = self.scale * self.mult
        if self.skill:
            net = self.skill[0]
        elif self.gp is not None:
            a = 2 * math.pi * self.gp
            cmd[0:3] = [math.cos(a), math.sin(a), 0.0]
            net = "ground_pick"
            scale = 1.0 * self.mult  # ground_pick_action_scale x scale_mult (control.rs:808)
        elif self.sit == "sitting":
            cmd[0] = 1.0
            if self.sit_head is not None:
                cmd[3:7] = self.sit_head
            net, scale = "sitstand", 1.0 * self.mult
        elif self.sit == "rising":
            net, scale = "sitstand", 1.0 * self.mult
        else:
            cmd[0:3] = self.twist
            net = "walk"
        o = self.p.last_obs.copy()
        s = self.p.obs_slice
        o[s["actions"]] = self.last
        o[48:61] = cmd
        act = self.sess[net].run(None, {self.sess[net].get_inputs()[0].name: o[None, :].astype(np.float32)})[0][0]
        self.last = act.astype(np.float32)
        tgt = RUNTIME_HOME.copy()
        tgt[self.p.wire_of_action] += scale * act
        if self.prev is not None:
            if self.head_lp is not None:
                tgt[HEAD] = self.head_lp * tgt[HEAD] + (1 - self.head_lp) * self.prev[HEAD]
            if self.legs_lp is not None:
                legs = [j for j in range(15) if not (5 <= j <= 9)]
                tgt[legs] = self.legs_lp * tgt[legs] + (1 - self.legs_lp) * self.prev[legs]
        self.prev = tgt.copy()
        self.labels.append(net)
        self.p.set_targets(tgt)
        self.p.tick()
        if self.gp is not None:
            self.gp += dt / self.gp_period
            if self.gp >= self.gp_end:
                self.gp = None
        if self.skill:
            self.skill[1] -= dt
        self.sit_t = max(0.0, self.sit_t - dt)


def run_test(plant: Plant, policies: dict, name: str, knobs: dict) -> dict:
    test = TESTS[name]
    plant.reset()
    plant.released = True
    plant.label = name
    ctl = Ideal(plant, policies, **knobs)
    events = sorted(test["events"], key=lambda e: e[0])
    i = 0
    t = 0.0
    end = events[-1][0]
    while t < end - 1e-9:
        while i < len(events) and events[i][0] <= t + 1e-9:
            e = events[i]
            if e[1] == "move":
                ctl.twist_target = np.array(e[2:5], dtype=float)
            elif e[1] == "do":
                ctl.do(e[2])
            elif e[1] == "push":
                plant.push(e[2], e[3])
            i += 1
        ctl.step()
        t += plant.dt
    m = metrics(plant.records, test, 0.0, plant.force_limit, plant.vin)
    m["nets"] = sorted(set(ctl.labels))
    return m, plant.records


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("tests", nargs="*")
    ap.add_argument("--out", required=True)
    ap.add_argument("--policies", default=str(Path(__file__).resolve().parents[1] / "build/rehearse/policies"))
    ap.add_argument("--task", default="Mjlab-VelStand-Flat-Backlash-MicroDuck")
    ap.add_argument("--vin", type=float, default=7.7)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--emulate", default="{}", help='JSON knobs, e.g. {"scale":0.9,"legs_lp":0.7,"head_lp":0.5}')
    ap.add_argument("--save-records", action="store_true")
    a = ap.parse_args()
    names = a.tests or list(TESTS)
    if names == ["quick"]:
        names = QUICK
    P = Path(a.policies)
    policies = {"walk": P / "velstand.onnx", "sitstand": P / "alpha_sitstand.onnx",
                "ground_pick": P / "alpha_ground_pick.onnx", "kick_left": P / "ball_kick_left.onnx",
                "kick_right": P / "ball_kick_right.onnx", "roulade": P / "roulade.onnx"}
    knobs = json.loads(a.emulate)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    plant = Plant(task=a.task, seed=a.seed, vin=a.vin)
    results = {}
    for n in names:
        m, rec = run_test(plant, policies, n, knobs)
        results[n] = m
        print(f"[baseline {knobs or 'ideal'}] {n}: " + json.dumps({k: m.get(k) for k in
              ("fell", "t_fall", "end_upright", "v_disp", "err_lin_step", "err_yaw_step", "win_z_mean", "tilt_max", "tau_max")}), flush=True)
        if a.save_records:
            (out / f"{n}.records.json").write_text(json.dumps(rec))
    (out / "results.json").write_text(json.dumps({"knobs": knobs, "task": a.task, "vin": a.vin,
                                                  "seed": a.seed, "results": results}, indent=1))


if __name__ == "__main__":
    main()
