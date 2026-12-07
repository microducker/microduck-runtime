"""The rehearsal test matrix and its metrics, shared by the runtime harness and the training baseline.

A test is a schedule of events in simulated seconds, counted from the moment the policy took the
robot (robot.enable on the runtime side, first policy tick on the baseline side):

    ("move", vx, vy, vyaw)   the operator's twist from now on (robot.move, re-sent at 10 Hz)
    ("do", skill)            a one-shot: sit_toggle, ground_pick, kick_left, kick_right, roulade
    ("push", vx, vy)         add this to the trunk's world velocity (m/s), the training push
    ("end",)                 stop

`window` is the [start, end] of the steady-state window metrics are taken over.
"""
from __future__ import annotations

import math

import numpy as np

# Servo limits used for the "vs limit" columns. Torque: BAM M6 force limit vin*kt/R at the plant's
# voltage (printed by the plant, 0.978 Nm at 7.7 V). Speed: back-EMF no-load speed vin/kt.
KT = 0.6238

T_END = 22.0


def _walk(vx, vy, w):
    return {"events": [(0.0, "move", 0.0, 0.0, 0.0), (2.0, "move", vx, vy, w), (T_END, "end")],
            "window": (5.0, T_END), "cmd": (vx, vy, w)}


TESTS: dict[str, dict] = {
    "stand": {"events": [(0.0, "move", 0.0, 0.0, 0.0), (20.0, "end")], "window": (2.0, 20.0), "cmd": (0, 0, 0)},
    "fwd_0.15": _walk(0.15, 0, 0),
    "fwd_0.30": _walk(0.30, 0, 0),
    "back_0.15": _walk(-0.15, 0, 0),
    "back_0.30": _walk(-0.30, 0, 0),
    "left_0.15": _walk(0, 0.15, 0),
    "right_0.15": _walk(0, -0.15, 0),
    "turnL_0.5": _walk(0, 0, 0.5),
    "turnR_1.0": _walk(0, 0, -1.0),
    "fwd0.2_turn0.5": _walk(0.2, 0, 0.5),
    "start_stop": {"events": [(0.0, "move", 0, 0, 0)]
                   + [e for k in range(5) for e in ((2.0 + 4 * k, "move", 0.3, 0, 0), (4.0 + 4 * k, "move", 0, 0, 0))]
                   + [(24.0, "end")], "window": (2.0, 24.0), "cmd": None},
    "sit_stand": {"events": [(0.0, "move", 0, 0, 0), (2.0, "do", "sit_toggle"), (9.0, "do", "sit_toggle"), (16.0, "end")],
                  "window": (2.0, 16.0), "cmd": None},
    "ground_pick": {"events": [(0.0, "move", 0, 0, 0), (2.0, "do", "ground_pick"), (10.0, "end")],
                    "window": (2.0, 10.0), "cmd": None},
    "roulade": {"events": [(0.0, "move", 0, 0, 0), (2.0, "do", "roulade"), (10.0, "end")],
                "window": (2.0, 10.0), "cmd": None},
    "kick_left": {"events": [(0.0, "move", 0, 0, 0), (2.0, "do", "kick_left"), (8.0, "end")],
                  "window": (2.0, 8.0), "cmd": None},
    "kick_right": {"events": [(0.0, "move", 0, 0, 0), (2.0, "do", "kick_right"), (8.0, "end")],
                   "window": (2.0, 8.0), "cmd": None},
    "push": {"events": [(0.0, "move", 0, 0, 0), (3.0, "push", 0.0, 0.3), (8.0, "push", 0.0, 0.6),
                        (13.0, "push", 0.6, 0.0), (18.0, "push", 0.0, 1.0), (24.0, "end")],
             "window": (2.0, 24.0), "cmd": None},
    # 2026-12-04: the robot fell backwards, got up, then fell back over. Two hard backward
    # shoves, each followed by 8 s to get up and settle.
    "push_back": {"events": [(0.0, "move", 0, 0, 0), (3.0, "push", -1.2, 0.0), (11.0, "push", -1.2, 0.0),
                             (19.0, "end")],
                  "window": (2.0, 19.0), "cmd": None},
}

QUICK = ["stand", "fwd_0.15", "turnL_0.5", "sit_stand"]


def metrics(records: list[dict], test: dict, t0: float, force_limit: float, vin: float) -> dict:
    """Numbers from the plant's own ground truth, `records` starting at policy take-over `t0`."""
    t = np.array([r["t"] for r in records]) - t0
    keep = t >= 0
    t = t[keep]
    R = [r for r, k in zip(records, keep) if k]
    if len(R) < 5:
        return {"error": "no data"}
    tilt = np.array([r["tilt"] for r in R])
    z = np.array([r["pos"][2] for r in R])
    vb = np.array([r["v_b"] for r in R])
    wb = np.array([r["w_b"] for r in R])
    tau = np.abs(np.array([r["tau"] for r in R]))
    qv = np.abs(np.array([r["qvel"] for r in R]))
    yaw = np.unwrap(np.array([r["yaw"] for r in R]))
    pos = np.array([r["pos"] for r in R])
    fallen = tilt > 60.0  # robotd's fall verdict: gravity z > -0.5 (deploy/robotd.toml [safety])
    fall_idx = np.argmax(fallen) if fallen.any() else None
    out = {
        "fell": bool(fallen.any()),
        "t_fall": float(t[fall_idx]) if fall_idx is not None else None,
        "fallen_frac": float(fallen.mean()),
        "end_upright": bool(tilt[-25:].max() < 30.0 and z[-25:].mean() > 0.09),
        "z_mean": float(z.mean()), "z_std": float(z.std()), "z_min": float(z.min()),
        "tilt_mean": float(tilt.mean()), "tilt_max": float(tilt.max()),
        "tau_max": float(tau.max()), "tau_max_joint": int(tau.max(0).argmax()),
        "tau_sat_frac": float((tau > 0.95 * force_limit).mean()),
        "qvel_max": float(qv.max()), "qvel_max_joint": int(qv.max(0).argmax()),
        "qvel_noload": vin / KT,
    }
    if fall_idx is not None:
        ok = (tilt < 20.0) & (z > 0.10)
        rec = None
        for j in range(fall_idx, len(ok) - 25):
            if ok[j:j + 25].all():
                rec = float(t[j] - t[fall_idx])
                break
        out["t_recover"] = rec
    # Steady-state window.
    w0, w1 = test["window"]
    win = (t >= w0) & (t <= w1)
    if win.sum() > 5:
        out["win_tilt_mean"] = float(tilt[win].mean())
        out["win_z_mean"] = float(z[win].mean())
        out["win_z_std"] = float(z[win].std())
        cmd = test.get("cmd")
        if cmd is not None:
            vx, vy, wz = cmd
            err_lin = np.linalg.norm(vb[win, :2] - np.array([vx, vy]), axis=1)
            err_yaw = np.abs(wb[win, 2] - wz)
            up = tilt[win] < 30.0
            out["v_mean"] = [float(vb[win, 0].mean()), float(vb[win, 1].mean()), float(wb[win, 2].mean())]
            out["err_lin_step"] = float(err_lin.mean())
            out["err_yaw_step"] = float(err_yaw.mean())
            # From displacement, each step projected on the heading at that step: what an
            # operator would call "how fast it walked forward / sideways", immune to the slow turn.
            ii = np.where(win)[0]
            d = np.diff(pos[ii, :2], axis=0)
            hd = yaw[ii[:-1]]
            fwd = np.cos(hd) * d[:, 0] + np.sin(hd) * d[:, 1]
            side = -np.sin(hd) * d[:, 0] + np.cos(hd) * d[:, 1]
            dt = t[ii[-1]] - t[ii[0]]
            out["v_disp"] = [float(fwd.sum() / dt), float(side.sum() / dt), float((yaw[ii[-1]] - yaw[ii[0]]) / dt)]
            out["err_v_disp"] = float(np.hypot(out["v_disp"][0] - vx, out["v_disp"][1] - vy))
            out["err_w_disp"] = float(abs(out["v_disp"][2] - wz))
            out["upright_frac_win"] = float(up.mean())
    return out


def roll_pitch(records):
    """Accumulated trunk pitch rotation (deg) from the body-frame gyro, for the roulade."""
    wy = np.array([r["w_b"][1] for r in records])
    return float(np.degrees(np.sum(wy) * 0.02))
