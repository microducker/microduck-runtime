"""Contract check: replay what robotd did against the policy offline.

    $TRAIN/.venv/bin/python scripts/rehearse_replay.py <records.json> --scale S [--legs-lp a --head-lp b]
           [--mult m] [--cmd vx,vy,wz] [--onnx velstand.onnx]

The plant records, for every tick, the observation it served to robotd (`obs_in`) and the targets
robotd wrote back (`tgt`). For a configuration whose post-processing is invertible (known action
scale x voltage multiplier, known low-pass), robotd's raw policy output a_k can be recovered from
its targets:  tgt_k = lp*(home + s*a_k) + (1-lp)*tgt_{k-1}.  Feeding the policy the training-style
observation [served sensor blocks, a_{k-1}, command] must then reproduce a_k exactly if robotd's
observation equals the training one. Reported: max/mean |a_k(robotd) - a_k(replay)| per tick, and,
when they differ, which command block would have to be non-zero (solved by least squares on the
14-dim output is not identifiable, so instead the residual is shown with the command block zeroed
vs the head/body slots filled from the recovered values is left to the caller).
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from rehearse_plant import RUNTIME_HOME, WIRE_JOINTS  # noqa: E402

ACT = [i for i, n in enumerate(WIRE_JOINTS) if n != "mouth"]
HEAD = [5, 6, 7, 8]


def recover(tgt, prev, scale, legs_lp, head_lp):
    raw = np.array(tgt, dtype=float)
    if prev is not None:
        for j in range(15):
            lp = head_lp if j in HEAD else legs_lp
            if lp is not None and lp < 1.0:
                raw[j] = (tgt[j] - (1 - lp) * prev[j]) / lp
    return ((raw - RUNTIME_HOME) / scale)[ACT]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("records")
    ap.add_argument("--scale", type=float, default=1.0)
    ap.add_argument("--mult", type=float, default=1.0)
    ap.add_argument("--legs-lp", type=float, default=None)
    ap.add_argument("--head-lp", type=float, default=None)
    ap.add_argument("--cmd", default="0,0,0")
    ap.add_argument("--from-t", type=float, default=0.0)
    ap.add_argument("--to-t", type=float, default=1e9)
    ap.add_argument("--onnx", default=str(Path(__file__).resolve().parents[1] / "build/rehearse/policies/velstand.onnx"))
    a = ap.parse_args()
    import onnxruntime as ort

    sess = ort.InferenceSession(a.onnx, providers=["CPUExecutionProvider"])
    R = [r for r in json.loads(Path(a.records).read_text()) if r.get("released")]
    s = a.scale * a.mult
    cmd = np.array([float(x) for x in a.cmd.split(",")])
    acts, errs, rows = [], [], []
    prev_t = None
    for k, r in enumerate(R):
        ak = recover(r["tgt"], prev_t, s, a.legs_lp, a.head_lp)
        prev_t = r["tgt"]
        acts.append(ak)
    for k in range(1, len(R)):
        t = R[k]["t"]
        if not (a.from_t <= t <= a.to_t):
            continue
        o = np.array(R[k]["obs_in"], dtype=np.float32)
        o[34:48] = acts[k - 1]
        o[48:61] = 0.0
        o[48:51] = cmd
        pred = sess.run(None, {sess.get_inputs()[0].name: o[None]})[0][0]
        e = np.abs(pred - acts[k])
        errs.append(e.max())
        rows.append((t, e.max(), int(e.argmax())))
    errs = np.array(errs)
    print(f"ticks compared: {len(errs)}  max|da| {errs.max():.3e}  mean {errs.mean():.3e}  "
          f"median {np.median(errs):.3e}  frac>1e-3 {(errs > 1e-3).mean():.3f}")
    worst = sorted(rows, key=lambda x: -x[1])[:5]
    print("worst ticks (t, max|da|, action index):", [(round(w[0], 2), round(w[1], 4), w[2]) for w in worst])
    # Head targets relative to home over the run: idle-head activity shows up here.
    head = np.array([[R[k]["tgt"][j] - RUNTIME_HOME[j] for j in HEAD] for k in range(len(R))])
    print("head target offset from home, max abs per joint (neck, head_pitch, yaw, roll):",
          np.round(np.abs(head).max(0), 3).tolist())


if __name__ == "__main__":
    main()
