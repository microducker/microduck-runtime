"""Collect a rehearsal run into one table: build/rehearse/<run>/{baseline,A,B,...} -> summary.md/json.

    python3 scripts/rehearse_report.py build/rehearse/<run>
Metrics are recomputed from the saved per-tick records, so changing a metric needs no rerun.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from rehearse_tests import TESTS, metrics, roll_pitch  # noqa: E402

FORCE_LIMIT = 0.9781615622273244  # BAM M6 vin*kt/R at 7.7 V (printed by the plant)


def load(d: Path):
    res = json.loads((d / "results.json").read_text())
    out = {}
    for name in res["results"]:
        f = d / "run" / f"{name}.records.json"
        if not f.exists():
            f = d / f"{name}.records.json"
        if not f.exists():
            out[name] = res["results"][name]
            continue
        rec = json.loads(f.read_text())
        rec = [r for r in rec if r.get("released", True)]
        # t = 0 is when the policy took the robot: the runtime's `homed` moment (recorded by
        # rehearse_run.py), the first tick for the baseline.
        t0 = res["results"][name].get("t0", rec[0]["t"] - 0.02 if rec else 0.0)
        vin = res.get("vin", 7.7)
        m = metrics(rec, TESTS[name.split("#")[0]], t0, vin * 0.6238 / 4.9102, vin)
        if name.startswith("roulade"):
            m["pitch_rot_deg"] = roll_pitch(rec)
        for k in ("realtime", "ops", "health_loop", "nets"):
            if k in res["results"][name]:
                m[k] = res["results"][name][k]
        out[name] = m
    return res, out


def cell(m: dict, name: str) -> str:
    if "error" in m:
        return "n/a"
    s = "FELL@%.1fs" % m["t_fall"] if m["fell"] else "up"
    if m["fell"] and m.get("t_recover") is not None:
        s += "→up in %.1fs" % m["t_recover"]
    elif m["fell"] and m.get("end_upright"):
        s += "→up"
    t = TESTS[name]
    if t.get("cmd") is not None and "v_disp" in m:
        vx, vy, w = m["v_disp"]
        s += " v=(%.2f,%.2f,%.2f)" % (vx, vy, w)
    if name == "sit_stand":
        s += " zmin=%.3f" % m["z_min"]
    if name == "roulade":
        s += " rot=%.0f°" % m.get("pitch_rot_deg", 0)
    if name == "ground_pick":
        s += " zmin=%.3f" % m["z_min"]
    s += " tilt<=%.0f° τ=%.2f" % (m["tilt_max"], m["tau_max"])
    return s


def main():
    run = Path(sys.argv[1])
    cols = [d for d in ["baseline", "A", "B", "C", "D", "E", "F"] if (run / d / "results.json").exists()]
    cols += sorted(d.name for d in run.iterdir() if d.is_dir() and d.name not in cols
                   and (d / "results.json").exists())
    data = {c: load(run / c) for c in cols}
    tests = [t for t in TESTS if any(t in data[c][1] for c in cols)]
    lines = ["| test | " + " | ".join(cols) + " |", "|---|" + "---|" * len(cols)]
    for t in tests:
        lines.append(f"| {t} | " + " | ".join(cell(data[c][1][t], t) if t in data[c][1] else "-" for c in cols) + " |")
    # Tracking error table for the velocity tests.
    lines += ["", "Tracking error (heading-frame displacement speed vs command; lin m/s, yaw rad/s; "
              "per-step body-frame error in brackets, as hd1910-verify computes it):", "",
              "| test | cmd | " + " | ".join(cols) + " |", "|---|---|" + "---|" * len(cols)]
    for t in tests:
        cmd = TESTS[t].get("cmd")
        if cmd is None:
            continue
        row = []
        for c in cols:
            m = data[c][1].get(t)
            if not m or "err_v_disp" not in m:
                row.append("-")
            else:
                row.append("%.3f / %.3f (%.3f / %.3f)" % (m["err_v_disp"], m["err_w_disp"], m["err_lin_step"], m["err_yaw_step"]))
        lines.append(f"| {t} | {cmd} | " + " | ".join(row) + " |")
    md = "\n".join(lines)
    (run / "summary.md").write_text(md + "\n")
    (run / "summary.json").write_text(json.dumps({c: {"meta": {k: v for k, v in data[c][0].items() if k != "results"},
                                                      "results": data[c][1]} for c in cols}, indent=1))
    print(md)


if __name__ == "__main__":
    main()
