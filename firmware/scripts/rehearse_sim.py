"""A simulated body for `robotd --sim`, stepping the HD1910 training environment (rehearse_plant.Plant).

    $TRAIN/.venv/bin/python scripts/rehearse_sim.py --port 7811 [--task ...] [--vin 7.7]

Speaks `duck_control::sim::RemoteIo`'s protocol (duck-control/src/sim.rs, PROTOCOL = 1): one JSON
request per line, one answer per line; ops hello/read/write/gain/torque/slow.

**Lock-step, not wall-clock.** The official body server (microduck_rl sim/body_server.py) steps in
real time on its own thread. Here physics advances only when the daemon writes: each `write` runs
exactly one control tick (decimation x 5 ms) with those targets, in a worker thread, and the next
`read` waits for it. That reproduces the training order exactly (obs_k -> action_k -> 4 substeps ->
obs_k+1) whatever the CPU speed — one CPU env tick costs ~15-18 ms against the 20 ms budget, which is
too close for wall-clock pacing. The cost: if a tick overruns, robotd skips a tick and the run is
slower than real time (sim time stays exact; robotd's dt is nominal, robotd/src/main.rs:2590). Only
robotd's wall-clock timers (deadman, limp-fall debounce/still windows) then see stretched time.

Extra ops for the harness (any connection; robotd never sends them): truth, reset, push, label,
dump, obs, stats, vin.

Gain mapping as the FeeTech backend does it (duck-control/src/feetech.rs:200 `feetech_gain`):
requested kp <= gain_limp (50) -> servo P = feetech_kp_limp (1), otherwise P = feetech_kp (5).
So here kp_ratio = 1/5 or 1. The robot's 160-vs-200 standing ratio has no effect on FeeTech.
"""
from __future__ import annotations

import argparse
import json
import socket
import socketserver
import sys
import threading
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from rehearse_plant import Plant  # noqa: E402

PROTOCOL = 1


class Body:
    def __init__(self, plant: Plant, gain_limp: int, kp: float, kp_limp: float):
        self.p = plant
        self.lock = threading.Lock()
        self.step_done = threading.Event()
        self.step_done.set()
        self.pending = None
        self.gain_limp = gain_limp
        self.kp = kp
        self.kp_limp = kp_limp
        self.writes = 0
        self.ratio = 1.0
        # The plant starts with torque on and the duck held (as the official body server does):
        # robotd never enables torque at startup, it expects a standing robot's servos to hold.
        self.torque_on = True
        self.step_ms: list[float] = []
        self.wall0 = time.perf_counter()
        self.gains_seen: dict[int, int] = {}
        self.torque_events: list[tuple[float, bool]] = []
        worker = threading.Thread(target=self._worker, daemon=True)
        self.queue: list = []
        self.cv = threading.Condition()
        worker.start()

    def _worker(self):
        while True:
            with self.cv:
                while not self.queue:
                    self.cv.wait()
                targets = self.queue.pop(0)
            t0 = time.perf_counter()
            with self.lock:
                self.p.set_targets(targets)
                if self.p.released:
                    self.p.tick()
                else:
                    # Held until torque comes on: the duck is not stepped (a biped cannot hold a
                    # static pose under position control alone), its sensors stay the reset ones.
                    pass
            self.step_ms.append((time.perf_counter() - t0) * 1000)
            self.step_done.set()

    def read(self):
        self.step_done.wait(timeout=1.0)
        with self.lock:
            return self.p.sensors()

    def write(self, targets):
        self.step_done.wait(timeout=1.0)
        self.step_done.clear()
        self.writes += 1
        with self.cv:
            self.queue.append(list(targets))
            self.cv.notify()

    def gain(self, kp: int):
        self.gains_seen[kp] = self.gains_seen.get(kp, 0) + 1
        self.ratio = (self.kp_limp if kp <= self.gain_limp else self.kp) / self.kp
        with self.lock:
            self.p.set_kp_ratio(self.ratio if self.torque_on else 0.0)

    def torque(self, on: bool):
        self.step_done.wait(timeout=1.0)
        with self.lock:
            self.torque_events.append((self.p.ticks * self.p.dt, on))
            self.torque_on = on
            if on:
                self.p.released = True
            self.p.set_kp_ratio(self.ratio if on else 0.0)


class Handler(socketserver.StreamRequestHandler):
    def handle(self):
        self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        body: Body = self.server.body
        for raw in self.rfile:
            try:
                answer = self.dispatch(body, json.loads(raw))
            except Exception as error:  # noqa: BLE001
                answer = {"error": f"{type(error).__name__}: {error}"}
            self.wfile.write((json.dumps(answer) + "\n").encode())
            self.wfile.flush()

    def dispatch(self, body: Body, req: dict) -> dict:
        op = req.get("op")
        p = body.p
        if op == "hello":
            if req.get("protocol") != PROTOCOL:
                raise ValueError(f"daemon protocol {req.get('protocol')}, simulator {PROTOCOL}")
            return {"protocol": PROTOCOL}
        if op == "read":
            return body.read()
        if op == "write":
            body.write(req["targets"])
            return {}
        if op == "gain":
            body.gain(int(req["kp"]))
            return {}
        if op == "torque":
            body.torque(bool(req["on"]))
            return {}
        if op == "slow":
            return {"volts": p.vin, "temps_c": [32.0] * 15}
        # ── harness ──
        if op == "truth":
            body.step_done.wait(timeout=1.0)
            with body.lock:
                t = p.truth()
                t["ticks"] = p.ticks
                t["wall"] = time.perf_counter() - body.wall0
                return t
        if op == "reset":
            body.step_done.wait(timeout=1.0)
            with body.lock:
                p.reset()
                p.label = req.get("label", "")
                body.step_ms.clear()
                body.gains_seen.clear()
                body.torque_events.clear()
                body.writes = 0
                body.torque_on = True
                body.ratio = 1.0
                body.wall0 = time.perf_counter()
            return {}
        if op == "push":
            body.step_done.wait(timeout=1.0)
            with body.lock:
                p.push(float(req.get("vx", 0)), float(req.get("vy", 0)))
            return {}
        if op == "label":
            with body.lock:
                p.label = req["label"]
            return {}
        if op == "obs":
            with body.lock:
                return p.obs_blocks()
        if op == "stats":
            ms = np.array(body.step_ms) if body.step_ms else np.zeros(1)
            return {"ticks": p.ticks, "writes": body.writes, "wall": time.perf_counter() - body.wall0,
                    "step_ms_mean": float(ms.mean()), "step_ms_p95": float(np.percentile(ms, 95)),
                    "gains_seen": body.gains_seen, "torque_events": body.torque_events,
                    "kp_ratio": p.kp_ratio, "released": p.released}
        if op == "dump":
            body.step_done.wait(timeout=1.0)
            with body.lock:
                Path(req["path"]).write_text(json.dumps(p.records))
            return {"records": len(p.records)}
        raise ValueError(f"unknown op {op!r}")


class Server(socketserver.ThreadingTCPServer):
    allow_reuse_address = True
    daemon_threads = True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=7811)
    ap.add_argument("--task", default="Mjlab-VelStand-Flat-Backlash-MicroDuck")
    ap.add_argument("--vin", type=float, default=7.7)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--no-corrupt", action="store_true", help="no observation noise")
    ap.add_argument("--gain-limp", type=int, default=50)
    a = ap.parse_args()
    plant = Plant(task=a.task, seed=a.seed, vin=a.vin, corrupt=not a.no_corrupt)
    plant.reset()
    body = Body(plant, a.gain_limp, kp=5.0, kp_limp=1.0)
    server = Server(("127.0.0.1", a.port), Handler)
    server.body = body
    print(f"== rehearse body on 127.0.0.1:{a.port}", flush=True)
    server.serve_forever()


if __name__ == "__main__":
    main()
