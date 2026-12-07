"""The plant for the offline rehearsal: the HD1910 training environment itself, one robot, CPU.

Run with the training project's interpreter (it has mjlab, mujoco_warp, the BAM actuator and our
adaptation layer); this file adds no dependency to that project and modifies nothing in it:

    $TRAIN/.venv/bin/python scripts/rehearse_sim.py ...

What it is: `ManagerBasedRlEnv` built from the same registered task the policy was trained on
(default `Mjlab-VelStand-Flat-Backlash-MicroDuck`, i.e. the velstand robot on a flat floor), after
`microduck_hd1910.patch.apply()` has swapped in the HD1910 BAM M6 actuators and the measured 835 g
mass table (`scripts/mass_measured.env` of the training project). One control tick here is exactly
the physics part of `ManagerBasedRlEnv.step` (mjlab 1.3.0 envs/manager_based_rl_env.py:412-458):
`decimation` x (action term -> actuator write -> mj_step -> scene update), then forward, sense and
the actor observation group. Rewards, terminations, curriculum and command resampling are not run:
they do not act on the physics, and a termination would reset the robot under the daemon.

What is deliberately NOT training-like (all switchable, see `Plant.__init__`):
  * domain randomization events (mass/inertia/COM/friction/gain/armature/IMU-misalignment,
    encoder bias, pushes) are removed, so the plant is the *nominal* trained robot;
  * the battery voltage is fixed (default 7.7 V, the middle of the trained 7.4-8.0 V range) instead
    of sampled; the BAM load-dependent voltage drop gain is fixed at the middle (0.1 V/Nm).
Kept exactly as trained: actuator model and parameters, encoder-through-backlash feedback, the
per-physics-step random command delay (0-6 x 5 ms for velstand), observation delays (IMU 0-1 tick,
joint velocity 1 tick) and observation noise (the actor group's own corruption), timestep 5 ms,
decimation 4, floor.
"""
from __future__ import annotations

import math
import os
import re
from pathlib import Path

import numpy as np

TRAIN = Path(os.environ.get("REHEARSE_TRAIN", Path(__file__).resolve().parents[3] / "microduck-training"))

# duck_ipc_proto::JOINT_NAMES (duck-ipc-proto/src/lib.rs:812) — the wire order.
WIRE_JOINTS = (
    "left_hip_yaw", "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle",
    "neck_pitch", "head_pitch", "head_yaw", "head_roll", "mouth",
    "right_hip_yaw", "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle",
)
MOUTH = WIRE_JOINTS.index("mouth")
# duck_control::model::DEFAULT_POSITION (duck-control/src/model.rs:37) — checked against the
# training env's default_joint_pos at startup.
RUNTIME_HOME = np.array([
    0.0, -0.0873, -0.4579, -0.0049, 0.4530,
    0.3491, 0.3491, 0.0, 0.0, 0.0,
    0.0, 0.0873, 0.4579, 0.0049, -0.4530,
])


def load_mass_env() -> None:
    """Export the measured-mass table exactly as `set -a; source scripts/mass_measured.env` would."""
    path = TRAIN / "scripts" / "mass_measured.env"
    for line in path.read_text().splitlines():
        m = re.match(r"^\s*([A-Z0-9_]+)=(.*)$", line)
        if m:
            os.environ.setdefault(m.group(1), m.group(2).strip())


DR_DROP = re.compile(r"randomiz|push|encoder_bias|pseudo_inertia|body_ipos|armature|"
                     r"base_orientation|friction|gain|com|mass|reset_ball", re.I)


class Plant:
    def __init__(self, task: str = "Mjlab-VelStand-Flat-Backlash-MicroDuck", seed: int = 1,
                 vin: float = 7.7, vin_drop_gain: float = 0.1, nominal: bool = True,
                 corrupt: bool = True, verbose: bool = True):
        load_mass_env()
        import torch

        torch.manual_seed(seed)
        np.random.seed(seed)
        torch.set_num_threads(1)
        from microduck_hd1910 import patch

        self.report = patch.apply()
        from mjlab.envs import ManagerBasedRlEnv
        from mjlab.tasks.registry import load_env_cfg

        cfg = load_env_cfg(task, play=True)
        cfg.scene.num_envs = 1
        cfg.episode_length_s = 1e6
        self.dropped_events = []
        if nominal:
            for name in list(cfg.events):
                ev = cfg.events[name]
                fname = getattr(ev.func, "__name__", str(ev.func))
                if ev.mode == "interval" or DR_DROP.search(name) or DR_DROP.search(fname):
                    # keep the infrastructure ones that only (re)size fields or clear history
                    if fname in ("expand_bam_friction_fields", "reset_action_history"):
                        continue
                    self.dropped_events.append(f"{name}({ev.mode}:{fname})")
                    del cfg.events[name]
            act = cfg.observations["actor"].terms
            for t in ("base_ang_vel", "projected_gravity"):
                if "max_angle_deg" in (act[t].params or {}):
                    act[t].params["max_angle_deg"] = 0.0
        cfg.observations["actor"].enable_corruption = corrupt
        cfg.terminations = {}
        cfg.curriculum = {}
        self.cfg = cfg
        self.task = task
        self.env = env = ManagerBasedRlEnv(cfg=cfg, device="cpu")
        self.torch = torch
        self.robot = env.scene["robot"]
        self.dt = env.step_dt
        self.term = env.action_manager._terms["joint_pos"]
        names = list(self.term._target_names)
        self.action_names = names
        self.wire_of_action = np.array([WIRE_JOINTS.index(n) for n in names])
        self.jidx = [self.robot.joint_names.index(n) for n in names]
        self.action_scale = float(self.term._scale) if not hasattr(self.term._scale, "shape") else None
        self.offset = self.term._offset[0].cpu().numpy().copy()
        home_train = np.zeros(15)
        home_train[self.wire_of_action] = self.offset
        self.home_mismatch = float(np.abs(home_train - RUNTIME_HOME).max())
        # Actuator fixtures: voltage, drop gain.
        self.actuators = list(self.robot.actuators)
        for a in self.actuators:
            if getattr(a, "vin_tensor", None) is not None:
                a.vin_tensor[:] = vin
            if getattr(a, "vin_drop_gain", None) is not None:
                a.vin_drop_gain[:] = vin_drop_gain
        self.vin = vin
        bam = self.actuators[0]._bam_model.actuator if hasattr(self.actuators[0], "_bam_model") else None
        self.force_limit = None
        try:
            kt, R = bam.model.kt.value, bam.model.R.value
            self.force_limit = vin * kt / R
            self.kt = kt
        except Exception:
            self.kt = None
        # Observation layout of the actor group, by term name.
        om = env.observation_manager
        self.obs_terms = list(om.active_terms["actor"])
        dims = [int(np.prod(d)) for d in om.group_obs_term_dim["actor"]]
        off = np.cumsum([0] + dims)
        self.obs_slice = {n: slice(off[i], off[i + 1]) for i, n in enumerate(self.obs_terms)}
        self.kp_ratio = 1.0
        self.released = False
        self.targets_wire = RUNTIME_HOME.copy()
        self.last_obs = None
        self.records: list[dict] = []
        self.label = ""
        self.ticks = 0
        if verbose:
            self.describe()

    # ── setup ────────────────────────────────────────────────────────────
    def describe(self) -> None:
        print(f"== plant task={self.task} dt={self.dt} decimation={self.cfg.decimation} "
              f"timestep={self.cfg.sim.mujoco.timestep}")
        print(f"== action scale (training) = {self.action_scale}; action joints {self.action_names}")
        print(f"== |training home - runtime DEFAULT_POSITION| max = {self.home_mismatch:.2e}")
        print(f"== actor obs terms: " + ", ".join(f"{n}[{s.start}:{s.stop}]" for n, s in self.obs_slice.items()))
        print(f"== dropped events (nominal plant): {self.dropped_events}")
        print(f"== kept events: {[(n, e.mode) for n, e in self.cfg.events.items()]}")
        for a in self.actuators:
            print(f"== actuator {type(a).__name__} delay=[{a.cfg.delay_min_lag},{a.cfg.delay_max_lag}] "
                  f"kp_fw={getattr(a.cfg, 'kp_fw', None)} vin={self.vin} force_limit={self.force_limit}")
        from microduck_hd1910.readback import entity_readback
        rb = entity_readback(self.cfg.scene.entities["robot"])
        print(f"== robot mass {rb['total_mass'] * 1000:.1f} g")

    def reset(self) -> None:
        """Home pose, trunk at the training init height, upright, still. Pinned until torque on."""
        torch = self.torch
        self.env.reset()
        r = self.robot
        root = r.data.default_root_state.clone()
        # The training reset (`reset_base` event) spawns the trunk at z in [0.12, 0.13] with random
        # xy/yaw; here the middle of that, at the origin, facing +x.
        z = self.cfg.events.get("reset_base")
        zr = (z.params.get("pose_range", {}).get("z", (0.125, 0.125)) if z is not None else (0.125, 0.125))
        root[:, 2] = 0.5 * (zr[0] + zr[1])
        root[:, 3:7] = torch.tensor([1.0, 0.0, 0.0, 0.0])
        r.write_root_state_to_sim(root)
        jp = r.data.default_joint_pos.clone()
        jv = torch.zeros_like(jp)
        r.write_joint_state_to_sim(jp, jv)
        if hasattr(r.data, "encoder_bias"):
            r.data.encoder_bias[:] = 0.0
        self.targets_wire = RUNTIME_HOME.copy()
        self._set_raw_from_wire()
        self.env.sim.forward()
        self.env.sim.sense()
        self.last_obs = self.env.observation_manager.compute_group("actor", update_history=True)[0].cpu().numpy()
        self.pinned_root = root
        self.released = False
        self.records = []
        self.ticks = 0
        self.set_kp_ratio(1.0)

    # ── commands from the daemon ─────────────────────────────────────────
    def _set_raw_from_wire(self):
        torch = self.torch
        tgt = self.targets_wire[self.wire_of_action]
        raw = (tgt - self.offset) / (self.action_scale or 1.0)
        self.env.action_manager.process_action(torch.as_tensor(raw[None, :], dtype=torch.float32))

    def set_targets(self, wire_targets) -> None:
        t = np.asarray(wire_targets, dtype=float)
        if t.shape != (15,):
            raise ValueError(f"expected 15 targets, got {t.shape}")
        self.targets_wire = t

    def set_kp_ratio(self, ratio: float) -> None:
        self.kp_ratio = ratio
        torch = self.torch
        for a in self.actuators:
            if hasattr(a, "set_gains"):
                a.set_gains(slice(None), kp_scale=torch.full((1, 1), ratio))

    def push(self, vx: float, vy: float) -> None:
        r = self.robot
        vel = r.data.root_link_vel_w.clone()
        vel[:, 0] += vx
        vel[:, 1] += vy
        r.write_root_link_velocity_to_sim(vel)

    # ── one control tick ─────────────────────────────────────────────────
    def tick(self) -> None:
        env = self.env
        obs_in = self.last_obs
        self._set_raw_from_wire()
        for _ in range(self.cfg.decimation):
            env.action_manager.apply_action()
            env.scene.write_data_to_sim()
            env.sim.step()
            env.scene.update(dt=env.physics_dt)
            if not self.released:
                self.robot.write_root_state_to_sim(self.pinned_root)
                self.robot.write_joint_state_to_sim(self.robot.data.default_joint_pos,
                                                    self.torch.zeros_like(self.robot.data.default_joint_pos))
        env.sim.forward()
        env.sim.sense()
        self.last_obs = env.observation_manager.compute_group("actor", update_history=True)[0].cpu().numpy()
        self.ticks += 1
        rec = self.truth()
        # The observation the controller saw when it chose these targets (sensor blocks only are
        # meaningful for the daemon: it builds its own actions/command blocks).
        rec["obs_in"] = [round(float(v), 6) for v in obs_in]
        self.records.append(rec)

    # ── what the daemon reads ────────────────────────────────────────────
    def sensors(self) -> dict:
        o = self.last_obs
        s = self.obs_slice
        jp = o[s["joint_pos"]] + self.offset
        jv = o[s["joint_vel"]]
        pos = [0.0] * 15
        vel = [0.0] * 15
        for k, w in enumerate(self.wire_of_action):
            pos[w] = float(jp[k])
            vel[w] = float(jv[k])
        tq = self.robot.data.actuator_force[0].cpu().numpy() if hasattr(self.robot.data, "actuator_force") else None
        cur = [0.0] * 15
        if tq is not None and self.kt:
            for k, w in enumerate(self.wire_of_action):
                cur[w] = abs(float(tq[k])) / self.kt * 1000.0
        quat = self.robot.data.root_link_quat_w[0].cpu().numpy()
        return {
            "positions": pos,
            "velocities": vel,
            "currents_ma": cur,
            "imu": {
                "gyro": [float(v) for v in o[s["base_ang_vel"]]],
                "gravity": [float(v) for v in o[s["projected_gravity"]]],
                "quat": [float(v) for v in quat],
            },
            "trunk_z": float(self.robot.data.root_link_pos_w[0, 2]),
            "sim_time": self.ticks * self.dt,
        }

    def truth(self) -> dict:
        d = self.robot.data
        q = d.root_link_quat_w[0].cpu().numpy()
        w, x, y, z = q
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        g = d.projected_gravity_b[0].cpu().numpy()
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, -float(g[2])))))
        jv = d.joint_vel[0, self.jidx].cpu().numpy()
        tq = d.actuator_force[0].cpu().numpy()
        return {
            "t": self.ticks * self.dt,
            "label": self.label,
            "pos": d.root_link_pos_w[0].cpu().numpy().tolist(),
            "yaw": yaw,
            "tilt": tilt,
            "gz": float(g[2]),
            "v_b": d.root_link_lin_vel_b[0].cpu().numpy().tolist(),
            "w_b": d.root_link_ang_vel_b[0].cpu().numpy().tolist(),
            "tgt": self.targets_wire.tolist(),
            "qvel": jv.tolist(),
            "tau": tq.tolist(),
            "kp": self.kp_ratio,
            "released": self.released,
        }

    def obs_blocks(self) -> dict:
        o = self.last_obs
        return {n: o[s].tolist() for n, s in self.obs_slice.items()}
