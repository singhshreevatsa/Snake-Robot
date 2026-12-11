"""
Deterministic, headless episodes: the robot's real GaitEngine math stepped
in lock-step with MuJoCo physics. Used by record.py and benchmark.py.

The control loop runs at config.CONTROL_LOOP_HZ (30 Hz) of *simulated*
time, exactly as the Pi does in real time, and every tick goes through
GaitEngine._step -- the same phase accumulator, gait equations, soft
limits and slew limiter that drive the servos on the robot.
"""

import math

import mujoco
import numpy as np

import snake_model as sm
from snake_model import config

import sim_engine
sim_engine.install()   # sim-only modes (drive, head raise, curl, dance) on top of the real engine

from hardware.gait_engine import GAIT_INFO, GaitEngine  # the robot's real code (+ sim modes)

GAIT_NAMES = {g["id"]: g["name"] for g in GAIT_INFO}


class Episode:
    def __init__(self, gait, direction=1, turn=0, params=None, belly=sm.DEFAULT_BELLY,
                 friction=None, floor="wood", settle_s=0.6, init_roll_deg=0.0, imu=True,
                 **model_kw):
        sim_engine.ROLL_COMP = imu
        self.model = sm.load_model(belly=belly, friction=friction, floor=floor, **model_kw)
        self.data = mujoco.MjData(self.model)
        self.bus = sm.SimServoBus(config)
        self.bus.data = self.data
        self.bus.model = self.model
        if init_roll_deg:
            # start lying rolled over about the long axis (round body can
            # land any way up)
            a = math.radians(init_roll_deg) / 2
            self.data.qpos[3:7] = [math.cos(a), math.sin(a), 0.0, 0.0]
        config.BODY_DESIGN = sm.body_design(model_kw.get("shape"), belly)
        self.engine = GaitEngine(config, self.bus)
        self.engine.select_gait(gait)          # loads the gait's preset, like the UI
        if params:
            self.engine.set_params(**params)
        self.gait, self.direction, self.turn = gait, direction, turn
        self.ctrl_dt = 1.0 / config.CONTROL_LOOP_HZ
        self.dt = self.model.opt.timestep
        self.n = self.bus.n
        self._next_ctrl = 0.0
        self.running = False

        self.head_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "head")
        self.dof_idx = np.array([
            self.model.jnt_dofadr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, f"j{i}")]
            for i in range(self.n)])
        self.total_mass = float(self.model.body_mass.sum())

        # let it settle on the floor before the gait starts
        self.advance(settle_s)
        self.running = True
        self.reset_metrics()

    # ------------------------------------------------------------------
    def com(self):
        return self.data.subtree_com[1].copy()     # body 1 = link0 = whole snake

    def heading(self):
        """Body heading: direction from tail-half CoM to head-half CoM."""
        xp = self.data.xpos[1:1 + self.n + 1]
        front = xp[: len(xp) // 2, :2].mean(0)
        back = xp[len(xp) // 2:, :2].mean(0)
        v = front - back
        return math.atan2(v[1], v[0])

    def reset_metrics(self):
        self.t0 = self.data.time
        self.com0 = self.com()
        self.heading0 = self.heading()
        self.energy = 0.0
        self.peak_tau = np.zeros(self.n)
        self.tau_sq = np.zeros(self.n)
        self.samples = 0
        self.saturated = 0
        self.com_track = [self.com0[:2].copy()]
        self.log_t, self.log_xy, self.log_h = [], [], []
        self._h_prev, self._h_acc = self.heading0, self.heading0
        self._log()

    def _log(self):
        h = self.heading()
        dh = (h - self._h_prev + math.pi) % (2 * math.pi) - math.pi
        self._h_acc += dh
        self._h_prev = h
        self.log_t.append(self.data.time)
        self.log_xy.append(self.com()[:2].copy())
        self.log_h.append(self._h_acc)

    def cycle_motion(self):
        """Net motion with the per-cycle wiggle averaged out: mean CoM and
        mean heading over the first vs the last full gait cycle. Returns
        (forward_m, sideways_m, turn_deg) in the robot's starting frame
        (+forward = toward the head, +sideways = robot's left, +turn = CCW)."""
        f = max(0.05, self.engine.params["freq_hz"])
        T = min(1.0 / f, (self.log_t[-1] - self.log_t[0]) / 3)
        t = np.array(self.log_t)
        xy = np.array(self.log_xy)
        hh = np.array(self.log_h)
        a = t <= t[0] + T
        b = t >= t[-1] - T
        d = xy[b].mean(0) - xy[a].mean(0)
        h0 = hh[a].mean()
        fwd = d[0] * math.cos(h0) + d[1] * math.sin(h0)
        side = -d[0] * math.sin(h0) + d[1] * math.cos(h0)
        return float(fwd), float(side), math.degrees(hh[b].mean() - h0)

    # ------------------------------------------------------------------
    def stop(self):
        """Press STOP: the gait ends and the engine parks the body, exactly
        as GaitEngine.move(0) does on the robot."""
        self.running = False
        if hasattr(self.engine, "_park"):
            self.engine._park(self.gait)

    def control_tick(self):
        if self.running:
            self.engine._step(self.ctrl_dt, self.gait, self.direction, self.turn,
                              dict(self.engine.params))

    def advance(self, seconds):
        m, d = self.model, self.data
        steps = int(round(seconds / self.dt))
        stall = sm.BUILD["servo_stall_torque"]
        for _ in range(steps):
            if d.time + 1e-9 >= self._next_ctrl:
                self.control_tick()
                self._next_ctrl += self.ctrl_dt
            sm.apply_servos(m, d, self.bus, self.dt)
            mujoco.mj_step(m, d)
            if self.running and hasattr(self, "peak_tau"):
                tau = d.actuator_force[: self.n]
                w = d.qvel[self.dof_idx]
                self.energy += float(np.abs(tau * w).sum()) * self.dt
                a = np.abs(tau)
                self.peak_tau = np.maximum(self.peak_tau, a)
                self.tau_sq += a * a
                self.samples += 1
                self.saturated += int((a > 0.98 * stall).any())
                if self.samples % 50 == 0:
                    self.com_track.append(self.com()[:2].copy())
                if self.samples % 20 == 0:
                    self._log()

    # ------------------------------------------------------------------
    def metrics(self):
        T = max(1e-9, self.data.time - self.t0)
        dxy = self.com()[:2] - self.com0[:2]
        dist = float(np.linalg.norm(dxy))
        h0 = self.heading0
        fwd = float(dxy[0] * math.cos(h0) + dxy[1] * math.sin(h0))
        side = float(-dxy[0] * math.sin(h0) + dxy[1] * math.cos(h0))
        path = float(np.sum(np.linalg.norm(np.diff(np.array(self.com_track), axis=0), axis=1))) \
            if len(self.com_track) > 1 else 0.0
        dh = math.degrees((self.heading() - h0 + math.pi) % (2 * math.pi) - math.pi)
        stall = sm.BUILD["servo_stall_torque"]
        cot = self.energy / (self.total_mass * 9.81 * max(path, 1e-6))
        return {
            "gait": self.gait,
            "name": GAIT_NAMES.get(self.gait, self.gait),
            "duration_s": round(T, 2),
            "net_displacement_m": round(dist, 3),
            "path_length_m": round(path, 3),
            "speed_cm_s": round(100 * path / T, 2),
            "forward_m": round(fwd, 3),
            "sideways_m": round(side, 3),
            "heading_change_deg": round(dh, 1),
            "peak_torque_Nm": round(float(self.peak_tau.max()), 2),
            "peak_torque_pct_stall": round(100 * float(self.peak_tau.max()) / stall, 1),
            "worst_joint": int(self.peak_tau.argmax()),
            "rms_torque_Nm": round(float(np.sqrt(self.tau_sq / max(1, self.samples)).max()), 2),
            "time_at_stall_pct": round(100 * self.saturated / max(1, self.samples), 1),
            "mech_power_W": round(self.energy / T, 2),
            "cost_of_transport": round(cot, 2) if path > 0.02 else None,
        }
