"""
Simulation-only extensions to the robot's GaitEngine.

Nothing in hardware/ is modified. install() subclasses the real GaitEngine
and adds, for the simulator only:

  drive      RC-car style driving. Hold forward/back/left/right and the
             engine picks the motion itself:
               forward / back          -> sinus lift (straight)
               forward/back + l/r      -> sinus lift with steering (arcs)
               left / right alone      -> pivot (spins in place)
             switching between them is cross-faded so the body never jerks.
  head_lift  "cobra": raises the front of the body, head level and looking
             around; left/right turn the head.
  curl       coils the body into a ring with the head raised in the middle;
             left/right choose which way it coils.
  dance      in-place "snake charmer" dance: head up, swaying to a beat,
             body rippling in a standing wave (no travel).

When the design is final, the same code can be merged into
hardware/gait_engine.py.
"""

import math

import hardware.gait_engine as ge

EXTRA_GAITS = [
    {
        "id": "drive",
        "name": "Drive (RC)",
        "axes": "auto",
        "blurb": "Drive it like an RC car: hold forward/back to go, add left/right "
                 "to steer, or press left/right alone to spin in place. Picks the "
                 "gait for you.",
    },
    {
        "id": "head_lift",
        "name": "Head raise",
        "axes": "pitch (neck yaw looks)",
        "blurb": "Raises the head and front segments off the floor like a cobra and "
                 "looks around. Left/right turn the head.",
    },
    {
        "id": "curl",
        "name": "Curl",
        "axes": "yaw + pitch",
        "blurb": "Coils the whole body into a ring with the head raised in the "
                 "middle. Left/right pick which way it coils.",
    },
    {
        "id": "dance",
        "name": "Dance",
        "axes": "yaw + pitch",
        "blurb": "Snake-charmer dance in place: head up, swaying to a beat while the "
                 "body ripples in a standing wave.",
    },
]
POSE_MODES = {"head_lift", "curl", "dance"}

# Starting settings for the new modes (same for every body design).
# amplitude_pitch = how high the neck lifts, amplitude_yaw = sway / coil,
# freq_hz = tempo.
EXTRA_PRESETS = {
    "drive":     {"amplitude_yaw": 20, "amplitude_pitch": 10, "phase_lag": 60, "freq_hz": 0.5},
    "head_lift": {"amplitude_yaw": 25, "amplitude_pitch": 35, "phase_lag": 60, "freq_hz": 0.2},
    "curl":      {"amplitude_yaw": 48, "amplitude_pitch": 35, "phase_lag": 60, "freq_hz": 0.25},
    "dance":     {"amplitude_yaw": 30, "amplitude_pitch": 35, "phase_lag": 60, "freq_hz": 0.5},
}

DRIVE_STRAIGHT = "sinus_lift"   # what forward/back use
DRIVE_SPIN = "pivot"            # what left/right alone use
# Drive's own settings for the straight gait, tuned for RC driving (speed +
# clean arcs) rather than for the smoothest possible sinus lift: 32 cm
# forward / 39 cm back per 10 s, arcs 23 cm while turning ~56 deg, 5.6 %
# backslip, peak servo torque 94 % (sim, round body, no wheels).
DRIVE_STRAIGHT_PARAMS = {"amplitude_yaw": 20, "amplitude_pitch": 18, "phase_lag": 60, "freq_hz": 0.8}
DRIVE_TURN_BIAS = 15.0          # steering authority while driving, deg
DRIVE_XFADE_S = 0.6             # cross-fade time when the drive gait changes
POSE_RAMP_S = 1.5               # how long a pose mode takes to rise into shape

# Neck geometry. With the head at index 0, the pitch joints counted from the
# head are dor[0], dor[1], ...; a POSITIVE pitch angle folds a joint into a
# "V" (both sides up), so with the rest of the body on the floor it raises
# the head side. dor[1] raises the front four segments; dor[0] bends the
# head back down so it looks forward instead of at the ceiling.
# (Measured in simulation: head at 13.6 cm vs 3.4 cm lying flat.)
NECK_PITCH = (-0.7, 1.0)   # x lift

# A round body rolls freely, so a raised neck just tips the whole snake onto
# its side (the "lift" ends up bending flat along the floor). The rear body
# is therefore shaped into an anti-roll base: a firm C-curve on the floor
# (rolling a curved body would have to lift it) plus a small alternating
# pitch "kickstand" zigzag that gives it a 3-D footprint.
BASE_CURVE_DEG = 35.0
BASE_BRACE_DEG = 8.0
NECK_JOINTS = 2          # pitch joints used for the neck; the rest form the base


# Roll compensation (needs an IMU on the real robot -- see _compensate).
ROLL_COMP = True
ROLL_COMP_SIGN = 1
ROLL_FILTER = 0.35                 # low-pass per 30 Hz tick
ROLL_MODE = "global"               # "global" (whole-body roll) or "local" (per joint)
ROLL_COMP_GAIN = 0.6               # <1 on purpose: the remainder rights the body (see _compensate)
NO_COMP_GAITS = {"roll", "helix"}  # these roll on purpose


def _clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


class SimGaitEngine(ge.GaitEngine):

    def __init__(self, cfg, bus):
        self._drive_spin = False
        self._drive_sub = None
        self._xfade_from = None
        self._xfade_t = 1.0
        self._mode_t = 0.0
        self._roll_f = None
        super().__init__(cfg, bus)

    # ------------------------------------------------------------------
    # commands
    # ------------------------------------------------------------------
    def drive_cmd(self, throttle, steer):
        """RC input: throttle -1/0/1 (back/none/forward), steer -1/0/1."""
        throttle = int(_clamp(int(throttle), -1, 1))
        steer = int(_clamp(int(steer), -1, 1))
        if throttle == 0 and steer == 0:
            self.move(0)
            return
        with self.lock:
            if self._locked():
                return
            if self.gait != "drive":
                self.gait = "drive"
                self._apply_preset("drive")
            self.turn = steer
            self._drive_spin = throttle == 0
            if throttle:
                self.direction = throttle
            self._ensure_torque()
            self.running = True

    def move(self, direction):
        with self.lock:
            if direction:
                self._drive_spin = False
        super().move(direction)

    def set_turn(self, turn, engage=False):
        with self.lock:
            was_idle = not self.running
        super().set_turn(turn, engage)
        with self.lock:
            if self.gait == "drive" and engage and was_idle and self.turn:
                self._drive_spin = True

    def select_gait(self, gait):
        with self.lock:
            changed = gait != self.gait
        super().select_gait(gait)
        if changed:
            self._mode_t = 0.0
            self._drive_sub = None

    def _park(self, gait):
        if gait in POSE_MODES:
            return                     # hold the pose (head stays up)
        super()._park(gait)

    # ------------------------------------------------------------------
    # stepping
    # ------------------------------------------------------------------
    def _step(self, dt, gait, direction, turn, p):
        if gait in POSE_MODES:
            self._mode_t += dt
            self.phase = (self.phase + ge.TWO_PI * p["freq_hz"] * dt) % ge.TWO_PI
            targets = self._targets(gait, self.phase, p, direction, turn)
            self._write(targets, dt, p["freq_hz"])
            return
        if gait != "drive":
            super()._step(dt, gait, direction, turn, p)
            return

        sub = DRIVE_SPIN if self._drive_spin else DRIVE_STRAIGHT
        if sub != self._drive_sub:
            self._xfade_from = dict(self.output)
            self._xfade_t = 0.0 if self._drive_sub is not None else 1.0
            self._drive_sub = sub
        body = getattr(self.cfg, "BODY_DESIGN", ge.DEFAULT_BODY_DESIGN)
        sp = dict(p)
        if sub == DRIVE_STRAIGHT:
            sp.update(DRIVE_STRAIGHT_PARAMS)
        else:
            sp.update(ge.GAIT_PRESETS_BY_BODY.get(body, {}).get(sub, {}))
        sp["turn_bias"] = DRIVE_TURN_BIAS
        tdir = 1 if sub == DRIVE_SPIN else direction
        self.phase = (self.phase + tdir * ge.TWO_PI * sp["freq_hz"] * dt) % ge.TWO_PI
        targets = self._targets(sub, self.phase, sp, direction, turn)
        if self._xfade_t < 1.0:
            self._xfade_t = min(1.0, self._xfade_t + dt / DRIVE_XFADE_S)
            w = 0.5 - 0.5 * math.cos(math.pi * self._xfade_t)   # smooth ease
            targets = {i: (1 - w) * self._xfade_from.get(i, 0.0) + w * t
                       for i, t in targets.items()}
        self._write(targets, dt, sp["freq_hz"])

    def _write(self, targets, dt, freq):
        max_step = ge.MAX_SLEW_DEG_PER_S * dt
        out = {}
        for i, target in targets.items():
            prev = self.output.get(i, 0.0)
            out[i] = prev + _clamp(target - prev, -max_step, max_step)
        self.output = out
        speed = int(_clamp(400 + abs(freq) * 2500, 300, 4000))
        self.bus.set_angles(out, speed=speed, acc=40)
        with self.lock:
            self.last_angles = dict(out)

    # ------------------------------------------------------------------
    # roll compensation ("which way is up")
    # ------------------------------------------------------------------
    def _targets(self, gait, phase, p, direction, turn):
        angles = self._raw_targets(gait, phase, p, direction, turn)
        return self._compensate(angles, gait)

    def _rolls(self):
        """Low-pass filtered roll of every link, from the (simulated) IMU."""
        get = getattr(self.bus, "link_rolls", None)
        raw = get() if (get and ROLL_COMP) else None
        if not raw:
            return None
        if self._roll_f is None or len(self._roll_f) != len(raw):
            self._roll_f = list(raw)
        else:
            for i, r in enumerate(raw):
                d = (r - self._roll_f[i] + math.pi) % (2 * math.pi) - math.pi
                self._roll_f[i] += ROLL_FILTER * d
        return self._roll_f

    def _compensate(self, angles, gait):
        """Re-aim the bends at the world.

        Every gait is written for an upright snake: 'yaw' joints make the
        sideways (L) bend and 'pitch' joints the up/down (V) bend. When a
        segment has rolled by phi, its two joint axes are turned by phi too,
        so each joint is given the component of the wanted world bend that
        lies along its own axis:
            yaw   joint:  L cos(phi) - V sin(phi)
            pitch joint:  L sin(phi) + V cos(phi)
        (the bend a joint lacks is taken from its neighbours). Upright,
        phi = 0 and nothing changes; upside down, phi = 180 deg and left /
        right and up / down are swapped back to what was asked for.
        The rolling gaits are left alone -- rolling is their purpose.
        """
        if gait in NO_COMP_GAITS:
            return angles
        rolls = self._rolls()
        if rolls is None:
            return angles
        n = len(self.axes)
        L = [angles[j] if a == "yaw" else None for j, a in enumerate(self.axes)]
        V = [angles[j] if a == "pitch" else None for j, a in enumerate(self.axes)]

        def fill(arr):
            out = []
            for j in range(n):
                if arr[j] is not None:
                    out.append(arr[j])
                    continue
                nb = [arr[k] for k in (j - 1, j + 1) if 0 <= k < n and arr[k] is not None]
                out.append(sum(nb) / len(nb) if nb else 0.0)
            return out

        Lf, Vf = fill(L), fill(V)
        res = {}
        if ROLL_MODE == "global":
            # one whole-body roll (circular mean of all links): the shape's own
            # 3-D bends tilt individual links, and feeding those back made the
            # loop unstable (the body rolled itself over)
            phi_g = math.atan2(sum(math.sin(r) for r in rolls), sum(math.cos(r) for r in rolls))
        for j, a in enumerate(self.axes):
            if ROLL_MODE == "global":
                phi = ROLL_COMP_SIGN * ROLL_COMP_GAIN * phi_g
            else:
                r0, r1 = rolls[j], rolls[min(j + 1, len(rolls) - 1)]
                phi = ROLL_COMP_SIGN * math.atan2(math.sin(r0) + math.sin(r1),
                                                  math.cos(r0) + math.cos(r1))
            c, s = math.cos(phi), math.sin(phi)
            if a == "yaw":
                v = Lf[j] * c - Vf[j] * s
                res[j] = _clamp(v, -self.yaw_limit, self.yaw_limit)
            else:
                v = Lf[j] * s + Vf[j] * c
                res[j] = _clamp(v, -self.pitch_limit, self.pitch_limit)
        return res

    # ------------------------------------------------------------------
    # poses
    # ------------------------------------------------------------------
    def _raw_targets(self, gait, phase, p, direction, turn):
        if gait not in POSE_MODES:
            if gait == "drive":
                gait = DRIVE_STRAIGHT
            return super()._targets(gait, phase, p, direction, turn)

        n_lat, n_dor = len(self.lat_idx), len(self.dor_idx)
        lat = [0.0] * n_lat
        dor = [0.0] * n_dor
        rise = 0.5 - 0.5 * math.cos(math.pi * min(1.0, self._mode_t / POSE_RAMP_S))
        lift = p["amplitude_pitch"] * rise
        amp_y = p["amplitude_yaw"]
        look = -turn * p["turn_bias"]          # left (-1) -> head turns left (+yaw)

        def neck(scale=1.0):
            for k, f in enumerate(NECK_PITCH):
                if k < n_dor:
                    dor[k] = f * lift * scale

        def base(curve=BASE_CURVE_DEG, side=1.0):
            # anti-roll base behind the neck: C-curve + kickstand zigzag
            for k in range(2, n_lat):
                lat[k] = side * curve * rise
            for j, k in enumerate(range(NECK_JOINTS, n_dor)):
                dor[k] = (BASE_BRACE_DEG if j % 2 == 0 else -BASE_BRACE_DEG) * rise

        if gait == "head_lift":
            neck()
            base()
            # look around slowly with the two neck yaw joints
            sway = amp_y * math.sin(phase) * rise
            for k in range(min(2, n_lat)):
                lat[k] = sway * (1.0 if k == 0 else 0.6) + look

        elif gait == "curl":
            side = -1.0 if turn > 0 else 1.0       # default coils to the left
            breathe = 1.0 + 0.06 * math.sin(phase)
            for k in range(n_lat):
                # coil tightens toward the tail; neck joints stay softer
                f = 0.55 if k < 2 else 1.0
                lat[k] = side * amp_y * f * rise * breathe
            neck(0.9)
            lat[0] += 12.0 * math.sin(phase * 0.5) * rise   # head scans slowly

        elif gait == "dance":
            neck()
            base()
            # head + neck sway side to side on the beat
            beat = math.sin(phase)
            for k in range(min(2, n_lat)):
                lat[k] = amp_y * beat * (1.0 if k == 0 else 0.7) * rise
            # body: the anti-roll C "breathes" with the beat (a standing
            # wave around the base curve -- nodes stay put, no travel)
            for k in range(2, n_lat):
                lat[k] += 0.3 * amp_y * math.sin(phase + math.pi / 2) * rise * (1 if k % 2 else -1)
            # bob the neck up and down twice per sway
            bob = 0.15 * lift * math.sin(2 * phase)
            for k in range(min(NECK_JOINTS, n_dor)):
                dor[k] += bob * (1 if k == 0 else -1)

        angles = {}
        for n, i in enumerate(self.lat_idx):
            angles[i] = _clamp(lat[n], -self.yaw_limit, self.yaw_limit)
        for n, i in enumerate(self.dor_idx):
            angles[i] = _clamp(dor[n], -self.pitch_limit, self.pitch_limit)
        return angles


_installed = False


def install():
    """Patch the robot's gait_engine module in-process (sim only)."""
    global _installed
    if _installed:
        return
    _installed = True
    ids = [g["id"] for g in EXTRA_GAITS]
    # put Drive first in the list, the other new modes at the end
    ge.GAIT_INFO.insert(0, EXTRA_GAITS[0])
    ge.GAIT_INFO.extend(EXTRA_GAITS[1:])
    ge.GAIT_IDS.insert(0, ids[0])
    ge.GAIT_IDS.extend(ids[1:])
    for presets in ge.GAIT_PRESETS_BY_BODY.values():
        presets.update(EXTRA_PRESETS)
    ge.GaitEngine = SimGaitEngine
