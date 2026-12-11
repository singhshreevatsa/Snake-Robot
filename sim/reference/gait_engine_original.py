"""
Gait engine: the only thing in this project allowed to talk to the servo
bus. It owns a background thread running at CONTROL_LOOP_HZ that computes
joint angles and writes them; every other part of the app (Flask routes)
just mutates small pieces of shared state under a lock, or drops a one-shot
action ("home", "torque off") onto a queue the loop drains each tick.

That single-writer design sidesteps any need to coordinate concurrent
access to a half-duplex serial bus, which can't really be shared safely
anyway.

Safety interlocks live here, all independent of the gait math:

- HARD_ANGLE_LIMIT_DEG (enforced again, authoritatively, in servo_bus.py)
  means no joint is ever asked to move more than 90 degrees from its
  calibrated mean, regardless of amplitude/turn-bias parameters.
- A rolling voltage read off the servo bus trips torque-off on all 12
  servos the moment the pack sags to LOW_VOLTAGE_CUTOFF_V, and latches
  until the pack recovers past LOW_VOLTAGE_RESUME_V *and* someone
  explicitly clears it from the UI.
- A **deadman**: while a gait is running, the operator's browser has to
  keep talking to us. If nothing arrives for COMMAND_TIMEOUT_S the gait
  stops on its own. Losing WiFi, locking a phone or closing a tab used to
  leave twelve servos cycling at full amplitude with nobody watching,
  which is the most likely way to stall a joint, sag the pack, and brown
  out the Pi -- the exact sequence that corrupts an SD card.
- A **bus-fault interlock**: if the servo bus goes degraded (see
  servo_bus.py) the gait stops and torque is released rather than the
  loop continuing to shout commands into a line nobody is answering.
- **Idle torque release**: after IDLE_TORQUE_RELEASE_S stopped with no
  client attached, torque comes off. Holding a pose is not free.

On start(), the engine's first action -- before it will accept any gait
command -- is to enable torque and ease every joint to its calibrated
zero, so the snake always wakes up aligned.

All timing here uses time.monotonic(), never time.time(). The Pi has no
RTC: it boots believing it is 1970 and then jumps years forward the
moment NTP answers over WiFi. A wall-clock jump inside the control loop
makes the loop either spin flat out or stall, at a completely arbitrary
moment minutes into a session. monotonic() cannot jump.


HOW THE GAITS WORK
------------------
The chassis alternates yaw and pitch joints down its length (see
config.JOINT_AXES), which means the body can bend in two independent
planes. Treat those as two travelling waves running down one backbone:

    lateral (yaw)   joint n:  A_lat * sin(t + n*delta)
    dorsal  (pitch) joint m:  A_dor * sin(t + (m + 0.5)*delta + phi)

`delta` is the spatial phase lag between successive joints *of the same
axis*; the extra half-lag on the dorsal wave accounts for a pitch joint
physically sitting halfway between the two yaw joints that straddle it.
`phi` is the phase offset between the two planes, and it is the single
parameter that decides what the robot actually does:

    phi undefined (A_dor = 0)  ->  flat lateral undulation
    phi = 90 deg, delta > 0    ->  sidewinding
    phi = 90 deg, delta = 0    ->  rolling about the long axis
    A_lat = 0                  ->  rectilinear / inchworm crawl

That is the whole family. Every gait below is one point in that space,
which is why they can be blended into a single evaluator.

Why this matters in practice: pure lateral undulation (a yaw-only wave)
only translates if the belly has anisotropic friction -- scales, casters,
ridges -- to push against sideways. On a bare floor it wiggles in place,
which is exactly the "no net displacement" failure mode. Every gait here
except `slither` drives yaw *and* pitch together so the robot lifts and
plants parts of itself, and therefore moves on a smooth surface with no
special belly hardware.
"""

import logging
import math
import threading
import time

log = logging.getLogger("gait_engine")

TWO_PI = 2.0 * math.pi

# Accepted range for every live-tunable parameter. The UI sliders already
# stay inside these, but /api/params is a plain HTTP endpoint on an
# unauthenticated LAN service: a typo in curl, a stale bookmarklet or a
# second browser tab can put anything at all in there. freq_hz is the one
# that really bites -- a huge value advances the wave phase by most of a
# revolution per tick, so the servos get commanded to opposite extremes on
# consecutive ticks and try to slam there at full torque.
PARAM_LIMITS = {
    "amplitude_yaw": (0.0, 90.0),
    "amplitude_pitch": (0.0, 90.0),
    "phase_lag": (0.0, 180.0),
    "freq_hz": (0.0, 3.0),
    "turn_bias": (0.0, 45.0),
    "wave_offset": (-180.0, 180.0),
}

# Maximum rate any single joint's commanded angle may change, in degrees
# per second. This is a smoothing/slew limiter, not a safety limit (the
# angle limits do that job): it exists so that switching gaits, reversing
# direction, or slamming a slider ramps the pose over a few control ticks
# instead of stepping the servos discontinuously. Set well above the peak
# rate of any normal gait (a 30 deg amplitude wave at 2 Hz peaks around
# 380 deg/s) so it never interferes with the trajectory itself.
MAX_SLEW_DEG_PER_S = 500.0


def _clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


# The catalogue the UI renders. `axes` is purely informational -- it tells
# the operator which servo groups a gait actually drives.
GAIT_INFO = [
    {
        "id": "sinus_lift",
        "name": "Sinus lift",
        "axes": "yaw + pitch",
        "blurb": "Lateral wave with a vertical lift at twice the rate, so the "
                 "body picks up the segments that would otherwise slide "
                 "backwards. The general-purpose gait on hard, smooth floors.",
    },
    {
        "id": "slither",
        "name": "Lateral undulation",
        "axes": "yaw",
        "blurb": "Classic flat serpenoid wave, no vertical component. Fast and "
                 "efficient, but needs belly scales or casters to translate -- "
                 "on bare tile it mostly wriggles in place.",
    },
    {
        "id": "sidewind",
        "name": "Sidewinding",
        "axes": "yaw + pitch",
        "blurb": "Lateral and vertical waves a quarter cycle apart. The body "
                 "lands in static contact patches and lifts between them, so it "
                 "walks diagonally across loose or slick ground without slipping.",
    },
    {
        "id": "roll",
        "name": "Rolling arc",
        "axes": "yaw + pitch",
        "blurb": "The whole body holds one arc and rotates that arc about its "
                 "long axis. Rolls sideways, perpendicular to the spine. Good "
                 "for shifting laterally in a tight space.",
    },
    {
        "id": "helix",
        "name": "Rolling helix",
        "axes": "yaw + pitch",
        "blurb": "Same rotation as the rolling arc, but with spatial lag so the "
                 "body forms a helix -- spinning it corkscrews the robot along "
                 "its own axis. Also what climbs a pole or pipe.",
    },
    {
        "id": "inchworm",
        "name": "Rectilinear",
        "axes": "pitch (yaw steers)",
        "blurb": "A vertical-only travelling arch, caterpillar style. Slow and "
                 "quiet, keeps a narrow footprint, and steers by holding a "
                 "constant yaw bend.",
    },
    {
        "id": "pivot",
        "name": "Pivot turn",
        "axes": "yaw + pitch",
        "blurb": "Curls into a C and undulates along it, rotating about its own "
                 "centre with almost no translation. Use it to change heading "
                 "in place before committing to a travelling gait.",
    },
]

GAIT_IDS = [g["id"] for g in GAIT_INFO]
DEFAULT_GAIT = "sinus_lift"


class GaitEngine:
    def __init__(self, cfg, bus):
        self.cfg = cfg
        self.bus = bus

        self.lock = threading.RLock()
        self.stop_event = threading.Event()
        # Set by the loop thread on its way out, so shutdown() knows the
        # loop has really stopped touching the bus rather than just
        # assuming it after a join() timeout.
        self.loop_exited = threading.Event()
        self.thread = None

        # Which joints bend in which plane. Derived from config.JOINT_AXES
        # rather than assumed, so flipping that list (pitch-first chassis)
        # keeps working. `lat` = yaw joints, `dor` = pitch joints, each in
        # head-to-tail order.
        self.axes = list(cfg.JOINT_AXES)
        self.lat_idx = [i for i, a in enumerate(self.axes) if a == "yaw"]
        self.dor_idx = [i for i, a in enumerate(self.axes) if a == "pitch"]

        hard = cfg.HARD_ANGLE_LIMIT_DEG
        self.yaw_limit = min(cfg.JOINT_ANGLE_LIMIT_DEG["yaw"], hard)
        self.pitch_limit = min(cfg.JOINT_ANGLE_LIMIT_DEG["pitch"], hard)

        self.running = False     # is a gait being driven right now
        self.gait = DEFAULT_GAIT
        self.direction = 1       # 1 forward/head-first, -1 backward
        self.turn = 0            # -1 left, 0 straight, 1 right

        self.estopped = False        # manual, user-triggered latch
        self.battery_cutoff = False  # automatic, voltage-triggered latch
        self.bus_fault = False       # automatic, bus-health-triggered latch
        self.last_voltage = None
        self._low_voltage_streak = 0

        # Deadman bookkeeping. `_last_contact` is bumped by every API call
        # the operator's browser makes, including the 200 ms status poll.
        self._last_contact = time.monotonic()
        self.link_lost = False       # deadman fired since the last command
        self._torque_on = False
        self._idle_since = time.monotonic()

        # Loop health, surfaced on /api/health and used to decide whether
        # to keep petting the systemd watchdog.
        self.loop_ticks = 0
        self.loop_overruns = 0
        self._overrun_streak = 0
        self._last_tick_at = time.monotonic()

        self.params = {
            "amplitude_yaw": 30.0,    # degrees, lateral wave
            "amplitude_pitch": 18.0,  # degrees, dorsal wave
            "phase_lag": 60.0,        # degrees between successive same-axis joints
            "freq_hz": 0.5,           # wave frequency (speed)
            "turn_bias": 18.0,        # steering authority, degrees
            "wave_offset": 90.0,      # degrees between the dorsal and lateral wave
        }

        self.phase = 0.0             # radians, monotonically advancing
        self.pending = []
        n = len(cfg.SERVO_IDS)
        self.output = {i: 0.0 for i in range(n)}   # loop-thread-only working copy
        self.last_angles = {i: 0.0 for i in range(n)}
        self.telemetry = {}
        self._tele_idx = 0

    # ------------------------------------------------------------------
    # lifecycle
    # ------------------------------------------------------------------

    def start(self):
        if self.thread and self.thread.is_alive():
            return
        self.stop_event.clear()
        self.loop_exited.clear()
        # First thing this robot ever does on boot: make sure torque is on
        # and every joint eases back to its calibrated mean position. No
        # gait runs until an explicit move command arrives.
        self.pending.append(("torque", True))
        self.pending.append(("home", None))
        self.thread = threading.Thread(target=self._loop, name="gait-loop",
                                       daemon=True)
        self.thread.start()

    def panic_stop(self):
        """Cut torque right now. Called from the signal handler.

        Deliberately does not touch the lock, the queue, or the loop
        thread -- it goes straight at the bus's raw broadcast path. When
        the Pi is being shut down, the useful thing is that the servos let
        go before the OS starts unmounting, not that our internal state is
        tidy.
        """
        self.running = False
        try:
            self.bus.emergency_torque_off()
        except Exception:                                   # noqa: BLE001
            pass

    def shutdown(self):
        """Stop the control loop, then release the hardware.

        Ordering matters. The loop thread is the only intended writer on a
        half-duplex bus, so we ask it to stop and *wait for it to confirm
        it has left* before writing anything ourselves. The old code
        joined with a timeout and then wrote regardless, which meant a
        slow tick produced two writers talking over each other on the way
        out -- the exact condition that leaves a servo latched at its last
        goal with torque still on.

        If the loop really is wedged, we still release torque: the raw
        broadcast path does not need the loop, the lock, or a healthy bus.
        """
        self.stop_event.set()
        if self.thread and self.thread.is_alive():
            if not self.loop_exited.wait(timeout=2.0):
                log.error("control loop did not stop within 2s -- releasing "
                          "torque over its head")
        self.bus.emergency_torque_off()
        self.bus.torque_all(False)
        self._torque_on = False

    # ------------------------------------------------------------------
    # public, thread-safe command API (called from Flask routes)
    # ------------------------------------------------------------------

    @property
    def mode(self):
        """Coarse state for the UI: estop / running / idle."""
        if self._locked():
            return "estop"
        return "running" if self.running else "idle"

    def _locked(self):
        return self.estopped or self.battery_cutoff or self.bus_fault

    def note_contact(self):
        """Feed the deadman. Every API route calls this.

        The UI's 200 ms status poll is what normally keeps it fed, so the
        timeout measures "is a browser still attached", not "did the
        operator press a button recently" -- otherwise driving in a
        straight line for ten seconds would trip it.
        """
        now = time.monotonic()
        with self.lock:
            self._last_contact = now
            if self.link_lost:
                self.link_lost = False
                log.info("operator link restored")

    def select_gait(self, gait):
        """Pick which gait the next/current move uses. Safe to call while
        moving -- the phase keeps advancing across the switch and the slew
        limiter ramps the pose over, so it's a blend, not a jump."""
        with self.lock:
            if gait in GAIT_IDS:
                self.gait = gait

    def _ensure_torque(self):
        """Queue a torque-on if the idle release has since dropped it.

        Called by every command that is about to make the robot move.
        Must be called with self.lock held.
        """
        if not self._torque_on:
            self.pending.append(("torque", True))

    def move(self, direction):
        """direction: 1 forward, -1 backward, 0 stop."""
        with self.lock:
            if self._locked():
                return
            if direction == 0:
                self.running = False
                self.turn = 0
                self._idle_since = time.monotonic()
            else:
                self.direction = 1 if direction > 0 else -1
                self._ensure_torque()
                self.running = True

    def set_direction(self, direction):
        with self.lock:
            self.direction = 1 if direction >= 0 else -1

    def set_turn(self, turn, engage=False):
        """Latch a steering command. With engage=True (what the left/right
        buttons send) this also starts the gait if the robot is sitting
        idle -- pressing "left" on a stopped robot should make it go left,
        not silently arm a bias that never gets used."""
        with self.lock:
            if self._locked():
                return
            try:
                self.turn = _clamp(int(turn), -1, 1)
            except (TypeError, ValueError):
                return
            if engage and self.turn != 0:
                self._ensure_torque()
                self.running = True

    def set_params(self, **kwargs):
        """Live-tune the gait. Every value is range-checked, not trusted.

        Rejecting NaN/inf explicitly matters: `float("nan")` compares
        False against every bound, so a naive clamp lets it through, and
        NaN propagates all the way to a servo tick value as garbage.
        """
        with self.lock:
            for k, v in kwargs.items():
                if k not in self.params or v is None:
                    continue
                try:
                    value = float(v)
                except (TypeError, ValueError):
                    log.warning("ignoring non-numeric %s=%r", k, v)
                    continue
                if not math.isfinite(value):
                    log.warning("ignoring non-finite %s=%r", k, v)
                    continue
                lo, hi = PARAM_LIMITS.get(k, (-1e6, 1e6))
                clamped = _clamp(value, lo, hi)
                if clamped != value:
                    log.warning("%s=%.3f out of range [%.1f, %.1f] -- clamped to %.3f",
                                k, value, lo, hi, clamped)
                self.params[k] = clamped

    def home(self):
        with self.lock:
            if self._locked():
                return
            self.running = False
            self.turn = 0
            self._idle_since = time.monotonic()
            self._ensure_torque()
            self.pending.append(("home", None))

    def estop(self):
        """Latch emergency stop and drop torque immediately.

        The queued ("torque", False) still runs on the next tick to make
        the state consistent, but E-STOP does not wait for a tick: it
        fires the raw broadcast torque-off first. At 30 Hz a tick is 33 ms
        of extra travel, and more to the point the queue is exactly what
        is not draining if something has gone wrong.
        """
        with self.lock:
            self.estopped = True
            self.running = False
            self.turn = 0
            self._idle_since = time.monotonic()
            self.pending.append(("torque", False))
        self.bus.emergency_torque_off()
        self._torque_on = False
        log.warning("E-STOP engaged -- torque released on all servos")

    def resume(self):
        """Clears the manual E-STOP latch unconditionally. Clears the
        battery-cutoff latch only if the pack has actually recovered past
        LOW_VOLTAGE_RESUME_V, and the bus-fault latch only if the bus has
        actually reconnected -- otherwise this is a no-op and torque stays
        off, no matter how many times it's called."""
        with self.lock:
            if self.battery_cutoff:
                recovered = (self.last_voltage is not None
                             and self.last_voltage >= self.cfg.LOW_VOLTAGE_RESUME_V)
                if not recovered:
                    log.info("resume refused: pack at %s V, needs %.1f V",
                             self.last_voltage, self.cfg.LOW_VOLTAGE_RESUME_V)
                    return
                self.battery_cutoff = False
                self._low_voltage_streak = 0
            if self.bus_fault:
                if self.bus.degraded:
                    log.info("resume refused: servo bus still degraded")
                    return
                self.bus_fault = False
            self.estopped = False
            self.running = False
            self.turn = 0
            self.pending.append(("torque", True))

    def get_status(self):
        with self.lock:
            return {
                "mode": self.mode,
                "gait": self.gait,
                "running": self.running,
                "direction": self.direction,
                "turn": self.turn,
                "params": dict(self.params),
                "estopped": self.estopped,
                "battery_cutoff": self.battery_cutoff,
                "bus_fault": self.bus_fault,
                "link_lost": self.link_lost,
                "last_voltage": self.last_voltage,
                "low_voltage_cutoff": self.cfg.LOW_VOLTAGE_CUTOFF_V,
                "low_voltage_resume": self.cfg.LOW_VOLTAGE_RESUME_V,
                "angles": dict(self.last_angles),
                "telemetry": dict(self.telemetry),
                "simulate": self.bus.simulate,
                "simulate_reason": self.bus.simulate_reason,
            }

    def health(self):
        """Machine-readable liveness, for /api/health and the watchdog.

        `healthy` is what decides whether we keep petting systemd. It is
        deliberately narrow: a stopped robot, an e-stop, a flat battery
        and a degraded bus are all *correct* states to be in and must not
        trigger a restart. Only the loop itself failing to run counts,
        because that is the one thing restarting actually fixes.
        """
        now = time.monotonic()
        with self.lock:
            since_tick = now - self._last_tick_at
            overrun_streak = self._overrun_streak
            ticks = self.loop_ticks
            overruns = self.loop_overruns
        stalled = since_tick > max(2.0, 20.0 / self.cfg.CONTROL_LOOP_HZ)
        unhealthy = stalled or overrun_streak >= self.cfg.LOOP_UNHEALTHY_TICKS
        return {
            "healthy": not unhealthy,
            "loop_alive": bool(self.thread and self.thread.is_alive()),
            "seconds_since_tick": round(since_tick, 2),
            "ticks": ticks,
            "overruns": overruns,
            "overrun_streak": overrun_streak,
            "torque_enabled": self._torque_on,
            "bus": self.bus.health(),
        }

    # ------------------------------------------------------------------
    # the loop -- sole hardware writer
    # ------------------------------------------------------------------

    def _loop(self):
        hz = self.cfg.CONTROL_LOOP_HZ
        dt = 1.0 / hz
        telemetry_tick = 0

        try:
            while not self.stop_event.is_set():
                # monotonic, never time.time(): see the module docstring.
                loop_start = time.monotonic()

                self._check_deadman(loop_start)
                self._check_bus_health()

                with self.lock:
                    self._last_tick_at = loop_start
                    self.loop_ticks += 1
                    running = self.running
                    gait = self.gait
                    direction = self.direction
                    turn = self.turn
                    params = dict(self.params)
                    pending, self.pending = self.pending, []

                for action, value in pending:
                    if action == "torque":
                        self.bus.torque_all(value)
                        self._torque_on = bool(value)
                        if not value:
                            self._idle_since = time.monotonic()
                    elif action == "home":
                        self._go_home()

                if running:
                    self._step(dt, gait, direction, turn, params)
                # idle / estop: no new writes, servos hold their last pose

                # ~once/second: rotate through servos for position/temp/load
                # telemetry, and use whichever reading comes back to check the
                # pack voltage (every servo reports the same shared rail).
                # Skipped while degraded -- a read on a dead bus is the most
                # expensive thing we can do and tells us nothing new.
                telemetry_tick += 1
                if telemetry_tick >= hz:
                    telemetry_tick = 0
                    if not self.bus.simulate and not self.bus.degraded:
                        self._poll_one_telemetry()
                    self._check_idle_release()

                elapsed = time.monotonic() - loop_start
                self._note_tick_time(elapsed, dt)
                # A bounded wait rather than sleep(): shutdown then takes
                # effect within one tick instead of always costing a full
                # sleep period, which keeps us inside our shutdown budget.
                self.stop_event.wait(max(0.0, dt - elapsed))
        except Exception:                                   # noqa: BLE001
            # A crash in here used to kill the thread silently: the web UI
            # kept answering, the servos kept holding their last pose, and
            # nothing moved again until someone power-cycled it. Now it is
            # loud, the hardware is safed, and health() reports the loop
            # dead so the watchdog restarts the process.
            log.exception("control loop crashed -- releasing torque")
            try:
                self.bus.emergency_torque_off()
            except Exception:                               # noqa: BLE001
                pass
            with self.lock:
                self.running = False
                self.estopped = True
        finally:
            # Tells shutdown() that nothing else will touch the bus from
            # this thread, so it is safe for another thread to write.
            self.loop_exited.set()
            log.info("control loop stopped after %d ticks (%d overruns)",
                     self.loop_ticks, self.loop_overruns)

    # -- per-tick interlocks -------------------------------------------

    def _note_tick_time(self, elapsed, dt):
        if elapsed <= dt * self.cfg.LOOP_OVERRUN_RATIO:
            self._overrun_streak = 0
            return
        self.loop_overruns += 1
        self._overrun_streak += 1
        log.warning("control tick took %.0f ms (budget %.0f ms) -- %d in a row",
                    elapsed * 1000, dt * 1000, self._overrun_streak)

    def _check_deadman(self, now):
        """Stop the gait if the operator's browser has gone quiet."""
        timeout = self.cfg.COMMAND_TIMEOUT_S
        if timeout <= 0:
            return
        with self.lock:
            if not self.running or self.link_lost:
                return
            silent = now - self._last_contact
            if silent < timeout:
                return
            self.link_lost = True
            self.running = False
            self.turn = 0
            self._idle_since = now
        log.error("DEADMAN: no contact from any client for %.1fs -- gait stopped "
                  "(torque held; reconnect and drive again to resume)", silent)

    def _check_bus_health(self):
        """Latch a fault if the servo bus stopped answering, and retry it."""
        if self.bus.simulate:
            return
        if self.bus.degraded:
            if not self.bus_fault:
                with self.lock:
                    self.bus_fault = True
                    self.running = False
                    self.turn = 0
                self._torque_on = False
                log.error("BUS FAULT: servo bus degraded -- gait stopped and "
                          "torque released")
            self.bus.poll_reconnect()

    def _check_idle_release(self):
        """Drop torque once the robot has been parked and unattended a while."""
        after = getattr(self.cfg, "IDLE_TORQUE_RELEASE_S", 0)
        if not after or not self._torque_on:
            return
        now = time.monotonic()
        with self.lock:
            if self.running or self._locked():
                self._idle_since = now
                return
            idle_for = now - self._idle_since
            unattended = now - self._last_contact
        if idle_for < after or unattended < after:
            return
        log.info("idle %.0fs with no client -- releasing torque to save the pack",
                 idle_for)
        self.bus.torque_all(False)
        self._torque_on = False

    def _go_home(self):
        log.info("aligning all joints to calibrated mean position")
        n = len(self.cfg.SERVO_IDS)
        angles = {i: 0.0 for i in range(n)}
        self.bus.set_angles(angles, speed=self.cfg.HOME_SPEED, acc=self.cfg.HOME_ACC)
        self.output = dict(angles)
        with self.lock:
            self.last_angles = dict(angles)
            self.phase = 0.0

    # ------------------------------------------------------------------
    # gait math
    # ------------------------------------------------------------------

    def _step(self, dt, gait, direction, turn, p):
        freq = p["freq_hz"]
        self.phase = (self.phase + TWO_PI * freq * dt) % TWO_PI

        targets = self._targets(gait, self.phase, p, direction, turn)

        # Slew-limit so gait switches / direction reversals ramp instead of
        # stepping. Under normal running this never binds.
        max_step = MAX_SLEW_DEG_PER_S * dt
        out = {}
        for i, target in targets.items():
            prev = self.output.get(i, 0.0)
            out[i] = prev + _clamp(target - prev, -max_step, max_step)
        self.output = out

        # scale onboard servo speed with wave frequency so faster gaits
        # don't lag behind the commanded trajectory
        speed = int(_clamp(400 + abs(freq) * 2500, 300, 4000))
        self.bus.set_angles(out, speed=speed, acc=40)
        with self.lock:
            self.last_angles = dict(out)

    def _targets(self, gait, phase, p, direction, turn):
        """Evaluate one gait at one instant. Returns {joint_index: degrees},
        already clamped to the per-axis soft limits."""
        n_lat = len(self.lat_idx)
        n_dor = len(self.dor_idx)

        amp_y = p["amplitude_yaw"]
        amp_p = p["amplitude_pitch"]
        lag = math.radians(p["phase_lag"])
        offset = math.radians(p["wave_offset"])
        bias = p["turn_bias"] * turn
        d = direction

        # Differential steering gain: scales a wave's amplitude linearly from
        # head to tail so one end sweeps wider than the other and the whole
        # body tracks an arc. This is how you steer a gait whose contact
        # patches are set by amplitude (sidewinding, rolling) -- adding a
        # constant offset there would just tilt the body, not turn it.
        grad_k = _clamp(p["turn_bias"] / 45.0, 0.0, 0.8) * turn

        def grad(n, count):
            if count < 2 or grad_k == 0.0:
                return 1.0
            return 1.0 + grad_k * (2.0 * n / (count - 1) - 1.0)

        lat = [0.0] * n_lat
        dor = [0.0] * n_dor

        if gait == "slither":
            # Flat serpenoid wave. Yaw only -- the reference gait, and the
            # one that needs belly friction anisotropy to actually translate.
            for n in range(n_lat):
                lat[n] = amp_y * math.sin(phase + d * n * lag) + bias

        elif gait == "sinus_lift":
            # Lateral undulation plus Hirose's sinus lifting: the vertical
            # wave runs at twice the lateral wave's frequency, so the body
            # is lifted over the half-cycles where a segment would otherwise
            # be dragged backwards, and planted over the half-cycles that
            # push it forwards. That asymmetry is what produces net
            # displacement on a surface with no directional friction.
            for n in range(n_lat):
                lat[n] = amp_y * math.sin(phase + d * n * lag) + bias
            for n in range(n_dor):
                dor[n] = amp_p * math.sin(2.0 * (phase + d * (n + 0.5) * lag))

        elif gait == "sidewind":
            # Both planes at the same spatial and temporal frequency, a
            # quarter cycle apart. Each body section traces an ellipse: it
            # is lifted while it swings forward and planted while it pushes,
            # so the contact patches never slide. Steered differentially.
            for n in range(n_lat):
                lat[n] = amp_y * grad(n, n_lat) * math.sin(phase + d * n * lag)
            for n in range(n_dor):
                dor[n] = amp_p * math.sin(phase + d * (n + 0.5) * lag + offset)

        elif gait == "roll":
            # No spatial lag: every joint in a plane holds the same angle, so
            # the body is one constant-curvature arc. Sweeping the two planes
            # in quadrature rotates that arc about the spine and the robot
            # rolls sideways. Both planes must share an amplitude or the arc
            # is an ellipse and it wobbles instead of rolling, so take the
            # smaller of the two (pitch is usually the tighter limit).
            amp = min(amp_y, amp_p, self.pitch_limit, self.yaw_limit)
            for n in range(n_lat):
                lat[n] = amp * grad(n, n_lat) * math.cos(d * phase)
            for n in range(n_dor):
                dor[n] = amp * grad(n, n_dor) * math.sin(d * phase)

        elif gait == "helix":
            # The rolling arc with spatial lag added, which bends the arc into
            # a helix. Rotating a helix about its own axis screws it forward,
            # so unlike `roll` this translates along the spine -- and it is
            # what grips and climbs a pole or the inside of a pipe. Steering
            # tapers the helix into a cone, which curves the screw axis.
            amp = min(amp_y, amp_p, self.pitch_limit, self.yaw_limit)
            for n in range(n_lat):
                lat[n] = amp * grad(n, n_lat) * math.cos(d * phase + n * lag)
            for n in range(n_dor):
                dor[n] = amp * grad(n, n_dor) * math.sin(d * phase + (n + 0.5) * lag)

        elif gait == "inchworm":
            # Rectilinear crawl: a vertical arch travels head-to-tail, the
            # lifted section shifts forward, the planted sections hold. Yaw
            # joints are used only to hold a steering bend.
            for n in range(n_lat):
                lat[n] = bias
            for n in range(n_dor):
                dor[n] = amp_p * math.sin(phase + d * n * lag)

        elif gait == "pivot":
            # Curl the whole body into a C, then run a wave along it. The
            # wave drives the body around the curve, and because the curve
            # closes on itself the robot rotates about its own centre rather
            # than going anywhere.
            #
            # A pivot has no "straight ahead", so there is nothing for the
            # turn input to be neutral about: left/right pick the spin
            # directly, and with no steering held, forward/reverse pick it
            # instead. The curl and the wave travel must share that sign or
            # they fight each other.
            spin = turn if turn else d
            curl = max(p["turn_bias"], amp_y * 0.9) * spin
            for n in range(n_lat):
                lat[n] = amp_y * 0.6 * math.sin(phase + spin * n * lag) + curl
            for n in range(n_dor):
                dor[n] = amp_p * math.sin(2.0 * (phase + spin * (n + 0.5) * lag))

        angles = {}
        for n, i in enumerate(self.lat_idx):
            angles[i] = _clamp(lat[n], -self.yaw_limit, self.yaw_limit)
        for n, i in enumerate(self.dor_idx):
            angles[i] = _clamp(dor[n], -self.pitch_limit, self.pitch_limit)
        return angles

    # ------------------------------------------------------------------
    # telemetry / battery
    # ------------------------------------------------------------------

    def _poll_one_telemetry(self):
        n = len(self.cfg.SERVO_IDS)
        idx = self._tele_idx % n
        self._tele_idx += 1
        fb = self.bus.read_feedback(idx)

        with self.lock:
            self.telemetry[idx] = fb

        voltage = fb.get("voltage")
        if voltage is None:
            # Either the read failed or servo_bus rejected the value as
            # implausible. An unknown voltage is not a low voltage, and it
            # is not a good one either -- leave the streak alone so a
            # dropout in the middle of a real sag doesn't reset the count.
            return
        with self.lock:
            self.last_voltage = voltage

        if voltage > self.cfg.LOW_VOLTAGE_CUTOFF_V:
            self._low_voltage_streak = 0
            return

        # Require consecutive confirmations. A single low sample off a bus
        # that back-EMF just disturbed is a corrupted byte far more often
        # than it is a flat pack, and a spurious cutoff mid-gait drops the
        # snake on its belly for no reason.
        self._low_voltage_streak += 1
        need = getattr(self.cfg, "LOW_VOLTAGE_CONFIRM_SAMPLES", 1)
        if self._low_voltage_streak < need:
            log.warning("low voltage sample %.2fV (%d of %d needed to trip)",
                        voltage, self._low_voltage_streak, need)
            return
        self._trigger_battery_cutoff(voltage)

    def _trigger_battery_cutoff(self, voltage):
        with self.lock:
            if self.battery_cutoff:
                return  # already latched, nothing new to do
            self.battery_cutoff = True
            self.running = False
            self.turn = 0
            self.pending.append(("torque", False))
        log.error("LOW VOLTAGE %.2fV <= cutoff %.1fV -- torque cut on all servos",
                  voltage, self.cfg.LOW_VOLTAGE_CUTOFF_V)
