"""
Thin wrapper around the Feetech/Waveshare ST3215 SDK.

Handles the things the rest of the app shouldn't have to think about:

1. The SDK gets distributed under a couple of different package names
   depending on where you got it from (Waveshare's own download vs. the
   community `scservo_sdk` / `STservo_sdk` forks). We try both.
2. If no SDK is importable, or the serial port can't be opened (robot not
   plugged in yet), the bus drops into SIMULATE mode: every write is
   accepted and remembered, every read returns the last written value.
3. **Surviving a bus that has been electrically disturbed.** Twelve
   servos on a shared half-duplex line, decelerating together, inject
   enough noise to flip bits in flight. The stock SDK does not recover
   from that on its own, so this wrapper adds the recovery around it.

Degrees <-> ticks: ST3215 position registers are 0-4095 over 360 degrees
(4096 ticks/rev), center = 2048.


WHAT WAS WRONG BEFORE, AND WHY IT MATTERED
------------------------------------------
Four defects here turned an electrical glitch into a wedged robot and,
eventually, a corrupted card:

* **Errors were invisible.** `WritePosEx` returns a communication result
  code; it does not raise. Wrapping it in try/except caught nothing, so
  every failed write looked like a success and the robot silently drifted
  from the pose the code believed it was in.

* **A desynced bus stayed desynced forever.** The SDK's `clearPort()`
  calls `serial.flush()`, which drains the *output* buffer. It does not
  discard *input*. So once noise put stray bytes in the receive buffer,
  every subsequent packet was parsed one byte out of phase, forever. That
  is the "worked fine, then went permanently flaky after one bump"
  failure, and no amount of retrying fixes it -- only a buffer reset does.

* **Failure was expensive, not cheap.** The SDK waits for replies with a
  *busy spin*, not a sleep, bounded by LATENCY_TIMER (50 ms stock). One
  non-answering servo therefore costs 50 ms of 100% CPU per transaction.
  Twelve of them, at 30 Hz, is more than a full second of spin per tick
  with a core pinned -- the control loop stops, the Pi's own current draw
  spikes, and it does that at precisely the moment the rail is already
  sagging. Recovery made the brown-out more likely, not less.

* **Nothing ever gave up.** There was no point at which the bus said "I
  am not working" and cut torque. It just kept trying while the servos
  held whatever pose they were last commanded.

So: results are checked, the input buffer is reset after any failure, the
reply timeout is a sane few milliseconds, consecutive failures trip a
degraded state that cuts torque and reconnects with backoff, and there is
a torque-off path that works even when the SDK layer is unusable.
"""

import importlib
import logging
import sys
import threading
import time

log = logging.getLogger("servo_bus")

_SDK = None
_SDK_SOURCE = None
_SDK_PORT_MODULE = None
_SDK_IMPORT_ERRORS = []
for _name in ("scservo_sdk", "STservo_sdk"):
    try:
        _SDK = importlib.import_module(_name)
        _SDK_SOURCE = _name
        try:
            _SDK_PORT_MODULE = importlib.import_module(_name + ".port_handler")
        except ImportError:
            _SDK_PORT_MODULE = None
        break
    except ImportError as _exc:
        # Two very different failures land here and used to look identical:
        # the SDK genuinely isn't installed, or it IS present but one of
        # *its* dependencies (pyserial) is missing. The second one is the
        # common post-reflash case and reporting it as "no SDK" sends you
        # looking in the wrong place, so keep the real message.
        _SDK_IMPORT_ERRORS.append("%s: %s" % (_name, _exc))
        continue

PortHandler = getattr(_SDK, "PortHandler", None)
sms_sts = getattr(_SDK, "sms_sts", None)
COMM_SUCCESS = getattr(_SDK, "COMM_SUCCESS", 0)
BROADCAST_ID = getattr(_SDK, "BROADCAST_ID", 0xFE)

TICKS_PER_DEG = 4096.0 / 360.0
CENTER = 2048

# ST3215 control table addresses (from the Feetech/Waveshare memory map).
ADDR_TORQUE_ENABLE = 40
ADDR_ACC = 41
ADDR_PRESENT_POSITION = 56   # 2 bytes
ADDR_PRESENT_LOAD = 60       # 2 bytes
ADDR_PRESENT_VOLTAGE = 62    # 1 byte, units of 0.1V
ADDR_PRESENT_TEMPERATURE = 63  # 1 byte, deg C


def _torque_packet(servo_id, enable):
    """Build a raw WRITE-1-byte torque packet without touching the SDK.

    Used by the emergency path. It has to work when the SDK object may be
    mid-transaction, half-initialised, or holding a lock we cannot get --
    so it is eight literal bytes and a checksum, written straight at the
    port. Broadcast (0xFE) expects no reply, so there is nothing to wait
    for and nothing that can time out.
    """
    packet = [0xFF, 0xFF, servo_id & 0xFF, 4, 3, ADDR_TORQUE_ENABLE,
              1 if enable else 0]
    packet.append((~sum(packet[2:])) & 0xFF)
    return bytes(packet)


def _open_failure_hint(exc, port_name):
    """Map a port-open failure onto the thing you actually have to change.

    All three of these come back as one-line OS errors that say nothing
    about the Pi-specific setup behind them, and all three are what a
    fresh SD card gives you before the UART has been configured.
    """
    text = str(exc).lower()
    if "permission" in text or isinstance(exc, PermissionError):
        return ("no permission to open %s -- add yourself to the dialout "
                "group: sudo usermod -aG dialout $USER, then log out and "
                "back in (or run with sudo)" % port_name)
    if "no such file" in text or "could not open" in text:
        return ("%s does not exist -- the UART is not enabled yet. Run "
                "sudo raspi-config -> Interface Options -> Serial Port "
                "(login shell: No, hardware: Yes), add dtoverlay=disable-bt "
                "to /boot/firmware/config.txt, sudo systemctl disable "
                "hciuart, and reboot. See the header of config.py."
                % port_name)
    if "busy" in text or "resource temporarily unavailable" in text:
        return ("%s is held by another process -- usually the serial login "
                "console. sudo systemctl disable --now "
                "serial-getty@ttyAMA0.service serial-getty@ttyS0.service, "
                "and remove console=serial0,115200 from "
                "/boot/firmware/cmdline.txt" % port_name)
    return "check the UART setup notes at the top of config.py"


class ServoBus:
    def __init__(self, cfg):
        self.cfg = cfg
        self.simulate = _SDK_SOURCE is None
        # Why we fell back, in one line, kept on the object rather than
        # only written to the log. A log line scrolls past or lands in a
        # journal nobody is tailing; this one reaches health(), the status
        # API and the UI badge, so the answer is wherever you are looking.
        self.simulate_reason = ""
        self._open_error = ""
        self.port = None
        self.packet = None
        self._sim_positions = {sid: 0.0 for sid in cfg.SERVO_IDS}

        # One lock guards every transaction. The gait loop is the only
        # intended writer, but shutdown and the emergency path can come
        # from a signal handler or another thread, and a half-duplex bus
        # cannot survive two overlapping conversations.
        self._lock = threading.RLock()

        self.consecutive_errors = 0
        self.total_errors = 0
        self.total_writes = 0
        self.degraded = False
        self._backoff_i = 0
        self._retry_at = 0.0
        self._last_success = time.monotonic()

        if self.simulate:
            self.simulate_reason = ("servo SDK not importable (%s)"
                                    % ("; ".join(_SDK_IMPORT_ERRORS)
                                       or "no detail"))
            log.warning("no scservo_sdk / STservo_sdk importable -- SIMULATE mode")
            for detail in _SDK_IMPORT_ERRORS:
                log.warning("  import failed -- %s", detail)
            if any("serial" in d for d in _SDK_IMPORT_ERRORS):
                log.warning("  the SDK is there but pyserial is not: "
                            "pip install pyserial  (or: sudo apt install python3-serial)")
            return

        self._tune_sdk()
        if not self._open():
            self.simulate_reason = ("could not open %s: %s"
                                    % (self.cfg.SERVO_PORT,
                                       self._open_error or "unknown"))
            log.warning("hardware init failed -- SIMULATE mode")
            self.simulate = True
        else:
            log.info("servo bus LIVE on %s @ %d via %s",
                     self.cfg.SERVO_PORT, self.cfg.SERVO_BAUDRATE, _SDK_SOURCE)

        self._announce()

    def _announce(self):
        """Say, at construction, what state the bus came up in and why.

        This lived in the pre-hardening version and the rewrite dropped it,
        which is what made a silent fallback so hard to chase. It belongs
        here rather than in app.py so that every entry point -- the web
        app, calibrate.py, doctor.py, a REPL -- gets the same answer
        without having to remember to ask.
        """
        if self.simulate:
            log.warning("=" * 68)
            log.warning("SERVO BUS IN SIMULATE MODE -- nothing will physically move")
            log.warning("reason: %s", self.simulate_reason or "unknown")
            log.warning("port=%s baud=%s sdk=%s python=%s",
                        self.cfg.SERVO_PORT, self.cfg.SERVO_BAUDRATE,
                        _SDK_SOURCE or "none", sys.executable)
            log.warning("=" * 68)
            return
        self._report_ping_sweep()

    def _report_ping_sweep(self):
        """Ping every configured ID once and log what answered.

        Diagnostic only. A silent bus stays LIVE rather than dropping to
        simulate -- the servo rail may legitimately be powered up after
        the app starts -- so this exists purely to make "port opened but
        nobody is home" visible at boot instead of ten minutes later.

        Deliberately does not route failures through _note_error(): a
        diagnostic must never be able to trip the degraded latch and cut
        torque on a bus that is actually fine.
        """
        if self.packet is None:
            return
        alive, silent = [], []
        with self._lock:
            for sid in self.cfg.SERVO_IDS:
                try:
                    _model, comm, _err = self.packet.ping(sid)
                    (alive if comm == COMM_SUCCESS else silent).append(sid)
                except Exception:                           # noqa: BLE001
                    silent.append(sid)
            self._reset_input()

        if not silent:
            log.info("all %d servos answered: %s", len(alive),
                     ", ".join(str(s) for s in alive))
        elif not alive:
            log.error("port %s opened but NO servo answered -- check the servo "
                      "power rail, TX/RX orientation and shared ground",
                      self.cfg.SERVO_PORT)
        else:
            log.warning("only %d/%d servos answered (missing: %s)",
                        len(alive), len(self.cfg.SERVO_IDS),
                        ", ".join(str(s) for s in silent))

    # -- setup ------------------------------------------------------------

    def _tune_sdk(self):
        """Shrink the SDK's reply timeout from its stock 50 ms.

        LATENCY_TIMER is a module-level constant read inside
        setPacketTimeout(), so setting it on the module is the supported
        way to change it without vendoring the SDK. See the comment on
        SERVO_REPLY_TIMEOUT_MS in config.py for why 50 ms is dangerous
        here specifically.
        """
        ms = getattr(self.cfg, "SERVO_REPLY_TIMEOUT_MS", 6)
        if _SDK_PORT_MODULE is not None:
            _SDK_PORT_MODULE.LATENCY_TIMER = ms
            log.info("SDK reply timeout set to %d ms (was %s)", ms, 50)

    def _open(self):
        try:
            self.port = PortHandler(self.cfg.SERVO_PORT)
            self.packet = sms_sts(self.port)
            if not self.port.openPort():
                raise IOError("could not open %s" % self.cfg.SERVO_PORT)
            if not self.port.setBaudRate(self.cfg.SERVO_BAUDRATE):
                raise IOError("could not set baud rate")
            self._reset_input()
            log.info("connected via %s on %s @ %d",
                     _SDK_SOURCE, self.cfg.SERVO_PORT, self.cfg.SERVO_BAUDRATE)
            self.consecutive_errors = 0
            self.degraded = False
            self._backoff_i = 0
            self._last_success = time.monotonic()
            return True
        except Exception as exc:                            # noqa: BLE001
            self._open_error = "%s: %s" % (type(exc).__name__, exc)
            log.warning("bus open failed: %s", exc)
            log.warning("  %s", _open_failure_hint(exc, self.cfg.SERVO_PORT))
            self.port = None
            self.packet = None
            return False

    def _reset_input(self):
        """Throw away anything sitting in the receive buffer.

        This is the single most important line in the file. Stray bytes
        from an electrical disturbance permanently desync every packet
        that follows, and the SDK's own clearPort() does not do this -- it
        flushes output. Called after every failed transaction so a glitch
        costs one packet instead of the rest of the session.
        """
        try:
            ser = getattr(self.port, "ser", None)
            if ser is not None:
                ser.reset_input_buffer()
        except Exception:                                   # noqa: BLE001
            pass

    # -- transaction plumbing ---------------------------------------------

    def _note_ok(self):
        self.consecutive_errors = 0
        self._last_success = time.monotonic()
        if self.degraded:
            self.degraded = False
            self._backoff_i = 0
            log.warning("servo bus recovered")

    def _note_error(self, what, detail):
        self.consecutive_errors += 1
        self.total_errors += 1
        self._reset_input()
        log.warning("bus %s failed (%s) -- %d consecutive",
                    what, detail, self.consecutive_errors)
        if (not self.degraded
                and self.consecutive_errors >= self.cfg.BUS_ERROR_TRIP_COUNT):
            self._enter_degraded()

    def _enter_degraded(self):
        self.degraded = True
        self._backoff_i = 0
        self._retry_at = time.monotonic()
        log.error("servo bus DEGRADED after %d consecutive failures -- "
                  "closing port; gait will be stopped and torque released",
                  self.consecutive_errors)
        try:
            if self.port is not None:
                self.port.closePort()
        except Exception:                                   # noqa: BLE001
            pass
        self.port = None
        self.packet = None

    def poll_reconnect(self):
        """Called once per control tick while degraded. Retries with backoff.

        Returns True if the bus came back on this call.
        """
        if self.simulate or not self.degraded:
            return False
        now = time.monotonic()
        if now < self._retry_at:
            return False
        backoff = self.cfg.BUS_RECONNECT_BACKOFF_S
        delay = backoff[min(self._backoff_i, len(backoff) - 1)]
        self._backoff_i += 1
        self._retry_at = now + delay
        log.info("attempting servo bus reconnect (next retry in %.0fs if this fails)",
                 delay)
        if self._open():
            log.warning("servo bus reconnected -- torque stays OFF until you "
                        "clear the fault from the UI")
            return True
        return False

    def _usable(self):
        return not self.simulate and self.packet is not None and not self.degraded

    # -- conversion -----------------------------------------------------

    def _deg_to_ticks(self, joint_index, angle_deg):
        # Absolute last line of defense: no command may ever ask for more
        # than HARD_ANGLE_LIMIT_DEG off mean, no matter what the caller
        # (gait math, a UI slider, a bad config edit) asked for.
        hard_limit = self.cfg.HARD_ANGLE_LIMIT_DEG
        # NaN would slip through a plain min/max comparison chain and be
        # written to the bus as garbage, so reject it explicitly first.
        if angle_deg != angle_deg:                          # NaN
            angle_deg = 0.0
        angle_deg = max(-hard_limit, min(hard_limit, angle_deg))

        direction = self.cfg.SERVO_DIRECTION[joint_index]
        offset = self.cfg.SERVO_CENTER_OFFSET[joint_index]
        raw = CENTER + offset + int(round(direction * angle_deg * TICKS_PER_DEG))
        lo, hi = self.cfg.SERVO_TICK_LIMITS
        return max(lo, min(hi, raw))

    def _ticks_to_deg(self, joint_index, raw):
        direction = self.cfg.SERVO_DIRECTION[joint_index]
        offset = self.cfg.SERVO_CENTER_OFFSET[joint_index]
        return ((raw - CENTER - offset) / TICKS_PER_DEG) * direction

    # -- writes -----------------------------------------------------------

    def set_angle(self, joint_index, angle_deg, speed=None, acc=None):
        """Command one joint to an angle in degrees (relative to its calibrated 0)."""
        sid = self.cfg.SERVO_IDS[joint_index]
        speed = int(speed if speed is not None else self.cfg.SERVO_DEFAULT_SPEED)
        acc = int(acc if acc is not None else self.cfg.SERVO_DEFAULT_ACC)
        self._sim_positions[sid] = angle_deg

        if not self._usable():
            return self.simulate     # simulate "succeeds"; degraded does not

        raw = self._deg_to_ticks(joint_index, angle_deg)
        with self._lock:
            try:
                # WritePosEx -> writeTxRx -> (comm_result, servo_error).
                # Unpack it: comparing the whole tuple against COMM_SUCCESS
                # is always True, which turns every successful write into a
                # reported failure and then throws in the formatting.
                comm, err = self.packet.WritePosEx(sid, raw, speed, acc)
            except Exception as exc:                        # noqa: BLE001
                self._note_error("write id=%d" % sid, repr(exc))
                return False
            # The SDK reports failure by return code, not by raising. This
            # check is the difference between knowing the bus is broken
            # and believing every write landed.
            if comm != COMM_SUCCESS:
                self._note_error("write id=%d" % sid, "comm result %s" % comm)
                return False
            if err:
                # The servo answered, so the bus is fine -- it is reporting
                # its own trouble (overload / overheat / voltage). Worth
                # seeing, but it must not count toward the degraded trip or
                # a hot servo would take the whole bus down.
                log.warning("servo %d reports error flags 0x%02X", sid, err)
            self.total_writes += 1
            self._note_ok()
            return True

    def set_angles(self, angle_map, speed=None, acc=None):
        """angle_map: {joint_index: angle_deg}.

        Prefers one broadcast SYNC WRITE for the whole body: a single
        packet, no reply expected, so a control tick costs one ~100-byte
        transmission (about 1 ms at 1 Mbps) instead of twelve
        write-and-wait round trips. It also means all twelve servos latch
        their new goal on the same byte, which is what you actually want
        from a travelling wave.

        Falls back to per-servo writes if SERVO_USE_SYNC_WRITE is off or
        the group write isn't available in your SDK build.
        """
        speed = int(speed if speed is not None else self.cfg.SERVO_DEFAULT_SPEED)
        acc = int(acc if acc is not None else self.cfg.SERVO_DEFAULT_ACC)
        for idx, ang in angle_map.items():
            self._sim_positions[self.cfg.SERVO_IDS[idx]] = ang

        if not self._usable():
            return self.simulate

        if getattr(self.cfg, "SERVO_USE_SYNC_WRITE", True):
            if self._sync_write(angle_map, speed, acc):
                return True
            # _sync_write already accounted the error; don't also hammer
            # the bus with twelve individual retries in the same tick.
            return False

        ok = True
        for idx, ang in angle_map.items():
            ok = self.set_angle(idx, ang, speed, acc) and ok
        return ok

    def _sync_write(self, angle_map, speed, acc):
        group = getattr(self.packet, "groupSyncWrite", None)
        if group is None:
            return False
        speed = max(0, min(4000, speed))
        acc = max(0, min(254, acc))
        with self._lock:
            try:
                group.clearParam()
                for idx, ang in angle_map.items():
                    raw = self._deg_to_ticks(idx, ang)
                    group.addParam(self.cfg.SERVO_IDS[idx], [
                        acc,
                        raw & 0xFF, (raw >> 8) & 0xFF,
                        0, 0,
                        speed & 0xFF, (speed >> 8) & 0xFF,
                    ])
                result = group.txPacket()
                group.clearParam()
            except Exception as exc:                        # noqa: BLE001
                self._note_error("sync write", repr(exc))
                return False
            if result != COMM_SUCCESS:
                self._note_error("sync write", "comm result %s" % result)
                return False
            self.total_writes += 1
            self._note_ok()
            return True

    # -- reads ------------------------------------------------------------

    def read_feedback(self, joint_index):
        """Best-effort telemetry read: position/voltage/temperature/load.

        Four register reads, each of which waits for a reply. That is the
        most expensive thing this class does, which is why the gait engine
        only ever calls it for one joint per second, and never while the
        bus is degraded.
        """
        sid = self.cfg.SERVO_IDS[joint_index]
        if self.simulate:
            return {
                "position_deg": round(self._sim_positions.get(sid, 0.0), 1),
                "voltage": 12.4,
                "temperature": 32,
                "load": 0,
            }
        if not self._usable():
            return {"error": "bus degraded"}

        with self._lock:
            try:
                pos, r1, _ = self.packet.read2ByteTxRx(sid, ADDR_PRESENT_POSITION)
                volt, r2, _ = self.packet.read1ByteTxRx(sid, ADDR_PRESENT_VOLTAGE)
                temp, r3, _ = self.packet.read1ByteTxRx(sid, ADDR_PRESENT_TEMPERATURE)
                load, r4, _ = self.packet.read2ByteTxRx(sid, ADDR_PRESENT_LOAD)
            except Exception as exc:                        # noqa: BLE001
                self._note_error("read id=%d" % sid, repr(exc))
                return {"error": str(exc)}

            # Position is the mandatory field -- if that transaction didn't
            # complete, the servo isn't talking and the rest of the reply
            # is meaningless. The other three are reported individually
            # below so one bad byte doesn't discard the whole sample.
            if r1 != COMM_SUCCESS:
                self._note_error("read id=%d" % sid, "comm result %s" % r1)
                return {"error": "comm result %s" % r1}
            self._note_ok()

        # present-voltage register is in units of 0.1V on Feetech's memory
        # map. A reading outside the plausible band is a corrupted byte,
        # not a flat battery -- report it as unknown rather than tripping
        # (or, worse, masking) the low-voltage cutoff. See gait_engine.
        voltage = round(volt / 10.0, 1) if r2 == COMM_SUCCESS else None
        lo, hi = getattr(self.cfg, "VOLTAGE_PLAUSIBLE_RANGE_V", (0.0, 99.0))
        if voltage is not None and not (lo <= voltage <= hi):
            log.warning("implausible voltage reading %.1fV from id=%d -- ignoring",
                        voltage, sid)
            voltage = None

        return {
            "position_deg": round(self._ticks_to_deg(joint_index, pos), 1),
            "voltage": voltage,
            "temperature": temp if r3 == COMM_SUCCESS else None,
            "load": load if r4 == COMM_SUCCESS else None,
        }

    # -- torque / safety ----------------------------------------------------

    def set_torque(self, joint_index, enable):
        sid = self.cfg.SERVO_IDS[joint_index]
        if not self._usable():
            return
        with self._lock:
            try:
                # write1ByteTxRx -> writeTxRx -> (comm_result, servo_error).
                comm, err = self.packet.write1ByteTxRx(
                    sid, ADDR_TORQUE_ENABLE, 1 if enable else 0)
            except Exception as exc:                        # noqa: BLE001
                self._note_error("torque id=%d" % sid, repr(exc))
                return
            if comm != COMM_SUCCESS:
                self._note_error("torque id=%d" % sid, "comm result %s" % comm)
            else:
                if err:
                    log.warning("servo %d reports error flags 0x%02X", sid, err)
                self._note_ok()

    def torque_all(self, enable):
        """Normal-path torque change for every joint.

        Turning torque OFF also goes out as a broadcast first, so that a
        release still lands even if the per-servo conversation below is
        going to fail. There is no such thing as "too many ways to stop".
        """
        if not enable:
            self.emergency_torque_off()
        for i in range(len(self.cfg.SERVO_IDS)):
            self.set_torque(i, enable)

    def emergency_torque_off(self):
        """Cut torque on everything, as fast and as unconditionally as possible.

        This is the panic path: it runs from signal handlers, from the
        hard-exit timer, and from the E-STOP route, i.e. in contexts where
        the bus may already be degraded and another thread may be holding
        the lock mid-packet.

        So it deliberately does not use the SDK, does not wait for replies
        and does not care about errors. It writes a raw broadcast (ID
        0xFE) torque-disable -- eight bytes, ~80 us on the wire, no reply
        expected by protocol -- three times, then falls back to addressing
        each servo individually in case a broadcast got mangled. If it
        cannot take the lock within 200 ms it writes anyway: a corrupted
        packet on a bus we are abandoning costs nothing, and a snake left
        holding a stalled pose costs a battery.
        """
        if self.simulate or self.port is None:
            return
        got_lock = self._lock.acquire(timeout=0.2)
        try:
            ser = getattr(self.port, "ser", None)
            if ser is None:
                return
            try:
                for _ in range(3):
                    ser.write(_torque_packet(BROADCAST_ID, False))
                    time.sleep(0.002)
                for sid in self.cfg.SERVO_IDS:
                    ser.write(_torque_packet(sid, False))
                ser.flush()
                # The broadcasts expect no reply, but those twelve
                # *addressed* packets each get a status packet back, and
                # nothing here reads them. Left sitting in the receive
                # buffer they desync the very next SDK transaction, which
                # then reports COMM_RX_CORRUPT -- this function causing
                # exactly the failure the module docstring is about.
                # Settle for the replies to land, then drop them.
                time.sleep(0.005)
                self._reset_input()
            except Exception as exc:                        # noqa: BLE001
                log.error("emergency torque-off write failed: %r", exc)
        finally:
            if got_lock:
                self._lock.release()

    # -- status / teardown ---------------------------------------------------

    def health(self):
        return {
            "simulate": self.simulate,
            "simulate_reason": self.simulate_reason,
            "port": self.cfg.SERVO_PORT,
            "baudrate": self.cfg.SERVO_BAUDRATE,
            "sdk": _SDK_SOURCE or "none",
            "degraded": self.degraded,
            "consecutive_errors": self.consecutive_errors,
            "total_errors": self.total_errors,
            "seconds_since_ok": round(time.monotonic() - self._last_success, 1),
        }

    def close(self):
        """Release torque and close the port. Safe to call more than once."""
        if self.simulate:
            return
        self.emergency_torque_off()
        with self._lock:
            if self.port is None:
                return
            try:
                self.port.closePort()
            except Exception:                               # noqa: BLE001
                pass
            self.port = None
            self.packet = None
            log.info("servo bus closed")
