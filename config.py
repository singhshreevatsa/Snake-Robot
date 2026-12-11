"""
VIPER-OS snake robot configuration.

Every tunable in this project lives here. Nothing hardware-specific should be
buried in the other modules -- if it needs to change per-robot, it belongs
in this file.
"""

# ---------------------------------------------------------------------------
# SERVO BUS (Waveshare ST3215 x12 on Servo Driver Board A)
# ---------------------------------------------------------------------------

# Wired straight into the Pi's GPIO UART pins (GPIO14 TX / GPIO15 RX) to the
# driver board's RX/TX screw terminals -- cross them (Pi TX -> board RX,
# Pi RX -> board TX) and tie grounds together.
#
# IMPORTANT for reliability at 1 Mbps: the Pi Zero 2 W's GPIO14/15 default
# to the "mini UART" (ttyS0), whose baud rate is derived from the VPU core
# clock and drifts as the CPU frequency scales -- that's enough to corrupt
# a 1 Mbps servo bus under load. Move Bluetooth off the good PL011 UART so
# /dev/serial0 points at the full-speed, fixed-clock UART instead:
#
#   sudo raspi-config  ->  Interface Options -> Serial Port
#       login shell over serial: No
#       serial port hardware enabled: Yes
#   echo "dtoverlay=disable-bt" | sudo tee -a /boot/firmware/config.txt
#   sudo systemctl disable hciuart
#   sudo reboot
#
# After that, /dev/serial0 is the real UART and 1 Mbps is stable.
SERVO_PORT = "/dev/serial0"

# 1 Mbps, NOT 115200. These are two different things that both live on
# the same physical UART and are easy to conflate:
#
#   * 115200 is the *serial login console* baud -- the number in the
#     `console=serial0,115200` token in /boot/firmware/cmdline.txt. It is
#     a kernel/getty setting and has nothing to do with the servos. If
#     anything, that token is a problem: it puts a login shell on the wire
#     the servos are talking on, which is why setup removes it.
#
#   * 1000000 is the ST3215's own factory default bus speed. The servos
#     answer at the rate they were configured with; the Pi has to match
#     them, not the other way round. Setting this to 115200 does not fail
#     loudly -- the port opens fine and every transaction then times out,
#     which presents as a dead or degraded bus, not as a config error.
#
# Change this only if you have deliberately reprogrammed the servos' baud
# register (and then you must change every servo, since they share a bus).
SERVO_BAUDRATE = 1_000_000

# How long a servo gets to answer before the SDK gives up on the reply, in
# milliseconds. The stock SDK ships 50 ms, which is a Windows-USB-adapter
# number and wildly wrong here: at 1 Mbps over a direct UART a healthy
# ST3215 replies in well under 1 ms, and the SDK's wait is a *busy spin*,
# not a sleep. With the stock value one unplugged servo burns 50 ms of
# 100% CPU per transaction -- twelve of them stalls a 33 ms control loop
# for over half a second and spikes the Pi's own current draw at exactly
# the moment the rail is already sagging.
#
# Why 20 and not 6: the SDK waits for a reply by *busy-spinning in Python*,
# so the wait is only as reliable as this thread's grip on the GIL.
# CPython switches threads every 5 ms by default (sys.setswitchinterval),
# and this process always has other runnable threads -- the 30 Hz gait loop
# and Flask serving the UI's status poll. One switch is enough to blow a
# 6 ms budget on a reply that actually arrived in 1.4 ms. Measured on the
# robot: 0/36 failed reads single-threaded at 6 ms, but ~9% under the live
# app. 20 ms clears the switch interval with margin.
#
# The cost of a larger value stays bounded because nothing here waits on
# twelve replies in a row: gait writes go out as one broadcast SYNC WRITE
# that expects no reply at all, and telemetry reads just one joint per
# second. Worst case is 4 reads x 20 ms once a second, and only when a
# servo is genuinely silent.
SERVO_REPLY_TIMEOUT_MS = 20

# Consecutive failed bus transactions before the bus is declared degraded:
# torque is cut, the gait stops, and the port is closed and reopened.
# ~30 at 30 Hz is about a second of a bus that is not answering at all.
BUS_ERROR_TRIP_COUNT = 30

# Backoff between reconnect attempts once degraded, in seconds. The last
# value repeats forever -- the robot keeps trying, it just stops hammering
# a port that isn't coming back.
BUS_RECONNECT_BACKOFF_S = (1.0, 2.0, 5.0, 10.0, 30.0)

# Use one broadcast SYNC WRITE per control tick instead of twelve
# individual write-and-wait-for-reply transactions. Same servo motion, but
# one 100-byte packet rather than twelve round trips, and -- crucially --
# no waiting on replies inside the control loop. Set False only if your
# SDK build's groupSyncWrite is broken; the per-servo path still works.
SERVO_USE_SYNC_WRITE = True

# Physical servo IDs, in chassis order from head (index 0) to tail (index 11).
# Default assumes you renumbered each servo 1-12 in order while assembling.
# If your IDs are out of order, just reorder this list -- everything else
# in the codebase refers to "joint index" (0-11), and this list maps a
# joint index to the actual bus ID.
SERVO_IDS = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12]

# Axis of each joint, head to tail, matching SERVO_IDS above. Your chassis
# alternates pitch/yaw -- this list is what actually encodes that pattern
# for the gait math. Flip it (start with "pitch") if joint 1 is a pitch
# joint on your build.
JOINT_AXES = ["yaw", "pitch"] * 6

# Which body hardware this robot has. Picks the matching set of tuned
# per-gait starting settings in hardware/gait_engine.py
# (GAIT_PRESETS_BY_BODY), which were found in the MuJoCo simulation (sim/):
#   "cylinder"       round shell on every segment, no wheels   (recommended)
#   "cylinder_ring"  round shell + a ring of 8 passive wheels per segment
#   "box"            the original square brackets
BODY_DESIGN = "cylinder"

# Per-joint calibration. SERVO_DIRECTION flips a joint's positive direction
# (some servos end up mirror-mounted relative to their neighbour on a
# symmetric snake chassis). SERVO_CENTER_OFFSET nudges each servo's
# mechanical "0 degrees" in raw ticks (4096 ticks = 360 deg, so 1 degree
# ~= 11.4 ticks) so the body lies straight when every joint reports 0.
# Use calibrate.py to find these values for your specific build.
SERVO_CENTER_OFFSET = [-120, 210, 550, -270, 800, 1500, 600, 1140, -1550, 430, 150, -50]
SERVO_DIRECTION = [-1, 1, 1, 1, 1, 1, 1, -1, 1, 1, 1, -1]
# Soft angle limits per axis type, in degrees, symmetric around 0.
# Keep these inside your chassis's real mechanical range -- they're the
# only thing standing between a big amplitude slider and a cracked PLA horn.
JOINT_ANGLE_LIMIT_DEG = {
    "yaw": 55,
    "pitch": 35,
}

# Absolute ceiling, in degrees from each servo's calibrated mean/center
# position, that NO command may ever exceed -- enforced in servo_bus.py
# underneath the per-axis limits above, regardless of what a gait
# parameter, a bad config edit, or a future gait mode asks for. Per-axis
# limits should normally be well inside this; this is the last line of
# defense, not the everyday limit.
HARD_ANGLE_LIMIT_DEG = 90.0

# Hard safety clamp on raw servo ticks, independent of the angle limits
# above (defense in depth in case of a bad offset/calibration value).
# 0-4095 is the full mechanical range; we stay well inside it.
SERVO_TICK_LIMITS = (200, 3895)

SERVO_DEFAULT_SPEED = 1500   # ticks/s, used for one-off moves (e.g. home)
SERVO_DEFAULT_ACC = 30       # 0-254, higher = smoother accel/decel

# Used specifically for the startup/"Home" alignment move -- deliberately
# gentler than SERVO_DEFAULT_SPEED since on power-up we don't know how far
# out of position a joint might be.
HOME_SPEED = 500
HOME_ACC = 15

# ---------------------------------------------------------------------------
# CAMERA STEERING (GaitEngine.set_look)
# ---------------------------------------------------------------------------

# How far the head may look from straight ahead, in degrees. The first yaw
# and first pitch joint aim it together; JOINT_ANGLE_LIMIT_DEG still applies.
# "down" is small on purpose: the head rests near the floor, so looking
# further down pushes the chin into it and rocks the body (in simulation,
# 35 deg down rolls the body about twice as much as 20 deg).
LOOK_LIMIT_DEG = {"yaw": 55, "up": 35, "down": 20}

# Fastest the gaze joints may be commanded, degrees per second.
LOOK_SPEED_DEG_S = 90.0

# Shape the rest of the body holds while steering. A round, straight body
# tips over as soon as the head is raised or turned (54-180 deg of roll in
# simulation); a C-bend plus a small pitch zigzag keeps it to ~4 deg.
LOOK_BRACE_YAW_DEG = 30.0
LOOK_BRACE_PITCH_DEG = 8.0
LOOK_BRACE_SPEED_DEG_S = 40.0

# Gait control loop rate. 30 Hz is plenty for a servo bus at 1 Mbps with
# 12 servos and keeps the Pi Zero 2W's CPU usage low.
CONTROL_LOOP_HZ = 30

# ---------------------------------------------------------------------------
# BATTERY PROTECTION
# ---------------------------------------------------------------------------

# The servo bus is read once a second for pack voltage (servos report the
# rail voltage they're fed, so any one of the 12 is a valid pack-voltage
# sample -- there's no separate ADC in this design). The moment a reading
# comes back at or below LOW_VOLTAGE_CUTOFF_V, torque is cut on all 12
# servos immediately, the same way E-STOP does, and it latches: it will
# NOT silently re-enable itself just because voltage bounces back up once
# the load is removed (that bounce-back-then-sag-again cycle is exactly
# the kind of chatter you don't want on a battery already at its limit).
# Clearing it back to normal requires an explicit "Clear" from the UI, and
# even then only once voltage has recovered past LOW_VOLTAGE_RESUME_V.
#
# 9.7V / 10.2V below assume a 3S Li-ion pack (~3.23V and ~3.40V per cell).
# Adjust both to match your pack's actual chemistry/BMS if different.
#
# This is software running on the Pi, on a ~1s polling interval -- treat
# it as a helpful backstop, not a substitute for a hardware low-voltage
# cutoff/BMS on the pack itself, which reacts even if the Pi has crashed,
# hung, or lost power to the UBEC.
LOW_VOLTAGE_CUTOFF_V = 9.7
LOW_VOLTAGE_RESUME_V = 10.2

# A single voltage byte arriving off a bus that back-EMF just corrupted is
# not evidence of anything. Require this many consecutive readings at or
# below the cutoff before latching, and ignore any reading outside the
# plausible range entirely (a garbled byte reads as 0.0V or 25.5V far more
# often than as a believable-but-wrong number).
LOW_VOLTAGE_CONFIRM_SAMPLES = 2
VOLTAGE_PLAUSIBLE_RANGE_V = (5.0, 16.0)

# ---------------------------------------------------------------------------
# TIMEOUTS AND FAULT HANDLING
# ---------------------------------------------------------------------------

# Deadman. While a gait is running, the browser must keep talking to us
# (the UI polls /api/status every 200 ms). If nothing arrives for this
# long -- WiFi dropped, phone locked, browser tab killed, operator walked
# out of range -- the gait stops. Servos hold their pose; nothing is
# latched, so simply reconnecting and pressing forward starts it again.
#
# Without this, losing the link leaves twelve servos cycling at full
# amplitude indefinitely, which is the single most likely way to stall a
# joint, sag the pack and brown out the Pi.
COMMAND_TIMEOUT_S = 2.0

# Release torque after the robot has been sitting still this long with no
# client attached. Holding a pose is not free -- a loaded servo draws
# current standing still, and twelve of them will flatten the pack and
# cook the horns overnight. 0 disables.
IDLE_TORQUE_RELEASE_S = 300.0

# Orderly-shutdown budget. Must be comfortably below the unit file's
# TimeoutStopSec, so that we exit on our own terms rather than being
# SIGKILLed halfway through with the filesystem still dirty.
SHUTDOWN_GRACE_S = 4.0

# Warn (rate-limited) when a control tick takes longer than this multiple
# of its budget. Persistent overruns mean the loop is not keeping up and
# the gait timing is no longer what the math thinks it is.
LOOP_OVERRUN_RATIO = 1.5

# Consecutive control ticks that may overrun before the loop is treated as
# unhealthy (which withholds the systemd watchdog ping and, under the
# provided unit file, gets the process restarted).
LOOP_UNHEALTHY_TICKS = 90

# ---------------------------------------------------------------------------
# LOGGING
# ---------------------------------------------------------------------------

LOG_LEVEL = "INFO"

# Collapse repeated messages from the same line of code: allow a burst,
# then at most one per window with a count of what was dropped. A fault in
# a 30 Hz loop otherwise writes tens of thousands of identical lines a
# minute straight through journald onto the SD card.
LOG_RATE_LIMIT = True
LOG_BURST = 3
LOG_WINDOW_S = 15.0

# ---------------------------------------------------------------------------
# LIGHTING
# ---------------------------------------------------------------------------

# Flashlight: a single high-power LED (or small COB) driven through a
# transistor/MOSFET, PWM-dimmable from a GPIO pin. Pick a hardware PWM
# capable pin to avoid flicker (GPIO12/13/18/19 on the Pi Zero 2W).
FLASHLIGHT_GPIO = 12

# Eyes: an addressable WS2812/NeoPixel strip. Data line needs a PWM/DMA
# capable pin -- GPIO18 is the common default for rpi_ws281x.
# Set EYE_LED_COUNT to the actual number of pixels on your strip (2 if
# you snipped it down to two discrete "eye" LEDs, more if you left it as
# a longer strip run across the head).
# NOTE: driving WS2812 from the Pi's 3.3V GPIO works for a short run at
# modest brightness; for anything longer/brighter, use a level shifter
# and consider injecting 5V power partway down the strip.
EYE_LED_GPIO = 18
EYE_LED_COUNT = 2
EYE_LED_DEFAULT_COLOR = (77, 255, 168)   # phosphor green, matches the UI
EYE_LED_DEFAULT_BRIGHTNESS = 60          # percent

# rpi_ws281x needs root (DMA access). Run app.py with sudo or via the
# provided systemd unit, which already runs as root.

# ---------------------------------------------------------------------------
# CAMERA (Pi Camera Module 3 Wide)
# ---------------------------------------------------------------------------

CAMERA_RESOLUTION = (640, 480)
CAMERA_FRAMERATE = 20

# ---------------------------------------------------------------------------
# WEB SERVER
# ---------------------------------------------------------------------------

FLASK_HOST = "0.0.0.0"
FLASK_PORT = 5000
FLASK_DEBUG = False

# ---------------------------------------------------------------------------
# CALIBRATION OVERRIDE FILE
# ---------------------------------------------------------------------------
#
# If calibration.json exists next to this file, its values win over the
# SERVO_CENTER_OFFSET / SERVO_DIRECTION defaults above. `calibrate.py
# --save` writes it.
#
# The point is to stop you editing this source file on the robot. Editing
# config.py over SSH means an editor rewriting a file the running program
# imports, on a card that may lose power at any moment -- and a truncated
# config.py is a program that will not start at all. calibration.json is
# written atomically (temp file, fsync, rename), so a power cut leaves
# either the old calibration or the new one, never a broken file; and if
# it is ever unreadable it is ignored and the defaults below apply, so the
# robot still boots.
#
# Hand-edited values here stay valid: they are the fallback.

import os as _os

from safe_io import read_json as _read_json

CALIBRATION_FILE = _os.path.join(_os.path.dirname(_os.path.abspath(__file__)),
                                 "calibration.json")

_cal = _read_json(CALIBRATION_FILE) or {}
if isinstance(_cal.get("SERVO_CENTER_OFFSET"), list) \
        and len(_cal["SERVO_CENTER_OFFSET"]) == len(SERVO_IDS):
    SERVO_CENTER_OFFSET = [int(v) for v in _cal["SERVO_CENTER_OFFSET"]]
if isinstance(_cal.get("SERVO_DIRECTION"), list) \
        and len(_cal["SERVO_DIRECTION"]) == len(SERVO_IDS):
    SERVO_DIRECTION = [1 if int(v) >= 0 else -1 for v in _cal["SERVO_DIRECTION"]]
