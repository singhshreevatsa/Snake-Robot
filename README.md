# VIPER-OS -- Snake Robot Control Server

A Flask-based web control terminal for a 12-DOF serpentine robot: live
camera feed, seven selectable gaits driving the yaw and pitch joints
together (sinus lifting, sidewinding, rolling, helical rolling,
rectilinear, pivot turns, and plain lateral undulation), tunable
amplitude/speed/wavelength, live top and side views of the body, and
flashlight + eye LED control. Everything is driven from one page,
reachable from any phone/laptop on the same WiFi network.

Every hardware module (servos, LEDs, camera) has a **simulate fallback**:
if the SDK isn't importable or the device can't be opened, that module
logs a warning and keeps running with fake data instead of crashing. This
means you can develop/preview the whole web UI on a laptop, or on the Pi
before everything is wired, and then just plug hardware in -- no code
changes needed to go from simulate to live.

## Videos

- **Robot demo:** [demo.mp4](demo.mp4)
- **MuJoCo simulation:** [simulation.mp4](simulation.mp4)

## Photos

**The robot**

<img src="photos/snake-robot.jpeg" alt="12-joint snake robot on the floor" width="450">

**Web control interface**

<img src="photos/web-interface.png" alt="VIPER web control interface" width="700">

## Repository layout

| Path | What it is |
|------|------------|
| `app.py`, `config.py`, `lifecycle.py`, `safe_io.py` | Control server that runs on the Pi |
| `hardware/` | Gait engine, servo bus, camera and LED drivers |
| `scservo_sdk/` | ST3215 servo SDK |
| `templates/`, `static/` | Web control UI |
| `calibrate.py`, `check_directions.py`, `doctor.py` | Setup and diagnostics tools |
| `sim/` | MuJoCo physics simulation that runs the same gait code (see `sim/README.md`) |

## 1. What's assumed about your build

- Raspberry Pi Zero 2 W, Raspberry Pi OS (Bullseye/Bookworm)
- 12x Waveshare ST3215 serial bus servos on a Waveshare Serial Bus Servo
  Driver Board (A), alternating yaw/pitch joints head-to-tail (CMU
  snake-style)
- The Pi talks to the driver board over UART -- GPIO14 (TX) / GPIO15 (RX)
  wired to the board's RX/TX screw terminals (crossed), shared ground
- Pi Camera Module 3 Wide on the CSI connector
- One flashlight LED (PWM-dimmable) and a WS2812 addressable strip for
  eyes, both on GPIO
- 12V 4200mAh Li-ion pack (11C) feeding the servo driver's screw-terminal
  power input directly; a Y-split off that same rail feeds a Hobbywing
  UBEC (5V/3A) which powers the Pi

**Power wiring sanity check, since this is the part that lets out smoke
if wrong:** the Pi and the servos must share a common ground, but the
Pi's 5V should come *only* from the UBEC's regulated output -- never tie
the Pi's 5V pin directly to the raw 12V rail. Fuse the 12V line close to
the battery (a 5-8A blade fuse is typical for 12 ST3215s doing light
crawling; size it to your actual measured stall current if you can). Give
the UBEC's 5V/3A margin some thought too: the Pi Zero 2 W idles around
150-250mA and the camera adds more under load, so 3A is comfortable, but
if you add much else to that rail, recheck the budget.

## 2. One-time OS setup

```bash
sudo raspi-config
```
- Interface Options -> Camera: enable
- Interface Options -> Serial Port: login shell over serial -> **No**,
  serial port hardware enabled -> **Yes**

Then free up the Pi Zero 2 W's *good* UART for the servo bus. GPIO14/15
default to the "mini UART," whose clock is derived from the VPU core
clock and drifts as the CPU scales frequency -- fine for a GPS module,
not reliable at the servo bus's 1 Mbps. Move Bluetooth off the full PL011
UART instead:

```bash
echo "dtoverlay=disable-bt" | sudo tee -a /boot/firmware/config.txt
sudo systemctl disable hciuart
sudo reboot
```

After the reboot, `/dev/serial0` is the fixed-clock UART and matches the
`SERVO_PORT` default in `config.py`. (If your driver board is plugged in
over USB instead, skip all of this and just set `SERVO_PORT` to whatever
`/dev/ttyUSB0` or `/dev/ttyACM0` shows up as.)

Then:

```bash
sudo apt update
sudo apt install -y python3-picamera2 --no-install-recommends
cd snakecc
pip3 install -r requirements.txt
```

`picamera2` comes from `apt`, not `pip` -- it wraps the system libcamera
bindings and generally won't work if pip-installed into a venv that can't
see the system packages. If you do use a venv, create it with
`--system-site-packages`.

Your ST3215 SDK (whatever you already installed) just needs to be
importable as either `scservo_sdk` or `STservo_sdk` -- `servo_bus.py`
tries both automatically.

**`pyserial` is not optional.** The SDK does `import serial` at the top
of `port_handler.py` but does not declare the dependency, so without
pyserial the whole SDK fails to import and the app comes up in SIMULATE
mode with a message that reads like the SDK is missing. It's in
`requirements.txt`; if you installed packages by hand, check it.

### Landed in simulate mode? Run the doctor

```bash
cd snakecc
python3 doctor.py
```

It walks the same startup path `ServoBus` takes -- packages, SDK, UART
device, permissions, serial console conflict, boot config -- and prints
the exact command to fix whatever it finds, then pings all 12 servos.
Worth running first thing after any reflash: **flashing a new card
resets the UART setup in section 2 even though your code is untouched**,
and that alone puts the robot in simulate mode.

## 3. Configure `config.py`

Before touching the web UI, open `config.py` and check/set:

- `SERVO_PORT` -- defaults to `/dev/serial0` (GPIO UART); change to your
  `/dev/ttyUSB0`-style path if you're on USB instead
- `SERVO_IDS` -- the 12 servo bus IDs in head-to-tail order
- `JOINT_AXES` -- confirm the yaw/pitch pattern matches your build,
  starting from the head
- `FLASHLIGHT_GPIO`, `EYE_LED_GPIO`, `EYE_LED_COUNT` -- change if you
  wired them elsewhere or your eye strip has a different pixel count
- `LOW_VOLTAGE_CUTOFF_V` / `LOW_VOLTAGE_RESUME_V` -- defaults are 9.7V /
  10.2V for a 3S Li-ion pack; adjust if yours is different (see section 8)

- `COMMAND_TIMEOUT_S` -- the deadman (section 8). 2s suits the UI's
  200ms poll; raise it if you're on a flaky link and getting spurious
  stops

Leave `SERVO_CENTER_OFFSET` / `SERVO_DIRECTION` at their defaults for now
-- you'll set those with the calibration tool next. Leave
`HARD_ANGLE_LIMIT_DEG` (90) alone unless you specifically know your
chassis can safely go further -- it's the last-resort ceiling every
other limit sits inside of.

## 4. Calibrate

With the snake on a stand (belly free, motors able to move) and powered:

```bash
python3 calibrate.py
```

It steps through each joint, lets you nudge it in small tick increments
until the body sits straight, and lets you flip direction for any
mirror-mounted servo.

At the end it writes `calibration.json` next to `config.py`, which
overrides the defaults in `config.py` from the next start. **Prefer this
to editing `config.py`.** Editing the source file the server imports,
over SSH, on a card that can lose power mid-write, is how you end up with
a `config.py` that won't parse and a robot that won't boot at all --
which is roughly what happened to this project once already.
`calibration.json` is written temp-file-then-rename, so a power cut
leaves you with either the old calibration or the new one, and if it is
ever unreadable it's ignored and the `config.py` defaults apply.

It also prints the same values as a paste-able block, if you'd rather do
it by hand. Delete `calibration.json` to go back to the defaults.

## 5. Run it

```bash
python3 app.py
```
or, for the WS2812 eyes to work (they need DMA access):
```bash
sudo python3 app.py
```
Then open `http://<pi-ip-address>:5000` from your phone or laptop.

### Run automatically on boot (recommended)

Edit `viper-os.service` if your project folder isn't `/home/pi/snake_robot`,
then:
```bash
sudo cp viper-os.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now viper-os
```

Then **test that stopping it actually releases the servos**, because
that's the path that protects the SD card:
```bash
sudo systemctl stop viper-os
journalctl -u viper-os -n 40 --no-pager
```
You should see the shutdown steps logged in order and the servos should
go limp. If they stay stiff, don't leave it like that -- see HARDENING.md.

The unit also runs the app under a systemd watchdog (a wedged control
loop gets restarted rather than leaving the robot frozen mid-stride) and
sets `PYTHONDONTWRITEBYTECODE=1` so a brown-out can't leave a truncated
`.pyc` behind. HARDENING.md §2 has the matching OS changes -- read-only
root, logs in RAM, no swap -- which are the ones that actually stop the
card being corrupted.

## 6. Using the interface

- **On startup**, before the server accepts any drive command, it enables
  torque and eases every joint to its calibrated mean position on its
  own -- you'll see `[gait_engine] aligning all joints to calibrated mean
  position` in the console. The robot always wakes up straight.
- **Camera panel** -- the Feed toggle starts/stops the stream on demand
  (it's off by default so the Pi isn't encoding video it doesn't need to).
- **Camera steering** -- the *steer* toggle beside *camera*. The body eases
  into a C-bend (without it the round body tips over when the head moves),
  then drag on the picture and the first yaw and pitch servos aim the head
  that way together, like an eye. *center* looks straight ahead. Works only
  while stopped: driving takes the two joints back and switches it off, as
  do Stop, Straighten and E-STOP. Switching it off centres the head and
  leaves the body bent; Straighten undoes that. It assumes the robot is the
  right way up. Reach and speed are the `LOOK_*` values in `config.py`.
- **Drive** -- the pad's up/down start and reverse the selected gait;
  left/right *latch* a steering command (press again to straighten), and
  they engage the gait if the robot is sitting still, so steering from a
  standstill actually moves it. The centre square stops. Keyboard: W/S
  drive, A/D steer, Space stops. Speed, Yaw sweep, and Pitch lift are the
  controls you'll reach for most; phase lag, yaw-pitch offset, and
  steering authority are under "Wave parameters."
- **Gait** -- picks how the two wave planes combine (section 7). Switching
  is safe mid-stride: the wave phase carries across and a slew limiter
  ramps the pose over ~0.1s rather than stepping the servos.
- **Body** -- live top (yaw) and side (pitch) reconstructions of the pose
  currently being commanded, plus per-joint readouts and (on real
  hardware) a slow round-robin voltage/temperature poll. If the side view
  is flat, the gait you picked isn't using the pitch joints.
- **Lighting** -- flashlight and eye toggles with brightness sliders; the
  eye color swatches send an RGB color to both eye pixels.
- **Straighten / Stop / E-STOP** -- Stop halts the gait where it stands
  (servos keep holding position). Straighten eases every joint back to
  its calibrated zero. E-STOP cuts torque to all 12 servos immediately
  and latches red until you press "Clear e-stop" -- nothing will move
  again until you explicitly clear it, even if you press a direction
  button.

## 7. The gaits

The chassis alternates yaw and pitch joints down its length, so the body
can bend in two independent planes. Every gait is two travelling waves,
one per plane:

```
lateral (yaw)   joint n:  A_lat * sin(t + n*lag)
dorsal  (pitch) joint m:  A_dor * sin(t + (m + 0.5)*lag + offset)
```

`lag` is the spatial phase between successive joints of the *same* axis
(the extra half-lag on the dorsal wave accounts for a pitch joint sitting
physically halfway between the two yaw joints that straddle it), and
`offset` is the phase between the planes. Those two numbers are what
separate the gaits from each other, which is why they're exposed as
sliders — the presets are just useful points in that space.

| Gait | Uses | What it does |
|---|---|---|
| **Sinus lift** | yaw + pitch | Lateral wave with a vertical lift at twice the rate. The default: it works on bare floors. |
| **Lateral undulation** | yaw | The flat serpenoid wave. Fast, but see the friction note below. |
| **Sidewinding** | yaw + pitch | Planes a quarter cycle apart; walks diagonally on slick or loose ground. |
| **Rolling arc** | yaw + pitch | Zero lag, so the body is one arc; rotating it rolls the robot sideways. |
| **Rolling helix** | yaw + pitch | The same rotation with lag, forming a helix — it corkscrews forward, and climbs poles/pipes. |
| **Rectilinear** | pitch (yaw steers) | A vertical arch travels down the body, caterpillar style. |
| **Pivot turn** | yaw + pitch | Curls into a C and rotates about its own centre. |

**Why more than one:** pure **lateral undulation** only produces forward
travel because a real snake's scales have directional friction — low
resistance sliding forward, high resistance sliding sideways. **A smooth
PLA chassis doesn't have that**, so on a slick floor the flat wave wiggles
in place rather than crawling. That is not a bug in the wave math; it's
the physics of a yaw-only gait on an isotropic belly.

Every other gait here drives yaw *and* pitch together specifically to get
around that: they lift part of the body while it swings and plant it while
it pushes, so the contact patches don't slide and the robot translates with
no special belly hardware. **Sinus lift** is the one to try first on a hard
floor; **sidewinding** is the one to try on carpet, sand, or anything
loose. Passive casters or ridged belly pads still help, and make plain
lateral undulation genuinely fast — they're just no longer a prerequisite
for moving at all.

Steering works differently depending on what sets a gait's direction of
travel. Where the path follows the body's curve (lateral undulation, sinus
lift, rectilinear) the turn input adds a constant bend across the yaw
joints. Where the direction is set by the shape of the contact patches
(sidewinding, both rolling gaits) a constant bend would only tilt the
robot, so the turn input instead scales wave amplitude linearly from head
to tail — the two ends sweep differently and the body tracks an arc. A
pivot has no "straight ahead" at all: left/right choose which way it spins.

## 8. Safety

See **HARDENING.md** for the full picture: what protects the SD card,
what to change in the OS, and what to add to the electronics (bulk
capacitance, TVS, hold-up supply, opto/digital isolation of the servo
bus). This section is the summary.

**Built into the code:**

- **Deadman.** While a gait is running, the browser has to keep talking
  to the robot -- the UI's 200ms status poll does this on its own. If
  nothing arrives for `COMMAND_TIMEOUT_S` (2s), the gait stops. Losing
  WiFi, locking your phone, closing the tab or walking out of range all
  stop the robot instead of leaving it cycling at full amplitude with
  nobody watching. Nothing latches: reconnect, press forward, it goes.
- **Graceful shutdown on SIGTERM.** `systemctl stop`, `reboot` and
  `shutdown` all release torque on all 12 servos *before* the OS starts
  unmounting, rather than leaving them energised through the shutdown.
  (This did not work before -- `atexit` does not run on SIGTERM.)
- **Bus fault interlock.** If the servo bus stops answering, the gait
  stops, torque is released, and the port is reopened on a backoff --
  rather than the loop shouting commands forever into a dead line. Clear
  it from the UI once the bus is actually back.
- **Idle torque release.** After `IDLE_TORQUE_RELEASE_S` (5 min) stopped
  with no client attached, torque comes off. Holding a pose is not free.
- **90-degree hard ceiling.** No servo is ever commanded more than
  `HARD_ANGLE_LIMIT_DEG` (90°) from its calibrated mean, enforced as the
  very last step before a position is written to the bus in
  `servo_bus.py` -- it sits underneath the (already tighter) per-axis
  `JOINT_ANGLE_LIMIT_DEG` values, an amplitude slider maxed out, or a
  bad edit to `config.py`. There's no code path that bypasses it.
- **Boot alignment.** The very first thing the server does is enable
  torque and ease every joint to its calibrated zero (section 6) --
  the robot never starts a session mid-coil.
- **Low-voltage cutoff.** The gait engine reads pack voltage off the
  servo bus roughly once a second (any servo's voltage reading reflects
  the same shared rail). The instant a reading is at or below
  `LOW_VOLTAGE_CUTOFF_V` (9.7V by default), torque is cut on all 12
  servos the same way E-STOP does, and the UI's E-STOP button turns into
  a "BATTERY LOW" indicator showing the live voltage. It will not
  re-enable itself just because voltage bounces back up once the load's
  gone -- clearing it requires pressing that button, and even then only
  once voltage has recovered past `LOW_VOLTAGE_RESUME_V` (10.2V by
  default); otherwise the button stays disabled. A reading has to be
  inside a plausible band and repeat `LOW_VOLTAGE_CONFIRM_SAMPLES` times
  before it trips, because it arrives over the same servo bus that
  electrical noise disrupts, and a garbled byte reads as 0.0V or 25.5V
  much more often than as a believable-but-wrong number. This is Pi-side
  software on a ~1s polling loop -- treat it as a helpful backstop, not a
  substitute for a hardware low-voltage cutoff/BMS on the pack itself,
  which is the only thing that still protects the battery if the Pi
  itself has crashed or lost power. HARDENING.md §3.6 covers measuring
  the pack properly with an INA226 instead.

**Up to you:**

- Test the first few gait cycles with the robot up on a stand, not on
  the floor, so a bad calibration offset doesn't slam a joint into its
  mechanical stop.
- E-STOP and the low-voltage cutoff both cut *torque*, not battery power
  -- if you want a true kill switch, wire a physical switch/relay in the
  12V line as well.
- Li-ion packs: don't leave charging unattended, use a balance/BMS-aware
  charger appropriate for your pack, and fuse the discharge line. An 11C
  4200mAh pack can source a lot of current fast if something shorts --
  fuse close to the battery, not just at the load.
- The web server has no authentication -- anyone on the WiFi can drive
  the robot. Fine for a home network; don't port-forward this to the
  internet.

## 9. API reference

| Method | Path | Body | Purpose |
|---|---|---|---|
| GET | `/api/status` | -- | full state: gait, angles, telemetry, battery (`last_voltage`, `battery_cutoff`, thresholds), `bus_fault`, `link_lost`, LEDs, camera. Also feeds the deadman |
| GET | `/api/health` | -- | diagnostics: control-loop tick rate and overruns, torque state, servo bus error counters |
| POST | `/api/gait` | `{"gait":"sinus_lift"\|"slither"\|"sidewind"\|"roll"\|"helix"\|"inchworm"\|"pivot"}` | pick the gait; applies mid-stride |
| POST | `/api/move` | `{"direction":"forward"\|"backward"\|"stop"}` | drive |
| POST | `/api/turn` | `{"turn":-1\|0\|1,"engage":bool}` | steering; `engage` starts the gait if idle |
| POST | `/api/params` | any of `amplitude_yaw, amplitude_pitch, phase_lag, freq_hz, turn_bias, wave_offset` | live-tune the gait |
| POST | `/api/look` | `{"active":bool,"x":-1..1,"y":-1..1}` | camera steering (right/up positive); ignored while driving |
| POST | `/api/home` | -- | ease to calibrated zero pose |
| POST | `/api/estop` / `/api/resume` | -- | latch / clear emergency stop |
| POST | `/api/camera/start` / `/api/camera/stop` | -- | toggle MJPEG stream |
| GET | `/video_feed` | -- | MJPEG stream (only live while camera is started) |
| POST | `/api/leds/flashlight` | `{"on":bool,"brightness":0-100}` | flashlight |
| POST | `/api/leds/eyes` | `{"on":bool,"color":"#rrggbb","brightness":0-100}` | eye LEDs |

## 10. Troubleshooting

- **`[servo_bus] ... SIMULATE mode`** at startup -- either the SDK isn't
  importable (check it's on your Python path) or `SERVO_PORT` is wrong /
  the driver board isn't detected. `ls /dev/tty*` before and after
  plugging it in to see which device node appears.
- **Servos twitch but don't reach the right pose** -- run `calibrate.py`;
  your `SERVO_CENTER_OFFSET` is probably still at defaults.
- **Eyes don't light up** -- `rpi_ws281x` needs root; run with `sudo` or
  via the systemd unit.
- **Camera panel shows "no feed"** -- that's the software placeholder,
  meaning `picamera2` isn't finding a camera. Confirm with
  `libcamera-hello --list-cameras` and that the ribbon cable is seated
  the right way round at both ends.
- **The body wriggles but doesn't go anywhere** -- you're almost certainly
  on "Lateral undulation" on a smooth floor. Switch to Sinus lift or
  Sidewinding and see section 7 for why.
- **A gait barely moves the robot** -- check the side view in the Body
  panel is actually bending. If Pitch lift is at 0, every gait except
  lateral undulation degenerates into a yaw-only wave. The rolling gaits
  additionally take the *smaller* of the yaw and pitch amplitudes so the
  arc stays circular, so a low Pitch lift caps them both.
- **Servo bus works but is flaky/drops bytes under load** -- almost
  always the mini-UART clock-drift issue; confirm you ran the
  `disable-bt` step in section 2 and that `/dev/serial0` really points
  at `ttyAMA0` (`ls -l /dev/serial0`).
- **The robot stops on its own after a couple of seconds of driving** --
  that's the deadman: the browser stopped reaching the Pi. Usually a weak
  WiFi signal, a phone locking its screen, or a backgrounded tab throttling
  its timers. Check `journalctl -u viper-os` for the `DEADMAN` line, which
  reports how long the silence was. Raise `COMMAND_TIMEOUT_S` if your link
  is genuinely that patchy, but prefer fixing the link.
- **"bus fault" and nothing moves** -- the servo bus stopped answering for
  `BUS_ERROR_TRIP_COUNT` consecutive transactions, so the gait stopped and
  torque was released. `curl http://<pi>:5000/api/health` shows the error
  counters and whether reconnects are succeeding. If it keeps happening
  under load rather than at rest, it's electrical: HARDENING.md §3.
- **It used to work, now the bus is permanently flaky even at rest** --
  historically this was a desync that never recovered (the SDK's
  `clearPort()` flushes *output*, so stray noise bytes stayed in the input
  buffer and every later packet parsed one byte out of phase). That's
  fixed -- the input buffer is now reset after any failure. If you still
  see it, suspect wiring or a servo with a duplicate ID.
- **"BATTERY LOW" won't clear even though the pack should be fine** --
  the resume button stays disabled until a fresh voltage reading is at
  or above `LOW_VOLTAGE_RESUME_V`; on a round-robin poll that can take up
  to ~12 seconds after the pack actually recovers. If it never clears,
  double check `LOW_VOLTAGE_CUTOFF_V`/`LOW_VOLTAGE_RESUME_V` match your
  pack's real chemistry, and measure the pack directly with a meter to
  rule out a bad reading.

## 11. Project layout

```
snake_robot/
  app.py                   Flask app + routes, signal handling, server lifecycle
  config.py                every tunable lives here
  calibrate.py              interactive per-servo calibration CLI
  doctor.py                 startup checkup: why am I in simulate mode?
  safe_io.py                atomic file writes + rate-limited logging
  lifecycle.py              signals, ordered shutdown, systemd watchdog
  calibration.json          written by calibrate.py; overrides config.py
  HARDENING.md              brown-out/corruption defences, OS + hardware
  requirements.txt
  viper-os.service          systemd unit (watchdog, clean stop, no .pyc)
  hardware/
    servo_bus.py            ST3215 SDK wrapper (+ simulate mode)
    gait_engine.py           background thread: gait math, single hardware writer
    led_controller.py        flashlight + eye LEDs
    camera_stream.py         picamera2 MJPEG streaming (+ simulate mode)
  templates/index.html
  static/css/style.css
  static/js/app.js
```
