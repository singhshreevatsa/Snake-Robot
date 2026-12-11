# Hardening VIPER-OS against brown-outs and bus corruption

This is the companion to the code changes: what the software now does,
what you still have to do to the OS, and what to add to the electronics.

The failure being defended against is a specific one. Twelve servos on a
shared rail draw a large, fast, spiky current. When they stall or
decelerate together the rail sags (and, briefly, rises — the motors are
generators on the way down). The Pi's 5V regulator is fed off that same
rail, so a big enough transient resets the Pi. If the reset lands while
the SD card is mid-write, the filesystem is damaged. That is how a
program that is logically correct ends up "corrupted": nothing was wrong
with the code, the card underneath it was destroyed while the code was
running.

Software can reduce how often the Pi is writing and make sure a write is
never half-finished. Only hardware can stop the rail from sagging.

---

## 1. What the code now does

### Shutdown

| Before | Now |
|---|---|
| `atexit` only | `SIGTERM`/`SIGINT`/`SIGHUP` caught explicitly |
| SIGTERM killed the process with torque still on | torque released inside the signal handler, before anything else |
| shutdown could hang until systemd SIGKILLed it | hard deadline (`SHUTDOWN_GRACE_S`), then a controlled exit |
| loop thread and shutdown could both write the bus | shutdown waits for the loop to confirm it has stopped |

The `atexit`-only gap was the big one. `systemctl stop`, `systemctl
restart`, `reboot` and `shutdown` all send SIGTERM, and Python's default
SIGTERM handling exits **without running atexit callbacks**. So every
normal shutdown of this Pi previously left twelve servos energised and
holding a pose while the OS unmounted the filesystem underneath them —
maximum current draw at exactly the wrong moment.

### Timeouts

- **Deadman** (`COMMAND_TIMEOUT_S`, 2 s). While a gait is running, the
  browser has to keep talking to us; the UI's 200 ms status poll does
  this for free. Lose WiFi, lock the phone, close the tab, walk out of
  range — the gait stops. Nothing latches, so reconnecting and pressing
  forward just works. Previously, losing the link left the robot cycling
  at full amplitude indefinitely, which is the most likely way to stall a
  joint and start the whole brown-out sequence.
- **Servo reply timeout cut from 50 ms to 6 ms** (`SERVO_REPLY_TIMEOUT_MS`).
  The SDK waits for replies with a *busy spin*, not a sleep. At the stock
  50 ms, one non-answering servo cost 50 ms of pinned CPU per
  transaction; twelve of them stalled the 33 ms control loop for over
  half a second **and** spiked the Pi's own current draw while the rail
  was already in trouble. Recovery was making the problem worse.
- **One broadcast SYNC WRITE per tick** instead of twelve
  write-and-wait-for-reply round trips (`SERVO_USE_SYNC_WRITE`). Same
  motion, ~1 ms of bus time instead of twelve round trips, and all twelve
  servos latch their goal on the same byte.
- **Bus fault trip and reconnect.** After `BUS_ERROR_TRIP_COUNT`
  consecutive failures the bus is marked degraded: gait stops, torque is
  released, the port is closed and reopened on a backoff. It no longer
  shouts commands forever into a line nobody is answering.
- **Idle torque release** (`IDLE_TORQUE_RELEASE_S`, 5 min). Holding a
  pose is not free; twelve loaded servos will flatten the pack overnight.
- **Loop overrun detection** and a **systemd watchdog** that is only
  petted while the control loop is genuinely ticking, so a wedged loop
  becomes a restart instead of a robot frozen mid-stride still serving
  HTTP.

### Not corrupting things

- **Atomic writes** (`safe_io.py`): temp file in the same directory,
  fsync, rename, fsync the directory. A power cut leaves the old file or
  the new file, never a truncated one.
- **`calibration.json`** instead of hand-editing `config.py` on the
  robot. Editing the source file the running program imports, over SSH,
  on a card that can lose power, is how you end up with a `config.py`
  that won't parse. `calibrate.py` writes the JSON atomically now;
  `config.py` loads it if present, ignores it if it's unreadable, and
  falls back to its own defaults so the robot always boots.
- **Rate-limited logging.** A fault in a 30 Hz loop can emit tens of
  thousands of identical lines a minute, each one an SD write through
  journald. Repeats from the same line of code are collapsed with a count
  of what was dropped.
- **`PYTHONDONTWRITEBYTECODE=1`** in the unit file. A truncated `.pyc`
  from a brown-out mid-write is a classic "my script got corrupted": the
  source is fine, the cached bytecode beside it is garbage, and the
  import fails with something that looks nothing like the real problem.

### Bad input can no longer reach the servos

`/api/params` is an unauthenticated endpoint on your LAN. Values are now
range-checked and NaN/inf rejected — `float("nan")` compares `False`
against every bound, so a naive clamp passes it straight through to a
servo tick value. `freq_hz` was the dangerous one: a large value advances
the wave phase most of a revolution per tick, so consecutive ticks
command opposite extremes and twelve servos try to slam there at once.
That is a stall, a current spike, and a brown-out, from one HTTP request.

### Voltage readings are treated as untrustworthy

The low-voltage cutoff reads pack voltage *through the servo bus* — the
same bus the electrical noise is corrupting. So a reading now has to be
inside a plausible band (`VOLTAGE_PLAUSIBLE_RANGE_V`) and repeat
(`LOW_VOLTAGE_CONFIRM_SAMPLES`) before it trips anything. A garbled byte
reads as 0.0 V or 25.5 V far more often than as a believable-but-wrong
number. **This is still a poor way to measure your battery** — see the
INA226 suggestion in §3.

---

## 2. OS setup — do these, they are free

### Read-only root (the actual fix)

```bash
sudo raspi-config    # Performance Options -> Overlay File System -> enable
                     # also set the boot partition read-only
```

This is the single most effective thing on the list. With overlayfs the
root filesystem is genuinely read-only and every write goes to a RAM
overlay that is discarded on reboot. A power cut then *cannot* corrupt
the card, because nothing was being written to it. For a robot that runs
one fixed program this is exactly the right trade: toggle it off when you
want to change code, toggle it back on when you're done.

If you're not ready for that yet, do the rest:

### Keep logs out of the card

```bash
sudo mkdir -p /etc/systemd/journald.conf.d
sudo tee /etc/systemd/journald.conf.d/volatile.conf >/dev/null <<'EOF'
[Journal]
Storage=volatile
RuntimeMaxUse=32M
EOF
sudo systemctl restart systemd-journald
```

Logs now live in RAM. You still get `journalctl -u viper-os -f` while
it's running; you just don't get history across a reboot, which is a fine
price for the card never being written by ordinary robot chatter.

### Kill swap and atime

```bash
sudo systemctl disable --now dphys-swapfile
sudo sed -i 's/\bdefaults\b/defaults,noatime/' /etc/fstab   # check the result
```

Swap on an SD card is continuous writes and wear. `noatime` stops every
*read* from also being a write.

### Verify the card before trusting it

```bash
sudo apt install -y f3       # then:
sudo f3probe --destructive --time-ops /dev/mmcblk0
```

Counterfeit and dying cards produce exactly the symptoms you saw. Buy
endurance-rated (SanDisk Max Endurance, or an industrial pSLC card) — the
consumer "high speed" cards are optimised for cameras, not for a device
that gets its power cut at random.

### Install the service

```bash
sudo cp viper-os.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now viper-os
```

Then actually test the shutdown path, because that's the whole point:

```bash
sudo systemctl stop viper-os
journalctl -u viper-os -n 40 --no-pager
```

You should see the shutdown steps logged in order, and the servos should
go limp. If they stay stiff, something is wrong — do not skip this check.

### Back up the working image

Once it all works, image the card (`dd`/Win32DiskImager) and keep it. The
recovery report on this project exists because there was no backup; the
next corruption should cost you fifteen minutes, not a weekend.

---

## 3. Hardware — in priority order

### Tier 1: stop the brown-out (do these)

**1. Bulk capacitance at the servo driver's power input.** The cheapest
and most effective single component. 2200–4700 µF low-ESR electrolytic,
rated ≥25 V, wired directly across the driver board's power screw
terminals with short leads, plus a 0.1 µF ceramic in parallel for the
high-frequency edges. This absorbs the current step when servos start,
stall, or reverse, so the step doesn't appear as a sag at the UBEC's
input. Watch inrush when you plug the battery in — with this much
capacitance you want an anti-spark connector (XT90-S) or a pre-charge
resistor.

**2. Star-ground and separate feeds at the battery.** Right now the UBEC
taps off the same screw terminals as the servos, so every amp the servos
pull develops a voltage across the shared wire and the UBEC sees it. Run
*separate* pairs from the battery terminals: one heavy pair to the servo
driver, one lighter pair to the UBEC. Grounds meet at the battery, not
downstream. This costs nothing but wire and removes a large fraction of
the coupling.

**3. A TVS diode across the 12 V rail.** Twelve servos decelerating
together push energy *back* into the rail. With a battery connected the
pack absorbs most of it, but a TVS is a few rupees of insurance against
the transient that gets through. Pick a standoff above your pack's full
charge (12.6 V for 3S Li-ion) and a clamp below the servos' absolute
max — an **SMBJ15A** or **SMBJ16A** suits a 3S pack. This matters *much*
more if you ever run from a bench supply, because a bench PSU cannot sink
current and the regenerated energy has nowhere to go but the rail
voltage.

**4. Reverse-polarity protection.** A P-channel MOSFET ideal-diode on the
12 V input. One reversed connector currently kills the driver board, the
UBEC and the Pi at once.

### Tier 2: survive the brown-out (this is what saves the card)

**5. Hold-up on the 5 V rail, with a shutdown signal.** The goal is that
when the pack sags, the Pi has a few seconds of its own energy and *knows*
to spend them running `systemctl poweroff` — a clean unmount, not a reset
mid-write.

- Easiest: a UPS HAT with a GPIO "power-good" / low-battery output
  (PiJuice, Waveshare UPS HAT, Geekworm X1200-class). Wire that output to
  a GPIO and have a tiny systemd service shut down when it asserts.
- DIY: a supercapacitor bank (2× 10 F 2.7 V in series, or a 1 F 5.5 V
  module) on the 5 V rail behind a Schottky and an inrush-limiting
  resistor, plus a comparator watching the 12 V rail. Size it for
  ~10 seconds at the Pi's idle draw.

Note what this buys you: it does **not** keep the robot running. It keeps
the *filesystem* intact. That is the difference between a robot that
stops and a robot that needs reflashing.

**6. Measure the pack properly — an INA226 or ADS1115 on I²C.** The
low-voltage cutoff currently reads voltage through the servo bus, which
means it depends on the very bus that electrical noise disrupts, on a
~1 s poll, and only reports one servo at a time. A dedicated I²C monitor
gives you a fast, independent, trustworthy pack voltage (and, with the
INA226, current — so you can *see* the stall spikes rather than inferring
them). Feed it into the same cutoff logic and the software backstop
becomes genuinely useful.

**7. A hardware low-voltage cutoff / BMS on the pack itself.** Nothing in
software protects the battery once the Pi has crashed or lost power. If
your 3S pack doesn't have a real BMS with over-discharge cutoff, add one.

### Tier 3: the opto-isolation you asked about

Worth doing, but be clear about what it fixes. Isolating the servo bus
protects the Pi's GPIO from servo-side faults and stops ground-bounce
from appearing as common-mode noise on the UART. It does **not** stop the
brown-out, because that arrives through the power rail, not the data
line. Do Tier 1 and 2 first.

If you do it:

- **Do not use a PC817.** The standard cheap optocoupler tops out around
  10 kHz and your bus runs at 1 Mbps — it simply will not pass the
  signal. This is the most common way this modification fails.
- Use a **digital isolator**: **ADuM1201** (2-channel, 25 Mbps) or
  **Si8621**. Or a genuine high-speed optocoupler: **6N137** /
  **HCPL-0601** (10 Mbps).
- Isolate at the **UART**, between the Pi and the driver board — that's
  two unidirectional channels (Pi TX → board RX, board TX → Pi RX), which
  is exactly one ADuM1201. Don't try to isolate the half-duplex servo
  line itself; you'd have to reproduce the direction-control logic.
- **Isolation needs an isolated supply on the far side**, or you have
  achieved nothing: tie the grounds together and the barrier is
  decorative. Use a **B0505S-1W** isolated DC-DC module, or an
  **ADuM5201**, which has the isolated supply built in.
- Sanity-check afterwards with a scope on the far side of the barrier at
  1 Mbps. Isolators have propagation delay and skew; most are fine here,
  but confirm rather than assume.

### Tier 4: wiring and EMI

- **Twist the pairs.** Servo data with its ground return, twisted; 12 V+
  with its ground, twisted. Route them apart from each other — a snake
  body means a long cable run right alongside the motor power.
- **Ferrite bead or common-mode choke** on the UART pair where it leaves
  the Pi.
- **Series 22–100 Ω on the Pi's TX line** damps ringing on a long run at
  1 Mbps. Measure before and after; too much series resistance closes the
  eye instead of opening it.
- **Level-shift the WS2812 data** with a 74AHCT125. 3.3 V into a 5 V
  WS2812 is out of spec and works only by luck and short cables.
- **Fuse at the battery** (the 5–8 A blade fuse the README already
  specifies), and a **physical kill switch** in the 12 V line. Software
  E-STOP cuts torque, not power — it is not a substitute.
- Give the Pi its **own** small switch, so you can `sudo poweroff` the Pi
  cleanly and only then kill servo power. Order matters.

---

## 4. Things worth adding next

Not implemented, in rough order of value:

- **Over-temperature cutoff.** The telemetry already reads servo
  temperature and nothing acts on it. Twelve servos in a sealed PLA body
  will cook, and a hot servo stalls more easily, which feeds straight
  back into the brown-out loop.
- **Stall detection from the load register.** Sustained high load with no
  position change is a stall — the specific event that causes the current
  spike. Catching it in software and backing the amplitude off would
  prevent the fault rather than reacting to it.
- **A GPIO shutdown line** from the power monitor of §3.5, so the hold-up
  capacitance is actually used for a clean poweroff instead of just
  delaying the reset.
- **Authentication.** The web UI is open to everyone on the WiFi. Fine at
  home; worth fixing before any demo on a network you don't control.
