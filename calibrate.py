"""
Interactive per-servo calibration helper.

Run standalone, with the robot on a stand (motors free to move, snake off
the ground) and torque enabled:

    python3 calibrate.py

For each joint it nudges the servo in small steps so you can find the raw
tick offset that makes that joint sit dead straight relative to its
neighbours, and lets you flip its direction if it turns out to be mirror
mounted. At the end it writes calibration.json (atomically) and also prints a
ready-to-paste SERVO_CENTER_OFFSET / SERVO_DIRECTION block, so you can use
either. Prefer the file: editing config.py on the robot means rewriting a
source file the server imports, on a card that can lose power mid-write,
and a truncated config.py is a robot that will not boot. calibration.json
is written temp-file-then-rename, so a power cut leaves you with either
the old calibration or the new one -- never a broken file.

Torque is released on every exit path, including Ctrl-C and SIGTERM. The
servos are on a stand with their horns loaded when you run this; leaving
them energised because the script died is how a horn gets cracked.
"""

import atexit
import signal
import sys
import time

import serial

import config
import safe_io
from hardware.servo_bus import CENTER, TICKS_PER_DEG

SERIAL_PORT = config.SERVO_PORT
BAUD_RATE = config.SERVO_BAUDRATE

def set_torque(uart, servo_id, enable):
    """Sends raw packet to enable/disable torque"""
    val = 1 if enable else 0
    packet = [0xFF, 0xFF, servo_id, 4, 3, 40, val]
    packet.append((~sum(packet[2:])) & 0xFF)
    uart.write(bytearray(packet))
    time.sleep(0.01)

def send_raw_position(uart, servo_id, pos):
    """Sends raw packet to command a specific tick position"""
    pos_int = int(pos) % 4096
    packet = [
        0xFF, 0xFF, servo_id, 5, 3, 42,
        pos_int & 0xFF, (pos_int >> 8) & 0xFF
    ]
    packet.append((~sum(packet[2:])) & 0xFF)
    uart.write(bytearray(packet))
    time.sleep(0.01)

def release_all(uart):
    """Drop torque on everything. Safe to call repeatedly and from a signal.

    Broadcast (0xFE) first so one write covers all twelve even if the bus
    is noisy, then per-servo in case a broadcast got mangled in flight.
    """
    if uart is None or not uart.is_open:
        return
    try:
        for _ in range(2):
            set_torque(uart, 0xFE, False)
        for s_id in config.SERVO_IDS:
            set_torque(uart, s_id, False)
        uart.flush()
    except Exception as exc:                                # noqa: BLE001
        print(f"  (torque release failed: {exc})")


def save_calibration(offsets, directions):
    """Persist the calibration atomically. Never leaves a half-written file."""
    try:
        safe_io.write_json(config.CALIBRATION_FILE, {
            "SERVO_CENTER_OFFSET": [int(v) for v in offsets],
            "SERVO_DIRECTION": [int(v) for v in directions],
            "saved_at": time.strftime("%Y-%m-%d %H:%M:%S"),
        })
        print(f"\nSaved to {config.CALIBRATION_FILE} -- it overrides config.py "
              f"on the next start. Delete it to fall back to the defaults.")
        return True
    except OSError as exc:
        print(f"\nCould not write {config.CALIBRATION_FILE}: {exc}")
        print("Paste the block below into config.py by hand instead.")
        return False


def main():
    try:
        uart = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.05)
    except Exception as e:
        print(f"Failed to open serial port: {e}")
        sys.exit(1)

    # Every exit path releases torque: normal return, exception, Ctrl-C,
    # and SIGTERM (which does NOT run atexit on its own -- it has to be
    # caught, or the interpreter just dies with the servos still holding).
    atexit.register(release_all, uart)
    for _signame in ("SIGTERM", "SIGHUP"):
        _sig = getattr(signal, _signame, None)
        if _sig is not None:
            signal.signal(_sig, lambda *_: sys.exit(1))

    n = len(config.SERVO_IDS)
    offsets = list(config.SERVO_CENTER_OFFSET)
    directions = list(config.SERVO_DIRECTION)

    # Enable torque on all configured servos
    for s_id in config.SERVO_IDS:
        set_torque(uart, s_id, True)

    print(f"{n} joints configured. Commands per joint:")
    print("  <enter>      move to current offset (starts at 0)")
    print("  +N / -N      nudge offset by N ticks (~11.4 ticks = 1 degree)")
    print("  d            flip this joint's direction (+1 <-> -1)")
    print("  t            TEST the physical direction sweep")
    print("  n            next joint (keeps current offset/direction)")
    print("  s            skip remaining joints and save what you have")
    print()

    try:
        for i in range(n):
            axis = config.JOINT_AXES[i]
            s_id = config.SERVO_IDS[i]
            print(f"--- joint {i} (servo id {s_id}, {axis}) ---")
            
            # Move immediately to current config offset
            send_raw_position(uart, s_id, CENTER + offsets[i])
            
            while True:
                cmd = input(f"  offset={offsets[i]:+d} dir={directions[i]:+d} > ").strip().lower()
                
                if cmd == "":
                    # Re-assert current position
                    send_raw_position(uart, s_id, CENTER + offsets[i])
                    continue
                
                if cmd == "n":
                    break
                    
                if cmd == "s":
                    raise KeyboardInterrupt
                    
                if cmd == "d":
                    # Flip direction in memory
                    directions[i] *= -1
                    config.SERVO_DIRECTION[i] = directions[i]
                    print(f"  -> Direction flipped to {directions[i]}. Input commands (+N / -N) will now be inverted.")
                    continue
                    
                if cmd == "t":
                    # Test sweep to visually confirm which way is "Positive"
                    print("  -> Testing logical positive (+300 ticks)...")
                    test_target = CENTER + offsets[i] + (300 * directions[i])
                    send_raw_position(uart, s_id, test_target)
                    time.sleep(1)
                    
                    # Return back to the calibrated center
                    send_raw_position(uart, s_id, CENTER + offsets[i])
                    continue
                
                try:
                    delta = int(cmd)
                except ValueError:
                    print("  (unrecognised -- use +N, -N, d, t, n, or s)")
                    continue
                
                # Multiply delta by direction so +N and -N move logically, not raw
                offsets[i] += (delta * directions[i])
                config.SERVO_CENTER_OFFSET[i] = offsets[i]
                send_raw_position(uart, s_id, CENTER + offsets[i])
                
    except KeyboardInterrupt:
        print("\nstopped early -- saving the values gathered so far.\n")

    save_calibration(offsets, directions)

    print("\nOr paste this into config.py:\n")
    print("SERVO_CENTER_OFFSET = " + str(offsets))
    print("SERVO_DIRECTION = " + str(directions))

    release_all(uart)
    uart.close()

if __name__ == "__main__":
    main()
