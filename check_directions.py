"""
Check that every joint bends the way the gait math (and the simulator)
assumes a *positive* angle bends it. Run on the robot after calibrate.py:

    python3 check_directions.py

The convention, looking down on the snake with its head pointing away
from you:

    yaw joint,   +20 deg  ->  the TAIL-side segment swings to the RIGHT
    pitch joint, +20 deg  ->  the TAIL-side segment lifts UP

(judge the tail side *relative to* the head side of that joint -- if the
robot is on the floor it may be the head side that actually moves.)

If a joint goes the other way, answer "n" and its SERVO_DIRECTION is
flipped and re-tested. At the end calibration.json is rewritten with the
corrected directions (the centre offsets are kept as they are).

Why this matters: in simulation, flipping the sign of just the pitch
joints drops the gaits from 24/27 correct behaviours to 16/27, and
flipping yaw drops it to 10/27 -- turns come out mirrored and sidewinding
and pivot go the wrong way. A single mirrored servo breaks the wave.
"""

import sys
import time

import config
import safe_io
from hardware.servo_bus import ServoBus

TEST_DEG = 20.0
SPEED = 400
ACC = 20


def main():
    bus = ServoBus(config)
    if bus.simulate:
        print(f"servo bus not available ({bus.simulate_reason}) -- run this on the robot.")
        return 1
    n = len(config.SERVO_IDS)
    dirs = list(config.SERVO_DIRECTION)
    changed = False
    try:
        bus.torque_all(True)
        bus.set_angles({i: 0.0 for i in range(n)}, speed=SPEED, acc=ACC)
        time.sleep(2.0)
        for i, axis in enumerate(config.JOINT_AXES):
            expect = ("TAIL side swings to the robot's RIGHT" if axis == "yaw"
                      else "TAIL side lifts UP")
            while True:
                bus.set_angle(i, TEST_DEG, speed=SPEED, acc=ACC)
                time.sleep(1.2)
                ans = input(f"joint {i:2d} (servo id {config.SERVO_IDS[i]}, {axis}): "
                            f"{expect}?  [y]es / [n]o / [r]epeat / [q]uit > ").strip().lower()
                bus.set_angle(i, 0.0, speed=SPEED, acc=ACC)
                time.sleep(1.0)
                if ans == "r":
                    continue
                if ans == "q":
                    raise KeyboardInterrupt
                if ans == "n":
                    dirs[i] = -dirs[i]
                    config.SERVO_DIRECTION[i] = dirs[i]   # servo_bus reads it live
                    changed = True
                    print(f"   flipped joint {i} to {dirs[i]:+d}; showing it again...")
                    continue
                break
    except KeyboardInterrupt:
        print("\nstopped.")
    finally:
        bus.torque_all(False)
        bus.close()

    if changed:
        safe_io.write_json(config.CALIBRATION_FILE, {
            "SERVO_CENTER_OFFSET": [int(v) for v in config.SERVO_CENTER_OFFSET],
            "SERVO_DIRECTION": [int(v) for v in dirs],
            "saved_at": time.strftime("%Y-%m-%d %H:%M:%S"),
        })
        print(f"\nsaved corrected directions to {config.CALIBRATION_FILE}:")
        print(f"SERVO_DIRECTION = {dirs}")
    else:
        print("\nall joints already match the convention -- nothing changed.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
