"""
Check the RC-style Drive mode: does each stick input do what an RC car would?

    python drive_test.py

Runs each input for a few seconds (starting from rest each time) and checks:
  forward          -> moves toward the head, roughly straight
  backward         -> moves toward the tail
  left / right     -> spins in place, CCW / CW
  forward + left   -> arcs left (moves forward AND turns CCW)
  forward + right  -> arcs right
  backward + left/right -> reverses while turning
"""

import math
import sys

import numpy as np

import sim_core as sc

INPUTS = [
    ("forward",          1,  0, lambda f, s, t: f > 0.08 and abs(t) < 25),
    ("backward",        -1,  0, lambda f, s, t: f < -0.08 and abs(t) < 25),
    ("left (spin)",      0, -1, lambda f, s, t: t > 60 and math.hypot(f, s) < 0.15),
    ("right (spin)",     0,  1, lambda f, s, t: t < -60 and math.hypot(f, s) < 0.15),
    ("forward + left",   1, -1, lambda f, s, t: f > 0.05 and t > 20),
    ("forward + right",  1,  1, lambda f, s, t: f > 0.05 and t < -20),
    ("backward + left",  -1, -1, lambda f, s, t: f < -0.05 and abs(t) > 20),
    ("backward + right", -1,  1, lambda f, s, t: f < -0.05 and abs(t) > 20),
]


def run(throttle, steer, seconds, **model_kw):
    ep = sc.Episode("drive", direction=throttle or 1, turn=steer, **model_kw)
    ep.engine._drive_spin = throttle == 0
    ep.advance(seconds)
    return ep.cycle_motion()


def main():
    seconds = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0
    ok = 0
    print(f"{'input':<18}{'forward':>10}{'sideways':>10}{'turned':>10}")
    for name, th, st, check in INPUTS:
        f, s, t = run(th, st, seconds)
        good = check(f, s, t)
        ok += good
        print(f"{name:<18}{f * 100:>8.0f}cm{s * 100:>8.0f}cm{t:>8.0f}deg   {'PASS' if good else 'FAIL'}")
    print(f"\n{ok}/{len(INPUTS)} inputs behave like an RC car ({seconds:.0f} s each)")


if __name__ == "__main__":
    main()
