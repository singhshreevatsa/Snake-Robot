"""
Does the snake still do the right thing when it is NOT upright?

A round body can land any way up, and rolls during some gaits. This test:

  A. starts the robot rolled over by 0 / 90 / 180 / 270 deg and checks
     head raise (head actually goes UP), drive forward (goes toward the
     head), drive forward+left (turns left) and spin left (turns CCW);
  B. drives one long continuous RC session (no resets between inputs, the
     way you drive it live) and checks every input against what it should
     do, starting from wherever the previous input left the body.

    python orientation_test.py            # with the simulated IMU (roll compensation)
    python orientation_test.py --no-imu   # without, for comparison
"""

import argparse
import math
from concurrent.futures import ProcessPoolExecutor

import numpy as np

SESSION = [  # (label, throttle, steer, seconds, check(fwd_m, turn_deg))
    ("forward",         1,  0, 8, lambda f, t: f > 0.08 and abs(t) < 30),
    ("spin left",       0, -1, 6, lambda f, t: t > 45),
    ("forward",         1,  0, 8, lambda f, t: f > 0.08 and abs(t) < 30),
    ("spin right",      0,  1, 6, lambda f, t: t < -45),
    ("forward + left",  1, -1, 8, lambda f, t: f > 0.04 and t > 15),
    ("reverse",        -1,  0, 6, lambda f, t: f < -0.05 and abs(t) < 30),
    ("forward + right", 1,  1, 8, lambda f, t: f > 0.04 and t < -15),
    ("spin left",       0, -1, 6, lambda f, t: t > 45),
    ("forward",         1,  0, 8, lambda f, t: f > 0.08 and abs(t) < 30),
]


def _avg_pose(ep, seconds=1.0):
    """CoM and heading averaged over the last `seconds` (removes wiggle)."""
    t = np.array(ep.log_t)
    m = t >= t[-1] - seconds
    return np.array(ep.log_xy)[m].mean(0), float(np.array(ep.log_h)[m].mean())


def head_roll_deg(ep):
    r = ep.bus.link_rolls()
    return math.degrees(r[0]) if r else float("nan")


def run_rolled(args):
    roll, imu, sign, gain = args
    import sim_core as sc
    import sim_engine as se
    se.ROLL_COMP_SIGN = sign
    if gain is not None:
        se.ROLL_COMP_GAIN = gain
    out = {}
    # head raise
    ep = sc.Episode("head_lift", init_roll_deg=roll, imu=imu)
    ep.advance(6)
    out["head_cm"] = float(np.mean([ep.data.xpos[1][2]])) * 100
    # drive forward / forward+left / spin left
    for key, th, st in (("fwd", 1, 0), ("arcL", 1, -1), ("spinL", 0, -1)):
        ep = sc.Episode("drive", direction=th or 1, turn=st, init_roll_deg=roll, imu=imu)
        ep.engine._drive_spin = th == 0
        ep.advance(8)
        f, s, t = ep.cycle_motion()
        out[key] = (f, t)
    ok = [out["head_cm"] > 9,
          out["fwd"][0] > 0.08 and abs(out["fwd"][1]) < 30,
          out["arcL"][0] > 0.04 and out["arcL"][1] > 15,
          out["spinL"][1] > 45]
    return roll, out, ok


def run_session(args):
    imu, sign, gain = args
    import sim_core as sc
    import sim_engine as se
    se.ROLL_COMP_SIGN = sign
    if gain is not None:
        se.ROLL_COMP_GAIN = gain
    ep = sc.Episode("drive", imu=imu)
    rows, rolls = [], []
    for label, th, st, secs, check in SESSION:
        ep.direction, ep.turn = (th or 1), st
        ep.engine._drive_spin = th == 0
        ep.advance(1.0)                      # let the cross-fade settle
        xy0, h0 = _avg_pose(ep)
        for _ in range(int(secs * 2)):
            ep.advance(0.5)
            rolls.append(abs(head_roll_deg(ep)))
        xy1, h1 = _avg_pose(ep)
        d = xy1 - xy0
        f = d[0] * math.cos(h0) + d[1] * math.sin(h0)
        t = math.degrees(h1 - h0)
        rows.append((label, f, t, bool(check(f, t))))
    return rows, max(rolls)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--no-imu", action="store_true")
    ap.add_argument("--sign", type=int, choices=[1, -1], default=1)
    ap.add_argument("--gain", type=float, default=None)
    args = ap.parse_args()
    imu = not args.no_imu

    with ProcessPoolExecutor() as ex:
        rolled = list(ex.map(run_rolled, [(r, imu, args.sign, args.gain) for r in (0, 90, 180, 270)]))
        session = ex.submit(run_session, (imu, args.sign, args.gain)).result()

    print(f"=== A. starting rolled over ({'IMU roll compensation' if imu else 'no IMU'}) ===")
    print(f"{'roll':>5} | {'head raise':>11} | {'forward':>14} | {'fwd + left':>14} | {'spin left':>9} | ok")
    total = 0
    for roll, o, ok in rolled:
        total += sum(ok)
        print(f"{roll:>4}Â° | {o['head_cm']:>8.1f} cm | {o['fwd'][0]*100:>5.0f}cm {o['fwd'][1]:>4.0f}Â° | "
              f"{o['arcL'][0]*100:>5.0f}cm {o['arcL'][1]:>4.0f}Â° | {o['spinL'][1]:>7.0f}Â° | {sum(ok)}/4")
    print(f"-> {total}/16\n")

    rows, maxroll = session
    print(f"=== B. continuous RC session, no resets ({'IMU' if imu else 'no IMU'}) ===")
    for label, f, t, ok in rows:
        print(f"  {label:<16} moved {f*100:>5.0f} cm  turned {t:>5.0f}Â°   {'PASS' if ok else 'FAIL'}")
    print(f"-> {sum(r[3] for r in rows)}/{len(rows)} inputs correct; head rolled up to {maxroll:.0f}Â°")


if __name__ == "__main__":
    main()
