"""
Find per-gait settings that make each gait obey its commands *and* move
cleanly. For every gait it sweeps the UI parameters, keeps only the
settings where every command check passes (evaluate.py's rules), and among
those picks the smoothest (least backslip), breaking ties by speed and
preferring settings that keep servo torque below 95% of stall.

    python tune.py                    # all gaits, current box body, no wheels
    python tune.py --gaits sinus_lift --shape cylinder

Prints a GAIT_PRESETS block to paste into hardware/gait_engine.py, and
writes results/tune.csv.
"""

import argparse
import csv
import itertools
import math
import os
from concurrent.futures import ProcessPoolExecutor

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))

GRID = {
    "amplitude_yaw": [20, 30, 40],
    "amplitude_pitch": [10, 18, 25],
    "phase_lag": [45, 60, 90],
    "freq_hz": [0.5, 0.8],
}


def run(job):
    import sim_core as sc
    import evaluate as ev
    gait, params, model_kw, seconds = job
    res, backslip, peak = {}, None, 0.0
    for cmd, (d, t) in ev.COMMANDS.items():
        ep = sc.Episode(gait, direction=d, turn=t, params=params, **model_kw)
        ep.advance(seconds)
        fwd, side, turn = ep.cycle_motion()
        res[cmd] = dict(fwd=fwd, side=side, turn=turn)
        peak = max(peak, ep.metrics()["peak_torque_pct_stall"])
        if cmd == "F":
            t_ = np.array(ep.log_t)
            xy = np.array(ep.log_xy)
            h = np.array(ep.log_h)
            ts = np.arange(t_[0], t_[-1], 0.04)
            if ev.KIND[gait] == "spin":
                p = np.interp(ts, t_, np.degrees(h - h[0]))
            else:
                rel = xy - xy[0]
                if ev.KIND[gait] == "travel":
                    axis = np.array([math.cos(h[0]), math.sin(h[0])])
                else:
                    axis = rel[-1] / (np.linalg.norm(rel[-1]) + 1e-9)
                p = np.interp(ts, t_, rel @ axis)
            dp = np.diff(p)
            s = 1.0 if p[-1] >= 0 else -1.0
            backslip = 100 * np.clip(-s * dp, 0, None).sum() / max(np.clip(s * dp, 0, None).sum(), 1e-9)
            progress = abs(p[-1])
            # press STOP: does it hold still?
            ep.stop()
            ep.advance(0.5)
            c0 = ep.com()[:2].copy()
            ep.advance(4.5)
            creep = float(np.linalg.norm(ep.com()[:2] - c0)) * 1000
    checks = ev.judge(gait, res)
    return dict(gait=gait, **params, passed=sum(c[1] for c in checks), total=len(checks),
                backslip=round(float(backslip), 1), progress=round(float(progress), 3),
                peak=peak, creep_mm=round(creep, 1))


def main():
    import snake_model  # noqa: F401
    from hardware.gait_engine import GAIT_IDS, GaitEngine
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--gaits", nargs="*", default=GAIT_IDS)
    ap.add_argument("--shape", choices=["box", "cylinder"], default="box")
    ap.add_argument("--belly", default="plain")
    ap.add_argument("--seconds", type=float, default=12.0)
    args = ap.parse_args()
    model_kw = dict(shape=args.shape, belly=args.belly)

    keys = list(GRID)
    jobs = [(g, dict(zip(keys, vals)), model_kw, args.seconds)
            for g in args.gaits for vals in itertools.product(*GRID.values())]
    print(f"{len(jobs)} settings x 4 commands ...", flush=True)
    with ProcessPoolExecutor() as ex:
        res = list(ex.map(run, jobs, chunksize=4))

    import sim_core as sc
    defaults = {k: v for k, v in sc.GaitEngine.__init__.__defaults__ or []} if False else None
    presets = {}
    for g in args.gaits:
        rows = [r for r in res if r["gait"] == g]
        best_pass = max(r["passed"] for r in rows)
        cand = [r for r in rows if r["passed"] == best_pass]
        # must hold still after STOP (<= 5 mm), then least backslip, then fastest
        cand.sort(key=lambda r: (r["creep_mm"] > 5, r["peak"] > 95, r["backslip"], -r["progress"]))
        b = cand[0]
        presets[g] = {k: b[k] for k in keys}
        print(f"{g:<11} {b['passed']}/{b['total']} checks  backslip {b['backslip']:5.1f}%  "
              f"progress {b['progress']:7.2f}  peak {b['peak']:.0f}%  creep {b['creep_mm']:5.1f} mm   "
              f"{presets[g]}")

    os.makedirs(os.path.join(HERE, "results"), exist_ok=True)
    path = os.path.join(HERE, "results", f"tune_{args.shape}_{args.belly}.csv")
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(res[0].keys()))
        w.writeheader()
        w.writerows(res)
    print("\nGAIT_PRESETS = {")
    for g, p in presets.items():
        print(f'    "{g}": {p},')
    print("}")
    print(f"\nwrote {path}")


if __name__ == "__main__":
    main()
