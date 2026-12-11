"""
How clean is the motion? For each body design and gait (forward command):

  backslip   -- of all the movement along the intended direction, how much
                was *backwards* (the "rolls back in between" effect), %
  wobble     -- sideways jitter of the body's centre around its own path, cm
  drift      -- unwanted heading change while driving straight, deg
  idle creep -- how far the robot moves in the 5 s after STOP, mm
                (servos holding their last pose, nothing commanded)

    python smoothness.py
    python smoothness.py --configs box cyl cyl+bands --gaits sinus_lift sidewind

Writes results/smoothness.csv and results/smoothness.png.
"""

import argparse
import csv
import math
import os
from concurrent.futures import ProcessPoolExecutor

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))

CONFIGS = {
    "box":        dict(shape="box", belly="plain"),
    "box+wheels": dict(shape="box", belly="wheels"),
    "cyl":        dict(shape="cylinder", belly="plain"),
    "cyl+bands":  dict(shape="cylinder", belly="bands"),
    "cyl+ring":   dict(shape="cylinder", belly="ring", bands=False),
}
KIND = {"sinus_lift": "travel", "slither": "travel", "inchworm": "travel",
        "helix": "travel", "sidewind": "sideways", "roll": "sideways", "pivot": "spin"}


def run(job):
    import sim_core as sc
    cfg, gait, seconds, fr = job
    ep = sc.Episode(gait, friction=fr, **CONFIGS[cfg])
    ep.advance(seconds)
    t = np.array(ep.log_t)
    xy = np.array(ep.log_xy)
    h = np.array(ep.log_h)
    h0 = h[0]
    fwd_dir = np.array([math.cos(h0), math.sin(h0)])
    left_dir = np.array([-math.sin(h0), math.cos(h0)])
    rel = xy - xy[0]
    kind = KIND[gait]

    # resample to 25 Hz so per-step increments are comparable
    ts = np.arange(t[0], t[-1], 0.04)
    if kind == "spin":
        p = np.interp(ts, t, np.degrees(h - h0))
        perp = None
    else:
        axis = fwd_dir if kind == "travel" else left_dir
        if kind == "sideways":       # sideways gaits: measure along their own net direction
            net = rel[-1] / (np.linalg.norm(rel[-1]) + 1e-9)
            axis = net
        p = np.interp(ts, t, rel @ axis)
        q = np.interp(ts, t, rel @ np.array([-axis[1], axis[0]]))
        perp = q
    dp = np.diff(p)
    sign = 1.0 if p[-1] >= 0 else -1.0
    fw = np.sum(np.clip(sign * dp, 0, None))
    bw = np.sum(np.clip(-sign * dp, 0, None))
    backslip = 100.0 * bw / max(fw, 1e-9)

    if perp is not None:
        # wobble = RMS deviation from a smooth (1 s moving average) path
        k = 25
        sm = np.convolve(perp, np.ones(k) / k, mode="valid")
        wobble = float(np.sqrt(np.mean((perp[k // 2: k // 2 + len(sm)] - sm) ** 2))) * 100
        drift = float(np.degrees(h[-1] - h0)) if kind == "travel" else float("nan")
        net = abs(p[-1]) * 100
    else:
        wobble, drift, net = float("nan"), float("nan"), abs(p[-1])

    # idle: stop the gait, let it settle 0.5 s, then watch 5 s
    ep.stop()
    ep.advance(0.5)
    c0 = ep.com()[:2].copy()
    ep.advance(5.0)
    creep = float(np.linalg.norm(ep.com()[:2] - c0)) * 1000

    return dict(config=cfg, gait=gait, net=round(net, 1), backslip_pct=round(backslip, 1),
                wobble_cm=round(wobble, 2), drift_deg=round(drift, 1),
                idle_creep_mm=round(creep, 2))


def main():
    import snake_model  # noqa: F401
    from hardware.gait_engine import GAIT_IDS, GAIT_INFO
    names = {g["id"]: g["name"] for g in GAIT_INFO}
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--configs", nargs="*", default=list(CONFIGS))
    ap.add_argument("--gaits", nargs="*", default=GAIT_IDS)
    ap.add_argument("--seconds", type=float, default=12.0)
    ap.add_argument("--tag", default="")
    ap.add_argument("--friction", type=float, default=None)
    args = ap.parse_args()

    jobs = [(c, g, args.seconds, args.friction) for c in args.configs for g in args.gaits]
    with ProcessPoolExecutor() as ex:
        res = list(ex.map(run, jobs))

    print(f"{'':12}{'gait':<20}{'moved':>8}{'backslip':>10}{'wobble':>9}{'drift':>8}{'idle creep':>12}")
    print(f"{'':12}{'':<20}{'cm|deg':>8}{'%':>10}{'cm':>9}{'deg':>8}{'mm':>12}")
    for c in args.configs:
        rows = [r for r in res if r["config"] == c]
        for r in rows:
            print(f"{c:<12}{names[r['gait']]:<20}{r['net']:>8.1f}{r['backslip_pct']:>10.1f}"
                  f"{r['wobble_cm']:>9.2f}{r['drift_deg']:>8.1f}{r['idle_creep_mm']:>12.2f}")
        bs = np.mean([r["backslip_pct"] for r in rows])
        cr = np.max([r["idle_creep_mm"] for r in rows])
        print(f"{c:<12}{'-> mean backslip':<20}{'':>8}{bs:>10.1f}{'':>9}{'':>8}{'max ' + format(cr, '.2f'):>12}\n")

    os.makedirs(os.path.join(HERE, "results"), exist_ok=True)
    base = os.path.join(HERE, "results", "smoothness" + (f"_{args.tag}" if args.tag else ""))
    with open(base + ".csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(res[0].keys()))
        w.writeheader()
        w.writerows(res)
    chart(res, args, names, base + ".png")
    print(f"wrote {base}.csv / .png")


def chart(res, args, names, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    gaits, cfgs = args.gaits, args.configs
    fig, axes = plt.subplots(1, 2, figsize=(14, 0.6 * len(gaits) + 2), dpi=150)
    colors = ["#888888", "#c0563a", "#3a6fb0", "#2f7d5b", "#a86bb8", "#d9a400"]
    y = np.arange(len(gaits))
    hgt = 0.8 / len(cfgs)
    for j, c in enumerate(cfgs):
        bs = [next(r["backslip_pct"] for r in res if r["config"] == c and r["gait"] == g) for g in gaits]
        cr = [next(r["idle_creep_mm"] for r in res if r["config"] == c and r["gait"] == g) for g in gaits]
        axes[0].barh(y + j * hgt, bs, hgt, label=c, color=colors[j % len(colors)])
        axes[1].barh(y + j * hgt, cr, hgt, label=c, color=colors[j % len(colors)])
    for ax, title in zip(axes, ["Backslip: backward motion as % of forward motion (lower = smoother)",
                                "Idle creep after STOP, mm in 5 s (lower = holds still)"]):
        ax.set_yticks(y + 0.4 - hgt / 2, [names[g] for g in gaits])
        ax.invert_yaxis()
        ax.set_title(title, fontsize=10, loc="left")
        ax.spines[["top", "right"]].set_visible(False)
    axes[1].set_yticklabels([])
    axes[0].legend(fontsize=8, frameon=False)
    fig.tight_layout()
    fig.savefig(path)


if __name__ == "__main__":
    main()
