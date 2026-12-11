"""
Run every gait in the physics simulation and compare them.

    python benchmark.py                    # bare robot on a wooden floor
    python benchmark.py --belly wheels     # with passive belly wheels
    python benchmark.py --seconds 20 --friction 0.6

Writes results/benchmark_<belly>.csv and results/benchmark_<belly>.png:
speed, peak servo torque (% of the ST3215's stall torque) and mechanical
power for each gait -- i.e. which gaits actually move this robot on this
floor, and which ones are close to stalling a servo.
"""

import argparse
import csv
import os
import time

import sim_core as sc
from hardware.gait_engine import GAIT_IDS

HERE = os.path.dirname(os.path.abspath(__file__))


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seconds", type=float, default=12.0)
    ap.add_argument("--belly", choices=["plain", "wheels", "ring", "bands"], default="plain")
    ap.add_argument("--shape", choices=["box", "cylinder"], default="cylinder")
    ap.add_argument("--friction", type=float, default=None)
    ap.add_argument("--gaits", nargs="*", default=GAIT_IDS)
    args = ap.parse_args()

    os.makedirs(os.path.join(HERE, "results"), exist_ok=True)
    rows = []
    print(f"{'gait':<20}{'speed':>9}{'fwd':>8}{'side':>8}{'turn':>8}"
          f"{'peak tau':>10}{'power':>8}")
    print(f"{'':<20}{'cm/s':>9}{'m':>8}{'m':>8}{'deg':>8}{'% stall':>10}{'W':>8}")
    for g in args.gaits:
        t = time.time()
        ep = sc.Episode(g, belly=args.belly, shape=args.shape, friction=args.friction)
        ep.advance(args.seconds)
        m = ep.metrics()
        m["belly"] = args.belly
        rows.append(m)
        print(f"{m['name']:<20}{m['speed_cm_s']:>9.2f}{m['forward_m']:>8.3f}"
              f"{m['sideways_m']:>8.3f}{m['heading_change_deg']:>8.1f}"
              f"{m['peak_torque_pct_stall']:>9.1f}%{m['mech_power_W']:>8.2f}"
              f"   ({time.time() - t:.1f}s)")

    base = os.path.join(HERE, "results", f"benchmark_{args.shape}_{args.belly}")
    with open(base + ".csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    chart(rows, base + ".png", args)
    print(f"\nwrote {base}.csv and {base}.png")


def chart(rows, path, args):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    names = [r["name"] for r in rows]
    panels = [
        ("speed_cm_s", "Speed along path (cm/s)", "#2f7d5b"),
        ("peak_torque_pct_stall", "Peak servo torque (% of stall)", "#c0563a"),
        ("mech_power_W", "Mechanical power (W)", "#3a6fb0"),
    ]
    fig, axes = plt.subplots(1, 3, figsize=(15, 4.8), dpi=150)
    for ax, (key, title, color) in zip(axes, panels):
        vals = [r[key] or 0 for r in rows]
        bars = ax.barh(names, vals, color=color)
        ax.invert_yaxis()
        ax.set_title(title, fontsize=11, loc="left")
        ax.spines[["top", "right"]].set_visible(False)
        ax.bar_label(bars, fmt="%.1f", padding=3, fontsize=9)
        if key == "peak_torque_pct_stall":
            ax.axvline(100, color="#888", ls="--", lw=1)
        ax.margins(x=0.18)
    for ax in axes[1:]:
        ax.set_yticklabels([])
    surface = {"wheels": "passive belly wheels",
               "ring": "round segments with a ring of 8 passive wheels",
               "bands": "rubber bands", "plain": "no wheels"}[args.belly] + f", {args.shape} body"
    fig.suptitle(f"VIPER gait comparison -- MuJoCo, {args.seconds:.0f} s per gait, "
                 f"{surface} on wood", x=0.01, ha="left", fontsize=13)
    fig.tight_layout()
    fig.savefig(path)


if __name__ == "__main__":
    main()
