"""
Does each command make the robot do what the button says?

For every gait it runs FORWARD, BACKWARD, LEFT and RIGHT in the physics
model and checks the result against what that gait is supposed to do:

  travel gaits  (sinus lift, lateral undulation, rectilinear, helix)
      forward goes toward the head, backward goes toward the tail,
      left turns counter-clockwise, right turns clockwise
  sideways gaits (sidewinding, rolling arc)
      moves sideways, backward reverses it, left/right steer opposite ways
  pivot
      left spins counter-clockwise, right spins clockwise

Repeats the test for several body designs so you can see which hardware
change fixes which gait before you build it:

    python evaluate.py                       # default design comparison
    python evaluate.py --configs box cylinder cylinder+wheels
    python evaluate.py --pitch-sign -1       # robot whose pitch servos are flipped

Writes results/evaluate.csv and results/evaluate.png.
"""

import argparse
import csv
import os
import time
from concurrent.futures import ProcessPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))

KIND = {
    "sinus_lift": "travel", "slither": "travel", "inchworm": "travel", "helix": "travel",
    "sidewind": "sideways", "roll": "sideways",
    "pivot": "spin",
}
COMMANDS = {"F": (1, 0), "B": (-1, 0), "L": (1, -1), "R": (1, 1)}

CONFIGS = {
    "box":             dict(shape="box", belly="plain"),
    "cylinder":        dict(shape="cylinder", belly="plain"),
    "box+wheels":      dict(shape="box", belly="wheels"),
    "cylinder+wheels": dict(shape="cylinder", belly="wheels"),
    "cyl+ring":        dict(shape="cylinder", belly="ring", bands=False),
    "cyl+ring+bands":  dict(shape="cylinder", belly="ring", bands=True),
}

MOVE_M = 0.08      # must travel at least this far (cycle-averaged) to count
TURN_DEG = 20.0    # left and right must differ from straight by this much


def run_one(job):
    import sim_core as sc
    cfg, gait, cmd, seconds, extra = job
    extra = dict(extra)
    if extra.pop("engine", "current") == "original":
        # the gait engine as it was before the sim-driven fixes
        import importlib.util
        spec = importlib.util.spec_from_file_location(
            "gait_engine_original", os.path.join(HERE, "reference", "gait_engine_original.py"))
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        sc.GaitEngine = mod.GaitEngine
    d, t = COMMANDS[cmd]
    ep = sc.Episode(gait, direction=d, turn=t, **CONFIGS[cfg], **extra)
    ep.advance(seconds)
    fwd, side, turn = ep.cycle_motion()
    m = ep.metrics()
    return dict(config=cfg, gait=gait, cmd=cmd, fwd=fwd, side=side, turn=turn,
                peak=m["peak_torque_pct_stall"], power=m["mech_power_W"])


def judge(gait, r):
    """r: {cmd: result}. Returns list of (check name, passed, detail)."""
    F, B, L, R = r["F"], r["B"], r["L"], r["R"]
    kind = KIND[gait]
    out = []
    if kind == "travel":
        out.append(("forward goes forward", F["fwd"] > MOVE_M, f"{F['fwd'] * 100:+.0f} cm"))
        out.append(("backward goes backward", B["fwd"] < -MOVE_M, f"{B['fwd'] * 100:+.0f} cm"))
        out.append(("left turns left", L["turn"] - F["turn"] > TURN_DEG,
                    f"{L['turn'] - F['turn']:+.0f} deg"))
        out.append(("right turns right", R["turn"] - F["turn"] < -TURN_DEG,
                    f"{R['turn'] - F['turn']:+.0f} deg"))
    elif kind == "sideways":
        out.append(("forward moves sideways", abs(F["side"]) > MOVE_M, f"{F['side'] * 100:+.0f} cm"))
        out.append(("backward reverses it", F["side"] * B["side"] < 0 and abs(B["side"]) > MOVE_M,
                    f"{B['side'] * 100:+.0f} cm"))
        out.append(("left turns left", L["turn"] - F["turn"] > TURN_DEG,
                    f"{L['turn'] - F['turn']:+.0f} deg"))
        out.append(("right turns right", R["turn"] - F["turn"] < -TURN_DEG,
                    f"{R['turn'] - F['turn']:+.0f} deg"))
    else:  # spin
        disp = lambda x: (x["fwd"] ** 2 + x["side"] ** 2) ** 0.5
        out.append(("left spins CCW", L["turn"] > 2 * TURN_DEG, f"{L['turn']:+.0f} deg"))
        out.append(("right spins CW", R["turn"] < -2 * TURN_DEG, f"{R['turn']:+.0f} deg"))
        out.append(("stays in place", max(disp(L), disp(R)) < 0.25,
                    f"{max(disp(L), disp(R)) * 100:.0f} cm drift"))
    return out


def main():
    import snake_model  # noqa: F401  (puts the robot's code on sys.path)
    from hardware.gait_engine import GAIT_IDS, GAIT_INFO
    names = {g["id"]: g["name"] for g in GAIT_INFO}

    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--configs", nargs="*", default=list(CONFIGS))
    ap.add_argument("--gaits", nargs="*", default=GAIT_IDS)
    ap.add_argument("--seconds", type=float, default=12.0)
    ap.add_argument("--pitch-sign", type=int, choices=[1, -1], default=1)
    ap.add_argument("--yaw-sign", type=int, choices=[1, -1], default=1)
    ap.add_argument("--friction", type=float, default=None)
    ap.add_argument("--tag", default="")
    ap.add_argument("--engine", choices=["current", "original"], default="current",
                    help="'original' = reference/gait_engine_original.py (before the fixes)")
    args = ap.parse_args()

    extra = dict(pitch_sign=args.pitch_sign, yaw_sign=args.yaw_sign, friction=args.friction,
                 engine=args.engine)
    jobs = [(c, g, k, args.seconds, extra) for c in args.configs for g in args.gaits
            for k in COMMANDS]
    t0 = time.time()
    with ProcessPoolExecutor() as ex:
        results = list(ex.map(run_one, jobs))
    print(f"{len(jobs)} runs in {time.time() - t0:.0f}s\n")

    by = {}
    for r in results:
        by.setdefault((r["config"], r["gait"]), {})[r["cmd"]] = r

    rows, score = [], {}
    for c in args.configs:
        print(f"=== {c} " + "=" * (60 - len(c)))
        ok_total = n_total = 0
        for g in args.gaits:
            checks = judge(g, by[(c, g)])
            ok = sum(p for _, p, _ in checks)
            ok_total += ok
            n_total += len(checks)
            peak = max(x["peak"] for x in by[(c, g)].values())
            marks = "  ".join(f"{'PASS' if p else 'FAIL'} {name} ({det})"
                              for name, p, det in checks)
            print(f"  {names[g]:<19} {ok}/{len(checks)}  peak {peak:4.0f}%  | {marks}")
            for name, p, det in checks:
                rows.append(dict(config=c, gait=g, check=name, passed=p, detail=det))
        score[c] = (ok_total, n_total)
        print(f"  -> {ok_total}/{n_total} checks pass\n")

    os.makedirs(os.path.join(HERE, "results"), exist_ok=True)
    base = os.path.join(HERE, "results", "evaluate" + (f"_{args.tag}" if args.tag else ""))
    with open(base + ".csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    with open(base + "_raw.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(results[0].keys()))
        w.writeheader()
        w.writerows(results)
    heatmap(rows, args, names, base + ".png", score)
    print(f"wrote {base}.csv / .png")


def heatmap(rows, args, names, path, score):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np

    gaits, configs = args.gaits, args.configs
    frac = np.zeros((len(gaits), len(configs)))
    for i, g in enumerate(gaits):
        for j, c in enumerate(configs):
            ch = [r for r in rows if r["gait"] == g and r["config"] == c]
            frac[i, j] = sum(r["passed"] for r in ch) / len(ch)
    fig, ax = plt.subplots(figsize=(2.2 + 1.9 * len(configs), 1 + 0.55 * len(gaits)), dpi=150)
    ax.imshow(frac, cmap="RdYlGn", vmin=0, vmax=1, aspect="auto")
    for i in range(len(gaits)):
        for j in range(len(configs)):
            ch = [r for r in rows if r["gait"] == gaits[i] and r["config"] == configs[j]]
            ax.text(j, i, f"{sum(r['passed'] for r in ch)}/{len(ch)}", ha="center",
                    va="center", fontsize=10)
    ax.set_xticks(range(len(configs)),
                  [f"{c}\n{score[c][0]}/{score[c][1]}" for c in configs])
    ax.set_yticks(range(len(gaits)), [names[g] for g in gaits])
    ax.xaxis.tick_top()
    label = "original gait code" if args.engine == "original" else "fixed gait code"
    ax.set_title(f"Commands that do what they say ({label})", pad=40, loc="left")
    fig.tight_layout()
    fig.savefig(path)


if __name__ == "__main__":
    main()
