"""
Render presentation-quality videos of the simulated robot.

    python record.py                      # demo reel: every gait, 1080p60
    python record.py --gait sidewind      # one gait
    python record.py --4k                 # 3840x2160
    python record.py --belly wheels       # with passive belly wheels

Output goes to results/*.mp4. Each clip shows the chase camera, the path
the robot's centre of mass has travelled (green trail), a live readout,
and a picture-in-picture view from the head camera.
"""

import argparse
import math
import os
import time

import imageio.v2 as imageio
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

import sim_core as sc
from hardware.gait_engine import GAIT_IDS, GAIT_INFO

HERE = os.path.dirname(os.path.abspath(__file__))
BLURB = {g["id"]: g["blurb"] for g in GAIT_INFO}
AXES = {g["id"]: g["axes"] for g in GAIT_INFO}
GREEN = (77, 255, 168)


def font(size, bold=False):
    for name in (("segoeuib.ttf" if bold else "segoeui.ttf"), "arial.ttf", "DejaVuSans.ttf"):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            continue
    return ImageFont.load_default()


def wrap(text, fnt, width, draw):
    words, lines, cur = text.split(), [], ""
    for w in words:
        t = (cur + " " + w).strip()
        if draw.textlength(t, font=fnt) > width and cur:
            lines.append(cur)
            cur = w
        else:
            cur = t
    if cur:
        lines.append(cur)
    return lines


def add_trail(scene, pts, z=0.002, width=0.006):
    for a, b in zip(pts[:-1], pts[1:]):
        if scene.ngeom >= scene.maxgeom:
            return
        g = scene.geoms[scene.ngeom]
        mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3),
                            np.zeros(3), np.eye(3).flatten(),
                            np.array([0.30, 1.0, 0.66, 0.85], np.float32))
        mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, width,
                             np.array([a[0], a[1], z]), np.array([b[0], b[1], z]))
        scene.ngeom += 1


# Scripted RC session for the Drive clip: (start s, throttle, steer, label)
DRIVE_SCRIPT = [
    (0.0, 1, 0, "↑ forward"),
    (4.0, 0, -1, "← spin left (in place)"),
    (7.0, 1, 1, "↑ + → forward, steering right"),
    (11.0, -1, 0, "↓ reverse"),
    (13.5, 1, -1, "↑ + ← forward, steering left"),
]
DRIVE_SECONDS = 17.0
POSE_MODES = {"head_lift", "curl", "dance"}


def render_clip(writer, gait, args, W, H, fps):
    ep = sc.Episode(gait, direction=args.direction, turn=args.turn,
                    belly=args.belly, shape=args.shape, friction=args.friction)
    m, d = ep.model, ep.data
    main = mujoco.Renderer(m, H, W)
    pip_w, pip_h = W // 4, (W // 4) * 3 // 4
    pip = mujoco.Renderer(m, pip_h, pip_w)

    opt = mujoco.MjvOption()
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.distance = 0.95 if gait in POSE_MODES else 1.35
    cam.elevation = -16 if gait in POSE_MODES else -24
    cam.azimuth = 215
    look = ep.com()
    cam.lookat[:] = look

    s = H / 1080
    f_title, f_sub, f_body, f_num = font(int(54 * s), True), font(int(26 * s)), \
        font(int(24 * s)), font(int(30 * s), True)
    trail = [ep.com()[:2].copy()]
    seconds = DRIVE_SECONDS if gait == "drive" else args.seconds
    frames = int(seconds * fps)
    name = sc.GAIT_NAMES[gait]
    subtitle = f"joints driven: {AXES[gait]}"

    for i in range(frames):
        if gait == "drive":
            # follow the scripted RC inputs, exactly as /api/drive would set them
            t = i / fps
            _, th, st, label = [s for s in DRIVE_SCRIPT if s[0] <= t][-1]
            ep.direction, ep.turn = (th or 1), st
            ep.engine._drive_spin = th == 0
            subtitle = f"RC input: {label}"
        ep.advance(1.0 / fps)
        c = ep.com()
        if np.linalg.norm(c[:2] - trail[-1]) > 0.01:
            trail.append(c[:2].copy())
        # smooth follow camera, slow orbit
        look = look + (c - look) * 0.04
        cam.lookat[:] = [look[0], look[1], 0.03]
        cam.azimuth += args.orbit / fps

        main.update_scene(d, camera=cam, scene_option=opt)
        add_trail(main.scene, trail)
        img = Image.fromarray(main.render())

        pip.update_scene(d, camera="headcam")
        p = Image.fromarray(pip.render())

        draw = ImageDraw.Draw(img, "RGBA")
        # title block
        pad = int(40 * s)
        draw.rounded_rectangle([pad - 20 * s, pad - 16 * s, pad + 760 * s, pad + 190 * s],
                               radius=int(14 * s), fill=(10, 14, 13, 175))
        draw.text((pad, pad - 6 * s), name, font=f_title, fill=(255, 255, 255))
        draw.text((pad, pad + 66 * s), subtitle, font=f_sub, fill=GREEN)
        for j, line in enumerate(wrap(BLURB[gait], f_body, 740 * s, draw)[:3]):
            draw.text((pad, pad + 104 * s + j * 28 * s), line, font=f_body,
                      fill=(215, 222, 220))

        # live readout
        mt = ep.metrics()
        stats = [("time", f"{mt['duration_s']:.1f} s"),
                 ("distance", f"{mt['path_length_m'] * 100:.0f} cm"),
                 ("avg speed", f"{mt['speed_cm_s']:.1f} cm/s"),
                 ("peak torque", f"{mt['peak_torque_pct_stall']:.0f}% stall"),
                 ("power", f"{mt['mech_power_W']:.1f} W")]
        bx, by = pad - 20 * s, H - pad - 90 * s
        draw.rounded_rectangle([bx, by, bx + 960 * s, by + 96 * s], radius=int(14 * s),
                               fill=(10, 14, 13, 175))
        for k, (lab, val) in enumerate(stats):
            x = bx + 24 * s + k * 188 * s
            draw.text((x, by + 12 * s), lab, font=f_body, fill=(160, 175, 170))
            draw.text((x, by + 42 * s), val, font=f_num, fill=(255, 255, 255))

        # picture-in-picture head camera
        px, py = W - pip_w - pad, H - pip_h - pad
        draw.rounded_rectangle([px - 6, py - 40 * s, px + pip_w + 6, py + pip_h + 6],
                               radius=int(10 * s), fill=(10, 14, 13, 200))
        draw.text((px + 4, py - 34 * s), "head camera (Pi Cam 3 Wide)", font=f_body, fill=GREEN)
        img.paste(p, (px, py))

        # footer credit
        tag = "MuJoCo physics  |  robot's own gait_engine.py  |  12x ST3215 model"
        draw.text((W - pad - draw.textlength(tag, font=f_body), pad - 6 * s), tag,
                  font=f_body, fill=(240, 240, 240, 220))

        writer.append_data(np.asarray(img))
    main.close()
    pip.close()
    return ep.metrics()


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--gait", choices=GAIT_IDS + ["all"], default="all")
    ap.add_argument("--seconds", type=float, default=10.0, help="per gait")
    ap.add_argument("--4k", dest="uhd", action="store_true")
    ap.add_argument("--fps", type=int, default=60)
    ap.add_argument("--belly", choices=["plain", "wheels", "ring", "bands"], default="plain")
    ap.add_argument("--shape", choices=["box", "cylinder"], default="cylinder")
    ap.add_argument("--friction", type=float, default=None)
    ap.add_argument("--direction", type=int, choices=[1, -1], default=1)
    ap.add_argument("--turn", type=int, choices=[-1, 0, 1], default=0)
    ap.add_argument("--orbit", type=float, default=4.0, help="camera orbit, deg/s")
    args = ap.parse_args()

    W, H = (3840, 2160) if args.uhd else (1920, 1080)
    gaits = GAIT_IDS if args.gait == "all" else [args.gait]
    os.makedirs(os.path.join(HERE, "results"), exist_ok=True)
    stem = "demo_reel" if args.gait == "all" else args.gait
    out = os.path.join(HERE, "results", f"{stem}_{args.shape}_{args.belly}_{H}p.mp4")

    writer = imageio.get_writer(out, fps=args.fps, codec="libx264", quality=9,
                                pixelformat="yuv420p", macro_block_size=8)
    t0 = time.time()
    try:
        for g in gaits:
            print(f"rendering {sc.GAIT_NAMES[g]} ...", flush=True)
            mt = render_clip(writer, g, args, W, H, args.fps)
            print(f"   {mt['speed_cm_s']:.1f} cm/s, peak torque "
                  f"{mt['peak_torque_pct_stall']:.0f}% of stall")
    finally:
        writer.close()
    print(f"\nwrote {out}  ({time.time() - t0:.0f}s)")


if __name__ == "__main__":
    main()
