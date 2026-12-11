"""
MuJoCo model of the VIPER snake + a drop-in simulated servo bus.

Everything physical about the simulated robot is in the BUILD dict below.
The numbers are estimates from the ST3215 datasheet and photos of the
robot -- measure your own build and change them here; nothing else needs
to be touched.

The joint layout (count, yaw/pitch order, soft limits) is NOT duplicated
here: it is read from the real config.py, so the simulation always matches
whatever the robot itself is configured for.
"""

import math
import os
import sys
import threading

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

import config  # noqa: E402  (the robot's real config)

ASSET_DIR = os.path.join(HERE, "assets")

# ---------------------------------------------------------------------------
# Physical parameters (EDIT THESE to match your build)
# ---------------------------------------------------------------------------
BUILD = {
    # distance between two consecutive servo output shafts, metres
    "joint_spacing": 0.078,
    # one servo segment: ST3215 (~55 g) + printed bracket + screws, kg
    "segment_mass": 0.085,
    # head (first servo + nose cap / camera), kg
    "head_mass": 0.095,
    # last bracket after servo 12, kg
    "tail_mass": 0.030,
    # outer collision box of a segment, metres (length, width, height)
    "segment_box": (0.058, 0.050, 0.044),
    # ST3215 @ 12 V: 30 kg.cm stall torque = 2.94 N.m
    "servo_stall_torque": 2.94,
    # ST3215 @ 12 V: 0.222 s / 60 deg no-load = ~4.7 rad/s
    "servo_max_speed": 4.7,
    # servo position-loop stiffness (N.m/rad) and damping
    "servo_kp": 25.0,
    "joint_damping": 0.35,
    # reflected rotor inertia of the 1:345 gearbox, kg.m^2
    "joint_armature": 0.004,
    # Coulomb friction of PLA on the floor (laminate / tile ~0.3-0.4)
    "friction": 0.35,
    # optional round shell (shape="cylinder"): must clear the 50x44 mm
    # bracket diagonal (~67 mm), so 68 mm OD; 50 mm long leaves room to bend
    "shell_radius": 0.034,
    "shell_length": 0.050,
    "shell_mass": 0.018,
    # passive belly wheels (belly="wheels"): one free-spinning pair per
    # segment, 22 mm rubber-tyred wheels (e.g. small RC / LEGO-size tyres
    # on an M3 axle), 6 mm wide, ~5 g each with hub
    "wheel_radius": 0.011,
    "wheel_width": 0.006,
    "wheel_mass": 0.005,
    "wheel_damping": 1e-5,        # bearing viscous drag, N.m.s/rad
    "wheel_frictionloss": 3e-4,   # bearing + rolling resistance, N.m (Crr~0.02 rubber on wood)
    "wheel_clearance": 0.008,     # how far the tyre sticks out below the body

    # wheel ring (belly="ring", shape="cylinder"): a circular axle around the
    # middle of each round shell carrying N passive wheels. Every wheel rolls
    # along the body and grips sideways, whichever way up the segment is --
    # so rolling gaits keep working, unlike wheels on the belly only.
    "ring_wheels": 8,
    "ring_wheel_radius": 0.008,   # 16 mm wheels
    "ring_wheel_width": 0.006,
    "ring_wheel_mass": 0.003,
    "ring_protrude": 0.005,       # wheels stand 5 mm proud of the shell
    # rubber friction bands at both ends of each shell, a little inside the
    # wheel radius: they touch only when a segment is tilted or lifted
    # (e.g. at the ends of a sinus-lift arch), giving grip there
    "bands": False,                # tested: no benefit, slows sidewinding
    "band_inset": 0.004,          # band surface this far inside the wheel tips
    "band_width": 0.005,
    "band_friction": 1.0,
    # belly="bands" (round shell, NO wheels): rubber rings (e.g. O-rings or
    # cut bicycle inner tube) standing this far proud of the shell
    "band_protrude": 0.0015,
    "band_count": 2,              # per segment: 2 = both ends, 3 = + middle
}

# Default = the chosen design: round segments (behave the same whichever way
# up they land), no wheels. Measured smoothest: least backslip, holds still
# after STOP, cleanest pivot. "ring" (passive wheel ring) is faster at
# crawling forward but jerkier -- see README.
DEFAULT_BELLY = "plain"
DEFAULT_SHAPE = "cylinder"

# ST3215 register units
TICKS_PER_REV = 4096.0


def _wood_texture(path, size=1024, seed=7):
    """Procedural light-oak laminate planks, so the sim floor looks like
    the floor the real robot is filmed on."""
    from PIL import Image

    rng = np.random.default_rng(seed)
    h = w = size
    y, x = np.mgrid[0:h, 0:w].astype(np.float32)
    planks = 6
    plank_w = w / planks
    img = np.zeros((h, w, 3), np.float32)
    base = np.array([204, 188, 166], np.float32)
    for p in range(planks):
        x0, x1 = int(p * plank_w), int((p + 1) * plank_w)
        xs = x[:, x0:x1]
        ys = y[:, x0:x1]
        tone = rng.uniform(-14, 14)
        f1 = rng.uniform(0.03, 0.06)
        ph = rng.uniform(0, 100)
        warp = 6 * np.sin(ys * 0.011 + ph) + 3 * np.sin(ys * 0.037 + ph * 2)
        grain = np.sin((xs + warp) * f1 * 6.283 * 0.35 + np.sin(ys * 0.004 + ph) * 3)
        fine = np.sin((xs + warp * 1.7) * 0.35 + ph) * 0.5
        shade = tone + grain * 8 + fine * 3
        # occasional knot
        if rng.random() < 0.6:
            ky, kx = rng.uniform(0, h), rng.uniform(x0 + 20, x1 - 20)
            r = np.sqrt(((xs - kx) * 1.6) ** 2 + (ys - ky) ** 2)
            shade -= 22 * np.exp(-(r / 14) ** 2) * (0.6 + 0.4 * np.sin(r * 0.9))
        img[:, x0:x1] = base + shade[..., None] * np.array([1.0, 0.92, 0.8])
        img[:, x0:x0 + 2] *= 0.72  # plank seam
    # butt joints across planks
    for p in range(planks):
        cut = int(rng.uniform(0.1, 0.9) * h)
        x0, x1 = int(p * plank_w), int((p + 1) * plank_w)
        img[cut:cut + 2, x0:x1] *= 0.72
    noise = rng.normal(0, 1.2, (h, w, 1))
    img = np.clip(img + noise, 0, 255).astype(np.uint8)
    Image.fromarray(img).save(path)


def _ensure_assets():
    os.makedirs(ASSET_DIR, exist_ok=True)
    wood = os.path.join(ASSET_DIR, "wood.png")
    if not os.path.exists(wood):
        _wood_texture(wood)
    return wood


def body_design(shape=None, belly=None):
    """Which config.BODY_DESIGN preset set matches this simulated body."""
    belly = DEFAULT_BELLY if belly is None else belly
    if belly == "ring":
        return "cylinder_ring"
    if belly == "bands":
        return "cylinder"
    shape = DEFAULT_SHAPE if shape is None else shape
    return "cylinder" if shape == "cylinder" else "box"


def joint_layout():
    axes = list(config.JOINT_AXES)
    limits = [min(config.JOINT_ANGLE_LIMIT_DEG[a], config.HARD_ANGLE_LIMIT_DEG)
              for a in axes]
    return axes, limits


def build_mjcf(belly=DEFAULT_BELLY, friction=None, floor="wood", shape=None,
               pitch_sign=1, yaw_sign=1, bands=None):
    """Return the MJCF XML string for the snake.

    belly:  "ring"   -- (default) circular axle of passive wheels around
                        each round segment + rubber friction bands
            "wheels" -- one pair of passive wheels under each segment
            "plain"  -- nothing: brackets/shell straight on the floor
    shape:  "box"      -- the current square brackets
            "cylinder" -- each segment wrapped in a round shell
    pitch_sign / yaw_sign: which way a *positive* commanded angle bends the
            joint. +1 = positive yaw bends the tail to the robot's right
            (CCW seen from above) and positive pitch lifts the tail side.
            Set -1 to reproduce a robot whose calibration is the other way.
    """
    b = BUILD
    mu = b["friction"] if friction is None else friction
    axes, limits = joint_layout()
    n = len(axes)
    L = b["joint_spacing"]
    bl, bw, bh = b["segment_box"]
    hx, hy, hz = bl / 2, bw / 2, bh / 2
    R = b["shell_radius"]
    if shape is None:
        shape = DEFAULT_SHAPE
    if belly in ("ring", "bands"):
        shape = "cylinder"             # both need a round shell
    cyl = shape == "cylinder"
    ring = belly == "ring"
    bands_only = belly == "bands"
    R_out = R + b["ring_protrude"]     # wheel tips
    R_band = R + b["band_protrude"]    # rubber band surface (bands-only body)
    bottom = R_out if ring else (R_band if bands_only else (R if cyl else hz))
    wood = _ensure_assets().replace("\\", "/")

    wheel_r = b["wheel_radius"]
    lift = b["wheel_clearance"] if belly == "wheels" else 0.0
    z0 = bottom + lift + 0.002

    def seg_visual(k, axis, is_head=False):
        """Visual geoms for the servo housed in link k (its horn is at x=-L)."""
        g = []
        cx = -L + bl * 0.5 - 0.004           # servo body sits just ahead of its horn
        if axis == "yaw":                    # output shaft vertical
            sx, sy, sz = 0.0226, 0.0124, 0.0175
        else:                                # output shaft sideways
            sx, sy, sz = 0.0226, 0.0175, 0.0124
        g.append(f'<geom class="vis" type="box" material="servo" '
                 f'pos="{cx:.4f} 0 0" size="{sx} {sy} {sz}"/>')
        # sticker / label strip on the servo
        if axis == "yaw":
            g.append(f'<geom class="vis" type="box" material="label" '
                     f'pos="{cx:.4f} 0 {sz + 0.0002:.4f}" size="0.012 0.008 0.0003"/>')
        else:
            g.append(f'<geom class="vis" type="box" material="label" '
                     f'pos="{cx:.4f} {sy + 0.0002:.4f} 0" size="0.012 0.0003 0.008"/>')
        # horn (metal disc) on the output side, at the joint
        if axis == "yaw":
            g.append(f'<geom class="vis" type="cylinder" material="horn" '
                     f'pos="{-L + 0.004:.4f} 0 {sz + 0.0015:.4f}" size="0.0105 0.0015"/>')
        else:
            g.append(f'<geom class="vis" type="cylinder" material="horn" '
                     f'pos="{-L + 0.004:.4f} {sy + 0.0015:.4f} 0" size="0.0105 0.0015" '
                     f'zaxis="0 1 0"/>')
        # white printed cradle around the servo (base plate + two cheeks)
        if axis == "yaw":
            g.append(f'<geom class="vis" type="box" material="pla" '
                     f'pos="{cx + 0.003:.4f} 0 {-sz - 0.0018:.4f}" size="{sx - 0.002:.4f} {hy - 0.002:.4f} 0.0018"/>')
            for s in (-1, 1):
                g.append(f'<geom class="vis" type="box" material="pla" '
                         f'pos="{cx + 0.012:.4f} {s * (sy + 0.0016):.4f} -0.003" '
                         f'size="0.010 0.0016 {sz - 0.002:.4f}"/>')
        else:
            g.append(f'<geom class="vis" type="box" material="pla" '
                     f'pos="{cx + 0.003:.4f} 0 {-sz - 0.0018:.4f}" size="{sx - 0.002:.4f} {sy:.4f} 0.0018"/>')
            for s in (-1, 1):
                g.append(f'<geom class="vis" type="box" material="pla" '
                         f'pos="{cx + 0.012:.4f} 0 {s * (sz + 0.0016) - 0.0:.4f}" '
                         f'size="0.010 {sy - 0.002:.4f} 0.0016"/>')
        return g

    def child_bracket(axis):
        """White U-bracket on the *child* link, gripping the parent's horn."""
        g = []
        if axis == "yaw":
            for s in (-1, 1):
                g.append(f'<geom class="vis" type="box" material="pla" '
                         f'pos="-0.004 0 {s * 0.0205:.4f}" size="0.012 0.013 0.0018"/>')
                g.append(f'<geom class="vis" type="cylinder" material="pla" '
                         f'pos="0 0 {s * 0.0205:.4f}" size="0.013 0.0018"/>')
            g.append(f'<geom class="vis" type="box" material="pla" '
                     f'pos="-0.0165 0 0" size="0.0018 0.013 0.0215"/>')
        else:
            for s in (-1, 1):
                g.append(f'<geom class="vis" type="box" material="pla" '
                         f'pos="-0.004 {s * 0.0205:.4f} 0" size="0.012 0.0018 0.013"/>')
                g.append(f'<geom class="vis" type="cylinder" material="pla" '
                         f'pos="0 {s * 0.0205:.4f} 0" size="0.013 0.0018" zaxis="0 1 0"/>')
            g.append(f'<geom class="vis" type="box" material="pla" '
                     f'pos="-0.0165 0 0" size="0.0018 0.0215 0.013"/>')
        # cable loop to the next servo (the little red/black leads in the photo)
        g.append('<geom class="vis" type="capsule" material="cable" '
                 'fromto="-0.012 0.019 0.016 -0.03 0.024 0.008" size="0.0012"/>')
        return g

    def wheels(k, cx=None):
        """Passive wheel pair under link k: free to roll forward/back, but
        the rubber tyres grip sideways -- the same directional friction a
        real snake gets from its belly scales."""
        if belly != "wheels":
            return []
        cx = -L / 2 if cx is None else cx
        wz = -bottom - lift + wheel_r           # axle height in the link frame
        wy = hy + b["wheel_width"] / 2 + 0.001  # tyres sit just outside the bracket
        ww = b["wheel_width"] / 2
        out = [
            # printed axle carrier under the segment + steel axle
            f'<geom class="vis" type="box" material="pla" pos="{cx:.4f} 0 {(wz - bottom) / 2:.4f}" '
            f'size="0.007 {hy - 0.002:.4f} {abs(wz + bottom) / 2 + 0.0015:.4f}"/>',
            f'<geom class="vis" type="cylinder" material="horn" pos="{cx:.4f} 0 {wz:.4f}" '
            f'size="0.0015 {wy + ww:.4f}" zaxis="0 1 0"/>',
        ]
        for s in (-1, 1):
            out.append(
                f'<body name="wheel{k}_{"l" if s > 0 else "r"}" pos="{cx:.4f} {s * wy:.4f} {wz:.4f}">'
                f'<joint type="hinge" axis="0 1 0" damping="{b["wheel_damping"]}" frictionloss="{b["wheel_frictionloss"]}"/>'
                f'<geom type="cylinder" size="{wheel_r} {ww:.4f}" zaxis="0 1 0" mass="{b["wheel_mass"]}" '
                f'material="rubber" friction="1.2 0.005 0.0001" condim="3"/>'
                f'<geom class="vis" type="cylinder" material="hub" size="{wheel_r * 0.62:.4f} {ww + 0.0004:.4f}" zaxis="0 1 0"/>'
                f'<geom class="vis" type="box" material="horn" size="{wheel_r * 0.55:.4f} {ww + 0.0006:.4f} 0.0012"/>'
                f'</body>')
        return out

    def wheel_ring(k, cx=None, length=None):
        """Circular axle + N passive wheels around the middle of link k's
        shell, and rubber friction bands at both shell ends.
        belly="bands": no wheels, just rubber bands standing proud of the shell."""
        cx = -L / 2 if cx is None else cx
        length = b["shell_length"] if length is None else min(length, b["shell_length"])
        if bands_only:
            out = []
            for s in (-1, 0, 1)[::2] if b["band_count"] == 2 else (-1, 0, 1):
                bx = cx + s * (length / 2 - b["band_width"] / 2)
                out.append(
                    f'<geom type="cylinder" material="band" group="2" pos="{bx:.4f} 0 0" zaxis="1 0 0" '
                    f'size="{R_band:.4f} {b["band_width"] / 2:.4f}" mass="0.003" '
                    f'friction="{b["band_friction"]} 0.005 0.0001" condim="3"/>')
            return out
        if not ring:
            return []
        N = b["ring_wheels"]
        rw = b["ring_wheel_radius"]
        ww = b["ring_wheel_width"] / 2
        Rc = R_out - rw                 # radius of the circular axle
        out = []
        # the circular axle itself: an N-gon of rods through the wheel hubs
        for i in range(N):
            a0, a1 = 2 * math.pi * i / N, 2 * math.pi * (i + 1) / N
            out.append(
                f'<geom class="vis" type="capsule" material="horn" size="0.0012" '
                f'fromto="{cx:.4f} {Rc * math.cos(a0):.4f} {Rc * math.sin(a0):.4f} '
                f'{cx:.4f} {Rc * math.cos(a1):.4f} {Rc * math.sin(a1):.4f}"/>')
        # printed collar that holds the axle on the shell
        out.append(f'<geom class="vis" type="cylinder" material="pla" pos="{cx:.4f} 0 0" '
                   f'zaxis="1 0 0" size="{R + 0.0015:.4f} {ww + 0.0025:.4f}"/>')
        for i in range(N):
            a = 2 * math.pi * (i + 0.5) / N       # offset so no wheel sits dead-bottom at rest
            ca, sa = math.cos(a), math.sin(a)
            tang = f"0 {-sa:.5f} {ca:.5f}"         # wheel axle: tangent to the ring
            out.append(
                f'<body name="rw{k}_{i}" pos="{cx:.4f} {Rc * ca:.5f} {Rc * sa:.5f}">'
                f'<joint type="hinge" axis="{tang}" damping="{b["wheel_damping"]}" frictionloss="{b["wheel_frictionloss"]}"/>'
                f'<geom type="cylinder" size="{rw} {ww:.4f}" zaxis="{tang}" '
                f'mass="{b["ring_wheel_mass"]}" material="rubber" contype="2" conaffinity="0" '
                f'friction="1.2 0.005 0.0001" condim="3"/>'
                f'<geom class="vis" type="cylinder" material="hub" size="{rw * 0.6:.4f} {ww + 0.0004:.4f}" zaxis="{tang}"/>'
                f'</body>')
        if (b["bands"] if bands is None else bands):
            rb = R_out - b["band_inset"]
            for s in (-1, 1):
                bx = cx + s * (length / 2 - b["band_width"] / 2)
                out.append(
                    f'<geom type="cylinder" material="band" group="2" pos="{bx:.4f} 0 0" zaxis="1 0 0" '
                    f'size="{rb:.4f} {b["band_width"] / 2:.4f}" mass="0.002" '
                    f'friction="{b["band_friction"]} 0.005 0.0001" condim="3"/>')
        return out

    # --- build nested body chain -------------------------------------
    body_xml = []

    def coll(mass, length=bl, cx=None):
        cx = -L / 2 if cx is None else cx
        if cyl:
            hl = min(length, b["shell_length"]) / 2
            return (f'<geom class="col" type="cylinder" pos="{cx:.4f} 0 0" zaxis="1 0 0" '
                    f'size="{R:.4f} {hl:.4f}" mass="{mass + b["shell_mass"]}"/>'
                    f'<geom class="vis" type="cylinder" material="shell" pos="{cx:.4f} 0 0" '
                    f'zaxis="1 0 0" size="{R:.4f} {hl:.4f}"/>')
        return (f'<geom class="col" type="box" pos="{cx:.4f} 0 0" '
                f'size="{length / 2:.4f} {hy:.4f} {hz:.4f}" mass="{mass}"/>')

    # head (link 0): servo 1 + nose
    body_xml.append(f'<body name="link0" pos="0 0 {z0:.4f}">')
    body_xml.append('<freejoint name="root"/>')
    body_xml.append('<site name="head" pos="0.0 0 0" size="0.004"/>')
    body_xml.append(coll(b["head_mass"]))
    body_xml.extend(seg_visual(0, axes[0], is_head=True))
    # nose cap with camera + eyes
    body_xml.append('<geom class="vis" type="box" material="servo" pos="-0.004 0 0" size="0.012 0.020 0.018"/>')
    body_xml.append('<geom class="vis" type="cylinder" material="lens" pos="0.0085 0 0.004" size="0.0055 0.0012" zaxis="1 0 0"/>')
    for s in (-1, 1):
        body_xml.append(f'<geom class="vis" type="sphere" material="eye" pos="0.008 {s * 0.012:.4f} 0.010" size="0.0028"/>')
    body_xml.append('<camera name="headcam" pos="0.012 0 0.006" xyaxes="0 -1 0 0.15 0 1" fovy="67"/>')
    body_xml.extend(wheels(0))
    body_xml.extend(wheel_ring(0))

    for k in range(1, n + 1):
        axis = axes[k - 1]
        jaxis = f"0 0 {yaw_sign}" if axis == "yaw" else f"0 {pitch_sign} 0"
        lim = math.radians(limits[k - 1])
        body_xml.append(f'<body name="link{k}" pos="{-L:.4f} 0 0">')
        body_xml.append(f'<joint name="j{k - 1}" type="hinge" axis="{jaxis}" '
                        f'range="{-lim:.5f} {lim:.5f}"/>')
        body_xml.extend(child_bracket(axis))
        if k < n:
            body_xml.append(coll(b["segment_mass"]))
            body_xml.extend(seg_visual(k, axes[k]))
        else:
            # tail: last bracket + end cap with the red LED seen in the photo
            body_xml.append(coll(b["tail_mass"], length=0.036, cx=-0.020))
            body_xml.append('<geom class="vis" type="box" material="servo" pos="-0.026 0 0" size="0.012 0.021 0.019"/>')
            body_xml.append('<geom class="vis" type="sphere" material="tailled" pos="-0.0385 0 0.006" size="0.0022"/>')
            body_xml.append('<site name="tail" pos="-0.04 0 0" size="0.004"/>')
        body_xml.extend(wheels(k, -0.020 if k == n else None))
        body_xml.extend(wheel_ring(k, -0.020 if k == n else None, 0.036 if k == n else None))

    body_xml.extend(["</body>"] * (n + 1))

    actuators = "\n".join(
        f'<position name="servo{i}" joint="j{i}" kp="{b["servo_kp"]}" '
        f'forcerange="{-b["servo_stall_torque"]} {b["servo_stall_torque"]}" '
        f'ctrlrange="{-math.radians(limits[i]):.5f} {math.radians(limits[i]):.5f}"/>'
        for i in range(n))
    sensors = "\n".join(f'<actuatorfrc actuator="servo{i}"/>' for i in range(n))

    return f"""
<mujoco model="viper_snake">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="0.001" integrator="implicitfast" cone="elliptic" impratio="10"/>
  <size memory="64M"/>

  <visual>
    <global offwidth="3840" offheight="2160" azimuth="135" elevation="-22"/>
    <quality shadowsize="8192" offsamples="8"/>
    <headlight ambient="0.26 0.26 0.27" diffuse="0.28 0.28 0.28" specular="0.05 0.05 0.05"/>
    <map znear="0.01" zfar="40" shadowclip="1.6" shadowscale="0.6" haze="0.25"/>
    <rgba haze="0.82 0.86 0.92 1"/>
  </visual>

  <default>
    <joint damping="{b['joint_damping']}" armature="{b['joint_armature']}"/>
    <geom friction="{mu} 0.005 0.0001" solref="0.004 1" solimp="0.95 0.99 0.001"/>
    <default class="vis">
      <geom contype="0" conaffinity="0" group="2" mass="0" density="0"/>
    </default>
    <default class="col">
      <geom group="3" rgba="0.2 0.6 1 0.3" condim="3"/>
    </default>
  </default>

  <asset>
    <texture name="sky" type="skybox" builtin="gradient" rgb1="0.86 0.90 0.95" rgb2="0.30 0.36 0.45" width="512" height="512"/>
    <texture name="wood" type="2d" file="{wood}"/>
    <material name="floor" texture="wood" texrepeat="0.8 0.8" texuniform="true" reflectance="0.06" shininess="0.3" specular="0.15"/>
    <texture name="grid" type="2d" builtin="checker" rgb1="0.22 0.24 0.27" rgb2="0.26 0.28 0.31" mark="edge" markrgb="0.35 0.38 0.42" width="512" height="512"/>
    <material name="lab" texture="grid" texrepeat="8 8" texuniform="true" reflectance="0.18"/>
    <material name="servo" rgba="0.06 0.06 0.065 1" specular="0.35" shininess="0.55"/>
    <material name="label" rgba="0.55 0.58 0.62 1" specular="0.2"/>
    <material name="horn" rgba="0.72 0.74 0.78 1" specular="0.9" shininess="0.9" reflectance="0.2"/>
    <material name="shell" rgba="0.95 0.95 0.93 0.42" specular="0.4" shininess="0.6"/>
    <material name="pla" rgba="0.93 0.93 0.91 1" specular="0.15" shininess="0.2"/>
    <material name="cable" rgba="0.75 0.15 0.12 1"/>
    <material name="lens" rgba="0.02 0.03 0.05 1" specular="1" shininess="1" reflectance="0.5"/>
    <material name="eye" rgba="0.30 1.0 0.66 1" emission="1.5"/>
    <material name="tailled" rgba="1 0.1 0.1 1" emission="2"/>
    <material name="rubber" rgba="0.10 0.10 0.10 1" specular="0.1" shininess="0.1"/>
    <material name="band" rgba="0.75 0.22 0.12 1" specular="0.1" shininess="0.1"/>
    <material name="hub" rgba="0.95 0.55 0.10 1" specular="0.4" shininess="0.5"/>
    <material name="trail" rgba="0.30 1.0 0.66 0.9" emission="0.6"/>
  </asset>

  <worldbody>
    <light name="sun" directional="true" pos="0 0 5" dir="0 0 -1" diffuse="0.70 0.68 0.64" specular="0.2 0.2 0.2" castshadow="true"/>
    <light name="fill" pos="0 0 3" dir="0 0 -1" diffuse="0.15 0.15 0.18" castshadow="false"/>
    <geom name="floor" type="plane" size="0 0 0.05" conaffinity="3" material="{'floor' if floor == 'wood' else 'lab'}" condim="3"/>
    <camera name="overview" mode="targetbodycom" target="link6" pos="0.9 -1.3 0.85"/>
    {''.join(body_xml)}
    <camera name="chase" mode="trackcom" pos="-0.25 -1.15 0.75" xyaxes="1 -0.2 0 0.1 0.5 0.85"/>
  </worldbody>

  <actuator>
{actuators}
  </actuator>

  <sensor>
{sensors}
  </sensor>
</mujoco>
"""


def load_model(**kw):
    import mujoco
    return mujoco.MjModel.from_xml_string(build_mjcf(**kw))


# ---------------------------------------------------------------------------
# Simulated servo bus
# ---------------------------------------------------------------------------

class SimServoBus:
    """Drop-in replacement for hardware.servo_bus.ServoBus.

    The real GaitEngine talks to this exactly as it talks to the real bus:
    it calls set_angles({joint: degrees}, speed=ticks/s, acc=...). Each
    simulated servo then moves its internal setpoint toward the goal no
    faster than the commanded speed (and never faster than the motor can),
    which is how the ST3215's onboard speed profile behaves.
    """

    def __init__(self, cfg=None, model=None):
        self.cfg = cfg or config
        n = len(self.cfg.SERVO_IDS)
        self.n = n
        self.simulate = True
        self.simulate_reason = "MuJoCo physics simulation"
        self.degraded = False
        self.lock = threading.Lock()
        self.goal = np.zeros(n)                       # rad
        self.vmax = np.full(n, BUILD["servo_max_speed"])
        self.setpoint = np.zeros(n)                   # rad, what the servo is tracking now
        self.torque = True
        self.data = None                              # set by the sim for feedback
        self.writes = 0

    # --- API used by GaitEngine / app.py -----------------------------
    def set_angles(self, angle_map, speed=None, acc=None):
        hard = math.radians(self.cfg.HARD_ANGLE_LIMIT_DEG)
        with self.lock:
            for i, deg in angle_map.items():
                self.goal[i] = max(-hard, min(hard, math.radians(deg)))
                self.vmax[i] = self._speed_to_rad_s(speed)
            self.writes += 1
        return True

    def set_angle(self, joint_index, angle_deg, speed=None, acc=None):
        return self.set_angles({joint_index: angle_deg}, speed, acc)

    def torque_all(self, enable):
        with self.lock:
            self.torque = bool(enable)
        return True

    def set_torque(self, joint_index, enable):
        return self.torque_all(enable)

    def emergency_torque_off(self):
        self.torque_all(False)

    def poll_reconnect(self):
        pass

    def read_feedback(self, joint_index):
        d = self.data
        if d is None or getattr(self, "qidx", None) is None:
            return {}
        return {
            "position_deg": round(math.degrees(d.qpos[self.qidx[joint_index]]), 1),
            "load": round(float(d.actuator_force[joint_index]), 3),
            "voltage": 12.0,
            "temperature": 30,
        }

    def link_rolls(self):
        """Roll angle (rad) of every link about its own long axis, 0 = upright
        (yaw axes vertical), +-pi = upside down. This is what a head IMU plus
        forward kinematics through the known joint angles gives the real
        robot; here it is read straight from the physics."""
        d, m = self.data, getattr(self, "model", None)
        if d is None or m is None:
            return None
        if getattr(self, "_link_ids", None) is None:
            import mujoco
            ids = []
            k = 0
            while True:
                i = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, f"link{k}")
                if i < 0:
                    break
                ids.append(i)
                k += 1
            self._link_ids = ids
        out = []
        for i in self._link_ids:
            R = d.xmat[i].reshape(3, 3)
            x, y, z = R[:, 0], R[:, 1], R[:, 2]
            u = np.array([0.0, 0.0, 1.0]) - x * x[2]     # world-up, projected off the long axis
            out.append(math.atan2(float(u @ y), float(u @ z)))
        return out

    def health(self):
        return {"simulate": True, "simulate_reason": self.simulate_reason,
                "degraded": False, "writes": self.writes}

    def close(self):
        pass

    # --- used by the physics loop -------------------------------------
    @staticmethod
    def _speed_to_rad_s(speed):
        top = BUILD["servo_max_speed"]
        if not speed:
            return top                                # 0 = "as fast as possible"
        return min(top, speed * 2 * math.pi / TICKS_PER_REV)

    def advance(self, dt, qpos_joints):
        """Move each servo's internal setpoint toward its goal. Returns
        (ctrl, torque_enabled)."""
        with self.lock:
            if not self.torque:
                # limp: setpoint follows the body so re-enabling doesn't snap
                self.setpoint[:] = qpos_joints
                return self.setpoint.copy(), False
            step = self.vmax * dt
            err = self.goal - self.setpoint
            self.setpoint += np.clip(err, -step, step)
            return self.setpoint.copy(), True


def joint_qpos_index(model, n):
    """qpos addresses of servo joints j0..j{n-1} (wheel joints interleave)."""
    import mujoco
    return np.array([model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"j{i}")]
                     for i in range(n)])


def apply_servos(model, data, bus, dt, kp=None):
    """One physics-step worth of servo behaviour: update setpoints, write
    ctrl, and go limp when torque is off."""
    kp = BUILD["servo_kp"] if kp is None else kp
    n = bus.n
    if getattr(bus, "qidx", None) is None:
        bus.qidx = joint_qpos_index(model, n)
    ctrl, on = bus.advance(dt, data.qpos[bus.qidx])
    gain = kp if on else 0.0
    if model.actuator_gainprm[0, 0] != gain:
        model.actuator_gainprm[:n, 0] = gain
        model.actuator_biasprm[:n, 1] = -gain
    data.ctrl[:n] = ctrl
