"""
Live, interactive simulation of the VIPER snake -- driven by the robot's
real web UI.

    python run_sim.py                  # opens 3D viewer + the VIPER web UI
    python run_sim.py --belly wheels   # passive belly wheels
    python run_sim.py --lan            # also reachable from a phone on the same WiFi
    python run_sim.py --gait sidewind  # no UI, just start that gait

This runs the robot's actual app.py (Flask server, GaitEngine thread,
deadman, E-STOP, every safety interlock) unchanged. The only thing swapped
out is the servo bus: instead of a UART to twelve ST3215s, it is twelve
simulated servos in a MuJoCo physics model. Press buttons in the web UI
exactly as you would on the robot and the 3D snake moves; the camera panel
in the UI shows the simulated head camera.

3D viewer: left-drag rotate, right-drag pan, scroll zoom, double-click a
body to select it, Ctrl+right-drag to push the robot. Tab / Shift+Tab hide
the side panels.
"""

import argparse
import io
import logging
import math
import os
import sys
import threading
import time
import webbrowser

import mujoco
import mujoco.viewer
import numpy as np

import snake_model as sm
from snake_model import ROOT, config

log = logging.getLogger("sim")


def add_trail(scene, pts, z=0.002, width=0.005):
    scene.ngeom = 0
    for a, b in zip(pts[:-1], pts[1:]):
        if scene.ngeom >= scene.maxgeom:
            break
        g = scene.geoms[scene.ngeom]
        mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3),
                            np.eye(3).flatten(), np.array([0.30, 1.0, 0.66, 0.8], np.float32))
        mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, width,
                             np.array([a[0], a[1], z]), np.array([b[0], b[1], z]))
        scene.ngeom += 1


def add_sim_ui(viper):
    """Sim-only additions to the robot's web app (robot files untouched):

    * POST /api/drive {throttle, steer} -- RC-style hold-to-drive input
    * /sim-ui/<file>                    -- sim/ui/ static files
    * injects sim/ui/sim.js into the control page: hold-to-drive keys and
      pad, and a keep-alive that browsers don't throttle (see sim.js)
    """
    from flask import jsonify, request, send_from_directory

    ui_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "ui")
    flask_app = viper.app

    @flask_app.route("/api/drive", methods=["POST"])
    def sim_drive():
        data = request.get_json(force=True, silent=True) or {}
        try:
            viper.gait.drive_cmd(int(data.get("throttle", 0)), int(data.get("steer", 0)))
        except (TypeError, ValueError):
            return jsonify({"error": "throttle/steer must be -1, 0 or 1"}), 400
        return jsonify(viper.gait.get_status())

    @flask_app.route("/sim-ui/<path:name>")
    def sim_ui(name):
        return send_from_directory(ui_dir, name, max_age=0)

    @flask_app.after_request
    def inject(resp):
        if request.endpoint == "index" and resp.mimetype == "text/html":
            html = resp.get_data(as_text=True)
            tag = '<script src="/sim-ui/sim.js"></script>\n</body>'
            resp.set_data(html.replace("</body>", tag, 1))
        return resp


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--belly", choices=["plain", "wheels", "ring", "bands"], default="plain")
    ap.add_argument("--shape", choices=["box", "cylinder"], default="cylinder")
    ap.add_argument("--friction", type=float, default=None)
    ap.add_argument("--floor", choices=["wood", "lab"], default="wood")
    ap.add_argument("--gait", default=None,
                    help="skip the web UI and just run this gait (e.g. sidewind)")
    ap.add_argument("--port", type=int, default=config.FLASK_PORT)
    ap.add_argument("--lan", action="store_true",
                    help="listen on all interfaces so a phone can drive it")
    ap.add_argument("--no-browser", action="store_true")
    ap.add_argument("--no-imu", action="store_true",
                    help="turn off roll compensation (robot without an IMU)")
    ap.add_argument("--selftest", type=float, default=0,
                    help="run headless for N seconds and exit (for checking setup)")
    args = ap.parse_args()

    model = sm.load_model(belly=args.belly, shape=args.shape, friction=args.friction, floor=args.floor)
    data = mujoco.MjData(model)
    bus = sm.SimServoBus(config)
    bus.data = data
    bus.model = model

    config.BODY_DESIGN = sm.body_design(args.shape, args.belly)   # matching gait presets
    if args.gait:
        config.COMMAND_TIMEOUT_S = 0   # no browser attached, so no deadman

    # Swap the real servo bus for the simulated one, then load the real app.
    import hardware.servo_bus as servo_bus_mod
    servo_bus_mod.ServoBus = lambda cfg: bus
    import sim_engine
    sim_engine.install()               # sim-only modes: drive, head raise, curl, dance
    sim_engine.ROLL_COMP = not args.no_imu
    os.chdir(ROOT)                     # app.py's templates/static are relative
    import app as viper                # starts the robot's own GaitEngine thread
    add_sim_ui(viper)

    gait = viper.gait
    if args.gait:
        gait.select_gait(args.gait)
        threading.Timer(1.5, lambda: gait.move(1)).start()
    else:
        from werkzeug.serving import make_server
        host = "0.0.0.0" if args.lan else "127.0.0.1"
        server = make_server(host, args.port, viper.app, threaded=True)
        threading.Thread(target=server.serve_forever, daemon=True, name="http").start()
        url = f"http://127.0.0.1:{args.port}/"
        print(f"\n  VIPER web UI (simulated robot):  {url}")
        if args.lan:
            import socket
            try:
                ip = socket.gethostbyname(socket.gethostname())
                print(f"  from a phone on the same WiFi:   http://{ip}:{args.port}/")
            except OSError:
                pass
        print()
        if not args.no_browser and not args.selftest:
            threading.Timer(1.0, lambda: webbrowser.open(url)).start()

    # --- head camera -> the UI's camera panel -------------------------
    cam_lock = threading.Lock()
    latest_jpeg = {"frame": None}
    original_placeholder = viper.camera._make_placeholder

    def sim_frame():
        with cam_lock:
            f = latest_jpeg["frame"]
        return f if f else original_placeholder()

    viper.camera._make_placeholder = sim_frame
    cw, ch = config.CAMERA_RESOLUTION
    head_renderer = None

    def render_headcam():
        nonlocal head_renderer
        from PIL import Image
        if head_renderer is None:
            head_renderer = mujoco.Renderer(model, ch, cw)
        head_renderer.update_scene(data, camera="headcam")
        buf = io.BytesIO()
        Image.fromarray(head_renderer.render()).save(buf, format="JPEG", quality=80)
        with cam_lock:
            latest_jpeg["frame"] = buf.getvalue()

    eye_mat = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_MATERIAL, "eye")

    def body_roll():
        r = bus.link_rolls() or [0.0]
        return math.degrees(math.atan2(sum(math.sin(x) for x in r), sum(math.cos(x) for x in r)))

    def sync_eyes():
        st = viper.eyes.status()
        c = st.get("color", "#4dffa8").lstrip("#")
        rgb = [int(c[i:i + 2], 16) / 255 for i in (0, 2, 4)]
        on = st.get("on", True)
        model.mat_rgba[eye_mat, :3] = rgb if on else [0.05, 0.05, 0.05]
        model.mat_emission[eye_mat] = 1.5 if on else 0.0

    # --- physics loop --------------------------------------------------
    dt = model.opt.timestep
    trail, last_trail = [], None

    def physics_until(t_target):
        nonlocal last_trail
        steps = 0
        while data.time < t_target and steps < 100:
            sm.apply_servos(model, data, bus, dt)
            mujoco.mj_step(model, data)
            steps += 1
        c = data.subtree_com[1][:2].copy()
        if last_trail is None or np.linalg.norm(c - last_trail) > 0.01:
            trail.append(c)
            last_trail = c
            if len(trail) > 1500:
                del trail[0]

    if args.selftest:
        import urllib.request
        t0 = time.time()
        if not args.gait:
            def post(path, body):
                req = urllib.request.Request(f"http://127.0.0.1:{args.port}{path}",
                                             data=body.encode(), method="POST",
                                             headers={"Content-Type": "application/json"})
                return urllib.request.urlopen(req, timeout=2).read()
            time.sleep(0.5)
            page = urllib.request.urlopen(f"http://127.0.0.1:{args.port}/", timeout=2).read().decode()
            js = urllib.request.urlopen(f"http://127.0.0.1:{args.port}/sim-ui/sim.js", timeout=2).read()
            print(f"selftest: page has sim.js: {'/sim-ui/sim.js' in page}, sim.js {len(js)} bytes, "
                  f"drive in gait list: {'data-gait=\"drive\"' in page}")
            post("/api/gait", '{"gait": "drive"}')
            post("/api/drive", '{"throttle": 1, "steer": 0}')       # hold forward
            post("/api/camera/start", "{}")
        start = data.subtree_com[1].copy()
        sim0, wall0 = data.time, time.time()
        while time.time() - t0 < args.selftest:
            if not args.gait:
                urllib.request.urlopen(f"http://127.0.0.1:{args.port}/api/status", timeout=2).read()
            physics_until(sim0 + time.time() - wall0)
            render_headcam()
            time.sleep(0.01)
        moved = np.linalg.norm(data.subtree_com[1][:2] - start[:2])
        print(f"selftest: sim t={data.time:.1f}s, moved {moved * 100:.1f} cm, "
              f"gait={gait.get_status()['mode']}/{gait.gait}, "
              f"headcam jpeg {len(latest_jpeg['frame'] or b'')} bytes, "
              f"servo writes {bus.writes}")
        sys.stdout.flush(); os._exit(0)

    with mujoco.viewer.launch_passive(model, data) as viewer:
        with viewer.lock():
            viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
            viewer.cam.trackbodyid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "link6")
            viewer.cam.distance = 1.4
            viewer.cam.elevation = -25
            viewer.cam.azimuth = 215
        sim0, wall0 = data.time, time.time()
        last_cam = last_hud = 0.0
        while viewer.is_running():
            now = time.time()
            with viewer.lock():
                physics_until(sim0 + (now - wall0))
                if data.time < sim0 + (now - wall0) - 0.25:
                    # fell behind (window dragged, etc.) -- don't try to catch up
                    sim0, wall0 = data.time, now
                add_trail(viewer.user_scn, trail)
                if now - last_hud > 0.1:
                    last_hud = now
                    sync_eyes()
                    s = gait.get_status()
                    c = data.subtree_com[1]
                    state = s["mode"].upper()
                    if s.get("link_lost"):
                        state += "  (deadman: browser link lost)"
                    turn = {-1: "left", 0: "straight", 1: "right"}[s["turn"]]
                    viewer.set_texts([
                        (mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                         "VIPER sim\nstate\ngait\ndirection\nfreq / amp",
                         f"real gait_engine.py + MuJoCo\n{state}\n{s['gait']}\n"
                         f"{'forward' if s['direction'] > 0 else 'reverse'}, {turn}\n"
                         f"{s['params']['freq_hz']:.2f} Hz / {s['params']['amplitude_yaw']:.0f} deg"),
                        (mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_BOTTOMLEFT,
                         "sim time\nCoM\nbody roll (IMU)",
                         f"{data.time:.1f} s\n({c[0]:+.2f}, {c[1]:+.2f}) m\n{body_roll():+.0f} deg"),
                    ])
            if viper.camera.active and now - last_cam > 1 / 15:
                last_cam = now
                render_headcam()
            viewer.sync()
            time.sleep(max(0.0, 1 / 60 - (time.time() - now)))

    sys.stdout.flush(); os._exit(0)  # skip app teardown threads; nothing real to release


if __name__ == "__main__":
    main()
