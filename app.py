"""
VIPER-OS -- web control server for the snake robot.

Run with:
    sudo python3 app.py
(sudo is needed for the WS2812 eye LEDs / DMA access; everything else works
fine without it, and the whole app runs in SIMULATE mode with no sudo and
no hardware attached at all, for UI development.)


SHUTDOWN, AND WHY IT IS NOT `atexit`
------------------------------------
This file used to register `_shutdown` with atexit and stop there. That
covers exactly one case -- the interpreter deciding to exit on its own --
and misses the case that actually happens: SIGTERM.

`systemctl stop`, `systemctl restart`, `reboot` and `shutdown` all send
SIGTERM, and Python's default SIGTERM handling terminates the process
*without running atexit callbacks*. So every ordinary shutdown of this Pi
left twelve servos with torque still enabled, still drawing current,
right through the OS's own filesystem unmount -- which is a good way to
sag the rail at the worst possible moment and come back to a corrupted
card.

Now: signals are caught, the hardware is safed inside the handler itself
(a raw broadcast torque-off, microseconds), and only then does the
orderly teardown run -- under a deadline, so a wedged serial read cannot
hold the process open until systemd loses patience and SIGKILLs us.
"""

import logging
import threading

from flask import Flask, Response, jsonify, render_template, request
from werkzeug.serving import make_server

import config
import safe_io
from hardware.camera_stream import CameraStream
from hardware.gait_engine import GAIT_IDS, GAIT_INFO, GaitEngine
from hardware.led_controller import EyeLEDs, FlashlightLED
from hardware.servo_bus import ServoBus
from lifecycle import Lifecycle

safe_io.setup_logging(
    level=config.LOG_LEVEL,
    rate_limit=config.LOG_RATE_LIMIT,
    burst=config.LOG_BURST,
    window=config.LOG_WINDOW_S,
)
log = logging.getLogger("app")

app = Flask(__name__)

bus = ServoBus(config)
gait = GaitEngine(config, bus)
# start() enables torque and eases every joint to its calibrated mean
# position before anything else can happen -- see GaitEngine.start().
gait.start()

flashlight = FlashlightLED(config.FLASHLIGHT_GPIO)
eyes = EyeLEDs(
    config.EYE_LED_GPIO,
    config.EYE_LED_COUNT,
    config.EYE_LED_DEFAULT_COLOR,
    config.EYE_LED_DEFAULT_BRIGHTNESS,
)

camera = CameraStream(config.CAMERA_RESOLUTION, config.CAMERA_FRAMERATE)

life = Lifecycle(grace_s=config.SHUTDOWN_GRACE_S)

# Panic: runs inside the signal handler, before anything else, and must
# stay short. Torque off is the only thing that matters in the first
# milliseconds -- everything below can be done at leisure or not at all.
life.register_panic("servo torque off", gait.panic_stop)

# Orderly: runs on the main thread afterwards, in this order. The gait
# loop stops first so that nothing else is writing to the half-duplex bus
# while the rest of the teardown talks to it.
life.register("gait engine", gait.shutdown)
life.register("camera", camera.stop)
life.register("flashlight", lambda: flashlight.set(False))
life.register("eye LEDs", lambda: eyes.set_on(False))
life.register("servo bus", bus.close)


@app.before_request
def _feed_deadman():
    """Every request from a client is a sign of life.

    The UI polls /api/status every 200 ms, so this keeps the deadman fed
    for as long as a browser is actually attached -- and stops feeding it
    the moment one isn't, whether that's a dropped WiFi link, a locked
    phone or a closed tab. /video_feed is excluded on purpose: it's a
    single long-lived streaming response, so it would keep the deadman
    fed forever off one request made before the operator walked away.
    """
    if request.endpoint != "video_feed":
        gait.note_contact()


# ---------------------------------------------------------------------------
# pages
# ---------------------------------------------------------------------------

@app.route("/")
def index():
    return render_template(
        "index.html",
        joint_axes=config.JOINT_AXES,
        joint_count=len(config.SERVO_IDS),
        limits=config.JOINT_ANGLE_LIMIT_DEG,
        gaits=GAIT_INFO,
    )


# ---------------------------------------------------------------------------
# camera
# ---------------------------------------------------------------------------

@app.route("/video_feed")
def video_feed():
    if not camera.active:
        return Response(status=409)
    return Response(
        camera.generate(),
        mimetype="multipart/x-mixed-replace; boundary=frame",
    )


@app.route("/api/camera/start", methods=["POST"])
def camera_start():
    camera.start()
    return jsonify({"active": camera.active, "simulate": camera.simulate})


@app.route("/api/camera/stop", methods=["POST"])
def camera_stop():
    camera.stop()
    return jsonify({"active": camera.active})


# ---------------------------------------------------------------------------
# locomotion
# ---------------------------------------------------------------------------

class BadBody(Exception):
    """Raised for a request body that isn't a JSON object."""


@app.errorhandler(BadBody)
def _bad_body(_exc):
    return jsonify({"error": "request body must be a JSON object"}), 400


def _body():
    """Parse a JSON body, refusing malformed input instead of guessing.

    The old code called get_json(force=True) with no guard, so a truncated
    or garbled body raised inside the route and came back as a 500 -- and
    a 500 on /api/move told the operator nothing about whether the robot
    had accepted the command. A body we cannot parse is not a command, so
    it gets a 400 and the robot's state is left exactly as it was.
    """
    if not request.data:
        return {}
    data = request.get_json(force=True, silent=True)
    if not isinstance(data, dict):
        raise BadBody()
    return data


@app.route("/api/gait", methods=["POST"])
def select_gait():
    """Pick the gait pattern. Applies immediately, mid-stride if it's moving."""
    name = _body().get("gait")
    if name not in GAIT_IDS:
        return jsonify({"error": f"unknown gait {name!r}"}), 400
    gait.select_gait(name)
    return jsonify(gait.get_status())


@app.route("/api/move", methods=["POST"])
def move():
    action = _body().get("direction", "stop")
    if action == "forward":
        gait.move(1)
    elif action == "backward":
        gait.move(-1)
    elif action == "stop":
        gait.move(0)
    else:
        return jsonify({"error": f"unknown direction {action!r}"}), 400
    return jsonify(gait.get_status())


@app.route("/api/turn", methods=["POST"])
def turn():
    """Latch a steering command. `engage` (sent by the left/right buttons)
    also starts the gait if the robot is idle, so steering from a standstill
    actually moves it instead of arming a bias nothing reads."""
    data = _body()
    gait.set_turn(data.get("turn", 0), engage=bool(data.get("engage", False)))
    return jsonify(gait.get_status())


@app.route("/api/params", methods=["POST"])
def params():
    data = _body()
    allowed = {"amplitude_yaw", "amplitude_pitch", "phase_lag", "freq_hz",
               "turn_bias", "wave_offset"}
    gait.set_params(**{k: v for k, v in data.items() if k in allowed})
    return jsonify(gait.get_status())


@app.route("/api/look", methods=["POST"])
def look():
    """Camera steering. `active` switches it, `x`/`y` (-1..1) aim the head.
    Ignored while a gait is running or torque is latched off; the returned
    status says whether it took."""
    data = _body()
    active = data.get("active")
    if active is not None and not isinstance(active, bool):
        return jsonify({"error": "active must be true or false"}), 400
    gait.set_look(active, data.get("x"), data.get("y"))
    return jsonify(gait.get_status())


@app.route("/api/home", methods=["POST"])
def home():
    gait.home()
    return jsonify(gait.get_status())


@app.route("/api/estop", methods=["POST"])
def estop():
    gait.estop()
    return jsonify(gait.get_status())


@app.route("/api/resume", methods=["POST"])
def resume():
    gait.resume()
    return jsonify(gait.get_status())


@app.route("/api/status")
def status():
    s = gait.get_status()
    s["camera"] = {"active": camera.active, "simulate": camera.simulate}
    s["flashlight"] = flashlight.status()
    s["eyes"] = eyes.status()
    return jsonify(s)


@app.route("/api/health")
def health():
    """Liveness detail: loop timing, bus error counters, torque state.

    Separate from /api/status because this is the diagnostic view -- it's
    what to curl when the robot is behaving strangely and you want to know
    whether the control loop is keeping up and whether the servo bus is
    actually being answered.
    """
    return jsonify(gait.health())


# ---------------------------------------------------------------------------
# lighting
# ---------------------------------------------------------------------------

@app.route("/api/leds/flashlight", methods=["POST"])
def led_flashlight():
    data = _body()
    flashlight.set(data.get("on", False), data.get("brightness", 100))
    return jsonify(flashlight.status())


@app.route("/api/leds/eyes", methods=["POST"])
def led_eyes():
    data = _body()
    if "on" in data:
        eyes.set_on(data["on"])
    if "color" in data:
        try:
            hex_color = str(data["color"]).lstrip("#")
            r, g, b = (int(hex_color[i:i + 2], 16) for i in (0, 2, 4))
        except (ValueError, IndexError):
            return jsonify({"error": "color must be #rrggbb"}), 400
        eyes.set_color(r, g, b)
    if "brightness" in data:
        eyes.set_brightness(data["brightness"])
    return jsonify(eyes.status())


# ---------------------------------------------------------------------------
# server lifecycle
# ---------------------------------------------------------------------------

def main():
    life.install_signal_handlers()

    # make_server instead of app.run(): it hands back a server object we
    # can shut down cleanly from the signal path. app.run() gives us no
    # handle at all, so the only way out of it is to kill the process --
    # which is precisely the behaviour we're trying to get rid of.
    server = make_server(config.FLASK_HOST, config.FLASK_PORT, app,
                         threaded=True)
    life.register_first("web server", server.shutdown)

    thread = threading.Thread(target=server.serve_forever, name="http",
                              daemon=True)
    thread.start()
    log.info("VIPER-OS listening on http://%s:%d (servo bus: %s)",
             config.FLASK_HOST, config.FLASK_PORT,
             "SIMULATE" if bus.simulate else config.SERVO_PORT)
    if bus.simulate:
        # ServoBus._announce() already printed the full banner and reason at
        # construction; repeat only the one-liner here so it is also the
        # last thing on screen after Flask's own startup chatter.
        log.warning("SIMULATE MODE -- nothing will move. reason: %s",
                    bus.simulate_reason or "unknown")

    life.notify_ready()
    life.start_watchdog(lambda: gait.health()["healthy"])

    try:
        life.wait()
    except KeyboardInterrupt:
        # Only reachable if the signal handler didn't take it; harmless
        # either way, and shutdown() below is idempotent.
        life.request_shutdown("KeyboardInterrupt")
    finally:
        life.shutdown()


if __name__ == "__main__":
    main()
