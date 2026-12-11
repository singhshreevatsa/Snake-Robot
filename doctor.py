#!/usr/bin/env python3
"""
VIPER-OS post-reflash checkup.

Run this on the Pi when the app comes up in SIMULATE mode and you want to
know *which* of the several possible reasons it was, instead of reading
one warning line and guessing:

    cd ~/snakecc && python3 doctor.py

It walks the same path ServoBus takes at startup, in order, and stops
being useful only where the real thing would also have stopped. Every
failure prints the exact command that fixes it.

Deliberately depends on nothing but the standard library up front -- a
tool for diagnosing missing packages must not itself need any. Optional
imports happen inside the checks that need them.
"""

import glob
import importlib
import importlib.util
import os
import subprocess
import sys

OK = "  ok   "
BAD = " FAIL  "
WARN = " warn  "

_failures = []
_warnings = []


def _say(tag, what, detail=""):
    line = "[%s] %s" % (tag, what)
    if detail:
        line += "\n         " + detail.replace("\n", "\n         ")
    print(line)


def ok(what, detail=""):
    _say(OK, what, detail)


def bad(what, fix):
    _say(BAD, what, "fix: " + fix)
    _failures.append(what)


def warn(what, detail=""):
    _say(WARN, what, detail)
    _warnings.append(what)


def section(title):
    print("\n=== %s %s" % (title, "=" * max(0, 62 - len(title))))


def _run(cmd):
    """Run a command, return (rc, output). Never raises."""
    try:
        p = subprocess.run(cmd, stdout=subprocess.PIPE,
                           stderr=subprocess.STDOUT, timeout=10)
        return p.returncode, p.stdout.decode("utf-8", "replace").strip()
    except Exception as exc:                                # noqa: BLE001
        return 1, str(exc)


# ---------------------------------------------------------------------------
# 1. Python packages
# ---------------------------------------------------------------------------

def check_packages():
    section("python packages")

    # pyserial first: it is the one the SDK imports at module scope, so a
    # missing pyserial presents as "no SDK" and sends you the wrong way.
    try:
        import serial                                       # noqa: F401
        ok("pyserial %s" % getattr(serial, "__version__", "?"))
    except ImportError as exc:
        bad("pyserial missing (%s)" % exc,
            "pip install pyserial --break-system-packages\n"
            "     or: sudo apt install -y python3-serial\n"
            "     THIS IS THE USUAL CAUSE OF SIMULATE MODE. The ST3215 SDK\n"
            "     does `import serial` at the top of port_handler.py, so\n"
            "     without it the entire SDK fails to import.")

    try:
        import flask                                        # noqa: F401
        ok("Flask %s" % getattr(flask, "__version__", "?"))
    except ImportError:
        bad("Flask missing",
            "pip install Flask --break-system-packages")

    try:
        import PIL                                          # noqa: F401
        ok("Pillow %s" % getattr(PIL, "__version__", "?"))
    except ImportError:
        bad("Pillow missing (camera placeholder frames need it)",
            "pip install Pillow --break-system-packages")

    # Optional: their absence degrades one subsystem, not the robot.
    for mod, what, fix in (
        ("gpiozero", "flashlight LED",
         "pip install gpiozero --break-system-packages"),
        ("rpi_ws281x", "eye LED strip",
         "pip install rpi_ws281x --break-system-packages  (and run as root)"),
        ("picamera2", "camera",
         "sudo apt install -y python3-picamera2 --no-install-recommends\n"
         "     apt only -- it is NOT a pip package"),
    ):
        try:
            importlib.import_module(mod)
            ok("%s (%s)" % (mod, what))
        except ImportError:
            warn("%s missing -- %s runs in simulate, servos unaffected"
                 % (mod, what), "fix: " + fix)


def check_sdk():
    section("ST3215 servo SDK")
    found = None
    for name in ("scservo_sdk", "STservo_sdk"):
        try:
            mod = importlib.import_module(name)
            found = name
            ok("%s imported" % name,
               "from: %s" % getattr(mod, "__file__", "?"))
            for attr in ("PortHandler", "sms_sts"):
                if getattr(mod, attr, None) is None:
                    bad("%s has no %s -- wrong/partial SDK build" % (name, attr),
                        "reinstall the Waveshare ST3215 SDK, or use the copy\n"
                        "     bundled in this repo (snakecc/scservo_sdk/)")
            break
        except ImportError as exc:
            warn("%s not importable: %s" % (name, exc))

    if found is None:
        bad("no servo SDK importable -- this alone forces SIMULATE mode",
            "if the error above says \"No module named 'serial'\", the SDK is\n"
            "     present and you only need pyserial (see above).\n"
            "     Otherwise run from the snakecc/ directory so the bundled\n"
            "     scservo_sdk/ package is on sys.path.")
    return found


# ---------------------------------------------------------------------------
# 2. The UART itself
# ---------------------------------------------------------------------------

def check_uart(port="/dev/serial0"):
    section("serial port %s" % port)

    if not os.path.exists(port):
        bad("%s does not exist -- UART not enabled" % port,
            "sudo raspi-config -> Interface Options -> Serial Port\n"
            "         login shell over serial: No\n"
            "         serial port hardware:    Yes\n"
            "     echo 'dtoverlay=disable-bt' | sudo tee -a /boot/firmware/config.txt\n"
            "     sudo systemctl disable hciuart\n"
            "     sudo reboot\n"
            "     A freshly flashed card never has this -- it is reset by the\n"
            "     reflash even though your code is unchanged.")
        print("\n     serial devices that DO exist: %s"
              % (", ".join(sorted(glob.glob("/dev/tty[AS]*")
                                  + glob.glob("/dev/serial*"))) or "none"))
        return False

    target = os.path.realpath(port)
    if target.endswith("ttyAMA0"):
        ok("%s -> %s (PL011, fixed clock -- correct for 1 Mbps)" % (port, target))
    elif target.endswith("ttyS0"):
        warn("%s -> %s (mini UART)" % (port, target),
             "The mini UART's baud rate is derived from the VPU core clock and\n"
             "     drifts as the CPU scales -- it corrupts a 1 Mbps servo bus\n"
             "     under load. The bus will open and then throw errors.\n"
             "     fix: add dtoverlay=disable-bt to /boot/firmware/config.txt,\n"
             "          sudo systemctl disable hciuart, reboot.")
    else:
        warn("%s -> %s (unexpected target)" % (port, target))

    # os.access() answers for whoever is running THIS process. Under sudo
    # that is root, and root can open anything -- so this check passes
    # unconditionally and tells you nothing about whether app.py can open
    # the port when you start it without sudo. That blind spot is exactly
    # how doctor comes up all-green while the app sits in SIMULATE, so
    # when we are root we check the real user's groups instead.
    euid = getattr(os, "geteuid", lambda: -1)()
    if euid == 0:
        real_user = os.environ.get("SUDO_USER")
        if real_user:
            rc, out = _run(["id", "-nG", real_user])
            groups = out.split() if rc == 0 else []
            if "dialout" in groups:
                ok("user %s is in dialout -- can open %s without sudo"
                   % (real_user, port))
            else:
                bad("user %s is NOT in dialout (groups: %s)"
                    % (real_user, " ".join(groups) or "?"),
                    "root can open %s, which is why this tool passes, but\n"
                    "     `python3 app.py` as %s CANNOT -- it fails at _open()\n"
                    "     and falls back to SIMULATE.\n"
                    "       sudo usermod -aG dialout %s\n"
                    "     then FULLY log out and back in (`groups` must list\n"
                    "     dialout -- a new shell over the old session is not\n"
                    "     enough), or start the app with sudo."
                    % (port, real_user, real_user))
        else:
            warn("running as root directly -- cannot tell whether your normal "
                 "user may open %s" % port,
                 "check by hand:  id -nG <your-user> | grep dialout")
    elif os.access(port, os.R_OK | os.W_OK):
        ok("read/write permission on %s as this user" % port)
    else:
        bad("no permission to open %s" % port,
            "sudo usermod -aG dialout $USER   then log out and back in\n"
            "     (a fresh card's user is not in dialout; `groups` must list it)")

    return True


def check_console_conflict():
    section("serial login console (steals the port)")

    rc, out = _run(["systemctl", "is-active",
                    "serial-getty@ttyAMA0.service",
                    "serial-getty@ttyS0.service"])
    if "active" in out.split():
        bad("a serial-getty is running on the servo UART",
            "sudo systemctl disable --now serial-getty@ttyAMA0.service "
            "serial-getty@ttyS0.service")
    else:
        ok("no serial-getty holding the UART")

    for cmdline in ("/boot/firmware/cmdline.txt", "/boot/cmdline.txt"):
        if not os.path.exists(cmdline):
            continue
        try:
            with open(cmdline) as fh:
                text = fh.read()
        except OSError as exc:
            warn("could not read %s (%s)" % (cmdline, exc))
            continue
        if "console=serial0" in text or "console=ttyAMA0" in text:
            bad("%s still puts a kernel console on the servo UART" % cmdline,
                "remove the console=serial0,115200 token from %s and reboot\n"
                "     (leave console=tty1 alone)" % cmdline)
        else:
            ok("%s has no serial console" % cmdline)
        break


def check_boot_config():
    section("boot config")
    for path in ("/boot/firmware/config.txt", "/boot/config.txt"):
        if not os.path.exists(path):
            continue
        try:
            with open(path) as fh:
                lines = [ln.strip() for ln in fh
                         if ln.strip() and not ln.strip().startswith("#")]
        except OSError as exc:
            warn("could not read %s (%s)" % (path, exc))
            return
        if any(ln.startswith("enable_uart=1") for ln in lines):
            ok("enable_uart=1 in %s" % path)
        else:
            warn("no enable_uart=1 in %s" % path,
                 "fix: echo 'enable_uart=1' | sudo tee -a %s" % path)
        if any("disable-bt" in ln for ln in lines):
            ok("dtoverlay=disable-bt in %s" % path)
        else:
            bad("no dtoverlay=disable-bt in %s -- /dev/serial0 will be the "
                "drifting mini UART" % path,
                "echo 'dtoverlay=disable-bt' | sudo tee -a %s\n"
                "     sudo systemctl disable hciuart && sudo reboot" % path)
        return
    warn("no config.txt found -- not a Pi, or an unusual layout")


# ---------------------------------------------------------------------------
# 3. End to end: open the bus and talk to the servos
# ---------------------------------------------------------------------------

def check_servos():
    section("live servo ping")
    try:
        import config
        from hardware.servo_bus import ServoBus
    except ImportError as exc:
        bad("cannot import the app itself (%s)" % exc,
            "run this from inside the snakecc/ directory: cd ~/snakecc && "
            "python3 doctor.py")
        return

    bus = ServoBus(config)
    if bus.simulate:
        bad("ServoBus came up in SIMULATE mode",
            "the reason is one of the failures above -- fix those, rerun")
        return
    ok("ServoBus opened %s @ %d" % (config.SERVO_PORT, config.SERVO_BAUDRATE))

    # read_feedback takes a *joint index* and maps it through SERVO_IDS.
    # Position is its mandatory field, so "no error key" == the servo
    # actually answered.
    alive, dead = [], []
    for joint, sid in enumerate(config.SERVO_IDS):
        try:
            fb = bus.read_feedback(joint)
        except Exception as exc:                            # noqa: BLE001
            fb = {"error": repr(exc)}
        if fb.get("error"):
            dead.append(sid)
        else:
            alive.append((sid, fb))

    if alive:
        ok("%d/%d servos answered" % (len(alive), len(config.SERVO_IDS)))
        for sid, fb in alive:
            print("         id %-3d pos %7s deg   %4s V   %3s C"
                  % (sid, fb.get("position_deg", "?"),
                     fb.get("voltage", "?"), fb.get("temperature", "?")))
    if dead:
        bad("no reply from servo IDs: %s"
            % ", ".join(str(s) for s in dead),
            "port is open, so this is wiring or power, not software:\n"
            "     - TX/RX crossed (Pi TX->board RX, Pi RX->board TX)?\n"
            "     - grounds tied together?\n"
            "     - servo power rail actually up (they do not run off the Pi)?\n"
            "     - IDs really renumbered 1-12? check SERVO_IDS in config.py")

    try:
        bus.emergency_torque_off()
    except Exception:                                       # noqa: BLE001
        pass


# ---------------------------------------------------------------------------

def check_identity():
    """Who and what is running -- the check that makes the others trustworthy.

    A package installed as the `pi` user lands in ~/.local and is invisible
    to root, and the systemd unit runs as root. So this tool can report
    "pyserial ok" while the service it is supposed to be diagnosing fails
    to import it. Unless you know which interpreter and which user the
    numbers below belong to, every other check here is unfalsifiable.
    """
    section("who is running this")
    print("[%s] interpreter: %s" % (OK, sys.executable))
    print("[%s] version:     %s" % (OK, sys.version.split()[0]))
    print("[%s] cwd:         %s" % (OK, os.getcwd()))

    euid = getattr(os, "geteuid", lambda: -1)()
    user = os.environ.get("SUDO_USER") or os.environ.get("USER") or "?"
    if euid == 0:
        ok("running as root%s"
           % (" (via sudo, real user %s)" % user if os.environ.get("SUDO_USER")
              else ""))
    elif euid > 0:
        warn("running as %s (uid %d), NOT root" % (user, euid),
             "The systemd unit runs as root and app.py is documented as\n"
             "     `sudo python3 app.py`. Packages you installed as %s live in\n"
             "     ~/.local and root CANNOT see them -- so this run can report\n"
             "     everything green while the real service still fails.\n"
             "     Re-run the way you actually start the robot:\n"
             "       sudo python3 doctor.py\n"
             "     and compare. If they disagree, that disagreement IS the bug."
             % user)

    # Which copy of the code is on sys.path? Two trees exist in this
    # project (snakecc/ and the older snake_robot/) and the shipped
    # systemd unit points at the older one.
    try:
        spec = importlib.util.find_spec("hardware.servo_bus")
        origin = spec.origin if spec else None
    except Exception:                                       # noqa: BLE001
        origin = None
    if origin:
        ok("servo_bus that would be imported: %s" % origin)
        if "snake_robot" in origin.replace("\\", "/"):
            bad("that is the OLD snake_robot/ tree, not snakecc/",
                "you are running a different copy of the code than the one\n"
                "     you have been editing. cd into snakecc/ and start it from\n"
                "     there, and fix WorkingDirectory/ExecStart in\n"
                "     viper-os.service to point at snakecc.")
    else:
        warn("cannot resolve hardware.servo_bus from here",
             "run this from inside the snakecc/ directory")

    return euid


def check_root_can_import():
    """Verify the packages exist for the user that actually runs the app."""
    section("packages as seen by root (the user systemd runs as)")

    if getattr(os, "geteuid", lambda: -1)() == 0:
        ok("already root -- the package results above are root's own")
        return

    rc, out = _run(["sudo", "-n", "/usr/bin/python3", "-c",
                    "import serial, sys; "
                    "print('OK', serial.__version__, sys.executable)"])
    if rc != 0 and ("password" in out.lower() or "sudo:" in out.lower()):
        warn("could not test root's imports without a password prompt",
             "run this by hand:\n"
             "       sudo /usr/bin/python3 -c 'import serial; print(serial.__version__)'\n"
             "     If that fails but the check above passed, you installed\n"
             "     pyserial for your user only. Fix with:\n"
             "       sudo pip3 install pyserial --break-system-packages\n"
             "     or: sudo apt install -y python3-serial")
    elif rc != 0:
        why = out.splitlines()[-1][:120] if out.strip() else "no output"
        bad("root's /usr/bin/python3 CANNOT import pyserial (%s)" % why,
            "This is the bug: you installed pyserial for your user, but the\n"
            "     service runs as root and root does not read ~/.local.\n"
            "       sudo apt install -y python3-serial\n"
            "     or: sudo pip3 install pyserial --break-system-packages")
    else:
        ok("root can import pyserial (%s)" % out)


def main():
    print("VIPER-OS doctor -- why is it in simulate mode?")

    check_identity()
    check_packages()
    check_root_can_import()
    sdk = check_sdk()

    on_pi = os.path.exists("/boot/firmware/config.txt") or \
        os.path.exists("/boot/config.txt")
    if on_pi:
        port_exists = check_uart()
        check_console_conflict()
        check_boot_config()
    else:
        section("serial port")
        warn("not running on a Pi -- skipping UART, console and boot checks")
        port_exists = False

    if sdk and port_exists and not _failures:
        check_servos()
    else:
        section("live servo ping")
        warn("skipped -- fix the failures above first")

    section("summary")
    if _failures:
        print("%d blocking problem(s):" % len(_failures))
        for f in _failures:
            print("  - %s" % f)
    else:
        print("no blocking problems found.")
    if _warnings:
        print("%d warning(s) (app will run, some subsystem degraded):"
              % len(_warnings))
        for w in _warnings:
            print("  - %s" % w)
    return 1 if _failures else 0


if __name__ == "__main__":
    sys.exit(main())
