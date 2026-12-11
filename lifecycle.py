"""
Process lifecycle: signals, ordered shutdown, and the systemd watchdog.

`atexit` is not enough, and that gap is the reason this file exists.
Python's default SIGTERM handling terminates the interpreter *without*
running atexit callbacks. SIGTERM is exactly what `systemctl stop`,
`systemctl restart`, `reboot` and `shutdown` send. So on every ordinary
shutdown of the Pi, the old code left torque enabled on twelve servos and
the serial port open, and the servos kept holding their pose -- drawing
current -- right through the OS's own unmount. That current draw during
shutdown is a good way to brown out mid-unmount, which is a good way to
corrupt the card.

The model here is two-stage:

1. **Panic handlers** run inside the signal handler itself, immediately.
   They must be short, must not block, and must not care about the state
   of the rest of the program: their whole job is to make the hardware
   safe (cut torque) in the first few milliseconds. There is no ordering
   guarantee about what else is running when they fire.

2. **Orderly handlers** run afterwards on the main thread: stop the
   control loop, stop the camera, close the port, flush anything worth
   persisting.

The orderly stage gets a hard deadline. If a handler wedges -- a serial
read that never returns, a thread that will not join -- a timer fires and
the process exits anyway. That matters: if we hang, systemd waits out
TimeoutStopSec and then sends SIGKILL, and SIGKILL arrives with no chance
to do anything at all. Better to spend our own budget and exit cleanly
under our own control.
"""

import logging
import os
import signal
import socket
import sys
import threading
import time

log = logging.getLogger("lifecycle")

_STOP_SIGNALS = ("SIGTERM", "SIGINT", "SIGHUP")


def sd_notify(state):
    """Send a systemd notification. No-op if not running under systemd.

    Deliberately dependency-free (no python-systemd): it is a single
    datagram to the socket systemd hands us in the environment, and one
    less package to install is one less thing to break on a reflash.
    """
    addr = os.environ.get("NOTIFY_SOCKET")
    if not addr or not hasattr(socket, "AF_UNIX"):
        return False
    if addr.startswith("@"):          # abstract namespace
        addr = "\0" + addr[1:]
    try:
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        try:
            sock.connect(addr)
            sock.sendall(state.encode("utf-8"))
        finally:
            sock.close()
        return True
    except OSError:
        return False


class Lifecycle:
    def __init__(self, grace_s=5.0):
        self.grace_s = grace_s
        self._panic = []      # [(name, fn)] -- run in the signal handler
        self._orderly = []    # [(name, fn)] -- run on the main thread
        self._stop = threading.Event()
        self._done = threading.Event()
        self._lock = threading.Lock()
        self._shutting_down = False
        self.reason = None
        self._wd_thread = None
        self._wd_stop = threading.Event()

    # -- registration ---------------------------------------------------

    def register_panic(self, name, fn):
        """Runs first, in the signal handler. Keep it under ~50 ms."""
        self._panic.append((name, fn))

    def register(self, name, fn):
        """Runs on the main thread during orderly shutdown, in order."""
        self._orderly.append((name, fn))

    def register_first(self, name, fn):
        """Like register(), but runs before everything already registered.

        Used for the web server: stop accepting commands before tearing
        down the hardware those commands drive, so a request that arrives
        during shutdown can't re-enable torque on a bus we just closed.
        """
        self._orderly.insert(0, (name, fn))

    # -- signals --------------------------------------------------------

    def install_signal_handlers(self):
        for signame in _STOP_SIGNALS:
            sig = getattr(signal, signame, None)
            if sig is None:
                continue          # SIGHUP doesn't exist on Windows
            try:
                signal.signal(sig, self._on_signal)
            except (ValueError, OSError):
                # Not the main thread, or the platform refuses -- the
                # atexit backstop below still applies.
                pass

    def _on_signal(self, signum, _frame):
        try:
            name = signal.Signals(signum).name
        except ValueError:
            name = str(signum)

        if self._stop.is_set():
            # Second signal while we were already shutting down: the
            # operator (or systemd) is insisting. Safe the hardware once
            # more and leave without waiting for anything.
            self._run_panic("second %s" % name)
            sys.stderr.write("\n[lifecycle] %s again -- exiting immediately\n" % name)
            sys.stderr.flush()
            os._exit(1)

        sd_notify("STOPPING=1")
        self._run_panic(name)
        self.request_shutdown("signal %s" % name)

    def _run_panic(self, reason):
        for name, fn in self._panic:
            try:
                fn()
            except Exception as exc:                      # noqa: BLE001
                sys.stderr.write(
                    "[lifecycle] panic handler %s failed during %s: %r\n"
                    % (name, reason, exc)
                )

    # -- shutdown -------------------------------------------------------

    def request_shutdown(self, reason="requested"):
        """Ask the main loop to shut down. Safe from any thread or handler."""
        with self._lock:
            if self.reason is None:
                self.reason = reason
        self._stop.set()

    def wait(self):
        """Block the main thread until something asks us to stop."""
        while not self._stop.is_set():
            # A plain Event.wait() with no timeout cannot be interrupted
            # by a signal on some Python builds; a bounded wait always can.
            self._stop.wait(0.5)
        return self.reason

    def shutdown(self):
        """Run the orderly handlers once, under a hard deadline."""
        with self._lock:
            if self._shutting_down:
                self._done.wait(self.grace_s + 1.0)
                return
            self._shutting_down = True

        self._wd_stop.set()
        log.info("shutting down (%s)", self.reason or "no reason given")

        deadline = threading.Timer(self.grace_s, self._hard_exit)
        deadline.daemon = True
        deadline.start()
        try:
            for name, fn in self._orderly:
                started = time.monotonic()
                try:
                    fn()
                except Exception:                          # noqa: BLE001
                    log.exception("shutdown step %r failed -- continuing", name)
                else:
                    # norate: there are only a handful of these per
                    # process and each one is the record of a step that
                    # did or didn't happen before power went away.
                    log.info("shutdown step %r done in %.0f ms", name,
                             (time.monotonic() - started) * 1000,
                             extra={"norate": True})
        finally:
            deadline.cancel()
            self._done.set()
        log.info("shutdown complete")

    def _hard_exit(self):
        sys.stderr.write(
            "[lifecycle] orderly shutdown exceeded %.1fs -- forcing exit\n"
            % self.grace_s
        )
        sys.stderr.flush()
        try:
            self._run_panic("hard exit")
        finally:
            os._exit(1)

    # -- systemd watchdog ------------------------------------------------

    def start_watchdog(self, is_healthy):
        """Pet systemd's watchdog, but only while `is_healthy()` is true.

        This is what converts a *wedged* control loop into a restart. A
        hung serial read or a deadlocked thread leaves the web server
        answering and the process alive, so systemd would happily leave it
        running forever with a snake stuck mid-stride. Withholding the pet
        makes systemd kill and restart us instead.
        """
        usec = os.environ.get("WATCHDOG_USEC")
        if not usec:
            return False
        try:
            interval = int(usec) / 1e6
        except ValueError:
            return False
        # systemd wants a pet at least twice per interval; leave margin.
        period = max(1.0, interval / 3.0)

        def _pet():
            while not self._wd_stop.wait(period):
                try:
                    healthy = bool(is_healthy())
                except Exception:                          # noqa: BLE001
                    healthy = False
                if healthy:
                    sd_notify("WATCHDOG=1")
                else:
                    log.error("unhealthy -- withholding watchdog ping "
                              "(systemd will restart us in ~%.0fs)", interval)

        self._wd_thread = threading.Thread(target=_pet, name="sd-watchdog",
                                           daemon=True)
        self._wd_thread.start()
        log.info("systemd watchdog active: interval %.1fs, petting every %.1fs",
                 interval, period)
        return True

    def notify_ready(self):
        if sd_notify("READY=1"):
            log.info("notified systemd READY=1")
