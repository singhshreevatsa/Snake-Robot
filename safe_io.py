"""
Crash-safe persistence and non-flooding logging.

Both halves of this file exist because of one specific failure: the Pi
loses power without warning -- a servo stall sags the rail, a connector
bounces, back-EMF from twelve motors decelerating at once dips the 5V
regulator -- and whatever the SD card happened to be writing at that
instant is what comes back corrupted.

`atomic_write_*` makes a file update all-or-nothing. Write a temp file in
the *same directory* as the target, fsync it so the bytes are really on
the card, then rename it over the target. Rename within one directory is
atomic on ext4, so after a power cut a reader sees either the complete old
file or the complete new one. It never sees a half-written or zero-length
one, which is the state that turns "my script got corrupted" into a
morning of re-typing.

`setup_logging` installs a rate limiter. A failing servo bus inside a
30 Hz control loop can emit tens of thousands of identical lines a minute;
each one is an SD-card write via journald. That both wears the card and
widens the window in which a power cut lands mid-write, so a fault that
should be harmless becomes the thing that eats the filesystem.
"""

import json
import logging
import os
import sys
import tempfile
import threading
import time

__all__ = [
    "atomic_write_bytes", "atomic_write_text", "write_json", "read_json",
    "setup_logging", "RateLimitFilter",
]


# ---------------------------------------------------------------------------
# atomic writes
# ---------------------------------------------------------------------------

def _fsync_dir(path):
    """Force the directory entry itself to disk.

    fsync on the file only guarantees the file's *contents*. The rename
    that makes those contents visible under the real name lives in the
    directory, and on ext4 with the default data=ordered that entry can
    still be sitting in the page cache. Without this, a power cut can
    leave the file missing entirely even though we fsync'd it.
    """
    if not hasattr(os, "O_DIRECTORY"):
        return  # Windows/dev machines -- nothing to do, and no way to do it
    fd = None
    try:
        fd = os.open(path, os.O_DIRECTORY | os.O_RDONLY)
        os.fsync(fd)
    except OSError:
        pass
    finally:
        if fd is not None:
            try:
                os.close(fd)
            except OSError:
                pass


def atomic_write_bytes(path, data):
    """Replace `path` with `data`, or leave it completely untouched."""
    path = os.path.abspath(path)
    directory = os.path.dirname(path) or "."
    tmp = None
    try:
        fd, tmp = tempfile.mkstemp(
            dir=directory, prefix="." + os.path.basename(path) + ".", suffix=".tmp"
        )
        with os.fdopen(fd, "wb") as fh:
            fh.write(data)
            fh.flush()
            os.fsync(fh.fileno())
        os.replace(tmp, path)
        tmp = None
        _fsync_dir(directory)
    finally:
        if tmp is not None and os.path.exists(tmp):
            try:
                os.unlink(tmp)
            except OSError:
                pass


def atomic_write_text(path, text, encoding="utf-8"):
    atomic_write_bytes(path, text.encode(encoding))


def write_json(path, obj):
    atomic_write_text(path, json.dumps(obj, indent=2, sort_keys=True) + "\n")


def read_json(path, default=None):
    """Read JSON written by write_json, tolerating a card that ate it.

    A truncated or garbage file is treated as "no file": the caller falls
    back to its defaults instead of the process refusing to start. A robot
    that boots with default parameters is recoverable; one that won't boot
    at all needs a keyboard and a monitor.
    """
    try:
        with open(path, "r", encoding="utf-8") as fh:
            return json.load(fh)
    except FileNotFoundError:
        return default
    except (OSError, ValueError) as exc:
        logging.getLogger("safe_io").warning(
            "%s is unreadable (%s) -- falling back to defaults", path, exc
        )
        return default


# ---------------------------------------------------------------------------
# logging
# ---------------------------------------------------------------------------

class RateLimitFilter(logging.Filter):
    """Collapse a repeating log call site down to a trickle.

    Keyed on the *call site*, not the formatted message, because the storm
    we care about is one line inside a loop firing every tick with a
    slightly different servo id. After `burst` records from a site, at most
    one per `window` seconds gets through, and that one carries a count of
    what was dropped so nothing is silently lost.
    """

    def __init__(self, burst=3, window=15.0):
        super().__init__()
        self.burst = burst
        self.window = window
        self._lock = threading.Lock()
        self._seen = {}   # key -> [count_in_window, window_started_at, suppressed]

    def filter(self, record):
        # Opt out with logger.info(..., extra={"norate": True}) for lines
        # that are emitted a bounded number of times per process and are
        # worth having in full -- startup banners, shutdown steps. Note
        # that ERROR level is deliberately *not* exempt: a loop screaming
        # errors is exactly the storm this exists to stop.
        if getattr(record, "norate", False):
            return True
        key = (record.name, record.levelno, record.pathname, record.lineno)
        now = time.monotonic()
        with self._lock:
            state = self._seen.get(key)
            if state is None or now - state[1] >= self.window:
                suppressed = state[2] if state else 0
                self._seen[key] = [1, now, 0]
                if suppressed:
                    record.msg = "%s  [+%d suppressed in the last %.0fs]" % (
                        record.msg, suppressed, self.window
                    )
                return True
            if state[0] < self.burst:
                state[0] += 1
                return True
            state[2] += 1
            return False


def setup_logging(level="INFO", rate_limit=True, burst=3, window=15.0):
    """Configure root logging for the whole app.

    Everything goes to stdout: under systemd that is journald, and the
    unit file points journald at a volatile (RAM) store so ordinary robot
    chatter never touches the SD card at all. See HARDENING.md.
    """
    root = logging.getLogger()
    for handler in list(root.handlers):
        root.removeHandler(handler)

    handler = logging.StreamHandler(sys.stdout)
    handler.setFormatter(logging.Formatter(
        fmt="%(asctime)s %(levelname)-7s [%(name)s] %(message)s",
        datefmt="%H:%M:%S",
    ))
    if rate_limit:
        handler.addFilter(RateLimitFilter(burst=burst, window=window))
    root.addHandler(handler)
    root.setLevel(getattr(logging, str(level).upper(), logging.INFO))

    # Werkzeug logs a line per request; at a 200 ms UI poll that is 5
    # lines/second of pure noise forever. Only its problems are interesting.
    logging.getLogger("werkzeug").setLevel(logging.ERROR)
    return root
