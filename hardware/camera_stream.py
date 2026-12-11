"""
MJPEG streaming from the Pi Camera Module 3 via picamera2, following the
standard StreamingOutput pattern from picamera2's own examples
(examples/mjpeg_server.py in the Raspberry Pi picamera2 repo).

If picamera2 (or a real camera) isn't available, falls back to a generated
"NO CAMERA SIGNAL" placeholder frame so the toggle/stream UI can still be
exercised without hardware attached.
"""

import io
import threading
import time
from threading import Condition

try:
    from picamera2 import Picamera2
    from picamera2.encoders import MJPEGEncoder
    from picamera2.outputs import FileOutput
    _PICAM_OK = True
except ImportError:
    _PICAM_OK = False

try:
    from PIL import Image, ImageDraw
    _PIL_OK = True
except ImportError:
    _PIL_OK = False


class StreamingOutput(io.BufferedIOBase):
    def __init__(self):
        self.frame = None
        self.condition = Condition()

    def write(self, buf):
        with self.condition:
            self.frame = buf
            self.condition.notify_all()


class CameraStream:
    def __init__(self, resolution=(640, 480), framerate=20):
        self.resolution = resolution
        self.framerate = framerate
        self.simulate = not _PICAM_OK
        self.active = False
        self.picam2 = None
        self.output = StreamingOutput()
        self._sim_thread = None
        self._sim_stop = threading.Event()

        if not self.simulate:
            try:
                self.picam2 = Picamera2()
                video_config = self.picam2.create_video_configuration(
                    main={"size": resolution}
                )
                self.picam2.configure(video_config)
            except Exception as exc:
                print(f"[camera] init failed ({exc}) -- SIMULATE mode")
                self.simulate = True
                self.picam2 = None

    def start(self):
        if self.active:
            return
        self.active = True
        if self.simulate:
            self._sim_stop.clear()
            self._sim_thread = threading.Thread(target=self._simulate_loop, daemon=True)
            self._sim_thread.start()
            return
        try:
            self.picam2.start_recording(MJPEGEncoder(), FileOutput(self.output))
        except Exception as exc:
            print(f"[camera] start failed ({exc}) -- SIMULATE mode")
            self.simulate = True
            self._sim_stop.clear()
            self._sim_thread = threading.Thread(target=self._simulate_loop, daemon=True)
            self._sim_thread.start()

    def stop(self):
        if not self.active:
            return
        self.active = False
        if self.simulate:
            self._sim_stop.set()
            return
        try:
            self.picam2.stop_recording()
        except Exception:
            pass

    def _simulate_loop(self):
        while not self._sim_stop.is_set():
            frame = self._make_placeholder()
            with self.output.condition:
                self.output.frame = frame
                self.output.condition.notify_all()
            time.sleep(1.0 / max(1, self.framerate))

    def _make_placeholder(self):
        if not _PIL_OK:
            return b""
        w, h = self.resolution
        img = Image.new("RGB", (w, h), (6, 10, 9))
        draw = ImageDraw.Draw(img)
        for y in range(0, h, 4):
            draw.line([(0, y), (w, y)], fill=(11, 20, 17))
        draw.text((20, h // 2 - 14), "NO CAMERA SIGNAL", fill=(77, 255, 168))
        draw.text((20, h // 2 + 6), "simulate mode  " + time.strftime("%H:%M:%S"),
                   fill=(90, 130, 115))
        buf = io.BytesIO()
        img.save(buf, format="JPEG", quality=70)
        return buf.getvalue()

    def generate(self):
        """MJPEG multipart generator for the Flask response."""
        while self.active:
            with self.output.condition:
                got_frame = self.output.condition.wait(timeout=2.0)
                frame = self.output.frame
            if got_frame and frame:
                yield (b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + frame + b"\r\n")
            else:
                time.sleep(0.05)
