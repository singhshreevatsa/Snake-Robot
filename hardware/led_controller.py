"""
Lighting: one dimmable "flashlight" LED, and a two-pixel addressable
WS2812 strip used as the snake's eyes.

Both fall back to a harmless simulate mode (state is tracked in memory and
printed) if their library isn't installed or the hardware can't be
claimed -- so the web UI keeps working even when tested off-robot.
"""

try:
    from gpiozero import PWMLED
    _GPIOZERO_OK = True
except ImportError:
    _GPIOZERO_OK = False

try:
    from rpi_ws281x import PixelStrip, Color
    _WS_OK = True
except ImportError:
    _WS_OK = False


class FlashlightLED:
    def __init__(self, pin):
        self.simulate = not _GPIOZERO_OK
        self.is_on = False
        self.brightness = 0.0
        self.led = None
        if not self.simulate:
            try:
                self.led = PWMLED(pin)
            except Exception as exc:
                print(f"[led] flashlight init failed ({exc}) -- SIMULATE mode")
                self.simulate = True

    def set(self, on, brightness_pct=100):
        self.is_on = bool(on)
        self.brightness = max(0, min(100, brightness_pct)) / 100.0
        if self.simulate:
            return
        self.led.value = self.brightness if self.is_on else 0

    def status(self):
        return {"on": self.is_on, "brightness": round(self.brightness * 100)}


class EyeLEDs:
    def __init__(self, pin, count, default_color, default_brightness_pct):
        self.simulate = not _WS_OK
        self.count = count
        self.color = tuple(default_color)
        self.is_on = False
        self.brightness_pct = default_brightness_pct
        self.strip = None
        if not self.simulate:
            try:
                init_brightness = int(default_brightness_pct * 255 / 100)
                self.strip = PixelStrip(count, pin, 800000, 10, False, init_brightness, 0)
                self.strip.begin()
            except Exception as exc:
                print(f"[led] eye strip init failed ({exc}) -- SIMULATE mode "
                      f"(rpi_ws281x usually needs to run as root)")
                self.simulate = True

    def set_on(self, on):
        self.is_on = bool(on)
        self._apply()

    def set_color(self, r, g, b):
        self.color = (int(r), int(g), int(b))
        self._apply()

    def set_brightness(self, pct):
        self.brightness_pct = max(0, min(100, pct))
        if not self.simulate:
            self.strip.setBrightness(int(self.brightness_pct * 255 / 100))
        self._apply()

    def _apply(self):
        if self.simulate:
            return
        r, g, b = self.color if self.is_on else (0, 0, 0)
        for i in range(self.count):
            self.strip.setPixelColor(i, Color(r, g, b))
        self.strip.show()

    def status(self):
        r, g, b = self.color
        return {
            "on": self.is_on,
            "color": "#{:02x}{:02x}{:02x}".format(r, g, b),
            "brightness": self.brightness_pct,
        }
