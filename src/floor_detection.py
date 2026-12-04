"""Floor-color sampling and camera activation for the v9 robot."""

from config import (HOLE_BRIGHTNESS_THRESHOLD, HOLE_DARK_PIXEL_THRESHOLD,
                    HOLE_RELATIVE_BRIGHTNESS, TIME_STEP_MS)


def classify_floor(rgb):
    """Classify Erebus floor colors using broad, calibration-friendly ranges."""
    if rgb is None:
        return "unknown"
    red, green, blue = rgb
    brightness = (red + green + blue) / 3.0

    # Identify saturated colours before the black test.  In this robot's
    # sensor, blue passage tiles can be dark overall but are still clearly
    # blue; brightness alone must not turn them into holes.
    if blue > 8 and blue > max(red, green) * 1.25:
        return "purple passage" if red > green * 1.25 else "blue passage"
    if green > 8 and green > max(red, blue) * 1.35:
        return "green passage"

    # This custom robot reads ordinary grey floor near RGB 34 and the black
    # hole rim near RGB 0-20; the starter robot uses a different scale.
    if brightness < HOLE_BRIGHTNESS_THRESHOLD:
        return "hole"

    # Relative channel ranges are used because this robot's sensor output is
    # darker than the starter robot's published calibration.
    if (red > 45 and red > green * 1.1 and red <= green * 1.4
            and green > blue * 1.35):
        return "swamp"
    if green > 45 and green > max(red, blue) * 1.55:
        return "green passage"
    if red > 45 and red >= green * 0.8 and red <= green * 1.1 and green > blue * 1.5:
        return "yellow passage"
    if red > 45 and red > green * 1.4 and green > blue * 1.5:
        return "orange passage"
    if red > 45 and red > max(green, blue) * 1.55:
        return "red passage"
    if red > 45 and green > red * 1.3 and blue > red * 1.3:
        return "contact tile"

    # Erebus documents checkpoint and normal floor as too similar to reliably
    # separate without world-specific calibration.
    return "floor"


class FloorSensor:
    """Enables both side cameras and the downward-facing color camera."""

    def __init__(self, webots_robot):
        self.robot = webots_robot
        self.floor_brightness = None
        self.cameras = {}
        for name in ("camera_left", "camera_right"):
            camera = webots_robot.getDevice(name)
            if camera is not None:
                camera.enable(TIME_STEP_MS)
                self.cameras[name] = camera

        self.colour = webots_robot.getDevice("colour_sensor")
        if self.colour is None:
            self.colour = webots_robot.getDevice("color")
        if self.colour is None:
            raise RuntimeError("Missing downward colour sensor (expected colour_sensor or color)")
        self.colour.enable(TIME_STEP_MS)

    def camera_summary(self):
        sizes = ["%s=%dx%d" % (name, camera.getWidth(), camera.getHeight())
                 for name, camera in self.cameras.items()]
        sizes.append("colour_sensor=%dx%d" % (self.colour.getWidth(), self.colour.getHeight()))
        return ", ".join(sizes)

    def read_rgb(self):
        """Return a conservative RGB sample from the downward sensor.

        The sensor is mounted near the front of the robot.  Sampling a small
        central patch instead of one pixel makes the black 1.5 cm hole rim
        visible even when it falls between pixels or is slightly noisy.
        """
        image = self.colour.getImage()
        if not image:
            return None
        width = self.colour.getWidth()
        height = self.colour.getHeight()
        if width <= 0 or height <= 0:
            return None
        try:
            x0, x1 = max(0, width // 2 - 1), min(width, width // 2 + 2)
            y0, y1 = max(0, height // 2 - 1), min(height, height // 2 + 2)
            pixels = []
            for y in range(y0, y1):
                for x in range(x0, x1):
                    pixels.append((
                        self.colour.imageGetRed(image, width, x, y),
                        self.colour.imageGetGreen(image, width, x, y),
                        self.colour.imageGetBlue(image, width, x, y),
                    ))
            if not pixels:
                return None
            # The darkest pixel is intentional: a black hole rim must never
            # be averaged away by neighbouring grey floor pixels.
            return min(pixels, key=lambda pixel: sum(pixel))
        except Exception:
            return None

    def is_hole(self, rgb):
        if rgb is None:
            return False
        red, green, blue = rgb
        # A dark but chromatic passage is not a black hole.
        if (blue > 8 and blue > max(red, green) * 1.25) or (
                green > 8 and green > max(red, blue) * 1.35):
            return False
        # Swamps are intentionally dark/brown, but their channel balance is
        # distinct from a black hole rim.  Keep this guard here as well as in
        # the caller so every hole check has the same semantics.
        if (red > 45 and red > green * 1.1 and red <= green * 1.4
                and green > blue * 1.35):
            return False
        brightness = sum(rgb) / 3.0
        if brightness >= HOLE_DARK_PIXEL_THRESHOLD:
            if self.floor_brightness is None:
                self.floor_brightness = brightness
            else:
                self.floor_brightness = 0.9 * self.floor_brightness + 0.1 * brightness
        relative_limit = (self.floor_brightness * HOLE_RELATIVE_BRIGHTNESS
                          if self.floor_brightness is not None else 0.0)
        return brightness < max(HOLE_BRIGHTNESS_THRESHOLD, relative_limit)

    def calibrate(self, rgb):
        """Set the initial floor brightness reference from the start tile."""
        if rgb is not None:
            self.floor_brightness = sum(rgb) / 3.0

    def refresh_camera_frames(self):
        """Consume the enabled frames so the Webots camera views keep updating."""
        return {name: camera.getImage() for name, camera in self.cameras.items()}
