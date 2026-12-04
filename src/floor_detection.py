"""Floor-color sampling and camera activation for the v9 robot."""

from config import HOLE_BRIGHTNESS_THRESHOLD, TIME_STEP_MS


def classify_floor(rgb):
    """Classify Erebus floor colors using broad, calibration-friendly ranges."""
    if rgb is None:
        return "unknown"
    red, green, blue = rgb
    brightness = (red + green + blue) / 3.0

    # This custom robot reads ordinary grey floor near RGB 34 and the black
    # hole rim near RGB 0-20; the starter robot uses a different scale.
    if brightness < HOLE_BRIGHTNESS_THRESHOLD:
        return "hole"

    # Relative channel ranges are used because this robot's sensor output is
    # darker than the starter robot's published calibration.
    if (red > 45 and red > green * 1.1 and red <= green * 1.4
            and green > blue * 1.35):
        return "swamp"
    if blue > 45 and blue > max(red, green) * 1.45:
        return "purple passage" if red > green * 1.25 else "blue passage"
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
        image = self.colour.getImage()
        if not image:
            return None
        width = self.colour.getWidth()
        height = self.colour.getHeight()
        if width <= 0 or height <= 0:
            return None
        x, y = width // 2, height // 2
        try:
            return (
                self.colour.imageGetRed(image, width, x, y),
                self.colour.imageGetGreen(image, width, x, y),
                self.colour.imageGetBlue(image, width, x, y),
            )
        except Exception:
            return None

    def refresh_camera_frames(self):
        """Consume the enabled frames so the Webots camera views keep updating."""
        return {name: camera.getImage() for name, camera in self.cameras.items()}
