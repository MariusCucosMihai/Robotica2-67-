"""v9 distance sensor initialization, filtering, and directional readings."""

import math

from config import MAX_SENSOR_DISTANCE_M, TIME_STEP_MS


class DistanceSensors:
    """Reads the seven v9 distance sensors and combines paired directions."""

    DEVICE_NAMES = {
        "front_left": "dsFL",
        "front_right": "dsFR",
        "left_rear": "dsLL",
        "left_front": "dsLR",
        "right_front": "dsRL",
        "right_rear": "dsRR",
        "back": "dsB",
    }
    STOCK_DEVICE_NAMES = {
        "front_left": "ps7",
        "front_right": "ps0",
        "left_rear": "ps5",
        "left_front": "ps6",
        "right_front": "ps1",
        "right_rear": "ps2",
        "back_left": "ps4",
        "back_right": "ps3",
    }

    def __init__(self, webots_robot):
        self.devices = {}
        self.filtered = {}
        v9_devices = {key: webots_robot.getDevice(name)
                      for key, name in self.DEVICE_NAMES.items()}
        if all(sensor is not None for sensor in v9_devices.values()):
            self.layout = "v9"
            devices = v9_devices
        else:
            stock_devices = {key: webots_robot.getDevice(name)
                             for key, name in self.STOCK_DEVICE_NAMES.items()}
            if not all(sensor is not None for sensor in stock_devices.values()):
                raise RuntimeError("Neither the v9 ds* sensors nor Erebus ps0-ps7 sensors are available")
            self.layout = "stock_e-puck"
            devices = {key: stock_devices[key] for key in self.DEVICE_NAMES if key != "back"}
            devices["back_left"] = stock_devices["back_left"]
            devices["back_right"] = stock_devices["back_right"]
        for key, sensor in devices.items():
            sensor.enable(TIME_STEP_MS)
            self.devices[key] = sensor
            self.filtered[key] = None

    def read(self):
        """Return filtered raw readings and conservative cardinal readings."""
        raw = {}
        for key, sensor in self.devices.items():
            value = sensor.getValue()
            # A zero-distance return is a real, urgent obstacle/contact
            # reading. Treating every value below 12 mm as missing erased
            # exactly the closest readings needed to stop before half-walls.
            if value is None or not math.isfinite(value) or value < 0.0:
                self.filtered[key] = None
                raw[key] = None
                continue
            value = min(float(value), MAX_SENSOR_DISTANCE_M)
            previous = self.filtered[key]
            self.filtered[key] = value if previous is None else 0.55 * value + 0.45 * previous
            raw[key] = self.filtered[key]

        # A direction counts as open only when both sensors on that side have
        # valid, clear readings. One close return is enough to report a wall;
        # a missing sensor value stays unknown instead of becoming "open".
        # Front sensors are parallel and laterally offset. Using min() made a
        # wall edge close to one side look like a wall directly ahead (for
        # example 0.067 m on one sensor and 0.338 m on the other). Average the
        # pair so a real frontal obstacle must be seen by both sensors.
        raw["front"] = self._front_distance(raw["front_left"], raw["front_right"])
        raw["left"] = self._combine(raw["left_front"], raw["left_rear"])
        raw["right"] = self._combine(raw["right_front"], raw["right_rear"])
        if self.layout == "stock_e-puck":
            raw["back"] = self._combine(raw["back_left"], raw["back_right"])
        return raw

    @staticmethod
    def _combine(first, second):
        if first is None or second is None:
            valid = first if second is None else second
            return valid if valid is not None and valid <= 0.12 else None
        return min(first, second)

    @staticmethod
    def _front_distance(first, second):
        if first is None or second is None:
            valid = first if second is None else second
            return valid if valid is not None and valid <= 0.12 else None
        return (first + second) / 2.0

