"""v9 distance sensor initialization and raw directional readings."""

import math

from config import MAX_SENSOR_DISTANCE_M, TIME_STEP_MS


class DistanceSensors:
    """Keep the seven infrared readings independent."""

    DEVICE_NAMES = {
        "front_left": "dsFL",
        "front_right": "dsFR",
        "left_rear": "dsLL",
        "left_front": "dsLR",
        "right_front": "dsRL",
        "right_rear": "dsRR",
        "back": "dsB",
    }

    def __init__(self, webots_robot):
        self.devices = {}
        for key, name in self.DEVICE_NAMES.items():
            device = webots_robot.getDevice(name)
            if device is None:
                raise RuntimeError("Load v9.json, missing " + name)
            device.enable(TIME_STEP_MS)
            self.devices[key] = device

    def read(self):
        # Never smooth across a turn or average away one close beam.
        result = {}
        for key, sensor in self.devices.items():
            v = sensor.getValue()
            result[key] = v if v is not None and math.isfinite(v) and 0 <= v <= MAX_SENSOR_DISTANCE_M else None
        return result
