"""Lightweight 360-degree LiDAR scan processing for local obstacle avoidance."""

import math

from config import TIME_STEP_MS


class LidarScanner:
    """Read the Erebus layer-0 scan and diagnose all vertical layers.

    Erebus layer ranges start at the robot front and increase clockwise. The
    scanner is optional so the same controller bundle still runs on robots
    without a LiDAR.
    """

    MIN_VALID_RANGE_M = 0.035
    MAX_VALID_RANGE_M = 1.0

    def __init__(self, webots_robot):
        self.device = webots_robot.getDevice("lidar")
        self.resolution = 0
        self.layers = 0
        self.last_scan = None
        self.last_layer_counts = []
        self.last_layer_cardinals = []
        if self.device is None:
            return
        self.device.enable(TIME_STEP_MS)
        self.resolution = int(self.device.getHorizontalResolution())
        self.layers = int(self.device.getNumberOfLayers())

    @property
    def enabled(self):
        return self.device is not None and self.resolution > 0 and self.layers > 0

    def read(self):
        """Return layer 0 in Erebus' documented front-clockwise convention.

        The higher layers are retained as diagnostics, but are not mixed into
        the 2-D navigation scan because they can see floor/ceiling geometry.
        Erebus specifies getLayerRangeImage(0): index 0 front, clockwise.
        """
        if not self.enabled:
            self.last_scan = None
            self.last_layer_counts = []
            self.last_layer_cardinals = []
            return None
        layer_counts = []
        layer_cardinals = []
        layer_zero = [None] * self.resolution
        cardinal_indices = (0, self.resolution // 4,
                            self.resolution // 2, 3 * self.resolution // 4)
        for layer in range(self.layers):
            try:
                values = self.device.getLayerRangeImage(layer)
            except Exception:
                layer_counts.append(self._empty_layer_counts(error=1))
                layer_cardinals.append([None] * 4)
                continue
            if values is None:
                layer_counts.append(self._empty_layer_counts(error=0))
                layer_cardinals.append([None] * 4)
                continue
            finite_count = 0
            usable_count = 0
            too_near_count = 0
            too_far_count = 0
            no_return_count = 0
            invalid_count = 0
            clean = [None] * self.resolution
            for index in range(min(self.resolution, len(values))):
                value = values[index]
                if value is None:
                    invalid_count += 1
                    continue
                try:
                    value = float(value)
                except (TypeError, ValueError):
                    invalid_count += 1
                    continue
                if math.isinf(value):
                    no_return_count += 1
                    continue
                if math.isnan(value):
                    invalid_count += 1
                    continue
                finite_count += 1
                if 0.0 <= value < self.MIN_VALID_RANGE_M:
                    too_near_count += 1
                    continue
                if value > self.MAX_VALID_RANGE_M:
                    too_far_count += 1
                    continue
                clean[index] = value
                usable_count += 1
            layer_counts.append({"finite": finite_count,
                                 "usable": usable_count,
                                 "too_near": too_near_count,
                                 "too_far": too_far_count,
                                 "no_return": no_return_count,
                                 "invalid": invalid_count,
                                 "samples": min(self.resolution, len(values)),
                                 "read_error": 0})
            layer_cardinals.append([
                (float(values[index]) if index < len(values)
                 and values[index] is not None else None)
                for index in cardinal_indices])
            if layer == 0:
                layer_zero = clean
        self.last_scan = layer_zero
        self.last_layer_counts = layer_counts
        self.last_layer_cardinals = layer_cardinals
        return layer_zero

    def diagnostic_summary(self):
        """Compact range/count summary for startup and sensor debugging."""
        if not self.last_layer_counts:
            return "unavailable"

        def distance_text(value):
            return "inf" if value is None else "%.3f" % value

        counts = "/".join(
            "%d:%d/%d usable/finite,%d inf,%d near,%d far,%d invalid,%d err" % (
                layer, item["usable"], item["finite"], item["no_return"],
                item["too_near"], item["too_far"], item["invalid"],
                item["read_error"])
            for layer, item in enumerate(self.last_layer_counts))
        cardinals = self.last_layer_cardinals[0]
        names = ("F", "R", "B", "L")
        compass = "/".join("%s=%s" % (name, distance_text(value))
                           for name, value in zip(names, cardinals))
        return "layers [id:usable/finite,inf,near,far,invalid,error]=%s; L0 F/R/B/L %s" % (
            counts, compass)

    @staticmethod
    def _empty_layer_counts(error):
        return {"finite": 0, "usable": 0, "too_near": 0, "too_far": 0,
                "no_return": 0, "invalid": 0, "samples": 0,
                "read_error": error}

    @staticmethod
    def has_usable_returns(scan):
        return scan is not None and any(value is not None for value in scan)

    def sector_clearance(self, scan, side, near=0.025, far=0.20,
                         half_angle_degrees=30):
        """Conservative clearance in a forward-left or forward-right sector."""
        if scan is None or not self.resolution:
            return None
        center = (7 * self.resolution // 8 if side == "left"
                  else self.resolution // 8)
        values = []
        half_angle = self._angle_bins(half_angle_degrees)
        for offset in range(-half_angle, half_angle + 1):
            value = scan[(center + offset) % self.resolution]
            if value is not None and near <= value <= far:
                values.append(value)
        # A low percentile catches a nearby wall while ignoring isolated
        # returns. Empty sectors are known clear to the configured range.
        if not values:
            return far
        values.sort()
        return values[max(0, (len(values) - 1) // 4)]

    def forward_blocker(self, scan, max_forward, half_width=0.045):
        """Nearest scan return intersecting the robot's forward swept path."""
        if scan is None or max_forward <= 0.0:
            return None
        nearest = None
        for index, distance in enumerate(scan):
            if distance is None:
                continue
            # Positive angular indices turn clockwise (towards robot-right).
            angle = 2.0 * math.pi * index / self.resolution
            forward = distance * math.cos(angle)
            lateral = -distance * math.sin(angle)  # positive is robot-left
            if 0.015 < forward <= max_forward and abs(lateral) <= half_width:
                if nearest is None or forward < nearest:
                    nearest = forward
        return nearest

    def _angle_bins(self, degrees):
        return int(round(degrees * self.resolution / 360.0))
