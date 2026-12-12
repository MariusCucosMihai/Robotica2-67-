"""Lightweight 360-degree LiDAR scan processing for local obstacle avoidance."""

import math

from config import TIME_STEP_MS


class LidarScanner:
    """Read all LiDAR layers and expose obstacle distances in robot coordinates.

    Erebus layer ranges start at the robot front and increase clockwise. The
    scanner is optional so the same controller bundle still runs on robots
    without a LiDAR.
    """

    MIN_VALID_RANGE_M = 0.035
    MAX_VALID_RANGE_M = 0.98

    def __init__(self, webots_robot):
        self.device = webots_robot.getDevice("lidar")
        self.resolution = 0
        self.layers = 0
        self.last_scan = None
        if self.device is None:
            return
        self.device.enable(TIME_STEP_MS)
        self.resolution = int(self.device.getHorizontalResolution())
        self.layers = int(self.device.getNumberOfLayers())

    @property
    def enabled(self):
        return self.device is not None and self.resolution > 0 and self.layers > 0

    def read(self):
        """Return nearest range on the central vertical scan layers.

        Outer rows can strike floor or ceiling and project those returns onto
        the 2-D drive grid. Keep the centre row(s), which see walls and cubes
        at chassis height, for navigation.
        """
        if not self.enabled:
            self.last_scan = None
            return None
        merged = [None] * self.resolution
        if self.layers == 1:
            selected_layers = (0,)
        else:
            selected_layers = tuple(sorted({(self.layers - 1) // 2,
                                            self.layers // 2}))
        for layer in selected_layers:
            try:
                values = self.device.getLayerRangeImage(layer)
            except Exception:
                continue
            if values is None:
                continue
            for index in range(min(self.resolution, len(values))):
                value = values[index]
                if value is None or not math.isfinite(value):
                    continue
                value = float(value)
                if not self.MIN_VALID_RANGE_M <= value <= self.MAX_VALID_RANGE_M:
                    continue
                old = merged[index]
                if old is None or value < old:
                    merged[index] = value
        self.last_scan = merged
        return merged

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
