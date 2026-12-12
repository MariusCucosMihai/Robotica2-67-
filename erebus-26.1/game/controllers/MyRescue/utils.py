"""Tiny helpers."""

import math


def clamp(value, lo, hi):
    return lo if value < lo else hi if value > hi else value


def wrap_angle(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle <= -math.pi:
        angle += 2.0 * math.pi
    return angle


class RatePrinter:
    def __init__(self, period=1.0):
        self.period = period
        self._last = -1e9

    def ready(self, now):
        if now - self._last >= self.period:
            self._last = now
            return True
        return False
