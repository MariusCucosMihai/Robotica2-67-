"""Four moves, matching the official Erebus maze tutorial.

https://v25.erebus.rcj.cloud/docs/tutorials/navigate-the-maze/
  forward: both wheels +max
  turn_right: left 0.6 max, right -0.2 max
  turn_left:  left -0.2 max, right 0.6 max
  spin:       left +0.6 max, right -0.6 max
"""

import configs


class Movement:
    def __init__(self, bot):
        self.bot = bot
        self.max_speed = configs.MAX_SPEED
        self._action = "stop"

    def _go(self, left, right, name):
        self._action = name
        self.bot.set_speeds(left, right)

    def forward(self, speed=None):
        if speed is None:
            speed = self.max_speed
        self._go(speed, speed, "forward")

    def backward(self, speed=None):
        if speed is None:
            speed = self.max_speed * 0.6
        self._go(-speed, -speed, "back")

    def turn_left(self):
        v = self.max_speed
        self._go(-0.2 * v, 0.6 * v, "left")

    def turn_right(self):
        v = self.max_speed
        self._go(0.6 * v, -0.2 * v, "right")

    def spin(self):
        """In-place turn (official sample uses this when the front is blocked)."""
        v = 0.6 * self.max_speed
        self._go(v, -v, "spin")

    def stop(self):
        self._go(0.0, 0.0, "stop")

    def drive_tile(self, sign):
        """+1 = one tile forward, -1 = one tile back. Uses wheel encoders."""
        import math
        bot = self.bot
        start = bot.enc_avg()
        speed = configs.DRIVE_SPEED * (1.0 if sign > 0 else -1.0)
        self._go(speed, speed, "tile+" if sign > 0 else "tile-")
        gps0 = bot.gps_xz()
        travelled = 0.0
        while bot.step() != -1:
            travelled_enc = abs(bot.enc_avg() - start) * configs.WHEEL_RADIUS
            travelled_gps = 0.0
            xz = bot.gps_xz()
            if gps0 is not None and xz is not None:
                travelled_gps = math.hypot(xz[0] - gps0[0], xz[1] - gps0[1])
            travelled = max(travelled_enc, travelled_gps)
            # Stop before ramming a wall when going forward.
            if sign > 0:
                front = 0.8
                if bot.ds_front is not None:
                    front = min(front, bot.ds_front.getValue())
                if bot.ds_left is not None:
                    front = min(front, bot.ds_left.getValue())
                if front < configs.WALL:
                    print("[move] wall — stop")
                    break
            if travelled >= configs.TILE_SIZE * 0.92:
                break
        self.stop()
        bot.step()
        print("[move] %s tile  d=%.3f m" % ("fwd" if sign > 0 else "back", travelled))

    def turn_90(self, sign):
        """+1 = 90° left (CCW), -1 = 90° right (CW). Uses IMU yaw."""
        import math
        from utils import wrap_angle
        bot = self.bot
        target = math.pi / 2.0
        yaw0 = bot.yaw()
        v = configs.TURN_SPEED
        # left back + right forward = left/CCW
        self._go(-sign * v, sign * v, "yaw+")
        acc = 0.0
        last = yaw0
        t0 = bot.time()
        while bot.step() != -1:
            yaw = bot.yaw()
            if yaw is not None and last is not None:
                acc += wrap_angle(yaw - last)
                last = yaw
            elif bot.gyro is not None:
                g = bot.gyro.getValues()
                rate = g[1] if abs(g[1]) >= abs(g[2]) else g[2]
                acc += rate * (configs.TIME_STEP / 1000.0)
            if abs(acc) >= target - configs.TURN_TOL:
                break
            if bot.time() - t0 > 3.0:
                print("[move] turn timeout")
                break
        self.stop()
        bot.step()
        print("[move] turn %s  %.0f deg" % (
            "left" if sign > 0 else "right", abs(acc) * 180.0 / math.pi))
