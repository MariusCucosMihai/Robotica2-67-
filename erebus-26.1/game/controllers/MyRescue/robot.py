"""Webots robot + devices. Motor names follow the official Erebus movement tutorial."""

from controller import Robot

import configs
from utils import clamp


def _get(robot, name):
    try:
        dev = robot.getDevice(name)
    except Exception as exc:
        print("[ERROR] getDevice(%r) failed: %s" % (name, exc))
        return None
    if dev is None:
        print("[ERROR] missing device %r" % (name,))
    return dev


class ErebusRobot:
    def __init__(self):
        self.robot = Robot()
        self.timestep = configs.TIME_STEP
        self.max_speed = configs.MAX_SPEED

        self.left = _get(self.robot, configs.LEFT_MOTOR)
        self.right = _get(self.robot, configs.RIGHT_MOTOR)
        for m in (self.left, self.right):
            if m is not None:
                m.setPosition(float("inf"))
                m.setVelocity(0.0)

        self.enc_left = _get(self.robot, configs.LEFT_ENC)
        self.enc_right = _get(self.robot, configs.RIGHT_ENC)

        self.ds_left = _get(self.robot, configs.DS_LEFT)
        self.ds_front_left = _get(self.robot, configs.DS_FRONT_LEFT)
        self.ds_front = _get(self.robot, configs.DS_FRONT)
        self.ds_front_right = _get(self.robot, configs.DS_FRONT_RIGHT)
        self.ds_right = _get(self.robot, configs.DS_RIGHT)
        self.colour = _get(self.robot, configs.COLOUR)
        self.gps = _get(self.robot, configs.GPS)
        self.gyro = _get(self.robot, configs.GYRO)
        self.imu = _get(self.robot, configs.IMU)
        self.keyboard = self.robot.getKeyboard()

        ts = self.timestep
        for dev in (self.enc_left, self.enc_right, self.ds_left, self.ds_front_left,
                    self.ds_front, self.ds_front_right, self.ds_right, self.colour,
                    self.gps, self.gyro, self.imu):
            if dev is not None:
                dev.enable(ts)
        if self.keyboard is not None:
            self.keyboard.enable(ts)

        print("[robot] left=%s right=%s  click the 3D view for arrow keys" % (
            configs.LEFT_MOTOR, configs.RIGHT_MOTOR))

    def step(self):
        return self.robot.step(self.timestep)

    def time(self):
        return self.robot.getTime()

    def set_speeds(self, left, right):
        """left/right wheel rad/s. Positive = forward if MOTOR_SIGN is correct."""
        s = configs.MOTOR_SIGN
        left = clamp(left * s, -self.max_speed, self.max_speed)
        right = clamp(right * s, -self.max_speed, self.max_speed)
        if self.left is not None:
            self.left.setVelocity(left)
        if self.right is not None:
            self.right.setVelocity(right)

    def yaw(self):
        """Heading in radians from IMU, or 0 if missing."""
        if self.imu is None:
            return None
        rpy = self.imu.getRollPitchYaw()
        if rpy is None or len(rpy) < 3 or rpy[2] != rpy[2]:
            return None
        return rpy[2]

    def enc_avg(self):
        a = 0.0
        n = 0
        if self.enc_left is not None:
            a += self.enc_left.getValue()
            n += 1
        if self.enc_right is not None:
            a += self.enc_right.getValue()
            n += 1
        return a / n if n else 0.0

    def gps_xz(self):
        if self.gps is None:
            return None
        v = self.gps.getValues()
        if v is None or len(v) < 3 or v[0] != v[0]:
            return None
        return (v[0], v[2])
