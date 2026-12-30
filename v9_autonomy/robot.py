"""Small Webots hardware adapter for motors, GPS, and inertial heading."""

import math

from controller import Robot

from config import MAX_WHEEL_SPEED, TIME_STEP_MS, TURN_SPEED


def angle_difference(current, previous):
    return (current - previous + math.pi) % (2.0 * math.pi) - math.pi


class RobotHardware:
    def __init__(self):
        self.robot = Robot()
        # Webots motor devices use the "motor" suffix in the v9-generated and
        # stock Erebus PROTOs; wheel1/wheel2 in v9.json name wheel bodies.
        self.motor1 = self._device("wheel1 motor")
        self.motor2 = self._device("wheel2 motor")
        self.encoder1 = self._device("wheel1 sensor")
        self.encoder2 = self._device("wheel2 sensor")
        self.left_motor = None
        self.right_motor = None
        for motor in (self.motor1, self.motor2):
            motor.setPosition(float("inf"))
            motor.setVelocity(0.0)
        self.encoder1.enable(TIME_STEP_MS)
        self.encoder2.enable(TIME_STEP_MS)

        self.gps = self._device("gps")
        self.imu = self.robot.getDevice("inertial_unit")
        self.gyro = None
        self.integrated_yaw = 0.0
        self.last_gyro_time = None
        self.gps.enable(TIME_STEP_MS)
        if self.imu is not None:
            self.imu.enable(TIME_STEP_MS)
        else:
            self.gyro = self._device("gyro")
            self.gyro.enable(TIME_STEP_MS)

    def configure_motor_sides(self, layout):
        # v9.json places wheel1 on the right. The stock Erebus e-puck PROTO
        # places wheel1 on the left, so keep each model's physical sides right.
        if layout == "v9":
            self.left_motor, self.right_motor = self.motor2, self.motor1
        else:
            self.left_motor, self.right_motor = self.motor1, self.motor2

    def _device(self, name):
        result = self.robot.getDevice(name)
        if result is None:
            raise RuntimeError("Missing Webots device %r; check the robot PROTO and device names." % name)
        return result

    def step(self):
        return self.robot.step(TIME_STEP_MS)

    def time(self):
        return self.robot.getTime()

    def position(self):
        values = self.gps.getValues()
        if values is None or len(values) < 3:
            return None
        return float(values[0]), float(values[2])

    def yaw(self):
        if self.imu is not None:
            values = self.imu.getRollPitchYaw()
            return float(values[2]) if values and len(values) >= 3 else None

        values = self.gyro.getValues()
        now = self.time()
        if not values or len(values) < 3:
            return None
        if self.last_gyro_time is not None:
            dt = now - self.last_gyro_time
            self.integrated_yaw += float(values[1]) * dt
        self.last_gyro_time = now
        return self.integrated_yaw

    def wheel_positions(self):
        """Return physical (left, right) wheel angles."""
        first = self.encoder1.getValue()
        second = self.encoder2.getValue()
        if first is None or second is None:
            return None
        # wheel1 is physically right in v9; expose physical order so the
        # controller cannot accidentally invert its correction sign.
        if self.right_motor is self.motor1:
            return float(second), float(first)
        return float(first), float(second)

    def set_wheels(self, left, right):
        self.left_motor.setVelocity(max(-MAX_WHEEL_SPEED, min(MAX_WHEEL_SPEED, left)))
        self.right_motor.setVelocity(max(-MAX_WHEEL_SPEED, min(MAX_WHEEL_SPEED, right)))

    def stop(self):
        self.set_wheels(0.0, 0.0)

    def turn_left(self):
        self.set_wheels(-TURN_SPEED, TURN_SPEED)

    def turn_right(self):
        self.set_wheels(TURN_SPEED, -TURN_SPEED)

