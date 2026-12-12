"""Minimal Erebus controller settings.

Official movement tutorial:
  wheel1 motor = left, wheel2 motor = right
  both +velocity = forward
  distance sensors return 0..0.8 m (smaller = closer)
  wall threshold in the official maze sample is 0.05 m

MODE:
  "keys"   — arrow keys: 1 tile forward/back, 90° left/right
  "basics" — cycle forward / back / left / right so you can check direction
  "maze"   — official-style: drive, turn away from close walls
"""

TIME_STEP = 32
MAX_SPEED = 6.28

# Official Erebus docs: wheel1 = left, wheel2 = right.
LEFT_MOTOR = "wheel2 motor"
RIGHT_MOTOR = "wheel1 motor"
LEFT_ENC = "wheel2 sensor"
RIGHT_ENC = "wheel1 sensor"

# If the demo drives the wrong way, set this to -1.
MOTOR_SIGN = 1.0

DS_LEFT = "ds_left"
DS_FRONT_LEFT = "ds_front_left"
DS_FRONT = "ds_front"
DS_FRONT_RIGHT = "ds_front_right"
DS_RIGHT = "ds_right"
COLOUR = "colour_sensor"
GPS = "gps"
GYRO = "gyro"
IMU = "inertial_unit"

# Official maze sample uses 0.05 m.
WALL = 0.05

MODE = "keys"  # "keys", "basics", or "maze"
BASICS_HOLD = 2.0  # seconds per demo move
DEBUG_PERIOD = 1.0

TILE_SIZE = 1       # Erebus tile (0.3 * 0.4 scale)
WHEEL_RADIUS = 0.02    # proto wheel cylinder
TURN_SPEED = 2.4
DRIVE_SPEED = 3.5
TURN_TOL = 0.08        # rad, ~4.5°
