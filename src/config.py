"""Configuration for the v9 tile-by-tile rescue controller."""

TIME_STEP_MS = 32
TILE_SIZE_M = 0.12
MAX_WHEEL_SPEED = 6.28
DRIVE_SPEED = 2.6
TURN_SPEED = 2.5

# DistanceSensor values are metres in the v9 Webots model. Readings between
# these limits remain unknown so a borderline return never becomes an exit.
WALL_DISTANCE_M = 0.12
OPEN_DISTANCE_M = 0.18
MAX_SENSOR_DISTANCE_M = 0.8
# Measured with this custom robot: normal grey floor is about RGB 34, while
# the black rim at holes is typically RGB 0-20. See legacy calibration notes.
HOLE_BRIGHTNESS_THRESHOLD = 22

TURN_ANGLE_RAD = 1.57079632679
TURN_TOLERANCE_RAD = 0.025
TURN_TIMEOUT_S = 3.0
MOVE_TIMEOUT_S = 7.0

# Ordered choice when several unexplored exits are available.
EXIT_PRIORITY = ("front", "left", "right", "back")

