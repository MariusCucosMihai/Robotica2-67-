"""v9 limits in SI units except raw IR outputs and wheel radians/s."""
TIME_STEP_MS = 32
TILE_SIZE_M = 0.12
MAX_WHEEL_SPEED = 6.28
TURN_SPEED = 3.2
MAX_SENSOR_DISTANCE_M = 0.8
IR_GAIN = 2.78  # measured against 2027_d1r1 teal walls
WALL_DISTANCE_M = 0.105
HOLE_BRIGHTNESS_THRESHOLD = 48
HOLE_DARK_PIXEL_THRESHOLD = 18
HOLE_RELATIVE_BRIGHTNESS = 0.20
EXIT_PRIORITY = ("front", "left", "right", "back")
OPEN_DISTANCE_M = 0.18
