"""Configuration for the v10 encoder-assisted tile controller."""

TIME_STEP_MS = 32
TILE_SIZE_M = 0.12
MAX_WHEEL_SPEED = 6.28
DRIVE_SPEED = 2.6
RETURN_SPEED = 2.8
HEADING_HOLD_GAIN = 1.2
MAX_HEADING_CORRECTION = 0.55
# GPS line tracking correction, in wheel-speed units per metre.
LINE_HOLD_GAIN = 5.0
MAX_LINE_CORRECTION = 0.45
TURN_SPEED = 2.5
TURN_BRAKE_GAIN = 3.0

# DistanceSensor values are metres in the v9 Webots model. Readings between
# these limits remain unknown so a borderline return never becomes an exit.
WALL_DISTANCE_M = 0.12
OPEN_DISTANCE_M = 0.18
MAX_SENSOR_DISTANCE_M = 0.8
# Motion safety uses each forward-facing sensor independently. This is
# intentionally more conservative than the map's cardinal edge classifier.
FRONT_STOP_DISTANCE_M = 0.12
FRONT_STOP_HARD_DISTANCE_M = 0.025
FRONT_STOP_CONFIRMATIONS = 2
HALF_WALL_CREEP_SPEED = 0.85
# Local LiDAR avoidance only activates when a return lies inside the planned
# centre-to-centre path. It steers around the return, then recentres by GPS.
LIDAR_PATH_HALF_WIDTH_M = 0.045
LIDAR_AVOID_OFFSET_M = 0.045
LIDAR_SIDE_CLEARANCE_M = 0.095
LIDAR_AVOID_GAIN = 7.0
LIDAR_AVOID_SPEED = 0.85
# Recent robot logs show normal floor at RGB 152-220 and the black hole rim at
# RGB 35. Keep the absolute limit low enough that dim floor/shadows (RGB 152)
# cannot become holes, while preserving margin above the measured black rim.
HOLE_BRIGHTNESS_THRESHOLD = 48
HOLE_DARK_PIXEL_THRESHOLD = 18
HOLE_RELATIVE_BRIGHTNESS = 0.20
FLOOR_SAMPLE_INTERVAL_S = 0.1

TURN_ANGLE_RAD = 1.57079632679
TURN_TOLERANCE_RAD = 0.025
TURN_TIMEOUT_S = 3.0
MOVE_TIMEOUT_S = 7.0
RETURN_TIMEOUT_S = 6.0
# Erebus GPS is centimetre-subtile accurate; keep tile arrivals tight so
# position error cannot accumulate across successive moves.
CENTER_TOLERANCE_M = 0.008
OBSTACLE_CENTER_TOLERANCE_M = 0.012
OBSTACLE_TILE_ARRIVAL_TOLERANCE_M = 0.025
GPS_LINE_HOLD_GAIN = 7.0
MAX_GPS_LINE_CORRECTION = 0.35
MOVE_SLOWDOWN_DISTANCE_M = 0.035

# Ordered choice when several unexplored exits are available.
EXIT_PRIORITY = ("front", "left", "right", "back")

