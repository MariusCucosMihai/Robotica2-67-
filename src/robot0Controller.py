from controller import Robot
import math
import os
import subprocess
import sys


TIME_STEP = 32
MAX_SPEED = 6.28
CRUISE_SPEED = 2.6
TURN_SPEED = 2.5
# Navigation uses full 12 cm tiles.  The GPS noise is a few millimetres, so
# using 6 cm quarter-cells for decisions made neighbouring floor cells flicker.
TILE_SIZE = 0.12

# Metres.  Calibration from this robot's live output shows its forward
# sensor reads about 0.096 m while the chassis is already awkwardly close to
# a wall.  Brake before that point; turning after physical contact traps it.
FRONT_BRAKE = 0.115
SIDE_TOO_CLOSE = 0.070
OPEN_SIDE = 0.140
# The e-puck radius is roughly 3.5 cm.  Backing up only 1.5 cm leaves its
# rim pinned against a wall, so it simply alternates turns in place.  Reverse
# a little farther than the radius, then make an approximately 90° turn.
BACKUP_SECONDS = 0.75
TURN_SECONDS = 0.80
START_SCAN_TURN_SECONDS = 0.80
START_SCAN_PAUSE_SECONDS = 0.25
STUCK_SECONDS = 1.4
STUCK_DISTANCE = 0.003
LOOP_VISIT_COUNT = 4
# Calibration for this custom robot/world: ordinary grey floor reports about
# RGB (34, 34, 34). Actual hole edge readings are near black (0--20).
HOLE_BRIGHTNESS = 22
# A separate terminal mirrors the on-disk map while the controller runs.
# It is deliberately a read-only viewer: it has no connection to Webots.
# The map viewer/export is disabled during navigation: repeated terminal and
# file work is not worth spending controller time on during a run.
LIVE_MAP_WINDOW = False

# wheel1 is on the right and wheel2 on the left in the supplied custom robot.
# Verified in the supplied robot configuration: positive wheel velocity is
# physical forward. Keep the controller's logical forward command positive.
MOTOR_SIGN = 1.0


def device(robot, name):
    result = robot.getDevice(name)
    if result is None:
        raise RuntimeError("Missing device %r. Check the custom robot JSON." % name)
    return result


class WallExplorer:
    def __init__(self):
        self.robot = Robot()
        self.left_motor = device(self.robot, "wheel2 motor")
        self.right_motor = device(self.robot, "wheel1 motor")
        for motor in (self.left_motor, self.right_motor):
            motor.setPosition(float("inf"))
            motor.setVelocity(0.0)
        self.sensors = {
            "left": device(self.robot, "ds_left"),
            "front_left": device(self.robot, "ds_front_left"),
            "front": device(self.robot, "ds_front"),
            "front_right": device(self.robot, "ds_front_right"),
            "right": device(self.robot, "ds_right"),
        }
        for sensor in self.sensors.values():
            sensor.enable(TIME_STEP)
        self.colour = device(self.robot, "colour_sensor")
        self.colour.enable(TIME_STEP)
        self.lidar = self.robot.getDevice("lidar")
        if self.lidar is not None:
            self.lidar.enable(TIME_STEP)
        # v7 uses side-facing views so wall tokens remain visible while the
        # robot travels along a corridor.  Keep camera1 as a compatibility
        # fallback for older robot JSON files.
        self.cameras = {}
        for name in ("camera_left", "camera_right"):
            camera = self.robot.getDevice(name)
            if camera is not None:
                camera.enable(TIME_STEP)
                self.cameras[name] = camera
        # Older robot JSON files have one forward camera. Query it only when
        # neither v7 side camera exists; Webots prints a warning for every
        # missing optional device.
        if not self.cameras:
            camera = self.robot.getDevice("camera1")
            if camera is not None:
                camera.enable(TIME_STEP)
                self.cameras["camera1"] = camera
        self.imu = self.robot.getDevice("inertial_unit")
        if self.imu is not None:
            self.imu.enable(TIME_STEP)
        self.gps = self.robot.getDevice("gps")
        if self.gps is not None:
            self.gps.enable(TIME_STEP)
        self.filtered = {name: 0.8 for name in self.sensors}
        # Never blindly drive from the start.  The first action is a slow
        # 360° survey in four stopped 90° views.
        self.state = "START_SCAN_TURN"
        self.state_started = 0.0
        self.turn_left = True
        self.last_progress_position = None
        self.last_progress_time = 0.0
        self.origin = None
        self.start_position = None
        self.visited = {}       # (quarter_x, quarter_z) -> visit count
        self.floor_tiles = {}   # (quarter_x, quarter_z) -> latest floor label
        self.wall_edges = {}    # tile -> set of observed cardinal wall edges
        # 2 cm lidar occupancy grid, relative to the GPS origin.  Positive
        # scores are obstacle hits; negative scores are confirmed free space.
        self.occupancy = {}
        self.last_grid_scan_time = -1.0
        self.last_tile = None
        self.last_floor = None
        self.loop_escape_left = False
        self.position = None
        self.last_heading_position = None
        self.heading = 0.0
        self.yaw_offset = None
        self.last_lidar = {"front": None, "left": None, "right": None}
        self.last_debug_time = 0.0
        self.colour_image_size = None
        # The competition UI sometimes runs a copied controller from
        # ``game/controllers/robot0Controller``.  Keep the viewer and map in
        # the project src folder in either case.
        self.source_dir = os.path.dirname(os.path.abspath(__file__))
        bundled_viewer = os.path.join(self.source_dir, "map_viewer.py")
        project_viewer = os.path.abspath(os.path.join(
            self.source_dir, "..", "..", "..", "..", "src", "map_viewer.py"))
        self.viewer_path = bundled_viewer if os.path.isfile(bundled_viewer) else project_viewer
        self.map_path = os.path.join(os.path.dirname(self.viewer_path), "live_map.txt")
        self._last_map_tile = None
        self.wall_hits = 0
        self.backup_seconds = BACKUP_SECONDS
        self.turn_seconds = TURN_SECONDS
        self.start_scan_quarters = 0
        self.survey_yaw_origin = None
        self.turn_start_yaw = None
        self.drive_started_at = None
        self.drive_start_position = None
        self.align_seconds = 0.0
        self.verify_turns = 0
        self.after_turn_state = "CRUISE"
        print("[mvp] explorer ready: lidar occupancy + tile memory + floor colours; cameras=%s" %
              ",".join(self.cameras) if self.cameras else "none")

    def set_wheels(self, left, right):
        self.left_motor.setVelocity(max(-MAX_SPEED, min(MAX_SPEED, left)) * MOTOR_SIGN)
        self.right_motor.setVelocity(max(-MAX_SPEED, min(MAX_SPEED, right)) * MOTOR_SIGN)

    def read_distances(self):
        for name, sensor in self.sensors.items():
            value = sensor.getValue()
            # Sensors mounted flush to the body can occasionally return a
            # self-hit near zero; a genuine wall is well above this value.
            if value is None or value != value or value < 0.012:
                value = 0.8
            self.filtered[name] = 0.55 * min(value, 0.8) + 0.45 * self.filtered[name]
        return self.filtered

    def read_lidar(self):
        """Return conservative front/left/right clearances from the 360° Lidar.

        The short distance sensors remain the emergency collision brake. This
        wider scan is used to identify a real opening rather than guessing from
        a single side sensor near a wall.
        """
        if self.lidar is None:
            return self.last_lidar
        try:
            ranges = self.lidar.getLayerRangeImage(0)
            count = self.lidar.getHorizontalResolution()
        except Exception:
            return self.last_lidar
        if not ranges or count <= 0:
            return self.last_lidar

        def sector(centre):
            values = []
            for delta in range(-14, 15):
                distance = ranges[(centre + delta) % count]
                if distance is not None and distance == distance and 0.035 < distance < 0.99:
                    values.append(float(distance))
            # A low percentile catches walls/obstacles without being derailed
            # by a single noisy ray.
            return sorted(values)[max(0, len(values) // 5 - 1)] if values else None

        self.last_lidar = {
            "front": sector(0),
            "right": sector(count // 4),
            "back": sector(count // 2),
            "left": sector(3 * count // 4),
        }
        return self.last_lidar

    def integrate_lidar_grid(self):
        """Fuse the full 360° scan into a small persistent occupancy grid."""
        if self.lidar is None or self.position is None or self.origin is None:
            return
        now = self.robot.getTime()
        if now - self.last_grid_scan_time < 0.16:
            return
        try:
            ranges = self.lidar.getLayerRangeImage(0)
            count = self.lidar.getHorizontalResolution()
        except Exception:
            return
        if not ranges or count <= 0:
            return
        self.last_grid_scan_time = now
        changed = False
        # 512 rays are available. Every eighth ray is enough for a 2 cm map
        # and keeps controller timing predictable.
        for index in range(0, count, 8):
            distance = ranges[index]
            if distance is None or distance != distance or distance <= 0.035:
                continue
            distance = min(float(distance), 0.99)
            # Erebus lidar indices increase clockwise from physical front.
            angle = self.heading - 2.0 * math.pi * index / count
            step_x, step_z = math.cos(angle), math.sin(angle)
            # Mark ray cells free up to, but not including, a genuine hit.
            hit = distance < 0.98
            free_until = distance - (0.015 if hit else 0.0)
            for walked in range(1, int(max(0.0, free_until) / 0.02) + 1):
                x = self.position[0] + walked * 0.02 * step_x
                z = self.position[1] + walked * 0.02 * step_z
                cell = (round((x - self.origin[0]) / 0.02),
                        round((z - self.origin[1]) / 0.02))
                old = self.occupancy.get(cell, 0)
                self.occupancy[cell] = max(-8, old - 1)
            if hit:
                x = self.position[0] + distance * step_x
                z = self.position[1] + distance * step_z
                cell = (round((x - self.origin[0]) / 0.02),
                        round((z - self.origin[1]) / 0.02))
                old = self.occupancy.get(cell, 0)
                self.occupancy[cell] = min(12, old + 4)
                changed = changed or self.occupancy[cell] != old
        if changed:
            self.write_live_map()

    def read_floor(self):
        """Return ``(label, (red, green, blue))`` from the downward camera.

        Ranges follow the Erebus v26 colour-sensor guide, rather than exact
        RGB values: lighting and world themes change the readings a little.
        """
        image = self.colour.getImage()
        if not image:
            return "floor", (0, 0, 0)
        width = self.colour.getWidth()
        height = self.colour.getHeight()
        self.colour_image_size = (width, height)
        # Reading just pixel (0, 0) samples a corner.  On this robot that can
        # remain over the neighbouring grey tile while the sensor's centre is
        # already above a coloured passage.  Use a small central patch and a
        # median per channel so lighting/shadow pixels cannot dominate.
        centre_x, centre_y = width // 2, height // 2
        samples = []
        for y in range(max(0, centre_y - 1), min(height, centre_y + 2)):
            for x in range(max(0, centre_x - 1), min(width, centre_x + 2)):
                samples.append((
                    self.colour.imageGetRed(image, width, x, y),
                    self.colour.imageGetGreen(image, width, x, y),
                    self.colour.imageGetBlue(image, width, x, y),
                ))
        if not samples:
            return "floor", (0, 0, 0)
        red = sorted(value[0] for value in samples)[len(samples) // 2]
        green = sorted(value[1] for value in samples)[len(samples) // 2]
        blue = sorted(value[2] for value in samples)[len(samples) // 2]
        brightness = (red + green + blue) / 3.0
        # Do not use the tutorial's <80 threshold here: that is for the
        # starter robot, whereas this robot reports ordinary floor as ~34.
        if brightness < HOLE_BRIGHTNESS:
            return "hole", (red, green, blue)
        # This custom robot reports darker values than the starter robot, so
        # recognise coloured passages by channel dominance as well as range.
        if red > green * 1.08 and green > blue * 1.35 and red > 45:
            return "swamp", (red, green, blue)
        if blue > max(red, green) * 1.45 and blue > 45:
            return ("purple passage" if red > green * 1.25 else "blue passage"), (red, green, blue)
        if red > max(green, blue) * 1.55 and red > 45:
            return "red passage", (red, green, blue)
        if green > max(red, blue) * 1.55 and green > 45:
            return "green passage", (red, green, blue)
        return "floor", (red, green, blue)

    def remember_tile(self, floor):
        """Mark the GPS-relative quarter tile under the robot as explored."""
        if self.gps is None:
            return 0
        position = self.gps.getValues()
        if position is None or len(position) < 3:
            return 0
        point = (position[0], position[2])
        self.position = point
        if self.origin is None:
            self.origin = point
            self.start_position = point
        imu_yaw = None
        if self.imu is not None:
            try:
                imu_yaw = self.imu.getRollPitchYaw()[2]
            except Exception:
                pass
        if self.last_heading_position is not None:
            dx = point[0] - self.last_heading_position[0]
            dz = point[1] - self.last_heading_position[1]
            if dx * dx + dz * dz > 0.005 * 0.005:
                self.heading = math.atan2(dz, dx)
                # GPS establishes the relation between the IMU's yaw frame
                # and map coordinates.  Thereafter the IMU stays correct
                # even while the robot rotates in place.
                if imu_yaw is not None:
                    self.yaw_offset = self.heading - imu_yaw
                self.last_heading_position = point
        else:
            self.last_heading_position = point
        if imu_yaw is not None and self.yaw_offset is not None:
            self.heading = imu_yaw + self.yaw_offset
        tile = (round((point[0] - self.origin[0]) / TILE_SIZE),
                round((point[1] - self.origin[1]) / TILE_SIZE))
        if tile != self.last_tile:
            self.visited[tile] = self.visited.get(tile, 0) + 1
            self.last_tile = tile
        self.floor_tiles[tile] = floor
        if tile != self._last_map_tile:
            self._last_map_tile = tile
            self.write_live_map()
        return self.visited.get(tile, 0)

    def remember_walls(self, d):
        """Add locally observed wall edges to the GPS tile map.

        This does not pretend that every unobserved edge is open: ``#`` means
        a sensor saw a nearby wall, while blank edges remain unknown.
        """
        if self.last_tile is None:
            return

        def direction(angle):
            return (int(round(math.cos(angle))), int(round(math.sin(angle))))

        observed = []
        # Pair side sensors with their nearer diagonal sensor.  The thresholds
        # are deliberately conservative so an opening is not drawn as a wall.
        if min(d["front"], d["front_left"], d["front_right"]) < 0.075:
            observed.append(direction(self.heading))
        if min(d["left"], d["front_left"]) < 0.060:
            observed.append(direction(self.heading + math.pi / 2.0))
        if min(d["right"], d["front_right"]) < 0.060:
            observed.append(direction(self.heading - math.pi / 2.0))
        if observed:
            edges = self.wall_edges.setdefault(self.last_tile, set())
            before = len(edges)
            edges.update(observed)
            return len(edges) != before
        return False

    def _start_map_viewer(self):
        """Open one terminal which refreshes the saved ASCII map.

        This is a development aid only: it reads ``live_map.txt`` and never
        sends commands to the robot or simulation.
        """
        if not LIVE_MAP_WINDOW or os.name != "nt":
            return
        try:
            # Use cmd /k rather than launching Python directly.  Webots can
            # terminate controller child processes on a reload; /k leaves a
            # useful, visible terminal (including any Python error) instead
            # of a one-frame flashing window.
            command = subprocess.list2cmdline([sys.executable, self.viewer_path, self.map_path])
            subprocess.Popen(
                ["cmd.exe", "/k", command],
                creationflags=subprocess.CREATE_NEW_CONSOLE,
            )
        except OSError as error:
            print("[map] could not open live map window: %s" % error)

    @staticmethod
    def _floor_symbol(floor):
        return {
            "start": "S", "floor": ".", "hole": "H", "swamp": "W",
            "blue passage": "B", "purple passage": "P",
            "red passage": "R", "green passage": "G",
        }.get(floor, "?")

    def write_live_map(self):
        """Persist a compact map; the companion terminal refreshes this file."""
        if not LIVE_MAP_WINDOW:
            return
        if not self.floor_tiles:
            return
        xs = [tile[0] for tile in self.floor_tiles]
        zs = [tile[1] for tile in self.floor_tiles]
        low_x, high_x = min(xs) - 1, max(xs) + 1
        low_z, high_z = min(zs) - 1, max(zs) + 1
        lines = ["Erebus live exploration map  (12 cm tiles)",
                 "@ robot  S start  . floor  W swamp  H hole  B/P/R/G passages  # observed wall",
                 "Visited tiles: %d" % len(self.visited), ""]
        # Each tile occupies two character positions.  This lets wall edges
        # be displayed without overwriting the floor/colour symbol.
        rows = 2 * (high_z - low_z + 1) + 1
        cols = 2 * (high_x - low_x + 1) + 1
        drawing = [[" " for _ in range(cols)] for _ in range(rows)]
        for (x, z), floor in self.floor_tiles.items():
            col, row = 2 * (x - low_x) + 1, 2 * (high_z - z) + 1
            drawing[row][col] = "@" if (x, z) == self.last_tile else self._floor_symbol(floor)
            for dx, dz in self.wall_edges.get((x, z), set()):
                drawing[row - dz][col + dx] = "#"
        lines.extend("".join(row).rstrip() for row in drawing)
        if self.occupancy:
            xs = [cell[0] for cell in self.occupancy]
            zs = [cell[1] for cell in self.occupancy]
            # Keep the terminal legible even after a long exploration.
            min_x, max_x = max(min(xs), -30), min(max(xs), 30)
            min_z, max_z = max(min(zs), -20), min(max(zs), 20)
            lines.extend(["", "Lidar occupancy (2 cm): X wall hit, . scanned free"])
            for z in range(max_z, min_z - 1, -1):
                row = []
                for x in range(min_x, max_x + 1):
                    value = self.occupancy.get((x, z), 0)
                    row.append("X" if value >= 3 else "." if value <= -3 else " ")
                lines.append("".join(row).rstrip())
        temporary = self.map_path + ".tmp"
        try:
            with open(temporary, "w", encoding="utf-8") as output:
                output.write("\n".join(lines) + "\n")
            os.replace(temporary, self.map_path)
        except OSError as error:
            print("[map] could not write live map: %s" % error)

    def tile_at(self, x, z):
        if self.origin is None:
            return None
        return (round((x - self.origin[0]) / TILE_SIZE),
                round((z - self.origin[1]) / TILE_SIZE))

    def visits_in_direction(self, relative_angle):
        """Estimate how often the nearby tile in a direction was visited."""
        if self.position is None:
            return 0
        angle = self.heading + relative_angle
        tile = self.tile_at(self.position[0] + 0.08 * math.cos(angle),
                            self.position[1] + 0.08 * math.sin(angle))
        return self.visited.get(tile, 0) if tile is not None else 0

    def is_on_start_tile(self):
        """The dark start tile must not be mistaken for a black hole.

        The downward sensor sees a dark centre on some start-tile themes.
        GPS noise is at most a few millimetres, so a 7 cm radius safely covers
        the starting 12 cm tile without masking a distant hole.
        """
        if self.gps is None or self.start_position is None:
            return False
        position = self.gps.getValues()
        if position is None or len(position) < 3:
            return False
        dx = position[0] - self.start_position[0]
        dz = position[2] - self.start_position[1]
        return dx * dx + dz * dz < 0.07 * 0.07

    def begin(self, state):
        self.state = state
        self.state_started = self.robot.getTime()
        if state in ("START_SCAN_TURN", "ALIGN"):
            self.turn_start_yaw = None

    @staticmethod
    def _angle_difference(current, start):
        """Shortest signed difference between two IMU yaw readings."""
        return (current - start + math.pi) % (2.0 * math.pi) - math.pi

    def rotation_complete(self, target_radians, now):
        """Return true only after the IMU confirms a requested rotation.

        Timing a wheel velocity cannot yield repeatable angles as battery,
        floor surface, and collisions change.  The timeout is solely a safe
        fallback if an IMU is unavailable.
        """
        if self.imu is None:
            return now - self.state_started >= max(0.8, target_radians / (math.pi / 2.0) * TURN_SECONDS)
        try:
            yaw = self.imu.getRollPitchYaw()[2]
            if self.turn_start_yaw is None:
                self.turn_start_yaw = yaw
                return False
            if abs(self._angle_difference(yaw, self.turn_start_yaw)) >= target_radians - 0.012:
                return True
        except Exception:
            pass
        return now - self.state_started >= max(2.0, target_radians / (math.pi / 2.0) * 2.5)

    def escape_from_wall(self, d, reason):
        """Reverse clear of a wall; escalate when a corner repeats."""
        self.wall_hits += 1
        self.choose_turn(d)
        if self.wall_hits >= 3:
            # A repeated hit means the previous short manoeuvre returned to
            # the same corner.  Back well clear and turn around to leave it.
            self.backup_seconds = 1.15
            self.turn_seconds = 1.55
            self.wall_hits = 0
            print("[escape] repeated %s: long reverse + turn-around" % reason)
        else:
            self.backup_seconds = BACKUP_SECONDS
            self.turn_seconds = TURN_SECONDS
        self.begin("BACK_UP")
        self.after_turn_state = "CRUISE"
        self.drive_start_position = None
        self.set_wheels(-CRUISE_SPEED, -CRUISE_SPEED)

    def plan_next_tile(self):
        """Choose an open, least-visited neighbour from a completed scan."""
        scan = self.last_lidar
        choices = [
            (0.0, scan.get("front"), "forward"),
            (math.pi / 2.0, scan.get("left"), "left"),
            (-math.pi / 2.0, scan.get("right"), "right"),
            (math.pi, scan.get("back"), "back"),
        ]
        open_choices = []
        for relative, clearance, name in choices:
            if clearance is None or clearance < 0.105:
                continue
            visits = self.visits_in_direction(relative)
            # Unknown space beats revisiting, then prefer the wider route.
            open_choices.append((visits, -clearance, relative, name, clearance))
        if not open_choices:
            # Lidar found no safe corridor: recover with the old conservative
            # manoeuvre, then survey again instead of scraping the wall.
            self.escape_from_wall(self.filtered, "no open tile")
            return
        visits, _, relative, name, clearance = min(open_choices)
        if relative == math.pi:
            self.turn_left = self.loop_escape_left
            self.loop_escape_left = not self.loop_escape_left
        else:
            self.turn_left = relative > 0.0
        self.align_seconds = abs(relative) / (math.pi / 2.0) * TURN_SECONDS
        self.verify_turns = 0
        print("[plan] %s clearance=%.3f visits=%d" % (name, clearance, visits))
        if self.align_seconds < 0.05:
            self.drive_start_position = self.position
            self.begin("DRIVE_TILE")
        else:
            self.begin("ALIGN")

    def drive_one_tile(self, d, floor):
        """Go straight to the next 12 cm tile centre, using lidar centring."""
        if self.drive_start_position is None or self.position is None:
            self.drive_start_position = self.position
        if self.position is not None and self.drive_start_position is not None:
            dx = self.position[0] - self.drive_start_position[0]
            dz = self.position[1] - self.drive_start_position[1]
            if dx * dx + dz * dz >= 0.105 * 0.105:
                self.set_wheels(0.0, 0.0)
                self.start_scan_quarters = 0
                self.drive_start_position = None
                self.begin("START_SCAN_TURN")
                return
        front = self.last_lidar.get("front")
        if floor == "hole" or (front is not None and front < FRONT_BRAKE):
            self.escape_from_wall(d, "hole" if floor == "hole" else "wall ahead")
            return
        left = self.last_lidar.get("left")
        right = self.last_lidar.get("right")
        bias = 0.0
        if left is not None and right is not None and left < 0.20 and right < 0.20:
            # A smaller left clearance means steer right, and vice versa.
            bias = max(-0.9, min(0.9, (right - left) * 5.0))
        self.set_wheels(CRUISE_SPEED + bias, CRUISE_SPEED - bias)

    def choose_turn(self, d):
        """Choose the safer, less-visited branch at an obstacle."""
        left_clearance = min(d["left"], d["front_left"])
        right_clearance = min(d["right"], d["front_right"])
        scan = self.last_lidar
        left_visits = self.visits_in_direction(math.pi / 2.0)
        right_visits = self.visits_in_direction(-math.pi / 2.0)
        left_open = d["left"] > OPEN_SIDE or (scan["left"] is not None and scan["left"] > OPEN_SIDE)
        right_open = d["right"] > OPEN_SIDE or (scan["right"] is not None and scan["right"] > OPEN_SIDE)
        if left_open and right_open and left_visits != right_visits:
            self.turn_left = left_visits < right_visits
            print("[map] branch L=%d R=%d -> %s" % (
                left_visits, right_visits, "left" if self.turn_left else "right"))
            return
        if self.last_tile is not None and self.visited.get(self.last_tile, 0) >= LOOP_VISIT_COUNT:
            # Wall following can orbit a small loop. At a much-revisited tile,
            # deliberately alternate branches, except when one is unsafe.
            self.loop_escape_left = not self.loop_escape_left
            if left_clearance > FRONT_BRAKE and right_clearance > FRONT_BRAKE:
                self.turn_left = self.loop_escape_left
                print("[map] loop escape at %s; trying %s" % (
                    self.last_tile, "left" if self.turn_left else "right"))
                return
        # When both branches are equally familiar, turn toward more physical
        # clearance; this is particularly useful beside long curved walls.
        if scan["left"] is not None:
            left_clearance = max(left_clearance, scan["left"])
        if scan["right"] is not None:
            right_clearance = max(right_clearance, scan["right"])
        self.turn_left = left_clearance >= right_clearance - 0.015

    def has_progressed(self):
        if self.gps is None:
            return True
        position = self.gps.getValues()
        if position is None or len(position) < 3:
            return True
        point, now = (position[0], position[2]), self.robot.getTime()
        if self.last_progress_position is None:
            self.last_progress_position, self.last_progress_time = point, now
            return True
        dx = point[0] - self.last_progress_position[0]
        dz = point[1] - self.last_progress_position[1]
        if dx * dx + dz * dz >= STUCK_DISTANCE * STUCK_DISTANCE:
            self.last_progress_position, self.last_progress_time = point, now
            return True
        return now - self.last_progress_time < STUCK_SECONDS

    def tick(self):
        d, now = self.read_distances(), self.robot.getTime()
        scan = self.read_lidar()
        floor, rgb = self.read_floor()
        if self.state.startswith("START_SCAN") and self.imu is not None:
            try:
                yaw = self.imu.getRollPitchYaw()[2]
                if self.survey_yaw_origin is None:
                    self.survey_yaw_origin = yaw
                # During the stationary survey, GPS cannot establish a
                # direction.  IMU yaw gives four distinct relative views.
                self.heading = yaw - self.survey_yaw_origin
            except Exception:
                pass
        visits = self.remember_tile(floor)
        self.integrate_lidar_grid()
        if self.remember_walls(d):
            self.write_live_map()
        if floor == "hole" and self.is_on_start_tile():
            floor = "start"
            self.floor_tiles[self.last_tile] = floor
            self.write_live_map()
        if floor != self.last_floor:
            print("[floor] %s rgb=%s tile=%s visited=%d" % (
                floor, rgb, self.last_tile, visits))
            self.last_floor = floor
            self.floor_tiles[self.last_tile] = floor
            self.write_live_map()
        if now - self.last_debug_time >= 1.0:
            print("[scan] floor=%s rgb=%s image=%s ds(F/L/R)=%.3f/%.3f/%.3f lidar(F/L/R)=%s/%s/%s tiles=%d" % (
                floor, rgb, self.colour_image_size, d["front"], d["left"], d["right"],
                scan["front"], scan["left"], scan["right"],
                len(self.visited)))
            self.last_debug_time = now
        front = min(d["front"], d["front_left"], d["front_right"])
        if self.state == "START_SCAN_TURN":
            self.set_wheels(-TURN_SPEED, TURN_SPEED)
            if self.rotation_complete(math.pi / 2.0, now):
                self.set_wheels(0.0, 0.0)
                self.start_scan_quarters += 1
                self.begin("START_SCAN_PAUSE")
            return
        if self.state == "START_SCAN_PAUSE":
            self.set_wheels(0.0, 0.0)
            if now - self.state_started >= START_SCAN_PAUSE_SECONDS:
                if self.start_scan_quarters >= 4:
                    print("[survey] 360 complete; beginning exploration")
                    self.begin("CRUISE")
                else:
                    self.begin("START_SCAN_TURN")
            return
        if self.state == "PLAN_TILE":
            # Decisions happen only at tile centres.  This makes the lidar
            # readings comparable in all four directions and prevents the
            # old behaviour of repeatedly steering into the same wall.
            self.set_wheels(0.0, 0.0)
            self.plan_next_tile()
            return
        if self.state == "ALIGN":
            self.set_wheels(-TURN_SPEED, TURN_SPEED) if self.turn_left else self.set_wheels(TURN_SPEED, -TURN_SPEED)
            target = abs(self.align_seconds / TURN_SECONDS) * (math.pi / 2.0)
            if self.rotation_complete(target, now):
                self.set_wheels(0.0, 0.0)
                self.begin("VERIFY_DIRECTION")
            return
        if self.state == "VERIFY_DIRECTION":
            # The lidar sector labels are useful for choosing a route, but a
            # route is never driven until both independent forward sensors
            # agree that the robot is actually facing open floor.
            self.set_wheels(0.0, 0.0)
            lidar_front = scan.get("front")
            ir_front = min(d["front"], d["front_left"], d["front_right"])
            lidar_clear = lidar_front is not None and lidar_front >= FRONT_BRAKE
            if lidar_clear and ir_front >= 0.090:
                self.drive_start_position = self.position
                self.begin("DRIVE_TILE")
                return
            self.verify_turns += 1
            if self.verify_turns <= 3:
                print("[verify] blocked after turn (lidar=%s ir=%.3f); checking next direction" %
                      (lidar_front, ir_front))
                self.align_seconds = TURN_SECONDS
                self.begin("ALIGN")
                return
            self.escape_from_wall(d, "all surveyed directions blocked")
            return
        if self.state == "DRIVE_TILE":
            self.drive_one_tile(d, floor)
            return
        if self.state == "CRUISE":
            # The sensor is in front of the wheels, so reverse immediately
            # when it sees a hole rather than relying on the wall sensors.
            if floor == "hole":
                # The sensor is ahead of the axle, therefore black is an
                # early warning: halt before reverse so momentum cannot carry
                # the front rim farther over the opening.
                self.set_wheels(0.0, 0.0)
                self.escape_from_wall(d, "hole")
                return
            if front < FRONT_BRAKE or not self.has_progressed():
                self.escape_from_wall(d, "wall" if front < FRONT_BRAKE else "no-progress")
                return
            # At a known loop, take an open side that leads to a less visited
            # tile instead of continuing around the same wall again.
            forward_visits = self.visits_in_direction(0.0)
            side_has_better_tile = (
                ((d["left"] > OPEN_SIDE or (scan["left"] is not None and scan["left"] > OPEN_SIDE)) and
                 self.visits_in_direction(math.pi / 2.0) < forward_visits) or
                ((d["right"] > OPEN_SIDE or (scan["right"] is not None and scan["right"] > OPEN_SIDE)) and
                 self.visits_in_direction(-math.pi / 2.0) < forward_visits)
            )
            if forward_visits >= LOOP_VISIT_COUNT and side_has_better_tile:
                self.escape_from_wall(d, "revisited route")
                return
            # Centre in corridors; arc left at openings to explore them.
            bias = 0.0
            if d["left"] < SIDE_TOO_CLOSE:
                bias = 0.85
            elif d["right"] < SIDE_TOO_CLOSE:
                bias = -0.85
            elif ((d["left"] > OPEN_SIDE or (scan["left"] is not None and scan["left"] > OPEN_SIDE))
                  and d["front_left"] > FRONT_BRAKE
                  and self.visits_in_direction(math.pi / 2.0) == 0):
                bias = -0.55
            speed = MAX_SPEED * 0.72 if floor == "swamp" else CRUISE_SPEED
            self.set_wheels(speed + bias, speed - bias)
        elif self.state == "BACK_UP":
            self.set_wheels(-CRUISE_SPEED, -CRUISE_SPEED)
            if now - self.state_started >= self.backup_seconds:
                self.begin("TURN")
        else:  # TURN: reverse is complete before the in-place turn begins.
            self.set_wheels(-TURN_SPEED, TURN_SPEED) if self.turn_left else self.set_wheels(TURN_SPEED, -TURN_SPEED)
            if now - self.state_started >= self.turn_seconds:
                self.last_progress_position = None
                self.begin(self.after_turn_state)

    def run(self):
        # First step makes Webots sensor readings valid.
        if self.robot.step(TIME_STEP) == -1:
            return
        while self.robot.step(TIME_STEP) != -1:
            self.tick()
        self.set_wheels(0.0, 0.0)


if __name__ == "__main__":
    WallExplorer().run()
