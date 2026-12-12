"""Observe, plan, turn, and move one tile at a time."""

import json
import math
import statistics
from pathlib import Path

from config import (CENTER_TOLERANCE_M, DRIVE_SPEED,
                    FRONT_STOP_CONFIRMATIONS, FRONT_STOP_DISTANCE_M,
                    FRONT_STOP_HARD_DISTANCE_M,
                    PARTIAL_BYPASS_SIDE_LIMIT_M,
                    PARTIAL_FRONT_STOP_CONFIRMATIONS,
                    HALF_WALL_CREEP_SPEED,
                    GPS_LINE_HOLD_GAIN, MAX_GPS_LINE_CORRECTION,
                    OPEN_DISTANCE_M,
                    MOVE_SLOWDOWN_DISTANCE_M, OBSTACLE_CENTER_TOLERANCE_M,
                    FLOOR_SAMPLE_INTERVAL_S,
                    HEADING_HOLD_GAIN, MAX_HEADING_CORRECTION,
                    MOVE_TIMEOUT_S, RETURN_SPEED,
                    RETURN_TIMEOUT_S, TILE_SIZE_M, TURN_ANGLE_RAD,
                    TURN_BRAKE_GAIN, TURN_SPEED, TURN_TIMEOUT_S,
                    TURN_TOLERANCE_RAD)
from floor_detection import FloorSensor, classify_floor
from lidar import LidarScanner
from local_planner import LocalOccupancyPlanner
from localization import TilePose
from mapping import MazeMap
from navigation import FrontierNavigator
from robot import RobotHardware, angle_difference
from sensors import DistanceSensors
from token_detection import detect_tokens


class MazeController:
    def __init__(self):
        self.hardware = RobotHardware()
        self.sensors = DistanceSensors(self.hardware.robot)
        self.lidar = LidarScanner(self.hardware.robot)
        self.local_planner = LocalOccupancyPlanner()
        self.floor_sensor = FloorSensor(self.hardware.robot)
        self.hardware.configure_motor_sides(self.sensors.layout)
        self.pose = None
        self.maze = MazeMap()
        self.navigator = FrontierNavigator(self.maze)
        self.last_floor_sample = None
        self.map_path = Path.cwd() / "live_map.json"
        self.debug_path = Path.cwd() / "motion_debug.jsonl"
        self.last_debug_sample = None
        try:
            self.debug_path.write_text("", encoding="utf-8")
        except OSError as error:
            print("[debug] unable to reset %s: %s" % (self.debug_path, error))
        self.last_centering_error = None
        self.move_yaw = None
        self.north_yaw = None
        self.cell_wheel_ticks = None
        self.detected_wall_tokens = {}

    def _debug(self, event, readings=None, rgb=None, terrain=None,
               distance=None, wheels=None, gps_target=None,
               center_error=None, wheel_travel=None, yaw_error=None,
               completion=None, lidar=None, force=False):
        """Append a compact motion/sensor sample for Webots diagnosis."""
        now = self.hardware.time()
        if not force and self.last_debug_sample is not None and now - self.last_debug_sample < 0.2:
            return
        self.last_debug_sample = now
        position = self.hardware.position()
        record = {
            "time": round(now, 3),
            "event": event,
            "tile": list(self.pose.tile) if self.pose else None,
            "heading": self.pose.heading if self.pose else None,
            "gps": list(position) if position else None,
            "yaw": self.hardware.yaw(),
            "wheel_encoders": self.hardware.wheel_positions(),
            "distance_from_tile_start": distance,
            "readings": readings,
            "rgb": list(rgb) if rgb else None,
            "terrain": terrain,
            "wheels": list(wheels) if wheels else None,
            "gps_target": list(gps_target) if gps_target else None,
            "center_error": center_error,
            "wheel_travel": list(wheel_travel) if wheel_travel else None,
            "yaw_error": yaw_error,
            "completion": completion,
            "lidar": lidar,
        }
        try:
            with self.debug_path.open("a", encoding="utf-8") as stream:
                stream.write(json.dumps(record, separators=(",", ":")) + "\n")
        except OSError as error:
            print("[debug] unable to write %s: %s" % (self.debug_path, error))

    def _write_map(self):
        """Publish an atomic snapshot consumed by src/map_viewer.py."""
        temporary = self.map_path.with_suffix(".json.tmp")
        try:
            temporary.write_text(json.dumps(self.maze.snapshot(self.pose.tile if self.pose else None)),
                                 encoding="utf-8")
            temporary.replace(self.map_path)
        except OSError as error:
            print("[map] unable to write %s: %s" % (self.map_path, error))

    def _submit_map(self):
        """Send the official shape+CSV payload and map evaluation command."""
        emitter = self.hardware.robot.getDevice("emitter")
        if emitter is None:
            print("[map] no emitter; saved internal map only")
            return False
        matrix = self.maze.submission_matrix()
        matrix_path = Path.cwd() / "submitted_map.json"
        try:
            matrix_path.write_text(json.dumps(matrix), encoding="utf-8")
        except OSError as error:
            print("[map] unable to save submitted matrix %s: %s" % (matrix_path, error))
        print("[map] saved submitted matrix to %s" % matrix_path)
        import struct
        payload = struct.pack("2i", len(matrix), len(matrix[0]))
        payload += ",".join(value for row in matrix for value in row).encode("utf-8")
        emitter.send(payload)
        emitter.send(struct.pack("c", b"M"))
        print("[map] submitted scoring matrix rows=%d cols=%d" % (len(matrix), len(matrix[0])))
        return True

    def _return_to_start(self):
        """Follow the confirmed open-tile graph back to the launch tile."""
        route = self.navigator.route_to((0, 0), self.pose.tile)
        if route is None:
            print("[return] no confirmed route to start; submitting from current tile")
            return False
        for direction in route:
            if not self._face(direction) or not self._move_one_tile():
                print("[return] unable to complete route to start")
                return False
        print("[return] arrived at start tile")
        return True

    def _floor_sample(self, force=False):
        """Refresh and read the colour sensor at tile/event/0.2 s cadence."""
        now = self.hardware.time()
        if not force and self.last_floor_sample is not None:
            if now - self.last_floor_sample < FLOOR_SAMPLE_INTERVAL_S:
                return None, "unknown"
        self.floor_sensor.refresh_camera_frames()
        rgb = self.floor_sensor.read_rgb()
        self.last_floor_sample = now
        return rgb, classify_floor(rgb)

    def _inspect_wall_tokens(self):
        """Inspect both side cameras over several stationary frames at tile centre."""
        frames = []
        for _ in range(5):
            if self.hardware.step() == -1:
                break
            for name, camera in self.floor_sensor.cameras.items():
                frames.append((name, camera.getImage(), camera.getWidth(), camera.getHeight()))
        hypotheses, error = detect_tokens(frames)
        if error:
            print("[tokens] %s" % error)
            return
        if not hypotheses:
            return
        # A single transient contour is not map evidence. Require the same code
        # to recur in at least two stopped frames before retaining it.
        counts = {}
        for item in hypotheses:
            key = (item["camera"], item["code"])
            counts.setdefault(key, []).append(item)
        for (camera, code), observations in counts.items():
            if len(observations) < 2:
                continue
            item = max(observations, key=lambda value: value["confidence"])
            minimum_confidence = 0.60 if item["kind"] == "face_candidate" else 0.70
            if item["confidence"] < minimum_confidence:
                # The OpenCV face heuristic is exploratory only. Keep the
                # hypothesis in diagnostics, but never let a weak guess lower
                # official map correctness.
                print("[tokens] unconfirmed %s candidate=%s confidence=%.2f" %
                      (item["kind"], item.get("face", item.get("code")),
                       item["confidence"]))
                continue
            side = "left" if camera == "camera_left" else "right"
            direction = self.pose.relative_direction(side)
            # The wall token is centred on the wall; its matrix slot is thus
            # the middle edge cell. Later camera calibration may refine this
            # to the nearer quarter-wall cell for off-centre detections.
            self.maze.add_wall_token(self.pose.tile, direction, code)
            print("[tokens] tile=%s camera=%s type=%s code=%s face=%s rings=%s "
                  "center=%s radius=%s confidence=%.2f" % (
                      self.pose.tile, camera, item["kind"], code,
                      item.get("face"), item.get("rings"), item["center"],
                      item["radius"], item["confidence"]))
            self.detected_wall_tokens[(self.pose.tile, camera, code)] = item
        self._write_map()

    def _turn(self, left):
        start_yaw = self.hardware.yaw()
        start_time = self.hardware.time()
        self._debug("turn_start", force=True)
        if start_yaw is None:
            raise RuntimeError("IMU yaw unavailable; cannot safely turn by 90 degrees")
        sign = 1.0 if left else -1.0
        target_yaw = start_yaw + sign * TURN_ANGLE_RAD
        remaining = TURN_ANGLE_RAD
        while self.hardware.step() != -1:
            yaw = self.hardware.yaw()
            if yaw is not None:
                remaining = angle_difference(target_yaw, yaw)
                if abs(remaining) <= TURN_TOLERANCE_RAD:
                    self.hardware.stop()
                    self._debug("turn_end", force=True)
                    self.pose.turned(left)
                    return True
            if self.hardware.time() - start_time > TURN_TIMEOUT_S:
                self.hardware.stop()
                print("[motion] 90-degree turn timed out; stopping exploration")
                return False
            speed = min(TURN_SPEED, max(0.25, abs(remaining) * TURN_BRAKE_GAIN))
            self.hardware.set_wheels(-speed, speed) if left else self.hardware.set_wheels(speed, -speed)
            self._debug("turning", wheels=((-speed, speed) if left else (speed, -speed)))
        return False

    def _face(self, direction):
        offsets = ("north", "east", "south", "west")
        target = offsets.index(direction)
        delta = (target - self.pose.heading_index) % 4
        turned = True
        if delta == 3:
            turned = self._turn(left=True)
        elif delta == 2:
            turned = self._turn(left=True) and self._turn(left=True)
        elif delta == 1:
            turned = self._turn(left=False)
        if not turned or self.north_yaw is None:
            return False
        target_yaw = self.north_yaw - target * TURN_ANGLE_RAD
        start_time = self.hardware.time()
        while self.hardware.step() != -1:
            yaw = self.hardware.yaw()
            if yaw is None:
                self.hardware.stop()
                return False
            error = angle_difference(target_yaw, yaw)
            if abs(error) <= TURN_TOLERANCE_RAD:
                self.hardware.stop()
                return True
            if self.hardware.time() - start_time > 1.5:
                self.hardware.stop()
                print("[motion] cardinal alignment timeout error=%.4f" % error)
                return False
            speed = min(0.9, max(0.25, abs(error) * TURN_BRAKE_GAIN))
            self.hardware.set_wheels(-speed, speed) if error > 0 else self.hardware.set_wheels(speed, -speed)
        self.hardware.stop()
        return False

    def _settled_readings(self, samples=4):
        """Use a median of settled readings to suppress single-sample noise."""
        observations = []
        for _ in range(samples):
            if self.hardware.step() == -1:
                return None
            observations.append(self.sensors.read())
            self.floor_sensor.refresh_camera_frames()
        keys = set().union(*(sample.keys() for sample in observations))
        return {
            key: statistics.median(values) if (values := [sample[key] for sample in observations
                                                          if sample.get(key) is not None]) else None
            for key in keys
        }

    def _return_to_center(self, forward=False, encoder_distance=None):
        """Return to the last registered centre of the current safe tile."""
        target = self.pose.current_center
        if target is None:
            self.hardware.stop()
            return False
        if encoder_distance is not None:
            # After the 180-degree turn at a hole, retrace the actual wheel
            # rotation recorded since leaving this tile. This avoids a GPS
            # chase across the tile and naturally handles a partial crossing.
            start_wheels = self.hardware.wheel_positions()
            started = self.hardware.time()
            while self.hardware.step() != -1:
                now = self.hardware.wheel_positions()
                if now is None or start_wheels is None:
                    self.hardware.stop()
                    return False
                travelled = (abs(now[0] - start_wheels[0]), abs(now[1] - start_wheels[1]))
                if travelled[0] >= encoder_distance[0] and travelled[1] >= encoder_distance[1]:
                    self.hardware.stop()
                    break
                if self.hardware.time() - started > RETURN_TIMEOUT_S:
                    self.hardware.stop()
                    print("[motion] encoder retrace timed out ticks=%s target=%s" % (
                        travelled, encoder_distance))
                    return False
                remaining = min(encoder_distance[0] - travelled[0],
                                encoder_distance[1] - travelled[1])
                speed = min(1.8, max(0.55, remaining * 2.0))
                signed_speed = speed if forward else -speed
                self.hardware.set_wheels(signed_speed, signed_speed)
            # Wheel odometry brings the robot back along its incoming track;
            # GPS then removes residual slip with a short, smooth correction.
            pos = self.hardware.position()
            if (pos is not None
                    and math.hypot(pos[0] - target[0], pos[1] - target[1])
                    <= OBSTACLE_CENTER_TOLERANCE_M):
                self.hardware.stop()
                print("[motion] encoder retrace complete gps_error=%.4f m" %
                      math.hypot(pos[0] - target[0], pos[1] - target[1]))
                return True
        centered = self._final_centering(target, OBSTACLE_CENTER_TOLERANCE_M)
        position = self.hardware.position()
        error = math.hypot(position[0] - target[0], position[1] - target[1]) if position else None
        self.last_centering_error = error
        print("[motion] returned to tile centre error=%s status=%s" % (
            None if error is None else round(error, 4), "ok" if centered else "failed"))
        return centered

    def _final_centering(self, target, tolerance=CENTER_TOLERANCE_M):
        """Make a short, bounded GPS correction to an absolute tile centre."""
        start_time = self.hardware.time()
        initial_position = self.hardware.position()
        initial_yaw = self.hardware.yaw()
        if initial_position is None or initial_yaw is None:
            self.hardware.stop()
            return False
        initial_error_x = target[0] - initial_position[0]
        initial_error_z = target[1] - initial_position[1]
        forward = (-math.sin(initial_yaw), -math.cos(initial_yaw))
        along = initial_error_x * forward[0] + initial_error_z * forward[1]
        direction = 1.0 if along >= 0.0 else -1.0
        while self.hardware.step() != -1:
            position = self.hardware.position()
            if position is None:
                continue
            dx = target[0] - position[0]
            dz = target[1] - position[1]
            error = math.hypot(dx, dz)
            if error <= tolerance:
                self.hardware.stop()
                return True
            if self.hardware.time() - start_time > RETURN_TIMEOUT_S:
                self.hardware.stop()
                return False
            current_yaw = self.hardware.yaw()
            if current_yaw is None:
                self.hardware.stop()
                return False
            # Forward vector in GPS coordinates is (-sin(yaw), -cos(yaw)).
            desired_yaw = math.atan2(-dx, -dz)
            if direction < 0.0:
                desired_yaw = angle_difference(desired_yaw + math.pi, 0.0)
            yaw_error = angle_difference(desired_yaw, current_yaw)
            # Keep one travel direction for the whole trim. Switching between
            # forward and reverse near 90 degrees made the old controller arc.
            speed = min(0.9, max(0.20, error * 3.0)) * direction
            correction = max(-0.35, min(0.35, yaw_error * 1.3))
            self.hardware.set_wheels(speed - correction, speed + correction)
        self.hardware.stop()
        return False

    def _move_one_tile(self):
        # Grid targets stay anchored at startup, but odometry starts at the
        # robot's measured position. Mixing a theoretical origin with the
        # physical pose caused every small arrival error to carry forward.
        origin = self.hardware.position()
        if origin is None:
            self.hardware.stop()
            return False
        self.pose.begin_move(origin)
        wheel_start = self.hardware.wheel_positions()
        next_tile = self.maze.neighbor(self.pose.tile, self.pose.heading)
        expected_target = self.pose.expected_center(next_tile)
        print("[move-start] tile=%s heading=%s gps=%s grid_origin=%s target=%s wheels=%s yaw=%.4f" % (
            self.pose.tile, self.pose.heading, origin,
            self.pose.expected_center(self.pose.tile), expected_target, wheel_start,
            self.hardware.yaw() or 0.0))
        self._debug("move_start", distance=0.0, wheels=(0.0, 0.0),
                    gps_target=expected_target, wheel_travel=(0.0, 0.0), force=True)
        front_close_count = 0
        partial_blocked_side_count = 0
        partial_wall_active = False
        detour_ever_used = False
        move_goal = expected_target
        move_goal_is_center = True
        goal_cell = None
        lidar_path = None
        lidar_waypoint = None
        last_plan_time = -1.0
        planning_failed_since = None
        target_yaw = None
        if self.north_yaw is not None:
            target_yaw = self.north_yaw - self.pose.heading_index * TURN_ANGLE_RAD
        start_time = self.hardware.time()
        left_tile_sampled = False
        self._floor_sample(force=True)  # leaving the current tile
        while self.hardware.step() != -1:
            position = self.hardware.position()
            distance = self.pose.moved_distance(position)
            wheel_now = self.hardware.wheel_positions()
            wheel_travel = None
            if wheel_start is not None and wheel_now is not None:
                wheel_travel = (abs(wheel_now[0] - wheel_start[0]),
                                abs(wheel_now[1] - wheel_start[1]))
            if self.hardware.time() - start_time > MOVE_TIMEOUT_S:
                self.hardware.stop()
                reading = self.sensors.read()
                self.maze.record_sensor_geometry(
                    self.pose.tile, self.pose.heading, reading,
                    self.hardware.position(), self.pose)
                left = reading.get("front_left")
                right = reading.get("front_right")
                blocked = (left is not None and right is not None
                           and left <= FRONT_STOP_DISTANCE_M
                           and right <= FRONT_STOP_DISTANCE_M)
                if blocked or partial_wall_active:
                    self.maze.block_transition(
                        self.pose.tile, self.pose.heading,
                        "front obstacle timeout" if blocked else "half-wall move timeout")
                    centered = self._return_to_center(
                        encoder_distance=(None if detour_ever_used else wheel_travel))
                    print("[motion] blocked crossing timed out; passage excluded and "
                          "returned to source centre=%s" % centered)
                    self._debug("move_timeout_blocked", readings=reading,
                                distance=round(distance, 4), wheels=(0.0, 0.0), force=True)
                    return centered
                print("[motion] one-tile move timed out at %.3f m; replanning" % distance)
                self._debug("move_timeout", readings=reading, distance=round(distance, 4),
                            wheels=(0.0, 0.0), force=True)
                return False
            # Abort if a front sensor detects a close wall while crossing.
            reading = self.sensors.read()
            lidar_scan = self.lidar.read()
            self.maze.record_sensor_geometry(
                self.pose.tile, self.pose.heading, reading, position, self.pose)
            rgb, terrain = self._floor_sample()
            if rgb is not None and terrain != "swamp" and self.floor_sensor.is_hole(rgb):
                self.hardware.stop()
                self.maze.set_hole_ahead(self.pose.tile, self.pose.heading)
                print("[hazard] black hole edge rgb=%s; stopped before tile %s" % (
                    rgb, self.maze.neighbor(self.pose.tile, self.pose.heading)))
                # Turn around first, then drive forward to the recorded
                # centre. This avoids the drifting reverse manoeuvre.
                turned_around = self._turn(left=True) and self._turn(left=True)
                returned = turned_around and self._return_to_center(
                    forward=True, encoder_distance=wheel_travel)
                self._debug("hole_stop", readings=reading, rgb=rgb, terrain=terrain,
                            distance=round(distance, 4), wheels=(0.0, 0.0), force=True)
                # The pose is deliberately not advanced: the robot is still
                # on the current safe tile.  True means the controller can
                # continue exploring after replanning around this hole.
                if not returned:
                    print("[motion] hole recovery failed; stopping with pose uncertain")
                return returned
            front_left = reading.get("front_left")
            front_right = reading.get("front_right")
            left_close = (front_left is not None
                          and front_left <= FRONT_STOP_DISTANCE_M)
            right_close = (front_right is not None
                           and front_right <= FRONT_STOP_DISTANCE_M)
            both_front_close = left_close and right_close
            front_close_count = front_close_count + 1 if both_front_close else 0
            partial_front = (
                (left_close and (front_right is None
                                 or front_right >= OPEN_DISTANCE_M))
                or (right_close and (front_left is None
                                     or front_left >= OPEN_DISTANCE_M)))
            bypass_side = ("right" if left_close else
                           "left" if right_close else None)
            bypass_side_distance = (reading.get(bypass_side)
                                    if bypass_side is not None else None)
            partial_blocked_side = (
                partial_front and bypass_side_distance is not None
                and bypass_side_distance <= PARTIAL_BYPASS_SIDE_LIMIT_M)
            partial_blocked_side_count = (
                partial_blocked_side_count + 1 if partial_blocked_side else 0)
            if partial_front and not partial_wall_active:
                print("[motion] half-wall FL=%s FR=%s; checking bypass side=%s clearance=%s" %
                      (front_left, front_right, bypass_side, bypass_side_distance))
            partial_wall_active = partial_front
            if partial_blocked_side_count >= PARTIAL_FRONT_STOP_CONFIRMATIONS:
                self.hardware.stop()
                self.maze.block_transition(
                    self.pose.tile, self.pose.heading,
                    "half-wall with narrow %s-side clearance" % bypass_side)
                print("[motion] half-wall blocks one side and %s clearance is %.3f m; "
                      "passage rejected, returning to tile centre" %
                      (bypass_side, bypass_side_distance))
                center_target = self.pose.expected_center(self.pose.tile)
                centered = self._return_to_center(
                    encoder_distance=(None if detour_ever_used else wheel_travel))
                position = self.hardware.position()
                center_error = (math.hypot(position[0] - center_target[0],
                                           position[1] - center_target[1])
                                if position is not None and center_target is not None
                                else None)
                self._debug("half_wall_narrow_gap", readings=reading,
                            distance=round(distance, 4), wheels=(0.0, 0.0),
                            gps_target=center_target, center_error=center_error,
                            lidar={"blocked_transition": True,
                                   "bypass_side": bypass_side,
                                   "bypass_clearance": bypass_side_distance},
                            force=True)
                return centered
            gps_error = (math.hypot(expected_target[0] - position[0],
                                    expected_target[1] - position[1])
                         if position is not None else None)
            lidar_blocker = None
            goal_error = gps_error
            lidar_has_returns = self.lidar.has_usable_returns(lidar_scan)
            if self.lidar.enabled and position is not None and lidar_has_returns:
                self.local_planner.integrate(
                    lidar_scan, position, self.hardware.yaw(), self.hardware.time())
                if self.sensors.layout == "v9":
                    self.local_planner.integrate_distance_sensors(
                        reading, position, self.hardware.yaw())
                if self.hardware.time() - last_plan_time >= 0.14:
                    goal_cell, lidar_path = self.local_planner.plan_near_target(
                        position, expected_target)
                    if goal_cell is not None:
                        candidate = self.local_planner._point(goal_cell)
                        move_goal_is_center = (math.hypot(candidate[0] - expected_target[0],
                                                          candidate[1] - expected_target[1]) <= 0.015)
                        move_goal = expected_target if move_goal_is_center else candidate
                        lidar_waypoint = self.local_planner.waypoint(position, lidar_path)
                    else:
                        lidar_waypoint = None
                    last_plan_time = self.hardware.time()
                    planning_failed_since = (None if lidar_path
                                             else planning_failed_since or self.hardware.time())
                if lidar_path:
                    goal_error = math.hypot(move_goal[0] - position[0],
                                            move_goal[1] - position[1])
                lidar_blocker = self.lidar.forward_blocker(
                    lidar_scan, min(0.25, max(0.0, goal_error or 0.0) + 0.05),
                    half_width=0.035)
            else:
                # An all-infinite scan is not evidence that the route is clear:
                # it may mean the configured LiDAR is aimed above/below the maze.
                # Do not let an empty scan clear occupancy or create a false A* path.
                lidar_waypoint = None
                lidar_path = None
                planning_failed_since = None
                move_goal = expected_target
                move_goal_is_center = True
                goal_error = gps_error
            # A front ToF return only causes a retrace when the LiDAR planner
            # cannot find a collision-free route. Asymmetric ToF returns are
            # partial geometry; they must never close the complete tile edge.
            hard_front_return = any(value is not None
                                    and value <= FRONT_STOP_HARD_DISTANCE_M
                                    for value in (front_left, front_right))
            front_confirmed = (front_close_count >= FRONT_STOP_CONFIRMATIONS
                               or (hard_front_return and
                                   not partial_front and
                                   (not self.lidar.enabled or not lidar_has_returns
                                    or lidar_blocker is not None)))
            route_available = bool(lidar_path and lidar_waypoint)
            deviation = 0.0
            if route_available and position is not None:
                vx, vz = move_goal[0] - position[0], move_goal[1] - position[1]
                wx, wz = lidar_waypoint[0] - position[0], lidar_waypoint[1] - position[1]
                deviation = abs(vx * wz - vz * wx) / max(0.001, math.hypot(vx, vz))
            detour_needed = bool(route_available and deviation >= 0.015)
            detour_ever_used = detour_ever_used or detour_needed
            if front_confirmed and not detour_needed:
                target_error = (math.hypot(expected_target[0] - position[0],
                                           expected_target[1] - position[1])
                                if position is not None else None)
                self.hardware.stop()
                self.maze.block_transition(
                    self.pose.tile, self.pose.heading, "front obstacle")
                print("[motion] front obstacle at %.3f m; FL=%s FR=%s "
                      "target_error=%s; passage blocked for this run, returning to "
                      "last safe tile centre" % (
                          distance, front_left, front_right,
                          None if target_error is None else round(target_error, 3)))
                # This can be a half-wall, cube, curve or an undersized gap.
                # Remember the failed passage for navigation while preserving
                # the measured quarter-edge geometry for official scoring.
                center_target = self.pose.expected_center(self.pose.tile)
                centered = self._return_to_center(
                    encoder_distance=(None if detour_ever_used else wheel_travel))
                position = self.hardware.position()
                center_error = None
                if center_target is not None and position is not None:
                    center_error = math.hypot(position[0] - center_target[0],
                                              position[1] - center_target[1])
                print("[motion] last safe tile centre gps=%s error=%s status=%s" % (
                    position, None if center_error is None else round(center_error, 4),
                    "ok" if centered else "timeout"))
                self._debug("obstacle_stop", readings=reading, rgb=rgb, terrain=terrain,
                            distance=round(distance, 4), wheels=(0.0, 0.0),
                            gps_target=center_target, center_error=center_error, force=True)
                return centered
            if (planning_failed_since is not None
                    and self.hardware.time() - planning_failed_since > 1.0):
                self.hardware.stop()
                # This is a navigation-only block: the quarter-edge wall
                # samples still describe the measured half-wall, while the
                # tile graph must not retry a gap narrower than the chassis.
                self.maze.block_transition(
                    self.pose.tile, self.pose.heading, "no chassis-clear route")
                center_target = self.pose.current_center
                print("[lidar-plan] no chassis-safe route through this opening; "
                      "marking transition blocked and returning by GPS")
                self._debug("lidar_no_route", readings=reading,
                            distance=round(distance, 4), wheels=(0.0, 0.0),
                            gps_target=center_target,
                            lidar={"points": sum(value is not None for value in lidar_scan or ()),
                                   "goal": [round(move_goal[0], 3), round(move_goal[1], 3)],
                                   "blocked_transition": True}, force=True)
                # The attempted route may have curved; encoder retracing equal
                # wheel distances would not follow that curve back accurately.
                centered = self._return_to_center()
                return centered
            if planning_failed_since is not None and not route_available:
                self.hardware.stop()
                continue
            reached_center = goal_error is not None and goal_error <= CENTER_TOLERANCE_M
            if reached_center:
                self.hardware.stop()
                self._floor_sample(force=True)  # arrived at the new tile
                for _ in range(2):
                    if self.hardware.step() == -1:
                        return False
                arrived_from = self.pose.tile
                self.pose.advance_tile()
                self.maze.clear_transition_block(arrived_from, self.pose.heading)
                # Completing the crossing is direct evidence that this edge
                # is traversable, even if its ToF readings were inconclusive.
                # A completed physical crossing is stronger evidence than a
                # previous range-only wall classification.
                self.maze.set_edge(arrived_from, self.pose.heading, "open", force=True)
                final_position = self.hardware.position()
                final_error = None
                if expected_target is not None and final_position is not None:
                    final_error = math.hypot(final_position[0] - expected_target[0],
                                             final_position[1] - expected_target[1])
                if move_goal_is_center:
                    self.pose.register_center(expected_target)
                else:
                    self.pose.register_center(final_position)
                if (move_goal_is_center and final_error is not None
                        and final_error > CENTER_TOLERANCE_M):
                    centered = self._final_centering(expected_target)
                    final_position = self.hardware.position()
                    if final_position is not None:
                        final_error = math.hypot(final_position[0] - expected_target[0],
                                                 final_position[1] - expected_target[1])
                    print("[centering] tile=%s gps=%s target=%s error=%s status=%s" % (
                        self.pose.tile, final_position, expected_target,
                        None if final_error is None else round(final_error, 4),
                        "ok" if centered else "timeout"))
                    if not centered:
                        self.hardware.stop()
                        return False
                print("[tile-complete] tile=%s gps=%s target=%s error=%s "
                      "travel=%s reason=%s" % (
                          self.pose.tile, final_position, expected_target,
                          None if final_error is None else round(final_error, 4),
                          None if wheel_travel is None else tuple(round(v, 4) for v in wheel_travel),
                          "gps"))
                self._debug("tile_complete", readings=reading, rgb=rgb, terrain=terrain,
                            distance=round(distance, 4), wheels=(0.0, 0.0),
                            gps_target=expected_target, center_error=final_error,
                            wheel_travel=wheel_travel,
                            completion="gps",
                            force=True)
                self._write_map()
                return True
            if not left_tile_sampled and distance >= TILE_SIZE_M * 0.30:
                self._floor_sample(force=True)  # clear event: definitely left tile
                left_tile_sampled = True
            remaining = max(0.0, gps_error or 0.0)
            base_speed = min(DRIVE_SPEED,
                             max(0.55, DRIVE_SPEED * min(1.0,
                                 remaining / MOVE_SLOWDOWN_DISTANCE_M)))
            if partial_front:
                base_speed = min(base_speed, HALF_WALL_CREEP_SPEED)
            left_speed = right_speed = base_speed
            correction = 0.0
            # In free space, preserve the proven cardinal heading and GPS
            # cross-track controller. Around an occupied cell, follow the
            # A* waypoint heading instead of applying an arbitrary side bias.
            if lidar_waypoint is not None and route_available:
                dx = lidar_waypoint[0] - position[0]
                dz = lidar_waypoint[1] - position[1]
                desired_yaw = math.atan2(-dx, -dz)
                current_yaw = self.hardware.yaw()
                if current_yaw is not None:
                    target_yaw_error = angle_difference(desired_yaw, current_yaw)
                    correction += HEADING_HOLD_GAIN * target_yaw_error
                base_speed = min(base_speed, 1.15 if detour_needed else DRIVE_SPEED)
            elif position is not None:
                grid_origin = self.pose.expected_center(self.pose.tile)
                yaw_for_line = target_yaw if target_yaw is not None else 0.0
                left_vector = (-math.cos(yaw_for_line), math.sin(yaw_for_line))
                lateral = ((position[0] - grid_origin[0]) * left_vector[0]
                           + (position[1] - grid_origin[1]) * left_vector[1])
                correction -= max(-MAX_GPS_LINE_CORRECTION,
                                  min(MAX_GPS_LINE_CORRECTION,
                                      lateral * GPS_LINE_HOLD_GAIN))
            if target_yaw is not None and not (lidar_waypoint is not None and route_available):
                current_yaw = self.hardware.yaw()
                if current_yaw is not None:
                    yaw_error = angle_difference(target_yaw, current_yaw)
                    correction += HEADING_HOLD_GAIN * yaw_error
            correction = max(-MAX_HEADING_CORRECTION,
                             min(MAX_HEADING_CORRECTION, correction))
            left_speed -= correction
            right_speed += correction
            lidar_debug = None
            if self.lidar.enabled and lidar_scan is not None:
                lidar_debug = {
                    "points": sum(value is not None for value in lidar_scan),
                    "layer_counts": self.lidar.last_layer_counts,
                    "path_blocker_m": (None if lidar_blocker is None
                                       else round(lidar_blocker, 3)),
                    "waypoint": (None if lidar_waypoint is None else
                                 [round(lidar_waypoint[0], 3), round(lidar_waypoint[1], 3)]),
                    "route_available": route_available,
                    "detour": detour_needed,
                }
            self._debug("moving", readings=reading, rgb=rgb, terrain=terrain,
                        distance=round(distance, 4), wheels=(left_speed, right_speed),
                        lidar=lidar_debug)
            self.hardware.set_wheels(left_speed, right_speed)
        return False

    def run(self):
        if self.hardware.step() == -1:
            return
        start = self.hardware.position()
        if start is None:
            raise RuntimeError("GPS position unavailable at startup")
        self.pose = TilePose(start)
        self.north_yaw = self.hardware.yaw()
        self.pose.start_yaw = self.north_yaw or 0.0
        self.maze.visited.add(self.pose.tile)
        self.maze.set_terrain(self.pose.tile, "start")
        self._write_map()
        print("[vision] enabled: %s" % self.floor_sensor.camera_summary())
        if self.lidar.enabled:
            print("[lidar] device found: resolution=%d layers=%d; checking range data" % (
                self.lidar.resolution, self.lidar.layers))
        else:
            print("[lidar] not found; continuing with distance sensors")
        print("[start] tile=%s heading=%s" % (self.pose.tile, self.pose.heading))
        # Calibrate the brightness reference while the robot is stationary on
        # the known start tile before any movement or hazard checks.
        calibration = []
        for _ in range(5):
            if self.hardware.step() == -1:
                return
            self.floor_sensor.refresh_camera_frames()
            sample = self.floor_sensor.read_rgb()
            if sample is not None:
                calibration.append(sample)
        if calibration:
            self.floor_sensor.calibrate(tuple(
                sum(sample[channel] for sample in calibration) // len(calibration)
                for channel in range(3)))
            print("[calibration] start rgb=%s brightness=%.1f" % (
                calibration[-1], self.floor_sensor.floor_brightness))
        if self.lidar.enabled:
            for _ in range(3):
                if self.hardware.step() == -1:
                    return
                self.lidar.read()
            print("[lidar-check] %s" % self.lidar.diagnostic_summary())
            if not self.lidar.has_usable_returns(self.lidar.last_scan):
                print("[lidar-warning] layer 0 has no usable returns; local avoidance "
                      "is suspended and ToF/GPS will guide movement")
            else:
                print("[lidar] layer 0 returns detected; local avoidance active")

        while self.hardware.step() != -1:
            readings = self._settled_readings()
            if readings is None:
                self.hardware.stop()
                return
            self.maze.record_sensor_geometry(
                self.pose.tile, self.pose.heading, readings,
                self.hardware.position(), self.pose)
            self.maze.observe(self.pose.tile, self.pose.heading, readings)
            self._inspect_wall_tokens()
            rgb, terrain = self._floor_sample(force=True)
            if self.pose.tile == (0, 0):
                terrain = "start"
            elif terrain == "hole":
                self.maze.set_hole_ahead(self.pose.tile, self.pose.heading)
            else:
                self.maze.set_terrain(self.pose.tile, terrain)
            self.floor_sensor.refresh_camera_frames()
            self._write_map()
            print("[observe] tile=%s heading=%s F/L/R/B=%s/%s/%s/%s exits=%s" % (
                self.pose.tile, self.pose.heading, readings["front"], readings["left"],
                readings["right"], readings["back"],
                {direction: self.maze.edge(self.pose.tile, direction)
                 for direction in ("north", "east", "south", "west")}))
            print("[tof-pairs] FL/FR=%s/%s LF/LR=%s/%s RF/RR=%s/%s" % (
                readings.get("front_left"), readings.get("front_right"),
                readings.get("left_front"), readings.get("left_rear"),
                readings.get("right_front"), readings.get("right_rear")))
            print("[floor] tile=%s type=%s rgb=%s" % (self.pose.tile, terrain, rgb))
            print(self.maze.render(self.pose.tile))

            direction = self.navigator.next_direction(self.pose.tile, self.pose.heading)
            if direction is None:
                self.hardware.stop()
                print("[frontier] no candidate; %s" % {
                    side: {"edge": self.maze.edge(self.pose.tile, side),
                           "blocked": self.maze.transition_blocked(self.pose.tile, side),
                           "neighbor_visited": self.maze.neighbor(self.pose.tile, side)
                           in self.maze.visited}
                    for side in ("north", "east", "south", "west")})
                print("[done] no reachable unexplored frontier")
                self._return_to_start()
                self._submit_map()
                return
            if not self._face(direction):
                self.hardware.stop()
                return
            # Re-observe after rotating before committing to a tile crossing.
            # A newly detected wall closes the planned edge and triggers replanning.
            turn_readings = self._settled_readings()
            if turn_readings is None:
                self.hardware.stop()
                return
            self.maze.record_sensor_geometry(
                self.pose.tile, self.pose.heading, turn_readings,
                self.hardware.position(), self.pose)
            self.maze.observe(self.pose.tile, self.pose.heading, turn_readings)
            turn_rgb, turn_terrain = self._floor_sample(force=True)
            if turn_terrain != "swamp" and self.floor_sensor.is_hole(turn_rgb):
                self.maze.set_hole_ahead(self.pose.tile, self.pose.heading)
                self.hardware.stop()
                print("[hazard] black hole edge rgb=%s; direction blocked" % (turn_rgb,))
                continue
            if self.maze.edge(self.pose.tile, self.pose.heading) not in ("open", "unknown"):
                self.hardware.stop()
                continue
            print("[move] heading=%s for one tile" % self.pose.heading)
            if not self._move_one_tile():
                self.hardware.stop()
                print("[motion] pose uncertain; stopping instead of planning from a false tile")
                return
        self.hardware.stop()


if __name__ == "__main__":
    MazeController().run()

