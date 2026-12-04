"""Observe, plan, turn, and move one tile at a time."""

from config import DRIVE_SPEED, MOVE_TIMEOUT_S, TILE_SIZE_M, TURN_ANGLE_RAD, TURN_TIMEOUT_S, TURN_TOLERANCE_RAD
from floor_detection import FloorSensor, classify_floor
from localization import TilePose
from mapping import MazeMap
from navigation import FrontierNavigator
from robot import RobotHardware, angle_difference
from sensors import DistanceSensors


class MazeController:
    def __init__(self):
        self.hardware = RobotHardware()
        self.sensors = DistanceSensors(self.hardware.robot)
        self.floor_sensor = FloorSensor(self.hardware.robot)
        self.hardware.configure_motor_sides(self.sensors.layout)
        self.pose = None
        self.maze = MazeMap()
        self.navigator = FrontierNavigator(self.maze)

    def _turn(self, left):
        start_yaw = self.hardware.yaw()
        start_time = self.hardware.time()
        if start_yaw is None:
            raise RuntimeError("IMU yaw unavailable; cannot safely turn by 90 degrees")
        while self.hardware.step() != -1:
            yaw = self.hardware.yaw()
            if yaw is not None and abs(angle_difference(yaw, start_yaw)) >= TURN_ANGLE_RAD - TURN_TOLERANCE_RAD:
                self.hardware.stop()
                self.pose.turned(left)
                return True
            if self.hardware.time() - start_time > TURN_TIMEOUT_S:
                self.hardware.stop()
                print("[motion] 90-degree turn timed out; stopping exploration")
                return False
            self.hardware.turn_left() if left else self.hardware.turn_right()
        return False

    def _face(self, direction):
        offsets = ("north", "east", "south", "west")
        target = offsets.index(direction)
        delta = (target - self.pose.heading_index) % 4
        if delta == 0:
            return True
        if delta == 3:
            return self._turn(left=True)
        if delta == 2:
            return self._turn(left=True) and self._turn(left=True)
        return self._turn(left=False)

    def _settled_readings(self, samples=4):
        """Let the distance sensors refresh at rest after a turn."""
        readings = None
        for _ in range(samples):
            if self.hardware.step() == -1:
                return None
            readings = self.sensors.read()
            self.floor_sensor.refresh_camera_frames()
        return readings

    def _move_one_tile(self):
        self.pose.begin_move(self.hardware.position())
        start_time = self.hardware.time()
        while self.hardware.step() != -1:
            distance = self.pose.moved_distance(self.hardware.position())
            if distance >= 0.995 * TILE_SIZE_M:
                self.hardware.stop()
                self.pose.advance_tile()
                return True
            if self.hardware.time() - start_time > MOVE_TIMEOUT_S:
                self.hardware.stop()
                print("[motion] one-tile move timed out at %.3f m; stopping exploration" % distance)
                return False
            # Abort if a front sensor detects a close wall while crossing.
            reading = self.sensors.read()
            rgb = self.floor_sensor.read_rgb()
            self.floor_sensor.refresh_camera_frames()
            terrain = classify_floor(rgb)
            if terrain == "hole":
                self.hardware.stop()
                self.maze.set_hole_ahead(self.pose.tile, self.pose.heading)
                print("[hazard] black hole edge rgb=%s; stopped before tile %s" % (
                    rgb, self.maze.neighbor(self.pose.tile, self.pose.heading)))
                return True
            if reading["front"] is not None and reading["front"] <= 0.07:
                self.hardware.stop()
                print("[motion] unexpected close obstacle at %.3f m; stopped" % distance)
                settled = self._settled_readings()
                if settled is not None:
                    self.maze.observe(self.pose.tile, self.pose.heading, settled)
                return True
            self.hardware.set_wheels(DRIVE_SPEED, DRIVE_SPEED)
        return False

    def run(self):
        if self.hardware.step() == -1:
            return
        start = self.hardware.position()
        if start is None:
            raise RuntimeError("GPS position unavailable at startup")
        self.pose = TilePose(start)
        self.maze.visited.add(self.pose.tile)
        self.maze.set_terrain(self.pose.tile, "start")
        print("[vision] enabled: %s" % self.floor_sensor.camera_summary())
        print("[start] tile=%s heading=%s" % (self.pose.tile, self.pose.heading))

        while self.hardware.step() != -1:
            readings = self._settled_readings()
            if readings is None:
                self.hardware.stop()
                return
            self.maze.observe(self.pose.tile, self.pose.heading, readings)
            rgb = self.floor_sensor.read_rgb()
            terrain = classify_floor(rgb)
            if self.pose.tile == (0, 0):
                terrain = "start"
            elif terrain == "hole":
                self.maze.set_hole_ahead(self.pose.tile, self.pose.heading)
            else:
                self.maze.set_terrain(self.pose.tile, terrain)
            self.floor_sensor.refresh_camera_frames()
            print("[observe] tile=%s heading=%s F/L/R/B=%s/%s/%s/%s exits=%s" % (
                self.pose.tile, self.pose.heading, readings["front"], readings["left"],
                readings["right"], readings["back"],
                {direction: self.maze.edge(self.pose.tile, direction)
                 for direction in ("north", "east", "south", "west")}))
            print("[floor] tile=%s type=%s rgb=%s" % (self.pose.tile, terrain, rgb))
            print(self.maze.render(self.pose.tile))

            direction = self.navigator.next_direction(self.pose.tile, self.pose.heading)
            if direction is None:
                self.hardware.stop()
                print("[done] no reachable unexplored open exits")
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
            self.maze.observe(self.pose.tile, self.pose.heading, turn_readings)
            turn_rgb = self.floor_sensor.read_rgb()
            if classify_floor(turn_rgb) == "hole":
                self.maze.set_hole_ahead(self.pose.tile, self.pose.heading)
                self.hardware.stop()
                print("[hazard] black hole edge rgb=%s; direction blocked" % (turn_rgb,))
                continue
            if self.maze.edge(self.pose.tile, self.pose.heading) != "open":
                self.hardware.stop()
                continue
            print("[move] heading=%s for one tile" % self.pose.heading)
            if not self._move_one_tile():
                return
        self.hardware.stop()


if __name__ == "__main__":
    MazeController().run()

