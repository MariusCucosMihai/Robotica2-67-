"""Small GPS-frame occupancy grid and A* planner for local obstacle bypasses."""

import heapq
import math


class LocalOccupancyPlanner:
    """Fuse LiDAR rays into a 2 cm grid, then plan around inflated obstacles."""

    CELL_M = 0.02
    MAX_RANGE_M = 0.80
    MIN_HIT_M = 0.035
    HIT_THRESHOLD = 2
    # Circumscribed chassis radius plus a small simulation margin. This keeps
    # A* from choosing a gap that fits a point robot but not the real chassis.
    # E-puck collision cylinder is 3.5 cm radius (Pi-puck.proto); add 1 cm
    # for localization, grid discretization and steering error.
    ROBOT_CLEARANCE_M = 0.045
    MAX_EXPANSIONS = 5000
    NEIGHBORS = ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
                 (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414))

    def __init__(self):
        self.occupancy = {}
        self.last_integrated = None

    @classmethod
    def _cell(cls, point):
        return (int(round(point[0] / cls.CELL_M)),
                int(round(point[1] / cls.CELL_M)))

    @classmethod
    def _point(cls, cell):
        return (cell[0] * cls.CELL_M, cell[1] * cls.CELL_M)

    @staticmethod
    def _line(first, last):
        x0, y0 = first
        x1, y1 = last
        dx, dy = abs(x1 - x0), abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        error = dx - dy
        cells = []
        while True:
            cells.append((x0, y0))
            if x0 == x1 and y0 == y1:
                return cells
            doubled = 2 * error
            if doubled > -dy:
                error -= dy
                x0 += sx
            if doubled < dx:
                error += dx
                y0 += sy

    def integrate(self, scan, position, yaw, now):
        """Integrate every fourth bearing; None means no return to max range."""
        if scan is None or position is None or yaw is None:
            return False
        if self.last_integrated is not None and now - self.last_integrated < 0.12:
            return False
        self.last_integrated = now
        origin = self._cell(position)
        # Webots yaw defines forward as (-sin(yaw), -cos(yaw)); positive
        # LiDAR indices turn clockwise, toward the robot's right.
        fx, fz = -math.sin(yaw), -math.cos(yaw)
        rx, rz = math.cos(yaw), -math.sin(yaw)
        count = len(scan)
        if not count:
            return False
        for index in range(0, count, 4):
            measured = scan[index]
            hit = measured is not None and self.MIN_HIT_M < measured < 0.98
            distance = min(float(measured), self.MAX_RANGE_M) if measured is not None else self.MAX_RANGE_M
            if distance <= self.MIN_HIT_M:
                continue
            angle = 2.0 * math.pi * index / count
            dx = fx * math.cos(angle) + rx * math.sin(angle)
            dz = fz * math.cos(angle) + rz * math.sin(angle)
            end_distance = max(self.MIN_HIT_M, distance - (0.012 if hit else 0.0))
            endpoint = self._cell((position[0] + dx * end_distance,
                                   position[1] + dz * end_distance))
            ray = self._line(origin, endpoint)
            for cell in (ray[1:-1] if hit else ray[1:]):
                self.occupancy[cell] = max(-8, self.occupancy.get(cell, 0) - 1)
            if hit:
                hit_cell = self._cell((position[0] + dx * distance,
                                       position[1] + dz * distance))
                # A fresh endpoint must override stale free evidence from an
                # older viewpoint; otherwise an obstacle might need many scans
                # to become occupied after the robot changes position.
                self.occupancy[hit_cell] = min(
                    12, max(0, self.occupancy.get(hit_cell, 0)) + 3)
        return True

    def integrate_distance_sensors(self, readings, position, yaw):
        """Fuse v10 ToF rays using their exact custom_robot.proto origins."""
        if readings is None or position is None or yaw is None:
            return
        fx, fz = -math.sin(yaw), -math.cos(yaw)
        rx, rz = math.cos(yaw), -math.sin(yaw)
        lx, lz = -rx, -rz
        # v10 JSON positions are millimetres: front at z=-37 mm, side at
        # x=+/-37 mm, with paired side sensors at z=+/-11 mm. The naming in
        # sensors.py already maps these into robot-relative left/right.
        # (sensor key, forward offset, left offset, direction x/y)
        beams = (
            ("front_left", 0.037, 0.011, fx, fz),
            ("front_right", 0.037, -0.011, fx, fz),
            ("left_front", 0.011, 0.037, lx, lz),
            ("left_rear", -0.011, 0.037, lx, lz),
            ("right_front", 0.011, -0.037, rx, rz),
            ("right_rear", -0.011, -0.037, rx, rz),
            ("back", -0.037, 0.0, -fx, -fz),
        )
        for key, forward_offset, left_offset, dx, dz in beams:
            distance = readings.get(key)
            if distance is None or distance < 0.0 or distance >= 0.75:
                continue
            origin = (position[0] + fx * forward_offset + lx * left_offset,
                      position[1] + fz * forward_offset + lz * left_offset)
            start_cell = self._cell(origin)
            end_distance = max(0.0, distance - 0.008)
            endpoint = self._cell((origin[0] + dx * end_distance,
                                   origin[1] + dz * end_distance))
            cells = self._line(start_cell, endpoint)
            for cell in cells[1:-1]:
                self.occupancy[cell] = max(-8, self.occupancy.get(cell, 0) - 1)
            if distance < 0.75:
                hit = self._cell((origin[0] + dx * distance,
                                  origin[1] + dz * distance))
                self.occupancy[hit] = min(12, max(0, self.occupancy.get(hit, 0)) + 3)

    def _blocked_cells(self, bounds=None):
        radius = int(math.ceil(self.ROBOT_CLEARANCE_M / self.CELL_M))
        offsets = []
        for dx in range(-radius, radius + 1):
            for dy in range(-radius, radius + 1):
                if math.hypot(dx, dy) * self.CELL_M <= self.ROBOT_CLEARANCE_M:
                    offsets.append((dx, dy))
        blocked = set()
        for (x, y), value in self.occupancy.items():
            if value < self.HIT_THRESHOLD:
                continue
            if bounds is not None and not (bounds[0] <= x <= bounds[1]
                                           and bounds[2] <= y <= bounds[3]):
                continue
            blocked.update((x + dx, y + dy) for dx, dy in offsets)
        return blocked

    def is_blocked(self, point):
        return self._cell(point) in self._blocked_cells()

    @staticmethod
    def _heuristic(first, last):
        dx, dy = abs(first[0] - last[0]), abs(first[1] - last[1])
        return max(dx, dy) + (1.414 - 1.0) * min(dx, dy)

    def goal_candidates(self, start, target):
        """Order safe endpoints by distance to the expected tile center."""
        blocked = self._blocked_cells()
        start_cell = self._cell(start)
        target_cell = self._cell(target)
        candidates = [target_cell]
        radius = int(math.floor(0.045 / self.CELL_M))
        for ring in range(1, radius + 1):
            for dx in range(-ring, ring + 1):
                for dy in range(-ring, ring + 1):
                    if max(abs(dx), abs(dy)) != ring:
                        continue
                    candidate = (target_cell[0] + dx, target_cell[1] + dy)
                    if math.hypot(dx, dy) * self.CELL_M <= 0.045:
                        candidates.append(candidate)
        candidates = [cell for cell in candidates if cell not in blocked]
        candidates.sort(key=lambda cell: (math.hypot(cell[0] - target_cell[0],
                                                       cell[1] - target_cell[1]),
                                          self._heuristic(start_cell, cell)))
        return candidates

    def choose_goal(self, start, target):
        """Use the expected center when clear, otherwise a nearby safe point."""
        candidates = self.goal_candidates(start, target)
        return candidates[0] if candidates else None

    def plan_near_target(self, start, target):
        """Find a route to the closest reachable point within 4.5 cm of center."""
        candidates = self.goal_candidates(start, target)
        for candidate in candidates[:8]:
            path = self.plan(start, candidate)
            if path:
                return candidate, path
        return None, None

    def plan(self, start, goal_cell):
        """A* only through observed-clear space; inflated hits are forbidden."""
        if start is None or goal_cell is None:
            return None
        start_cell = self._cell(start)
        margin = int(math.ceil(0.65 / self.CELL_M))
        bounds = (min(start_cell[0], goal_cell[0]) - margin,
                  max(start_cell[0], goal_cell[0]) + margin,
                  min(start_cell[1], goal_cell[1]) - margin,
                  max(start_cell[1], goal_cell[1]) + margin)
        blocked = self._blocked_cells(bounds)
        if start_cell in blocked:
            # The robot's own footprint can overlap an endpoint due to GPS and
            # sensor offsets. Permit only the starting cell as the escape node.
            blocked.discard(start_cell)
        if goal_cell in blocked:
            return None
        frontier = [(0.0, 0.0, start_cell)]
        costs = {start_cell: 0.0}
        previous = {start_cell: None}
        expanded = 0
        while frontier and expanded < self.MAX_EXPANSIONS:
            _, cost, current = heapq.heappop(frontier)
            if current == goal_cell:
                break
            if cost != costs.get(current):
                continue
            expanded += 1
            for dx, dy, step_cost in self.NEIGHBORS:
                neighbor = (current[0] + dx, current[1] + dy)
                if not (bounds[0] <= neighbor[0] <= bounds[1]
                        and bounds[2] <= neighbor[1] <= bounds[3]):
                    continue
                if neighbor in blocked:
                    continue
                # Unknown cells are not proof that the chassis fits. Only
                # cells cleared by an actual LiDAR/ToF ray may form a bypass.
                # The start is the sole exception to let the robot leave its
                # own occupied/noisy sensor footprint.
                if neighbor != start_cell and self.occupancy.get(neighbor, 0) > -1:
                    continue
                # Prevent diagonal corner cutting through two adjacent walls.
                if dx and dy and ((current[0] + dx, current[1]) in blocked
                                  or (current[0], current[1] + dy) in blocked):
                    continue
                if dx and dy:
                    side_a = (current[0] + dx, current[1])
                    side_b = (current[0], current[1] + dy)
                    if (side_a != start_cell and self.occupancy.get(side_a, 0) > -1
                            or side_b != start_cell and self.occupancy.get(side_b, 0) > -1):
                        continue
                next_cost = cost + step_cost
                if next_cost >= costs.get(neighbor, float("inf")):
                    continue
                costs[neighbor] = next_cost
                previous[neighbor] = current
                estimate = next_cost + self._heuristic(neighbor, goal_cell)
                heapq.heappush(frontier, (estimate, next_cost, neighbor))
        if goal_cell not in previous:
            return None
        path = []
        cell = goal_cell
        while cell is not None:
            path.append(cell)
            cell = previous[cell]
        path.reverse()
        return path

    def waypoint(self, start, path, lookahead_m=0.10):
        """Choose a smoothed point ahead along the safe A* route."""
        if not path:
            return None
        blocked = self._blocked_cells()
        start_cell = self._cell(start)
        chosen = path[min(len(path) - 1, max(1, int(lookahead_m / self.CELL_M)))]
        for index in range(len(path) - 1, 0, -1):
            candidate = path[index]
            cells = self._line(start_cell, candidate)
            if all(cell not in blocked for cell in cells[1:]):
                chosen = candidate
                break
        return self._point(chosen)


