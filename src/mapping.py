"""Tile map whose edges stay unknown until a sensor observes them."""

from collections import defaultdict

from config import OPEN_DISTANCE_M, TILE_SIZE_M, WALL_DISTANCE_M
from localization import DIRECTIONS, VECTORS


OPPOSITE = {"north": "south", "east": "west", "south": "north", "west": "east"}


class MazeMap:
    def __init__(self):
        self.visited = set()
        self.terrain = defaultdict(lambda: "unknown")
        self.edges = defaultdict(lambda: {direction: "unknown" for direction in DIRECTIONS})
        # Navigation edges answer whether a tile transition is safe. Geometry
        # is stored separately as the five quarter-grid wall samples on each
        # side, so a blocked transition never paints an entire side by itself.
        self.wall_segments = defaultdict(set)
        self.wall_tokens = defaultdict(set)
        # A failed traversal is navigation evidence, not proof of a physical
        # wall. Keep it separate so frontier search avoids the passage without
        # drawing a false full edge in the official scoring matrix.
        self.blocked_transitions = {}

    @staticmethod
    def classify(distance):
        if distance is None:
            return "unknown"
        if distance <= WALL_DISTANCE_M:
            return "wall"
        if distance >= OPEN_DISTANCE_M:
            return "open"
        return "unknown"

    def observe(self, tile, heading, readings):
        self.visited.add(tile)
        relative = ("front", "right", "back", "left")
        relative_to_map = {
            "front": heading,
            "right": DIRECTIONS[(DIRECTIONS.index(heading) + 1) % 4],
            "back": OPPOSITE[heading],
            "left": DIRECTIONS[(DIRECTIONS.index(heading) - 1) % 4],
        }
        for view in relative:
            direction = relative_to_map[view]
            if view == "front":
                first, second = readings.get("front_left"), readings.get("front_right")
                if first is None or second is None:
                    state = "unknown"
                elif first <= WALL_DISTANCE_M and second <= WALL_DISTANCE_M:
                    # The parallel ToFs span the chassis width. A return from
                    # only one beam is a half-wall/partial obstruction, not a
                    # closed tile edge.
                    state = "wall" if abs(first - second) <= 0.045 else "unknown"
                elif first >= OPEN_DISTANCE_M or second >= OPEN_DISTANCE_M:
                    state = "open"
                else:
                    state = "unknown"
            elif view in ("left", "right"):
                first_key, second_key = (("left_front", "left_rear") if view == "left"
                                         else ("right_front", "right_rear"))
                first, second = readings.get(first_key), readings.get(second_key)
                if first is None or second is None:
                    state = "unknown"
                elif first <= WALL_DISTANCE_M and second <= WALL_DISTANCE_M:
                    state = "wall"
                elif first >= OPEN_DISTANCE_M and second >= OPEN_DISTANCE_M:
                    state = "open"
                else:
                    # A single/partial return along a side is not a full tile
                    # wall. Leave the transition explorable and let the local
                    # footprint planner validate a crossing if selected.
                    state = "unknown"
            else:
                state = self.classify(readings[view])
            if state == "unknown":
                if view in ("left", "right") and self.edges[tile][direction] == "wall":
                    first_key, second_key = (("left_front", "left_rear") if view == "left"
                                             else ("right_front", "right_rear"))
                    side_returns = (readings.get(first_key), readings.get(second_key))
                    if any(value is not None and value > WALL_DISTANCE_M
                           for value in side_returns):
                        # Do not let an old wall classification hide a side
                        # opening after the robot's settled re-scan.
                        self.set_edge(tile, direction, "unknown", force=True)
                continue
            force = (view in ("left", "right") and state == "open"
                     and self.edges[tile][direction] == "wall")
            self.set_edge(tile, direction, state, force=force)

    def set_edge(self, tile, direction, state, force=False):
        dx, dy = VECTORS[direction]
        neighbor = (tile[0] + dx, tile[1] + dy)
        # A confirmed hazard is monotonic.  Sensor noise after the robot
        # backs away must not turn a wall or hole back into an open exit.
        current = self.edges[tile][direction]
        if current in ("hole", "wall") and state != current and not force:
            return
        # Once an exit has been confirmed open, a later noisy side/corner
        # reading must not erase the only route to an unexplored tile. A
        # movement-time ToF collision may explicitly close it with force=True.
        if current == "open" and state == "wall" and not force:
            return
        self.edges[tile][direction] = state
        self.edges[neighbor][OPPOSITE[direction]] = state
        if state == "open":
            # The neighbouring tile is reachable but not considered observed
            # until the robot actually arrives and reads its sensors.
            self.edges[neighbor]

    def set_terrain(self, tile, terrain):
        self.terrain[tile] = terrain

    def record_wall_segment(self, tile, direction, index):
        if direction not in DIRECTIONS or not 0 <= index <= 4:
            return
        self.wall_segments[(tile, direction)].add(int(index))

    def record_sensor_geometry(self, tile, heading, readings, position, pose):
        """Project close cardinal sensor returns onto quarter-edge samples."""
        if position is None:
            return
        directions = {
            "front_left": heading, "front_right": heading,
            "left_front": pose.relative_direction("left"),
            "left_rear": pose.relative_direction("left"),
            "right_front": pose.relative_direction("right"),
            "right_rear": pose.relative_direction("right"),
            "back": pose.relative_direction("back"),
        }
        for sensor, direction in directions.items():
            distance = readings.get(sensor)
            if distance is None or distance > WALL_DISTANCE_M:
                continue
            offset_east, offset_north = pose.tile_local_offset(position, tile)
            # Horizontal edges are divided left-to-right; vertical edges
            # bottom-to-top. The fifth sample is the far endpoint vertex.
            along = offset_east if direction in ("north", "south") else offset_north
            index = round((along + TILE_SIZE_M / 2) / (TILE_SIZE_M / 4))
            if sensor in ("front_left", "front_right"):
                # The two forward ToFs are parallel and laterally separated.
                # Preserve which quarter of the edge saw the wall instead of
                # collapsing an asymmetric return onto a complete edge.
                dx, dy = VECTORS[heading]
                left_vector = (-dy, dx)
                edge_axis = (1, 0) if direction in ("north", "south") else (0, 1)
                left_is_positive = left_vector[0] * edge_axis[0] + left_vector[1] * edge_axis[1] > 0
                if sensor == "front_left":
                    index = 3 if left_is_positive else 1
                else:
                    index = 1 if left_is_positive else 3
            self.record_wall_segment(tile, direction, max(0, min(4, index)))

            if sensor in ("front_left", "front_right"):
                other = readings.get("front_right" if sensor == "front_left"
                                     else "front_left")
                if (distance <= WALL_DISTANCE_M
                        and (other is None or other >= OPEN_DISTANCE_M)):
                    # The parallel rays disagree: represent the observed
                    # half-edge, including its endpoint and centre vertex.
                    half = range(0, 3) if index < 2 else range(2, 5)
                    for segment in half:
                        self.record_wall_segment(tile, direction, segment)

        front_left = readings.get("front_left")
        front_right = readings.get("front_right")
        if (front_left is not None and front_right is not None
                and front_left <= WALL_DISTANCE_M and front_right <= WALL_DISTANCE_M):
            # Both parallel rays see the wall: retain the middle sample too.
            self.record_wall_segment(tile, heading, 2)

    def add_wall_token(self, tile, direction, code):
        """Record a confirmed token on a cardinal wall of a tile."""
        if code not in {"H", "S", "U", "F", "P", "C", "O"}:
            return False
        self.wall_tokens[(tile, direction)].add(code)
        return True

    @staticmethod
    def neighbor(tile, direction):
        dx, dy = VECTORS[direction]
        return tile[0] + dx, tile[1] + dy

    def set_hole_ahead(self, tile, direction):
        hole_tile = self.neighbor(tile, direction)
        self.set_terrain(hole_tile, "hole")
        self.set_edge(tile, direction, "hole")

    def open_neighbors(self, tile):
        result = []
        for direction in DIRECTIONS:
            if (self.edges[tile][direction] == "open"
                    and not self.transition_blocked(tile, direction)):
                dx, dy = VECTORS[direction]
                result.append(((tile[0] + dx, tile[1] + dy), direction))
        return result

    def block_transition(self, tile, direction, reason):
        """Remember an impassable passage bidirectionally, without changing map geometry."""
        dx, dy = VECTORS[direction]
        neighbor = (tile[0] + dx, tile[1] + dy)
        self.blocked_transitions[(tile, direction)] = str(reason)
        self.blocked_transitions[(neighbor, OPPOSITE[direction])] = str(reason)

    def clear_transition_block(self, tile, direction):
        dx, dy = VECTORS[direction]
        neighbor = (tile[0] + dx, tile[1] + dy)
        self.blocked_transitions.pop((tile, direction), None)
        self.blocked_transitions.pop((neighbor, OPPOSITE[direction]), None)

    def transition_blocked(self, tile, direction):
        return (tile, direction) in self.blocked_transitions

    def edge(self, tile, direction):
        return self.edges[tile][direction]

    def snapshot(self, current_tile=None):
        """Return JSON-safe state for the browser map viewer."""
        tiles = set(self.visited) | set(self.terrain) | set(self.edges)
        result = []
        for x, y in sorted(tiles, key=lambda tile: (tile[1], tile[0])):
            tile = (x, y)
            result.append({
                "x": x,
                "y": y,
                "terrain": self.terrain[tile],
                "current": tile == current_tile,
                "edges": dict(self.edges[tile]),
                "wall_segments": {direction: sorted(indices)
                                  for (segment_tile, direction), indices in self.wall_segments.items()
                                  if segment_tile == tile},
                "wall_tokens": {direction: "".join(sorted(codes))
                                for (token_tile, direction), codes in self.wall_tokens.items()
                                if token_tile == tile},
                "visited": tile in self.visited,
            })
        blocked = [{"x": tile[0], "y": tile[1], "direction": direction,
                    "reason": reason}
                   for (tile, direction), reason in self.blocked_transitions.items()]
        return {"tiles": result, "current": list(current_tile) if current_tile else None,
                "blocked_transitions": blocked}

    def submission_matrix(self):
        """Build the official (4H+1)x(4W+1) quarter-tile map matrix."""
        if not self.visited:
            return [["5"]]
        # A hole is deliberately not visited, but it is still a scored tile.
        # Include every explicitly classified terrain tile in the map bounds
        # and matrix, otherwise a hole just beyond the explored area vanishes.
        mapped_tiles = self.visited | {
            tile for tile, terrain in self.terrain.items() if terrain != "unknown"
        }
        mapped_tiles |= {tile for tile, _ in self.wall_tokens}
        min_x = min(x for x, _ in mapped_tiles)
        max_x = max(x for x, _ in mapped_tiles)
        min_y = min(y for _, y in mapped_tiles)
        max_y = max(y for _, y in mapped_tiles)
        width, height = max_x - min_x + 1, max_y - min_y + 1
        rows, cols = 4 * height + 1, 4 * width + 1
        matrix = [["0" for _ in range(cols)] for _ in range(rows)]
        for tile in mapped_tiles:
            x, y = tile
            c, r = (x - min_x) * 4, (max_y - y) * 4
            # Draw only wall samples supported by physical sensor evidence.
            # A navigation-blocked edge alone is not evidence that all five
            # quarter-grid cells are occupied by a wall.
            for direction in DIRECTIONS:
                for index in self.wall_segments.get((tile, direction), ()):
                    if direction == "north":
                        rr, cc = r, c + index
                    elif direction == "south":
                        rr, cc = r + 4, c + index
                    elif direction == "west":
                        rr, cc = r + 4 - index, c
                    else:
                        rr, cc = r + 4 - index, c + 4
                    matrix[rr][cc] = "1"
                token_codes = self.wall_tokens.get((tile, direction), set())
                if token_codes:
                    token_cell = {
                        "north": (r, c + 2), "south": (r + 4, c + 2),
                        "west": (r + 2, c), "east": (r + 2, c + 4),
                    }[direction]
                    matrix[token_cell[0]][token_cell[1]] = "".join(sorted(token_codes))
            code = {"hole": "2", "swamp": "3", "checkpoint": "4",
                    "start": "5", "obstacle": "x", "blue passage": "b",
                    "yellow passage": "y", "green passage": "g",
                    "purple passage": "p", "orange passage": "o",
                    "red passage": "r"}.get(self.terrain[tile])
            if code:
                for rr in (r + 1, r + 3):
                    for cc in (c + 1, c + 3):
                        matrix[rr][cc] = code
        return matrix

    def render(self, current_tile):
        """Render visited tiles and their wall/open/unknown edges for debugging."""
        if not self.visited:
            return ""
        min_x = min(tile[0] for tile in self.visited)
        max_x = max(tile[0] for tile in self.visited)
        min_y = min(tile[1] for tile in self.visited)
        max_y = max(tile[1] for tile in self.visited)

        def edge_mark(state):
            return {"wall": "###", "hole": "HHH", "open": "   ", "unknown": "???"}[state]

        rows = []
        for y in range(max_y, min_y - 1, -1):
            north = ""
            body = ""
            for x in range(min_x, max_x + 1):
                tile = (x, y)
                north += "+" + edge_mark(self.edges[tile]["north"])
                west = {"wall": "#", "hole": "H", "open": " ", "unknown": "?"}[self.edges[tile]["west"]]
                east = {"wall": "#", "hole": "H", "open": " ", "unknown": "?"}[self.edges[tile]["east"]]
                symbols = {
                    "start": "S", "floor": ".", "swamp": "W", "hole": "H",
                    "blue passage": "B", "purple passage": "P", "red passage": "R",
                    "green passage": "G", "yellow passage": "Y", "orange passage": "O",
                    "unknown": "?",
                }
                mark = "@" if tile == current_tile else symbols.get(self.terrain[tile], ".")
                body += west + " " + mark + " " + east
            rows.extend((north + "+", body))

        bottom = ""
        for x in range(min_x, max_x + 1):
            bottom += "+" + edge_mark(self.edges[(x, min_y)]["south"])
        rows.append(bottom + "+")
        return "\n".join(rows)

