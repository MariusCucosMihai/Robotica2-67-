"""Tile map whose edges stay unknown until a sensor observes them."""

from collections import defaultdict

from config import OPEN_DISTANCE_M, WALL_DISTANCE_M
from localization import DIRECTIONS, VECTORS


OPPOSITE = {"north": "south", "east": "west", "south": "north", "west": "east"}


class MazeMap:
    def __init__(self):
        self.visited = set()
        self.terrain = defaultdict(lambda: "unknown")
        self.edges = defaultdict(lambda: {direction: "unknown" for direction in DIRECTIONS})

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
            state = self.classify(readings[view])
            if state == "unknown":
                continue
            direction = relative_to_map[view]
            self.set_edge(tile, direction, state)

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
            if self.edges[tile][direction] == "open":
                dx, dy = VECTORS[direction]
                result.append(((tile[0] + dx, tile[1] + dy), direction))
        return result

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
                "visited": tile in self.visited,
            })
        return {"tiles": result, "current": list(current_tile) if current_tile else None}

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
                    "contact tile": "C", "unknown": "?",
                }
                mark = "@" if tile == current_tile else symbols.get(self.terrain[tile], ".")
                body += west + " " + mark + " " + east
            rows.extend((north + "+", body))

        bottom = ""
        for x in range(min_x, max_x + 1):
            bottom += "+" + edge_mark(self.edges[(x, min_y)]["south"])
        rows.append(bottom + "+")
        return "\n".join(rows)

