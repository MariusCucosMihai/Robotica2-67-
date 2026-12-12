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
        self.wall_tokens = defaultdict(set)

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
                "wall_tokens": {direction: "".join(sorted(codes))
                                for (token_tile, direction), codes in self.wall_tokens.items()
                                if token_tile == tile},
                "visited": tile in self.visited,
            })
        return {"tiles": result, "current": list(current_tile) if current_tile else None}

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
            # A wall occupies the complete tile edge; open edges remain 0.
            for direction, cells in {
                "north": ((r, cc) for cc in range(c, c + 5)),
                "south": ((r + 4, cc) for cc in range(c, c + 5)),
                "west": ((rr, c) for rr in range(r, r + 5)),
                "east": ((rr, c + 4) for rr in range(r, r + 5)),
            }.items():
                if self.edges[tile][direction] == "wall":
                    for rr, cc in cells:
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

