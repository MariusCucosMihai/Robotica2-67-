"""Tile map whose edges stay unknown until a sensor observes them."""

from collections import defaultdict
import math
from planner import BEAMS
from config import IR_GAIN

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
        self.offset_tokens = {}
        self.wall_hits = defaultdict(set)
        self.surface = defaultdict(set)
        self.clear_centres = set()
        self.freeform = set()
        self.gateway_from = {}
        self.region_known = {(0,0)}

    def enter_region(self, previous, tile):
        """Track Area 4 using observed passage crossings, including reversals."""
        portals = ("green passage","red passage","orange passage")
        if self.terrain.get(tile) in portals:
            # A T-junction can have multiple exits on one side. Preserve
            # the original approach even after a dead-end excursion.
            self.gateway_from.setdefault(tile, previous)
            self.freeform.discard(tile)
            return
        if tile in self.region_known:
            return
        self.region_known.add(tile)
        if self.terrain.get(tile) in ("blue passage","yellow passage","purple passage"):
            return
        if self.terrain.get(previous) in portals:
            entry = self.gateway_from.get(previous)
            if entry is None:
                return
            inside = (entry in self.freeform) != (entry != tile)
        else:
            inside = previous in self.freeform
        if inside:
            self.freeform.add(tile)

    def trace_walls(self, position, angle, readings):
        """Collect half-wall evidence separately from navigation decisions."""
        tx,ty = (round(value/.12) for value in position)
        if math.hypot(position[0]-.12*tx,position[1]-.12*ty)<.017:
            self.clear_centres.add((tx,ty))
        quarter = round(angle/(math.pi/2))
        if abs(angle-quarter*math.pi/2) > .10:
            return
        for name,(turn,offset) in BEAMS.items():
            raw = readings.get(name)
            if raw is None or raw >= .39:
                continue
            ray = angle+turn*math.pi/2
            sn,cs = math.sin(ray),math.cos(ray)
            d = .037 + raw/IR_GAIN
            x = position[0]+sn*d+cs*offset
            y = position[1]+cs*d-sn*offset
            # Quantize independent points to 2 mm. Keep mapping evidence
            # separate from the live collision buffer and the tile graph.
            if .016<raw<.24:
                self.surface[round(x/.12),round(y/.12)].add((round(x*500),round(y*500)))
            vertical = (quarter+turn)%2
            normal,along = (x,y) if vertical else (y,x)
            line = round(normal/.06)
            if abs(normal-line*.06)>.011:
                continue
            section = math.floor(along/.06)
            # Ignore junctions. Require hits at distinct points along a span.
            mm = round((along-section*.06)*1000)
            if 8<=mm<=52:
                self.wall_hits[vertical,line,section].add(mm)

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
        # movement-time IR collision may explicitly close it with force=True.
        if current == "open" and state == "wall" and not force:
            return
        self.edges[tile][direction] = state
        self.edges[neighbor][OPPOSITE[direction]] = state
        if state == "open":
            # The neighbouring tile is reachable but not considered observed
            # until the robot actually arrives and reads its sensors.
            self.edges[neighbor]

    def reconsider_wall(self, tile, direction, front):
        """Correct a side observation only with two clear head-on beams."""
        other = self.neighbor(tile, direction)
        if (min(front) <= .16 or self.edge(tile, direction) != "wall"
                or other in self.visited or self.terrain.get(other) == "hole"):
            return False
        self.set_edge(tile, direction, "unknown", force=True)
        for key in ((tile,direction), (other,OPPOSITE[direction])):
            self.wall_segments[key].difference_update((1,2,3))
        return True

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
                # The two forward IRs are parallel and laterally separated.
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

    @staticmethod
    def neighbor(tile, direction):
        dx, dy = VECTORS[direction]
        return tile[0] + dx, tile[1] + dy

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
                "wall_segments": {direction: sorted(indices)
                                  for (segment_tile, direction), indices in self.wall_segments.items()
                                  if segment_tile == tile},
                "wall_tokens": {direction: "".join(sorted(codes))
                                for (token_tile, direction), codes in self.wall_tokens.items()
                                if token_tile == tile},
                "visited": tile in self.visited,
            })
        return {"tiles": result, "current": list(current_tile) if current_tile else None}

    def features(self):
        """Infer quarter arcs and box corners from compact IR point clouds."""
        curves, boxes = set(),set()
        for tile, points in self.surface.items():
            if len(points)<12 or tile in self.freeform:
                continue
            tx,ty = tile
            local = [(2*x-120*tx,2*y-120*ty) for x,y in points]
            # Require both planar faces of a box, well away from every
            # grid wall. Single partial walls cannot establish a box.
            planes = [defaultdict(set),defaultdict(set)]
            for x,y in local:
                for axis,(n,t) in enumerate(((x,y),(y,x))):
                    if 15<=abs(n)<=44 and abs(t)<48:
                        planes[axis][round(n/4)*4].add(t)
            lines = [[(n,span) for n,span in plane.items()
                      if len(span)>=9 and max(span)-min(span)>=24]
                     for plane in planes]
            for x,ys in lines[0]:
                for y,xs in lines[1]:
                    if (min(abs(x-min(xs)),abs(x-max(xs)))<=5
                            and min(abs(y-min(ys)),abs(y-max(ys)))<=5):
                        boxes.add(tile)
            # A 60 mm arc has two surfaces at 55 and 65 mm. Require
            # support across the arc, including its non-grid middle.
            for sx in (-1,1):
                for sy in (-1,1):
                    quadrant = [(sx*x,sy*y) for x,y in local if sx*x>0 and sy*y>0]
                    if len(quadrant)<12:
                        continue
                    for a,b in ((0,0),(0,60),(60,0),(60,60)):
                        for radius in (55,65):
                            hits = [(abs(x-a),abs(y-b)) for x,y in quadrant
                                    if abs(math.hypot(x-a,y-b)-radius)<=2.5]
                            if len(hits)<12:
                                continue
                            bins = {int(math.degrees(math.atan2(y,x))//10) for x,y in hits}
                            if len(bins)>=6 and {3,4,5}<=bins:
                                # Quarter-grid indices relative to start.
                                cx,cy = tx*4+sx*(a//30),ty*4+sy*(b//30)
                                curves.add((cx,cy,sx if not a else -sx,sy if not b else -sy))
        return curves, boxes

    def confirmed_freeform(self):
        """Keep measured walls where a second passage contradicts Area 4."""
        confirmed = self.freeform.copy()
        outside = ("blue passage", "yellow passage", "purple passage")
        pending = [tile for tile in confirmed
                   if any(self.terrain.get(other) in outside
                          for other, _ in self.open_neighbors(tile))]
        while pending:
            tile = pending.pop()
            if tile in confirmed:
                confirmed.remove(tile)
                pending.extend(other for other, _ in self.open_neighbors(tile)
                               if other in confirmed)
        return confirmed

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
                    if matrix[rr][cc] == "0":
                        matrix[rr][cc] = "1"
                token_codes = self.wall_tokens.get((tile, direction), set())
                if token_codes:
                    token_cell = {
                        "north": (r, c + 2), "south": (r + 4, c + 2),
                        "west": (r + 2, c), "east": (r + 2, c + 4),
                    }[direction]
                    rr,cc = token_cell
                    old = matrix[rr][cc]
                    matrix[rr][cc] = ("" if old in ("0","1") else old)+"".join(sorted(token_codes))
            code = {"hole": "2", "swamp": "3", "checkpoint": "4", "contact": "k",
                    "start": "5", "obstacle": "x", "blue passage": "b",
                    "yellow passage": "y", "green passage": "g",
                    "purple passage": "p", "orange passage": "o",
                    "red passage": "r"}.get(self.terrain[tile])
            if code:
                for rr in (r + 1, r + 3):
                    for cc in (c + 1, c + 3):
                        matrix[rr][cc] = code
        for (vertical,line,section),hits in self.wall_hits.items():
            if len(hits)<3 or max(hits)-min(hits)<12:
                continue
            for i in range(3):
                x,y = 2*line,2*section+i
                if not vertical:
                    x,y = y,x
                rr,cc = max_y*4+2-y,x-min_x*4+2
                if 0<=rr<rows and 0<=cc<cols and matrix[rr][cc]=="0":
                    matrix[rr][cc] = "1"
        curves,boxes = self.features()
        for x,y in boxes & mapped_tiles:
            # A visit at the centre contradicts an inferred central box.
            # Offset-only sightings on unclassified flooring are ambiguous.
            if (x,y) not in self.clear_centres and self.terrain.get((x,y))=="floor":
                for u in (1,3):
                    for v in (1,3):
                        matrix[4*(max_y-y)+u][4*(x-min_x)+v] = "x"
        for x,y,sx,sy in curves:
            # The two legs meet at a zero-valued curved vertex.
            for i,j in ((2,0),(2,1),(2,2),(1,2),(0,2)):
                rr,cc = max_y*4+2-y-j*sy,x+i*sx-min_x*4+2
                if 0<=rr<rows and 0<=cc<cols and matrix[rr][cc] in ("0","1"):
                    matrix[rr][cc] = "0" if i==j else "1"
        for (x,y,direction),token in self.offset_tokens.items():
            rr,cc = max_y*4+2-y,x-min_x*4+2
            if 0<=rr<rows and 0<=cc<cols:
                old = matrix[rr][cc]
                matrix[rr][cc] = token if old in ("0","1") else old+token
        # Section 5.6.10c includes the border of Area 4. Only mask
        # positions entered via a known passage, never an inferred rectangle.
        for x,y in self.confirmed_freeform():
            if (x,y) in mapped_tiles:
                r,c = (max_y-y)*4,(x-min_x)*4
                for row in matrix[r:r+5]:
                    row[c:c+5] = ["*"]*5
        return matrix

