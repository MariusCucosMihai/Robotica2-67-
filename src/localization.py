"""Discrete tile pose plus GPS distance checks for one-tile movements."""

import math

from config import TILE_SIZE_M


# Cardinal directions are in the map's local frame. Initial facing is north;
# only relative turns are needed for exploration of an unknown maze.
DIRECTIONS = ("north", "east", "south", "west")
VECTORS = {"north": (0, 1), "east": (1, 0), "south": (0, -1), "west": (-1, 0)}


class TilePose:
    def __init__(self, initial_gps_position):
        self.tile = (0, 0)
        self.heading_index = 0
        self.start_center = initial_gps_position
        self.move_start = initial_gps_position
        self.centers = {(0, 0): initial_gps_position}

    @property
    def heading(self):
        return DIRECTIONS[self.heading_index]

    def relative_direction(self, relative):
        offsets = {"front": 0, "right": 1, "back": 2, "left": -1}
        return DIRECTIONS[(self.heading_index + offsets[relative]) % 4]

    def turned(self, left):
        self.heading_index = (self.heading_index + (-1 if left else 1)) % 4

    def begin_move(self, gps_position):
        if gps_position is None:
            raise RuntimeError("GPS position unavailable before tile movement")
        self.move_start = gps_position

    @property
    def current_center(self):
        return self.centers.get(self.tile, self.move_start)

    def register_center(self, gps_position):
        if gps_position is not None:
            self.centers[self.tile] = gps_position

    def expected_center(self, tile=None):
        """Absolute grid center, anchored once to the measured start pose."""
        tile = self.tile if tile is None else tile
        # Map east/north axes rotate with the robot's initial yaw. GPS yaw=0
        # points along -z; positive yaw turns left.
        yaw = getattr(self, "start_yaw", 0.0)
        east_x, east_z = math.cos(yaw), -math.sin(yaw)
        north_x, north_z = -math.sin(yaw), -math.cos(yaw)
        return (self.start_center[0] + TILE_SIZE_M * (tile[0] * east_x + tile[1] * north_x),
                self.start_center[1] + TILE_SIZE_M * (tile[0] * east_z + tile[1] * north_z))

    def tile_local_offset(self, gps_position, tile=None):
        """Return east/north metres from a tile centre in the map frame."""
        if gps_position is None:
            return 0.0, 0.0
        tile = self.tile if tile is None else tile
        center = self.expected_center(tile)
        dx, dz = gps_position[0] - center[0], gps_position[1] - center[1]
        yaw = getattr(self, "start_yaw", 0.0)
        east = (math.cos(yaw), -math.sin(yaw))
        north = (-math.sin(yaw), -math.cos(yaw))
        return dx * east[0] + dz * east[1], dx * north[0] + dz * north[1]

    def moved_distance(self, gps_position):
        if self.move_start is None or gps_position is None:
            return 0.0
        dx = gps_position[0] - self.move_start[0]
        dz = gps_position[1] - self.move_start[1]
        return (dx * dx + dz * dz) ** 0.5

    def movement_complete(self, gps_position):
        return self.moved_distance(gps_position) >= TILE_SIZE_M

    def advance_tile(self):
        dx, dy = VECTORS[self.heading]
        self.tile = (self.tile[0] + dx, self.tile[1] + dy)

