"""Frontier selection on the observed tile graph; contains no wall following."""

from collections import deque

from config import EXIT_PRIORITY
from localization import DIRECTIONS, VECTORS


class FrontierNavigator:
    def __init__(self, maze_map):
        self.maze_map = maze_map
        self.blocked = set()

    def _bfs(self, start):
        queue = deque([start])
        previous = {start: None}
        while queue:
            tile = queue.popleft()
            for neighbor, _ in self.maze_map.open_neighbors(tile):
                if (tile, neighbor) not in self.blocked and neighbor in self.maze_map.visited and neighbor not in previous:
                    previous[neighbor] = tile
                    queue.append(neighbor)
        return previous

    def next_direction(self, current_tile, heading):
        """Return an exit now, or the first backtrack step toward a frontier."""
        previous = self._bfs(current_tile)
        relative_offsets = {"front": 0, "right": 1, "back": 2, "left": -1}
        preference = [DIRECTIONS[(DIRECTIONS.index(heading) + relative_offsets[relative]) % 4]
                      for relative in EXIT_PRIORITY]

        for tile in previous:
            for direction in preference:
                neighbor = self._neighbor(tile, direction)
                if (neighbor in self.maze_map.visited or (tile, neighbor) in self.blocked
                        or self.maze_map.terrain.get(neighbor) == "hole"
                        or self.maze_map.edge(tile, direction) in ("wall", "hole")):
                    continue
                if tile == current_tile:
                    return direction
                return self.route_to(tile, current_tile)[0]
        return None

    def route_to(self, destination, current_tile):
        """Return shortest confirmed-open route from current tile to destination."""
        previous = self._bfs(current_tile)
        if destination not in previous:
            return None
        path = []
        tile = destination
        while tile != current_tile:
            parent = previous[tile]
            for direction in DIRECTIONS:
                if self._neighbor(parent, direction) == tile:
                    path.append(direction)
                    break
            tile = parent
        path.reverse()
        return path

    @staticmethod
    def _neighbor(tile, direction):
        dx, dy = VECTORS[direction]
        return tile[0] + dx, tile[1] + dy



class MatchClock:
    """Convert both supervisor deadlines into remaining simulation seconds."""
    def __init__(self):
        self.anchor = None
        self.rate = 1.
        self.windows = deque(maxlen=3)

    def remaining(self, now, sim, real):
        if self.anchor is None:
            self.anchor = now,real
        start,budget = self.anchor
        elapsed = budget-real
        if elapsed >= 8:
            measured = min(1., (now-start)/elapsed)
            self.windows.append(measured)
            # Ignore a single freeze while there is still ample wall time.
            # Two slow intervals change the forecast. Close to the real
            # deadline always use the slower of recent and sustained speed.
            sustained = sorted(self.windows)[len(self.windows)//2]
            self.rate = sustained if real>60 else min(measured,sustained)
            self.anchor = now,real
        estimate = real*self.rate
        # A long host pause may advance just one sensor frame. Keep
        # sampling for recovery while at least two minutes remain. Never
        # extend either actual deadline, even during startup.
        if real>120:
            estimate = max(estimate, 18.)
        return max(0.,min(sim,real,estimate))
