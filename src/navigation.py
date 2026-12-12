"""Frontier selection on the observed tile graph; contains no wall following."""

from collections import deque

from config import EXIT_PRIORITY
from localization import DIRECTIONS, VECTORS


class FrontierNavigator:
    def __init__(self, maze_map):
        self.maze_map = maze_map

    def _bfs(self, start):
        queue = deque([start])
        previous = {start: None}
        while queue:
            tile = queue.popleft()
            for neighbor, _ in self.maze_map.open_neighbors(tile):
                if neighbor in self.maze_map.visited and neighbor not in previous:
                    previous[neighbor] = tile
                    queue.append(neighbor)
        return previous

    def next_direction(self, current_tile, heading):
        """Return an exit now, or the first backtrack step toward a frontier."""
        previous = self._bfs(current_tile)
        relative_offsets = {"front": 0, "right": 1, "back": 2, "left": -1}
        preference = [DIRECTIONS[(DIRECTIONS.index(heading) + relative_offsets[relative]) % 4]
                      for relative in EXIT_PRIORITY]

        # Explore a directly observed open edge leading to an unvisited tile.
        for direction in preference:
            neighbor = self._neighbor(current_tile, direction)
            if (self.maze_map.edge(current_tile, direction) in ("open", "unknown")
                    and not self.maze_map.transition_blocked(current_tile, direction)
                    and neighbor not in self.maze_map.visited):
                return direction

        # Otherwise find the closest previously visited tile with an
        # unexplored open exit, then take the first BFS step toward it.
        frontier = None
        # `previous` contains only the connected visited component.  Check
        # every visited tile as a fallback too: a noisy/unknown reciprocal
        # edge must not make the controller report that the maze is complete.
        candidates = list(previous)
        candidates.extend(tile for tile in self.maze_map.visited
                          if tile not in previous)
        for tile in candidates:
            if any(self.maze_map.edge(tile, direction) in ("open", "unknown")
                   and not self.maze_map.transition_blocked(tile, direction)
                   and self._neighbor(tile, direction) not in self.maze_map.visited
                   for direction in DIRECTIONS):
                frontier = tile
                break
        if frontier is None:
            return None
        if frontier == current_tile:
            for direction in preference:
                neighbor = self._neighbor(current_tile, direction)
                if (self.maze_map.edge(current_tile, direction) in ("open", "unknown")
                        and not self.maze_map.transition_blocked(current_tile, direction)
                        and neighbor not in self.maze_map.visited):
                    return direction
            return None

        if frontier not in previous:
            # There is no confirmed open route to this candidate yet.  Do not
            # manufacture a move; the current tile will be rescanned and the
            # direct/unknown branch above will decide safely.
            return None
        step = frontier
        while previous[step] != current_tile:
            step = previous[step]
        for direction in DIRECTIONS:
            if self._neighbor(current_tile, direction) == step:
                return direction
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

