"""Dijkstra and A* on a four-connected grid, with the node counts reported.

A* differs from Dijkstra by one term: it orders the frontier by cost-so-far plus a
heuristic estimate of the cost left. With the Manhattan distance on a grid where a step
costs 1, that heuristic is admissible and consistent, so A* returns the same path length
as Dijkstra while expanding fewer nodes.
"""
from __future__ import annotations

import heapq


class Grid:
    def __init__(self, blocked, width: int, height: int):
        self.width = width
        self.height = height
        self.blocked = set(blocked)
        for x, y in self.blocked:
            if not (0 <= x < width and 0 <= y < height):
                raise ValueError(f"blocked cell {(x, y)} is outside the grid")

    @classmethod
    def from_strings(cls, rows):
        """'#' is a wall, '.' is open. Returns a Grid."""
        if not rows:
            raise ValueError("need at least one row")
        height = len(rows)
        width = len(rows[0])
        if any(len(row) != width for row in rows):
            raise ValueError("all rows must be the same length")
        blocked = {(x, y) for y, row in enumerate(rows) for x, ch in enumerate(row) if ch == "#"}
        return cls(blocked, width, height)

    def open(self, cell) -> bool:
        x, y = cell
        return 0 <= x < self.width and 0 <= y < self.height and cell not in self.blocked

    def neighbors(self, cell):
        x, y = cell
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            candidate = (x + dx, y + dy)
            if self.open(candidate):
                yield candidate

    def __str__(self):
        return "\n".join("".join("#" if (x, y) in self.blocked else "." for x in range(self.width))
                         for y in range(self.height))


def _manhattan(a, b) -> int:
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def dijkstra(grid: Grid, start, goal):
    """Shortest path by uniform cost search. Returns (path, cost, nodes_expanded)."""
    return _search(grid, start, goal, heuristic=lambda cell: 0)


def astar(grid: Grid, start, goal):
    """Shortest path guided by the Manhattan distance. Returns (path, cost, nodes_expanded)."""
    return _search(grid, start, goal, heuristic=lambda cell: _manhattan(cell, goal))


def _search(grid: Grid, start, goal, heuristic):
    if not grid.open(start):
        raise ValueError("start is blocked or outside the grid")
    if not grid.open(goal):
        raise ValueError("goal is blocked or outside the grid")
    # tie-break on larger cost-so-far: on an open rectangle every cell shares the same
    # f value, and without this A* expands the whole grid exactly like Dijkstra
    frontier = [(heuristic(start), 0, start)]
    came_from = {start: None}
    best_cost = {start: 0}
    expanded = 0
    while frontier:
        _, neg_cost, cell = heapq.heappop(frontier)
        cost = -neg_cost
        if cost > best_cost.get(cell, float("inf")):
            continue
        expanded += 1
        if cell == goal:
            path = [cell]
            while came_from[path[-1]] is not None:
                path.append(came_from[path[-1]])
            return path[::-1], cost, expanded
        for neighbor in grid.neighbors(cell):
            new_cost = cost + 1
            if new_cost < best_cost.get(neighbor, float("inf")):
                best_cost[neighbor] = new_cost
                came_from[neighbor] = cell
                heapq.heappush(frontier, (new_cost + heuristic(neighbor), -new_cost, neighbor))
    return None, None, expanded
