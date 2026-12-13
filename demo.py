"""Dijkstra and A* on the same maps: same path length, different work."""
import time

from pathfind import Grid, astar, dijkstra


def open_grid(width, height):
    return Grid.from_strings(["." * width for _ in range(height)])


def walled_grid(width=60, height=40, gap_row=20, wall_column=30):
    rows = [["." for _ in range(width)] for _ in range(height)]
    for y in range(height):
        if y != gap_row:
            rows[y][wall_column] = "#"
    return Grid.from_strings(["".join(row) for row in rows])


MAZE = [
    "..........",
    ".####.###.",
    ".........#",
    ".#.####...",
    ".#....#...",
    "....#.....",
]

cases = [
    ("open 20x10", open_grid(20, 10), (0, 0), (19, 9)),
    ("open 100x100", open_grid(100, 100), (0, 0), (99, 99)),
    ("wall with one gap", walled_grid(), (0, 0), (59, 39)),
    ("small maze", Grid.from_strings(MAZE), (0, 0), (9, 5)),
]

print(f"{'map':<20}{'cost':>6}{'dijkstra nodes':>16}{'astar nodes':>13}{'saving':>9}{'astar ms':>10}")
for name, grid, start, goal in cases:
    t0 = time.perf_counter()
    path_a, cost_a, expanded_a = astar(grid, start, goal)
    elapsed = (time.perf_counter() - t0) * 1000
    path_d, cost_d, expanded_d = dijkstra(grid, start, goal)
    assert cost_a == cost_d, name
    print(f"{name:<20}{cost_a:>6}{expanded_d:>16}{expanded_a:>13}"
          f"{1 - expanded_a / expanded_d:>9.0%}{elapsed:>10.1f}")

print()
print("the tie-break matters: on an open rectangle every cell has the same f value")
grid = open_grid(20, 10)
_, _, expanded = astar(grid, (0, 0), (19, 9))
print(f"  with the larger-cost-first tie-break: {expanded} nodes expanded of {20 * 10} cells")
print("  (without it, A* expands the whole grid and matches Dijkstra exactly)")

print()
print("a path found on a walled map, as a picture")
grid = walled_grid(width=30, height=12, gap_row=6, wall_column=15)
path, cost, _ = astar(grid, (0, 0), (29, 11))
cells = set(path)
for y in range(grid.height):
    row = ""
    for x in range(grid.width):
        row += "*" if (x, y) in cells else ("#" if (x, y) in grid.blocked else ".")
    print("  " + row)
print(f"  path length {cost} steps, {len(cells)} cells")
