import numpy as np
import pytest

from pathfind import Grid, astar, dijkstra

MAZE = [
    "..........",
    ".####.###.",
    ".........#",
    ".#.####...",
    ".#....#...",
    "....#.....",
]


def test_grid_parsing_and_neighbors():
    grid = Grid.from_strings(MAZE)
    assert grid.width == 10 and grid.height == 6
    assert grid.open((0, 0))
    assert not grid.open((1, 1))
    assert sorted(grid.neighbors((0, 0))) == [(0, 1), (1, 0)]
    with pytest.raises(ValueError):
        Grid.from_strings(["..", "..."])


def test_astar_and_dijkstra_agree_on_length():
    grid = Grid.from_strings(MAZE)
    path_a, cost_a, expanded_a = astar(grid, (0, 0), (9, 5))
    path_d, cost_d, expanded_d = dijkstra(grid, (0, 0), (9, 5))
    assert cost_a == cost_d
    assert len(path_a) == cost_a + 1
    assert path_a[0] == (0, 0) and path_a[-1] == (9, 5)


def walled_grid(width=60, height=40, gap_row=20, wall_column=30):
    """An open field with one wall down the middle and a single gap."""
    rows = [["." for _ in range(width)] for _ in range(height)]
    for y in range(height):
        if y != gap_row:
            rows[y][wall_column] = "#"
    return Grid.from_strings(["".join(row) for row in rows])


def test_astar_expands_fewer_nodes_than_dijkstra():
    grid = walled_grid()
    path_a, cost_a, expanded_a = astar(grid, (0, 0), (59, 39))
    path_d, cost_d, expanded_d = dijkstra(grid, (0, 0), (59, 39))
    assert cost_a == cost_d
    assert expanded_a < expanded_d


def test_path_is_connected_and_avoids_walls():
    grid = Grid.from_strings(MAZE)
    path, _, _ = astar(grid, (0, 0), (9, 5))
    for cell in path:
        assert grid.open(cell)
    for (x1, y1), (x2, y2) in zip(path, path[1:]):
        assert abs(x1 - x2) + abs(y1 - y2) == 1


def test_unreachable_goal_returns_none():
    grid = Grid.from_strings(["..#..", "..#..", "..#.."])
    path, cost, expanded = astar(grid, (0, 0), (4, 0))
    assert path is None and cost is None
    assert expanded > 0


def test_start_equal_to_goal():
    grid = Grid.from_strings(["...", "...", "..."])
    path, cost, expanded = astar(grid, (1, 1), (1, 1))
    assert path == [(1, 1)] and cost == 0 and expanded == 1


def test_straight_line_has_no_detours():
    grid = Grid.from_strings(["......", "......"])
    path, cost, _ = astar(grid, (0, 0), (5, 0))
    assert cost == 5 and path == [(x, 0) for x in range(6)]


def test_validation():
    grid = Grid.from_strings(["..", ".."])
    with pytest.raises(ValueError):
        astar(grid, (0, 0), (5, 5))
    with pytest.raises(ValueError):
        Grid([(5, 5)], 2, 2)
    with pytest.raises(ValueError):
        Grid.from_strings([])
