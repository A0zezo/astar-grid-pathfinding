# astar-grid-pathfinding

Dijkstra and A* on a four-connected grid, both returning the path, its cost and how many nodes they
expanded, so the difference between them is a number rather than a claim.

## Layout

```
pathfind/grid.py     Grid parsing, neighbours, Dijkstra, A* with a Manhattan heuristic
tests/test_grid.py   8 tests: agreement on cost, path validity, unreachable goals, validation
demo.py             the runs whose output is below
```

## Run it

```
pip install -r requirements.txt
python demo.py
python -m pytest -q
```

## Real output

`python demo.py`:

```
map                   cost  dijkstra nodes  astar nodes   saving  astar ms
open 20x10              28             200           29      86%       0.1
open 100x100           198           10000          199      98%       0.8
wall with one gap       98            2360          669      72%       2.6
small maze              14              44           21      52%       0.1

the tie-break matters: on an open rectangle every cell has the same f value
  with the larger-cost-first tie-break: 29 nodes expanded of 200 cells
  (without it, A* expands the whole grid and matches Dijkstra exactly)

a path found on a walled map, as a picture
  *..............#..............
  *..............#..............
  *..............#..............
  *..............#..............
  *..............#..............
  *..............#..............
  *****************.............
  ...............#*.............
  ...............#*.............
  ...............#*.............
  ...............#*.............
  ...............#**************
  path length 40 steps, 41 cells
```

`python -m pytest -q`:

```
8 passed in 0.06s
```

## What the numbers say

- A* returns the same path cost as Dijkstra on every map, and expands far fewer nodes: 29 against 200
  on an open 20x10 grid (86 percent fewer), 199 against 10,000 on an open 100x100 grid (98 percent),
  669 against 2,360 around a wall with one gap (72 percent), and 21 against 44 in a small maze.
- The tie-break is not a detail. On an open rectangle every cell has the same f value, so ordering
  the frontier by cost-so-far descending is what makes A* walk to the goal instead of spreading out.
  Without it, A* expanded all 200 cells and matched Dijkstra exactly.
- A path on a 30x12 walled map is 40 steps and routes around the wall through the single gap, which
  the demo prints as a picture.

## Limits

- Four-connected grid, unit step costs. Eight-connected grids with diagonal costs need the octile
  heuristic; weighted terrain needs a consistent heuristic for that cost function.
- No memory optimisations (IDA*, jump point search), so the frontier can still grow large on open
  maps with a weak heuristic.
- A* here is the textbook version with a closed-set-free re-push rule; the demo's maps are small.
- No dynamic replanning when the map changes mid-route.
