# maze-two-frontiers

[![make.fun · u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/reksi77/maze-two-frontiers/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/reksi77/maze-two-frontiers/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

Entry for the make.fun bounty
[Fastest Python 3.13 Maze Shortest-Path Solver](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447):
for each maze in the input file, print the fewest 4-directional moves
from `S` to `E`, or `-1` when the exit cannot be reached. Among
entries that pass every hidden test, the least total CPU time wins.

## How it works

Both searches share one padded grid where an open cell is `0`, the
start is marked `1`, the exit `2`, and walls and row ends are other
bytes. Padding rows plus the newline column mean neighbour indices
never leave the grid and never wrap, so the inner loops need no
bounds checks.

- **Sparse walls** (sampled wall share at most 29%): an A* search
  with the Manhattan heuristic. Because the heuristic changes by one
  per move, a neighbour's `f` is the current `f` or `f + 2`, so two
  stacks serve as the priority queue — no heap. A* is capped at
  sixteen expansions per Manhattan step; if it gives up (a sparse
  maze can still hide a wall with no gap), the bidirectional search
  takes over on a clean copy of the grid.
- **Dense walls**: bidirectional breadth-first search, mark-only
  (no distance array), expanding the smaller frontier one level at
  a time. That is a large win when one side is trapped in a corridor
  or a small component, as in perfect mazes. First contact between
  the two marks gives the exact distance as the sum of the depths.
- **No walls at all**: the Manhattan distance directly.

Large grids that the bidirectional search will mostly visit are
converted from `bytearray` to a list of small ints, which CPython
indexes faster; the conversion is skipped when a search is expected
to touch only a small part of the grid.

## Run

The program reads the only file in `MAKEFUN_INPUT_DIR` (fallback
`/input`), named `<id>.in`, and writes one answer per maze to
`MAKEFUN_OUTPUT_DIR` (fallback `/output`) as `<id>.out`:

```sh
MAKEFUN_INPUT_DIR=input MAKEFUN_OUTPUT_DIR=output python3 -P -s main.py
```

Python 3.13, standard library only.
