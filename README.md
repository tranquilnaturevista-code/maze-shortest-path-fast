# Maze Shortest-Path, Fast

[![Fastest Python 3.13 Maze Shortest-Path Solver](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![Rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/tranquilnaturevista-code/maze-shortest-path-fast/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![Reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/tranquilnaturevista-code/maze-shortest-path-fast/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

Entry for the [make.fun bounty "Fastest Python 3.13 Maze Shortest-Path
Solver"](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
($2.01, free to enter): for every maze in the test file, print the number
of moves in a shortest 4-directional path from `S` to `E`, or `-1` when
`E` cannot be reached. Among entries that pass every hidden test, the
least total CPU time wins.

## How it works

`main.py` is an adaptive hybrid of two exact breadth-first searches,
because no single BFS is fastest on every maze shape:

- **Bitset BFS** — the whole grid is one Python integer, one bit per
  cell plus a padding wall column per row so shifts cannot wrap
  between rows. Expanding a BFS level is four shifts and a few
  AND/OR operations that CPython executes in C. This flies while the
  wavefront is wide (open grids, random walls, lattices, rooms), but
  each level costs in proportion to the grid size, so it crawls on
  serpentines and perfect mazes where the path is thousands of moves
  and the frontier is a few cells.
- **Cell BFS** — a queue over a padded bytearray grid, costing a small
  constant per visited cell whatever the path length. The
  bidirectional variant expands the smaller frontier from `S` and `E`,
  which visits far fewer cells on wide mazes; the unidirectional
  variant is cheapest in corridors, where nearly every open cell must
  be visited anyway.

Each maze starts as bitset BFS and watches its own frontier size. A
frontier of at most 4 cells after 48 levels means a corridor, so it
restarts as unidirectional cell BFS. A frontier below 0.06% of the
cells at a check between levels 64 and 256 means bitset levels are
discovering too few cells to pay for their big-integer shifts, so it
restarts as bidirectional cell BFS, with the wasted work bounded by
those first levels. A late check catches a wide start narrowing into
a long tail, switching only when the unvisited open cells vastly
outnumber the frontier. Small mazes use cell BFS directly.

All three searches are exact BFS, so the answer is always the true
shortest distance; the switching only changes how fast it is found.
The thresholds were tuned by benchmarking the variants against the
public practice test and synthetic mazes in the hidden-test
categories (open, random walls, perfect, looped, serpentine, lattice,
rooms, no-path).

## Run

Under the grader, the program reads the single `<id>.in` file in
`/input` (or `$MAKEFUN_INPUT_DIR`) and writes `<id>.out` in `/output`
(or `$MAKEFUN_OUTPUT_DIR`), one answer per maze:

```sh
python3 -P -s main.py
```

For local testing, pass a test file and the answers print to stdout:

```sh
python3 main.py examples/p1-practice.in
```

Python 3.13 standard library only; no dependencies, no network,
deterministic output.

## License

MIT — see [LICENSE](LICENSE).
