# Packed-Bitset / Bidirectional-BFS Maze Shortest-Path Solver

[![make.fun bounty](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/c/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/lolsjjj/makefun-maze-path-20261219/rank.svg)](https://make.fun/c/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/lolsjjj/makefun-maze-path-20261219/reward.svg)](https://make.fun/c/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

Reads every maze in `/input/<id>.in` (mazes separated by one empty line)
and writes one shortest-path length (or `-1`) per maze to
`/output/<id>.out`. Python 3.13, standard library only, single file
`main.py`.

## Algorithm

Each maze is handled as one flat byte string whose stride includes the
newline; newline lanes act as walls, so left/right moves can never wrap
to the next row. Two exact solvers are chosen between by cheap,
measurable features (grid size, wall fraction via `bytes.count`, and
the Manhattan distance between S and E, both found with `bytes.find`):

- **Packed-bitset BFS** for sizeable, fairly open mazes (< 35% walls).
  A `bytes.translate` maps open cells to `'1'` and walls/newlines to
  `'0'`, and `int(bits, 2)` builds a packed 1-bit-per-cell open mask
  in C. The mask is oriented so S is a low bit, letting the frontier
  integer grow from small. Each BFS level is four big-int shifts, three
  ORs and an AND against the remaining-cells mask — whole-grid work in
  C instead of per-cell Python. This wins whenever the path length
  stays near the Manhattan distance (open, lightly walled, pillar
  lattice, room and many-equal-shortest-path grids).
- **Bidirectional BFS** for dense, perfect, corridor and small mazes,
  expanding the smaller frontier one level at a time (an enclosed side
  empties quickly on no-path mazes). Two visited bytearrays, walls
  marked in both, make the common neighbour rejection a single check;
  a padded wall row above and below removes up/down bounds checks.

The bitset path is self-guarding: if the level count runs well past
the Manhattan distance, or the frontier stays tiny in the early levels
(a narrow long corridor, where per-cell BFS is cheaper per level), it
aborts and falls back to bidirectional BFS, bounding the wasted work.
Both solvers are exact; the choice only affects speed.

## Benchmarks

Local CPython (best of 3, ~320k-cell mazes) against a plain
reference-style deque BFS:

| Maze | Plain BFS | This solver | Speedup |
| --- | ---: | ---: | ---: |
| Open 566×566 | 261 ms | 55 ms | 4.7× |
| 2% random walls 566×566 | 261 ms | 55 ms | 4.8× |
| Pillar lattice 566×566 | 186 ms | 54 ms | 3.4× |
| 30% random walls 566×566 | 197 ms | 53 ms | 3.7× |
| Looped maze 565×565 | 185 ms | 57 ms | 3.2× |
| Unreachable split 566×566 | 126 ms | 37 ms | 3.4× |
| Perfect maze 565×565 | 25 ms | 15 ms | 1.6× |
| Serpentine corridor 400×800 | 117 ms | 84 ms | 1.4× |

Correctness was checked against an independent reference BFS on 3,135
mazes: fixed edge cases (1×N, N×1, 2×2, wrap traps, S adjacent to E,
enclosed E), 3,000 small random mazes across wall densities, 120
medium mazes exercising the bitset branch, perfect mazes and a long
serpentine corridor (1,087 unreachable cases in total).

## License

MIT — see `LICENSE`.
