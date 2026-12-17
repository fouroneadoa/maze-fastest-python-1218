# Fastest Python 3.13 Maze Shortest-Path Solver

[![make.fun](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/fouroneadoa/maze-fastest-python-1218/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/fouroneadoa/maze-fastest-python-1218/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

`main.py` (stdlib only, Python 3.13) reads the single `.in` file from
`MAKEFUN_INPUT_DIR` (fallback `/input`), solves every maze in it, and writes
one answer line per maze to `MAKEFUN_OUTPUT_DIR` (fallback `OUT_DIR`, then
`/output`).

## Mechanism

Each maze is parsed as raw bytes: width from the first newline, `S`/`E` from
`bytes.find`, and the grid is padded with a wall row top and bottom so the
newline byte itself acts as the right-hand wall — no wrap-around is possible
and neighbour checks need no bounds tests. The solver then picks a route by
measured maze features (wall density is estimated from 16 spread slices,
because counting every wall in a dense 320k maze costs milliseconds):

- **No walls** — answer is the Manhattan distance. **One row/column** — a
  single wall scan between `S` and `E`.
- **Dense walls (>53%)** — plain level BFS on a bytearray grid; the start
  component is usually tiny, so list conversion is not worth paying.
- **Sparse but connected walls** (wall-adjacency counted with big-int
  bitmask shifts) — a barrier such as a wall line, staircase, diagonal or
  rectangle; plain BFS explores only the start component. Sparse *isolated*
  walls (open grids) do not take this route.
- **Corridor-like mazes** (density >40% and almost no 2x2 open blocks,
  counted with a bitmask) — perfect / lightly looped mazes; plain level BFS
  on a list-of-ints grid.
- **Everything else** — Dial-bucket A* with the Manhattan heuristic. Since
  `f = g + h` only ever takes the current bucket value `F` or `F + 2`, two
  LIFO stacks replace the bucket array entirely; the LIFO order dives along
  equal-`f` plateaus straight to the exit, expanding little more than the
  path itself on open, pillar, room and low-wall random grids.
- **Detour abort** — if `F` grows past `1.2 * Manhattan + 50` (perfect maze,
  long serpentine), the search finishes with exact BFS levels continued from
  the Dial frontier instead of restarting: closed cells stay blocked, frontier
  cells are bucketed by `g = f - h`, and plain level BFS takes over once the
  level passes every initial `g`.

## Measured (this machine, Python 3.12, best of 3)

Variants were duelled on self-generated suites simulating all ten hidden
test kinds (perfect ~300k, serpentine, looped, open, pillar, rooms, random
12–37%, dense, wall-line/staircase/diagonal/rectangle barriers, small-many,
edges, mixed) plus the kit practice test:

- Hybrid total: **~440–650 ms** per suite vs **~910 ms** for plain level BFS
  alone and ~934 ms for Dial A* alone (bitset BFS and bidirectional BFS lost
  the duel: bitset times out on long corridors, bidirectional overhead loses
  to plain on corner-to-corner mazes).
- Worst single 320k-cell maze: ~70 ms (serpentine), far under the 1.9 s cap.
- Kit practice test (6 mazes, 277k cells): ~26 ms in-process, ~60 ms wall
  including Python start; answers match the reference byte-for-byte, as do
  both brief/edge examples, under both `MAKEFUN_OUTPUT_DIR` and `OUT_DIR`.
- Correctness: ~6,000 random mazes plus structured cases checked against an
  independent oracle BFS; all agree.

## License

MIT — see `LICENSE`.
