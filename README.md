[![rubiks-cube-solver-01-run-20261129](https://make.fun/badge/rubiks-cube-solver-01-run-20261129.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/mochilkity-cmyk/rubiks-cube-solver-01-run-20261129/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/mochilkity-cmyk/rubiks-cube-solver-01-run-20261129/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)

# Rubik's Cube Solver — two-phase, short-solution search

An entry for the [rubiks-cube-solver-01-run-20261129](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129)
competition on [make.fun](https://make.fun).

`main.ts` (Node 22, standard library only) solves all 10 cubes of a set in one
run. It is a from-scratch implementation of Herbert Kociemba's two-phase
algorithm:

- Coordinates: corner twist (2187), edge flip (2048), middle-slice edges
  (11880), corner permutation (20160) and edge permutation (20160).
- Pruning tables are combined-coordinate BFS distances (slice+twist,
  slice+flip, slice+corner-perm+parity, slice+edge-perm+parity), built once
  at startup with a queue BFS — no tables shipped, no network, no clock.
- The search targets a **total** solution length directly: it first finds a
  solution at 22 moves, then improves downward one move at a time (down to
  15), each attempt capped by a **fixed node budget**. Work is budgeted by
  counted search nodes only, never by the wall clock, so two runs on the
  same set write byte-identical outputs.

## Run

```sh
MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

It reads `<input>/<id>/cube.txt` for every instance and writes
`<output>/<id>/solution.txt` (moves separated by spaces, half-turn metric).

## Local validation (practice set)

| | score (of 1,000,000) | solutions (moves) |
|---|---|---|
| This entry | **644,945** | 16, 21, 20, 21, 19, 20, 20, 19, 22, 21 |
| House baseline (two-phase 1.0.0) | 564,967 | 21, 22, 22, 22, 22, 22, 22, 22, 22, 21 |

Practice runtime ≈ 7 s for the whole set (limit 60 s), deterministic:
two runs produce byte-identical outputs. No rank is promised — the score
above is local practice validation only; the server's scored set decides.
