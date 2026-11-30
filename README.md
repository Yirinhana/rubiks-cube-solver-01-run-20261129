# rubiks-cube-solver-01-run-20261129

[![make.fun · rubiks-cube-solver-01-run-20261129](https://make.fun/badge/rubiks-cube-solver-01-run-20261129.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)

A from-scratch Kociemba two-phase Rubik's Cube solver (Node 22, no
dependencies) that answers all 10 instances of a set in one run, in the
half-turn metric, as short as it can within a fixed, deterministic search
budget.

## How it works

- **Two phases.** Phase 1 drives a scrambled cube into the subgroup
  `G1 = <U, D, R2, F2, L2, B2>` (zero corner twist, zero edge flip, slice
  edges home); phase 2 solves inside G1. Both phases are
  iterative-deepening searches guided by exact pruning tables
  (breadth-first distances in the twist/flip/slice and corner/edge
  permutation coordinate spaces), built from move tables at start-up.
- **Shortest within budget.** The search keeps the shortest solution it
  finds inside a fixed node budget and never looks at the clock, so two
  runs on the same set write byte-identical answers.
- **Three axes.** Each cube is also solved with the FB axis and the RL
  axis playing the role of the UD axis (whole-cube rotations, moves mapped
  back), and the shortest of the three is kept. On the practice set this
  beats the house two-phase baseline (which stops at its first solution
  of at most 22 moves) by about 120,000 points.

## Run it

```sh
MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

Reads `<input>/<id>/cube.txt` (54-letter facelet string) and writes
`<output>/<id>/solution.txt` (moves separated by spaces) for every
instance. Practice-set result with the shipped budget: solutions of
16, 19, 20, 20, 17, 20, 20, 19, 20, 20 moves, score 684,838 of
1,000,000 (house baseline: 564,967), in about 10 s on one CPU.

## Files

- `main.ts` — the whole solver: cubie model, coordinates, move and
  pruning tables, two-phase search, whole-cube rotations, driver.
- `LICENSE` — MIT.
