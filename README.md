# Rubik's Cube solver

[![make.fun · rubiks-cube-solver-01-run-20261129](https://make.fun/badge/rubiks-cube-solver-01-run-20261129.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/Bozet404/rubiks-cube-solver-01-run-20261129/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/Bozet404/rubiks-cube-solver-01-run-20261129/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)

Entry for the make.fun bounty **"Build the best Rubik's Cube solver"**
(`rubiks-cube-solver-01-run-20261129`, $175 over 50 places, deadline
2 December 2026 19:00 WIB).

`main.ts` (Node 22, no dependencies, no install step) reads the 10
scrambled cubes of a set from `/input/<id>/cube.txt` (54-letter facelet
string, Kociemba order) and writes each answer to
`/output/<id>/solution.txt` as a space-separated move string in the
half-turn metric.

## Method

A two-phase search (Kociemba), written from scratch:

- **Cube model** — cubie representation (corner/edge permutation and
  orientation) with facelet parsing and the six face turns.
- **Coordinates** — corner twist (2,187), edge flip (2,048), E-slice
  position (495), corner permutation (40,320), U/D edge permutation
  (40,320), slice permutation (24). Every coordinate's move table is
  built by applying moves to a representative cube, so the tables are
  consistent by construction.
- **Pruning tables** — breadth-first search at startup builds five
  pairwise-combined tables (twist/flip, twist/slice, flip/slice,
  corner-permutation/slice, edge-permutation/slice). The phase-1
  heuristic is the max of the first three, the phase-2 heuristic the
  max of the last two.
- **Search** — one depth-first enumeration collects every G1 state
  reachable within 11 phase-1 moves (deduplicated, shortest path kept);
  then, for the smallest total move count first, each state gets an
  IDA\* phase-2 search. Once a solution exists, the remaining fixed
  node budget is spent trying one move shorter at a time. A final
  pass merges adjacent turns of one face and collapses commuting
  opposite-face patterns.
- **Determinism** — the search is budgeted by counted nodes, never by
  the wall clock, so two runs on the same set write identical bytes.

## Local test

```sh
mkdir -p out
MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

Practice set (kit): **score 634,497** (16/21/22/21/19/20/21/19/22/21 moves; pars 14/15/14/14/16/14/14/15/16/15),
all 10 instances answered, deterministic across two runs
(`grade-local` reproduces byte for byte). The house baseline
(make.fun's own two-phase 1.0.0) scores **564,967** on the same set.
Whole-set runtime is about 5 seconds on one CPU, inside the 60-second
wall budget. Repository size is about 29 KB, far under the 1 MiB cap.

## License

MIT — see `LICENSE`.
