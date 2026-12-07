# rubiks-cube-solver

[![make.fun · rubiks-cube-solver-01-run-20261206](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/GGKKSG/rubiks-cube-solver/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/GGKKSG/rubiks-cube-solver/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)

A 3x3x3 Rubik's Cube solver written from scratch in TypeScript, using only
the Node.js standard library.

## How it runs

```
node main.ts
```

- Input: a set of instances under the input directory
  (`$MAKEFUN_INPUT_DIR`, default `/input`): one subdirectory per instance,
  each holding `cube.txt` with a 54-letter facelet string in Kociemba
  order (faces U, R, F, D, L, B).
- Output: for every instance `<id>`, the solution as a space-separated
  move string in the half-turn metric (e.g. `R U2 F' ...`), written to
  `<output dir>/<id>/solution.txt` (`$MAKEFUN_OUTPUT_DIR`, default
  `/output`); the program creates each `<id>` directory itself.

## Method

Two-phase search (Kociemba-style), implemented from first principles:

- All move permutations are derived at startup from a 3D sticker geometry
  model, so there are no copied permutation tables.
- Cubie coordinates (twist, flip, UD-slice, corner/edge/slice permutations)
  and their move tables are computed at startup, and BFS pruning tables for
  both phases are generated deterministically in memory — nothing is stored
  on disk and no dependency is installed.
- Phase 1 searches (IDA*, heuristic-ordered children) for a sequence into
  the G1 subgroup; phase 2 finishes inside G1. The search keeps improving
  the best total length until a fixed, deterministic node budget is spent —
  never a wall-clock cutoff — so two runs on the same input produce
  byte-identical output.
- Each cube is also solved via its inverse and the shorter of the two
  solutions wins.
- When one run answers many cubes, the per-cube node budget scales down so
  the whole set stays well inside the time limit.

## Limits respected

- Node 22, standard library only, no installed dependencies.
- Deterministic output; repository well under 1 MiB.
