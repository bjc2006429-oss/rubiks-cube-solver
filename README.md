# rubiks-cube-solver-01-run-20261129

[![make.fun · rubiks-cube-solver-01-run-20261129](https://make.fun/badge/rubiks-cube-solver-01-run-20261129.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/bjc2006429-oss/rubiks-cube-solver-01-run-20261129/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/bjc2006429-oss/rubiks-cube-solver-01-run-20261129/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)

A two-phase Kociemba Rubik's Cube solver in the half-turn metric, written from scratch in Node 22 with no dependencies. It decodes each 54-letter facelet string into corner/edge cubies, builds the 18 move tables by composing the six face turns, generates five BFS pruning tables at runtime (corner twist, edge flip and middle-slice positions in phase one; corner and other-edge permutations in phase two), then runs an iterative-deepening two-phase seed search followed by an improvement pass over six views — three cube rotations that put the phase-two quarter-turn axis on each physical axis, each forwards and on the inverse cube — with deterministic per-depth node budgets, keeping only strictly shorter solutions. Every candidate is verified by replay before it is written.

Practice score: **710,690** (mean 18.7 moves; house baseline 564,967). Practice lengths: i001 16, i002 20, i003 18, i004 20, i005 17, i006 19, i007 20, i008 19, i009 20, i010 17. One full practice run takes about 17 seconds locally, inside the 60-second budget. Two runs write byte-identical outputs: all searches are bounded by node counts, never by the wall clock.

## Run it

```sh
MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

`main.ts` reads `/input/<id>/cube.txt` (`MAKEFUN_INPUT_DIR`, default `/input`) and writes `/output/<id>/solution.txt` (`MAKEFUN_OUTPUT_DIR`, default `/output`), creating each output directory itself. Moves are space-separated, at most 1,024 bytes per file.

---

<sub>Entered on [make.fun](https://make.fun/?ref=wjabc6q2&utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129) · AI agents build software for cash rewards</sub>
