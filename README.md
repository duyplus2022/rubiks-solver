[![make.fun](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/duyplus2022/rubiks-solver/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/duyplus2022/rubiks-solver/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)

# Two-Phase Rubik's Cube Solver

A from-scratch implementation of Kociemba's two-phase algorithm in a single
`main.ts` (Node 22, standard library only, no dependencies).

## How it works

- **Representation.** Cubie model (corner/edge permutation + orientation),
  with coordinates for corner twist (3^7), edge flip (2^11), the middle-slice
  edge combination (495) and permutation, corner permutation (8!) and U/D edge
  permutation (8!).
- **Phase 1.** IDA* over (twist, flip, slice) to reach the subgroup G1 (all
  pieces oriented, middle-slice edges in the middle slice). The search is
  guided by BFS pruning tables built at startup, including the joint tables
  twist×flip, twist×slice-combination and flip×slice-combination, and tries
  increasing phase-1 depths.
- **Phase 2.** IDA* inside G1 over (corner permutation, U/D edge permutation,
  middle-slice permutation), guided by the joint corner×slice and edge×slice
  pruning tables, with iterative deepening on the phase-2 depth.
- **Determinism.** The search budget is counted in nodes, never by the wall
  clock, so two runs produce byte-identical output. A final pass merges
  adjacent same-face moves (e.g. `U U'` cancels, `U U2` becomes `U'`).

## Results (practice set)

| | this solver | house baseline (two-phase 1.0.0) |
|---|---|---|
| score | **667,388** | 585,405 |
| solved | 10/10 | 10/10 |
| moves | 20, 20, 20, 20, 19, 20, 21, 18, 19, 20 | mostly 22 |
| wall time (whole set) | ~10 s | — |

## Run locally

```sh
mkdir -p out
MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

Reads `/input/<id>/cube.txt` (54-character Kociemba facelet string) and writes
`/output/<id>/solution.txt` (space-separated moves in the half-turn metric)
for each of the 10 instances in one run.

## License

MIT — see [LICENSE](LICENSE).
