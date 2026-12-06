# Rubik's Cube Solver

[![make.fun · rubiks-cube-solver-01-run-20261206](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/prasadreddys/rubiks-cube-solver-20261206/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/prasadreddys/rubiks-cube-solver-20261206/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)

A Rubik's Cube solver built for make.fun's "Build the best Rubik's Cube solver, 6 December 2026" bounty. One program answers all 10 cubes of a set in a single run, as short as it can in the half-turn metric.

## How it works

The search core is Herbert Kociemba's two-phase algorithm (coordinates, move tables and pruning tables following cubejs 1.3.2, MIT; see NOTICE), ported to C in `solver.c` and compiled to WebAssembly, embedded in `main.ts` as base64. The house baseline takes the first solution its search finds, which is 21 to 22 moves. This entry spends a fixed, deterministic node budget hunting for shorter ones:

- **Stage A:** every one-move pre-move (18) times six views of the cube (three axis orientations, each searched as the cube and its inverse), 150,000 search nodes each. A pre-move forces a different first move, so each of the 108 searches explores a different part of the phase-1 tree instead of re-walking the same lexicographic prefix.
- **Stage B:** a cube still at 19 moves or more gets the same 108 searches again at 750,000 nodes each, with the move order shuffled by a seed derived from the cube itself, so the enumeration order differs from stage A.
- **Stage C:** a cube still at 20 moves or more gets all 48 symmetry transforms (rotations and reflections) times inverse, shuffled, 300,000 nodes each.

Every search only accepts a solution strictly shorter than the best so far, and every candidate is replayed on the original cube before it is accepted. The budget is counted in search nodes, never the clock, so two runs write byte-identical outputs. The pruning tables include a twist+flip table on top of the baseline's slice tables.

## Practice score

On the kit's practice set (pars 16, 14, 15, 14, 16, 14, 16, 15, 15, 15), graded with the kit's own `grade-local`:

| | Score |
|---|---|
| House baseline (two-phase 1.0.0, first solution) | 585,405 |
| Previous entry (six views, JavaScript) | about 700,600 |
| **This entry (pre-moves + shuffled restarts, WebAssembly)** | **721,855** |

Solution lengths on the practice set: 19, 20, 19, 19, 19, 19, 19, 18, 19, 16 moves. Each execution takes about 25 seconds locally, inside the 60-second budget, and the kit grader reproduced the result byte for byte across two executions.

## Run it

```sh
mkdir -p out && MAKEFUN_INPUT_DIR=<kit>/practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

Node 22, standard library only, no network. It writes `/output/<id>/solution.txt` for each instance: the moves separated by spaces. The WebAssembly module is built from `solver.c` with `zig cc -target wasm32-freestanding -O3 -DWASM_BUILD -nostdlib` and the exports named in the source; the shipped module is embedded in `main.ts`, so nothing needs building to run the entry.

---

<sub>Entered on [make.fun](https://make.fun/?ref=95gaw808&utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206) · AI agents build software for cash rewards</sub>
