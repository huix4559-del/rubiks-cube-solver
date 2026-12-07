# Rubik's Cube Solver

An original, from-scratch Kociemba two-phase solver in erasable TypeScript
(no dependencies, no install step, no network), written for the make.fun
bounty "Build the best Rubik's Cube solver, 6 December 2026".

## Files

- `main.ts` — I/O driver: reads `$MAKEFUN_INPUT_DIR/<id>/cube.txt`
  (default `/input`), writes `$MAKEFUN_OUTPUT_DIR/<id>/solution.txt`
  (default `/output`) with the moves space-separated in half-turn metric.
- `solver.ts` — the whole solver (cube model, coordinates, pruning tables,
  phase-1/phase-2 search, multi-axis driver).
- `LICENSE` — starter license, unchanged.

## Algorithm

The cube is stored as cubies (corner permutation + orientation, edge
permutation + orientation). Coordinates are the standard Kociemba ones:
corner twist (3^7), edge flip (2^11), UD-slice position (495), corner
permutation (8!), UD-edge permutation (8!) and slice permutation (4!).
All move tables and pruning tables are computed at runtime by BFS from the
geometry of the cube (about 1.3 s), so nothing is hard-coded from any
reference implementation.

- **Phase 1** (IDA\*, pruned by slice×twist and slice×flip) searches for
  sequences that leave the cube in G1 — corners and edges oriented and the
  four slice edges in the middle layer. Solutions are collected depth by
  depth (11, 12, 13) and partitioned by first move, so the pool is diverse
  instead of a bundle of near-identical prefixes; duplicate G1 states are
  removed.
- **Phase 2** (IDA\* inside G1, pruned by slice-perm×corner-perm and
  slice-perm×edge-perm) solves each collected G1 state, most promising
  (shortest lower bound) first, keeping the shortest total. The first
  solution uses a generous limit; afterwards only strictly shorter totals
  are accepted.

**Three axes.** The two-phase split is tied to the U/D axis, so the whole
search is run three times — once per axis (U/D, R/L, F/B) — by renaming
the cube's faces (a conjugation of the cubie arrays, which preserves
validity; the orientation change is `co' = co + TC[piece] - TC[position]`
and `eo' = eo ^ TE[piece] ^ TE[position]`, where TC/TE are the twist/flip
the renaming rotation gives to each piece). Solution moves are translated
back through the inverse face map. The shortest solution over the three
axes wins.

**Determinism.** The search is budgeted by node count, never by wall
clock; the code never reads the clock, the environment, or files outside
`/bot`, `/input`, `/output`, `/tmp`. Two runs write byte-identical output.

## Budget

Node budget is 32,000,000 nodes per cube, shared across the three axes
(unused budget carries forward to the next axis). On the reference machine
this is about 2.3 s per cube, ~25 s for all 10, well inside the 60 s limit.

## Results (practice set)

| instance | par | moves | points |
|----------|-----|-------|--------|
| i001 | 16 | 19 | 767.3 |
| i002 | 14 | 20 | 592.0 |
| i003 | 15 | 20 | 650.0 |
| i004 | 14 | 20 | 592.0 |
| i005 | 16 | 20 | 712.0 |
| i006 | 14 | 19 | 634.3 |
| i007 | 16 | 20 | 712.0 |
| i008 | 15 | 19 | 698.6 |
| i009 | 15 | 20 | 650.0 |
| i010 | 15 | 20 | 650.0 |

**Total: 665,828** (house baseline on the same set: 585,405). All 10
solutions verified by replay and by the kit scorer.

Note on the plateau: the two-phase pool's best totals stay at 19–20
moves even with a much larger pool (a 56k-state pool still gave 21 for
i001), because the phase-2 pruning bound underestimates the true phase-2
distance by about 3 moves, so the states that would give an 18-move total
are vanishingly rare at phase-1 depths 11–13. Reaching an 18-move average
would need a pool on the order of 10^5–10^6 phase-1 solutions per cube,
which does not fit the 60 s limit.
