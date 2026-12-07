// main.ts — Rubik's Cube solver entry.
//
// Reads one scrambled cube per instance from $MAKEFUN_INPUT_DIR/<id>/cube.txt
// (default /input) and writes the shortest solution found (moves separated by
// spaces, half-turn metric) to $MAKEFUN_OUTPUT_DIR/<id>/solution.txt
// (default /output). Deterministic: the search is budgeted by node count, so
// two runs write byte-identical output. See solver.ts for the algorithm.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { buildTables, moveName, solveCube } from './solver.ts';

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

const tables = buildTables();
for (const id of readdirSync(I).sort()) {
  const text = readFileSync(join(I, id, 'cube.txt'), 'utf8');
  const moves = solveCube(text, tables);
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), (moves ?? []).map(moveName).join(' ') + '\n');
}
