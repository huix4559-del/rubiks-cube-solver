// solver.ts — a from-scratch implementation of Kociemba's two-phase algorithm
// for the 3x3x3 Rubik's Cube.
//
// Written for the make.fun Rubik's Cube solver bounty. Nothing here is copied
// from any other solver: the cube model, the coordinates, the move and pruning
// tables and the search are all derived below from the geometry of the cube
// (the facelet order and the 18 moves are the competition's published
// contract: cube.txt is Kociemba's 54-letter facelet string, faces U R F D L B).
//
// Idea of the algorithm
// ---------------------
// A cube state is stored as cubies: 8 corners (permutation + orientation) and
// 12 edges (permutation + orientation). Phase 1 drives the cube into the
// subgroup G1 (corners and edges oriented, the four "slice" edges FR, FL, BL,
// BR sitting in the middle layer) using any of the 18 moves. Phase 2 solves
// inside G1 using only U, D quarter turns and R, L, F, B half turns. Both
// phases are searched with iterative-deepening depth-first search (IDA*),
// guided by pruning tables that are computed at start-up by breadth-first
// search from the solved state, so they are exact lower bounds on the
// remaining distance. The search is budgeted by a node count, never by the
// clock, so two runs produce byte-identical output.
//
// Coordinates
// -----------
// Phase 1: corner twist (0..2186, base-3 digits of the first seven corner
// orientations), edge flip (0..2047, bits of the first eleven edge
// orientations), slice (0..494, the combinatorial rank of the four positions
// holding slice edges).
// Phase 2: corner permutation (0..40319, Lehmer code), edge permutation of the
// eight non-slice edges (0..40319), slice permutation (0..23, Lehmer code of
// the four slice edges inside the middle layer).
// Pruning tables pair slice with each other coordinate:
//   slice x twist (495 x 2187), slice x flip (495 x 2048),
//   slice-perm x corner-perm (24 x 40320), slice-perm x edge-perm (24 x 40320).

// ---------------------------------------------------------------------------
// Cube model
// ---------------------------------------------------------------------------

export const FACE_NAMES = "URFDLB";

// A move is face*3 + power: power 0 a clockwise quarter turn as seen looking
// at the face, 1 a half turn, 2 a counter-clockwise quarter turn.
export function moveName(m: number): string {
  return FACE_NAMES[(m / 3) | 0] + ["", "2", "'"][m % 3];
}

// Corners: URF UFL ULB UBR DFR DLF DBL DRB (0..7).
// Edges:   UR UF UL UB DR DF DL DB FR FL BL BR (0..11).
//
// The six face turns, as cubie permutations. For a turn T, T.cp[to] is the
// position the cubie now sitting at `to` came from, and T.co[to] the twist it
// picks up on the way (likewise T.ep / T.eo for edges). These are the
// geometric facts of the cube: e.g. a U turn cycles the four upper corners
// URF -> UFL -> ULB -> UBR -> URF without twisting any of them, while an R
// turn cycles URF -> DFR -> DRB -> UBR -> URF and twists the corners that
// move between the U/D faces and the side faces.
const CP_TURN: readonly (readonly number[])[] = [
  [3, 0, 1, 2, 4, 5, 6, 7], // U
  [4, 1, 2, 0, 7, 5, 6, 3], // R
  [1, 5, 2, 3, 0, 4, 6, 7], // F
  [0, 1, 2, 3, 5, 6, 7, 4], // D
  [0, 2, 6, 3, 4, 1, 5, 7], // L
  [0, 1, 3, 7, 4, 5, 2, 6], // B
];
const CO_TURN: readonly (readonly number[])[] = [
  [0, 0, 0, 0, 0, 0, 0, 0], // U
  [2, 0, 0, 1, 1, 0, 0, 2], // R
  [1, 2, 0, 0, 2, 1, 0, 0], // F
  [0, 0, 0, 0, 0, 0, 0, 0], // D
  [0, 1, 2, 0, 0, 2, 1, 0], // L
  [0, 0, 1, 2, 0, 0, 2, 1], // B
];
const EP_TURN: readonly (readonly number[])[] = [
  [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], // U
  [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], // R
  [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], // F
  [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], // D
  [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], // L
  [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], // B
];
const EO_TURN: readonly (readonly number[])[] = [
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], // U
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], // R
  [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0], // F
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], // D
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], // L
  [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1], // B
];

// Facelet positions of each cubie in Kociemba's 54-letter string (faces in the
// order U R F D L B, nine facelets each, row by row as the face is seen from
// outside). A corner's first listed facelet is its U/D facelet.
//   URF: U9 R1 F3   UFL: U7 F1 L3   ULB: U1 L1 B3   UBR: U3 B1 R3
//   DFR: D3 F9 R7   DLF: D1 L9 F7   DBL: D7 B9 L7   DRB: D9 R9 B7
const CORNER_FACELET: readonly (readonly number[])[] = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
//   UR: U6 R2  UF: U8 F2  UL: U4 L2  UB: U2 B2
//   DR: D6 R8  DF: D2 F8  DL: D4 L8  DB: D8 B8
//   FR: F6 R4  FL: F4 L6  BL: B6 L4  BR: B4 R6
const EDGE_FACELET: readonly (readonly number[])[] = [
  [5, 10], [7, 19], [3, 37], [1, 46], [32, 16], [28, 25],
  [30, 43], [34, 52], [23, 12], [21, 41], [50, 39], [48, 14],
];
const CORNER_COLOR = ["URF", "UFL", "ULB", "UBR", "DFR", "DLF", "DBL", "DRB"];
const EDGE_COLOR = ["UR", "UF", "UL", "UB", "DR", "DF", "DL", "DB", "FR", "FL", "BL", "BR"];

export interface CubeState {
  cp: Int8Array;
  co: Int8Array;
  ep: Int8Array;
  eo: Int8Array;
}

export function solvedCube(): CubeState {
  return {
    cp: new Int8Array([0, 1, 2, 3, 4, 5, 6, 7]),
    co: new Int8Array(8),
    ep: new Int8Array([0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11]),
    eo: new Int8Array(12),
  };
}

export function cloneCube(c: CubeState): CubeState {
  return { cp: c.cp.slice(), co: c.co.slice(), ep: c.ep.slice(), eo: c.eo.slice() };
}

export function isSolved(c: CubeState): boolean {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}

/** Applies move m to the cube in place. */
export function applyMove(c: CubeState, m: number): void {
  const f = (m / 3) | 0;
  const times = (m % 3) + 1;
  for (let k = 0; k < times; k++) applyQuarter(c, f);
}

function applyQuarter(c: CubeState, f: number): void {
  const cpT = CP_TURN[f], coT = CO_TURN[f], epT = EP_TURN[f], eoT = EO_TURN[f];
  const ncp = new Int8Array(8), nco = new Int8Array(8);
  const nep = new Int8Array(12), neo = new Int8Array(12);
  for (let to = 0; to < 8; to++) {
    const from = cpT[to];
    ncp[to] = c.cp[from];
    nco[to] = (c.co[from] + coT[to]) % 3;
  }
  for (let to = 0; to < 12; to++) {
    const from = epT[to];
    nep[to] = c.ep[from];
    neo[to] = c.eo[from] ^ eoT[to];
  }
  c.cp = ncp; c.co = nco; c.ep = nep; c.eo = neo;
}

/** The facelet string of a cube state. */
export function toFacelets(c: CubeState): string {
  const out = new Array<string>(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACE_NAMES[i];
  for (let i = 0; i < 8; i++)
    for (let n = 0; n < 3; n++)
      out[CORNER_FACELET[i][(n + c.co[i]) % 3]] = CORNER_COLOR[c.cp[i]][n];
  for (let i = 0; i < 12; i++)
    for (let n = 0; n < 2; n++)
      out[EDGE_FACELET[i][(n + c.eo[i]) % 2]] = EDGE_COLOR[c.ep[i]][n];
  return out.join("");
}

/** Parses a 54-letter facelet string, or null when it names no cube. */
export function parseFacelets(s: string): CubeState | null {
  if (s.length !== 54) return null;
  for (let i = 0; i < 54; i++) if (FACE_NAMES.indexOf(s[i]) < 0) return null;
  for (let f = 0; f < 6; f++) if (s[9 * f + 4] !== FACE_NAMES[f]) return null;
  const c = solvedCube();
  const seenC = new Uint8Array(8), seenE = new Uint8Array(12);
  for (let i = 0; i < 8; i++) {
    const fl = CORNER_FACELET[i];
    let ori = 0;
    while (ori < 3 && s[fl[ori]] !== "U" && s[fl[ori]] !== "D") ori++;
    if (ori === 3) return null;
    const j = CORNER_COLOR.indexOf(s[fl[ori]] + s[fl[(ori + 1) % 3]] + s[fl[(ori + 2) % 3]]);
    if (j < 0 || seenC[j]) return null;
    seenC[j] = 1;
    c.cp[i] = j;
    c.co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const fl = EDGE_FACELET[i];
    const a = s[fl[0]], b = s[fl[1]];
    let j = EDGE_COLOR.indexOf(a + b);
    let o = 0;
    if (j < 0) { j = EDGE_COLOR.indexOf(b + a); o = 1; }
    if (j < 0 || seenE[j]) return null;
    seenE[j] = 1;
    c.ep[i] = j;
    c.eo[i] = o;
  }
  if (toFacelets(c) !== s) return null;
  return c;
}

// ---------------------------------------------------------------------------
// Other axes
// ---------------------------------------------------------------------------
//
// The two-phase split above is tied to the U/D axis (the slice is the middle
// layer between U and D). The same split works for the other two axes if the
// cube's faces are renamed: solving the cube with its faces renamed by a
// rotation pi is the same problem with a different axis, and the solution
// moves translate back by pi^-1 on the face, same power.
//
// Renaming faces is a conjugation of the cubie arrays: a corner position (a
// set of three faces) and the corner piece sitting there (a set of three
// colours) are both renamed by the same face permutation, so the arrays are
// permuted by one permutation of the 8 corner indices and one of the 12 edge
// indices. Conjugation preserves parity and orientation sums, so the renamed
// cube is a valid cube state. (A whole-cube rotation composed as a cubie
// multiply would not be: it breaks the corner/edge parity, because it moves
// the centres, which the cubie model does not track.)
//
// Orientations are NOT preserved: a corner's twist is measured against the
// U/D faces, and renaming the faces changes which facelet of a corner is
// its U/D facelet. The twist a corner gains is the twist the rotation
// itself gives to that corner piece (TC, the rotation's own corner
// orientation array), minus the twist the rotation gives to the piece that
// belongs at the corner's position (the change of reference facelet):
//   co' = co + TC[piece] - TC[position]  (mod 3)
//   eo' = eo ^ TE[piece] ^ TE[position]
// (For edges the same argument gives the xor form.) Both identities are
// checked by the commutation test in test/probe-relabel.ts: relabelling
// must commute with every move, relabel(apply(m, c)) = apply(map(m),
// relabel(c)), which pins the transform down completely.
//
// Axis 0 is U/D (identity). Axis 1 is R/L: the logical U face is the physical
// R face, the logical D face the physical L face. Axis 2 is F/B: logical U is
// physical F, logical D is physical B.
const AXIS_PC: readonly (readonly number[])[] = [
  [0, 1, 2, 3, 4, 5, 6, 7],
  [1, 5, 6, 2, 0, 4, 7, 3],
  [3, 2, 6, 7, 0, 1, 5, 4],
];
const AXIS_PE: readonly (readonly number[])[] = [
  [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11],
  [2, 9, 6, 10, 0, 8, 4, 11, 1, 5, 7, 3],
  [11, 3, 10, 7, 8, 1, 9, 5, 0, 2, 6, 4],
];
// AXIS_FACE_INV[axis][logical face] = physical face.
const AXIS_FACE_INV: readonly (readonly number[])[] = [
  [0, 1, 2, 3, 4, 5],
  [1, 3, 2, 4, 0, 5],
  [2, 1, 3, 5, 4, 0],
];

// AXIS_TC[axis][piece] = twist the renaming rotation gives to a corner
// piece; AXIS_TE likewise for edges (0/1 flip). Axis 0 is the identity.
const AXIS_TC: readonly (readonly number[])[] = [
  [0, 0, 0, 0, 0, 0, 0, 0],
  [1, 2, 1, 2, 2, 1, 2, 1],
  [2, 1, 2, 1, 1, 2, 1, 2],
];
const AXIS_TE: readonly (readonly number[])[] = [
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1],
  [0, 1, 0, 1, 0, 1, 0, 1, 0, 0, 0, 0],
];

/** The cube with its faces renamed for `axis` (0 = U/D, 1 = R/L, 2 = F/B). */
export function relabelCube(c: CubeState, axis: number): CubeState {
  if (axis === 0) return cloneCube(c);
  const pc = AXIS_PC[axis], pe = AXIS_PE[axis];
  const tc = AXIS_TC[axis], te = AXIS_TE[axis];
  const out = solvedCube();
  for (let i = 0; i < 8; i++) {
    out.cp[pc[i]] = pc[c.cp[i]];
    out.co[pc[i]] = (c.co[i] + tc[c.cp[i]] - tc[i] + 3) % 3;
  }
  for (let i = 0; i < 12; i++) {
    out.ep[pe[i]] = pe[c.ep[i]];
    out.eo[pe[i]] = (c.eo[i] + te[c.ep[i]] + te[i]) % 2;
  }
  return out;
}

/** A move of the relabelled cube, translated back to a move of the cube. */
export function unmapMove(m: number, axis: number): number {
  if (axis === 0) return m;
  return AXIS_FACE_INV[axis][(m / 3) | 0] * 3 + (m % 3);
}

// ---------------------------------------------------------------------------
// Coordinates
// ---------------------------------------------------------------------------

const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];

// Binomial coefficients C[n][k], n <= 12.
const CNK: number[][] = [];
for (let n = 0; n <= 12; n++) {
  CNK.push([]);
  for (let k = 0; k <= 12; k++) {
    if (k === 0 || k === n) CNK[n][k] = 1;
    else if (k > n) CNK[n][k] = 0;
    else CNK[n][k] = CNK[n - 1][k - 1] + CNK[n - 1][k];
  }
}

/** Lehmer code of a permutation (0..n!-1). */
export function permIndex(p: ArrayLike<number>): number {
  return permIndexN(p, p.length);
}

/** Lehmer code of the first n entries of p (a permutation of 0..n-1). */
export function permIndexN(p: ArrayLike<number>, n: number): number {
  let idx = 0;
  for (let i = 0; i < n; i++) {
    let smaller = 0;
    for (let j = i + 1; j < n; j++) if (p[j] < p[i]) smaller++;
    idx += smaller * FACT[n - 1 - i];
  }
  return idx;
}

/** Inverse of permIndex: fills `out` with the permutation of 0..n-1. */
export function unrankPerm(idx: number, n: number, out: number[]): void {
  const rest: number[] = [];
  for (let i = 0; i < n; i++) rest.push(i);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const d = (idx / f) | 0;
    idx -= d * f;
    out[i] = rest[d];
    rest.splice(d, 1);
  }
}

/** Corner twist: base-3 number of the first seven corner orientations. */
export function twistOf(co: ArrayLike<number>): number {
  let t = 0;
  for (let i = 6; i >= 0; i--) t = t * 3 + co[i];
  return t;
}

/** Edge flip: binary number of the first eleven edge orientations. */
export function flipOf(eo: ArrayLike<number>): number {
  let f = 0;
  for (let i = 10; i >= 0; i--) f = f * 2 + eo[i];
  return f;
}

// The slice edges are the four edges whose cubie number is 8..11 (FR, FL, BL,
// BR). The slice coordinate is the combinatorial rank of the four edge
// positions holding them (colex order): for the sorted positions q0<q1<q2<q3,
// rank = C(q0,1)+C(q1,2)+C(q2,3)+C(q3,4). Solved: positions 8,9,10,11 -> 494.
export function sliceOf(ep: ArrayLike<number>): number {
  let idx = 0;
  let k = 0;
  for (let i = 0; i < 12; i++) {
    if (ep[i] >= 8) {
      k++;
      idx += CNK[i][k];
    }
  }
  return idx;
}

/** Corner permutation coordinate (Lehmer code of cp). */
export function cpOf(cp: ArrayLike<number>): number {
  return permIndex(cp);
}

/** Edge permutation of the eight non-slice edges (positions 0..7). */
export function epOf(ep: ArrayLike<number>): number {
  let idx = 0;
  for (let i = 0; i < 8; i++) {
    let smaller = 0;
    for (let j = i + 1; j < 8; j++) if (ep[j] < ep[i]) smaller++;
    idx += smaller * FACT[7 - i];
  }
  return idx;
}

/** Permutation of the four slice edges inside the middle layer (0..23). */
export function slicePermOf(ep: ArrayLike<number>): number {
  let idx = 0;
  for (let i = 0; i < 4; i++) {
    let smaller = 0;
    for (let j = i + 1; j < 4; j++) if (ep[8 + j] < ep[8 + i]) smaller++;
    idx += smaller * FACT[3 - i];
  }
  return idx;
}

// ---------------------------------------------------------------------------
// Tables
// ---------------------------------------------------------------------------

// Phase-2 moves: U, U2, U', D, D2, D', R2, L2, F2, B2 (indices into the 18).
export const P2_MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];

export interface Tables {
  twistMove: Int32Array; // [2187][18]
  flipMove: Int32Array; // [2048][18]
  sliceMove: Int32Array; // [495][18]
  cpMove: Int32Array; // [40320][10] phase-2 moves only
  epMove: Int32Array; // [40320][10]
  spMove: Int32Array; // [24][10]
  sliceTwistPrune: Int8Array; // [495][2187]
  sliceFlipPrune: Int8Array; // [495][2048]
  sliceCornerPrune: Int8Array; // [24][40320]
  sliceEdgePrune: Int8Array; // [24][40320]
}

function buildOrientationMoveTables(): { twistMove: Int32Array; flipMove: Int32Array } {
  const twistMove = new Int32Array(2187 * 18);
  const flipMove = new Int32Array(2048 * 18);
  // `base` is never written to; each move is applied by copying it into
  // scratch A and then ping-ponging between A and B.
  const co = new Int8Array(8);
  const coA = new Int8Array(8);
  const coB = new Int8Array(8);
  for (let t = 0; t < 2187; t++) {
    let x = t, sum = 0;
    for (let i = 0; i < 7; i++) { co[i] = x % 3; sum += co[i]; x = (x / 3) | 0; }
    co[7] = (3 - (sum % 3)) % 3;
    for (let m = 0; m < 18; m++) {
      const f = (m / 3) | 0;
      const times = (m % 3) + 1;
      coA.set(co);
      let src: Int8Array = coA, dst: Int8Array = coB;
      for (let k = 0; k < times; k++) {
        const cpT = CP_TURN[f], coT = CO_TURN[f];
        for (let to = 0; to < 8; to++) {
          const from = cpT[to];
          dst[to] = (src[from] + coT[to]) % 3;
        }
        const tmp = src; src = dst; dst = tmp;
      }
      twistMove[t * 18 + m] = twistOf(src);
    }
  }
  const eo = new Int8Array(12);
  const eoA = new Int8Array(12);
  const eoB = new Int8Array(12);
  for (let f0 = 0; f0 < 2048; f0++) {
    let x = f0;
    for (let i = 0; i < 11; i++) { eo[i] = x & 1; x >>= 1; }
    // keep the total flip even (the 12th orientation is determined)
    let sum = 0;
    for (let i = 0; i < 11; i++) sum += eo[i];
    eo[11] = sum & 1;
    for (let m = 0; m < 18; m++) {
      const f = (m / 3) | 0;
      const times = (m % 3) + 1;
      eoA.set(eo);
      let src: Int8Array = eoA, dst: Int8Array = eoB;
      for (let k = 0; k < times; k++) {
        const epT = EP_TURN[f], eoT = EO_TURN[f];
        for (let to = 0; to < 12; to++) {
          const from = epT[to];
          dst[to] = src[from] ^ eoT[to];
        }
        const tmp = src; src = dst; dst = tmp;
      }
      flipMove[f0 * 18 + m] = flipOf(src);
    }
  }
  return { twistMove, flipMove };
}

function buildSliceMoveTable(): Int32Array {
  const sliceMove = new Int32Array(495 * 18);
  const ep = new Int8Array(12);
  const epA = new Int8Array(12);
  const epB = new Int8Array(12);
  const pos = [0, 0, 0, 0];
  for (let s = 0; s < 495; s++) {
    // unrank the 4-combination (colex): largest q3 with C(q3,4) <= s, ...
    let rem = s;
    let prev = 12;
    for (let k = 4; k >= 1; k--) {
      let q = k - 1;
      while (q + 1 < prev && CNK[q + 1][k] <= rem) q++;
      pos[k - 1] = q;
      rem -= CNK[q][k];
      prev = q;
    }
    // build an edge array: slice edges 8..11 at pos[], other edges 0..7 elsewhere
    let nxt = 0;
    let pi = 0;
    for (let i = 0; i < 12; i++) {
      if (pi < 4 && pos[pi] === i) { ep[i] = 8 + pi; pi++; }
      else { ep[i] = nxt; nxt++; }
    }
    for (let m = 0; m < 18; m++) {
      const f = (m / 3) | 0;
      const times = (m % 3) + 1;
      epA.set(ep);
      let src: Int8Array = epA, dst: Int8Array = epB;
      for (let k = 0; k < times; k++) {
        const epT = EP_TURN[f];
        for (let to = 0; to < 12; to++) dst[to] = src[epT[to]];
        const tmp = src; src = dst; dst = tmp;
      }
      sliceMove[s * 18 + m] = sliceOf(src);
    }
  }
  return sliceMove;
}

function buildPermMoveTables(): { cpMove: Int32Array; epMove: Int32Array; spMove: Int32Array } {
  const cpMove = new Int32Array(40320 * 10);
  const epMove = new Int32Array(40320 * 10);
  const spMove = new Int32Array(24 * 10);
  const p = [0, 0, 0, 0, 0, 0, 0, 0];
  const pA = [0, 0, 0, 0, 0, 0, 0, 0];
  const pB = [0, 0, 0, 0, 0, 0, 0, 0];
  for (let c = 0; c < 40320; c++) {
    unrankPerm(c, 8, p);
    for (let mi = 0; mi < 10; mi++) {
      const m = P2_MOVES[mi];
      const f = (m / 3) | 0;
      const times = (m % 3) + 1;
      for (let i = 0; i < 8; i++) pA[i] = p[i];
      let src: number[] = pA, dst: number[] = pB;
      for (let k = 0; k < times; k++) {
        const cpT = CP_TURN[f];
        for (let to = 0; to < 8; to++) dst[to] = src[cpT[to]];
        const tmp = src; src = dst; dst = tmp;
      }
      cpMove[c * 10 + mi] = permIndex(src);
    }
  }
  // Edge tables need the full 12-edge array: a quarter turn of R, F, L or B
  // moves slice edges into UD positions and back, so tracking only the eight
  // UD positions through the intermediate turns loses them.
  const e12 = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
  const eA = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
  const eB = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
  for (let c = 0; c < 40320; c++) {
    unrankPerm(c, 8, p);
    for (let i = 0; i < 8; i++) e12[i] = p[i];
    for (let j = 0; j < 4; j++) e12[8 + j] = 8 + j;
    for (let mi = 0; mi < 10; mi++) {
      const m = P2_MOVES[mi];
      const f = (m / 3) | 0;
      const times = (m % 3) + 1;
      for (let i = 0; i < 12; i++) eA[i] = e12[i];
      let src: number[] = eA, dst: number[] = eB;
      for (let k = 0; k < times; k++) {
        const epT = EP_TURN[f];
        for (let to = 0; to < 12; to++) dst[to] = src[epT[to]];
        const tmp = src; src = dst; dst = tmp;
      }
      epMove[c * 10 + mi] = permIndexN(src, 8);
    }
  }
  const q = [0, 0, 0, 0];
  for (let s = 0; s < 24; s++) {
    unrankPerm(s, 4, q);
    for (let i = 0; i < 8; i++) e12[i] = i;
    for (let j = 0; j < 4; j++) e12[8 + j] = 8 + q[j];
    for (let mi = 0; mi < 10; mi++) {
      const m = P2_MOVES[mi];
      const f = (m / 3) | 0;
      const times = (m % 3) + 1;
      for (let i = 0; i < 12; i++) eA[i] = e12[i];
      let src: number[] = eA, dst: number[] = eB;
      for (let k = 0; k < times; k++) {
        const epT = EP_TURN[f];
        for (let to = 0; to < 12; to++) dst[to] = src[epT[to]];
        const tmp = src; src = dst; dst = tmp;
      }
      const sp = [src[8] - 8, src[9] - 8, src[10] - 8, src[11] - 8];
      spMove[s * 10 + mi] = permIndex(sp);
    }
  }
  return { cpMove, epMove, spMove };
}

/** Breadth-first distances over a product space, from one start state. */
function bfsProduct(
  size: number,
  start: number,
  moves: number,
  next: (cur: number, move: number) => number,
): Int8Array {
  const dist = new Int8Array(size);
  dist.fill(-1);
  const queue = new Int32Array(size);
  dist[start] = 0;
  queue[0] = start;
  let qh = 0, qt = 1;
  while (qh < qt) {
    const cur = queue[qh++];
    const d = dist[cur] + 1;
    for (let m = 0; m < moves; m++) {
      const ni = next(cur, m);
      if (dist[ni] < 0) {
        dist[ni] = d;
        queue[qt++] = ni;
      }
    }
  }
  return dist;
}

export function buildTables(): Tables {
  const { twistMove, flipMove } = buildOrientationMoveTables();
  const sliceMove = buildSliceMoveTable();
  const { cpMove, epMove, spMove } = buildPermMoveTables();

  // Phase-1 pruning: (slice, twist) and (slice, flip). Every one of the 18
  // moves is needed: a U/D move permutes cubies among positions, which
  // changes these position-indexed coordinates (it only leaves the
  // orientations of the individual cubies alone).
  const sliceTwistPrune = bfsProduct(495 * 2187, 494 * 2187 + 0, 18, (cur, m) => {
    const s = (cur / 2187) | 0, t = cur % 2187;
    return sliceMove[s * 18 + m] * 2187 + twistMove[t * 18 + m];
  });
  const sliceFlipPrune = bfsProduct(495 * 2048, 494 * 2048 + 0, 18, (cur, m) => {
    const s = (cur / 2048) | 0, f0 = cur % 2048;
    return sliceMove[s * 18 + m] * 2048 + flipMove[f0 * 18 + m];
  });
  // Phase-2 pruning: (slice-perm, corner-perm) and (slice-perm, edge-perm).
  const sliceCornerPrune = bfsProduct(24 * 40320, 0, 10, (cur, mi) => {
    const s = (cur / 40320) | 0, c = cur % 40320;
    return spMove[s * 10 + mi] * 40320 + cpMove[c * 10 + mi];
  });
  const sliceEdgePrune = bfsProduct(24 * 40320, 0, 10, (cur, mi) => {
    const s = (cur / 40320) | 0, e = cur % 40320;
    return spMove[s * 10 + mi] * 40320 + epMove[e * 10 + mi];
  });

  return {
    twistMove, flipMove, sliceMove, cpMove, epMove, spMove,
    sliceTwistPrune, sliceFlipPrune, sliceCornerPrune, sliceEdgePrune,
  };
}

// ---------------------------------------------------------------------------
// Search
// ---------------------------------------------------------------------------

export interface Budget {
  nodes: number;
  maxNodes: number;
  dead: boolean;
  /** Nodes used by the current top-level call (collection or one phase-2 search). */
  callNodes: number;
  /** Cap for the current call; 0 means no cap. */
  callMax: number;
  /** True when the current call hit its cap. */
  callDead: boolean;
}

function newBudget(maxNodes: number): Budget {
  return { nodes: 0, maxNodes, dead: false, callNodes: 0, callMax: 0, callDead: false };
}

/** Starts a new top-level call with its own node cap. */
function beginCall(b: Budget, callMax: number): void {
  b.callNodes = 0;
  b.callMax = callMax;
  b.callDead = false;
}

/** Charges one search node; false when a cap (call or global) is hit. */
function tick(b: Budget): boolean {
  b.nodes++;
  b.callNodes++;
  if (b.nodes >= b.maxNodes) { b.dead = true; return false; }
  if (b.callMax > 0 && b.callNodes >= b.callMax) { b.callDead = true; return false; }
  return true;
}

// Two moves on opposite faces commute, so in a shortest solution an
// opposite-face pair always appears in one fixed order (U before D, R before
// L, F before B); two moves on the same face in a row combine into one. The
// search therefore skips a move whose face equals the previous move's face,
// or whose face is opposite the previous face with the larger face index.
function moveAllowed(m: number, lastFace: number): boolean {
  if (lastFace < 0) return true;
  const f = (m / 3) | 0;
  if (f === lastFace) return false;
  if (((lastFace + 3) % 6) === f && lastFace > f) return false;
  return true;
}

/**
 * Collects phase-1 solutions of length at most `maxDepth` (sequences that
 * bring twist, flip and slice to solved), up to `maxSolutions`, in
 * deterministic lexicographic move order. `prefix` forces the solution to
 * start with those moves (used to spread the collection over the whole
 * search tree instead of clustering it in the lexicographically first
 * branches). Branches that reach the phase-1 solved state are pruned, not
 * extended: extending one by j phase-2 moves can never beat the shorter
 * solution in total, since the phase-2 distance can drop by at most j.
 *
 * Note the search starts at maxDepth directly, not at the pruning lower
 * bound: the lower bound of phase 1 is only ~7, while real phase-1 solutions
 * are 11+ moves, so proving that no shorter solution exists would burn the
 * whole budget before a single solution is found.
 */
function collectPhase1(
  T: Tables, twist: number, flip: number, slice: number,
  maxDepth: number, maxSolutions: number, budget: Budget, out: number[][],
  prefix: number[] = [],
): void {
  const moves = new Int8Array(24);
  const stPrune = T.sliceTwistPrune, sfPrune = T.sliceFlipPrune;
  const twM = T.twistMove, flM = T.flipMove, slM = T.sliceMove;
  // Cap on solutions added by this call (out may already hold solutions from
  // earlier calls, e.g. other first-move partitions).
  const startCount = out.length;
  const capped = (): boolean => out.length - startCount >= maxSolutions;
  // Apply the required prefix first.
  let tw = twist, fl = flip, sl = slice;
  let lastFace = -1;
  for (let i = 0; i < prefix.length; i++) {
    const m = prefix[i];
    moves[i] = m;
    tw = twM[tw * 18 + m];
    fl = flM[fl * 18 + m];
    sl = slM[sl * 18 + m];
    lastFace = (m / 3) | 0;
  }
  function dfs(tw: number, fl: number, sl: number, depth: number, lastFace: number): void {
    if (budget.dead || budget.callDead || capped()) return;
    if (!tick(budget)) return;
    const h = stPrune[sl * 2187 + tw] > sfPrune[sl * 2048 + fl]
      ? stPrune[sl * 2187 + tw] : sfPrune[sl * 2048 + fl];
    if (h > maxDepth - depth) return;
    if (tw === 0 && fl === 0 && sl === 494) {
      out.push(Array.from(moves.subarray(0, depth)));
      return;
    }
    if (depth === maxDepth) return;
    for (let m = 0; m < 18; m++) {
      if (!moveAllowed(m, lastFace)) continue;
      moves[depth] = m;
      dfs(twM[tw * 18 + m], flM[fl * 18 + m], slM[sl * 18 + m], depth + 1, (m / 3) | 0);
      if (budget.dead || budget.callDead || capped()) return;
    }
  }
  dfs(tw, fl, sl, prefix.length, lastFace);
}

/**
 * Phase-2 IDA*: the shortest phase-2 sequence (length <= limit) solving a G1
 * state, or null. Iterative deepening from the pruning lower bound, so the
 * first solution found is minimal for this state.
 */
function phase2Search(
  T: Tables, cp: number, ep: number, sp: number,
  limit: number, budget: Budget,
): number[] | null {
  const scPrune = T.sliceCornerPrune, sePrune = T.sliceEdgePrune;
  const cpM = T.cpMove, epM = T.epMove, spM = T.spMove;
  const moves = new Int8Array(24);
  const h0 = scPrune[sp * 40320 + cp] > sePrune[sp * 40320 + ep]
    ? scPrune[sp * 40320 + cp] : sePrune[sp * 40320 + ep];
  if (h0 > limit) return null;
  function dfs(c: number, e: number, s: number, depth: number, lim: number, lastFace: number): number[] | null {
    if (budget.dead || budget.callDead) return null;
    if (!tick(budget)) return null;
    const h = scPrune[s * 40320 + c] > sePrune[s * 40320 + e]
      ? scPrune[s * 40320 + c] : sePrune[s * 40320 + e];
    if (h > lim - depth) return null;
    if (c === 0 && e === 0 && s === 0) return Array.from(moves.subarray(0, depth));
    if (depth === lim) return null;
    for (let mi = 0; mi < 10; mi++) {
      const m = P2_MOVES[mi];
      if (!moveAllowed(m, lastFace)) continue;
      moves[depth] = m;
      const r = dfs(cpM[c * 10 + mi], epM[e * 10 + mi], spM[s * 10 + mi], depth + 1, lim, (m / 3) | 0);
      if (r !== null) return r;
      if (budget.dead || budget.callDead) return null;
    }
    return null;
  }
  for (let lim = h0; lim <= limit; lim++) {
    const r = dfs(cp, ep, sp, 0, lim, -1);
    if (r !== null) return r;
    if (budget.dead || budget.callDead) return null;
  }
  return null;
}

export interface SolveOptions {
  /** Node budget for one cube (phase-1 collection + phase-2 searches). */
  maxNodes?: number;
  /** Stop improving once a solution this short (or shorter) is found. */
  targetLength?: number;
  /** Phase-1 max-depths to collect, in order (solutions of length <= depth). */
  phase1Depths?: number[];
  /** Cap on phase-1 solutions collected per depth. */
  maxPhase1PerDepth?: number;
  /** Node cap for one phase-1 collection call. */
  phase1CallCap?: number;
  /** Node cap for one phase-2 search call. */
  phase2CallCap?: number;
  /** Axes to try, in order: 0 = U/D, 1 = R/L, 2 = F/B. Default all three. */
  axes?: number[];
}

export interface SolveStats {
  nodes?: number;
  lb1?: number;
  bestLen?: number;
  depthsTried?: number;
  budgetDead?: boolean;
  p1Found?: number;
  p2Calls?: number;
  p2Solved?: number;
  p2Nodes?: number;
  /** Histogram "len1:h2" -> count, for the collected phase-1 states. */
  poolHist?: Record<string, number>;
  /** Distinct G1 states seen. */
  distinctStates?: number;
}

/** Debug helper (not used by main.ts): shortest phase-2 sequence for a G1
 * state given by its coordinates, or null. */
export function debugPhase2(T: Tables, cp: number, ep: number, sp: number, limit: number): number[] | null {
  const budget = newBudget(100000000);
  beginCall(budget, 100000000);
  return phase2Search(T, cp, ep, sp, limit, budget);
}

/**
 * Solves one cube (given as a facelet string). Returns the move numbers of
 * the shortest solution found within the node budget, or null when the input
 * names no cube. Deterministic: the same input always yields the same moves.
 *
 * The search is run once per axis (U/D, R/L, F/B): each axis is an
 * independent two-phase decomposition of the same cube, and the shortest
 * solution over the axes wins. The node budget is shared across the axes,
 * split so that an axis that finishes early leaves its share to the rest.
 */
export function solveCube(facelets: string, T: Tables, opts: SolveOptions = {}, stats?: SolveStats): number[] | null {
  const cube = parseFacelets(facelets.trim());
  if (cube === null) return null;
  if (isSolved(cube)) return [];

  const maxNodes = opts.maxNodes ?? 32000000;
  const targetLength = opts.targetLength ?? 17;
  const axes = opts.axes ?? [0, 1, 2];

  let best: number[] | null = null;
  let bestLen = Infinity;
  let used = 0;
  for (let ai = 0; ai < axes.length; ai++) {
    if (bestLen <= targetLength || used >= maxNodes) break;
    const axis = axes[ai];
    // Remaining budget, split evenly over the axes still to try.
    const perAxis = Math.ceil((maxNodes - used) / (axes.length - ai));
    const budget = newBudget(perAxis);
    const rel = relabelCube(cube, axis);
    const moves = solveCubeState(rel, T, opts, budget, bestLen, stats);
    used += budget.nodes;
    if (moves !== null && moves.length < bestLen) {
      bestLen = moves.length;
      best = moves.map((m) => unmapMove(m, axis));
    }
  }
  if (stats) {
    stats.nodes = used;
    stats.bestLen = bestLen;
    stats.budgetDead = used >= maxNodes;
  }
  return best;
}

/**
 * The single-axis two-phase search for one cube state: collects phase-1
 * solutions, runs phase 2 on the most promising ones, and returns the
 * shortest total found (in this cube's own frame), or null. `targetLen` is
 * the length to beat (the best solution found on an earlier axis, or
 * Infinity); only strictly shorter solutions are accepted. `budget` is this
 * call's own node budget.
 */
function solveCubeState(cube: CubeState, T: Tables, opts: SolveOptions, budget: Budget, targetLen: number, stats?: SolveStats): number[] | null {
  const targetLength = opts.targetLength ?? 17;
  const depths = opts.phase1Depths ?? [11, 12, 13];
  const maxPerDepth = opts.maxPhase1PerDepth ?? 2000;
  const phase1CallCap = opts.phase1CallCap ?? 1500000;
  const phase2CallCap = opts.phase2CallCap ?? 400000;

  const tw0 = twistOf(cube.co), fl0 = flipOf(cube.eo), sl0 = sliceOf(cube.ep);
  const lb1 = Math.max(
    T.sliceTwistPrune[sl0 * 2187 + tw0],
    T.sliceFlipPrune[sl0 * 2048 + fl0],
  );
  if (stats) stats.lb1 = lb1;

  let best: number[] | null = null;
  let bestLen = targetLen;

  // One phase-1 solution -> its G1 state (corner/edge permutation + slice
  // permutation after applying it to the scrambled cube).
  function phase2State(moves: number[]): { cp: number; ep: number; sp: number; h2: number } {
    const c = cloneCube(cube);
    for (const m of moves) applyMove(c, m);
    const cp = cpOf(c.cp), ep = epOf(c.ep), sp = slicePermOf(c.ep);
    const h2 = Math.max(
      T.sliceCornerPrune[sp * 40320 + cp],
      T.sliceEdgePrune[sp * 40320 + ep],
    );
    return { cp, ep, sp, h2 };
  }

  // Try the phase-2 search for one phase-1 solution, keeping the best total.
  function tryState(moves1: number[], st: { cp: number; ep: number; sp: number; h2: number }): void {
    if (budget.dead) return;
    const len1 = moves1.length;
    if (len1 + st.h2 >= bestLen) return;
    // With no length to beat, allow a generous phase-2 limit (a G1 state is
    // always solvable within 18 phase-2 moves, and typically needs about 9,
    // so 24 - len1 leaves ample room); otherwise only accept improvements
    // over the current best.
    const limit = bestLen === Infinity ? 24 - len1 : bestLen - len1 - 1;
    if (limit < st.h2) return;
    beginCall(budget, phase2CallCap);
    const before = budget.nodes;
    if (stats) stats.p2Calls = (stats.p2Calls ?? 0) + 1;
    const sol2 = phase2Search(T, st.cp, st.ep, st.sp, limit, budget);
    if (stats) stats.p2Nodes = (stats.p2Nodes ?? 0) + (budget.nodes - before);
    if (sol2 !== null) {
      if (stats) stats.p2Solved = (stats.p2Solved ?? 0) + 1;
      const total = len1 + sol2.length;
      if (total < bestLen) {
        bestLen = total;
        best = moves1.concat(sol2);
      }
    }
  }

  // Collect phase-1 solutions depth by depth; after each depth, run phase 2
  // on the new states, most promising (shortest lower bound) first.
  // Collection is partitioned by first move: the lexicographically first
  // solutions of a depth-first search share long prefixes, so their G1 states
  // are strongly correlated; spreading the collection over all 18 first
  // moves gives a far more diverse pool for the same number of solutions.
  const seen = new Set<number>();
  for (const maxDepth of depths) {
    if (budget.dead || bestLen <= targetLength) break;
    const sols: number[][] = [];
    const perFirst = Math.max(1, Math.ceil(maxPerDepth / 18));
    for (let fm = 0; fm < 18; fm++) {
      if (budget.dead || bestLen <= targetLength) break;
      beginCall(budget, phase1CallCap);
      collectPhase1(T, tw0, fl0, sl0, maxDepth, perFirst, budget, sols, [fm]);
    }
    if (stats) stats.p1Found = (stats.p1Found ?? 0) + sols.length;
    const states: { moves1: number[]; st: { cp: number; ep: number; sp: number; h2: number } }[] = [];
    for (const s of sols) {
      const st = phase2State(s);
      // Two phase-1 solutions leading to the same G1 state are equivalent.
      const key = (st.cp * 40320 + st.ep) * 24 + st.sp;
      if (seen.has(key)) continue;
      seen.add(key);
      states.push({ moves1: s, st });
      if (stats) {
        const hk = `${s.length}:${st.h2}`;
        stats.poolHist = stats.poolHist ?? {};
        stats.poolHist[hk] = (stats.poolHist[hk] ?? 0) + 1;
      }
    }
    states.sort((a, b) =>
      (a.moves1.length + a.st.h2) - (b.moves1.length + b.st.h2) ||
      a.moves1.length - b.moves1.length);
    for (const { moves1, st } of states) {
      tryState(moves1, st);
      if (budget.dead || bestLen <= targetLength) break;
    }
    if (stats) stats.depthsTried = (stats.depthsTried ?? 0) + 1;
  }

  // Safety net: if no solution was found at all (no length to beat yet),
  // run a plain first-solution search with a generous limit.
  if (best === null && !budget.dead && targetLen === Infinity) {
    const sols: number[][] = [];
    beginCall(budget, phase1CallCap);
    collectPhase1(T, tw0, fl0, sl0, 14, 5, budget, sols);
    for (const s of sols) {
      const st = phase2State(s);
      beginCall(budget, phase2CallCap);
      const sol2 = phase2Search(T, st.cp, st.ep, st.sp, 24 - s.length, budget);
      if (sol2 !== null) { best = s.concat(sol2); bestLen = best.length; break; }
      if (budget.dead) break;
    }
  }

  if (stats) {
    stats.distinctStates = (stats.distinctStates ?? 0) + seen.size;
  }
  return best;
}
