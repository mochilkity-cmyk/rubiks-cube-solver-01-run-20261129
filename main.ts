// Rubik's Cube solver: Herbert Kociemba's two-phase algorithm, written from scratch.
// Phase 1 drives a cube into the subgroup H = <U, D, R2, L2, F2, B2> (all corners and
// edges oriented, the four middle-slice edges inside the slice); phase 2 solves inside H.
// Coordinates: twist (2187), flip (2048), FRtoBR slice edges (11880), URFtoDLF corners
// (20160), URtoDF edges (20160). Pruning tables are combined-coordinate BFS distances
// (slice+twist, slice+flip, slice+corner-perm+parity, slice+edge-perm+parity), built once
// at startup with a queue BFS. The search targets a TOTAL solution length directly:
// it first tries totals 20, 21, 22, then improves downward one move at a time, each
// attempt capped by a fixed node budget. Everything is budgeted by counted nodes, never
// by the wall clock, so two runs on the same set write byte-identical outputs.
// Node 22, standard library only, erasable TypeScript only, no network, no clock reads.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const INPUT_DIR = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const OUTPUT_DIR = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

// ------------------------------------------------------------------ fixed budgets
// Node budgets are the ONLY budget: no clock is ever read.
const FIRST_TOTALS = [22, 23, 24]; // a first solution: 22 almost always answers fast
const FIRST_CAP = 2_500_000; // nodes per first-solution attempt
const IMPROVE_FLOOR = 15; // never try to improve below this total length
const IMPROVE_CAP = 10_000_000; // nodes per improvement attempt (one total length)
const IMPROVE_TOTAL = 30_000_000; // nodes over all improvement attempts, per cube

// ------------------------------------------------------------------ faces and moves
const FACES = 'URFDLB';
// Move number m = face * 3 + power (0 = quarter turn, 1 = half, 2 = counter-quarter).
const moveName = (m: number): string => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];
// Phase 2 moves: U, U2, U', R2, F2, D, D2, D', L2, B2.
const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];
const IS_P2 = new Uint8Array(18);
for (const m of MOVES2) IS_P2[m] = 1;

// Moves allowed after a move on face `last` (6 = no previous move): never the same face
// twice running, and opposite faces only in the order U before D, R before L, F before B.
function allowedMoves(moves: number[]): Int8Array[] {
  const out: Int8Array[] = [];
  for (let last = 0; last < 7; last++) {
    const list: number[] = [];
    for (const m of moves) {
      const f = (m / 3) | 0;
      if (last === 6 || (f !== last && f !== last - 3)) list.push(m);
    }
    out.push(Int8Array.from(list));
  }
  return out;
}
const NEXT1 = allowedMoves(Array.from({ length: 18 }, (_, i) => i));
const NEXT2 = allowedMoves(MOVES2);

// ------------------------------------------------------------------ cubie cube
// Corners URF, UFL, ULB, UBR, DFR, DLF, DBL, DRB; edges UR, UF, UL, UB, DR, DF, DL,
// DB, FR, FL, BL, BR. The six quarter turns as cubie permutations and orientation
// deltas (Kociemba's move cubes).
const URF = 0, UFL = 1, ULB = 2, UBR = 3, DFR = 4, DLF = 5, DBL = 6, DRB = 7;
const UR = 0, UF = 1, UL = 2, UB = 3, DR = 4, DF = 5, DL = 6, DB = 7, FR = 8, FL = 9, BL = 10, BR = 11;
interface MoveCube { cp: number[]; co: number[]; ep: number[]; eo: number[] }
const BASIC: MoveCube[] = [
  { cp: [UBR, URF, UFL, ULB, DFR, DLF, DBL, DRB], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [UB, UR, UF, UL, DR, DF, DL, DB, FR, FL, BL, BR], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [DFR, UFL, ULB, URF, DRB, DLF, DBL, UBR], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [FR, UF, UL, UB, BR, DF, DL, DB, DR, FL, BL, UR], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [UFL, DLF, ULB, UBR, URF, DFR, DBL, DRB], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [UR, FL, UL, UB, DR, FR, DL, DB, UF, DF, BL, BR], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] },
  { cp: [URF, UFL, ULB, UBR, DLF, DBL, DRB, DFR], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [UR, UF, UL, UB, DF, DL, DB, DR, FR, FL, BL, BR], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [URF, ULB, DBL, UBR, DFR, UFL, DLF, DRB], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [UR, UF, BL, UB, DR, DF, FL, DB, FR, UL, DL, BR], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [URF, UFL, UBR, DRB, DFR, DLF, ULB, DBL], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [UR, UF, UL, BR, DR, DF, DL, BL, FR, FL, UB, DB], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] },
];

class Cubie {
  cp: number[]; co: number[]; ep: number[]; eo: number[];
  constructor() {
    this.cp = [0, 1, 2, 3, 4, 5, 6, 7];
    this.co = [0, 0, 0, 0, 0, 0, 0, 0];
    this.ep = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
    this.eo = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
  }
  cornerMultiply(m: MoveCube): void {
    const cp = new Array<number>(8);
    const co = new Array<number>(8);
    for (let to = 0; to < 8; to++) {
      const from = m.cp[to];
      cp[to] = this.cp[from];
      co[to] = (this.co[from] + m.co[to]) % 3;
    }
    this.cp = cp; this.co = co;
  }
  edgeMultiply(m: MoveCube): void {
    const ep = new Array<number>(12);
    const eo = new Array<number>(12);
    for (let to = 0; to < 12; to++) {
      const from = m.ep[to];
      ep[to] = this.ep[from];
      eo[to] = (this.eo[from] + m.eo[to]) % 2;
    }
    this.ep = ep; this.eo = eo;
  }
  // Applies move number m (face*3+power) to this cube.
  turn(m: number): void {
    const face = BASIC[(m / 3) | 0];
    for (let k = 0; k <= m % 3; k++) { this.cornerMultiply(face); this.edgeMultiply(face); }
  }
  isSolved(): boolean {
    for (let i = 0; i < 8; i++) if (this.cp[i] !== i || this.co[i] !== 0) return false;
    for (let i = 0; i < 12; i++) if (this.ep[i] !== i || this.eo[i] !== 0) return false;
    return true;
  }
}

// Facelet positions (0-based into the 54-letter string, faces U R F D L B) of each
// corner and edge, and the colour letters of each cubie, in Kociemba's order.
const f = (face: string, n: number): number => 9 * FACES.indexOf(face) + n - 1;
const CORNER_FACELET = [
  [f('U', 9), f('R', 1), f('F', 3)], [f('U', 7), f('F', 1), f('L', 3)],
  [f('U', 1), f('L', 1), f('B', 3)], [f('U', 3), f('B', 1), f('R', 3)],
  [f('D', 3), f('F', 9), f('R', 7)], [f('D', 1), f('L', 9), f('F', 7)],
  [f('D', 7), f('B', 9), f('L', 7)], [f('D', 9), f('R', 9), f('B', 7)],
];
const EDGE_FACELET = [
  [f('U', 6), f('R', 2)], [f('U', 8), f('F', 2)], [f('U', 4), f('L', 2)], [f('U', 2), f('B', 2)],
  [f('D', 6), f('R', 8)], [f('D', 2), f('F', 8)], [f('D', 4), f('L', 8)], [f('D', 8), f('B', 8)],
  [f('F', 6), f('R', 4)], [f('F', 4), f('L', 6)], [f('B', 6), f('L', 4)], [f('B', 4), f('R', 6)],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

/** The cubie cube a 54-letter facelet string names, or null when it names no cube. */
function fromFacelets(s: string): Cubie | null {
  if (!/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const c = new Cubie();
  const seenC = new Set<number>();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const col1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const col2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex((cc) => cc[0] === s[CORNER_FACELET[i][ori]] && cc[1] === col1 && cc[2] === col2);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    c.cp[i] = j;
    c.co[i] = ori;
  }
  const seenE = new Set<number>();
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]];
    const b = s[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) {
      j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a);
      o = 1;
    }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    c.ep[i] = j;
    c.eo[i] = o;
  }
  return c;
}

// ------------------------------------------------------------------ combinatorics
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320, 362880, 3628800, 39916800, 479001600];
function cnk(n: number, k: number): number {
  if (k < 0 || k > n) return 0;
  if (k > n - k) k = n - k;
  let r = 1;
  for (let i = 0; i < k; i++) r = (r * (n - i)) / (i + 1);
  return r;
}

/**
 * Index of a partial permutation: `perm` holds N cubies (a permutation of 0..N-1) and
 * `vals` lists the k cubies tracked. index = combinationRank * k! + lehmerRank, where
 * the combination ranks WHICH positions hold the tracked cubies and the Lehmer code
 * ranks their ORDER there. `fromEnd` ranks the combination from the far end, so the
 * solved set (the tracked cubies sitting in the LAST k positions) ranks 0; otherwise
 * the solved set (tracked cubies in the FIRST k positions) ranks 0.
 */
function permIndex(perm: number[], vals: number[], fromEnd: boolean): number {
  const n = perm.length;
  const k = vals.length;
  const inSet = new Uint8Array(n);
  for (const v of vals) inSet[v] = 1;
  let a = 0;
  let x = 0;
  if (fromEnd) {
    for (let j = n - 1; j >= 0; j--) {
      if (inSet[perm[j]]) { a += cnk(n - 1 - j, x + 1); x++; }
    }
  } else {
    for (let j = 0; j < n; j++) {
      if (inSet[perm[j]]) { a += cnk(j, x + 1); x++; }
    }
  }
  // Lehmer code of the tracked values in ascending position order.
  const order: number[] = [];
  for (let j = 0; j < n; j++) if (inSet[perm[j]]) order.push(perm[j]);
  let b = 0;
  const rest = vals.slice();
  for (let i = 0; i < k; i++) {
    const r = rest.indexOf(order[i]);
    b = b * (k - i) + r;
    rest.splice(r, 1);
  }
  return a * FACT[k] + b;
}

/** Inverse of permIndex: writes the tracked cubies into `perm` (other slots stay -1). */
function permSet(perm: number[], index: number, vals: number[], fromEnd: boolean): void {
  const n = perm.length;
  const k = vals.length;
  const b = index % FACT[k];
  let a = (index / FACT[k]) | 0;
  // Unrank the combination: chosen positions, ascending.
  const pos: number[] = new Array<number>(k);
  if (fromEnd) {
    // a = sum_i C(N-1-c_i, k-i) with c_0 < ... < c_{k-1}; read off b_i = N-1-c_i.
    let rem = a;
    let prev = n; // b_i strictly decreasing, b_0 < n
    for (let i = 0; i < k; i++) {
      let bb = prev - 1;
      while (bb >= 0 && cnk(bb, k - i) > rem) bb--;
      // bb is the largest with C(bb, k-i) <= rem
      while (bb + 1 < prev && cnk(bb + 1, k - i) <= rem) bb++;
      pos[i] = n - 1 - bb;
      rem -= cnk(bb, k - i);
      prev = bb;
    }
  } else {
    let rem = a;
    let prev = n;
    for (let i = k - 1; i >= 0; i--) {
      let cc = prev - 1;
      while (cc >= 0 && cnk(cc, i + 1) > rem) cc--;
      while (cc + 1 < prev && cnk(cc + 1, i + 1) <= rem) cc++;
      pos[i] = cc;
      rem -= cnk(cc, i + 1);
      prev = cc;
    }
  }
  // Unrank the Lehmer code: the tracked values in ascending position order.
  let q = b;
  const rest = vals.slice();
  for (let i = 0; i < k; i++) {
    const ff = FACT[k - 1 - i];
    const r = (q / ff) | 0;
    q %= ff;
    perm[pos[i]] = rest[r];
    rest.splice(r, 1);
  }
}

// Twist: base-3 number of co[0..6] (co[7] follows from the orientation sum).
function twistGet(c: Cubie): number {
  let v = 0;
  for (let i = 0; i < 7; i++) v = 3 * v + c.co[i];
  return v;
}
function twistSet(c: Cubie, v: number): void {
  let parity = 0;
  for (let i = 6; i >= 0; i--) { c.co[i] = v % 3; parity += c.co[i]; v = (v / 3) | 0; }
  c.co[7] = (3 - (parity % 3)) % 3;
}
// Flip: base-2 number of eo[0..10] (eo[11] follows from the orientation sum).
function flipGet(c: Cubie): number {
  let v = 0;
  for (let i = 0; i < 11; i++) v = 2 * v + c.eo[i];
  return v;
}
function flipSet(c: Cubie, v: number): void {
  let parity = 0;
  for (let i = 10; i >= 0; i--) { c.eo[i] = v % 2; parity += c.eo[i]; v = (v / 2) | 0; }
  c.eo[11] = parity % 2;
}
// Corner permutation parity (inversion count of cp, mod 2).
function cornerParity(c: Cubie): number {
  let s = 0;
  for (let i = 7; i >= 1; i--) for (let j = i - 1; j >= 0; j--) if (c.cp[j] > c.cp[i]) s++;
  return s % 2;
}

// ------------------------------------------------------------------ tables
const N_TWIST = 2187;
const N_FLIP = 2048;
const N_FRTOBR = 11880; // slice combination (495) * slice permutation (24)
const N_SLICE = 495;
const N_URFTODLF = 20160; // corners 0..5: combination C(8,6)=28 * 6! = 20160
// The phase-2 edge coordinate (edges 0..5 among the 8 non-slice positions, 8P6 =
// 20160) is tracked through the pair URtoUL (edges 0..2, 1320) + UBtoDF (edges 3..5,
// 1320), merged at phase-1 leaves; see buildTables.

interface Tables {
  twistMove: Int32Array; flipMove: Int32Array; frtoBRMove: Int32Array;
  urftodlfMove: Int32Array; urtoDFMove: Int32Array; urtoULMove: Int32Array; ubtoDFMove: Int32Array;
  frtoBRSlice: Uint16Array; // [frtoBR] -> slice combination (frtoBR / 24)
  merge: Int32Array; // [urtoUL * 336 + ubtoDF] -> URtoDF (20160) or -1
  sliceTwist: Uint8Array; sliceFlip: Uint8Array;
  sliceURFtoDLFParity: Uint8Array; sliceURtoDFParity: Uint8Array;
}
let T: Tables | null = null;

function buildMoveTable(size: number, setCoord: (c: Cubie, i: number) => void, getCoord: (c: Cubie) => number): Int32Array {
  const table = new Int32Array(size * 18);
  const cube = new Cubie();
  for (let i = 0; i < size; i++) {
    setCoord(cube, i);
    for (let j = 0; j < 6; j++) {
      for (let k = 0; k < 3; k++) {
        cube.turn(j * 3);
        table[i * 18 + j * 3 + k] = getCoord(cube);
      }
      cube.turn(j * 3);
    }
  }
  return table;
}

/** BFS distances from the solved coordinate over the given moves (queue BFS). */
function pruningTable(size: number, moves: number[], next: (i: number, m: number) => number): Uint8Array {
  const table = new Uint8Array(size).fill(255);
  const queue = new Int32Array(size);
  table[0] = 0;
  queue[0] = 0;
  let head = 0;
  let tail = 1;
  let depth = 0;
  while (head < tail) {
    const levelEnd = tail;
    depth++;
    while (head < levelEnd) {
      const cur = queue[head++];
      for (const m of moves) {
        const nb = next(cur, m);
        if (table[nb] === 255) { table[nb] = depth; queue[tail++] = nb; }
      }
    }
  }
  return table;
}

function buildTables(): Tables {
  if (T) return T;
  const twistMove = buildMoveTable(N_TWIST, twistSet, twistGet);
  const flipMove = buildMoveTable(N_FLIP, flipSet, flipGet);
  const frtoBRMove = buildMoveTable(N_FRTOBR,
    (c, i) => { c.ep.fill(-1); permSet(c.ep, i, [8, 9, 10, 11], true); },
    (c) => permIndex(c.ep, [8, 9, 10, 11], true));
  const urftodlfMove = buildMoveTable(N_URFTODLF,
    (c, i) => { c.cp.fill(-1); permSet(c.cp, i, [0, 1, 2, 3, 4, 5], false); },
    (c) => permIndex(c.cp, [0, 1, 2, 3, 4, 5], false));
  // URtoDF (edges 0..5 among the 8 non-slice positions, 20160) is tracked through the
  // pair URtoUL (edges 0..2, 1320) + UBtoDF (edges 3..5, 1320), merged at phase-1
  // leaves. The merge table works on the reduced 336-coordinates: the positions of
  // edges 0..2 (resp. 3..5) among the first 8 edge positions only.
  const urtoULMove = buildMoveTable(1320,
    (c, i) => { c.ep.fill(-1); permSet(c.ep, i, [0, 1, 2], false); },
    (c) => permIndex(c.ep, [0, 1, 2], false));
  const ubtoDFMove = buildMoveTable(1320,
    (c, i) => { c.ep.fill(-1); permSet(c.ep, i, [3, 4, 5], false); },
    (c) => permIndex(c.ep, [3, 4, 5], false));
  const merge = new Int32Array(336 * 336);
  const b = new Cubie();
  for (let x = 0; x < 336; x++) {
    for (let y = 0; y < 336; y++) {
      // Reduced coordinates: only positions 0..7 can hold edges 0..5 after phase 1;
      // the 336-index ranks the 3 chosen positions among the first 8 (C(8,3)=56 * 6).
      const pa = new Array<number>(12).fill(-1);
      const pb = new Array<number>(12).fill(-1);
      permSet(pa, x, [0, 1, 2], false);
      permSet(pb, y, [3, 4, 5], false);
      let ok = true;
      for (let i = 0; i < 8; i++) {
        if (pa[i] !== -1 && pb[i] !== -1) { ok = false; break; }
        if (pa[i] !== -1) b.ep[i] = pa[i];
        else if (pb[i] !== -1) b.ep[i] = pb[i];
        else b.ep[i] = -1;
      }
      if (!ok) { merge[x * 336 + y] = -1; continue; }
      // URtoDF: permutation index of edges 0..5 among positions 0..7 (8P6 = 20160).
      const order: number[] = [];
      for (let i = 0; i < 8; i++) if (b.ep[i] !== -1) order.push(b.ep[i]);
      let v = 0;
      const rest = [0, 1, 2, 3, 4, 5];
      for (let i = 0; i < 6; i++) {
        const r = rest.indexOf(order[i]);
        v = v * (6 - i) + r;
        rest.splice(r, 1);
      }
      // Positions of the 6 edges among the 8: combination rank (ascending) over 8.
      let comb = 0;
      let xx = 0;
      for (let j = 0; j < 8; j++) {
        if (b.ep[j] !== -1) { comb += cnk(j, xx + 1); xx++; }
      }
      merge[x * 336 + y] = comb * 720 + v;
    }
  }
  const allMoves = Array.from({ length: 18 }, (_, i) => i);
  const sliceTwist = pruningTable(N_SLICE * N_TWIST, allMoves, (i, m) => {
    const slice = i % N_SLICE;
    const twist = (i / N_SLICE) | 0;
    return twistMove[twist * 18 + m] * N_SLICE + ((frtoBRMove[slice * 24 * 18 + m] / 24) | 0);
  });
  const sliceFlip = pruningTable(N_SLICE * N_FLIP, allMoves, (i, m) => {
    const slice = i % N_SLICE;
    const flip = (i / N_SLICE) | 0;
    return flipMove[flip * 18 + m] * N_SLICE + ((frtoBRMove[slice * 24 * 18 + m] / 24) | 0);
  });
  // Phase-2 pruning: (corner perm 20160, slice perm 24, parity) and (edge perm 20160,
  // slice perm 24, parity). The edge perm here is the 8P6 permutation of edges 0..5
  // among the 8 non-slice positions; its move table is derived from the merge trick:
  // apply the move to the (URtoUL, UBtoDF) pair through their 1320-tables, then merge.
  const urtoDFMove = new Int32Array(N_URFTODLF * 18);
  {
    // Build the 20160 edge-perm move table via the reduced coordinates: for each
    // 20160-index, split into (urtoUL336, ubtoDF336) by unranking, move both, merge.
    const splitU: Int32Array = new Int32Array(N_URFTODLF);
    const splitB: Int32Array = new Int32Array(N_URFTODLF);
    for (let idx = 0; idx < N_URFTODLF; idx++) {
      const comb = (idx / 720) | 0;
      const leh = idx % 720;
      // Unrank combination of 6 positions among 8 (ascending convention).
      const pos: number[] = new Array<number>(6);
      let rem = comb;
      let prev = 8;
      for (let i = 5; i >= 0; i--) {
        let cc = prev - 1;
        while (cc >= 0 && cnk(cc, i + 1) > rem) cc--;
        while (cc + 1 < prev && cnk(cc + 1, i + 1) <= rem) cc++;
        pos[i] = cc;
        rem -= cnk(cc, i + 1);
        prev = cc;
      }
      // Unrank Lehmer order of edges 0..5.
      let q = leh;
      const rest = [0, 1, 2, 3, 4, 5];
      const ep = new Array<number>(8).fill(-1);
      for (let i = 0; i < 6; i++) {
        const ff = FACT[5 - i];
        const r = (q / ff) | 0;
        q %= ff;
        ep[pos[i]] = rest[r];
        rest.splice(r, 1);
      }
      // Reduced 336-coords: edges 0..2 among positions 0..7, edges 3..5 likewise.
      const sub = (vals: number[]): number => {
        let cc2 = 0;
        let xx = 0;
        const inS = new Uint8Array(6);
        for (const v of vals) inS[v] = 1;
        for (let j = 0; j < 8; j++) if (ep[j] !== -1 && inS[ep[j]]) { cc2 += cnk(j, xx + 1); xx++; }
        const ord: number[] = [];
        for (let j = 0; j < 8; j++) if (ep[j] !== -1 && inS[ep[j]]) ord.push(ep[j]);
        let vv = 0;
        const rr = vals.slice();
        for (let i = 0; i < 3; i++) {
          const r = rr.indexOf(ord[i]);
          vv = vv * (3 - i) + r;
          rr.splice(r, 1);
        }
        return cc2 * 6 + vv;
      };
      splitU[idx] = sub([0, 1, 2]);
      splitB[idx] = sub([3, 4, 5]);
    }
    for (let idx = 0; idx < N_URFTODLF; idx++) {
      for (let m = 0; m < 18; m++) {
        const u2 = urtoULMove[splitU[idx] * 18 + m];
        const b2 = ubtoDFMove[splitB[idx] * 18 + m];
        // Phase-2 moves keep edges 0..5 in the first 8 positions, so both reduced
        // coordinates stay below 336 and merge applies. Other moves may move an
        // edge into the slice; those entries are never read (phase 2 uses MOVES2
        // only) and are marked -1.
        urtoDFMove[idx * 18 + m] = (u2 < 336 && b2 < 336) ? merge[u2 * 336 + b2] : -1;
      }
    }
  }
  const parityMove = (parity: number, m: number): number => parity ^ (m % 3 === 1 ? 0 : 1);
  const frtoBRSlice = new Uint16Array(N_FRTOBR);
  for (let i = 0; i < N_FRTOBR; i++) frtoBRSlice[i] = (i / 24) | 0;
  const sliceURFtoDLFParity = pruningTable(24 * N_URFTODLF * 2, MOVES2, (i, m) => {
    const parity = i % 2;
    const slice = ((i / 2) | 0) % 24;
    const c = (i / 48) | 0;
    return (urftodlfMove[c * 18 + m] * 24 + frtoBRMove[slice * 18 + m]) * 2 + parityMove(parity, m);
  });
  const sliceURtoDFParity = pruningTable(24 * N_URFTODLF * 2, MOVES2, (i, m) => {
    const parity = i % 2;
    const slice = ((i / 2) | 0) % 24;
    const c = (i / 48) | 0;
    return (urtoDFMove[c * 18 + m] * 24 + frtoBRMove[slice * 18 + m]) * 2 + parityMove(parity, m);
  });
  T = { twistMove, flipMove, frtoBRMove, urftodlfMove, urtoDFMove, urtoULMove, ubtoDFMove, frtoBRSlice, merge, sliceTwist, sliceFlip, sliceURFtoDLFParity, sliceURtoDFParity };
  return T;
}

// ------------------------------------------------------------------ search
interface Start {
  flip: number; twist: number; frtoBR: number;
  urftodlf: number; urtoUL: number; ubtoDF: number; parity: number;
}

class Searcher {
  private t: Tables;
  private path = new Int8Array(64);
  private nodes = 0;
  private cap = 0;
  private aborted = false;
  private foundLen = 0;
  // Start coordinates of the cube under search (phase-2 coordinates are replayed
  // from these at phase-1 leaves instead of being tracked through every node).
  private s0: Start = { flip: 0, twist: 0, frtoBR: 0, urftodlf: 0, urtoUL: 0, ubtoDF: 0, parity: 0 };

  constructor(t: Tables) { this.t = t; }

  private dist1(flip: number, twist: number, slice: number): number {
    const a = this.t.sliceFlip[flip * N_SLICE + slice];
    const b = this.t.sliceTwist[twist * N_SLICE + slice];
    return a > b ? a : b;
  }
  private dist2(urtodf: number, urftodlf: number, slicePerm: number, parity: number): number {
    const a = this.t.sliceURtoDFParity[(urtodf * 24 + slicePerm) * 2 + parity];
    const b = this.t.sliceURFtoDLFParity[(urftodlf * 24 + slicePerm) * 2 + parity];
    return a > b ? a : b;
  }

  // Phase 2: `d` counts 0..target within phase 2; moves are written at path[base + d].
  private phase2(d: number, target: number, base: number, urtodf: number, urftodlf: number, slicePerm: number, parity: number, last: number): boolean {
    if (++this.nodes > this.cap) { this.aborted = true; return false; }
    if (d === target) return urtodf === 0 && urftodlf === 0 && slicePerm === 0 && parity === 0;
    if (this.dist2(urtodf, urftodlf, slicePerm, parity) > target - d) return false;
    const next = NEXT2[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      this.path[base + d] = m;
      if (this.phase2(d + 1, target, base,
        this.t.urtoDFMove[urtodf * 18 + m],
        this.t.urftodlfMove[urftodlf * 18 + m],
        this.t.frtoBRMove[slicePerm * 18 + m],
        parity ^ (m % 3 === 1 ? 0 : 1),
        (m / 3) | 0)) return true;
      if (this.aborted) return false;
    }
    return false;
  }

  private phase1(depth: number, target: number, d2: number, flip: number, twist: number, frtoBR: number, last: number): boolean {
    if (++this.nodes > this.cap) { this.aborted = true; return false; }
    const slice = this.t.frtoBRSlice[frtoBR];
    if (depth === target) {
      if (twist !== 0 || flip !== 0 || slice !== 0) return false;
      if (depth > 0 && IS_P2[this.path[depth - 1]]) return false;
      // Replay the phase-1 path from the start coordinates to get phase 2's.
      let urftodlf = this.s0.urftodlf;
      let urtoUL = this.s0.urtoUL;
      let ubtoDF = this.s0.ubtoDF;
      let p2parity = this.s0.parity;
      for (let i = 0; i < depth; i++) {
        const m = this.path[i];
        urftodlf = this.t.urftodlfMove[urftodlf * 18 + m];
        urtoUL = this.t.urtoULMove[urtoUL * 18 + m];
        ubtoDF = this.t.ubtoDFMove[ubtoDF * 18 + m];
        p2parity ^= (m % 3 === 1 ? 0 : 1);
      }
      const urtodf = this.t.merge[urtoUL * 336 + ubtoDF];
      if (urtodf < 0) return false;
      const ok = this.phase2(0, d2, depth, urtodf, urftodlf, frtoBR, p2parity, last);
      if (ok) this.foundLen = depth + d2;
      return ok;
    }
    if (this.dist1(flip, twist, slice) > target - depth) return false;
    const next = NEXT1[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      this.path[depth] = m;
      if (this.phase1(depth + 1, target, d2,
        this.t.flipMove[flip * 18 + m],
        this.t.twistMove[twist * 18 + m],
        this.t.frtoBRMove[frtoBR * 18 + m],
        (m / 3) | 0)) return true;
      if (this.aborted) return false;
    }
    return false;
  }

  /** Finds a solution of exactly `total` moves (or null), spending at most `cap` nodes. */
  findTotal(s: Start, total: number, cap: number): number[] | null {
    this.cap = cap;
    this.nodes = 0;
    this.aborted = false;
    this.foundLen = 0;
    this.s0 = s;
    const d1lo = Math.max(0, total - 11);
    const d1hi = Math.min(13, total - 5);
    for (let d1 = d1lo; d1 <= d1hi; d1++) {
      const d2 = total - d1;
      if (this.phase1(0, d1, d2, s.flip, s.twist, s.frtoBR, 6)) {
        return Array.from(this.path.subarray(0, this.foundLen));
      }
      if (this.aborted) return null;
    }
    return null;
  }

  get spent(): number { return this.nodes; }
}

function startCoords(c: Cubie): Start {
  return {
    flip: flipGet(c),
    twist: twistGet(c),
    frtoBR: permIndex(c.ep, [8, 9, 10, 11], true),
    urftodlf: permIndex(c.cp, [0, 1, 2, 3, 4, 5], false),
    urtoUL: permIndex(c.ep, [0, 1, 2], false),
    ubtoDF: permIndex(c.ep, [3, 4, 5], false),
    parity: cornerParity(c),
  };
}

/** Solves one cube: first solution at total 22, then improves downward to 15. */
function solveCube(cube: Cubie, searcher: Searcher): { moves: number[]; nodes: number } {
  const s = startCoords(cube);
  let best: number[] | null = null;
  let spent = 0;
  for (const total of FIRST_TOTALS) {
    const r = searcher.findTotal(s, total, FIRST_CAP);
    spent += searcher.spent;
    if (r) { best = r; break; }
  }
  if (best) {
    let improveLeft = IMPROVE_TOTAL;
    for (let total = best.length - 1; total >= IMPROVE_FLOOR && improveLeft > 0; total--) {
      const cap = Math.min(IMPROVE_CAP, improveLeft);
      const r = searcher.findTotal(s, total, cap);
      const used = searcher.spent;
      spent += used;
      improveLeft -= used;
      if (r) { best = r; continue; }
      break; // this total is out of reach within budget; keep the best so far
    }
  }
  return { moves: best ?? [], nodes: spent };
}

// ------------------------------------------------------------------ driver
function main(): void {
  const tables = buildTables();
  const searcher = new Searcher(tables);
  for (const id of readdirSync(INPUT_DIR).sort()) {
    const text = readFileSync(join(INPUT_DIR, id, 'cube.txt'), 'utf8').trim();
    const cube = fromFacelets(text);
    if (cube === null) throw new Error(`${id}/cube.txt names no cube`);
    const { moves } = solveCube(cube, searcher);
    // Defensive check: only write a solution that really solves the cube.
    const check = new Cubie();
    check.cp = cube.cp.slice(); check.co = cube.co.slice();
    check.ep = cube.ep.slice(); check.eo = cube.eo.slice();
    for (const m of moves) check.turn(m);
    const good = moves.length > 0 && check.isSolved();
    mkdirSync(join(OUTPUT_DIR, id), { recursive: true });
    writeFileSync(join(OUTPUT_DIR, id, 'solution.txt'), good ? moves.map(moveName).join(' ') + '\n' : '\n');
  }
}

main();
