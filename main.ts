// Two-phase Rubik's Cube solver (Kociemba's algorithm), written from scratch.
// Node 22, stdlib only. Reads /input/<id>/cube.txt (54-char Kociemba facelet
// string), writes /output/<id>/solution.txt. Deterministic: search budgets are
// counted in nodes, never by the wall clock.
//
// Phase 1: IDA* over (corner twist, edge flip, middle-slice combination) to
// reach the subgroup G1 (all oriented, middle edges in the middle slice).
// Phase 2: IDA* inside G1 over (corner perm, U/D edge perm, middle-slice perm).
// Pruning tables are built at startup by BFS; nothing is read from the clock.

import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import { join } from 'node:path';

// ---------------------------------------------------------------------------
// Cube model: the six face turns, as cubie permutations + orientation deltas.
// (Same subject definition as the kit's generator/subject/cube.mjs: faces
// U R F D L B, corners URF UFL ULB UBR DFR DLF DBL DRB, edges
// UR UF UL UB DR DF DL DB FR FL BL BR.)
// ---------------------------------------------------------------------------
const URF = 0, UFL = 1, ULB = 2, UBR = 3, DFR = 4, DLF = 5, DBL = 6, DRB = 7;
const UR = 0, UF = 1, UL = 2, UB = 3, DR = 4, DF = 5, DL = 6, DB = 7, FR = 8, FL = 9, BL = 10, BR = 11;
const BASIC = [
  { cp: [UBR, URF, UFL, ULB, DFR, DLF, DBL, DRB], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [UB, UR, UF, UL, DR, DF, DL, DB, FR, FL, BL, BR], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [DFR, UFL, ULB, URF, DRB, DLF, DBL, UBR], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [FR, UF, UL, UB, BR, DF, DL, DB, DR, FL, BL, UR], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [UFL, DLF, ULB, UBR, URF, DFR, DBL, DRB], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [UR, FL, UL, UB, DR, FR, DL, DB, UF, DF, BL, BR], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] },
  { cp: [URF, UFL, ULB, UBR, DLF, DBL, DRB, DFR], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [UR, UF, UL, UB, DF, DL, DB, DR, FR, FL, BL, BR], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [URF, ULB, DBL, UBR, DFR, UFL, DLF, DRB], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [UR, UF, BL, UB, DR, DF, FL, DB, FR, UL, DL, BR], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [URF, UFL, UBR, DRB, DFR, DLF, ULB, DBL], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [UR, UF, UL, BR, DR, DF, DL, BL, FR, FL, UB, DB], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] },
];

// Compose cubies: (A*B) means apply B first, then A (the kit's multiply order).
function compose(A, B) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let to = 0; to < 8; to++) { const f = B.cp[to]; cp[to] = A.cp[f]; co[to] = (A.co[f] + B.co[to]) % 3; }
  for (let to = 0; to < 12; to++) { const f = B.ep[to]; ep[to] = A.ep[f]; eo[to] = (A.eo[f] + B.eo[to]) % 2; }
  return { cp, co, ep, eo };
}
const ID_CUBIE = { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
// MOVE[m]: face = m/3|0, power = m%3 (0 = quarter, 1 = half, 2 = counter-quarter).
export const MOVE = [];
for (let f = 0; f < 6; f++) {
  let c = ID_CUBIE;
  for (let p = 0; p < 3; p++) { c = compose(BASIC[f], c); MOVE.push(c); }
}
export const MOVE_NAME = [];
for (let m = 0; m < 18; m++) MOVE_NAME.push('URFDLB'[(m / 3) | 0] + ['', '2', "'"][m % 3]);
const OPP = [3, 4, 5, 0, 1, 2]; // opposite face

// ---------------------------------------------------------------------------
// Coordinates
// ---------------------------------------------------------------------------
const N_TWIST = 2187, N_FLIP = 2048, N_SLICE = 11880, N_COMB = 495;
const N_CORN = 40320, N_EDGE = 40320, N_SLICE2 = 24;
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040];
const Cnk = (n, k) => {
  if (n < k || k < 0) return 0;
  let r = 1;
  for (let i = 0; i < k; i++) r = (r * (n - i)) / (i + 1);
  return r;
};

export function encodeTwist(co) { let t = 0; for (let i = 0; i < 7; i++) t = t * 3 + co[i]; return t; }
export function decodeTwist(t, co) {
  let s = 0;
  for (let i = 6; i >= 0; i--) { co[i] = t % 3; s += co[i]; t = (t / 3) | 0; }
  co[7] = (3 - (s % 3)) % 3;
}
export function encodeFlip(eo) { let f = 0; for (let i = 0; i < 11; i++) f = f * 2 + eo[i]; return f; }
export function decodeFlip(f, eo) {
  let s = 0;
  for (let i = 10; i >= 0; i--) { eo[i] = f & 1; s += eo[i]; f >>= 1; }
  eo[11] = s & 1;
}
// Slice coordinate: positions of the 4 middle-slice edges (FR FL BL BR = 8..11)
// among the 12 slots, times their permutation. comb uses a combinadic where the
// solved positions {8,9,10,11} map to 0.
export function encodeSlice(ep) {
  const pos = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) pos.push(i);
  const q0 = 11 - pos[3], q1 = 11 - pos[2], q2 = 11 - pos[1], q3 = 11 - pos[0];
  const comb = Cnk(q0, 1) + Cnk(q1, 2) + Cnk(q2, 3) + Cnk(q3, 4);
  const r = [ep[pos[0]] - 8, ep[pos[1]] - 8, ep[pos[2]] - 8, ep[pos[3]] - 8];
  let perm = 0;
  for (let i = 0; i < 3; i++) {
    let c = 0;
    for (let j = i + 1; j < 4; j++) if (r[j] < r[i]) c++;
    perm += c * FACT[3 - i];
  }
  return comb * 24 + perm;
}
export function decodeSlice(s, ep) {
  const comb = (s / 24) | 0, perm = s % 24;
  // invert combinadic: largest q3, q2, q1 with C(q,4/3/2) <= remainder
  let rem = comb, q3 = 11;
  while (Cnk(q3, 4) > rem) q3--;
  rem -= Cnk(q3, 4);
  let q2 = 10;
  while (Cnk(q2, 3) > rem) q2--;
  rem -= Cnk(q2, 3);
  let q1 = 9;
  while (Cnk(q1, 2) > rem) q1--;
  rem -= Cnk(q1, 2);
  const q0 = rem;
  const pos = [11 - q3, 11 - q2, 11 - q1, 11 - q0];
  // factoradic decode of perm into 4 distinct values 0..3
  const avail = [0, 1, 2, 3], a = [0, 0, 0, 0];
  let p = perm;
  for (let i = 0; i < 4; i++) { const f = FACT[3 - i]; const idx = (p / f) | 0; p %= f; a[i] = avail.splice(idx, 1)[0]; }
  for (let i = 0; i < 12; i++) ep[i] = -1;
  for (let i = 0; i < 4; i++) ep[pos[i]] = 8 + a[i];
  let e = 0;
  for (let i = 0; i < 12; i++) if (ep[i] < 0) ep[i] = e++;
}
// Factoradic (Lehmer) encode/decode of a permutation of 0..n-1.
export function encodePerm(p, n) {
  let v = 0;
  for (let i = 0; i < n; i++) {
    let c = 0;
    for (let j = i + 1; j < n; j++) if (p[j] < p[i]) c++;
    v += c * FACT[n - 1 - i];
  }
  return v;
}
export function decodePerm(v, n, p) {
  const avail = [];
  for (let i = 0; i < n; i++) avail.push(i);
  for (let i = 0; i < n; i++) { const f = FACT[n - 1 - i]; const idx = (v / f) | 0; v %= f; p[i] = avail.splice(idx, 1)[0]; }
}

// Facelet string -> cubie (Kociemba order U,R,F,D,L,B; centres must match).
const CORNER_FACELET = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
const EDGE_FACELET = [
  [5, 10], [7, 19], [3, 37], [1, 46],
  [32, 16], [28, 25], [30, 43], [34, 52],
  [23, 12], [21, 41], [50, 39], [48, 14],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];
export function cubeFromFacelets(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  const c = { cp: new Array(8), co: new Array(8), ep: new Array(12), eo: new Array(12) };
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const col1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const col2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex((cc) => cc[0] === s[CORNER_FACELET[i][ori]] && cc[1] === col1 && cc[2] === col2);
    if (j < 0) return null;
    c.cp[i] = j; c.co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]], b = s[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) { j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a); o = 1; }
    if (j < 0) return null;
    c.ep[i] = j; c.eo[i] = o;
  }
  return c;
}
export function applyMove(c, m) {
  const M = MOVE[m];
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let to = 0; to < 8; to++) { const f = M.cp[to]; cp[to] = c.cp[f]; co[to] = (c.co[f] + M.co[to]) % 3; }
  for (let to = 0; to < 12; to++) { const f = M.ep[to]; ep[to] = c.ep[f]; eo[to] = (c.eo[f] + M.eo[to]) % 2; }
  c.cp = cp; c.co = co; c.ep = ep; c.eo = eo;
}
export function isSolved(c) {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}

// ---------------------------------------------------------------------------
// Move tables (built once at startup)
// ---------------------------------------------------------------------------
export let twistMove, flipMove, sliceMove, combMove, cornMove;
export let cornMove2, edgeMove2, slice2Move2;
const G1MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16]; // U U2 U' D D2 D' R2 L2 F2 B2

export function buildMoveTables() {
  twistMove = new Uint16Array(N_TWIST * 18);
  flipMove = new Uint16Array(N_FLIP * 18);
  sliceMove = new Uint16Array(N_SLICE * 18);
  combMove = new Uint16Array(N_COMB * 18);
  cornMove = new Uint16Array(N_CORN * 18);
  cornMove2 = new Uint16Array(N_CORN * 10);
  edgeMove2 = new Uint16Array(N_EDGE * 10);
  slice2Move2 = new Uint8Array(N_SLICE2 * 10);
  const co = new Array(8), co2 = new Array(8), eo = new Array(12), eo2 = new Array(12);
  const ep = new Array(12), ep2 = new Array(12), cp = new Array(8), cp2 = new Array(8);
  for (let t = 0; t < N_TWIST; t++) {
    decodeTwist(t, co);
    for (let m = 0; m < 18; m++) {
      const M = MOVE[m];
      for (let to = 0; to < 8; to++) co2[to] = (co[M.cp[to]] + M.co[to]) % 3;
      twistMove[t * 18 + m] = encodeTwist(co2);
    }
  }
  for (let f = 0; f < N_FLIP; f++) {
    decodeFlip(f, eo);
    for (let m = 0; m < 18; m++) {
      const M = MOVE[m];
      for (let to = 0; to < 12; to++) eo2[to] = (eo[M.ep[to]] + M.eo[to]) % 2;
      flipMove[f * 18 + m] = encodeFlip(eo2);
    }
  }
  for (let s = 0; s < N_SLICE; s++) {
    decodeSlice(s, ep);
    for (let m = 0; m < 18; m++) {
      const M = MOVE[m];
      for (let to = 0; to < 12; to++) ep2[to] = ep[M.ep[to]];
      sliceMove[s * 18 + m] = encodeSlice(ep2);
    }
  }
  for (let c = 0; c < N_COMB; c++) {
    for (let m = 0; m < 18; m++) combMove[c * 18 + m] = (sliceMove[c * 24 * 18 + m] / 24) | 0;
  }
  for (let c = 0; c < N_CORN; c++) {
    decodePerm(c, 8, cp);
    for (let m = 0; m < 18; m++) {
      const M = MOVE[m];
      for (let to = 0; to < 8; to++) cp2[to] = cp[M.cp[to]];
      cornMove[c * 18 + m] = encodePerm(cp2, 8);
    }
  }
  // Phase-2 move tables (G1 moves only).
  for (let c = 0; c < N_CORN; c++) {
    decodePerm(c, 8, cp);
    for (let g = 0; g < 10; g++) {
      const M = MOVE[G1MOVES[g]];
      for (let to = 0; to < 8; to++) cp2[to] = cp[M.cp[to]];
      cornMove2[c * 10 + g] = encodePerm(cp2, 8);
    }
  }
  for (let e = 0; e < N_EDGE; e++) {
    decodePerm(e, 8, ep);
    for (let g = 0; g < 10; g++) {
      const M = MOVE[G1MOVES[g]];
      for (let to = 0; to < 8; to++) ep2[to] = ep[M.ep[to]];
      edgeMove2[e * 10 + g] = encodePerm(ep2, 8);
    }
  }
  for (let s = 0; s < N_SLICE2; s++) {
    decodePerm(s, 4, ep);
    for (let g = 0; g < 10; g++) {
      const M = MOVE[G1MOVES[g]];
      for (let to = 0; to < 4; to++) ep2[to] = ep[M.ep[8 + to] - 8];
      slice2Move2[s * 10 + g] = encodePerm(ep2, 4);
    }
  }
}

// ---------------------------------------------------------------------------
// Pruning tables (BFS from solved, built once at startup)
// ---------------------------------------------------------------------------
export let twistPrun, flipPrun, slicePrun, combPrun, twistFlipPrun;
export let twistCombPrun, flipCombPrun;
export let cornPrun, edgePrun, slice2Prun, cornSlicePrun, edgeSlicePrun;

function bfsSingle(n, moveTable, nMoves) {
  const prun = new Int8Array(n).fill(-1);
  const q = new Int32Array(n);
  let qh = 0, qt = 0;
  prun[0] = 0; q[qt++] = 0;
  while (qh < qt) {
    const s = q[qh++];
    const d = prun[s] + 1;
    const base = s * nMoves;
    for (let m = 0; m < nMoves; m++) {
      const ns = moveTable[base + m];
      if (prun[ns] < 0) { prun[ns] = d; q[qt++] = ns; }
    }
  }
  return prun;
}
// BFS over a pair of coordinates (t in [0,nT), f in [0,nF)), move tables tTab/fTab.
function bfsPair(nT, nF, tTab, fTab, nMoves) {
  const n = nT * nF;
  const prun = new Int8Array(n).fill(-1);
  const q = new Int32Array(n);
  let qh = 0, qt = 0;
  prun[0] = 0; q[qt++] = 0;
  while (qh < qt) {
    const s = q[qh++];
    const d = prun[s] + 1;
    const t = (s / nF) | 0, f = s % nF;
    const tb = t * nMoves, fb = f * nMoves;
    for (let m = 0; m < nMoves; m++) {
      const ns = tTab[tb + m] * nF + fTab[fb + m];
      if (prun[ns] < 0) { prun[ns] = d; q[qt++] = ns; }
    }
  }
  return prun;
}

export function buildPruningTables() {
  twistPrun = bfsSingle(N_TWIST, twistMove, 18);
  flipPrun = bfsSingle(N_FLIP, flipMove, 18);
  slicePrun = bfsSingle(N_SLICE, sliceMove, 18);
  combPrun = bfsSingle(N_COMB, combMove, 18);
  twistFlipPrun = bfsPair(N_TWIST, N_FLIP, twistMove, flipMove, 18);
  twistCombPrun = bfsPair(N_TWIST, N_COMB, twistMove, combMove, 18);
  flipCombPrun = bfsPair(N_FLIP, N_COMB, flipMove, combMove, 18);
  cornPrun = bfsSingle(N_CORN, cornMove2, 10);
  edgePrun = bfsSingle(N_EDGE, edgeMove2, 10);
  slice2Prun = bfsSingle(N_SLICE2, slice2Move2, 10);
  cornSlicePrun = bfsPair(N_CORN, N_SLICE2, cornMove2, slice2Move2, 10);
  edgeSlicePrun = bfsPair(N_EDGE, N_SLICE2, edgeMove2, slice2Move2, 10);
}

// ---------------------------------------------------------------------------
// Search. Budgets are node counts (deterministic), never wall-clock.
// ---------------------------------------------------------------------------
const NODE_BUDGET_PER_CUBE = 12000000; // tune after measuring
const MAX_D1 = 13;                    // deepest phase-1 depth tried
const P2_CALL_BUDGET = 120000;        // node cap for one phase-2 call

let nodeBudget = 0;   // remaining nodes for the current cube
let callBudget = 0;   // remaining nodes for the current phase-2 call
let callOut = false;  // this phase-2 call ran out of its own budget (skip leaf)
let bestTotal = 0;    // best total length found for the current cube
let bestSeq = null;   // best move sequence (array of move numbers)
let aborted = false;  // the cube's whole node budget is spent

const h1 = (t, f, c) => {
  let h = twistFlipPrun[t * 2048 + f];
  const b = twistCombPrun[t * 495 + c];
  if (b > h) h = b;
  const d = flipCombPrun[f * 495 + c];
  if (d > h) h = d;
  return h;
};
const h2 = (corn, edge, s2) => {
  const a = cornSlicePrun[corn * 24 + s2];
  const b = edgeSlicePrun[edge * 24 + s2];
  return a > b ? a : b;
};

// Phase-2 IDA* at exact depth `limit` from (corn, edge, s2). Returns the move
// list (G1 move indices 0..9) or null. `path` is a scratch array.
function searchPhase2(corn, edge, s2, depth, limit, prevFace, path) {
  if (aborted || callOut) return null;
  if (nodeBudget <= 0) { aborted = true; return null; }
  if (callBudget <= 0) { callOut = true; return null; }
  nodeBudget--; callBudget--;
  if (depth === limit) return (corn === 0 && edge === 0 && s2 === 0) ? path.slice(0, depth) : null;
  if (h2(corn, edge, s2) > limit - depth) return null;
  for (let g = 0; g < 10; g++) {
    const m = G1MOVES[g];
    const face = (m / 3) | 0;
    if (face === prevFace) continue;
    if (OPP[face] === prevFace && face < prevFace) continue;
    path[depth] = g;
    const r = searchPhase2(cornMove2[corn * 10 + g], edgeMove2[edge * 10 + g], slice2Move2[s2 * 10 + g], depth + 1, limit, face, path);
    if (r) return r;
    if (aborted || callOut) return null;
  }
  return null;
}

// Try phase 2 from a G1 state; iterative deepening from its lower bound.
// Returns move list (move numbers) or null.
function tryPhase2(corn, edge, s2, maxLen) {
  const lb = h2(corn, edge, s2);
  if (lb > maxLen) return null;
  const path = new Array(18);
  for (let lim = lb; lim <= maxLen; lim++) {
    callBudget = P2_CALL_BUDGET;
    callOut = false;
    const r = searchPhase2(corn, edge, s2, 0, lim, -1, path);
    if (aborted) return null;
    if (callOut) return null;
    if (r) return r.map((g) => G1MOVES[g]);
  }
  return null;
}

// Phase-1 IDA* at exact depth `d1`. On reaching G1, tries phase 2.
function searchPhase1(t, f, s, corn, depth, d1, prevFace, path, initCube) {
  if (aborted) return;
  if (nodeBudget <= 0) { aborted = true; return; }
  nodeBudget--;
  if (depth === d1) {
    if (t === 0 && f === 0 && s < 24) {
      // G1 leaf. Cheap pre-filter: phase 2 needs >= cornPrun moves.
      if (d1 + cornPrun[corn] >= bestTotal) return;
      // Replay the path to get phase-2 coordinates.
      const c = { cp: initCube.cp.slice(), co: initCube.co.slice(), ep: initCube.ep.slice(), eo: initCube.eo.slice() };
      for (let i = 0; i < d1; i++) applyMove(c, path[i]);
      const corn2 = encodePerm(c.cp, 8);
      const edge2 = encodePerm(c.ep.slice(0, 8), 8);
      const s2 = encodePerm(c.ep.slice(8, 12).map((e) => e - 8), 4);
      if (d1 + h2(corn2, edge2, s2) >= bestTotal) return;
      const sol2 = tryPhase2(corn2, edge2, s2, Math.min(18, bestTotal - 1 - d1));
      if (sol2) {
        bestTotal = d1 + sol2.length;
        bestSeq = path.slice(0, d1).concat(sol2);
      }
    }
    return;
  }
  const rem = d1 - depth;
  if (h1(t, f, (s / 24) | 0) > rem) return;
  for (let m = 0; m < 18; m++) {
    const face = (m / 3) | 0;
    if (face === prevFace) continue;
    if (OPP[face] === prevFace && face < prevFace) continue;
    path[depth] = m;
    searchPhase1(twistMove[t * 18 + m], flipMove[f * 18 + m], sliceMove[s * 18 + m], cornMove[corn * 18 + m], depth + 1, d1, face, path, initCube);
    if (aborted) return;
  }
}

// Merge adjacent same-face moves (e.g. U + U' cancel, U + U2 -> U').
// Input/output: arrays of move numbers.
export function mergeMoves(seq) {
  const out = [];
  for (const m of seq) {
    const face = (m / 3) | 0, pow = m % 3;
    const top = out.length - 1;
    if (top >= 0 && ((out[top] / 3) | 0) === face) {
      const tp = out[top] % 3;
      const sum = (tp + pow + 2) % 4; // quarter-turns: pow 0->1, 1->2, 2->3
      out.pop();
      if (sum === 1) out.push(face * 3);
      else if (sum === 2) out.push(face * 3 + 1);
      else if (sum === 3) out.push(face * 3 + 2);
    } else out.push(m);
  }
  return out;
}


export function solveCube(facelets) {
  const cube = cubeFromFacelets(facelets);
  if (!cube) return [];
  if (isSolved(cube)) return [];
  const twist = encodeTwist(cube.co);
  const flip = encodeFlip(cube.eo);
  const slice = encodeSlice(cube.ep);
  const corn = encodePerm(cube.cp, 8);
  nodeBudget = NODE_BUDGET_PER_CUBE;
  bestTotal = 99;
  bestSeq = null;
  aborted = false;
  const path = new Array(16);
  const startD1 = h1(twist, flip, (slice / 24) | 0);
  for (let d1 = startD1; d1 <= MAX_D1 && !aborted; d1++) {
    if (d1 >= bestTotal) break; // phase 2 needs >= 0 moves; no improvement possible
    searchPhase1(twist, flip, slice, corn, 0, d1, -1, path, cube);
    if (bestTotal <= startD1) break; // cannot beat the lower bound
  }
  if (!bestSeq) return []; // should not happen; caller still writes a file
  return mergeMoves(bestSeq);
}

// ---------------------------------------------------------------------------
// Main: one run over the whole set.
// ---------------------------------------------------------------------------
const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

buildMoveTables();
buildPruningTables();

if (process.argv[1] === fileURLToPath(import.meta.url)) {
  for (const id of readdirSync(I).sort()) {
    const facelets = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
    const seq = solveCube(facelets);
    mkdirSync(join(O, id), { recursive: true });
    writeFileSync(join(O, id, 'solution.txt'), seq.map((m) => MOVE_NAME[m]).join(' ') + '\n');
  }
}
