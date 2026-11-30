// Rubik's Cube solver: my own Kociemba two-phase solver, written from scratch.
//
// Idea in one paragraph: a scrambled cube is first driven into the subgroup
// G1 = <U, D, R2, F2, L2, B2> (phase 1: fix every corner twist, every edge
// flip, and put the four UD-slice edges back into the slice), then solved
// inside G1 (phase 2: only U/D quarter turns and half turns of the other
// faces are needed there). Both phases are iterative-deepening searches
// guided by exact pruning tables (breadth-first distances in small
// coordinate spaces), built at start-up from the move tables. The search
// keeps the shortest solution it finds inside a fixed node budget, so the
// answer is fully deterministic: it counts nodes, never the clock.
//
// To squeeze shorter solutions out of the same budget, each cube is also
// solved in two whole-cube rotations (the FB axis and the RL axis playing
// the role of the UD axis) and the shortest of the three is kept.
//
// Usage (Node 22, no dependencies):
//   MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
// Reads /input/<id>/cube.txt (or $MAKEFUN_INPUT_DIR), writes
// /output/<id>/solution.txt (or $MAKEFUN_OUTPUT_DIR) for every instance.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------- cube facts

const FACES = 'URFDLB';
const faceIndex = (ch) => FACES.indexOf(ch);

// Corners URF UFL ULB UBR DFR DLF DBL DRB (0..7), edges
// UR UF UL UB DR DF DL DB FR FL BL BR (0..11).
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// The six face turns as cubie permutations. Applying turn f to a state:
//   newCp[to] = oldCp[cp[to]],  newCo[to] = (oldCo[cp[to]] + co[to]) % 3
//   newEp[to] = oldEp[ep[to]],  newEo[to] = (oldEo[ep[to]] + eo[to]) % 2
// (a quarter turn clockwise as seen looking at the face).
const TURNS = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // U
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // R
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] }, // F
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // D
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // L
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] }, // B
];

// Where a cubie sitting at position p ends up after face turn f.
const POS_C = TURNS.map((t) => { const a = new Array(8); for (let to = 0; to < 8; to++) a[t.cp[to]] = to; return a; });
const POS_E = TURNS.map((t) => { const a = new Array(12); for (let to = 0; to < 12; to++) a[t.ep[to]] = to; return a; });

// Facelet indices (Kociemba order, faces U R F D L B, nine facelets each,
// row by row as seen from outside). f(face, n) = 9 * face + n - 1.
const fl = (face, n) => 9 * faceIndex(face) + n - 1;
const CORNER_FACELET = [
  [fl('U', 9), fl('R', 1), fl('F', 3)], [fl('U', 7), fl('F', 1), fl('L', 3)],
  [fl('U', 1), fl('L', 1), fl('B', 3)], [fl('U', 3), fl('B', 1), fl('R', 3)],
  [fl('D', 3), fl('F', 9), fl('R', 7)], [fl('D', 1), fl('L', 9), fl('F', 7)],
  [fl('D', 7), fl('B', 9), fl('L', 7)], [fl('D', 9), fl('R', 9), fl('B', 7)],
];
const EDGE_FACELET = [
  [fl('U', 6), fl('R', 2)], [fl('U', 8), fl('F', 2)], [fl('U', 4), fl('L', 2)], [fl('U', 2), fl('B', 2)],
  [fl('D', 6), fl('R', 8)], [fl('D', 2), fl('F', 8)], [fl('D', 4), fl('L', 8)], [fl('D', 8), fl('B', 8)],
  [fl('F', 6), fl('R', 4)], [fl('F', 4), fl('L', 6)], [fl('B', 6), fl('L', 4)], [fl('B', 4), fl('R', 6)],
];

const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// Scratch arrays shared by the single-threaded move application.
const SCR_CP = new Array(8);
const SCR_CO = new Array(8);
const SCR_EP = new Array(12);
const SCR_EO = new Array(12);

/** A cube in cubie form: cp/co (8 corners), ep/eo (12 edges). */
class Cube {
  constructor(o) {
    this.cp = o ? o.cp.slice() : [0, 1, 2, 3, 4, 5, 6, 7];
    this.co = o ? o.co.slice() : [0, 0, 0, 0, 0, 0, 0, 0];
    this.ep = o ? o.ep.slice() : [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
    this.eo = o ? o.eo.slice() : [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
  }
  clone() { return new Cube(this); }
  /** Apply move number m (face * 3 + power: 0 quarter, 1 half, 2 counter). */
  applyMove(m) {
    const f = (m / 3) | 0;
    const times = (m % 3) + 1;
    const T = TURNS[f];
    for (let t = 0; t < times; t++) {
      for (let i = 0; i < 8; i++) { SCR_CP[i] = this.cp[T.cp[i]]; SCR_CO[i] = (this.co[T.cp[i]] + T.co[i]) % 3; }
      for (let i = 0; i < 12; i++) { SCR_EP[i] = this.ep[T.ep[i]]; SCR_EO[i] = (this.eo[T.ep[i]] + T.eo[i]) % 2; }
      for (let i = 0; i < 8; i++) { this.cp[i] = SCR_CP[i]; this.co[i] = SCR_CO[i]; }
      for (let i = 0; i < 12; i++) { this.ep[i] = SCR_EP[i]; this.eo[i] = SCR_EO[i]; }
    }
    return this;
  }
  applyMoves(moves) { for (const m of moves) this.applyMove(m); return this; }
  isSolved() {
    for (let i = 0; i < 8; i++) if (this.cp[i] !== i || this.co[i] !== 0) return false;
    for (let i = 0; i < 12; i++) if (this.ep[i] !== i || this.eo[i] !== 0) return false;
    return true;
  }
  toFacelets() {
    const out = new Array(54);
    for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
    for (let i = 0; i < 8; i++) for (let n = 0; n < 3; n++) out[CORNER_FACELET[i][(n + this.co[i]) % 3]] = CORNER_COLOR[this.cp[i]][n];
    for (let i = 0; i < 12; i++) for (let n = 0; n < 2; n++) out[EDGE_FACELET[i][(n + this.eo[i]) % 2]] = EDGE_COLOR[this.ep[i]][n];
    return out.join('');
  }
  static fromFacelets(s) {
    if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
    for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
    const c = new Cube();
    const seenC = new Set();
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
    const seenE = new Set();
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
    if (c.toFacelets() !== s) return null;
    return c;
  }
}

// ---------------------------------------------------------------- combinatorics

const cnk = (n, k) => {
  if (k < 0 || k > n) return 0;
  if (k > n - k) k = n - k;
  let s = 1;
  for (let i = 0; i < k; i++) s = (s * (n - i)) / (i + 1);
  return Math.round(s);
};
const fact = (n) => { let r = 1; for (let i = 2; i <= n; i++) r *= i; return r; };

// Index of a subset of cubies (pieces lo..hi) inside a permutation:
//   a = combinatorial number of the positions holding them,
//   b = factorial (Lehmer) index of their order there; index = a * k! + b.
// The combination number is taken in ascending position order, except
// with rev, where it is taken from the far end instead. The two agree on
// the order index b; which one is used only decides which combination
// gets the number 0. The slice edges (pieces 8..11) sit at the far end
// when solved, so they use rev; the other subsets sit at the near end.
const ENC_POS = new Array(12);
const ENC_PCS = new Array(12);
const ENC_USED = new Uint8Array(12);
function subsetEncode(perm, lo, hi, nPos, rev) {
  const k = hi - lo + 1;
  let x = 0;
  for (let j = 0; j < nPos; j++) {
    const v = perm[j];
    if (v >= lo && v <= hi) { ENC_POS[x] = j; ENC_PCS[x] = v; x++; }
  }
  let a = 0;
  if (!rev) { for (let i = 0; i < k; i++) a += cnk(ENC_POS[i], i + 1); }
  else { for (let i = 0; i < k; i++) a += cnk((nPos - 1) - ENC_POS[k - 1 - i], i + 1); }
  ENC_USED.fill(0);
  let b = 0;
  for (let i = 0; i < k; i++) {
    let rank = 0;
    for (let q = lo; q < ENC_PCS[i]; q++) if (!ENC_USED[q - lo]) rank++;
    b = b * (k - i) + rank;
    ENC_USED[ENC_PCS[i] - lo] = 1;
  }
  return a * fact(k) + b;
}

const DEC_POS = new Array(12);
const DEC_AVAIL = new Array(12);
const DEC_PCS = new Array(12);
function subsetDecode(idx, lo, hi, nPos, out, rev) {
  const k = hi - lo + 1;
  const f = fact(k);
  let a = (idx / f) | 0;
  let b = idx % f;
  for (let i = k - 1; i >= 0; i--) {
    let p = nPos - 1;
    while (cnk(p, i + 1) > a) p--;
    DEC_POS[i] = rev ? (nPos - 1) - p : p;
    a -= cnk(p, i + 1);
  }
  // With rev the greedy pass above yields the positions in descending
  // order, so reverse them back into ascending order.
  if (rev) { for (let i = 0; i < (k / 2) | 0; i++) { const t = DEC_POS[i]; DEC_POS[i] = DEC_POS[k - 1 - i]; DEC_POS[k - 1 - i] = t; } }
  for (let i = 0; i < k; i++) DEC_AVAIL[i] = lo + i;
  for (let i = 0; i < k; i++) {
    const d = fact(k - 1 - i);
    const q = (b / d) | 0;
    b = b % d;
    DEC_PCS[i] = DEC_AVAIL[q];
    for (let j = q; j < k - 1 - i; j++) DEC_AVAIL[j] = DEC_AVAIL[j + 1];
  }
  for (let j = 0; j < nPos; j++) out[j] = -1;
  for (let i = 0; i < k; i++) out[DEC_POS[i]] = DEC_PCS[i];
}

// Corner twist (base-3 digits of co[0..6]; co[7] is forced by the sum)
// and edge flip (base-2 digits of eo[0..10]; eo[11] is forced).
const twistEncode = (co) => { let v = 0; for (let i = 0; i < 7; i++) v = 3 * v + co[i]; return v; };
function twistDecode(v, co) {
  let s = 0;
  for (let i = 6; i >= 0; i--) { co[i] = v % 3; s += co[i]; v = (v / 3) | 0; }
  co[7] = (3 - (s % 3)) % 3;
}
const flipEncode = (eo) => { let v = 0; for (let i = 0; i < 11; i++) v = 2 * v + eo[i]; return v; };
function flipDecode(v, eo) {
  let s = 0;
  for (let i = 10; i >= 0; i--) { eo[i] = v % 2; s += eo[i]; v = (v / 2) | 0; }
  eo[11] = (2 - (s % 2)) % 2;
}
const cornerParity = (cp) => {
  let s = 0;
  for (let i = 7; i >= 1; i--) for (let j = i - 1; j >= 0; j--) if (cp[j] > cp[i]) s++;
  return s % 2;
};

// ---------------------------------------------------------------- move tables
//
// Every coordinate below gets a table [value * 18 + move] -> new value.
// Built by decoding a value into cubies, turning a face, and encoding back.

const N_TWIST = 2187;   // 3^7 corner twists
const N_FLIP = 2048;    // 2^11 edge flips
const N_SLICE = 495;    // C(12,4) slice-edge positions
const N_FR = 11880;     // slice edges: positions x order (495 x 24)
const N_CP6 = 20160;    // corners URF..DLF: positions x order (28 x 720)
const N_EP6 = 20160;    // edges UR..DF in G1: positions x order (28 x 720)

let twistMove;
let flipMove;
let sliceMove;
let frMove;
let cp6Move;
let ep6Move;

function buildTwistMove() {
  const tab = new Int32Array(N_TWIST * 18);
  const co = new Array(8);
  const nc = new Array(8);
  for (let v = 0; v < N_TWIST; v++) {
    twistDecode(v, co);
    for (let f = 0; f < 6; f++) {
      const T = TURNS[f];
      for (let pw = 0; pw < 3; pw++) {
        for (let i = 0; i < 8; i++) nc[i] = (co[T.cp[i]] + T.co[i]) % 3;
        for (let i = 0; i < 8; i++) co[i] = nc[i];
        tab[v * 18 + f * 3 + pw] = twistEncode(co);
      }
      for (let i = 0; i < 8; i++) nc[i] = (co[T.cp[i]] + T.co[i]) % 3;
      for (let i = 0; i < 8; i++) co[i] = nc[i];
    }
  }
  return tab;
}

function buildFlipMove() {
  const tab = new Int32Array(N_FLIP * 18);
  const eo = new Array(12);
  const ne = new Array(12);
  for (let v = 0; v < N_FLIP; v++) {
    flipDecode(v, eo);
    for (let f = 0; f < 6; f++) {
      const T = TURNS[f];
      for (let pw = 0; pw < 3; pw++) {
        for (let i = 0; i < 12; i++) ne[i] = (eo[T.ep[i]] + T.eo[i]) % 2;
        for (let i = 0; i < 12; i++) eo[i] = ne[i];
        tab[v * 18 + f * 3 + pw] = flipEncode(eo);
      }
      for (let i = 0; i < 12; i++) ne[i] = (eo[T.ep[i]] + T.eo[i]) % 2;
      for (let i = 0; i < 12; i++) eo[i] = ne[i];
    }
  }
  return tab;
}

// Source position of the cubie that ends up at each position after move m
// (face * 3 + power), for corners (8) and edges (12): applying m to a
// state sends newState[to] = oldState[SRC[m][to]].
const MOVE_SRC_C = [];
const MOVE_SRC_E = [];
for (let m = 0; m < 18; m++) {
  const f = (m / 3) | 0;
  const t = (m % 3) + 1;
  let sc = TURNS[f].cp.slice();
  for (let k = 1; k < t; k++) { const prev = sc.slice(); for (let i = 0; i < 8; i++) sc[i] = TURNS[f].cp[prev[i]]; }
  MOVE_SRC_C.push(sc);
  let se = TURNS[f].ep.slice();
  for (let k = 1; k < t; k++) { const prev = se.slice(); for (let i = 0; i < 12; i++) se[i] = TURNS[f].ep[prev[i]]; }
  MOVE_SRC_E.push(se);
}

// Move table for a subset of cubies (corners lo..hi of 8, or edges lo..hi
// of 12). Positions outside the subset are filled with the remaining
// pieces in increasing order before turning; the subset's own transition
// does not depend on that filler, because a turn permutes positions.
// `moves` lists the move numbers the table is built for (all 18 by
// default); the UR..DF table only ever needs phase-2 moves, and its
// positions live in the first eight slots, which only those moves keep.
function buildSubsetMove(lo, hi, nPos, corner, rev, moves) {
  const k = hi - lo + 1;
  const size = cnk(nPos, k) * fact(k);
  const tab = new Int32Array(size * 18);
  const base = new Int32Array(nPos);
  const perm = new Int32Array(nPos);
  const rest = [];
  for (let p = 0; p < nPos; p++) if (p < lo || p > hi) rest.push(p);
  const list = moves ?? Array.from({ length: 18 }, (_, m) => m);
  for (let v = 0; v < size; v++) {
    subsetDecode(v, lo, hi, nPos, base, rev);
    let ri = 0;
    for (let j = 0; j < nPos; j++) if (base[j] === -1) base[j] = rest[ri++];
    for (const m of list) {
      const S = corner ? MOVE_SRC_C[m] : MOVE_SRC_E[m];
      for (let i = 0; i < nPos; i++) perm[i] = base[S[i]];
      tab[v * 18 + m] = subsetEncode(perm, lo, hi, nPos, rev);
    }
  }
  return tab;
}

// ---------------------------------------------------------------- pruning tables
//
// Phase 1: distance to G1 in (flip, slice) and in (twist, slice).
// Phase 2: distance to solved in (UR..DF edges, slice order, corner
// parity) and in (URF..DLF corners, slice order, corner parity).
// Each is an exact breadth-first distance, built once at start-up.

let pruneFlipSlice;
let pruneTwistSlice;
let pruneEdge2;
let pruneCorner2;

/** Phase 2's moves: U, U2, U', R2, F2, D, D2, D', L2, B2. */
const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];
const IN_MOVES2 = new Uint8Array(18);
for (const m of MOVES2) IN_MOVES2[m] = 1;

function buildPrune1(size, coordMove) {
  const t = new Uint8Array(size).fill(255);
  t[0] = 0;
  const q = new Int32Array(size);
  let qh = 0;
  let qt = 0;
  q[qt++] = 0;
  while (qh < qt) {
    const s = q[qh++];
    const d = t[s];
    const coord = (s / N_SLICE) | 0;
    const slice = s % N_SLICE;
    for (let m = 0; m < 18; m++) {
      const ns = coordMove[coord * 18 + m] * N_SLICE + sliceMove[slice * 18 + m];
      if (t[ns] === 255) { t[ns] = d + 1; q[qt++] = ns; }
    }
  }
  return t;
}

function buildPrune2(size, coordMove) {
  const t = new Uint8Array(size).fill(255);
  t[0] = 0;
  const q = new Int32Array(size);
  let qh = 0;
  let qt = 0;
  q[qt++] = 0;
  while (qh < qt) {
    const s = q[qh++];
    const d = t[s];
    const parity = s % 2;
    const fr = ((s / 2) | 0) % 24;
    const coord = (s / 48) | 0;
    for (let k = 0; k < 10; k++) {
      const m = MOVES2[k];
      const nc = coordMove[coord * 18 + m];
      const nfr = frMove[fr * 18 + m] % 24;
      const np = parity ^ (m % 3 === 1 ? 0 : 1);
      const ns = (nc * 24 + nfr) * 2 + np;
      if (t[ns] === 255) { t[ns] = d + 1; q[qt++] = ns; }
    }
  }
  return t;
}

function initTables() {
  if (pruneFlipSlice) return;
  twistMove = buildTwistMove();
  flipMove = buildFlipMove();
  frMove = buildSubsetMove(8, 11, 12, false, true);
  cp6Move = buildSubsetMove(0, 5, 8, true, false);
  ep6Move = buildSubsetMove(0, 5, 8, false, false, MOVES2);
  sliceMove = new Int32Array(N_SLICE * 18);
  for (let s = 0; s < N_SLICE; s++) {
    for (let m = 0; m < 18; m++) sliceMove[s * 18 + m] = (frMove[(s * 24) * 18 + m] / 24) | 0;
  }
  pruneFlipSlice = buildPrune1(N_FLIP * N_SLICE, flipMove);
  pruneTwistSlice = buildPrune1(N_TWIST * N_SLICE, twistMove);
  pruneEdge2 = buildPrune2(N_EP6 * 24 * 2, ep6Move);
  pruneCorner2 = buildPrune2(N_CP6 * 24 * 2, cp6Move);
}

const dist1 = (flip, twist, slice) => {
  const a = pruneFlipSlice[flip * N_SLICE + slice];
  const b = pruneTwistSlice[twist * N_SLICE + slice];
  return a > b ? a : b;
};
const dist2 = (ep6, cp6, fr, parity) => {
  const fp = fr % 24;
  const a = pruneEdge2[(ep6 * 24 + fp) * 2 + parity];
  const b = pruneCorner2[(cp6 * 24 + fp) * 2 + parity];
  return a > b ? a : b;
};

// ---------------------------------------------------------------- the search
//
// Phase 1 enumerates move strings of increasing length d1; at each leaf
// that lands in G1, phase 2 is tried at increasing length d2. The best
// (shortest) solution found inside a fixed node budget is kept, so the
// result depends only on the node count, never on timing.
//
// Move order rules (standard duplicate elimination): never turn the same
// face twice running, and of a pair of opposite faces only the order
// U-then-D, R-then-L, F-then-B is explored (the reverse order reaches the
// same cube, since opposite turns commute).
const NEXT1 = [];
const NEXT2 = [];
for (let last = 0; last < 7; last++) {
  const a = [];
  for (let f = 0; f < 6; f++) {
    if (last === 6 || (f !== last && f !== last - 3)) for (let p = 0; p < 3; p++) a.push(f * 3 + p);
  }
  NEXT1.push(a);
  NEXT2.push(MOVES2.filter((m) => last === 6 || (((m / 3) | 0) !== last && ((m / 3) | 0) !== last - 3)));
}

/**
 * Search one cube (already in the solver's UD orientation) for the
 * shortest two-phase solution within `budget` search nodes.
 * With `first`, stop at the first solution of at most `maxLen` moves.
 * Returns { moves: number[] | null, nodes }.
 */
function solveVariant(cube, budget, maxLen, first) {
  const flip0 = flipEncode(cube.eo);
  const twist0 = twistEncode(cube.co);
  const slice0 = (subsetEncode(cube.ep, 8, 11, 12, true) / 24) | 0;
  const path = new Int8Array(32);
  let best = null;
  let bestLen = maxLen + 1;
  let spent = 0;
  let stop = false;

  function phase2(depth, togo, ep6, cp6, fr, parity, last) {
    spent++;
    if (spent > budget) { stop = true; return false; }
    const d = dist2(ep6, cp6, fr, parity);
    if (togo === 0) return d === 0;
    if (d > togo) return false;
    const next = NEXT2[last];
    for (let i = 0; i < next.length; i++) {
      const m = next[i];
      path[depth] = m;
      if (phase2(depth + 1, togo - 1, ep6Move[ep6 * 18 + m], cp6Move[cp6 * 18 + m], frMove[fr * 18 + m], parity ^ (m % 3 === 1 ? 0 : 1), (m / 3) | 0)) return true;
      if (stop) return false;
    }
    return false;
  }

  function startPhase2(d1) {
    const st = cube.clone();
    for (let i = 0; i < d1; i++) st.applyMove(path[i]);
    const cp6 = subsetEncode(st.cp, 0, 5, 8, false);
    const ep6 = subsetEncode(st.ep, 0, 5, 12, false);
    const fr = subsetEncode(st.ep, 8, 11, 12, true);
    const parity = cornerParity(st.cp);
    const last = d1 === 0 ? 6 : (path[d1 - 1] / 3) | 0;
    const d2min = dist2(ep6, cp6, fr, parity);
    for (let d2 = d2min; d1 + d2 < bestLen; d2++) {
      if (phase2(d1, d2, ep6, cp6, fr, parity, last)) {
        best = Array.from(path.subarray(0, d1 + d2));
        bestLen = d1 + d2;
        if (first) stop = true;
        return;
      }
      if (stop) return;
    }
  }

  function phase1(depth, togo, flip, twist, slice, last) {
    spent++;
    if (spent > budget) { stop = true; return; }
    const d = dist1(flip, twist, slice);
    if (togo === 0) {
      // A phase-1 string ending in a G1 move is a duplicate: that move
      // belongs in phase 2 at the same total length, so skip it here.
      if (d === 0 && (depth === 0 || !IN_MOVES2[path[depth - 1]])) startPhase2(depth);
      return;
    }
    if (d > togo) return;
    const next = NEXT1[last];
    for (let i = 0; i < next.length; i++) {
      const m = next[i];
      path[depth] = m;
      phase1(depth + 1, togo - 1, flipMove[flip * 18 + m], twistMove[twist * 18 + m], sliceMove[slice * 18 + m], (m / 3) | 0);
      if (stop) return;
    }
  }

  for (let d1 = 0; d1 < bestLen && !stop; d1++) phase1(0, d1, flip0, twist0, slice0, 6);
  return { moves: best, nodes: spent };
}

// ---------------------------------------------------------------- whole-cube rotations
//
// A facelet is located by its outward normal and its position. A rotation
// moves both; the colour letters are relabelled by the same face
// permutation, so a rotated cube is still a valid facelet string (its
// centres match its faces) and the solved cube stays solved. Solving the
// rotated cube and mapping its moves back through the inverse rotation
// solves the original cube, with a different face pair as the UD axis.
function faceletGeom(face, row, col) {
  if (face === 0) return { n: [0, 1, 0], p: [col - 1, 1, row - 1] };
  if (face === 1) return { n: [1, 0, 0], p: [1, 1 - row, 1 - col] };
  if (face === 2) return { n: [0, 0, 1], p: [col - 1, 1 - row, 1] };
  if (face === 3) return { n: [0, -1, 0], p: [col - 1, -1, 1 - row] };
  if (face === 4) return { n: [-1, 0, 0], p: [-1, 1 - row, col - 1] };
  return { n: [0, 0, -1], p: [1 - col, 1 - row, -1] };
}
const GEOM = [];
for (let f = 0; f < 6; f++) for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) GEOM.push(faceletGeom(f, r, c));
const geomKey = (n, p) => n.join(',') + '|' + p.join(',');
const GEOM_LOOKUP = new Map(GEOM.map((g, i) => [geomKey(g.n, g.p), i]));
const FACE_BY_NORMAL = new Map(GEOM.filter((g, i) => i % 9 === 4).map((g, f) => [g.n.join(','), f]));

// Rx: UD axis <-> FB axis. Rz: UD axis <-> RL axis. Identity first.
const ROTATIONS = [
  { name: 'UD', rot: (v) => v, inv: (v) => v },
  { name: 'FB', rot: (v) => [v[0], -v[2], v[1]], inv: (v) => [v[0], v[2], -v[1]] },
  { name: 'RL', rot: (v) => [-v[1], v[0], v[2]], inv: (v) => [v[1], -v[0], v[2]] },
];

function rotateFacelets(rot, s) {
  const letterMap = {};
  for (let f = 0; f < 6; f++) letterMap[FACES[f]] = FACES[FACE_BY_NORMAL.get(rot(GEOM[f * 9 + 4].n).join(','))];
  const out = new Array(54);
  for (let i = 0; i < 54; i++) out[GEOM_LOOKUP.get(geomKey(rot(GEOM[i].n), rot(GEOM[i].p)))] = letterMap[s[i]];
  return out.join('');
}

function unmapMoves(inv, moves) {
  return moves.map((m) => {
    const f = (m / 3) | 0;
    const oldFace = FACE_BY_NORMAL.get(inv(GEOM[f * 9 + 4].n).join(','));
    return oldFace * 3 + (m % 3);
  });
}

// ---------------------------------------------------------------- driver

// Fixed work budget per cube per axis (search nodes). No clock is read:
// the same input always produces the same output bytes.
const NODES_PER_AXIS = 3000000;
const FALLBACK_NODES = 30000000;

function solveCube(facelets) {
  const cube = Cube.fromFacelets(facelets);
  if (cube === null) throw new Error('cube.txt names no cube');
  let best = null;
  for (const rot of ROTATIONS) {
    if (best !== null && best.length <= 16) break;
    const rotated = rotateFacelets(rot.rot, facelets);
    const vcube = Cube.fromFacelets(rotated);
    if (vcube === null) continue;
    const r = solveVariant(vcube, NODES_PER_AXIS, 22, false);
    if (r.moves === null) continue;
    const back = unmapMoves(rot.inv, r.moves);
    if (!cube.clone().applyMoves(back).isSolved()) continue;
    if (best === null || back.length < best.length) best = back;
  }
  if (best === null) {
    const r = solveVariant(cube, FALLBACK_NODES, 22, true);
    if (r.moves !== null && cube.clone().applyMoves(r.moves).isSolved()) best = r.moves;
  }
  return best;
}

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
initTables();
for (const id of readdirSync(I).sort()) {
  let moves = null;
  try {
    moves = solveCube(readFileSync(join(I, id, 'cube.txt'), 'utf8').trim());
  } catch {
    moves = null;
  }
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), (moves ?? []).map(moveName).join(' ') + '\n');
}
