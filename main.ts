// Rubik's Cube solver — a two-phase search written from scratch for the
// make.fun "Build the best Rubik's Cube solver" bounty.
//
// Idea: Kociemba's two-phase method, implemented here with my own code and
// my own search structure. Phase 1 drives the cube into the subgroup G1
// (all edges and corners oriented, E-slice edges inside the E-slice). Its
// heuristic is the max over three pairwise-combined pruning tables
// (twist/flip, twist/slice, flip/slice), each built by breadth-first
// search at startup. Phase 2 finishes the cube inside G1 with
// corner/edge permutation coordinates and two more combined pruning
// tables (corner-permutation/slice, edge-permutation/slice). The search
// first enumerates the G1 states reachable within 11 phase-1 moves, once,
// then tries them shallowest-first for the smallest total move count; once
// a solution exists the remaining fixed node budget is spent trying one
// move shorter, then one shorter again, and so on.
//
// Determinism: the search is budgeted by counted nodes, never by the wall
// clock, so two runs on the same set write the same bytes. No network, no
// environment reads, no files outside /input, /output and /tmp.
//
// Usage: node main.ts — reads /input/<id>/cube.txt (or $MAKEFUN_INPUT_DIR)
// and writes /output/<id>/solution.txt (or $MAKEFUN_OUTPUT_DIR).
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------------------
// Cube model. Faces U R F D L B, facelet string in Kociemba order (54
// letters, nine per face, row by row as seen from outside). A cube is kept
// as corner permutation/orientation (cp/co, 8 corners) and edge
// permutation/orientation (ep/eo, 12 edges). Corners: URF UFL ULB UBR DFR
// DLF DBL DRB. Edges: UR UF UL UB DR DF DL DB FR FL BL BR.
// ---------------------------------------------------------------------------

const FACES = 'URFDLB';

// The six quarter turns, as cubie permutations and orientation deltas.
// cp[to] is the corner that moves into position `to`; co[to] is the twist
// added there; same shape for the edges. These are the defining tables of
// the cube's face turns (clockwise as seen looking at the face).
const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // U
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // R
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] }, // F
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // D
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // L
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] }, // B
];

// Move numbers: move = face * 3 + power, power 0 = quarter, 1 = half,
// 2 = counter-quarter. 18 moves in total.
const MOVE_NAMES = [];
for (let f = 0; f < 6; f++) {
  MOVE_NAMES.push(FACES[f], FACES[f] + '2', FACES[f] + "'");
}
// The ten moves that stay inside G1 (U/D in any power, half turns of R/F/L/B).
const P2_MOVES = [0, 1, 2, 9, 10, 11, 4, 7, 13, 16];
const P2_FACE = P2_MOVES.map((m) => (m / 3) | 0);
// Opposite face of each face (U<->D, R<->L, F<->B).
const OPP_FACE = [3, 4, 5, 0, 1, 2];

// Facelet positions (0-based) of each corner and edge, first entry the
// U/D (corners) or primary (edges) facelet.
const f = (face, n) => 9 * FACES.indexOf(face) + n - 1;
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

// Apply one quarter turn of `face` to the four arrays in place.
function applyQuarter(cp, co, ep, eo, face) {
  const mv = BASIC[face];
  const ncp = new Array(8);
  const nco = new Array(8);
  for (let to = 0; to < 8; to++) {
    const from = mv.cp[to];
    ncp[to] = cp[from];
    nco[to] = (co[from] + mv.co[to]) % 3;
  }
  const nep = new Array(12);
  const neo = new Array(12);
  for (let to = 0; to < 12; to++) {
    const from = mv.ep[to];
    nep[to] = ep[from];
    neo[to] = (eo[from] + mv.eo[to]) % 2;
  }
  for (let i = 0; i < 8; i++) { cp[i] = ncp[i]; co[i] = nco[i]; }
  for (let i = 0; i < 12; i++) { ep[i] = nep[i]; eo[i] = neo[i]; }
}

// Apply move number m (face * 3 + power) to the four arrays in place.
function applyMove(cp, co, ep, eo, m) {
  const face = (m / 3) | 0;
  const times = (m % 3) + 1;
  for (let k = 0; k < times; k++) applyQuarter(cp, co, ep, eo, face);
}

// Parse a 54-letter facelet string into cubie arrays (fresh arrays).
function parseFacelets(s) {
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    const a = s[CORNER_FACELET[i][0]];
    const b = s[CORNER_FACELET[i][1]];
    const c = s[CORNER_FACELET[i][2]];
    let cubie = -1;
    for (let j = 0; j < 8; j++) {
      const col = CORNER_COLOR[j];
      if ((col[0] === a || col[0] === b || col[0] === c) &&
          (col[1] === a || col[1] === b || col[1] === c) &&
          (col[2] === a || col[2] === b || col[2] === c)) { cubie = j; break; }
    }
    cp[i] = cubie;
    co[i] = (3 - CORNER_COLOR[cubie].indexOf(a)) % 3;
  }
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]];
    const b = s[EDGE_FACELET[i][1]];
    let edge = -1;
    for (let j = 0; j < 12; j++) {
      const col = EDGE_COLOR[j];
      if ((col[0] === a && col[1] === b) || (col[0] === b && col[1] === a)) { edge = j; break; }
    }
    ep[i] = edge;
    eo[i] = EDGE_COLOR[edge].indexOf(a);
  }
  return { cp, co, ep, eo };
}

// ---------------------------------------------------------------------------
// Coordinates. Each coordinate is a small number describing one aspect of
// the cube, with move tables built by applying moves to a representative
// cube, so the tables are consistent by construction.
//   twist  0..2186  corner orientation (base-3 digits of co[0..6])
//   flip   0..2047  edge orientation (base-2 digits of eo[0..10])
//   slice  0..494   positions of the four E-slice edges (FR FL BL BR)
//   cperm  0..40319 corner permutation (factorial number system)
//   eperm  0..40319 permutation of the eight U/D edges
//   sperm  0..23    permutation of the four E-slice edges among themselves
// ---------------------------------------------------------------------------

const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
const BINOM = [];
for (let n = 0; n <= 12; n++) {
  BINOM.push(new Array(5).fill(0));
  for (let k = 0; k <= 4; k++) {
    BINOM[n][k] = k === 0 ? 1 : n === 0 ? 0 : (n < k ? 0 : BINOM[n - 1][k - 1] + BINOM[n - 1][k]);
  }
}

// Rank a permutation (Lehmer code) of distinct values 0..n-1.
function permRank(p) {
  const n = p.length;
  let idx = 0;
  for (let i = 0; i < n; i++) {
    let smaller = 0;
    for (let j = i + 1; j < n; j++) if (p[j] < p[i]) smaller++;
    idx += smaller * FACT[n - 1 - i];
  }
  return idx;
}

// Inverse of permRank: the permutation of 0..n-1 with the given rank.
function permUnrank(idx, n) {
  const pool = [];
  for (let i = 0; i < n; i++) pool.push(i);
  const out = new Array(n);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const q = (idx / f) | 0;
    idx -= q * f;
    out[i] = pool.splice(q, 1)[0];
  }
  return out;
}

// Rank of the sorted positions p[0] < p[1] < p[2] < p[3] of four items
// among twelve (combinatorial number system, colex order).
function sliceRank(pos) {
  return BINOM[pos[0]][1] + BINOM[pos[1]][2] + BINOM[pos[2]][3] + BINOM[pos[3]][4];
}

// Inverse of sliceRank.
function sliceUnrank(idx) {
  const pos = new Array(4);
  let top = 11;
  for (let k = 4; k >= 1; k--) {
    let p = k - 1;
    while (p + 1 <= top && BINOM[p + 1][k] <= idx) p++;
    pos[k - 1] = p;
    idx -= BINOM[p][k];
    top = p - 1;
  }
  return pos;
}

function solvedArrays() {
  return {
    cp: [0, 1, 2, 3, 4, 5, 6, 7],
    co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11],
    eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  };
}

// Coordinate of a cubie cube's corner orientation.
function twistOf(co) {
  let idx = 0;
  for (let i = 0; i < 7; i++) idx = idx * 3 + co[i];
  return idx;
}
function flipOf(eo) {
  let idx = 0;
  for (let i = 0; i < 11; i++) idx = idx * 2 + eo[i];
  return idx;
}
function sliceOf(ep) {
  // Positions of the four E-slice edges, read with the position index
  // reversed (11 - p) so the solved cube, slice edges home at 8..11,
  // has coordinate 0, as every other coordinate does.
  const pos = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) pos.push(11 - i);
  pos.sort((a, b) => a - b);
  return sliceRank(pos);
}

// Build a move table for one coordinate: table[coord * nMoves + m] is the
// coordinate after move m, computed by applying the move to a cube that
// carries only that coordinate.
function buildMoveTable(size, nMoves, moves, makeRep, coordOf) {
  // Int32: permutation ranks reach 40319, past the Int16 ceiling of 32767.
  const table = new Int32Array(size * nMoves);
  for (let c = 0; c < size; c++) {
    const rep = makeRep(c);
    for (let k = 0; k < nMoves; k++) {
      const { cp, co, ep, eo } = solvedArrays();
      cp.splice(0, 8, ...rep.cp);
      co.splice(0, 8, ...rep.co);
      ep.splice(0, 12, ...rep.ep);
      eo.splice(0, 12, ...rep.eo);
      applyMove(cp, co, ep, eo, moves[k]);
      table[c * nMoves + k] = coordOf({ cp, co, ep, eo });
    }
  }
  return table;
}

const ALL_MOVES = [];
for (let m = 0; m < 18; m++) ALL_MOVES.push(m);

function twistRep(t) {
  const s = solvedArrays();
  let rest = t;
  let sum = 0;
  for (let i = 6; i >= 0; i--) {
    s.co[i] = rest % 3;
    sum += s.co[i];
    rest = (rest / 3) | 0;
  }
  s.co[7] = (3 - (sum % 3)) % 3;
  return s;
}
function flipRep(f) {
  const s = solvedArrays();
  let rest = f;
  let sum = 0;
  for (let i = 10; i >= 0; i--) {
    s.eo[i] = rest % 2;
    sum += s.eo[i];
    rest = (rest / 2) | 0;
  }
  s.eo[11] = sum % 2;
  return s;
}
function sliceRep(v) {
  const s = solvedArrays();
  const pos = sliceUnrank(v).map((x) => 11 - x).sort((a, b) => a - b);
  let si = 0;
  let ei = 0;
  for (let i = 0; i < 12; i++) {
    if (pos.includes(i)) { s.ep[i] = 8 + si; si++; }
    else { s.ep[i] = ei; ei++; }
  }
  return s;
}
function cpermRep(c) {
  const s = solvedArrays();
  s.cp = permUnrank(c, 8);
  return s;
}
function epermRep(e) {
  const s = solvedArrays();
  s.ep = permUnrank(e, 8).concat([8, 9, 10, 11]);
  return s;
}
function spermRep(v) {
  const s = solvedArrays();
  const p = permUnrank(v, 4);
  for (let i = 0; i < 4; i++) s.ep[8 + i] = 8 + p[i];
  return s;
}

// Move tables (built once at startup).
const twistMove = buildMoveTable(2187, 18, ALL_MOVES, twistRep, (c) => twistOf(c.co));
const flipMove = buildMoveTable(2048, 18, ALL_MOVES, flipRep, (c) => flipOf(c.eo));
const sliceMove = buildMoveTable(495, 18, ALL_MOVES, sliceRep, (c) => sliceOf(c.ep));
const cpermMove = buildMoveTable(40320, 10, P2_MOVES, cpermRep, (c) => permRank(c.cp));
const epermMove = buildMoveTable(40320, 10, P2_MOVES, epermRep, (c) => permRank(c.ep.slice(0, 8)));
const spermMove = buildMoveTable(24, 10, P2_MOVES, spermRep, (c) => permRank(c.ep.slice(8).map((v) => v - 8)));

// Breadth-first search from the solved coordinate: depth of every state.
function bfsPrune(size, nMoves, next) {
  const depth = new Int8Array(size).fill(-1);
  const queue = new Int32Array(size);
  depth[0] = 0;
  queue[0] = 0;
  let head = 0;
  let tail = 1;
  while (head < tail) {
    const s = queue[head++];
    const d = depth[s] + 1;
    for (let m = 0; m < nMoves; m++) {
      const ns = next(s, m);
      if (depth[ns] < 0) {
        depth[ns] = d;
        queue[tail++] = ns;
      }
    }
  }
  return depth;
}

// Pruning tables: admissible lower bounds on the moves still needed.
const flipSlicePrune = bfsPrune(2048 * 495, 18, (s, m) => {
  const fl = (s / 495) | 0;
  const sl = s % 495;
  return flipMove[fl * 18 + m] * 495 + sliceMove[sl * 18 + m];
});
const cpermSlicePrune = bfsPrune(40320 * 24, 10, (s, m) => {
  const cp = (s / 24) | 0;
  const sp = s % 24;
  return cpermMove[cp * 10 + m] * 24 + spermMove[sp * 10 + m];
});
// Pairwise-combined pruning tables: each pair's joint distance is at least
// as large as either coordinate's alone, so the max over the three pairs is
// a much tighter admissible heuristic than any single coordinate.
const twistFlipPrune = bfsPrune(2187 * 2048, 18, (s, m) => {
  const tw = (s / 2048) | 0;
  const fl = s % 2048;
  return twistMove[tw * 18 + m] * 2048 + flipMove[fl * 18 + m];
});
const twistSlicePrune = bfsPrune(2187 * 495, 18, (s, m) => {
  const tw = (s / 495) | 0;
  const sl = s % 495;
  return twistMove[tw * 18 + m] * 495 + sliceMove[sl * 18 + m];
});
const epSlicePrune = bfsPrune(40320 * 24, 10, (s, m) => {
  const ep = (s / 24) | 0;
  const sp = s % 24;
  return epermMove[ep * 10 + m] * 24 + spermMove[sp * 10 + m];
});

// Admissible lower bounds: phase 1 moves still needed (twist/flip/slice),
// phase 2 moves still needed (corner/edge permutations inside G1).
function h1Of(tw, fl, sl) {
  const a = twistFlipPrune[tw * 2048 + fl];
  const b = twistSlicePrune[tw * 495 + sl];
  const c = flipSlicePrune[fl * 495 + sl];
  return a > b ? (a > c ? a : c) : (b > c ? b : c);
}
function h2Of(cp, ep, sp) {
  const a = cpermSlicePrune[cp * 24 + sp];
  const b = epSlicePrune[ep * 24 + sp];
  return a > b ? a : b;
}

// ---------------------------------------------------------------------------
// Search. Two stages, both budgeted by counted nodes only (no clock is
// ever read, so two runs write the same bytes):
//   1. Phase-1 enumeration: one depth-first walk (heuristic = max over the
//      three pairwise pruning tables) down to a fixed depth, collecting
//      every G1 state it passes through, grouped by the depth reached and
//      deduplicated. One walk serves every target total, so the phase-1
//      tree is explored once instead of once per total depth (the old
//      structure re-walked it per depth and burned its budget in deep,
//      fruitless branches before ever reaching the useful G1 states).
//   2. Phase-2 attempts: for a target total T, each cached G1 state at
//      phase-1 depth d1 gets an IDA* phase-2 search (heuristic = max of
//      the two combined permutation tables) with limit T - d1 and a small
//      per-attempt node cap. The first success at the smallest T is the
//      shortest two-phase solution found; once one exists, the remaining
//      budget is spent trying T = best - 1, then best - 2, and so on.
// Move order skips a repeated face and the "A B A" pattern on opposite
// faces (A and B commute, so A B A' collapses to B and can never be part
// of a shortest solution).
// ---------------------------------------------------------------------------

// Per-cube node accounting (deterministic: no clock is ever read).
let nodes = 0;
let nodeCap = 0;
let capHit = false;
// Deepest phase-1 walk during enumeration (phase-1 depth is 12 at most).
const P1_MAX_DEPTH = 11;
// Nodes allowed for the one phase-1 enumeration walk.
const P1_ENUM_NODE_CAP = 3000000;
// Most G1 states kept per phase-1 depth (the walk meets far more).
const MAX_STATES_PER_DEPTH = 5000;
// After sorting by phase-2 lower bound, keep only the most promising
// states per depth for the phase-2 attempts.
const BEST_STATES_PER_DEPTH = 500;
// Nodes allowed for a single phase-2 attempt on one G1 state.
const P2_ATTEMPT_CAP = 300000;
// Total nodes allowed per cube, enumeration plus all attempts.
const TOTAL_NODE_BUDGET = 25000000;

const phase1Moves = new Array(14);
const phase2Moves = new Array(19);
let found2 = null;
// G1 states found by the enumeration, grouped by phase-1 depth.
let g1ByDepth = [];
// State key -> smallest phase-1 depth it was reached at. Depth-first
// search meets a state first down a long branch, so a later, shorter path
// to the same state must replace the longer one: the shorter path leaves
// more room for phase 2 and can only shorten the total.
let g1Seen = new Map();

// The scrambled cube being solved (its cubie arrays), so a recorded G1
// state replays the phase-1 path on the scrambled cube, not on a solved
// one: the coordinates after the path depend on where the path starts.
let startCp = null;
let startCo = null;
let startEp = null;
let startEo = null;

// Record the G1 state reached by the current phase-1 path, if new or
// reached by a shorter path than before.
function recordG1State(depth) {
  const cp = startCp.slice();
  const co = startCo.slice();
  const ep = startEp.slice();
  const eo = startEo.slice();
  for (let i = 0; i < depth; i++) applyMove(cp, co, ep, eo, phase1Moves[i]);
  const c = permRank(cp);
  const e = permRank(ep.slice(0, 8));
  const s = permRank(ep.slice(8).map((v) => v - 8));
  const key = (c * 40320 + e) * 24 + s;
  const prev = g1Seen.get(key);
  if (prev !== undefined && prev <= depth) return;
  if (prev !== undefined) {
    const old = g1ByDepth[prev];
    const at = old.findIndex((st) => st.key === key);
    if (at >= 0) old.splice(at, 1);
  }
  g1Seen.set(key, depth);
  const list = g1ByDepth[depth] || (g1ByDepth[depth] = []);
  if (list.length >= MAX_STATES_PER_DEPTH) return;
  list.push({ key, moves: phase1Moves.slice(0, depth), cp: c, ep: e, sp: s });
}

function enumDfs1(depth, maxDepth, prevFace, prevPrevFace, tw, fl, sl) {
  if (++nodes > nodeCap) { capHit = true; return; }
  const h = h1Of(tw, fl, sl);
  if (h === 0) recordG1State(depth);
  if (depth === maxDepth) return;
  if (h > maxDepth - depth) return;
  for (let face = 0; face < 6; face++) {
    if (face === prevFace) continue;
    if (face === prevPrevFace && OPP_FACE[face] === prevFace) continue;
    for (let power = 0; power < 3; power++) {
      const m = face * 3 + power;
      const ntw = twistMove[tw * 18 + m];
      const nfl = flipMove[fl * 18 + m];
      const nsl = sliceMove[sl * 18 + m];
      phase1Moves[depth] = m;
      enumDfs1(depth + 1, maxDepth, face, prevFace, ntw, nfl, nsl);
      if (capHit) return;
    }
  }
}

function dfs2(depth, maxDepth, prevFace, prevPrevFace, cp, ep, sp) {
  if (++nodes > nodeCap) { capHit = true; return false; }
  if (cp === 0 && ep === 0 && sp === 0) {
    found2 = phase2Moves.slice(0, depth);
    return true;
  }
  const h = h2Of(cp, ep, sp);
  if (depth === maxDepth) return false;
  if (h > maxDepth - depth) return false;
  for (let k = 0; k < 10; k++) {
    const face = P2_FACE[k];
    if (face === prevFace) continue;
    if (face === prevPrevFace && OPP_FACE[face] === prevFace) continue;
    const ncp = cpermMove[cp * 10 + k];
    const nep = epermMove[ep * 10 + k];
    const nsp = spermMove[sp * 10 + k];
    phase2Moves[depth] = P2_MOVES[k];
    if (dfs2(depth + 1, maxDepth, face, prevFace, ncp, nep, nsp)) return true;
    if (capHit) return false;
  }
  return false;
}

// Merge consecutive turns of one face (U U = U2, U U' cancels) and collapse
// the "A B A" pattern on opposite faces (they commute, so A B A' is just
// B). Purely algebraic: the shortened sequence solves the same cube.
// Phase-1 and phase-2 paths are each already clean, but their join can
// put two turns of one face next to each other.
function simplify(moves) {
  const seq = moves.slice();
  const pow = (m) => (m % 3) + 1; // quarter turns in the move
  const mk = (face, quarters) => (quarters === 0 ? -1 : face * 3 + quarters - 1);
  let changed = true;
  while (changed) {
    changed = false;
    for (let i = 0; i < seq.length - 1; i++) {
      const f0 = (seq[i] / 3) | 0;
      const f1 = (seq[i + 1] / 3) | 0;
      if (f0 === f1) {
        const q = (pow(seq[i]) + pow(seq[i + 1])) % 4;
        const m = mk(f0, q);
        seq.splice(i, 2, ...(m < 0 ? [] : [m]));
        changed = true;
        break;
      }
      if (i + 2 < seq.length) {
        const f2 = (seq[i + 2] / 3) | 0;
        if (f0 === f2 && OPP_FACE[f0] === f1) {
          const q = (pow(seq[i]) + pow(seq[i + 2])) % 4;
          const a = mk(f0, q);
          const out = a < 0 ? [seq[i + 1]] : [seq[i + 1], a];
          seq.splice(i, 3, ...out);
          changed = true;
          break;
        }
      }
    }
  }
  return seq;
}

// One phase-2 attempt on a cached G1 state, capped. Returns the full move
// list (phase-1 path plus phase-2 moves) or null.
function tryPhase2(state, limit) {
  if (limit < 0) return null;
  found2 = null;
  nodeCap = nodes + P2_ATTEMPT_CAP;
  capHit = false;
  dfs2(0, limit, -1, -1, state.cp, state.ep, state.sp);
  return found2 ? simplify(state.moves.concat(found2)) : null;
}

// Set while the last-resort path runs, so its attempts are not stopped
// by the ordinary per-cube node budget.
let emergency = false;

// Try to reach total length T using the cached G1 states: shallowest
// phase-1 depth first (it leaves the most room for phase 2), and within a
// depth the states whose phase-2 lower bound is smallest first.
function tryTotal(T) {
  for (let d1 = 0; d1 <= Math.min(T, g1ByDepth.length - 1); d1++) {
    const states = g1ByDepth[d1];
    if (!states) continue;
    const limit = T - d1;
    for (const st of states) {
      if (!emergency && nodes >= TOTAL_NODE_BUDGET) return null;
      const sol = tryPhase2(st, limit);
      if (sol) return sol;
    }
  }
  return null;
}

// Solve one cube (cubie arrays). Returns an array of move numbers.
function solveOne(cp, co, ep, eo) {
  startCp = cp;
  startCo = co;
  startEp = ep;
  startEo = eo;
  const tw = twistOf(co);
  const fl = flipOf(eo);
  const sl = sliceOf(ep);
  const lb1 = h1Of(tw, fl, sl);
  nodes = 0;
  // Stage 1: enumerate the G1 states once, to depth 11 (complete). A
  // deeper walk was tried and gave no shorter total, only more nodes.
  g1ByDepth = [];
  g1Seen = new Map();
  nodeCap = P1_ENUM_NODE_CAP;
  capHit = false;
  enumDfs1(0, P1_MAX_DEPTH, -1, -1, tw, fl, sl);
  for (let d = 0; d < g1ByDepth.length; d++) {
    const list = g1ByDepth[d];
    if (!list) continue;
    list.sort((a, b) => h2Of(a.cp, a.ep, a.sp) - h2Of(b.cp, b.ep, b.sp));
    if (list.length > BEST_STATES_PER_DEPTH) list.length = BEST_STATES_PER_DEPTH;
  }
  // Stage 2: find any solution, smallest total first.
  let best = null;
  for (let t = lb1; t <= 24 && !best; t++) best = tryTotal(t);
  // Shorten it while the node budget lasts.
  while (best && nodes < TOTAL_NODE_BUDGET) {
    const shorter = tryTotal(best.length - 1);
    if (shorter) { best = shorter; continue; }
    break;
  }
  if (!best) {
    // Last resort: walk one phase-1 level deeper and retry with generous
    // phase-2 caps. A two-phase solution always exists within depth 24,
    // so this is not expected to run.
    emergency = true;
    g1ByDepth = [];
    g1Seen = new Map();
    nodeCap = nodes + 20000000;
    capHit = false;
    enumDfs1(0, 12, -1, -1, tw, fl, sl);
    for (let d = 0; d < g1ByDepth.length; d++) {
      const list = g1ByDepth[d];
      if (!list) continue;
      list.sort((a, b) => h2Of(a.cp, a.ep, a.sp) - h2Of(b.cp, b.ep, b.sp));
      if (list.length > BEST_STATES_PER_DEPTH) list.length = BEST_STATES_PER_DEPTH;
    }
    for (let t = lb1; t <= 30 && !best; t++) best = tryTotal(t);
    emergency = false;
  }
  return best || [];
}

// ---------------------------------------------------------------------------
// Entry point: solve every instance under the input directory.
// ---------------------------------------------------------------------------

const IN_DIR = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const OUT_DIR = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

for (const entry of readdirSync(IN_DIR, { withFileTypes: true }).sort((a, b) => a.name.localeCompare(b.name))) {
  if (!entry.isDirectory()) continue;
  const id = entry.name;
  const text = readFileSync(join(IN_DIR, id, 'cube.txt'), 'utf8').trim();
  const cube = parseFacelets(text);
  const moves = solveOne(cube.cp, cube.co, cube.ep, cube.eo);
  mkdirSync(join(OUT_DIR, id), { recursive: true });
  writeFileSync(join(OUT_DIR, id, 'solution.txt'), moves.map((m) => MOVE_NAMES[m]).join(' ') + '\n');
}
