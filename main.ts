// Rubik's Cube solver (3x3x3) - two-phase algorithm, written from scratch.
//
// Input : a set of instances under the input directory
//         ($MAKEFUN_INPUT_DIR, default /input): one subdirectory per
//         instance, each holding cube.txt with a 54-letter facelet string
//         in Kociemba order (faces U,R,F,D,L,B).
// Output: for every instance <id>, a space-separated move string in the
//         half-turn metric (e.g. "R U2 F' ...") written to
//         <output dir>/<id>/solution.txt, where the output dir is
//         $MAKEFUN_OUTPUT_DIR (default /output).
//
// Only the Node.js standard library is used. The solver is deterministic:
// no wall-clock, no randomness anywhere in the search; the search budget is
// a fixed node count, so two runs on the same input write the same bytes.

import * as fs from "node:fs";
import * as path from "node:path";

// ---------------------------------------------------------------------------
// 1. Facelet geometry.
//
// Each of the 54 stickers is described by the 3D position of its cubie
// (coordinates in {-1,0,1}) and its outward normal. A face move rotates the
// layer whose position projects to +1 on the face's normal axis by -90
// degrees around that normal (clockwise as seen looking at the face).
// All move permutations below are derived from this geometry at startup, so
// there are no hand-copied permutation tables to get wrong.
// ---------------------------------------------------------------------------

type Vec = [number, number, number];

const FACE_NAMES = ["U", "R", "F", "D", "L", "B"];
const FACE_NORMALS: Vec[] = [
  [0, 1, 0], // U
  [1, 0, 0], // R
  [0, 0, 1], // F
  [0, -1, 0], // D
  [-1, 0, 0], // L
  [0, 0, -1], // B
];
// For each face: the 3D direction of increasing column and increasing row
// in the facelet string (row-major, as seen looking at that face; for U as
// seen from above with B at the top, for D as seen from below with F at top).
const FACE_COL: Vec[] = [
  [1, 0, 0], // U: left -> right is -x -> +x
  [0, 0, -1], // R: front -> back
  [1, 0, 0], // F: left -> right
  [1, 0, 0], // D: left -> right
  [0, 0, 1], // L: back -> front
  [-1, 0, 0], // B: right -> left as seen from behind
];
const FACE_ROW: Vec[] = [
  [0, 0, 1], // U: back -> front
  [0, -1, 0], // R: top -> bottom
  [0, -1, 0], // F
  [0, 0, -1], // D: front -> back
  [0, -1, 0], // L
  [0, -1, 0], // B
];

interface Sticker {
  pos: Vec;
  nor: Vec;
}

const STICKERS: Sticker[] = [];
for (let f = 0; f < 6; f++) {
  const n = FACE_NORMALS[f];
  const c = FACE_COL[f];
  const r = FACE_ROW[f];
  for (let row = 0; row < 3; row++) {
    for (let col = 0; col < 3; col++) {
      const pos: Vec = [
        n[0] + (col - 1) * c[0] + (row - 1) * r[0],
        n[1] + (col - 1) * c[1] + (row - 1) * r[1],
        n[2] + (col - 1) * c[2] + (row - 1) * r[2],
      ];
      STICKERS.push({ pos, nor: n });
    }
  }
}

function stickerKey(pos: Vec, nor: Vec): string {
  return pos.join(",") + "|" + nor.join(",");
}
const STICKER_INDEX = new Map<string, number>();
STICKERS.forEach((s, i) => STICKER_INDEX.set(stickerKey(s.pos, s.nor), i));

function dot(a: Vec, b: Vec): number {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
function cross(a: Vec, b: Vec): Vec {
  return [
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0],
  ];
}
// Rotate v by -90 degrees around unit axis n (Rodrigues, cos=0, sin=-1).
function rotMinus90(v: Vec, n: Vec): Vec {
  const cr = cross(n, v);
  const d = dot(n, v);
  return [
    -cr[0] + n[0] * d,
    -cr[1] + n[1] * d,
    -cr[2] + n[2] * d,
  ];
}

// FACELET_PERM[face][i] = index of the sticker that moves into position i
// when the given face is turned clockwise (quarter turn).
const FACELET_PERM: number[][] = [];
for (let f = 0; f < 6; f++) {
  const n = FACE_NORMALS[f];
  const perm = new Array<number>(54);
  for (let i = 0; i < 54; i++) {
    const s = STICKERS[i];
    if (dot(s.pos, n) === 1) {
      const np = rotMinus90(s.pos, n);
      const nn = rotMinus90(s.nor, n);
      // The sticker at i moves to position j; so perm[j] = i.
      const j = STICKER_INDEX.get(stickerKey(np, nn)) as number;
      perm[j] = i;
    } else {
      perm[i] = i;
    }
  }
  FACELET_PERM.push(perm);
}

function applyFaceletPerm(facelets: string, perm: number[]): string {
  let out = "";
  for (let i = 0; i < 54; i++) out += facelets[perm[i]];
  return out;
}

// ---------------------------------------------------------------------------
// 2. Cubie representation and conversion to/from facelets.
// Corners: 0 URF, 1 UFL, 2 ULB, 3 UBR, 4 DFR, 5 DLF, 6 DBL, 7 DRB
// Edges:   0 UR, 1 UF, 2 UL, 3 UB, 4 DR, 5 DF, 6 DL, 7 DB,
//          8 FR, 9 FL, 10 BL, 11 BR
// ---------------------------------------------------------------------------

const CORNER_FACELET: number[][] = [
  [8, 9, 20], // URF: U9 R1 F3
  [6, 18, 38], // UFL: U7 F1 L3
  [0, 36, 47], // ULB: U1 L1 B3
  [2, 45, 11], // UBR: U3 B1 R3
  [29, 26, 15], // DFR: D3 F9 R7
  [27, 44, 24], // DLF: D1 L9 F7
  [33, 53, 42], // DBL: D7 B9 L7
  [35, 17, 51], // DRB: D9 R9 B7
];
const CORNER_COLORS: string[][] = [
  ["U", "R", "F"],
  ["U", "F", "L"],
  ["U", "L", "B"],
  ["U", "B", "R"],
  ["D", "F", "R"],
  ["D", "L", "F"],
  ["D", "B", "L"],
  ["D", "R", "B"],
];
const EDGE_FACELET: number[][] = [
  [5, 10], // UR: U6 R2
  [7, 19], // UF: U8 F2
  [3, 37], // UL: U4 L2
  [1, 46], // UB: U2 B2
  [32, 16], // DR: D6 R8
  [28, 25], // DF: D2 F8
  [30, 43], // DL: D4 L8
  [34, 52], // DB: D8 B8
  [23, 12], // FR: F6 R4
  [21, 41], // FL: F4 L6
  [50, 39], // BL: B6 L4
  [48, 14], // BR: B4 R6
];
const EDGE_COLORS: string[][] = [
  ["U", "R"],
  ["U", "F"],
  ["U", "L"],
  ["U", "B"],
  ["D", "R"],
  ["D", "F"],
  ["D", "L"],
  ["D", "B"],
  ["F", "R"],
  ["F", "L"],
  ["B", "L"],
  ["B", "R"],
];

interface Cubie {
  cp: number[];
  co: number[];
  ep: number[];
  eo: number[];
}

function solvedCubie(): Cubie {
  return {
    cp: [0, 1, 2, 3, 4, 5, 6, 7],
    co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11],
    eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  };
}

function faceletToCubie(s: string): Cubie {
  const cp = new Array<number>(8);
  const co = new Array<number>(8);
  for (let i = 0; i < 8; i++) {
    const f = CORNER_FACELET[i];
    const cols = [s[f[0]], s[f[1]], s[f[2]]];
    let ori = 0;
    while (ori < 3 && cols[ori] !== "U" && cols[ori] !== "D") ori++;
    const prim = cols[ori];
    // The cubie is identified by the two other colours plus the primary.
    let found = -1;
    for (let j = 0; j < 8; j++) {
      const cc = CORNER_COLORS[j];
      if (
        cc.includes(cols[0]) &&
        cc.includes(cols[1]) &&
        cc.includes(cols[2]) &&
        cc[0] === prim
      ) {
        // cc[0] is the cubie's primary colour; must match the colour that
        // sits on the U/D facelet of this position up to rotation, which is
        // guaranteed because the set matches and the primary colour of the
        // cubie is its U/D colour.
        found = j;
        break;
      }
    }
    cp[i] = found;
    co[i] = ori;
  }
  const ep = new Array<number>(12);
  const eo = new Array<number>(12);
  for (let i = 0; i < 12; i++) {
    const f = EDGE_FACELET[i];
    const cols = [s[f[0]], s[f[1]]];
    let found = -1;
    let ori = 0;
    for (let j = 0; j < 12; j++) {
      const ec = EDGE_COLORS[j];
      if (
        (ec[0] === cols[0] && ec[1] === cols[1]) ||
        (ec[0] === cols[1] && ec[1] === cols[0])
      ) {
        found = j;
        ori = ec[0] === cols[0] ? 0 : 1;
        break;
      }
    }
    ep[i] = found;
    eo[i] = ori;
  }
  return { cp, co, ep, eo };
}

function cubieToFacelet(c: Cubie): string {
  const out = new Array<string>(54).fill("");
  for (let f = 0; f < 6; f++) out[f * 9 + 4] = FACE_NAMES[f]; // centres
  for (let i = 0; i < 8; i++) {
    const j = c.cp[i];
    const o = c.co[i];
    const f = CORNER_FACELET[i];
    for (let k = 0; k < 3; k++) {
      out[f[k]] = CORNER_COLORS[j][(k - o + 3) % 3];
    }
  }
  for (let i = 0; i < 12; i++) {
    const j = c.ep[i];
    const o = c.eo[i];
    const f = EDGE_FACELET[i];
    for (let k = 0; k < 2; k++) {
      out[f[k]] = EDGE_COLORS[j][(k - o + 2) % 2];
    }
  }
  return out.join("");
}

// Cubie multiplication: apply move state m to state a (a first, then m).
// new.cp[i] = a.cp[m.cp[i]], orientations add. This is the standard
// Kociemba convention and is verified against facelet application in tests.
function cubieMultiply(a: Cubie, m: Cubie): Cubie {
  const cp = new Array<number>(8);
  const co = new Array<number>(8);
  for (let i = 0; i < 8; i++) {
    cp[i] = a.cp[m.cp[i]];
    co[i] = (a.co[m.cp[i]] + m.co[i]) % 3;
  }
  const ep = new Array<number>(12);
  const eo = new Array<number>(12);
  for (let i = 0; i < 12; i++) {
    ep[i] = a.ep[m.ep[i]];
    eo[i] = (a.eo[m.ep[i]] + m.eo[i]) % 2;
  }
  return { cp, co, ep, eo };
}

// The 18 moves: index = face * 3 + (power - 1), power 1 = clockwise quarter,
// 2 = half, 3 = counter-clockwise quarter.
const MOVE_NAMES: string[] = [];
const MOVE_FACE: number[] = [];
const MOVE_POWER: number[] = [];
for (let f = 0; f < 6; f++) {
  for (let p = 1; p <= 3; p++) {
    MOVE_NAMES.push(FACE_NAMES[f] + (p === 1 ? "" : p === 2 ? "2" : "'"));
    MOVE_FACE.push(f);
    MOVE_POWER.push(p);
  }
}
const MOVE_CUBIE: Cubie[] = [];
{
  const solvedFacelets = cubieToFacelet(solvedCubie());
  for (let f = 0; f < 6; f++) {
    let state = solvedFacelets;
    for (let p = 1; p <= 3; p++) {
      state = applyFaceletPerm(state, FACELET_PERM[f]);
      MOVE_CUBIE.push(faceletToCubie(state));
    }
  }
}
// Moves allowed in phase 2 (the G1 subgroup): U,D any power; R,F,L,B half.
const PHASE2_MOVES: number[] = [];
for (let m = 0; m < 18; m++) {
  const f = MOVE_FACE[m];
  if (f === 0 || f === 3 || MOVE_POWER[m] === 2) PHASE2_MOVES.push(m);
}
const IS_PHASE2_MOVE = new Array<boolean>(18).fill(false);
PHASE2_MOVES.forEach((m) => (IS_PHASE2_MOVE[m] = true));

// Face axis / rank for canonical ordering of commuting opposite faces.
// Axes: U-D = 0, R-L = 1, F-B = 2. Rank: U,R,F = 0; D,L,B = 1.
const FACE_AXIS = [0, 1, 2, 0, 1, 2];
const FACE_RANK = [0, 0, 0, 1, 1, 1];
function moveForbiddenAfter(m: number, prev: number): boolean {
  if (prev < 0) return false;
  const f = MOVE_FACE[m];
  const pf = MOVE_FACE[prev];
  if (f === pf) return true;
  if (FACE_AXIS[f] === FACE_AXIS[pf] && FACE_RANK[f] < FACE_RANK[pf])
    return true;
  return false;
}

// ---------------------------------------------------------------------------
// 3. Coordinates.
// ---------------------------------------------------------------------------

function twistCoord(c: Cubie): number {
  let x = 0;
  for (let i = 0; i < 7; i++) x = x * 3 + c.co[i];
  return x;
}
function flipCoord(c: Cubie): number {
  let x = 0;
  for (let i = 0; i < 11; i++) x = x * 2 + c.eo[i];
  return x;
}
function binom(n: number, k: number): number {
  if (k < 0 || k > n) return 0;
  let r = 1;
  for (let i = 0; i < k; i++) r = (r * (n - i)) / (i + 1);
  return r;
}
// Colex rank of the 4 positions occupied by slice edges (8..11).
function sliceCoord(c: Cubie): number {
  const pos: number[] = [];
  for (let i = 0; i < 12; i++) if (c.ep[i] >= 8) pos.push(i);
  let x = 0;
  for (let j = 0; j < 4; j++) x += binom(pos[j], j + 1);
  return x;
}
const SLICE_SOLVED = 494; // positions 8,9,10,11

function permRank(p: number[]): number {
  const n = p.length;
  let x = 0;
  for (let i = 0; i < n; i++) {
    let smaller = 0;
    for (let j = i + 1; j < n; j++) if (p[j] < p[i]) smaller++;
    x = x * (n - i) + smaller;
  }
  return x;
}
function permUnrank(rank: number, n: number): number[] {
  const avail: number[] = [];
  for (let i = 0; i < n; i++) avail.push(i);
  const out: number[] = [];
  let fact = 1;
  for (let i = 2; i <= n; i++) fact *= i;
  let r = rank;
  for (let i = n; i >= 1; i--) {
    fact = fact / i;
    const idx = Math.floor(r / fact);
    r = r % fact;
    out.push(avail[idx]);
    avail.splice(idx, 1);
  }
  return out;
}
function cornerPermCoord(c: Cubie): number {
  return permRank(c.cp);
}
function edgePermCoord(c: Cubie): number {
  return permRank(c.ep.slice(0, 8));
}
function slicePermCoord(c: Cubie): number {
  return permRank(c.ep.slice(8, 12).map((e) => e - 8));
}
// Array-based variants used on the search hot path.
function cornerPermCoordA(cp: number[]): number {
  return permRank(cp);
}
function edgePermCoordA(ep: number[]): number {
  return permRank(ep.slice(0, 8));
}
function slicePermCoordA(ep: number[]): number {
  const s = [ep[8] - 8, ep[9] - 8, ep[10] - 8, ep[11] - 8];
  return permRank(s);
}
// Permutation parts of the move cubies, for cheap state updates in phase 1.
const MOVE_CP: number[][] = MOVE_CUBIE.map((m) => m.cp);
const MOVE_EP: number[][] = MOVE_CUBIE.map((m) => m.ep);

// Representative cubies for each coordinate value.
function twistRep(coord: number): Cubie {
  const c = solvedCubie();
  let x = coord;
  let sum = 0;
  for (let i = 6; i >= 0; i--) {
    c.co[i] = x % 3;
    sum += c.co[i];
    x = Math.floor(x / 3);
  }
  c.co[7] = (3 - (sum % 3)) % 3;
  return c;
}
function flipRep(coord: number): Cubie {
  const c = solvedCubie();
  let x = coord;
  let sum = 0;
  for (let i = 10; i >= 0; i--) {
    c.eo[i] = x % 2;
    sum += c.eo[i];
    x = Math.floor(x / 2);
  }
  c.eo[11] = sum % 2;
  return c;
}
function sliceRep(coord: number): Cubie {
  const c = solvedCubie();
  // Choose positions p0<p1<p2<p3 with colex rank coord.
  const pos = [0, 0, 0, 0];
  let x = coord;
  let hi = 11;
  for (let j = 3; j >= 0; j--) {
    let p = hi;
    while (binom(p, j + 1) > x) p--;
    pos[j] = p;
    x -= binom(p, j + 1);
    hi = p - 1;
  }
  const ep = new Array<number>(12).fill(-1);
  for (let j = 0; j < 4; j++) ep[pos[j]] = 8 + j;
  let next = 0;
  for (let i = 0; i < 12; i++) if (ep[i] < 0) ep[i] = next++;
  c.ep = ep;
  return c;
}
function cornerPermRep(coord: number): Cubie {
  const c = solvedCubie();
  c.cp = permUnrank(coord, 8);
  return c;
}
function edgePermRep(coord: number): Cubie {
  const c = solvedCubie();
  const p = permUnrank(coord, 8);
  for (let i = 0; i < 8; i++) c.ep[i] = p[i];
  return c;
}
function slicePermRep(coord: number): Cubie {
  const c = solvedCubie();
  const p = permUnrank(coord, 4);
  for (let i = 0; i < 4; i++) c.ep[8 + i] = 8 + p[i];
  return c;
}

// Coordinate move tables: table[coord * 18 + move].
function buildCoordMoveTable(
  size: number,
  rep: (coord: number) => Cubie,
  extract: (c: Cubie) => number,
  moves: number[],
): Int32Array {
  const table = new Int32Array(size * 18);
  for (let coord = 0; coord < size; coord++) {
    const r = rep(coord);
    for (const m of moves) {
      table[coord * 18 + m] = extract(cubieMultiply(r, MOVE_CUBIE[m]));
    }
  }
  return table;
}

const ALL_MOVES: number[] = [];
for (let m = 0; m < 18; m++) ALL_MOVES.push(m);

const TWIST_MOVE = buildCoordMoveTable(2187, twistRep, twistCoord, ALL_MOVES);
const FLIP_MOVE = buildCoordMoveTable(2048, flipRep, flipCoord, ALL_MOVES);
const SLICE_MOVE = buildCoordMoveTable(495, sliceRep, sliceCoord, ALL_MOVES);
const CORNER_MOVE = buildCoordMoveTable(
  40320,
  cornerPermRep,
  cornerPermCoord,
  ALL_MOVES,
);
const EDGE_MOVE = buildCoordMoveTable(
  40320,
  edgePermRep,
  edgePermCoord,
  PHASE2_MOVES,
);
const SLICE_PERM_MOVE = buildCoordMoveTable(
  24,
  slicePermRep,
  slicePermCoord,
  PHASE2_MOVES,
);

// ---------------------------------------------------------------------------
// 4. Pruning tables (BFS distances, generated deterministically at startup).
// ---------------------------------------------------------------------------

function buildPruning(
  sizeA: number,
  sizeB: number,
  moveA: Int32Array,
  moveB: Int32Array,
  moves: number[],
  startA: number,
  startB: number,
): Uint8Array {
  const dist = new Uint8Array(sizeA * sizeB).fill(255);
  const start = startA * sizeB + startB;
  dist[start] = 0;
  const queue = new Int32Array(sizeA * sizeB);
  let head = 0;
  let tail = 0;
  queue[tail++] = start;
  while (head < tail) {
    const cur = queue[head++];
    const a = Math.floor(cur / sizeB);
    const b = cur % sizeB;
    const d = dist[cur] + 1;
    for (const m of moves) {
      const na = moveA[a * 18 + m];
      const nb = moveB[b * 18 + m];
      const nidx = na * sizeB + nb;
      if (dist[nidx] === 255) {
        dist[nidx] = d;
        queue[tail++] = nidx;
      }
    }
  }
  return dist;
}

const PRUNE_TWIST_SLICE = buildPruning(
  2187,
  495,
  TWIST_MOVE,
  SLICE_MOVE,
  ALL_MOVES,
  0,
  SLICE_SOLVED,
);
const PRUNE_FLIP_SLICE = buildPruning(
  2048,
  495,
  FLIP_MOVE,
  SLICE_MOVE,
  ALL_MOVES,
  0,
  SLICE_SOLVED,
);
const PRUNE_CORNER_SLICE = buildPruning(
  40320,
  24,
  CORNER_MOVE,
  SLICE_PERM_MOVE,
  PHASE2_MOVES,
  0,
  0,
);
const PRUNE_EDGE_SLICE = buildPruning(
  40320,
  24,
  EDGE_MOVE,
  SLICE_PERM_MOVE,
  PHASE2_MOVES,
  0,
  0,
);

// ---------------------------------------------------------------------------
// 5. Search.
// ---------------------------------------------------------------------------

// Deterministic node budget for one two-phase solve. When a single run
// must answer many cubes, main() scales this down so the whole set stays
// well inside the time wall (see solveFacelets / main).
const DEFAULT_NODE_BUDGET = 4000000;

interface SearchState {
  nodes: number;
  limit: number;
  best: number[] | null;
  bestLen: number;
}

// Scratch buffers for child-move ordering, one per recursion depth (a
// parent and its child always work at different depths, so no clash).
const phase1Scratch: Int32Array[] = [];
const phase2Scratch: Int32Array[] = [];
for (let i = 0; i < 40; i++) {
  phase1Scratch.push(new Int32Array(18));
  phase2Scratch.push(new Int32Array(18));
}

function phase2Search(
  corner: number,
  edge: number,
  sliceP: number,
  depthLeft: number,
  prevMove: number,
  path: number[],
  st: SearchState,
): boolean {
  st.nodes++;
  if (st.nodes > st.limit) return false;
  const prune = Math.max(
    PRUNE_CORNER_SLICE[corner * 24 + sliceP],
    PRUNE_EDGE_SLICE[edge * 24 + sliceP],
  );
  if (prune > depthLeft) return false;
  if (corner === 0 && edge === 0 && sliceP === 0) return true;
  if (depthLeft === 0) return false;
  // Try children in order of increasing heuristic value: deterministic,
  // and it reaches a first solution much sooner. Children are encoded as
  // h * 32 + m in a scratch buffer so sorting is a plain numeric sort.
  const buf = phase2Scratch[depthLeft];
  let cnt = 0;
  for (const m of PHASE2_MOVES) {
    if (moveForbiddenAfter(m, prevMove)) continue;
    const nc = CORNER_MOVE[corner * 18 + m];
    const ne = EDGE_MOVE[edge * 18 + m];
    const ns = SLICE_PERM_MOVE[sliceP * 18 + m];
    const h = Math.max(
      PRUNE_CORNER_SLICE[nc * 24 + ns],
      PRUNE_EDGE_SLICE[ne * 24 + ns],
    );
    if (h <= depthLeft - 1) buf[cnt++] = h * 32 + m;
  }
  const view = buf.subarray(0, cnt).sort();
  for (let ci = 0; ci < cnt; ci++) {
    const m = view[ci] % 32;
    path.push(m);
    const found = phase2Search(
      CORNER_MOVE[corner * 18 + m],
      EDGE_MOVE[edge * 18 + m],
      SLICE_PERM_MOVE[sliceP * 18 + m],
      depthLeft - 1,
      m,
      path,
      st,
    );
    if (found) return true;
    path.pop();
    if (st.nodes > st.limit) return false;
  }
  return false;
}

// Depth-limited phase 1 DFS. When a G1 state is reached at exactly the
// target depth, try to finish it in phase 2 within the remaining allowance.
// Only the permutation arrays (cp, ep) are carried along, since the
// orientation coordinates are tracked through their move tables.
function phase1Search(
  cp: number[],
  ep: number[],
  twist: number,
  flip: number,
  slice: number,
  depthLeft: number,
  prevMove: number,
  path: number[],
  st: SearchState,
): void {
  st.nodes++;
  if (st.nodes > st.limit) return;
  const prune = Math.max(
    PRUNE_TWIST_SLICE[twist * 495 + slice],
    PRUNE_FLIP_SLICE[flip * 495 + slice],
  );
  if (prune > depthLeft) return;
  if (depthLeft === 0) {
    if (twist === 0 && flip === 0 && slice === SLICE_SOLVED) {
      // G1 reached. Try phase 2 with total length < bestLen.
      const allowance = st.bestLen - 1 - path.length;
      if (allowance < 0) return;
      const corner = cornerPermCoordA(cp);
      const edge = edgePermCoordA(ep);
      const sliceP = slicePermCoordA(ep);
      const p2prune = Math.max(
        PRUNE_CORNER_SLICE[corner * 24 + sliceP],
        PRUNE_EDGE_SLICE[edge * 24 + sliceP],
      );
      if (p2prune > allowance) return;
      // One depth-limited phase 2 search: any finish within the allowance
      // improves the best total, so there is no need to iterate depths.
      const p2path: number[] = [];
      const found = phase2Search(
        corner,
        edge,
        sliceP,
        allowance,
        path.length > 0 ? path[path.length - 1] : -1,
        p2path,
        st,
      );
      if (found) {
        st.best = path.concat(p2path);
        st.bestLen = st.best.length;
      }
    }
    return;
  }
  // Children ordered by increasing heuristic value (deterministic),
  // encoded as h * 32 + m in a per-depth scratch buffer.
  const buf = phase1Scratch[depthLeft];
  let cnt = 0;
  for (let m = 0; m < 18; m++) {
    if (moveForbiddenAfter(m, prevMove)) continue;
    const nt = TWIST_MOVE[twist * 18 + m];
    const nf = FLIP_MOVE[flip * 18 + m];
    const ns = SLICE_MOVE[slice * 18 + m];
    const h = Math.max(
      PRUNE_TWIST_SLICE[nt * 495 + ns],
      PRUNE_FLIP_SLICE[nf * 495 + ns],
    );
    if (h <= depthLeft - 1) buf[cnt++] = h * 32 + m;
  }
  const view = buf.subarray(0, cnt).sort();
  for (let ci = 0; ci < cnt; ci++) {
    const m = view[ci] % 32;
    const mcp = MOVE_CP[m];
    const mep = MOVE_EP[m];
    const ncp = new Array<number>(8);
    const nep = new Array<number>(12);
    for (let i = 0; i < 8; i++) ncp[i] = cp[mcp[i]];
    for (let i = 0; i < 12; i++) nep[i] = ep[mep[i]];
    path.push(m);
    phase1Search(
      ncp,
      nep,
      TWIST_MOVE[twist * 18 + m],
      FLIP_MOVE[flip * 18 + m],
      SLICE_MOVE[slice * 18 + m],
      depthLeft - 1,
      m,
      path,
      st,
    );
    path.pop();
    if (st.nodes > st.limit) return;
  }
}

function solveCubie(start: Cubie, limit: number): number[] {
  const st: SearchState = { nodes: 0, limit, best: null, bestLen: 25 };
  const twist0 = twistCoord(start);
  const flip0 = flipCoord(start);
  const slice0 = sliceCoord(start);
  if (twist0 === 0 && flip0 === 0 && slice0 === SLICE_SOLVED &&
      cornerPermCoord(start) === 0 && edgePermCoord(start) === 0 &&
      slicePermCoord(start) === 0) {
    return [];
  }
  // Phase 1 depth from its lower bound upward. A phase 1 of depth d1 can
  // only improve the best if d1 < bestLen.
  const lb = Math.max(
    PRUNE_TWIST_SLICE[twist0 * 495 + slice0],
    PRUNE_FLIP_SLICE[flip0 * 495 + slice0],
  );
  for (let d1 = lb; d1 < st.bestLen && d1 <= 14; d1++) {
    const path: number[] = [];
    phase1Search(
      start.cp.slice(),
      start.ep.slice(),
      twist0,
      flip0,
      slice0,
      d1,
      -1,
      path,
      st,
    );
    if (st.nodes > st.limit) break;
    if (st.best !== null && st.bestLen <= lb) break;
  }
  if (st.best === null) {
    // Fallback (should not happen): raise the cap and retry once.
    st.bestLen = 28;
    for (let d1 = lb; d1 < st.bestLen && d1 <= 16; d1++) {
      const path: number[] = [];
      phase1Search(
        start.cp.slice(),
        start.ep.slice(),
        twist0,
        flip0,
        slice0,
        d1,
        -1,
        path,
        st,
      );
      if (st.best !== null || st.nodes > st.limit) break;
    }
  }
  return st.best === null ? [] : st.best;
}

function invertMoves(moves: number[]): number[] {
  const out: number[] = [];
  for (let i = moves.length - 1; i >= 0; i--) {
    const f = MOVE_FACE[moves[i]];
    const p = MOVE_POWER[moves[i]];
    const invPower = p === 2 ? 2 : 4 - p;
    out.push(f * 3 + (invPower - 1));
  }
  return out;
}

function invertCubie(c: Cubie): Cubie {
  const inv: Cubie = {
    cp: new Array<number>(8),
    co: new Array<number>(8),
    ep: new Array<number>(12),
    eo: new Array<number>(12),
  };
  for (let i = 0; i < 8; i++) {
    inv.cp[c.cp[i]] = i;
  }
  for (let i = 0; i < 8; i++) {
    inv.co[i] = (3 - c.co[inv.cp[i]]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    inv.ep[c.ep[i]] = i;
  }
  for (let i = 0; i < 12; i++) {
    inv.eo[i] = c.eo[inv.ep[i]];
  }
  return inv;
}

export function solveFacelets(
  facelets: string,
  nodeBudget: number = DEFAULT_NODE_BUDGET,
): string {
  const cube = faceletToCubie(facelets);
  const direct = solveCubie(cube, nodeBudget);
  // Also solve the inverse cube; inverting its solution solves the original
  // and often comes out a move or two shorter. Deterministic either way.
  const invSol = solveCubie(invertCubie(cube), nodeBudget);
  const viaInverse = invertMoves(invSol);
  let best = direct;
  if (
    viaInverse.length > 0 &&
    (best.length === 0 || viaInverse.length < best.length)
  ) {
    best = viaInverse;
  }
  return best.map((m) => MOVE_NAMES[m]).join(" ");
}

// ---------------------------------------------------------------------------
// 6. Input / output.
// ---------------------------------------------------------------------------

interface Job {
  id: string | null; // instance id, or null for a lone cube.txt
  cube: string;
}

function findJobs(inputDir: string): Job[] {
  const jobs: Job[] = [];
  if (!fs.existsSync(inputDir)) return jobs;
  const entries = fs.readdirSync(inputDir, { withFileTypes: true });
  const subdirs = entries
    .filter((e) => e.isDirectory())
    .map((e) => e.name)
    .sort();
  for (const id of subdirs) {
    const p = path.join(inputDir, id, "cube.txt");
    if (fs.existsSync(p)) {
      const m = fs.readFileSync(p, "utf8").match(/[URFDLB]{54}/);
      if (m) jobs.push({ id, cube: m[0] });
    }
  }
  if (jobs.length === 0) {
    // Fallback: a single cube.txt directly in the input directory.
    const p = path.join(inputDir, "cube.txt");
    if (fs.existsSync(p)) {
      const m = fs.readFileSync(p, "utf8").match(/[URFDLB]{54}/);
      if (m) jobs.push({ id: null, cube: m[0] });
    }
  }
  return jobs;
}

function main(): void {
  const inputDir =
    process.env.MAKEFUN_INPUT_DIR ||
    (fs.existsSync("/input") ? "/input" : ".");
  const outputDir =
    process.env.MAKEFUN_OUTPUT_DIR ||
    (fs.existsSync("/output") ? "/output" : ".");
  const jobs = findJobs(inputDir);
  // Scale the per-solve node budget to the number of cubes in this run so
  // a whole 10-cube set stays well inside the 60 s wall on one CPU, while
  // a single-cube run gets the full budget.
  const perSolve =
    jobs.length <= 1
      ? DEFAULT_NODE_BUDGET
      : Math.max(700000, Math.floor(18000000 / jobs.length));
  for (const job of jobs) {
    const sol = solveFacelets(job.cube, perSolve);
    const outDir =
      job.id === null ? outputDir : path.join(outputDir, job.id);
    fs.mkdirSync(outDir, { recursive: true });
    fs.writeFileSync(path.join(outDir, "solution.txt"), sol + "\n");
  }
}

// Run only when executed directly (not when imported by a test).
const invokedAs = process.argv[1] || "";
if (/main\.(ts|js|mts|mjs)$/.test(invokedAs)) {
  main();
}
