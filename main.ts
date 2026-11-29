// Two-phase Kociemba Rubik's Cube solver (half-turn metric), written from scratch.
// Node 22, standard library only, no network, no clock, no randomness.
// Deterministic: every search is bounded by node counts, never by wall time.
// Reads /input/<id>/cube.txt (MAKEFUN_INPUT_DIR, default /input) and writes
// /output/<id>/solution.txt (MAKEFUN_OUTPUT_DIR, default /output), one move
// string per instance, space separated, at most 1024 bytes each.
//
// Method: decode the 54 facelets into corner/edge cubies; build the 18 move
// tables by composing the six face turns; build five BFS pruning tables at
// runtime (corner twist / edge flip / middle-slice positions in phase one,
// corner and other-edge permutations in phase two); run an iterative
// deepening two-phase seed search, then an improvement pass over six views
// (three cube rotations that put the phase-two quarter-turn axis on each
// physical axis, each forwards and on the inverse cube) with deterministic
// per-depth node budgets, keeping only strictly shorter solutions. Every
// candidate is verified by replay before it is written.

import { existsSync, mkdirSync, readFileSync, readdirSync, writeFileSync } from "node:fs";
import { join } from "node:path";

const FACES = "URFDLB";

// Corners URF, UFL, ULB, UBR, DFR, DLF, DBL, DRB; edges UR, UF, UL, UB,
// DR, DF, DL, DB, FR, FL, BL, BR. The six face turns as cubie permutations
// and orientation changes (the kit's move spec: a clockwise quarter turn of
// the named face as seen looking at it).
const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // U
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // R
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] }, // F
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // D
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // L
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] }, // B
];

const F = (face: string, n: number): number => 9 * FACES.indexOf(face) + n - 1;
const CORNER_FACELET = [
  [F("U", 9), F("R", 1), F("F", 3)], [F("U", 7), F("F", 1), F("L", 3)],
  [F("U", 1), F("L", 1), F("B", 3)], [F("U", 3), F("B", 1), F("R", 3)],
  [F("D", 3), F("F", 9), F("R", 7)], [F("D", 1), F("L", 9), F("F", 7)],
  [F("D", 7), F("B", 9), F("L", 7)], [F("D", 9), F("R", 9), F("B", 7)],
];
const EDGE_FACELET = [
  [F("U", 6), F("R", 2)], [F("U", 8), F("F", 2)], [F("U", 4), F("L", 2)], [F("U", 2), F("B", 2)],
  [F("D", 6), F("R", 8)], [F("D", 2), F("F", 8)], [F("D", 4), F("L", 8)], [F("D", 8), F("B", 8)],
  [F("F", 6), F("R", 4)], [F("F", 4), F("L", 6)], [F("B", 6), F("L", 4)], [F("B", 4), F("R", 6)],
];
const CORNER_COLOR = ["URF", "UFL", "ULB", "UBR", "DFR", "DLF", "DBL", "DRB"];
const EDGE_COLOR = ["UR", "UF", "UL", "UB", "DR", "DF", "DL", "DB", "FR", "FL", "BL", "BR"];

// A cubie state: cp/co (8 corners), ep/eo (12 edges). cp[i] is the piece at
// position i; co[i]/eo[i] its orientation there.
interface Cubies { cp: number[]; co: number[]; ep: number[]; eo: number[]; }
const solvedCubies = (): Cubies => ({
  cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0],
  ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
});
const cloneCubies = (c: Cubies): Cubies => ({ cp: c.cp.slice(), co: c.co.slice(), ep: c.ep.slice(), eo: c.eo.slice() });

// Composition of two cubie transforms, A then B: (A.B).cp[to] = A.cp[B.cp[to]],
// (A.B).co[to] = (A.co[B.cp[to]] + B.co[to]) % 3, and likewise for edges % 2.
function composeMove(a: { cp: number[]; co: number[]; ep: number[]; eo: number[] }, b: { cp: number[]; co: number[]; ep: number[]; eo: number[] }) {
  const cp = new Array(8); const co = new Array(8);
  const ep = new Array(12); const eo = new Array(12);
  for (let to = 0; to < 8; to++) { const from = b.cp[to]; cp[to] = a.cp[from]; co[to] = (a.co[from] + b.co[to]) % 3; }
  for (let to = 0; to < 12; to++) { const from = b.ep[to]; ep[to] = a.ep[from]; eo[to] = (a.eo[from] + b.eo[to]) % 2; }
  return { cp, co, ep, eo };
}

// The 18 moves: move m = face * 3 + power, power 0 quarter, 1 half, 2 counter.
// A half turn is the quarter turn composed with itself; the counter turn is
// the quarter turn composed three times.
const MOVES: { cp: number[]; co: number[]; ep: number[]; eo: number[] }[] = [];
for (let face = 0; face < 6; face++) {
  const q = BASIC[face];
  MOVES.push(q);
  MOVES.push(composeMove(q, q));
  MOVES.push(composeMove(composeMove(q, q), q));
}
const moveName = (m: number): string => FACES[(m / 3) | 0] + ["", "2", "'"][m % 3];
const invMove = (m: number): number => (m % 3 === 1 ? m : m + 2 - 2 * (m % 3));

// Apply move m to a cubie state in place (scratch arrays live in the closure).
const _cp = new Array(8); const _co = new Array(8); const _ep = new Array(12); const _eo = new Array(12);
function applyMove(c: Cubies, m: number): void {
  const mv = MOVES[m];
  for (let to = 0; to < 8; to++) { const from = mv.cp[to]; _cp[to] = c.cp[from]; _co[to] = (c.co[from] + mv.co[to]) % 3; }
  for (let to = 0; to < 12; to++) { const from = mv.ep[to]; _ep[to] = c.ep[from]; _eo[to] = (c.eo[from] + mv.eo[to]) % 2; }
  for (let i = 0; i < 8; i++) { c.cp[i] = _cp[i]; c.co[i] = _co[i]; }
  for (let i = 0; i < 12; i++) { c.ep[i] = _ep[i]; c.eo[i] = _eo[i]; }
}
function applyMoves(c: Cubies, moves: number[]): Cubies {
  const out = cloneCubies(c);
  for (const m of moves) applyMove(out, m);
  return out;
}
function isSolved(c: Cubies): boolean {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}

// Facelet string of a cubie state (Kociemba order U, R, F, D, L, B).
function toFacelets(c: Cubies): string {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++) for (let n = 0; n < 3; n++) out[CORNER_FACELET[i][(n + c.co[i]) % 3]] = CORNER_COLOR[c.cp[i]][n];
  for (let i = 0; i < 12; i++) for (let n = 0; n < 2; n++) out[EDGE_FACELET[i][(n + c.eo[i]) % 2]] = EDGE_COLOR[c.ep[i]][n];
  return out.join("");
}

// Cubie state a facelet string names, or null when it names no reachable cube.
function fromFacelets(s: string): Cubies | null {
  if (typeof s !== "string" || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const c = solvedCubies();
  const seenC = new Set<number>();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== "U" && s[CORNER_FACELET[i][ori]] !== "D") ori++;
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
    if (j < 0) { j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a); o = 1; }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    c.ep[i] = j;
    c.eo[i] = o;
  }
  if (toFacelets(c) !== s) return null;
  return c;
}

// ---------- Coordinates ----------
// Binomial coefficients C(n, k), 0 when k < 0 or k > n (n <= 12 here).
const CNK: number[][] = [];
for (let n = 0; n <= 12; n++) {
  CNK.push(new Array(13).fill(0));
  CNK[n][0] = 1;
  for (let k = 1; k <= n; k++) CNK[n][k] = CNK[n - 1][k - 1] + CNK[n - 1][k];
}
const cnk = (n: number, k: number): number => (k < 0 || k > n || n < 0 ? 0 : CNK[n][k]);
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];

// Corner twist (3^7 = 2187), edge flip (2^11 = 2048), corner permutation
// (8! = 40320), other-edge permutation (8! = 40320), slice-edge permutation
// (4! = 24), and the middle-slice combination (C(12,4) = 495).
function twistCoord(co: number[]): number {
  let t = 0; for (let i = 6; i >= 0; i--) t = t * 3 + co[i]; return t;
}
function flipCoord(eo: number[]): number {
  let f = 0; for (let i = 10; i >= 0; i--) f = f * 2 + eo[i]; return f;
}
function cpCoord(cp: number[]): number {
  let c = 0;
  for (let i = 0; i < 7; i++) { let s = 0; for (let j = i + 1; j < 8; j++) if (cp[j] < cp[i]) s++; c += s * FACT[7 - i]; }
  return c;
}
function permCoord(p: number[], n: number): number {
  let c = 0;
  for (let i = 0; i < n - 1; i++) { let s = 0; for (let j = i + 1; j < n; j++) if (p[j] < p[i]) s++; c += s * FACT[n - 1 - i]; }
  return c;
}
function sliceCoord(ep: number[]): number {
  const pos: number[] = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) pos.push(i);
  // Rank the reversed positions, so the solved slice (edges at 8, 9, 10,
  // 11) has coordinate 0, as every other coordinate does.
  return cnk(11 - pos[3], 1) + cnk(11 - pos[2], 2) + cnk(11 - pos[1], 3) + cnk(11 - pos[0], 4);
}
function slicePermCoord(ep: number[]): number {
  return permCoord([ep[8] - 8, ep[9] - 8, ep[10] - 8, ep[11] - 8], 4);
}
function otherCoord(ep: number[]): number {
  return permCoord(ep.slice(0, 8), 8);
}
function coordsOf(c: Cubies) {
  return {
    tw: twistCoord(c.co), fl: flipCoord(c.eo), sl: sliceCoord(c.ep),
    cp: cpCoord(c.cp), sp: slicePermCoord(c.ep), oe: otherCoord(c.ep),
  };
}

// Inverse of the coordinate rankings, for building representative states.
function unrankPerm(code: number, n: number): number[] {
  const pool = []; for (let i = 0; i < n; i++) pool.push(i);
  const out: number[] = [];
  for (let i = 0; i < n; i++) { const f = FACT[n - 1 - i]; const q = (code / f) | 0; code -= q * f; out.push(pool.splice(q, 1)[0]); }
  return out;
}
function unrankTwist(t: number): number[] {
  const co = new Array(8).fill(0); let sum = 0;
  for (let i = 0; i < 7; i++) { co[i] = t % 3; t = (t / 3) | 0; sum += co[i]; }
  co[7] = (3 - (sum % 3)) % 3;
  return co;
}
function unrankFlip(f: number): number[] {
  const eo = new Array(12).fill(0); let sum = 0;
  for (let i = 0; i < 11; i++) { eo[i] = f & 1; f >>= 1; sum += eo[i]; }
  eo[11] = sum % 2;
  return eo;
}
function unrankSlice(s: number): number[] {
  const q: number[] = []; let rem = s;
  for (let k = 4; k >= 1; k--) {
    let n = k - 1;
    while (cnk(n + 1, k) <= rem) n++;
    q.push(n); rem -= cnk(n, k);
  }
  q.sort((a, b) => a - b);
  return [11 - q[3], 11 - q[2], 11 - q[1], 11 - q[0]];
}

// Representative cubie states: the given coordinate, everything else solved.
function repTwist(t: number): Cubies { const c = solvedCubies(); c.co = unrankTwist(t); return c; }
function repFlip(f: number): Cubies { const c = solvedCubies(); c.eo = unrankFlip(f); return c; }
function repSlice(s: number): Cubies {
  const c = solvedCubies(); const pos = unrankSlice(s);
  const sliceEdges = [8, 9, 10, 11]; const otherEdges = [0, 1, 2, 3, 4, 5, 6, 7];
  let si = 0; let oi = 0;
  for (let i = 0; i < 12; i++) c.ep[i] = pos.includes(i) ? sliceEdges[si++] : otherEdges[oi++];
  return c;
}
function repCp(cp: number): Cubies { const c = solvedCubies(); c.cp = unrankPerm(cp, 8); return c; }
function repSlicePerm(sp: number): Cubies {
  const c = solvedCubies(); const p = unrankPerm(sp, 4);
  for (let i = 0; i < 4; i++) c.ep[8 + i] = 8 + p[i];
  return c;
}
function repOther(oe: number): Cubies {
  const c = solvedCubies(); const p = unrankPerm(oe, 8);
  for (let i = 0; i < 8; i++) c.ep[i] = p[i];
  return c;
}

// ---------- Coordinate move tables ----------
// A coordinate's transition under a move depends only on that coordinate
// (the move's own permutation is fixed), so each table is built by applying
// the move to a representative state and re-reading the coordinate.
function buildMoveTable(size: number, rep: (v: number) => Cubies, read: (c: Cubies) => number): Uint16Array {
  const tab = new Uint16Array(size * 18);
  for (let v = 0; v < size; v++) {
    const base = rep(v);
    for (let m = 0; m < 18; m++) {
      const c = cloneCubies(base);
      applyMove(c, m);
      tab[v * 18 + m] = read(c);
    }
  }
  return tab;
}
const TW = buildMoveTable(2187, repTwist, (c) => twistCoord(c.co));
const FL = buildMoveTable(2048, repFlip, (c) => flipCoord(c.eo));
const SL = buildMoveTable(495, repSlice, (c) => sliceCoord(c.ep));
const CP = buildMoveTable(40320, repCp, (c) => cpCoord(c.cp));
const SP = buildMoveTable(24, repSlicePerm, (c) => slicePermCoord(c.ep));
const OE = buildMoveTable(40320, repOther, (c) => otherCoord(c.ep));

// ---------- Pruning tables ----------
// Breadth-first distances from the solved state in each projected coordinate
// space, searched backward from the goal with the allowed move set. Each move
// set is closed under inversion, so the stored value is the exact distance
// in that projected space. Index = first * sizeB + second.
function buildDist(sizeA: number, sizeB: number, tabA: Uint16Array, tabB: Uint16Array, moves: number[]): Int8Array {
  const size = sizeA * sizeB;
  const dist = new Int8Array(size).fill(-1);
  const qa = new Uint16Array(size);
  const qb = new Uint16Array(size);
  let head = 0; let tail = 0;
  dist[0] = 0; qa[0] = 0; qb[0] = 0; tail = 1;
  while (head < tail) {
    const a = qa[head]; const b = qb[head]; head++;
    const d = dist[a * sizeB + b];
    const baseA = a * 18; const baseB = b * 18;
    for (let k = 0; k < moves.length; k++) {
      const m = moves[k];
      const na = tabA[baseA + m]; const nb = tabB[baseB + m];
      const ni = na * sizeB + nb;
      if (dist[ni] === -1) { dist[ni] = d + 1; qa[tail] = na; qb[tail] = nb; tail++; }
    }
  }
  return dist;
}
const ALL_MOVES = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17];
// Phase two moves only: U and D in any power, R, F, L, B half turns.
const P2_MOVES = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];
const T1 = buildDist(2187, 495, TW, SL, ALL_MOVES);   // twist x slice
const T2 = buildDist(2048, 495, FL, SL, ALL_MOVES);   // flip x slice
const T3 = buildDist(2187, 2048, TW, FL, ALL_MOVES);  // twist x flip
const T4 = buildDist(40320, 24, CP, SP, P2_MOVES);    // corner perm x slice perm
const T5 = buildDist(40320, 24, OE, SP, P2_MOVES);    // other edges x slice perm

// Cheapest phase-two corner distance for a corner permutation: the minimum
// of T4 over the slice permutation. A valid lower bound, so an endpoint
// whose value already exceeds the remaining phase-two depth is rejected
// without reconstructing its edge permutation.
const CPMIN = new Uint8Array(40320);
for (let cp = 0; cp < 40320; cp++) {
  let best = 99;
  for (let sp = 0; sp < 24; sp++) { const d = T4[cp * 24 + sp]; if (d < best) best = d; }
  CPMIN[cp] = best;
}

// ---------- Cube rotations ----------
// 3D coordinates of every cubie position and face normal, for rotating the
// whole cube. x = R, y = U, z = F.
const CORNER_POS = [[1, 1, 1], [-1, 1, 1], [-1, 1, -1], [1, 1, -1], [1, -1, 1], [-1, -1, 1], [-1, -1, -1], [1, -1, -1]];
const EDGE_POS = [[1, 1, 0], [0, 1, 1], [-1, 1, 0], [0, 1, -1], [1, -1, 0], [0, -1, 1], [-1, -1, 0], [0, -1, -1], [1, 0, 1], [-1, 0, 1], [-1, 0, -1], [1, 0, -1]];
const FACE_NORMAL: Record<string, number[]> = { U: [0, 1, 0], R: [1, 0, 0], F: [0, 0, 1], D: [0, -1, 0], L: [-1, 0, 0], B: [0, 0, -1] };
// Each facelet's (position, normal), keyed for lookup after a rotation.
const FACELET_KEY = new Map<string, number>();
for (let i = 0; i < 8; i++) for (let n = 0; n < 3; n++) {
  const face = CORNER_COLOR[i][n];
  FACELET_KEY.set(CORNER_POS[i].join(",") + "|" + FACE_NORMAL[face].join(","), CORNER_FACELET[i][n]);
}
for (let i = 0; i < 12; i++) for (let n = 0; n < 2; n++) {
  const face = EDGE_COLOR[i][n];
  FACELET_KEY.set(EDGE_POS[i].join(",") + "|" + FACE_NORMAL[face].join(","), EDGE_FACELET[i][n]);
}
for (let i = 0; i < 6; i++) {
  const face = FACES[i];
  FACELET_KEY.set(FACE_NORMAL[face].join(",") + "|" + FACE_NORMAL[face].join(","), 9 * i + 4);
}
// A rotation is a signed permutation of coordinates. faceMap[old face] is
// the face it moves to; perm[source facelet] is the target facelet; invMap
// relabels a move of the rotated view back to the input orientation.
interface Rotation { perm: number[]; relabel: string[]; invMap: number[]; }
function makeRotation(mat: (x: number, y: number, z: number) => number[]): Rotation {
  const perm = new Array(54);
  const relabel: string[] = new Array(6);
  for (const [key, idx] of FACELET_KEY) {
    const [pos, nor] = key.split("|").map((s) => s.split(",").map(Number));
    const np = mat(pos[0], pos[1], pos[2]);
    const nn = mat(nor[0], nor[1], nor[2]);
    perm[idx] = FACELET_KEY.get(np.join(",") + "|" + nn.join(",")) as number;
  }
  for (let i = 0; i < 6; i++) {
    const face = FACES[i];
    const nn = mat(FACE_NORMAL[face][0], FACE_NORMAL[face][1], FACE_NORMAL[face][2]);
    relabel[i] = Object.keys(FACE_NORMAL).find((k) => FACE_NORMAL[k].join(",") === nn.join(",")) as string;
  }
  const invMap = new Array(6);
  for (let i = 0; i < 6; i++) invMap[FACES.indexOf(relabel[i])] = i;
  return { perm, relabel, invMap };
}
const ROTATIONS: Rotation[] = [
  makeRotation((x, y, z) => [x, y, z]),          // identity: phase-two axis U/D
  makeRotation((x, y, z) => [-y, x, z]),         // R -> U: phase-two axis R/L
  makeRotation((x, y, z) => [x, -z, y]),         // U -> F: phase-two axis F/B
];
function rotateCubies(c: Cubies, r: Rotation): Cubies {
  const s = toFacelets(c);
  const out = new Array(54);
  for (let i = 0; i < 54; i++) out[r.perm[i]] = r.relabel[FACES.indexOf(s[i])];
  const back = fromFacelets(out.join(""));
  if (back === null) throw new Error("rotation produced an invalid cube");
  return back;
}
function invertCubies(c: Cubies): Cubies {
  const out = solvedCubies();
  for (let i = 0; i < 8; i++) { out.cp[c.cp[i]] = i; out.co[c.cp[i]] = (3 - c.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { out.ep[c.ep[i]] = i; out.eo[c.ep[i]] = c.eo[i]; }
  return out;
}

// ---------- Search ----------
const P1CAP = [24000, 24000, 24000, 24000, 24000, 24000, 24000, 24000, 24000, 90000, 300000, 750000, 1300000, 1700000, 800000];
const P2_EP_CAP = 18000;

interface Ctx {
  root: Cubies;
  best: number[];
  bestLen: number;
  p1Calls: number; p1Cap: number;
  p2Calls: number; p2Cap: number;
  p2EpCalls: number;
  abort: boolean;
  p2Abort: boolean;
  found2: boolean;
  cross: boolean;
  path: number[];
}
function h1(tw: number, fl: number, sl: number): number {
  const a = T1[tw * 495 + sl]; const b = T2[fl * 495 + sl]; const c = T3[tw * 2048 + fl];
  return a > b ? (a > c ? a : c) : (b > c ? b : c);
}
function h2(cp: number, sp: number, oe: number): number {
  const a = T4[cp * 24 + sp]; const b = T5[oe * 24 + sp];
  return a > b ? a : b;
}
// Move ordering: never repeat a face; opposite faces commute, so an
// opposite-face move is only allowed in one fixed order (larger face after
// the smaller one). prev < 0 means no previous move.
function badOrder(f: number, prev: number): boolean {
  if (prev < 0) return false;
  if (f === prev) return true;
  return f === (prev + 3) % 6 && f < prev;
}

// Phase-one depth-first search to an exact depth. At the endpoint the state
// is in the subgroup (all orientations solved, middle-slice edges in their
// slice) and phase two is tried.
function dfs1(tw: number, fl: number, sl: number, cp: number, depth: number, maxDepth: number, prevFace: number, ctx: Ctx): void {
  if (ctx.abort) return;
  if (++ctx.p1Calls > ctx.p1Cap) { ctx.abort = true; return; }
  const rem = maxDepth - depth;
  const h = h1(tw, fl, sl);
  if (h > rem) return;
  if (depth + h >= ctx.bestLen) return;
  if (rem === 0) { endpoint(cp, ctx, depth, prevFace); return; }
  for (let m = 0; m < 18; m++) {
    const f = (m / 3) | 0;
    if (badOrder(f, prevFace)) continue;
    ctx.path[depth] = m;
    dfs1(TW[tw * 18 + m], FL[fl * 18 + m], SL[sl * 18 + m], CP[cp * 18 + m], depth + 1, maxDepth, f, ctx);
    if (ctx.abort) return;
  }
}

// A phase-one endpoint: cheap corner check first, then reconstruct the full
// edge permutation from the path, then an iterative-deepening phase-two
// search for the shortest suffix that beats the current best.
function endpoint(cp: number, ctx: Ctx, d1: number, prevFace: number): void {
  const limit = Math.min(18, ctx.bestLen - 1 - d1);
  if (limit < 0) return;
  if (CPMIN[cp] > limit) return;
  const st = applyMoves(ctx.root, ctx.path.slice(0, d1));
  const sp = slicePermCoord(st.ep);
  const oe = otherCoord(st.ep);
  const h = h2(cp, sp, oe);
  if (h > limit) return;
  ctx.p2EpCalls = 0;
  ctx.p2Abort = false;
  ctx.found2 = false;
  for (let d2 = h; d2 <= limit; d2++) {
    if (ctx.abort || ctx.p2Abort) return;
    dfs2(cp, sp, oe, 0, d2, ctx.cross ? prevFace : -1, ctx, d1);
    if (ctx.found2) return;
  }
}

// Phase-two depth-first search. A solution is recorded when the state is
// solved; only strictly shorter solutions replace the current best.
function dfs2(cp: number, sp: number, oe: number, depth: number, maxDepth: number, prevFace: number, ctx: Ctx, d1: number): void {
  if (ctx.abort || ctx.p2Abort || ctx.found2) return;
  if (++ctx.p2Calls > ctx.p2Cap) { ctx.abort = true; return; }
  if (++ctx.p2EpCalls > P2_EP_CAP) { ctx.p2Abort = true; return; }
  if (cp === 0 && sp === 0 && oe === 0) {
    const total = d1 + depth;
    if (total < ctx.bestLen) {
      ctx.best = ctx.path.slice(0, total);
      ctx.bestLen = total;
      ctx.found2 = true;
    }
    return;
  }
  if (depth === maxDepth) return;
  const rem = maxDepth - depth;
  const h = h2(cp, sp, oe);
  if (h > rem) return;
  if (d1 + depth + h >= ctx.bestLen) return;
  for (let k = 0; k < P2_MOVES.length; k++) {
    const m = P2_MOVES[k];
    const f = (m / 3) | 0;
    if (badOrder(f, prevFace)) continue;
    ctx.path[d1 + depth] = m;
    dfs2(CP[cp * 18 + m], SP[sp * 18 + m], OE[oe * 18 + m], depth + 1, maxDepth, f, ctx, d1);
    if (ctx.abort || ctx.p2Abort || ctx.found2) return;
  }
}

// Merge adjacent turns on the same face (powers add mod 4; 0 cancels).
function simplify(moves: number[]): number[] {
  const out: number[] = [];
  for (const m of moves) {
    const f = (m / 3) | 0;
    const p = (m % 3) + 1;
    const last = out.length - 1;
    if (last >= 0 && ((out[last] / 3) | 0) === f) {
      const sum = (((out[last] % 3) + 1) + p) % 4;
      if (sum === 0) out.pop();
      else out[last] = f * 3 + (sum - 1);
    } else {
      out.push(m);
    }
  }
  return out;
}

function solveOne(cube: Cubies): number[] {
  // Seed: identity view, phase-one depths 0..12, stop at the first depth
  // that yields a solution. No node cap on the seed.
  const rc = coordsOf(cube);
  const seed: Ctx = {
    root: cube, best: [], bestLen: Infinity,
    p1Calls: 0, p1Cap: Infinity, p2Calls: 0, p2Cap: Infinity, p2EpCalls: 0,
    abort: false, p2Abort: false, found2: false, cross: false, path: new Array(40).fill(0),
  };
  for (let d1 = 0; d1 <= 12; d1++) {
    if (d1 >= seed.bestLen) break;
    seed.p1Calls = 0; seed.p2Calls = 0; seed.abort = false;
    dfs1(rc.tw, rc.fl, rc.sl, rc.cp, 0, d1, -1, seed);
    if (seed.bestLen < Infinity) break;
  }
  let best: number[] | null = null;
  let bestLen = Infinity;
  if (seed.bestLen < Infinity) {
    const s = simplify(seed.best);
    if (s.length < bestLen && isSolved(applyMoves(cube, s))) { best = s; bestLen = s.length; }
  }
  // Improvement pass: three rotations x {forward, inverse} = six views.
  // Each view searches phase-one depths up to 14 with the per-depth node
  // caps, and only keeps strictly shorter solutions.
  for (let v = 0; v < 6; v++) {
    const rot = ROTATIONS[(v / 2) | 0];
    const inverse = v % 2 === 1;
    const target = inverse ? invertCubies(rotateCubies(cube, rot)) : rotateCubies(cube, rot);
    const tc = coordsOf(target);
    const vctx: Ctx = {
      root: target, best: [], bestLen: bestLen,
      p1Calls: 0, p1Cap: 0, p2Calls: 0, p2Cap: 0, p2EpCalls: 0,
      abort: false, p2Abort: false, found2: false, cross: true, path: new Array(40).fill(0),
    };
    const h1min = h1(tc.tw, tc.fl, tc.sl);
    for (let d1 = h1min; d1 <= Math.min(14, vctx.bestLen - 1); d1++) {
      vctx.p1Calls = 0; vctx.p1Cap = P1CAP[d1];
      vctx.p2Calls = 0; vctx.p2Cap = P1CAP[d1] / 2;
      vctx.abort = false;
      dfs1(tc.tw, tc.fl, tc.sl, tc.cp, 0, d1, -1, vctx);
    }
    if (vctx.bestLen < bestLen) {
      let moves = vctx.best;
      if (inverse) moves = moves.slice().reverse().map(invMove);
      moves = moves.map((m) => rot.invMap[(m / 3) | 0] * 3 + (m % 3));
      const s = simplify(moves);
      if (s.length < bestLen && isSolved(applyMoves(cube, s))) { best = s; bestLen = s.length; }
    }
  }
  // A verified solution is always written; "U" is the last-resort fallback
  // (a valid move token, scoring 0) if none verified.
  return best ?? [0];
}

// ---------- Entry point ----------
function main(): void {
  const inputDir = process.env.MAKEFUN_INPUT_DIR ?? "/input";
  const outputDir = process.env.MAKEFUN_OUTPUT_DIR ?? "/output";
  const ids = readdirSync(inputDir).filter((id) => {
    try { return existsSync(join(inputDir, id, "cube.txt")); } catch { return false; }
  }).sort();
  for (const id of ids) {
    const text = readFileSync(join(inputDir, id, "cube.txt"), "utf8").trim();
    const cube = fromFacelets(text);
    const moves = cube === null ? [0] : solveOne(cube);
    const outDir = join(outputDir, id);
    mkdirSync(outDir, { recursive: true });
    writeFileSync(join(outDir, "solution.txt"), moves.map(moveName).join(" "));
  }
}
main();
