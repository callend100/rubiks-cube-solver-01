// Rubik's Cube solver for make.fun rubiks-cube-solver-01.
// Kociemba two-phase algorithm, written from scratch: cubie model derived from
// 3D geometry at startup, coordinate move/pruning tables generated at runtime,
// phase 1 + phase 2 IDA* with an extended search (several phase-1 depths,
// optimal phase 2 for each, best total kept). Deterministic: budgets are node
// counts, never the clock. Reads /input/<id>/cube.txt, writes
// /output/<id>/solution.txt (MAKEFUN_INPUT_DIR / MAKEFUN_OUTPUT_DIR override).
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------- geometry
// Facelet layout (Kociemba order U,R,F,D,L,B). Coordinates: +x=R, +y=U, +z=F.
const FACES = 'URFDLB';
const faceletPos = [], faceletNormal = [];
for (let f = 0; f < 6; f++) {
  for (let r = 0; r < 3; r++) {
    for (let c = 0; c < 3; c++) {
      let p, n;
      if (f === 0) { p = [c - 1, 1, r - 1]; n = [0, 1, 0]; }
      else if (f === 1) { p = [1, 1 - r, 1 - c]; n = [1, 0, 0]; }
      else if (f === 2) { p = [c - 1, 1 - r, 1]; n = [0, 0, 1]; }
      else if (f === 3) { p = [c - 1, -1, 1 - r]; n = [0, -1, 0]; }
      else if (f === 4) { p = [-1, 1 - r, c - 1]; n = [-1, 0, 0]; }
      else { p = [1 - c, 1 - r, -1]; n = [0, 0, -1]; }
      faceletPos.push(p); faceletNormal.push(n);
    }
  }
}
const key3 = (a) => a[0] + ',' + a[1] + ',' + a[2];
const faceletIndex = new Map();
for (let i = 0; i < 54; i++) faceletIndex.set(key3(faceletPos[i]) + '|' + key3(faceletNormal[i]), i);
const ROT = [
  ([x, y, z]) => [-z, y, x], ([x, y, z]) => [x, z, -y], ([x, y, z]) => [y, -x, z],
  ([x, y, z]) => [z, y, -x], ([x, y, z]) => [x, -z, y], ([x, y, z]) => [-y, x, z],
];
const LAYER = [[1, 1], [0, 1], [2, 1], [1, -1], [0, -1], [2, -1]];
const faceletPerm = [];
for (let f = 0; f < 6; f++) {
  const perm = new Int32Array(54);
  for (let i = 0; i < 54; i++) {
    let p = faceletPos[i], n = faceletNormal[i];
    if (p[LAYER[f][0]] === LAYER[f][1]) { p = ROT[f](p); n = ROT[f](n); }
    perm[faceletIndex.get(key3(p) + '|' + key3(n))] = i;
  }
  faceletPerm.push(perm);
}

// ------------------------------------------------------------- cubie model
const CORNER_POS = [[1,1,1],[-1,1,1],[-1,1,-1],[1,1,-1],[1,-1,1],[-1,-1,1],[-1,-1,-1],[1,-1,-1]];
const EDGE_POS = [[1,1,0],[0,1,1],[-1,1,0],[0,1,-1],[1,-1,0],[0,-1,1],[-1,-1,0],[0,-1,-1],[1,0,1],[-1,0,1],[-1,0,-1],[1,0,-1]];
const CORNER_COLORS = ['URF','UFL','ULB','UBR','DFR','DLF','DBL','DRB'];
const EDGE_COLORS = ['UR','UF','UL','UB','DR','DF','DL','DB','FR','FL','BL','BR'];

function cornerFacelets(pos) {
  const dirs = [];
  for (let a = 0; a < 3; a++) { const d = [0, 0, 0]; d[a] = pos[a]; dirs.push(d); }
  const ud = dirs[1], rest = [dirs[0], dirs[2]];
  const cross = (a, b) => [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]];
  const c0 = cross(ud, rest[0]);
  const ordered = (c0[0] === rest[1][0] && c0[1] === rest[1][1] && c0[2] === rest[1][2])
    ? [ud, rest[1], rest[0]] : [ud, rest[0], rest[1]];
  return ordered.map((d) => faceletIndex.get(key3(pos) + '|' + key3(d)));
}
function edgeFacelets(pos) {
  const dirs = [];
  for (let a = 0; a < 3; a++) if (pos[a] !== 0) { const d = [0, 0, 0]; d[a] = pos[a]; dirs.push(d); }
  dirs.sort((a, b) => (Math.abs(b[1]) - Math.abs(a[1])) || (Math.abs(b[2]) - Math.abs(a[2])));
  return dirs.map((d) => faceletIndex.get(key3(pos) + '|' + key3(d)));
}
const CORNER_FACELET = CORNER_POS.map(cornerFacelets);
const EDGE_FACELET = EDGE_POS.map(edgeFacelets);

function cubieFromFacelets(s) {
  const cp = new Int32Array(8), co = new Int32Array(8), ep = new Int32Array(12), eo = new Int32Array(12);
  for (let i = 0; i < 8; i++) {
    const cols = CORNER_FACELET[i].map((fi) => s[fi]);
    const ori = cols.findIndex((c) => c === 'U' || c === 'D');
    cp[i] = CORNER_COLORS.indexOf([cols[ori], cols[(ori + 1) % 3], cols[(ori + 2) % 3]].join(''));
    co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]], b = s[EDGE_FACELET[i][1]];
    let j = EDGE_COLORS.indexOf(a + b), o = 0;
    if (j < 0) { j = EDGE_COLORS.indexOf(b + a); o = 1; }
    ep[i] = j; eo[i] = o;
  }
  return { cp, co, ep, eo };
}

const SOLVED = 'UUUUUUUUURRRRRRRRRFFFFFFFFFDDDDDDDDDLLLLLLLLLBBBBBBBBB';
function applyFaceletPerm(s, perm) {
  const out = new Array(54);
  for (let i = 0; i < 54; i++) out[i] = s[perm[i]];
  return out.join('');
}
const BASIC = [];
for (let f = 0; f < 6; f++) BASIC.push(cubieFromFacelets(applyFaceletPerm(SOLVED, faceletPerm[f])));

const identityCubie = () => ({
  cp: Int32Array.from([0,1,2,3,4,5,6,7]), co: new Int32Array(8),
  ep: Int32Array.from([0,1,2,3,4,5,6,7,8,9,10,11]), eo: new Int32Array(12),
});
// out = a * b (b applied after a), cubie convention: out.cp[i] = a.cp[b.cp[i]]
function multiplyInto(a, b, out) {
  for (let i = 0; i < 8; i++) { const j = b.cp[i]; out.cp[i] = a.cp[j]; out.co[i] = (a.co[j] + b.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { const j = b.ep[i]; out.ep[i] = a.ep[j]; out.eo[i] = (a.eo[j] + b.eo[i]) % 2; }
  return out;
}
// All 18 moves as cubies.
const MOVES18 = [];
{
  const tmp = identityCubie();
  for (let f = 0; f < 6; f++) {
    let cur = identityCubie();
    for (let p = 0; p < 3; p++) {
      const nxt = identityCubie();
      multiplyInto(cur, BASIC[f], nxt);
      MOVES18.push(nxt);
      cur = nxt;
    }
  }
}
function applyMoveCubie(c, m, out) { return multiplyInto(c, MOVES18[m], out); }
function invertCubie(c) {
  const r = identityCubie();
  for (let i = 0; i < 8; i++) { r.cp[c.cp[i]] = i; r.co[c.cp[i]] = (3 - c.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { r.ep[c.ep[i]] = i; r.eo[c.ep[i]] = c.eo[i]; }
  return r;
}
function isSolvedCubie(c) {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}

// --------------------------------------------------------------- coordinates
const CNK = [];
for (let n = 0; n <= 12; n++) { CNK.push(new Array(13).fill(0)); CNK[n][0] = 1; for (let k = 1; k <= n; k++) CNK[n][k] = CNK[n-1][k-1] + (CNK[n-1][k] || 0); }
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];

function getTwist(co) { let t = 0; for (let i = 0; i < 7; i++) t = t * 3 + co[i]; return t; }
function setTwist(t, co) { let s = 0; for (let i = 6; i >= 0; i--) { co[i] = t % 3; s += co[i]; t = (t / 3) | 0; } co[7] = (3 - (s % 3)) % 3; }
function getFlip(eo) { let t = 0; for (let i = 0; i < 11; i++) t = t * 2 + eo[i]; return t; }
function setFlip(t, eo) { let s = 0; for (let i = 10; i >= 0; i--) { eo[i] = t % 2; s += eo[i]; t = (t / 2) | 0; } eo[11] = s % 2; }
function getSlice(ep) {
  let rank = 0, k = 0;
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) { k++; rank += CNK[i][k]; }
  return rank;
}
function setSlice(rank, ep) {
  const inSlice = new Uint8Array(12);
  let k = 4;
  for (let i = 11; i >= 0 && k > 0; i--) { if (CNK[i][k] <= rank) { rank -= CNK[i][k]; inSlice[i] = 1; k--; } }
  let a = 0, b = 8;
  for (let i = 0; i < 12; i++) ep[i] = inSlice[i] ? b++ : a++;
}
function permRank(p, n, off) {
  let rank = 0;
  for (let i = 0; i < n; i++) { let c = 0; for (let j = i + 1; j < n; j++) if (p[off + j] < p[off + i]) c++; rank += c * FACT[n - 1 - i]; }
  return rank;
}
function permUnrank(rank, n, out, base) {
  const avail = [];
  for (let i = 0; i < n; i++) avail.push(i + base);
  for (let i = 0; i < n; i++) { const f = FACT[n - 1 - i]; const idx = (rank / f) | 0; rank %= f; out[i] = avail.splice(idx, 1)[0]; }
}
const getCornerPerm = (cp) => permRank(cp, 8, 0);
const getEdgePerm = (ep) => permRank(ep, 8, 0);
function getSlicePerm(ep) {
  const tmp = [ep[8] - 8, ep[9] - 8, ep[10] - 8, ep[11] - 8];
  return permRank(tmp, 4, 0);
}
const SLICE_GOAL = getSlice(Int32Array.from([0,1,2,3,4,5,6,7,8,9,10,11]));

// ------------------------------------------------------------ move tables
function buildMoveTables() {
  const twistMove = new Int32Array(2187 * 18), flipMove = new Int32Array(2048 * 18), sliceMove = new Int32Array(495 * 18);
  const cornerMove = new Int32Array(40320 * 18), edgeMove = new Int32Array(40320 * 18), slicePermMove = new Int32Array(24 * 18);
  const c = identityCubie(), out = identityCubie();
  for (let t = 0; t < 2187; t++) { setTwist(t, c.co); for (let m = 0; m < 18; m++) twistMove[t * 18 + m] = getTwist(applyMoveCubie(c, m, out).co); }
  c.co.fill(0);
  for (let t = 0; t < 2048; t++) { setFlip(t, c.eo); for (let m = 0; m < 18; m++) flipMove[t * 18 + m] = getFlip(applyMoveCubie(c, m, out).eo); }
  c.eo.fill(0);
  for (let t = 0; t < 495; t++) { setSlice(t, c.ep); for (let m = 0; m < 18; m++) sliceMove[t * 18 + m] = getSlice(applyMoveCubie(c, m, out).ep); }
  for (let t = 0; t < 40320; t++) { permUnrank(t, 8, c.cp, 0); for (let m = 0; m < 18; m++) cornerMove[t * 18 + m] = getCornerPerm(applyMoveCubie(c, m, out).cp); }
  for (let i = 0; i < 8; i++) c.cp[i] = i;
  for (let t = 0; t < 40320; t++) {
    permUnrank(t, 8, c.ep, 0); for (let i = 8; i < 12; i++) c.ep[i] = i;
    for (let m = 0; m < 18; m++) edgeMove[t * 18 + m] = getEdgePerm(applyMoveCubie(c, m, out).ep);
  }
  for (let t = 0; t < 24; t++) {
    for (let i = 0; i < 8; i++) c.ep[i] = i;
    const tmp = [0,0,0,0]; permUnrank(t, 4, tmp, 8); for (let i = 0; i < 4; i++) c.ep[8 + i] = tmp[i];
    for (let m = 0; m < 18; m++) slicePermMove[t * 18 + m] = getSlicePerm(applyMoveCubie(c, m, out).ep);
  }
  return { twistMove, flipMove, sliceMove, cornerMove, edgeMove, slicePermMove };
}

// ---------------------------------------------------------- pruning tables
function bfsPrune(size, start, neighbors) {
  const dist = new Uint8Array(size).fill(255);
  dist[start] = 0;
  let frontier = [start], d = 0;
  while (frontier.length) {
    d++;
    const next = [];
    for (const s of frontier) neighbors(s, (ns) => { if (dist[ns] === 255) { dist[ns] = d; next.push(ns); } });
    frontier = next;
  }
  return dist;
}
function buildPruneTables(T) {
  const phase2Moves = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16]; // U U2 U' D D2 D' R2 L2 F2 B2
  const pruneTwistSlice = bfsPrune(2187 * 495, SLICE_GOAL, (s, emit) => {
    const tw = (s / 495) | 0, sl = s % 495;
    for (let m = 0; m < 18; m++) emit(T.twistMove[tw * 18 + m] * 495 + T.sliceMove[sl * 18 + m]);
  });
  const pruneFlipSlice = bfsPrune(2048 * 495, SLICE_GOAL, (s, emit) => {
    const fl = (s / 495) | 0, sl = s % 495;
    for (let m = 0; m < 18; m++) emit(T.flipMove[fl * 18 + m] * 495 + T.sliceMove[sl * 18 + m]);
  });
  const pruneCornerSlice = bfsPrune(40320 * 24, 0, (s, emit) => {
    const cp = (s / 24) | 0, sp = s % 24;
    for (const m of phase2Moves) emit(T.cornerMove[cp * 18 + m] * 24 + T.slicePermMove[sp * 18 + m]);
  });
  const pruneEdgeSlice = bfsPrune(40320 * 24, 0, (s, emit) => {
    const ep = (s / 24) | 0, sp = s % 24;
    for (const m of phase2Moves) emit(T.edgeMove[ep * 18 + m] * 24 + T.slicePermMove[sp * 18 + m]);
  });
  return { pruneTwistSlice, pruneFlipSlice, pruneCornerSlice, pruneEdgeSlice, phase2Moves };
}

// ------------------------------------------------------------------ search
const OPP = [3, 4, 5, 0, 1, 2];
function moveAllowed(face, prevFace) {
  if (prevFace < 0) return true;
  if (face === prevFace) return false;
  if (OPP[face] === prevFace && face < prevFace) return false;
  return true;
}

let T = null, P = null;

function phase2Solve(cp0, ep0, sp0, maxDepth, budget) {
  const h = (cp, ep, sp) => Math.max(P.pruneCornerSlice[cp * 24 + sp], P.pruneEdgeSlice[ep * 24 + sp]);
  const startH = h(cp0, ep0, sp0);
  if (startH > maxDepth) return null;
  const path = [];
  const candByDepth = [], candHByDepth = [];
  for (let d = 0; d <= 20; d++) { candByDepth.push(new Int32Array(10)); candHByDepth.push(new Int32Array(10)); }
  function dfs(cp, ep, sp, depthLeft, prevFace) {
    if (cp === 0 && ep === 0 && sp === 0) return true;
    if (depthLeft === 0) return false;
    if (h(cp, ep, sp) > depthLeft) return false;
    if (--budget.nodes < 0) return false;
    const cand = candByDepth[depthLeft], candH = candHByDepth[depthLeft];
    let n = 0;
    for (const m of P.phase2Moves) {
      const face = (m / 3) | 0;
      if (!moveAllowed(face, prevFace)) continue;
      const hh = h(T.cornerMove[cp * 18 + m], T.edgeMove[ep * 18 + m], T.slicePermMove[sp * 18 + m]);
      if (hh > depthLeft - 1) continue;
      let i = n++;
      while (i > 0 && candH[i - 1] > hh) { cand[i] = cand[i - 1]; candH[i] = candH[i - 1]; i--; }
      cand[i] = m; candH[i] = hh;
    }
    for (let i = 0; i < n; i++) {
      const m = cand[i];
      path.push(m);
      if (dfs(T.cornerMove[cp * 18 + m], T.edgeMove[ep * 18 + m], T.slicePermMove[sp * 18 + m], depthLeft - 1, (m / 3) | 0)) return true;
      path.pop();
      if (budget.nodes < 0) return false;
    }
    return false;
  }
  for (let d = startH; d <= maxDepth; d++) {
    path.length = 0;
    if (dfs(cp0, ep0, sp0, d, -1)) return path.slice();
    if (budget.nodes < 0) return null;
  }
  return null;
}

function solveCube(cubie, nodeBudget) {
  if (isSolvedCubie(cubie)) return [];
  let best = null, bestLen = Infinity;
  const scratchA = identityCubie(), scratchB = identityCubie();
  const applyPath = (start, moves) => {
    let cur = start, nxt = scratchA;
    for (const m of moves) {
      applyMoveCubie(cur, m, nxt);
      const done = cur;
      cur = nxt;
      nxt = done === start ? scratchB : done;
    }
    return cur;
  };
  const tryCube = (c, invert, budget) => {
    const tw0 = getTwist(c.co), fl0 = getFlip(c.eo), sl0 = getSlice(c.ep);
    const h1 = (tw, fl, sl) => Math.max(P.pruneTwistSlice[tw * 495 + sl], P.pruneFlipSlice[fl * 495 + sl]);
    const lb = h1(tw0, fl0, sl0);
    const path1 = [];
    const onPhase1 = () => {
      const cur = applyPath(c, path1);
      const cp = getCornerPerm(cur.cp), ep = getEdgePerm(cur.ep), sp = getSlicePerm(cur.ep);
      const maxP2 = bestLen - path1.length - 1;
      if (maxP2 < 0) return;
      // phase-2 lower bound must beat current best
      if (Math.max(P.pruneCornerSlice[cp * 24 + sp], P.pruneEdgeSlice[ep * 24 + sp]) > maxP2) return;
      const sol2 = phase2Solve(cp, ep, sp, maxP2, budget);
      if (sol2) {
        let full = path1.concat(sol2);
        if (invert) full = full.slice().reverse().map((m) => ((m / 3) | 0) * 3 + (m % 3 === 1 ? 1 : 2 - (m % 3)));
        const v = applyPath(cubie, full);
        if (isSolvedCubie(v) && full.length < bestLen) { best = full; bestLen = full.length; }
      }
    };
    const candByDepth = [], candHByDepth = [];
    for (let d = 0; d <= 12; d++) { candByDepth.push(new Int32Array(18)); candHByDepth.push(new Int32Array(18)); }
    function dfs1(tw, fl, sl, depthLeft, prevFace) {
      if (budget.nodes < 0) return;
      if (tw === 0 && fl === 0 && sl === SLICE_GOAL) { onPhase1(); return; }
      if (depthLeft === 0) return;
      const hh0 = h1(tw, fl, sl);
      if (hh0 > depthLeft) return;
      if (path1.length + hh0 >= bestLen) return;
      if (--budget.nodes < 0) return;
      const cand = candByDepth[depthLeft], candH = candHByDepth[depthLeft];
      let n = 0;
      for (let m = 0; m < 18; m++) {
        const face = (m / 3) | 0;
        if (!moveAllowed(face, prevFace)) continue;
        const hh = h1(T.twistMove[tw * 18 + m], T.flipMove[fl * 18 + m], T.sliceMove[sl * 18 + m]);
        if (hh > depthLeft - 1) continue;
        let i = n++;
        while (i > 0 && candH[i - 1] > hh) { cand[i] = cand[i - 1]; candH[i] = candH[i - 1]; i--; }
        cand[i] = m; candH[i] = hh;
      }
      for (let i = 0; i < n; i++) {
        const m = cand[i];
        path1.push(m);
        dfs1(T.twistMove[tw * 18 + m], T.flipMove[fl * 18 + m], T.sliceMove[sl * 18 + m], depthLeft - 1, (m / 3) | 0);
        path1.pop();
        if (budget.nodes < 0) return;
      }
    }
    for (let d = lb; d <= 12 && budget.nodes >= 0; d++) {
      if (d >= bestLen) break;
      path1.length = 0;
      dfs1(tw0, fl0, sl0, d, -1);
    }
  };
  // Quick pass first: guarantee a solution exists before spending the budget
  // on improvement. Phase 1 stops at its first solution, phase 2 likewise.
  {
    const budget = { nodes: 200000 };
    const tw0 = getTwist(cubie.co), fl0 = getFlip(cubie.eo), sl0 = getSlice(cubie.ep);
    const h1 = (tw, fl, sl) => Math.max(P.pruneTwistSlice[tw * 495 + sl], P.pruneFlipSlice[fl * 495 + sl]);
    const path1 = [];
    let found = false;
    const dfsQ = (tw, fl, sl, depthLeft, prevFace) => {
      if (found || budget.nodes < 0) return;
      if (tw === 0 && fl === 0 && sl === SLICE_GOAL) {
        const cur = applyPath(cubie, path1);
        const sol2 = phase2Solve(getCornerPerm(cur.cp), getEdgePerm(cur.ep), getSlicePerm(cur.ep), 20, budget);
        if (sol2) {
          const full = path1.concat(sol2);
          if (isSolvedCubie(applyPath(cubie, full))) { best = full; bestLen = full.length; found = true; }
        }
        return;
      }
      if (depthLeft === 0 || h1(tw, fl, sl) > depthLeft) return;
      if (--budget.nodes < 0) return;
      for (let m = 0; m < 18 && !found; m++) {
        const face = (m / 3) | 0;
        if (!moveAllowed(face, prevFace)) continue;
        path1.push(m);
        dfsQ(T.twistMove[tw * 18 + m], T.flipMove[fl * 18 + m], T.sliceMove[sl * 18 + m], depthLeft - 1, face);
        path1.pop();
      }
    };
    for (let d = h1(tw0, fl0, sl0); d <= 12 && !found && budget.nodes >= 0; d++) { path1.length = 0; dfsQ(tw0, fl0, sl0, d, -1); }
  }
  tryCube(cubie, false, { nodes: Math.floor(nodeBudget * 0.6) });
  if (bestLen > 14) tryCube(invertCubie(cubie), true, { nodes: Math.ceil(nodeBudget * 0.4) });
  return best;
}

const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// --------------------------------------------------------------------- main
function main() {
  const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
  const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
  T = buildMoveTables();
  P = buildPruneTables(T);
  const ids = readdirSync(I).sort();
  const NODE_BUDGET = 1200000;
  for (const id of ids) {
    const text = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
    mkdirSync(join(O, id), { recursive: true });
    let sol = null;
    try {
      const cubie = cubieFromFacelets(text);
      sol = solveCube(cubie, NODE_BUDGET);
    } catch (e) { sol = null; }
    writeFileSync(join(O, id, 'solution.txt'), sol ? sol.map(moveName).join(' ') + '\n' : '\n');
  }
}
main();
