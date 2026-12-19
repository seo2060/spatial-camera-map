/* Object shape from a detection box: separates the object from its background so the 3D
   representation keeps the object's own outline and look (cut-out texture, silhouette, relief). */
(function (root) {
'use strict';
const S = {};

function kmeans(samples, k, iters) {
  const n = samples.length / 3, C = [];
  for (let j = 0; j < k; j++) { const i = Math.floor((j + 0.5) * n / k) * 3; C.push([samples[i], samples[i + 1], samples[i + 2]]); }
  const asg = new Int32Array(n);
  for (let it = 0; it < iters; it++) {
    for (let i = 0; i < n; i++) {
      let bd = Infinity, bj = 0;
      for (let j = 0; j < k; j++) { const d = (samples[3 * i] - C[j][0]) ** 2 + (samples[3 * i + 1] - C[j][1]) ** 2 + (samples[3 * i + 2] - C[j][2]) ** 2; if (d < bd) { bd = d; bj = j; } }
      asg[i] = bj;
    }
    const sum = C.map(() => [0, 0, 0, 0]);
    for (let i = 0; i < n; i++) { const s = sum[asg[i]]; s[0] += samples[3 * i]; s[1] += samples[3 * i + 1]; s[2] += samples[3 * i + 2]; s[3]++; }
    for (let j = 0; j < k; j++) if (sum[j][3]) C[j] = [sum[j][0] / sum[j][3], sum[j][1] / sum[j][3], sum[j][2] / sum[j][3]];
  }
  return C;
}

function otsu(vals, max) {
  const B = 64, hist = new Float64Array(B);
  for (const v of vals) hist[Math.min(B - 1, Math.floor(v / max * B))]++;
  let total = vals.length, sum = 0;
  for (let i = 0; i < B; i++) sum += i * hist[i];
  let sB = 0, wB = 0, best = 0, thr = B / 2;
  for (let i = 0; i < B; i++) {
    wB += hist[i]; if (!wB) continue;
    const wF = total - wB; if (!wF) break;
    sB += i * hist[i];
    const mB = sB / wB, mF = (sum - sB) / wF, v = wB * wF * (mB - mF) ** 2;
    if (v > best) { best = v; thr = i + 0.5; }
  }
  return thr / B * max;
}

/* chamfer distance (3-4) from background, in pixels */
S.distance = (m, w, h) => {
  const D = new Float32Array(w * h), BIG = 1e6;
  for (let i = 0; i < w * h; i++) D[i] = m[i] ? BIG : 0;
  for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) {
    const i = y * w + x; if (!D[i]) continue;
    let d = D[i];
    d = Math.min(d, x > 0 ? D[i - 1] + 3 : 3, y > 0 ? D[i - w] + 3 : 3, x > 0 && y > 0 ? D[i - w - 1] + 4 : 4, x < w - 1 && y > 0 ? D[i - w + 1] + 4 : 4);
    D[i] = d;
  }
  for (let y = h - 1; y >= 0; y--) for (let x = w - 1; x >= 0; x--) {
    const i = y * w + x; if (!D[i]) continue;
    D[i] = Math.min(D[i], x < w - 1 ? D[i + 1] + 3 : 3, y < h - 1 ? D[i + w] + 3 : 3, x < w - 1 && y < h - 1 ? D[i + w + 1] + 4 : 4, x > 0 && y < h - 1 ? D[i + w - 1] + 4 : 4);
  }
  for (let i = 0; i < w * h; i++) D[i] /= 3;
  return D;
};

function ellipse(w, h) {
  const m = new Uint8Array(w * h);
  for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) if (((x + 0.5) / w - 0.5) ** 2 + ((y + 0.5) / h - 0.5) ** 2 < 0.24) m[y * w + x] = 1;
  return m;
}

/* rgba: crop of the detection box (w x h). edge: which sides of the box touch the camera frame
   (those sides are cut by the frame, so they are not background). */
S.segment = (rgba, w, h, edge = {}) => {
  const N = w * h, R = 2, samples = [];
  const take = (x, y) => { const i = 4 * (y * w + x); samples.push(rgba[i], rgba[i + 1], rgba[i + 2]); };
  for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) {
    const onL = x < R && !edge.l, onR = x >= w - R && !edge.r, onT = y < R && !edge.t, onB = y >= h - R && !edge.b;
    if (onL || onR || onT || onB) take(x, y);
  }
  let m, ok = true;
  if (samples.length < 30) { m = ellipse(w, h); ok = false; }
  else {
    const C = kmeans(samples, 4, 6), d = new Float32Array(N);
    let max = 1;
    for (let i = 0; i < N; i++) {
      let bd = Infinity;
      for (const c of C) { const e = (rgba[4 * i] - c[0]) ** 2 + (rgba[4 * i + 1] - c[1]) ** 2 + (rgba[4 * i + 2] - c[2]) ** 2; if (e < bd) bd = e; }
      const x = i % w, y = (i / w) | 0;
      const prior = 0.75 + 0.25 * Math.exp(-(((x + 0.5) / w - 0.5) ** 2 + ((y + 0.5) / h - 0.5) ** 2) / 0.08);
      d[i] = Math.sqrt(bd) * prior; if (d[i] > max) max = d[i];
    }
    const thr = Math.max(otsu(d, max), 18);
    m = new Uint8Array(N);
    for (let i = 0; i < N; i++) m[i] = d[i] > thr ? 1 : 0;
    // close small gaps, then keep the region nearest the centre and fill its holes
    const c = new Uint8Array(N);
    for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) {
      let s = 0;
      for (let oy = -1; oy <= 1; oy++) for (let ox = -1; ox <= 1; ox++) { const X = x + ox, Y = y + oy; if (X >= 0 && Y >= 0 && X < w && Y < h) s += m[Y * w + X]; }
      c[y * w + x] = s >= 4 ? 1 : 0;
    }
    const lab = new Int32Array(N).fill(-1), comps = [];
    for (let s = 0; s < N; s++) {
      if (!c[s] || lab[s] >= 0) continue;
      const st = [s], id = comps.length; lab[s] = id;
      let n = 0, score = 0;
      while (st.length) {
        const i = st.pop(), x = i % w, y = (i / w) | 0;
        n++; score += 1 - Math.min(1, Math.hypot((x + 0.5) / w - 0.5, (y + 0.5) / h - 0.5) * 1.6);
        for (const j of [x > 0 ? i - 1 : -1, x < w - 1 ? i + 1 : -1, y > 0 ? i - w : -1, y < h - 1 ? i + w : -1]) if (j >= 0 && c[j] && lab[j] < 0) { lab[j] = id; st.push(j); }
      }
      comps.push({ n, score });
    }
    let best = -1;
    comps.forEach((k, i) => { if (best < 0 || k.score > comps[best].score) best = i; });
    m = new Uint8Array(N);
    if (best >= 0) for (let i = 0; i < N; i++) if (lab[i] === best) m[i] = 1;
    // holes: background not reachable from the open border
    const bg = new Uint8Array(N), st = [];
    const seed = i => { if (!m[i] && !bg[i]) { bg[i] = 1; st.push(i); } };
    for (let x = 0; x < w; x++) { if (!edge.t) seed(x); if (!edge.b) seed((h - 1) * w + x); }
    for (let y = 0; y < h; y++) { if (!edge.l) seed(y * w); if (!edge.r) seed(y * w + w - 1); }
    while (st.length) {
      const i = st.pop(), x = i % w, y = (i / w) | 0;
      if (x > 0) seed(i - 1); if (x < w - 1) seed(i + 1); if (y > 0) seed(i - w); if (y < h - 1) seed(i + w);
    }
    // fill a hole only when its colour is not clearly background (noise), keep real openings (handles)
    const hl = new Int32Array(N).fill(-1), holes = [];
    for (let s0 = 0; s0 < N; s0++) {
      if (m[s0] || bg[s0] || hl[s0] >= 0) continue;
      const q = [s0], id = holes.length, px = []; hl[s0] = id;
      let sd = 0;
      while (q.length) {
        const i = q.pop(), x = i % w, y = (i / w) | 0;
        px.push(i); sd += d[i];
        for (const j of [x > 0 ? i - 1 : -1, x < w - 1 ? i + 1 : -1, y > 0 ? i - w : -1, y < h - 1 ? i + w : -1]) if (j >= 0 && !m[j] && !bg[j] && hl[j] < 0) { hl[j] = id; q.push(j); }
      }
      holes.push({ px, mean: sd / px.length });
    }
    for (const hole of holes) if (hole.mean > 0.45 * thr || hole.px.length < 6) for (const i of hole.px) m[i] = 1;
    let fg = 0;
    for (let i = 0; i < N; i++) fg += m[i];
    if (fg < 0.12 * N || fg > 0.97 * N) { m = ellipse(w, h); ok = false; }
  }
  // soft edge alpha
  const alpha = new Float32Array(N);
  for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) {
    let s = 0, n = 0;
    for (let oy = -1; oy <= 1; oy++) for (let ox = -1; ox <= 1; ox++) { const X = x + ox, Y = y + oy; if (X >= 0 && Y >= 0 && X < w && Y < h) { s += m[Y * w + X]; n++; } }
    alpha[y * w + x] = s / n;
  }
  // relief: thicker in the middle of the silhouette, thin at its outline
  const D = S.distance(m, w, h);
  let dmax = 1;
  for (let i = 0; i < N; i++) if (D[i] > dmax) dmax = D[i];
  const relief = new Float32Array(N);
  for (let i = 0; i < N; i++) relief[i] = Math.sqrt(D[i] / dmax);
  // outline: radial samples from the centroid (0..1 box coordinates)
  let cx = 0, cy = 0, n = 0;
  for (let i = 0; i < N; i++) if (m[i]) { cx += i % w; cy += (i / w) | 0; n++; }
  cx = n ? cx / n : w / 2; cy = n ? cy / n : h / 2;
  const contour = [];
  for (let k = 0; k < 72; k++) {
    const a = k / 72 * Math.PI * 2, dx = Math.cos(a), dy = Math.sin(a);
    let last = 0;
    for (let r = 0; r < w + h; r += 0.5) {
      const x = Math.round(cx + dx * r), y = Math.round(cy + dy * r);
      if (x < 0 || y < 0 || x >= w || y >= h) break;
      if (m[y * w + x]) last = r;
    }
    contour.push([(cx + dx * (last + 0.5)) / w, (cy + dy * (last + 0.5)) / h]);
  }
  return { mask: m, alpha, relief, contour, ok };
};

/* outline polygon of the silhouette: the boundary is traced pixel by pixel (Moore neighbourhood) and
   simplified (Douglas-Peucker) to the corner points where the outline changes direction.
   Returns vertices in 0..1 box coordinates, in order around the outline. */
const DIRS = [[1, 0], [1, 1], [0, 1], [-1, 1], [-1, 0], [-1, -1], [0, -1], [1, -1]];
S.trace = (m, w, h) => {
  const at = (x, y) => x >= 0 && y >= 0 && x < w && y < h && m[y * w + x];
  let s = -1;
  for (let i = 0; i < w * h; i++) if (m[i]) { s = i; break; }
  if (s < 0) return [];
  const sx = s % w, sy = (s / w) | 0, pts = [[sx, sy]];
  let x = sx, y = sy, dir = 6; // came from above (raster order)
  for (let step = 0; step < 4 * w * h; step++) {
    let found = false;
    for (let k = 0; k < 8; k++) {
      const d = (dir + 6 + k) % 8, nx = x + DIRS[d][0], ny = y + DIRS[d][1];
      if (at(nx, ny)) { x = nx; y = ny; dir = d; found = true; break; }
    }
    if (!found || (x === sx && y === sy)) break;
    pts.push([x, y]);
  }
  return pts;
};
function dp(pts, a, b, eps, keep) {
  const [ax, ay] = pts[a], [bx, by] = pts[b], L = Math.hypot(bx - ax, by - ay) || 1;
  let best = -1, bd = 0;
  for (let i = a + 1; i < b; i++) {
    const d = Math.abs((bx - ax) * (ay - pts[i][1]) - (ax - pts[i][0]) * (by - ay)) / L;
    if (d > bd) { bd = d; best = i; }
  }
  if (bd > eps) { dp(pts, a, best, eps, keep); keep.push(best); dp(pts, best, b, eps, keep); }
}
S.outline = (m, w, h, maxV = 20) => {
  const pts = S.trace(m, w, h);
  if (pts.length < 8) return [];
  // split the closed outline at its two most distant points, then simplify both halves
  let far = 0, fd = 0;
  for (let i = 1; i < pts.length; i++) { const d = (pts[i][0] - pts[0][0]) ** 2 + (pts[i][1] - pts[0][1]) ** 2; if (d > fd) { fd = d; far = i; } }
  const ring = pts.concat([pts[0]]);
  let eps = Math.max(1, 0.025 * Math.hypot(w, h)), idx = [];
  for (let it = 0; it < 8; it++) {
    const keep = [0];
    dp(ring, 0, far, eps, keep); keep.push(far); dp(ring, far, ring.length - 1, eps, keep);
    idx = keep;
    if (idx.length <= maxV) break;
    eps *= 1.4;
  }
  return idx.map(i => [(ring[i][0] + 0.5) / w, (ring[i][1] + 0.5) / h]);
};

root.SCM = root.SCM || {};
root.SCM.Seg = S;

(root.SCM.tests = root.SCM.tests || []).push(({ ok }) => {
  // a dark suitcase-like shape with a handle on a wooden background
  const w = 64, h = 64, rgba = new Uint8ClampedArray(w * h * 4);
  const inside = (x, y) => (x >= 12 && x < 52 && y >= 22 && y < 58) || (x >= 26 && x < 38 && y >= 12 && y < 22 && !(x >= 29 && x < 35 && y >= 15));
  for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) {
    const i = 4 * (y * w + x), wood = 150 + 20 * Math.sin(y * 0.8 + x * 0.05);
    if (inside(x, y)) { rgba[i] = 30; rgba[i + 1] = 32; rgba[i + 2] = 36; } else { rgba[i] = wood + 40; rgba[i + 1] = wood; rgba[i + 2] = wood - 50; }
    rgba[i + 3] = 255;
  }
  const r = S.segment(rgba, w, h);
  let tp = 0, fp = 0, fn = 0;
  for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) { const g = inside(x, y), p = r.mask[y * w + x]; if (g && p) tp++; else if (p) fp++; else if (g) fn++; }
  const iou = tp / (tp + fp + fn);
  ok(r.ok && iou > 0.9, 'segment keeps the object outline (IoU > 0.9)', iou.toFixed(3));
  ok(!r.mask[17 * w + 32], 'segment keeps the hole of the handle open');
  // object cut by the frame on its left side
  const r2 = S.segment(rgba.slice(), w, h, { l: true });
  ok(r2.ok, 'segment works when a side touches the frame');
  // outline vertices: few corner points that still enclose the silhouette
  const poly = S.outline(r.mask, w, h);
  const inPoly = (px, py) => { let c = false; for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) { const [xi, yi] = poly[i], [xj, yj] = poly[j]; if ((yi > py) !== (yj > py) && px < (xj - xi) * (py - yi) / (yj - yi) + xi) c = !c; } return c; };
  let a = 0, b = 0, c2 = 0;
  for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) { const g = r.mask[y * w + x], p = inPoly((x + 0.5) / w, (y + 0.5) / h); if (g && p) a++; else if (p) b++; else if (g) c2++; }
  ok(poly.length >= 4 && poly.length <= 20, 'outline is reduced to its corner points', poly.length + ' vertices');
  ok(a / (a + b + c2) > 0.85, 'outline polygon covers the silhouette (IoU > 0.85)', (a / (a + b + c2)).toFixed(3));
  // a plain rectangle has exactly its four corners
  const sq = new Uint8Array(w * h); for (let y = 10; y < 50; y++) for (let x = 8; x < 40; x++) sq[y * w + x] = 1;
  ok(S.outline(sq, w, h).length === 4, 'rectangle outline has 4 vertices', S.outline(sq, w, h).length);
});
})(typeof window !== 'undefined' ? window : globalThis);
