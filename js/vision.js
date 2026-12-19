/* Image processing: pyramids, corner detection, pyramidal Lucas-Kanade tracking,
   and moving-region detection on frames whose camera rotation has been compensated. */
(function (root) {
'use strict';
const V = {};

V.toGray = (rgba, n, out) => { for (let i = 0, j = 0; i < n; i++, j += 4) out[i] = 0.299 * rgba[j] + 0.587 * rgba[j + 1] + 0.114 * rgba[j + 2]; return out; };

/* how much of the straight segment between two image points runs along an image edge (an outline):
   fraction of samples where the brightness gradient is strong and points across the segment.
   Samples allow +-1 px of sideways offset, so slightly curved or aliased outlines still count. */
V.edgeSupport = (g, w, h, x0, y0, x1, y1, th = 8) => {
  const L = Math.hypot(x1 - x0, y1 - y0);
  if (L < 2) return 0;
  const nx = -(y1 - y0) / L, ny = (x1 - x0) / L, N = Math.max(6, Math.min(24, Math.round(L / 2)));
  let good = 0;
  for (let k = 1; k <= N; k++) {
    const u = 0.1 + 0.8 * k / (N + 1);
    let best = 0;
    for (let o = -1; o <= 1; o++) {
      const x = Math.round(x0 + (x1 - x0) * u + nx * o), y = Math.round(y0 + (y1 - y0) * u + ny * o);
      if (x < 1 || y < 1 || x >= w - 1 || y >= h - 1) continue;
      const gx = (g[y * w + x + 1] - g[y * w + x - 1]) / 2, gy = (g[(y + 1) * w + x] - g[(y - 1) * w + x]) / 2;
      const m = Math.hypot(gx, gy);
      if (m > th && Math.abs(gx * nx + gy * ny) / m > 0.75) best = 1;
    }
    good += best;
  }
  return good / N;
};

/* separable [1 2 1]/4 blur */
V.blur = (src, w, h, dst) => {
  const t = new Float32Array(w * h);
  for (let y = 0; y < h; y++) {
    const r = y * w;
    t[r] = src[r]; t[r + w - 1] = src[r + w - 1];
    for (let x = 1; x < w - 1; x++) t[r + x] = (src[r + x - 1] + 2 * src[r + x] + src[r + x + 1]) * 0.25;
  }
  for (let x = 0; x < w; x++) { dst[x] = t[x]; dst[(h - 1) * w + x] = t[(h - 1) * w + x]; }
  for (let y = 1; y < h - 1; y++) for (let x = 0; x < w; x++) { const i = y * w + x; dst[i] = (t[i - w] + 2 * t[i] + t[i + w]) * 0.25; }
  return dst;
};

/* pyramid level: image + central-difference gradients */
function level(img, w, h) {
  const gx = new Float32Array(w * h), gy = new Float32Array(w * h);
  for (let y = 1; y < h - 1; y++) for (let x = 1; x < w - 1; x++) {
    const i = y * w + x;
    gx[i] = (img[i + 1] - img[i - 1]) * 0.5;
    gy[i] = (img[i + w] - img[i - w]) * 0.5;
  }
  return { img, w, h, gx, gy };
}
V.pyramid = (gray, w, h, levels) => {
  const L = [level(V.blur(gray, w, h, new Float32Array(w * h)), w, h)];
  for (let l = 1; l < levels; l++) {
    const p = L[l - 1], nw = p.w >> 1, nh = p.h >> 1, d = new Float32Array(nw * nh);
    for (let y = 0; y < nh; y++) for (let x = 0; x < nw; x++) {
      const i = 2 * y * p.w + 2 * x;
      d[y * nw + x] = (p.img[i] + p.img[i + 1] + p.img[i + p.w] + p.img[i + p.w + 1]) * 0.25;
    }
    L.push(level(V.blur(d, nw, nh, new Float32Array(nw * nh)), nw, nh));
  }
  return L;
};

function bil(a, w, h, x, y) {
  if (x < 0) x = 0; else if (x > w - 1.001) x = w - 1.001;
  if (y < 0) y = 0; else if (y > h - 1.001) y = h - 1.001;
  const x0 = x | 0, y0 = y | 0, fx = x - x0, fy = y - y0, i = y0 * w + x0;
  return (a[i] * (1 - fx) + a[i + 1] * fx) * (1 - fy) + (a[i + w] * (1 - fx) + a[i + w + 1] * fx) * fy;
}
V.sample = bil;

/* track one point from pyramid A to pyramid B; (gx0, gy0) is a predicted position in B (level-0 pixels) */
function lkPoint(A, B, x0, y0, px, py, half, iters, res) {
  const L = A.length, n = (2 * half + 1) ** 2;
  const I = new Float32Array(n), Ix = new Float32Array(n), Iy = new Float32Array(n);
  let dx = (px - x0) / (1 << (L - 1)), dy = (py - y0) / (1 << (L - 1)), minEig = 0, err = 0;
  for (let l = L - 1; l >= 0; l--) {
    const a = A[l], b = B[l], s = 1 / (1 << l), cx = x0 * s, cy = y0 * s;
    let gxx = 0, gxy = 0, gyy = 0, k = 0;
    for (let wy = -half; wy <= half; wy++) for (let wx = -half; wx <= half; wx++, k++) {
      const X = cx + wx, Y = cy + wy;
      I[k] = bil(a.img, a.w, a.h, X, Y); Ix[k] = bil(a.gx, a.w, a.h, X, Y); Iy[k] = bil(a.gy, a.w, a.h, X, Y);
      gxx += Ix[k] * Ix[k]; gxy += Ix[k] * Iy[k]; gyy += Iy[k] * Iy[k];
    }
    const det = gxx * gyy - gxy * gxy;
    minEig = ((gxx + gyy) - Math.sqrt((gxx - gyy) ** 2 + 4 * gxy * gxy)) / (2 * n);
    if (det < 1e-6) return false;
    for (let it = 0; it < iters; it++) {
      let bx = 0, by = 0; k = 0; err = 0;
      for (let wy = -half; wy <= half; wy++) for (let wx = -half; wx <= half; wx++, k++) {
        const e = I[k] - bil(b.img, b.w, b.h, cx + dx + wx, cy + dy + wy);
        bx += e * Ix[k]; by += e * Iy[k]; err += Math.abs(e);
      }
      const ux = (gyy * bx - gxy * by) / det, uy = (gxx * by - gxy * bx) / det;
      dx += ux; dy += uy;
      if (ux * ux + uy * uy < 1e-4) break;
    }
    if (l > 0) { dx *= 2; dy *= 2; }
  }
  res.x = x0 + dx; res.y = y0 + dy; res.minEig = minEig; res.err = err / n;
  return true;
}

/* pts: Float32Array [x0,y0,...] in A; pred: predicted positions in B (or null). Returns Float32Array [x,y,...] and status. */
V.track = (A, B, pts, pred, o = {}) => {
  const half = o.half || 4, iters = o.iters || 12, fbMax = o.fbMax || 0.6, w = A[0].w, h = A[0].h;
  const n = pts.length >> 1, out = new Float32Array(2 * n), ok = new Uint8Array(n), r = {}, rb = {};
  for (let i = 0; i < n; i++) {
    const x = pts[2 * i], y = pts[2 * i + 1];
    const px = pred ? pred[2 * i] : x, py = pred ? pred[2 * i + 1] : y;
    if (!lkPoint(A, B, x, y, px, py, half, iters, r)) continue;
    if (r.x < 2 || r.y < 2 || r.x > w - 3 || r.y > h - 3 || r.minEig < (o.minEig || 0.6) || r.err > (o.maxErr || 18)) continue;
    // forward-backward consistency
    if (!lkPoint(B, A, r.x, r.y, x, y, half, iters, rb)) continue;
    if (Math.hypot(rb.x - x, rb.y - y) > fbMax) continue;
    out[2 * i] = r.x; out[2 * i + 1] = r.y; ok[i] = 1;
  }
  return { pts: out, ok };
};

/* Shi-Tomasi corners, one per grid cell, away from existing points */
V.corners = (lv, existing, o = {}) => {
  const { w, h, gx, gy } = lv, cell = o.cell || 20, thr = o.thr || 6, minD = o.minDist || 9, border = 8;
  const occ = new Uint8Array(Math.ceil(w / cell) * Math.ceil(h / cell)), cw = Math.ceil(w / cell);
  const near = [];
  for (let i = 0; i < existing.length; i += 2) {
    const ex = existing[i], ey = existing[i + 1];
    occ[((ey / cell) | 0) * cw + ((ex / cell) | 0)] = 1;
    near.push(ex, ey);
  }
  const best = new Float32Array(occ.length).fill(thr), bx = new Int32Array(occ.length).fill(-1), by = new Int32Array(occ.length);
  for (let y = border; y < h - border; y++) for (let x = border; x < w - border; x++) {
    const c = ((y / cell) | 0) * cw + ((x / cell) | 0);
    if (occ[c]) continue;
    let a = 0, b = 0, d = 0;
    for (let oy = -1; oy <= 1; oy++) for (let ox = -1; ox <= 1; ox++) {
      const i = (y + oy) * w + x + ox, X = gx[i], Y = gy[i];
      a += X * X; b += X * Y; d += Y * Y;
    }
    const e = ((a + d) - Math.sqrt((a - d) ** 2 + 4 * b * b)) / 18;
    if (e > best[c]) { best[c] = e; bx[c] = x; by[c] = y; }
  }
  const out = [];
  for (let c = 0; c < occ.length; c++) {
    if (bx[c] < 0) continue;
    let clash = false;
    for (let i = 0; i < near.length && !clash; i += 2) if (Math.abs(near[i] - bx[c]) < minD && Math.abs(near[i + 1] - by[c]) < minD) clash = true;
    if (!clash) out.push({ x: bx[c], y: by[c], score: best[c] });
  }
  out.sort((p, q) => q.score - p.score);
  return out.slice(0, o.max || 400);
};

/* Moving regions: compare the current image with the previous one warped by the camera's rotation only.
   map(x, y) returns the matching pixel position in the previous image, or null.
   A half-pixel tolerance absorbs sub-pixel misalignment at edges without hiding textured moving objects. */
const OFF = [0, 0, 0.5, 0, -0.5, 0, 0, 0.5, 0, -0.5, 0.5, 0.5, -0.5, -0.5, 0.5, -0.5, -0.5, 0.5];
V.motionMask = (cur, prev, w, h, map, o = {}) => {
  const N = w * h, TH = o.th || 22, M = 4, mask = new Uint8Array(N);
  let changed = 0, valid = 0;
  for (let y = M; y < h - M; y++) for (let x = M; x < w - M; x++) {
    const p = map(x, y);
    if (!p || p[0] < 2 || p[1] < 2 || p[0] > w - 3 || p[1] > h - 3) continue;
    valid++;
    const g = cur[y * w + x];
    let d = 255;
    for (let k = 0; k < OFF.length && d > TH; k += 2) {
      const e = Math.abs(g - bil(prev, w, h, p[0] + OFF[k], p[1] + OFF[k + 1]));
      if (e < d) d = e;
    }
    if (d > TH) { mask[y * w + x] = 1; changed++; }
  }
  return { mask, changed, valid };
};

/* opening (drop thin lines and specks), then connected regions as boxes in pixel units */
V.regions = (mask, w, h, o = {}) => {
  const N = w * h, er = new Uint8Array(N), mm = new Uint8Array(N);
  for (let y = 1; y < h - 1; y++) for (let x = 1; x < w - 1; x++) {
    const i = y * w + x;
    if (!mask[i]) continue;
    const c = mask[i - 1] + mask[i + 1] + mask[i - w] + mask[i + w] + mask[i - w - 1] + mask[i - w + 1] + mask[i + w - 1] + mask[i + w + 1];
    if (c >= 5) er[i] = 1;
  }
  for (let y = 2; y < h - 2; y++) for (let x = 2; x < w - 2; x++) {
    const i = y * w + x;
    if (er[i] || er[i - 1] || er[i + 1] || er[i - w] || er[i + w] || er[i - w - 1] || er[i - w + 1] || er[i + w - 1] || er[i + w + 1]) mm[i] = 1;
  }
  const seen = new Uint8Array(N), out = [], st = [];
  for (let s = 0; s < N; s++) {
    if (!mm[s] || seen[s]) continue;
    let n = 0, x0 = w, y0 = h, x1 = 0, y1 = 0;
    st.push(s); seen[s] = 1;
    while (st.length) {
      const i = st.pop(), x = i % w, y = (i / w) | 0;
      n++; if (x < x0) x0 = x; if (x > x1) x1 = x; if (y < y0) y0 = y; if (y > y1) y1 = y;
      if (x > 0 && mm[i - 1] && !seen[i - 1]) { seen[i - 1] = 1; st.push(i - 1); }
      if (x < w - 1 && mm[i + 1] && !seen[i + 1]) { seen[i + 1] = 1; st.push(i + 1); }
      if (y > 0 && mm[i - w] && !seen[i - w]) { seen[i - w] = 1; st.push(i - w); }
      if (y < h - 1 && mm[i + w] && !seen[i + w]) { seen[i + w] = 1; st.push(i + w); }
    }
    if (n >= (o.minArea || 20)) out.push({ x0, y0, x1, y1, n });
  }
  for (let merged = true; merged;) { // join fragments of one object
    merged = false;
    for (let a = 0; a < out.length && !merged; a++) for (let b = a + 1; b < out.length; b++) {
      const A = out[a], B = out[b], g = o.gap || 6;
      const touch = A.x0 - g <= B.x1 && B.x0 - g <= A.x1 && A.y0 - g <= B.y1 && B.y0 - g <= A.y1;
      // leading and trailing edges of one moving object: side by side, vertically aligned
      const ov = Math.min(A.y1, B.y1) - Math.max(A.y0, B.y0), hMin = Math.min(A.y1 - A.y0, B.y1 - B.y0);
      const gapX = Math.max(A.x0, B.x0) - Math.min(A.x1, B.x1), wMax = Math.max(A.x1 - A.x0, B.x1 - B.x0);
      if (touch || (ov > 0.6 * hMin && gapX < 1.5 * wMax)) {
        A.x0 = Math.min(A.x0, B.x0); A.y0 = Math.min(A.y0, B.y0); A.x1 = Math.max(A.x1, B.x1); A.y1 = Math.max(A.y1, B.y1); A.n += B.n;
        out.splice(b, 1); merged = true; break;
      }
    }
  }
  return { boxes: out.filter(b => b.n >= (o.minKeep || 30) && (b.x1 - b.x0 + 1) * (b.y1 - b.y0 + 1) < N * 0.5), mask: mm };
};

root.SCM = root.SCM || {};
root.SCM.V = V;

/* ---------- tests (run by test/unit.test.js) ---------- */
(root.SCM.tests = root.SCM.tests || []).push(({ ok, rnd }) => {
  const w = 160, h = 120;
  const tex = (x, y) => 128 + 60 * Math.sin(x * 0.31 + Math.sin(y * 0.07) * 3) * Math.cos(y * 0.23) + 40 * Math.sin((x + y) * 0.11);
  const mk = (sx, sy) => { const g = new Float32Array(w * h); for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) g[y * w + x] = tex(x - sx, y - sy); return g; };
  const A = V.pyramid(mk(0, 0), w, h, 3), B = V.pyramid(mk(7.3, -4.6), w, h, 3);
  const cs = V.corners(A[0], [], { cell: 16 });
  ok(cs.length > 30, 'corners found on textured image', cs.length);
  const pts = new Float32Array(cs.length * 2);
  cs.forEach((c, i) => { pts[2 * i] = c.x; pts[2 * i + 1] = c.y; });
  const r = V.track(A, B, pts, null);
  let good = 0, tot = 0, errSum = 0;
  for (let i = 0; i < cs.length; i++) {
    if (pts[2 * i] < 20 || pts[2 * i] > w - 20 || pts[2 * i + 1] < 20 || pts[2 * i + 1] > h - 20) continue;
    tot++;
    if (!r.ok[i]) continue;
    const e = Math.hypot(r.pts[2 * i] - pts[2 * i] - 7.3, r.pts[2 * i + 1] - pts[2 * i + 1] + 4.6);
    errSum += e; if (e < 0.25) good++;
  }
  ok(good / tot > 0.85, 'KLT tracks a 8.6 px shift to 0.25 px', `${good}/${tot} mean ${(errSum / Math.max(1, good)).toFixed(3)}`);
  // moving square on a static background: motion mask finds it, static texture is ignored
  const c0 = mk(0, 0), c1 = mk(0, 0);
  const obj = (x, y) => 30 + 25 * Math.sin(x * 0.9) * Math.cos(y * 0.7); // textured object
  for (let y = 50; y < 80; y++) for (let x = 40; x < 70; x++) { c0[y * w + x] = obj(x - 40, y); c1[y * w + x + 12] = obj(x - 40, y); }
  const m = V.motionMask(c1, c0, w, h, (x, y) => [x, y]);
  const reg = V.regions(m.mask, w, h);
  ok(reg.boxes.length === 1 && Math.abs(reg.boxes[0].x0 - 40) < 6 && Math.abs(reg.boxes[0].x1 - 81) < 6, 'motion region found around moving square', JSON.stringify(reg.boxes));
  // whole image shifted by a sub-pixel amount with correct compensation: nothing moves
  const s0 = mk(0, 0), s1 = mk(0.6, 0.3);
  const m2 = V.motionMask(s1, s0, w, h, (x, y) => [x - 0.6, y - 0.3]);
  ok(V.regions(m2.mask, w, h).boxes.length === 0, 'compensated camera motion gives no false moving region', m2.changed);
  { // edge support: along a rectangle's side yes, across its flat inside no
    const w = 60, h = 40, g = new Float32Array(w * h);
    for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) g[y * w + x] = x >= 10 && x < 50 && y >= 8 && y < 32 ? 160 : 60;
    ok(V.edgeSupport(g, w, h, 10, 8, 49, 8) > 0.9, 'segment along an outline is supported', V.edgeSupport(g, w, h, 10, 8, 49, 8).toFixed(2));
    ok(V.edgeSupport(g, w, h, 10, 8, 49, 31) < 0.2, 'segment across a flat area is not', V.edgeSupport(g, w, h, 10, 8, 49, 31).toFixed(2));
  }
});
})(typeof window !== 'undefined' ? window : globalThis);
