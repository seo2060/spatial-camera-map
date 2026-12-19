/* Geometry for monocular visual-inertial odometry.
   Conventions (same as three.js cameras):
   - Camera frame: x right, y up, the camera looks along -z.
   - A pose is { q, C }: q rotates camera-frame vectors into the world frame, C is the camera centre in the world.
   - World: y up, the floor is the plane y = 0.
   - Normalised image coordinates (a, b) = (x / -z, y / -z): a grows to the right, b grows upward.
   Quaternions are arrays [x, y, z, w]. Plain arrays keep this file testable outside the browser. */
(function (root) {
'use strict';
const G = {};

/* ---------- vectors ---------- */
G.sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
G.add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
G.scale = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
G.dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
G.cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
G.norm = a => Math.hypot(a[0], a[1], a[2]);
G.unit = a => { const n = G.norm(a) || 1; return [a[0] / n, a[1] / n, a[2] / n]; };
G.dist = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);

/* ---------- quaternions ---------- */
G.qId = () => [0, 0, 0, 1];
G.qMul = (a, b) => [
  a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
  a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
  a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
  a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2]];
G.qConj = q => [-q[0], -q[1], -q[2], q[3]];
G.qNorm = q => { const n = Math.hypot(q[0], q[1], q[2], q[3]) || 1; return [q[0] / n, q[1] / n, q[2] / n, q[3] / n]; };
G.qAxisAngle = (axis, ang) => { const u = G.unit(axis), s = Math.sin(ang / 2); return [u[0] * s, u[1] * s, u[2] * s, Math.cos(ang / 2)]; };
G.qExp = w => { const t = G.norm(w); if (t < 1e-12) return [w[0] / 2, w[1] / 2, w[2] / 2, 1]; return G.qAxisAngle(w, t); };
G.qLog = q => { // rotation vector
  let [x, y, z, w] = G.qNorm(q);
  if (w < 0) { x = -x; y = -y; z = -z; w = -w; }
  const s = Math.hypot(x, y, z);
  if (s < 1e-12) return [2 * x, 2 * y, 2 * z];
  const a = 2 * Math.atan2(s, w);
  return [x / s * a, y / s * a, z / s * a];
};
G.qAngle = (a, b) => G.norm(G.qLog(G.qMul(a, G.qConj(b)))); // radians between two rotations
G.qRot = (q, v) => { // q * v * q^-1
  const [x, y, z, w] = q;
  const ix = w * v[0] + y * v[2] - z * v[1], iy = w * v[1] + z * v[0] - x * v[2], iz = w * v[2] + x * v[1] - y * v[0], iw = -x * v[0] - y * v[1] - z * v[2];
  return [ix * w + iw * -x + iy * -z - iz * -y, iy * w + iw * -y + iz * -x - ix * -z, iz * w + iw * -z + ix * -y - iy * -x];
};
G.qMat = q => { // row-major 3x3, world-from-camera
  const [x, y, z, w] = q;
  return [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
    2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
    2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)];
};
G.qSlerp = (a, b, t) => {
  let d = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
  let bb = b;
  if (d < 0) { d = -d; bb = [-b[0], -b[1], -b[2], -b[3]]; }
  if (d > 0.9995) return G.qNorm([a[0] + (bb[0] - a[0]) * t, a[1] + (bb[1] - a[1]) * t, a[2] + (bb[2] - a[2]) * t, a[3] + (bb[3] - a[3]) * t]);
  const th = Math.acos(d), s = Math.sin(th), k0 = Math.sin((1 - t) * th) / s, k1 = Math.sin(t * th) / s;
  return [a[0] * k0 + bb[0] * k1, a[1] * k0 + bb[1] * k1, a[2] * k0 + bb[2] * k1, a[3] * k0 + bb[3] * k1];
};
/* yaw-pitch-roll (three.js 'YXZ' Euler order) */
G.qYXZ = (pitch, yaw, roll) => G.qMul(G.qMul(G.qAxisAngle([0, 1, 0], yaw), G.qAxisAngle([1, 0, 0], pitch)), G.qAxisAngle([0, 0, 1], roll));

/* ---------- camera ---------- */
/* intrinsics for an image w x h whose long side spans fovLong radians */
G.intrinsics = (w, h, fovLong) => { const f = (Math.max(w, h) / 2) / Math.tan(fovLong / 2); return { w, h, f, cx: w / 2, cy: h / 2 }; };
G.pixToAB = (K, u, v) => [(u - K.cx) / K.f, -(v - K.cy) / K.f];
G.abToPix = (K, a, b) => [K.cx + a * K.f, K.cy - b * K.f];
G.abToCam = (a, b) => G.unit([a, b, -1]);
G.camToAB = p => (p[2] > -1e-6 ? null : [p[0] / -p[2], p[1] / -p[2]]);
/* world bearing of a pixel */
G.rayWorld = (K, q, u, v) => { const ab = G.pixToAB(K, u, v); return G.qRot(q, G.abToCam(ab[0], ab[1])); };
/* project a world point; null if behind the camera */
G.project = (K, pose, X) => {
  const p = G.qRot(G.qConj(pose.q), G.sub(X, pose.C));
  const ab = G.camToAB(p);
  return ab ? G.abToPix(K, ab[0], ab[1]).concat([-p[2]]) : null; // [u, v, depth]
};
/* where a world ray meets the floor plane y = floorY; returns distance along ray or -1 */
G.hitFloor = (C, d, floorY) => (d[1] < -1e-6 ? (floorY - C[1]) / d[1] : -1);

/* ---------- small dense linear algebra ---------- */
G.solveSym = (A, b, n) => { // Gaussian elimination with partial pivoting; A is n*n row-major (copied)
  const M = A.slice(), x = b.slice();
  for (let c = 0; c < n; c++) {
    let p = c;
    for (let r = c + 1; r < n; r++) if (Math.abs(M[r * n + c]) > Math.abs(M[p * n + c])) p = r;
    if (Math.abs(M[p * n + c]) < 1e-14) return null;
    if (p !== c) { for (let k = 0; k < n; k++) { const t = M[c * n + k]; M[c * n + k] = M[p * n + k]; M[p * n + k] = t; } const t = x[c]; x[c] = x[p]; x[p] = t; }
    for (let r = c + 1; r < n; r++) {
      const f = M[r * n + c] / M[c * n + c];
      if (!f) continue;
      for (let k = c; k < n; k++) M[r * n + k] -= f * M[c * n + k];
      x[r] -= f * x[c];
    }
  }
  for (let r = n - 1; r >= 0; r--) { let s = x[r]; for (let k = r + 1; k < n; k++) s -= M[r * n + k] * x[k]; x[r] = s / M[r * n + r]; }
  return x;
};
G.inverse = (A, n) => {
  const inv = new Array(n * n);
  for (let c = 0; c < n; c++) {
    const e = new Array(n).fill(0); e[c] = 1;
    const col = G.solveSym(A, e, n);
    if (!col) return null;
    for (let r = 0; r < n; r++) inv[r * n + c] = col[r];
  }
  return inv;
};
/* Jacobi eigen-decomposition of a symmetric n*n matrix: returns { values, vectors(columns) } */
G.eigSym = (A, n) => {
  const a = A.slice(), v = new Array(n * n).fill(0);
  for (let i = 0; i < n; i++) v[i * n + i] = 1;
  for (let sweep = 0; sweep < 60; sweep++) {
    let off = 0;
    for (let p = 0; p < n; p++) for (let q = p + 1; q < n; q++) off += a[p * n + q] ** 2;
    if (off < 1e-22) break;
    for (let p = 0; p < n; p++) for (let q = p + 1; q < n; q++) {
      const apq = a[p * n + q];
      if (Math.abs(apq) < 1e-300) continue;
      const th = (a[q * n + q] - a[p * n + p]) / (2 * apq);
      const t = Math.sign(th || 1) / (Math.abs(th) + Math.sqrt(th * th + 1)), c = 1 / Math.sqrt(t * t + 1), s = t * c;
      for (let k = 0; k < n; k++) {
        const akp = a[k * n + p], akq = a[k * n + q];
        a[k * n + p] = c * akp - s * akq; a[k * n + q] = s * akp + c * akq;
      }
      for (let k = 0; k < n; k++) {
        const apk = a[p * n + k], aqk = a[q * n + k];
        a[p * n + k] = c * apk - s * aqk; a[q * n + k] = s * apk + c * aqk;
      }
      for (let k = 0; k < n; k++) {
        const vkp = v[k * n + p], vkq = v[k * n + q];
        v[k * n + p] = c * vkp - s * vkq; v[k * n + q] = s * vkp + c * vkq;
      }
    }
  }
  const values = [];
  for (let i = 0; i < n; i++) values.push(a[i * n + i]);
  return { values, vectors: v };
};

/* ---------- rotation between two bundles of unit vectors (Horn): R * a_i ≈ b_i ---------- */
G.rotationBetween = (A, B, w) => {
  let Sxx = 0, Sxy = 0, Sxz = 0, Syx = 0, Syy = 0, Syz = 0, Szx = 0, Szy = 0, Szz = 0;
  for (let i = 0; i < A.length; i++) {
    const a = A[i], b = B[i], k = w ? w[i] : 1;
    Sxx += k * a[0] * b[0]; Sxy += k * a[0] * b[1]; Sxz += k * a[0] * b[2];
    Syx += k * a[1] * b[0]; Syy += k * a[1] * b[1]; Syz += k * a[1] * b[2];
    Szx += k * a[2] * b[0]; Szy += k * a[2] * b[1]; Szz += k * a[2] * b[2];
  }
  const N = [
    Sxx + Syy + Szz, Syz - Szy, Szx - Sxz, Sxy - Syx,
    Syz - Szy, Sxx - Syy - Szz, Sxy + Syx, Szx + Sxz,
    Szx - Sxz, Sxy + Syx, -Sxx + Syy - Szz, Syz + Szy,
    Sxy - Syx, Szx + Sxz, Syz + Szy, -Sxx - Syy + Szz];
  const { values, vectors } = G.eigSym(N, 4);
  let best = 0;
  for (let i = 1; i < 4; i++) if (values[i] > values[best]) best = i;
  // eigenvector is [w, x, y, z]
  return G.qNorm([vectors[1 * 4 + best], vectors[2 * 4 + best], vectors[3 * 4 + best], vectors[0 * 4 + best]]);
};

/* ---------- two-ray triangulation (midpoint) ---------- */
G.triangulate = (C1, d1, C2, d2) => {
  const w0 = G.sub(C1, C2);
  const a = G.dot(d1, d1), b = G.dot(d1, d2), c = G.dot(d2, d2), d = G.dot(d1, w0), e = G.dot(d2, w0);
  const den = a * c - b * b;
  if (den < 1e-10) return null;
  const s = (b * e - c * d) / den, t = (a * e - b * d) / den;
  if (s <= 0.05 || t <= 0.05) return null;
  const P1 = G.add(C1, G.scale(d1, s)), P2 = G.add(C2, G.scale(d2, t));
  return { X: G.scale(G.add(P1, P2), 0.5), s, t, gap: G.dist(P1, P2), angle: Math.acos(Math.min(1, Math.max(-1, b / Math.sqrt(a * c)))) };
};

/* ---------- camera pose from known world points (perspective-n-point), rotation prior from the IMU ----------
   Minimises  sum_i huber(|r_i| / s_i)  +  |w|^2 / sigRot^2  +  |C - C0|^2 / sigC^2
   where r_i is the reprojection error in normalised coordinates and the pose is q = Exp(w) * q0.  */
G.solvePose = (Ls, obs, sig, q0, C0, o = {}) => {
  const N = Ls.length;
  const sigRot = o.sigRot || 0.03, sigC = o.sigC || 0.5, iters = o.iters || 6, huber = o.huber || 2.0;
  const res = (x, out) => {
    const q = G.qMul(G.qExp([x[0], x[1], x[2]]), q0);
    const M = G.qMat(G.qConj(q));
    let bad = 0;
    for (let i = 0; i < N; i++) {
      const L = Ls[i], dx = L[0] - x[3], dy = L[1] - x[4], dz = L[2] - x[5];
      const px = M[0] * dx + M[1] * dy + M[2] * dz, py = M[3] * dx + M[4] * dy + M[5] * dz, pz = M[6] * dx + M[7] * dy + M[8] * dz;
      if (pz > -0.05) { out[2 * i] = 10; out[2 * i + 1] = 10; bad++; continue; }
      out[2 * i] = (px / -pz - obs[i][0]) / sig[i];
      out[2 * i + 1] = (py / -pz - obs[i][1]) / sig[i];
    }
    return bad;
  };
  const x = [0, 0, 0, C0[0], C0[1], C0[2]];
  const r0 = new Float64Array(2 * N), r1 = new Float64Array(2 * N), J = new Float64Array(2 * N * 6), w = new Float64Array(N);
  const h = [1e-5, 1e-5, 1e-5, 1e-4, 1e-4, 1e-4];
  let H = null;
  for (let it = 0; it < iters; it++) {
    res(x, r0);
    for (let k = 0; k < 6; k++) {
      const xp = x.slice(); xp[k] += h[k];
      res(xp, r1);
      for (let j = 0; j < 2 * N; j++) J[j * 6 + k] = (r1[j] - r0[j]) / h[k];
    }
    H = new Array(36).fill(0);
    const g = new Array(6).fill(0);
    for (let i = 0; i < N; i++) {
      const e = Math.hypot(r0[2 * i], r0[2 * i + 1]);
      w[i] = e <= huber ? 1 : huber / e;
      for (let rr = 0; rr < 2; rr++) {
        const j = 2 * i + rr, ri = r0[j];
        for (let a = 0; a < 6; a++) {
          const Ja = J[j * 6 + a] * w[i];
          g[a] += Ja * ri;
          for (let b = a; b < 6; b++) H[a * 6 + b] += Ja * J[j * 6 + b];
        }
      }
    }
    for (let a = 0; a < 6; a++) for (let b = 0; b < a; b++) H[a * 6 + b] = H[b * 6 + a];
    for (let a = 0; a < 3; a++) { const sr = Array.isArray(sigRot) ? sigRot[a] : sigRot; H[a * 6 + a] += 1 / sr ** 2; g[a] += x[a] / sr ** 2; }
    for (let a = 3; a < 6; a++) { H[a * 6 + a] += 1 / sigC ** 2; g[a] += (x[a] - C0[a - 3]) / sigC ** 2; }
    if (o.height) { H[28] += 1 / o.height[1] ** 2; g[4] += (x[4] - o.height[0]) / o.height[1] ** 2; } // known camera height above the floor
    const dx = G.solveSym(H, g.map(v => -v), 6);
    if (!dx) return null;
    for (let a = 0; a < 6; a++) x[a] += dx[a];
    if (Math.hypot(dx[0], dx[1], dx[2]) < 1e-7 && Math.hypot(dx[3], dx[4], dx[5]) < 1e-6) break;
  }
  res(x, r0);
  const err = new Float64Array(N);
  for (let i = 0; i < N; i++) err[i] = Math.hypot(r0[2 * i], r0[2 * i + 1]) * sig[i];
  const cov = H && G.inverse(H, 6);
  const sigmaC = cov ? Math.sqrt(Math.max(0, cov[21], cov[28], cov[35])) : Infinity;
  return { q: G.qNorm(G.qMul(G.qExp([x[0], x[1], x[2]]), q0)), C: [x[3], x[4], x[5]], w: [x[0], x[1], x[2]], err, sigmaC };
};

/* ---------- translation direction with known rotation (start-up when no 3D points exist yet) ----------
   For bearings b1 (seen from C1) and b2 (seen from C2), both in world axes, t = C2 - C1 is perpendicular to b1 x b2.  */
G.translationDirection = (B1, B2, o = {}) => {
  const n = [], minPar = o.minParallax || 0.004;
  for (let i = 0; i < B1.length; i++) {
    const c = G.cross(B1[i], B2[i]), m = G.norm(c);
    n.push(m > minPar ? { n: G.scale(c, 1 / m), i, m } : null);
  }
  const usable = n.filter(Boolean);
  if (usable.length < 12) return null;
  const tol = o.tol || Math.sin(0.6 * Math.PI / 180);
  let rnd = o.seed || 12345;
  const rand = k => { rnd = (rnd * 16807) % 2147483647; return rnd % k; };
  let best = null, bestIn = -1;
  for (let it = 0; it < 80; it++) {
    const a = usable[rand(usable.length)], b = usable[rand(usable.length)];
    if (a === b) continue;
    const t = G.cross(a.n, b.n), tn = G.norm(t);
    if (tn < 0.05) continue;
    const tu = G.scale(t, 1 / tn);
    let c = 0;
    for (const u of usable) if (Math.abs(G.dot(tu, u.n)) < tol) c++;
    if (c > bestIn) { bestIn = c; best = tu; }
  }
  if (!best) return null;
  const inl = usable.filter(u => Math.abs(G.dot(best, u.n)) < tol);
  const M = new Array(9).fill(0);
  for (const u of inl) for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) M[r * 3 + c] += u.n[r] * u.n[c];
  const { values, vectors } = G.eigSym(M, 3);
  const order = [0, 1, 2].sort((p, q) => values[p] - values[q]);
  let t = [vectors[0 * 3 + order[0]], vectors[1 * 3 + order[0]], vectors[2 * 3 + order[0]]];
  // sign: points must lie in front of both cameras
  let votes = 0;
  for (const u of inl) {
    const tr = G.triangulate([0, 0, 0], B1[u.i], t, B2[u.i]);
    const tr2 = G.triangulate([0, 0, 0], B1[u.i], G.scale(t, -1), B2[u.i]);
    votes += (tr ? 1 : 0) - (tr2 ? 1 : 0);
  }
  if (votes < 0) t = G.scale(t, -1);
  return { t: G.unit(t), inliers: inl.map(u => u.i), inlierFrac: inl.length / usable.length,
    conditioning: values[order[1]] / Math.max(1e-12, values[order[0]]), medianParallax: usable.map(u => u.m).sort((p, q) => p - q)[usable.length >> 1] };
};

root.SCM = root.SCM || {};
root.SCM.G = G;
})(typeof window !== 'undefined' ? window : globalThis);
