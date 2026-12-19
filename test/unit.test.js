/* Unit tests: node test/unit.test.js  (needs three@0.128 at ./node_modules or THREE_PATH) */
'use strict';
const path = require('path');
global.THREE = require(process.env.THREE_PATH || 'three');
for (const f of ['geometry', 'vision', 'segment', 'tracker']) {
  try { require(path.join(__dirname, '..', 'js', f + '.js')); } catch (e) { if (e.code !== 'MODULE_NOT_FOUND') throw e; }
}
const { G } = globalThis.SCM;
let fails = 0, passes = 0;
const ok = (cond, name, info = '') => { if (cond) passes++; else { fails++; console.log('FAIL', name, info); } };
const near = (a, b, tol) => Math.abs(a - b) <= tol;
let seed = 1;
const rnd = () => (seed = (seed * 16807) % 2147483647) / 2147483647;
const gauss = () => { let u = 0, v = 0; while (!u) u = rnd(); v = rnd(); return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v); };

/* quaternion helpers agree with three.js */
{
  const e = new THREE.Euler(0.3, -1.1, 0.2, 'YXZ'), tq = new THREE.Quaternion().setFromEuler(e);
  const q = G.qYXZ(0.3, -1.1, 0.2);
  ok(near(Math.abs(q[0] * tq.x + q[1] * tq.y + q[2] * tq.z + q[3] * tq.w), 1, 1e-9), 'qYXZ matches three Euler YXZ');
  const v = new THREE.Vector3(0.2, -0.5, 0.9).applyQuaternion(tq), r = G.qRot(q, [0.2, -0.5, 0.9]);
  ok(near(v.x, r[0], 1e-9) && near(v.y, r[1], 1e-9) && near(v.z, r[2], 1e-9), 'qRot matches three applyQuaternion');
  const M = G.qMat(q), m = [M[0] * 0.2 + M[1] * -0.5 + M[2] * 0.9, M[3] * 0.2 + M[4] * -0.5 + M[5] * 0.9, M[6] * 0.2 + M[7] * -0.5 + M[8] * 0.9];
  ok(near(m[0], r[0], 1e-9) && near(m[1], r[1], 1e-9) && near(m[2], r[2], 1e-9), 'qMat consistent with qRot');
  const w = [0.1, -0.2, 0.05];
  const l = G.qLog(G.qExp(w));
  ok(near(l[0], w[0], 1e-9) && near(l[1], w[1], 1e-9) && near(l[2], w[2], 1e-9), 'qLog(qExp(w)) = w');
  ok(near(G.qAngle(G.qYXZ(0, 0.5, 0), G.qId()), 0.5, 1e-9), 'qAngle');
}

/* projection round trip */
{
  const K = G.intrinsics(320, 240, 63 * Math.PI / 180);
  const pose = { q: G.qYXZ(-0.2, 0.7, 0.05), C: [0.3, 1.25, -0.4] };
  const X = G.add(pose.C, G.scale(G.rayWorld(K, pose.q, 100, 60), 2.7));
  const p = G.project(K, pose, X);
  ok(near(p[0], 100, 1e-6) && near(p[1], 60, 1e-6), 'project(rayWorld) round trip', p);
  ok(G.project(K, pose, G.sub(pose.C, G.rayWorld(K, pose.q, 160, 120))) === null, 'points behind camera are rejected');
}

/* triangulation */
{
  const X = [0.5, 0.8, -3], C1 = [0, 1.2, 0], C2 = [0.4, 1.2, -0.2];
  const t = G.triangulate(C1, G.unit(G.sub(X, C1)), C2, G.unit(G.sub(X, C2)));
  ok(t && G.dist(t.X, X) < 1e-9, 'triangulate exact rays');
}

/* rotation between bearing bundles */
{
  const R = G.qYXZ(0.05, -0.12, 0.03), A = [], B = [];
  for (let i = 0; i < 60; i++) { const a = G.unit([rnd() - 0.5, rnd() - 0.5, -1]); A.push(a); B.push(G.qRot(R, a)); }
  const q = G.rotationBetween(A, B);
  ok(G.qAngle(q, R) < 1e-6, 'rotationBetween recovers rotation', G.qAngle(q, R));
}

/* pose solve: recovers pose from noisy observations, rejects outliers, holds when stationary */
{
  const K = G.intrinsics(320, 240, 63 * Math.PI / 180);
  const truth = { q: G.qYXZ(-0.15, 0.4, 0.02), C: [0.35, 1.25, -0.6] };
  const Ls = [], obs = [], sig = [];
  for (let i = 0; i < 120; i++) {
    const u = rnd() * 320, v = rnd() * 240, d = 1 + rnd() * 4;
    const X = G.add(truth.C, G.scale(G.rayWorld(K, truth.q, u, v), d));
    Ls.push(X);
    let ab = G.pixToAB(K, u + gauss() * 0.7, v + gauss() * 0.7);
    if (i % 10 === 0) ab = [ab[0] + 0.1, ab[1] - 0.08]; // 10% gross outliers (moving points)
    obs.push(ab); sig.push(1.5 / K.f);
  }
  const q0 = G.qMul(G.qExp([0.01, -0.015, 0.008]), truth.q); // IMU off by ~1 degree
  const r = G.solvePose(Ls, obs, sig, q0, [0, 1.25, 0], { sigRot: 0.035 });
  ok(r && G.dist(r.C, truth.C) < 0.02, 'solvePose position error < 2 cm', r && G.dist(r.C, truth.C));
  ok(r && G.qAngle(r.q, truth.q) < 0.002, 'solvePose rotation error < 0.12 deg', r && G.qAngle(r.q, truth.q) * 180 / Math.PI);
  const outl = [...r.err].map((e, i) => e * K.f > 4 ? i : -1).filter(i => i >= 0);
  ok(outl.length === 12 && outl.every(i => i % 10 === 0), 'solvePose flags exactly the moving points', outl.length);
  ok(r.sigmaC < 0.02, 'solvePose position uncertainty is small with near points', r.sigmaC);
}

/* translation direction with known rotation */
{
  const C1 = [0, 1.2, 0], tt = G.unit([0.3, 0, -1]), C2 = G.add(C1, G.scale(tt, 0.25));
  const B1 = [], B2 = [];
  for (let i = 0; i < 80; i++) {
    const X = [(rnd() - 0.5) * 6, rnd() * 2.5, -1.5 - rnd() * 5];
    const n1 = [gauss() * 0.001, gauss() * 0.001, 0], n2 = [gauss() * 0.001, gauss() * 0.001, 0];
    B1.push(G.unit(G.add(G.unit(G.sub(X, C1)), n1)));
    B2.push(G.unit(G.add(G.unit(G.sub(X, C2)), n2)));
  }
  const r = G.translationDirection(B1, B2);
  ok(r && Math.acos(Math.min(1, G.dot(r.t, tt))) < 0.06, 'translationDirection within 3.5 deg', r && Math.acos(G.dot(r.t, tt)) * 180 / Math.PI);
}

/* further modules register their own tests */
for (const t of (globalThis.SCM.tests || [])) t({ ok, near, rnd, gauss, G });

console.log(`${passes} passed, ${fails} failed`);
process.exit(fails ? 1 : 0);
