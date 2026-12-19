/* Visual-inertial odometry: where the camera is, computed only from what the camera and the motion
   sensors measure at the current position. Nothing else moves the camera.
   - rotation: device gyroscope / orientation (refined by vision)
   - translation: perspective-n-point against triangulated 3D landmarks; the scale comes from the floor
     plane at the known camera height (as in monocular driving cameras)
   - when the evidence for translation is weaker than its noise, the position is held (zero-velocity update) */
(function (root) {
'use strict';
const { G, V } = root.SCM;
const DEG = Math.PI / 180;

class Odometry {
  constructor(o = {}) {
    this.camH = o.camH || 1.2;
    this.fov = o.fov || 63 * DEG;
    this.maxTracks = o.maxTracks || 240;
    this.reset();
  }
  reset() {
    this.pose = { q: G.qId(), C: [0, this.camH, 0] }; // what is shown as Current Position
    this.raw = this.pose.C.slice();   // measured position used internally
    this.vel = [0, 0, 0];             // measured motion per frame (for brief tracking gaps only)
    this.lostFrames = 0; this.hist = [];
    this.tracks = []; this.nextId = 1;
    this.prev = null; this.prevQ = null; this.prevImu = null; this.frame = 0; this.zupt = 0; this.wasStill = false; this.velMap = null; this.lastSolved = null;
    this.qc = G.qId();         // orientation chain: gyroscope + feature-bundle rotation (never the map)
    this.kf = null;            // key frame for start-up without 3D points
    this.pendingLens = null;
    this.cal = { v: 0, g: 0 }; // lens self-calibration: vision rotation vs gyroscope rotation
    this.recal = false;
  }
  /* the map was made with the old lens model: start it again (the position is kept) */
  clearMap() {
    for (const t of this.tracks) { t.lm = null; t.mapped = false; t.anchor = this.anchor(t); }
    this.kf = null;
  }
  setSize(w, h) { this.K = G.intrinsics(w, h, this.fov); this.K1 = G.intrinsics(w >> 1, h >> 1, this.fov); }

  /* rotation of the whole bundle of tracked bearings (previous camera -> current camera), outliers removed */
  relRotation(alive) {
    const K = this.K;
    let A = alive.map(t => { const ab = G.pixToAB(K, t.px, t.py); return G.abToCam(ab[0], ab[1]); });
    let B = alive.map(t => { const ab = G.pixToAB(K, t.x, t.y); return G.abToCam(ab[0], ab[1]); });
    let R = G.rotationBetween(A, B);
    for (let it = 0; it < 2; it++) {
      const e = A.map((a, i) => G.dist(G.qRot(R, a), B[i]) * K.f);
      const med = e.slice().sort((p, q) => p - q)[e.length >> 1], lim = Math.max(1.5, 2.5 * med);
      const keep = e.map(v => v < lim);
      if (keep.filter(Boolean).length < 12) break;
      R = G.rotationBetween(A.filter((x, i) => keep[i]), B.filter((x, i) => keep[i]));
    }
    return R;
  }

  /* gray: Float32Array w*h, rgba: matching colours, imuQ: world-from-camera quaternion or null */
  step(gray, rgba, imuQ) {
    let recal = false;
    if (this.pendingLens) { // new lens model from the self-calibration, applied between frames
      this.fov = this.pendingLens.fov; this.setSize(this.K.w, this.K.h); this.calWin = null;
      if (this.pendingLens.big) { this.clearMap(); recal = true; }
      this.pendingLens = null;
    }
    const K = this.K, f = K.f, w = K.w, h = K.h;
    const pyr = V.pyramid(gray, w, h, 3);
    const out = { mapped: [], updated: [], boxes: [], ok: false, recal };
    this.frame++;
    if (!this.prev) {
      this.pose.q = this.qc = imuQ || G.qId(); this.prev = pyr; this.prevQ = this.pose.q; this.prevImu = imuQ;
      this.replenish(pyr, rgba);
      return out;
    }
    // 1. track features; the gyroscope predicts where each one went
    const qRelPred = imuQ && this.prevImu ? G.qMul(G.qConj(imuQ), this.prevImu) : G.qId();
    const n = this.tracks.length, pts = new Float32Array(2 * n), pred = new Float32Array(2 * n);
    this.tracks.forEach((t, i) => {
      pts[2 * i] = t.x; pts[2 * i + 1] = t.y;
      const ab = G.pixToAB(K, t.x, t.y), p = G.camToAB(G.qRot(qRelPred, G.abToCam(ab[0], ab[1])));
      const px = p ? G.abToPix(K, p[0], p[1]) : [t.x, t.y];
      pred[2 * i] = px[0]; pred[2 * i + 1] = px[1];
    });
    const tr = V.track(this.prev, pyr, pts, pred);
    const alive = [];
    this.tracks.forEach((t, i) => {
      if (!tr.ok[i]) return;
      t.px = t.x; t.py = t.y; t.x = tr.pts[2 * i]; t.y = tr.pts[2 * i + 1]; t.age++;
      alive.push(t);
    });
    this.tracks = alive;
    // 2. rotation: measured from all tracked features, held to the gyroscope's absolute orientation
    const statics = alive.filter(t => !t.dyn); // points on moving objects say nothing about the camera
    const Rrel = statics.length >= 15 ? this.relRotation(statics) : qRelPred;
    // lens self-calibration: in a turn, the image rotates by (true focal / assumed focal) x the gyro angle
    // compared over 10-frame windows so that sensor noise and timing jitter average out
    this.qv = G.qNorm(G.qMul(this.qv || G.qId(), G.qConj(Rrel)));
    const okFrame = imuQ && statics.length >= 30 && G.norm(this.vel) < 0.004;
    if (!okFrame) this.calWin = null;
    else if (!this.calWin) this.calWin = { qv: this.qv, qi: imuQ, n: 0 };
    else if (++this.calWin.n >= 10) {
      const tv = G.qAngle(this.qv, this.calWin.qv), tg = G.qAngle(imuQ, this.calWin.qi);
      if (tg > 3 * DEG && tg < 40 * DEG) { this.cal.v += tv; this.cal.g += tg; }
      this.calWin = { qv: this.qv, qi: imuQ, n: 0 };
      if (this.cal.g > 30 * DEG && !this.calibrated) {
        // each batch estimates the true focal length; the estimates are averaged, weighted by rotation
        const wgt = this.cal.g, est = f * this.cal.v / this.cal.g, L = Math.max(w, h) / 2;
        this.cal = { v: 0, g: 0 };
        this.calF = this.calF || { sw: 0, swf: 0 };
        this.calF.sw += wgt; this.calF.swf += wgt * est;
        const F = this.calF.swf / this.calF.sw, r = F / f;
        if (Math.abs(r - 1) > 0.015) this.pendingLens = { fov: Math.min(95 * DEG, Math.max(35 * DEG, 2 * Math.atan(L / F))), big: Math.abs(r - 1) > 0.03 };
        if (this.calF.sw > 120 * DEG) this.calibrated = true; // enough turning seen: the lens is known
      }
    }
    const qVis = G.qNorm(G.qMul(this.qc, G.qConj(Rrel)));
    // complementary filter: the gyroscope's orientation is absolute (gravity) but arrives one frame late,
    // so it is trusted while turning slowly and only lightly while turning fast; while translating,
    // parallax biases the bundle rotation, so it is trusted more
    const rate = G.qAngle(Rrel, G.qId()), moving = G.norm(this.vel) > 0.004;
    const gain = rate > 0.6 * DEG ? 0.03 : moving ? 0.3 : 0.15;
    const q0 = imuQ ? G.qSlerp(qVis, imuQ, gain) : qVis;
    this.qc = q0; // the map may refine this frame's orientation below, but never feeds back into the chain
    for (const t of alive) { // image motion not explained by the camera's rotation
      const ab = G.pixToAB(K, t.px, t.py), p = G.camToAB(G.qRot(Rrel, G.abToCam(ab[0], ab[1])));
      t.flow = p ? Math.hypot(K.cx + p[0] * f - t.x, K.cy - p[1] * f - t.y) : 0;
    }
    // 3. position: perspective-n-point against the 3D landmarks
    const used = alive.filter(t => t.lm && !t.dyn);
    const Cpred = G.add(this.raw, this.vel);
    let solved = null;
    if (used.length >= 8) {
      const Ls = used.map(t => t.lm.X), obs = used.map(t => G.pixToAB(K, t.x, t.y));
      const sig = used.map(t => this.lmSigma(t.lm) / f);
      // when the camera was standing still, a tight motion prior keeps it there unless the image clearly disagrees
      const o = { sigRot: [0.15 * DEG, 0.8 * DEG, 0.15 * DEG], sigC: this.wasStill ? 0.01 : 0.5, height: [this.camH, 0.05] };
      let r = G.solvePose(Ls, obs, sig, q0, Cpred, o);
      if (r) { // second pass without outliers
        const keep = used.map((t, i) => r.err[i] * f < 4);
        const k = keep.filter(Boolean).length;
        if (k >= 8 && k < used.length) {
          const idx = used.map((t, i) => i).filter(i => keep[i]);
          const r2 = G.solvePose(idx.map(i => Ls[i]), idx.map(i => obs[i]), idx.map(i => sig[i]), q0, Cpred, o); // same prior centre as the first pass
          if (r2) { const e = new Float64Array(used.length); used.forEach((t, i) => { const p = G.project(K, { q: r2.q, C: r2.C }, Ls[i]); e[i] = p ? Math.hypot(p[0] - t.x, p[1] - t.y) / f : 1; }); r = Object.assign(r2, { err: e }); }
        }
        const inl = used.filter((t, i) => r.err[i] * f < 4).length;
        // innovation gate: a weakly supported solution must stay close to the motion prediction
        const jump = G.dist(r.C, Cpred);
        if (inl >= 8 && r.sigmaC < 0.15 && jump < 0.5 && (inl >= 20 || jump < Math.max(0.02, 3 * r.sigmaC))) solved = r; // gate scaled by the solution's own uncertainty
        used.forEach((t, i) => {
          const e = r.err[i] * f;
          if (e < 4) { t.lm.nIn++; t.lm.bad = 0; } else { t.lm.bad++; t.lm.nOut++; }
          t.err = e;
        });
        out.inliers = inl;
      }
    }
    this.dbg = solved ? { used: used.length, src: used.reduce((a, t) => (a[t.lm.src] = (a[t.lm.src] || 0) + 1, a), {}), wrot: +(G.norm(solved.w) / DEG).toFixed(2) } : { used: used.length };
    // zero-velocity update: no image motion beyond the rotation, and no motion measured by the map
    const fl = alive.map(t => t.flow || 0).sort((x, y) => x - y), noFlowNow = fl.length >= 15 && fl[fl.length >> 1] < 0.3;
    if (solved) { // velocity measured by the map alone (unaffected by the zero-velocity hold)
      const vm = this.lastSolved ? G.sub(solved.C, this.lastSolved) : [0, 0, 0];
      this.velMap = G.add(G.scale(this.velMap || [0, 0, 0], 0.7), G.scale(vm, 0.3)); this.lastSolved = solved.C;
    }
    this.zupt = noFlowNow && G.norm(this.velMap || [0, 0, 0]) < 0.004 ? (this.zupt || 0) + 1 : 0;
    const noFlow = this.zupt >= 5;
    if (solved) {
      const prevRaw = this.raw;
      this.raw = noFlow ? prevRaw : solved.C;
      this.vel = G.add(G.scale(this.vel, 0.6), G.scale(G.sub(this.raw, prevRaw), 0.4));
      this.pose.q = solved.q; this.lostFrames = 0; out.ok = true; // tilt is held to gravity (IMU); the map may only refine yaw
    } else { // short gap: continue the measured motion briefly, then stop
      this.lostFrames++;
      this.vel = this.lostFrames < 10 && !noFlow ? G.scale(this.vel, 0.85) : [0, 0, 0];
      this.raw = G.add(this.raw, this.vel);
      this.pose.q = q0;
    }
    // displayed position: a 1.5 cm dead band removes jitter while the camera is still
    const dd = G.dist(this.raw, this.pose.C), DB = 0.015;
    if (dd > DB) this.pose.C = G.add(this.raw, G.scale(G.sub(this.pose.C, this.raw), DB / dd));
    this.hist.push(this.raw.slice()); if (this.hist.length > 12) this.hist.shift();
    const still = this.hist.length >= 12 && G.dist(this.hist[0], this.raw) < 0.012;
    // 'still' needs a well-supported position: a position that only stopped changing because tracking
    // was lost must not lock the camera in place
    this.goodRun = solved && out.inliers >= 15 ? (this.goodRun || 0) + 1 : 0;
    this.wasStill = still && this.goodRun >= 6;
    out.sigmaC = solved ? solved.sigmaC : Infinity;
    // 4. moving points: image motion that the camera's own motion does not explain
    for (const t of alive) {
      const resid = this.wasStill ? t.flow : (t.err || 0), lim = this.wasStill ? 1.5 : 6;
      t.dynScore = resid > lim ? t.dynScore + 1 : Math.max(0, t.dynScore - 0.5);
      if (t.dynScore >= 3 && !t.dyn) { t.dyn = true; t.lm = null; }
      else if (t.dyn && t.dynScore === 0) { t.dyn = false; t.anchor = this.anchor(t); }
      if (t.lm && t.lm.bad >= 3) {
        if (t.lm.src === 'ground') t.noGround = true;
        t.lm = null; t.anchor = this.anchor(t);
      }
    }
    // 4. landmarks: triangulate from parallax, or start them on the floor plane
    for (const t of alive) {
      if (t.dyn) continue;
      const d = G.rayWorld(K, this.pose.q, t.x, t.y), C = this.raw;
      if (t.anchor && G.dist(t.anchor.C, C) > 0.04) {
        const ang = Math.acos(Math.min(1, G.dot(t.anchor.d, d)));
        const ground = t.lm && t.lm.src === 'ground';
        if (ang > 2.5 * DEG && !(ground && t.lm.confirmed) && (!t.lm || ground || ang > t.lm.ang + 0.5 * DEG)) {
          const r = G.triangulate(t.anchor.C, t.anchor.d, C, d);
          if (ground && r) {
            // the floor guess is tested by parallax: confirmed if the measured range agrees, replaced if not
            const dg = G.dist(t.lm.X, C), dt = G.dist(r.X, C), rel = Math.abs(dt - dg) / dg;
            if (ang < 4 * DEG || (rel > 0.15 && rel < 0.25)) continue;
            if (rel <= 0.15) { t.lm.confirmed = true; continue; }
            t.noGround = true; t.lm = null;
          }
          if (r && r.gap < 0.02 * r.t && r.t < 15 && r.X[1] > -0.2) {
            const was = t.lm && t.lm.src === 'tri';
            if (ground) t.lm = null;
            t.lm = { X: r.X, src: 'tri', ang, nIn: was ? t.lm.nIn : 0, nOut: 0, bad: 0 };
            if (t.mapped) out.updated.push({ id: t.id, X: r.X });
          }
        }
      }
      if (!t.lm && !t.noGround) {
        const s = G.hitFloor(C, d, 0);
        if (d[1] < -0.12 && s > 0.3 && s < 4.5) t.lm = { X: G.add(C, G.scale(d, s)), src: 'ground', ang: 0, nIn: 0, nOut: 0, bad: 0 };
      }
    }
    // 5. start-up without enough 3D points: translation direction from two views with known rotation
    const nGood = alive.filter(t => t.lm && !t.dyn && t.lm.nIn >= 2).length;
    if (nGood < 10) this.bootstrap(alive, out); else this.kf = null;
    // 6. map output: confirmed, still landmarks
    for (const t of alive) {
      if (t.dyn || !t.lm || t.mapped) continue;
      if ((t.lm.src === 'tri' && t.lm.nIn >= 3) || (t.lm.src === 'boot' && t.lm.nIn >= 3) || (t.lm.src === 'ground' && (t.lm.confirmed || t.lm.nIn >= 30))) {
        t.mapped = true;
        out.mapped.push({ id: t.id, X: t.lm.X.slice(), col: t.col, x: t.x, y: t.y, src: t.lm.src });
      }
    }
    // 7. moving regions (rotation-compensated frame difference), only while the camera is not translating
    if (this.wasStill) {
      const K1 = this.K1, M = G.qMat(G.qMul(G.qConj(this.prevQ), this.pose.q)), w1 = K1.w, h1 = K1.h;
      const m = V.motionMask(pyr[1].img, this.prev[1].img, w1, h1, (x, y) => {
        const a = (x - K1.cx) / K1.f, b = -(y - K1.cy) / K1.f;
        const vx = M[0] * a + M[1] * b - M[2], vy = M[3] * a + M[4] * b - M[5], vz = M[6] * a + M[7] * b - M[8];
        if (vz > -1e-6) return null;
        return [K1.cx + vx / -vz * K1.f, K1.cy - vy / -vz * K1.f];
      });
      if (m.changed < m.valid * 0.25) out.boxes = V.regions(m.mask, w1, h1).boxes.map(b => ({ x: b.x0 * 2, y: b.y0 * 2, w: (b.x1 - b.x0 + 1) * 2, h: (b.y1 - b.y0 + 1) * 2 }));
    }
    out.still = this.wasStill;
    out.nTracks = alive.length;
    out.nLm = alive.filter(t => t.lm && !t.dyn).length;
    this.prev = pyr; this.prevQ = this.pose.q; this.prevImu = imuQ;
    this.replenish(pyr, rgba);
    return out;
  }
  /* expected reprojection noise of a landmark in pixels: weak triangulations count less */
  lmSigma(lm) {
    if (lm.src === 'ground') return lm.confirmed ? 1.5 : 3; // a floor guess counts fully only once parallax confirmed it
    if (lm.src === 'boot') return 2.5;
    return 1.5 * Math.max(1, 6 * DEG / lm.ang);
  }
  anchor(t) { return { C: this.raw.slice(), d: G.rayWorld(this.K, this.pose.q, t.x, t.y) }; }
  replenish(pyr, rgba) {
    if (this.tracks.length >= this.maxTracks) return;
    const ex = [];
    for (const t of this.tracks) ex.push(t.x, t.y);
    const cs = V.corners(pyr[0], ex, { cell: 16, max: this.maxTracks - this.tracks.length });
    const w = this.K.w;
    for (const c of cs) {
      const i = 4 * ((c.y | 0) * w + (c.x | 0));
      const t = { id: this.nextId++, x: c.x, y: c.y, age: 0, dynScore: 0, dyn: false, lm: null, mapped: false, flow: 0,
        col: [rgba[i] / 255, rgba[i + 1] / 255, rgba[i + 2] / 255] };
      t.anchor = this.anchor(t);
      this.tracks.push(t);
    }
  }
  bootstrap(alive, out) {
    const K = this.K;
    if (!this.kf) { this.kf = { C: this.raw.slice(), frame: this.frame, b: new Map(alive.map(t => [t.id, G.rayWorld(K, this.pose.q, t.x, t.y)])) }; return; }
    const common = alive.filter(t => this.kf.b.has(t.id) && !t.dyn);
    if (common.length < 25 || this.frame - this.kf.frame > 90) { this.kf = null; return; }
    const B1 = common.map(t => this.kf.b.get(t.id)), B2 = common.map(t => G.rayWorld(K, this.pose.q, t.x, t.y));
    const r = G.translationDirection(B1, B2);
    if (!r || r.inlierFrac < 0.75 || r.medianParallax < Math.sin(2.5 * DEG) || r.conditioning < 20) return;
    // scale: floor points if available, otherwise a nominal 2 m scene depth
    const depths = [], ratios = [];
    for (const i of r.inliers) {
      const tri = G.triangulate([0, 0, 0], B1[i], r.t, B2[i]);
      if (!tri) continue;
      depths.push({ i, s: tri.s });
      const g = G.hitFloor(this.kf.C, B1[i], 0);
      if (B1[i][1] < -0.15 && g > 0.3 && g < 4.5 && tri.X[1] < 0) ratios.push(g / tri.s);
    }
    if (depths.length < 12) return;
    const med = a => a.slice().sort((p, q) => p - q)[a.length >> 1];
    const s = ratios.length >= 6 ? med(ratios) : 2.0 / med(depths.map(d => d.s));
    if (!(s > 0.01 && s < 3)) return;
    this.raw = G.add(this.kf.C, G.scale(r.t, s)); this.vel = [0, 0, 0];
    for (const d of depths) {
      const t = common[d.i];
      t.lm = { X: G.add(this.kf.C, G.scale(B1[d.i], d.s * s)), src: 'boot', ang: 0, nIn: 0, nOut: 0, bad: 0 };
      t.anchor = { C: this.kf.C.slice(), d: B1[d.i] };
    }
    out.bootstrapped = { scaleFromFloor: ratios.length >= 6, n: depths.length };
    this.kf = null;
  }
  /* static 3D points currently seen inside an image box (for placing objects) */
  depthsInBox(b) {
    const C = this.raw, r = [];
    for (const t of this.tracks) {
      if (t.dyn || !t.lm || t.lm.src === 'ground' || t.lm.nIn < 2) continue;
      if (t.x > b.x + 0.2 * b.w && t.x < b.x + 0.8 * b.w && t.y > b.y + 0.15 * b.h && t.y < b.y + 0.85 * b.h) r.push(G.dist(t.lm.X, C));
    }
    return r;
  }
}

root.SCM.Odometry = Odometry;
})(typeof window !== 'undefined' ? window : globalThis);
