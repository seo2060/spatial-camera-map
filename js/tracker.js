/* Multi-object tracker in world coordinates (as in driving perception stacks):
   detection -> association -> Kalman filter -> track lifecycle.
   Lifecycle: tentative -> tracked -> lost (shown half-transparent at the last observed position for 1 s)
              -> fading (0.8 s) -> deleted.  A lost or fading track that is seen again is revived. */
(function (root) {
'use strict';
const HOLD = 1000, FADE = 800, HOLD_ALPHA = 0.35;

/* constant-velocity Kalman filter, independent per axis */
class KF {
  constructor(p, sig) { this.x = p.slice(); this.v = [0, 0, 0]; this.P = p.map(() => [sig * sig, 0, 0, 1]); }
  predict(dt, acc = 1.5) {
    const q = acc * acc;
    for (let a = 0; a < 3; a++) {
      const P = this.P[a];
      this.x[a] += this.v[a] * dt;
      const p00 = P[0] + dt * (P[1] + P[2]) + dt * dt * P[3] + q * dt ** 4 / 4;
      const p01 = P[1] + dt * P[3] + q * dt ** 3 / 2, p11 = P[3] + q * dt * dt;
      this.P[a] = [p00, p01, p01, p11];
    }
  }
  update(z, sig) {
    for (let a = 0; a < 3; a++) {
      const P = this.P[a], r = sig[a] * sig[a], s = P[0] + r, k0 = P[0] / s, k1 = P[2] / s, y = z[a] - this.x[a];
      this.x[a] += k0 * y; this.v[a] += k1 * y;
      this.P[a] = [(1 - k0) * P[0], (1 - k0) * P[1], P[2] - k1 * P[0], P[3] - k1 * P[1]];
    }
  }
}

const iou = (a, b) => {
  const x0 = Math.max(a.x, b.x), y0 = Math.max(a.y, b.y), x1 = Math.min(a.x + a.w, b.x + b.w), y1 = Math.min(a.y + a.h, b.y + b.h);
  const i = Math.max(0, x1 - x0) * Math.max(0, y1 - y0);
  return i / (a.w * a.h + b.w * b.h - i + 1e-9);
};
const d3 = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);

class Tracker {
  constructor(o = {}) {
    this.tracks = []; this.nextId = 1; this.events = [];
    this.miss = o.miss || { motion: 350, coco: 700, gt: 500 };
    this.confirm = o.confirm || { motion: 3, coco: 2, gt: 2 };
  }
  /* dets: { cls, label, src, box{x,y,w,h} (image px), X [world], size [w,h], sig, score, shape? } */
  update(now, dets) {
    const live = this.tracks.filter(t => t.state !== 'deleted');
    for (const t of live) { if (t.state === 'tracked' || t.state === 'tentative') { t.kf.predict(Math.min(0.5, (now - t.t) / 1000)); t.t = now; } }
    const pairs = [];
    dets.forEach((d, di) => live.forEach(t => {
      const same = t.cls === d.cls || (d.src === 'coco' && t.cls === 'moving') || (d.src === 'motion' && t.src !== 'motion');
      if (!same) return;
      const dist = d3(t.state === 'tracked' || t.state === 'tentative' ? t.kf.x : t.lastX, d.X);
      const gate = Math.max(0.7, 0.35 * Math.hypot(d.X[0] - d.from[0], d.X[2] - d.from[2]));
      if (dist > gate) return;
      const io = (t.state === 'tracked' || t.state === 'tentative') ? iou(t.box, d.box) : 0;
      pairs.push({ di, t, s: io + (1 - dist / gate) * 0.5 + (t.cls === d.cls ? 0.2 : 0) });
    }));
    pairs.sort((a, b) => b.s - a.s);
    const usedD = new Set(), usedT = new Set();
    for (const p of pairs) {
      if (usedD.has(p.di) || usedT.has(p.t)) continue;
      const d = dets[p.di];
      if (d.src === 'motion' && p.t.src !== 'motion') { p.t.movingUntil = now + 700; usedD.add(p.di); usedT.add(p.t); continue; } // motion confirms a labelled object is moving
      usedD.add(p.di); usedT.add(p.t);
      this.observe(p.t, d, now);
    }
    dets.forEach((d, di) => {
      if (usedD.has(di)) return;
      const t = { id: this.nextId++, cls: d.cls, label: d.label, src: d.src, state: 'tentative', hits: 0, born: now, t: now,
        kf: new KF(d.X, 0.3), lastX: d.X.slice(), box: d.box, size: d.size.slice(), score: d.score, alpha: 0, movingUntil: 0, from: d.from };
      this.tracks.push(t);
      this.observe(t, d, now);
    });
  }
  observe(t, d, now) {
    if (t.state === 'lost' || t.state === 'fading') { // seen again: revive
      t.state = 'tracked'; t.kf = new KF(d.X, 0.3); this.events.push({ id: t.id, ev: 'revived', t: now });
    }
    if (d.src === 'coco' && t.cls === 'moving') { t.cls = d.cls; t.label = d.label; t.src = 'coco'; }
    t.kf.update(d.X, d.sig);
    t.hits++; t.seen = now; t.box = d.box; t.score = d.score; t.from = d.from;
    t.lastX = t.kf.x.slice(); // last observed position (smoothed)
    for (let a = 0; a < 2; a++) t.size[a] += (d.size[a] - t.size[a]) * (t.hits === 1 ? 1 : 0.4);
    if (d.shape) t.shape = d.shape, t.shapeNew = true;
    if (d.src === 'motion') t.movingUntil = now + 500;
  }
  /* inView(track) -> whether the track's position is inside the camera frame now */
  tick(now, inView) {
    for (const t of this.tracks) {
      const age = now - (t.seen || t.born);
      switch (t.state) {
        case 'tentative':
          if (t.hits >= this.confirm[t.src]) { t.state = 'tracked'; this.events.push({ id: t.id, ev: 'tracked', t: now }); }
          else if (age > 450) t.state = 'deleted';
          break;
        case 'tracked': {
          const out = !inView(t);
          if (out || age > this.miss[t.src]) {
            t.state = 'lost'; t.lostAt = now; t.reason = out ? 'exit' : 'missed';
            this.events.push({ id: t.id, ev: 'lost', reason: t.reason, t: now });
          }
          break;
        }
        case 'lost':
          if (now - t.lostAt >= HOLD) { t.state = 'fading'; t.fadeAt = now; this.events.push({ id: t.id, ev: 'fading', t: now }); }
          break;
        case 'fading':
          if (now - t.fadeAt >= FADE) { t.state = 'deleted'; this.events.push({ id: t.id, ev: 'deleted', t: now }); }
          break;
      }
      t.alpha = t.state === 'tracked' ? 1 : t.state === 'lost' ? HOLD_ALPHA : t.state === 'fading' ? HOLD_ALPHA * Math.max(0, 1 - (now - t.fadeAt) / FADE) : 0;
      t.moving = t.src === 'motion' || now < t.movingUntil || Math.hypot(t.kf.v[0], t.kf.v[2]) > 0.3;
    }
    const gone = this.tracks.filter(t => t.state === 'deleted');
    this.tracks = this.tracks.filter(t => t.state !== 'deleted');
    return gone;
  }
  /* position to draw: live position while tracked, frozen last observed position once lost */
  static drawPos(t) { return t.state === 'tracked' || t.state === 'tentative' ? t.kf.x : t.lastX; }
}
Tracker.HOLD = HOLD; Tracker.FADE = FADE; Tracker.HOLD_ALPHA = HOLD_ALPHA;

root.SCM = root.SCM || {};
root.SCM.Tracker = Tracker;
root.SCM.iou = iou;

(root.SCM.tests = root.SCM.tests || []).push(({ ok, near }) => {
  const T = new Tracker();
  let inside = true;
  const det = (x, t) => ({ cls: 'person', label: 'person', src: 'coco', box: { x: 100 + x * 50, y: 50, w: 40, h: 120 }, X: [x, 0.85, -3], from: [0, 1.2, 0], size: [0.5, 1.7], sig: [0.1, 0.1, 0.2], score: 0.9 });
  let now = 0;
  for (; now <= 1000; now += 100) { T.update(now, [det(now / 1000 * 0.8, now)]); T.tick(now, () => inside); }
  const t = T.tracks[0];
  ok(T.tracks.length === 1 && t.state === 'tracked', 'one confirmed track');
  ok(Math.abs(t.kf.v[0] - 0.8) < 0.2, 'Kalman velocity estimate', t.kf.v[0]);
  const lastX = t.lastX.slice();
  inside = false; // object walks out of the frame
  now += 33; T.tick(now, () => inside);
  ok(t.state === 'lost' && t.reason === 'exit', 'leaving the frame -> lost immediately', t.state);
  ok(near(t.alpha, 0.35, 1e-9) && Tracker.drawPos(t) === t.lastX && d3(t.lastX, lastX) < 1e-9, 'lost: half-transparent at last observed position');
  const lostAt = now;
  for (; now < lostAt + 990; now += 33) T.tick(now, () => false);
  ok(t.state === 'lost' && t.alpha === 0.35, 'still held just before 1 s');
  now = lostAt + 1000; T.tick(now, () => false);
  ok(t.state === 'fading', 'fade starts at 1 s');
  now = lostAt + 1400; T.tick(now, () => false);
  ok(near(t.alpha, 0.175, 1e-6), 'half-way through the fade', t.alpha);
  now = lostAt + 1800; const gone = T.tick(now, () => false);
  ok(gone.length === 1 && T.tracks.length === 0, 'deleted after the fade');
  // revival while lost
  const T2 = new Tracker();
  for (now = 0; now <= 500; now += 100) { T2.update(now, [det(0, now)]); T2.tick(now, () => true); }
  now = 1300; T2.tick(now, () => true);
  ok(T2.tracks[0].state === 'lost' && T2.tracks[0].reason === 'missed', 'missed detections -> lost');
  T2.update(now + 100, [det(0.05, now)]); T2.tick(now + 100, () => true);
  ok(T2.tracks[0].state === 'tracked' && T2.tracks.length === 1, 'seen again -> same track revived');
});
})(typeof window !== 'undefined' ? window : globalThis);
