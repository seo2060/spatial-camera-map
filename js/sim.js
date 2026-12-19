/* Simulator for verification: a textured room rendered by a virtual camera on a scripted path,
   a gyroscope with noise, drift and latency, objects that move in and out of view, and a
   detector that reports what is truly visible (with noise and dropouts).
   Everything the app estimates can be compared with the truth kept here. */
(function (root) {
'use strict';
const T = root.THREE, { G } = root.SCM, DEG = Math.PI / 180;

function rng(seed) { let s = seed; return () => (s = (s * 16807) % 2147483647) / 2147483647; }
function canvasTex(w, h, draw, rep) {
  const c = document.createElement('canvas'); c.width = w; c.height = h;
  draw(c.getContext('2d'), w, h);
  const t = new T.CanvasTexture(c);
  t.anisotropy = 4;
  if (rep) { t.wrapS = t.wrapT = T.RepeatWrapping; t.repeat.set(rep[0], rep[1]); }
  return t;
}
function speckle(g, w, h, r, n, a) { for (let i = 0; i < n; i++) { g.fillStyle = `rgba(${r() < 0.5 ? '0,0,0' : '255,255,255'},${a * r()})`; g.fillRect(r() * w, r() * h, 1 + r() * 3, 1 + r() * 3); } }

/* camera path: [time s, x, z, yaw deg, pitch deg, phase of the segment that ends here] */
const PATH = [
  [0, 0, 0, 0, -14], [3, 0, 0, 0, -14, 'still'],
  [7, 0, 0, 45, -12, 'rotate'], [11, 0, 0, -35, -14, 'rotate'], [13, 0, 0, 0, -14, 'rotate'],
  [15, 0, 0, 0, -14, 'still'],
  [21, 0, -2.4, 0, -12, 'walk'], [23, 0, -2.4, 0, -12, 'still'],
  [27, 0, -2.4, -80, -10, 'rotate'], [33, 2.2, -2.8, -80, -10, 'walk'], [36, 2.2, -2.8, -80, -10, 'still'],
  [40, 2.2, -2.8, -170, -14, 'rotate'], [46, 2.5, -0.8, -170, -14, 'walk'], [49, 2.5, -0.8, -170, -14, 'still'],
];
const ease = u => u * u * (3 - 2 * u);

class Sim {
  constructor(o = {}) {
    // ?fov=N: the simulated lens differs from the 63 degrees the app assumes
    const fq = typeof location !== 'undefined' && /[?&]fov=([\d.]+)/.exec(location.search);
    this.W = 640; this.H = 480; this.camH = o.camH || 1.25; this.fovLong = (fq ? +fq[1] : 63) * DEG;
    this.duration = PATH[PATH.length - 1][0];
    this.canvas = document.createElement('canvas'); this.canvas.width = this.W; this.canvas.height = this.H;
    this.renderer = new T.WebGLRenderer({ canvas: this.canvas, antialias: true, preserveDrawingBuffer: true });
    this.renderer.setPixelRatio(1); this.renderer.setSize(this.W, this.H, false);
    const vfov = 2 * Math.atan(Math.tan(this.fovLong / 2) * this.H / this.W) / DEG;
    this.cam = new T.PerspectiveCamera(vfov, this.W / this.H, 0.05, 60);
    this.scene = new T.Scene(); this.scene.background = new T.Color(0xdfe3e6);
    this.scene.add(new T.AmbientLight(0xffffff, 0.75));
    const sun = new T.DirectionalLight(0xffffff, 0.5); sun.position.set(2, 5, 3); this.scene.add(sun);
    this.static = []; this.objects = [];
    this.build();
    this.t = 0; this.rand = rng(+((typeof location !== 'undefined' && /[?&]seed=(\d+)/.exec(location.search)) || [0, 99])[1]); this.hist = [];
    this.drift = 0.6 * DEG / 60; // gyroscope heading drift, rad per second
    this.step(0);
  }
  build() {
    const r = rng(7), S = this.scene;
    const wallTex = seed => canvasTex(1024, 512, (g, w, h) => {
      const q = rng(seed);
      g.fillStyle = '#d9d4c8'; g.fillRect(0, 0, w, h);
      speckle(g, w, h, q, 9000, 0.25);
      for (let i = 0; i < 14; i++) { // posters, frames, shelves with text lines
        const x = q() * w * 0.9, y = q() * h * 0.6 + 20, pw = 60 + q() * 160, ph = 50 + q() * 140;
        g.fillStyle = `hsl(${q() * 360},${30 + q() * 50}%,${25 + q() * 45}%)`; g.fillRect(x, y, pw, ph);
        g.strokeStyle = '#222'; g.lineWidth = 3; g.strokeRect(x, y, pw, ph);
        g.fillStyle = 'rgba(255,255,255,.8)';
        for (let k = 0; k < 6; k++) g.fillRect(x + 8, y + 10 + k * ph / 7, (pw - 16) * (0.3 + q() * 0.7), 3);
        g.beginPath(); g.arc(x + pw * q(), y + ph * q(), 6 + q() * 12, 0, 7); g.fillStyle = `hsl(${q() * 360},70%,50%)`; g.fill();
      }
      g.fillStyle = '#7b6f60'; g.fillRect(0, h - 26, w, 26);
    });
    // ?room=hard: a plain, nearly featureless floor, as in many real rooms
    const hard = typeof location !== 'undefined' && /[?&]room=hard\b/.test(location.search);
    const floorTex = hard ? canvasTex(512, 512, (g, w, h) => { g.fillStyle = '#b8b1a4'; g.fillRect(0, 0, w, h); speckle(g, w, h, rng(3), 4000, 0.05); }, [5, 5]) : canvasTex(1024, 1024, (g, w, h) => {
      const q = rng(3);
      for (let i = 0; i < 16; i++) { g.fillStyle = `hsl(28,${35 + q() * 15}%,${36 + q() * 14}%)`; g.fillRect(0, i * 64, w, 64); }
      g.strokeStyle = 'rgba(20,10,0,.55)'; g.lineWidth = 2;
      for (let i = 0; i < 16; i++) {
        g.beginPath(); g.moveTo(0, i * 64); g.lineTo(w, i * 64); g.stroke();
        const off = q() * w; g.beginPath(); g.moveTo(off, i * 64); g.lineTo(off, i * 64 + 64); g.stroke();
      }
      for (let i = 0; i < 260; i++) { g.fillStyle = `rgba(30,15,5,${0.2 + q() * 0.5})`; g.beginPath(); g.ellipse(q() * w, q() * h, 2 + q() * 7, 1 + q() * 3, 0, 0, 7); g.fill(); }
      speckle(g, w, h, q, 30000, 0.18);
    }, [5, 5]);
    const mat = (tex, rep) => new T.MeshLambertMaterial({ map: tex });
    const add = (geo, m, x, y, z, ry = 0) => { const o = new T.Mesh(geo, m); o.position.set(x, y, z); o.rotation.y = ry; S.add(o); this.static.push(o); return o; };
    // room 8 x 10 m, 2.8 m high
    add(new T.PlaneGeometry(8, 10), mat(floorTex), 0, 0, -2).rotation.x = -Math.PI / 2;
    add(new T.PlaneGeometry(10, 2.8), mat(wallTex(11)), -4, 1.4, -2, Math.PI / 2);
    add(new T.PlaneGeometry(10, 2.8), mat(wallTex(12)), 4, 1.4, -2, -Math.PI / 2);
    add(new T.PlaneGeometry(8, 2.8), mat(wallTex(13)), 0, 1.4, -7);
    add(new T.PlaneGeometry(8, 2.8), mat(wallTex(14)), 0, 1.4, 3, Math.PI);
    const ceil = add(new T.PlaneGeometry(8, 10), new T.MeshLambertMaterial({ color: 0xf2f2f0 }), 0, 2.8, -2); ceil.rotation.x = Math.PI / 2;
    const boxTex = (hue, seed) => canvasTex(256, 256, (g, w, h) => {
      const q = rng(seed); g.fillStyle = `hsl(${hue},35%,40%)`; g.fillRect(0, 0, w, h);
      speckle(g, w, h, q, 2500, 0.35); g.strokeStyle = 'rgba(0,0,0,.5)'; g.lineWidth = 4; g.strokeRect(2, 2, w - 4, h - 4);
      for (let i = 0; i < 5; i++) { g.fillStyle = `hsl(${hue + 40},40%,${30 + q() * 40}%)`; g.fillRect(q() * w, q() * h, 20 + q() * 60, 10 + q() * 30); }
    });
    add(new T.BoxGeometry(1.4, 0.75, 0.8), mat(boxTex(30, 21)), 2.4, 0.375, -4.6);          // table
    add(new T.BoxGeometry(0.45, 1.9, 1.4), mat(boxTex(200, 22)), -3.7, 0.95, -4.2);         // shelf
    add(new T.BoxGeometry(1.0, 0.9, 0.5), mat(boxTex(120, 23)), -2.6, 0.45, -6.7);          // cabinet
    add(new T.BoxGeometry(0.8, 1.2, 0.8), mat(boxTex(330, 24)), 3.4, 0.6, -1.2);            // box stack
    add(new T.BoxGeometry(1.8, 0.85, 0.9), mat(boxTex(260, 25)), -2.8, 0.425, 1.8);         // couch
    // objects the detector reports
    const suitcase = new T.Group();
    const sc = new T.Mesh(new T.BoxGeometry(0.44, 0.6, 0.24), mat(canvasTex(128, 128, (g, w, h) => {
      g.fillStyle = '#23272e'; g.fillRect(0, 0, w, h); g.strokeStyle = '#8a8f99'; g.lineWidth = 3; g.strokeRect(10, 10, w - 20, h - 20);
      g.beginPath(); g.moveTo(w / 2, 10); g.lineTo(w / 2, h - 10); g.stroke(); speckle(g, w, h, rng(5), 600, 0.3);
    })));
    sc.position.y = 0.3; suitcase.add(sc);
    const hd = new T.Mesh(new T.BoxGeometry(0.16, 0.06, 0.04), new T.MeshLambertMaterial({ color: 0x111111 })); hd.position.y = 0.63; suitcase.add(hd);
    suitcase.position.set(-0.9, 0, -2.6); S.add(suitcase);
    this.objects.push({ name: 'suitcase', cls: 'suitcase', g: suitcase, size: [0.44, 0.66, 0.24], cy: 0.33, update() {} });
    const chair = new T.Group(), cm = mat(boxTex(15, 31));
    const seat = new T.Mesh(new T.BoxGeometry(0.45, 0.06, 0.45), cm); seat.position.y = 0.45; chair.add(seat);
    const back = new T.Mesh(new T.BoxGeometry(0.45, 0.45, 0.05), cm); back.position.set(0, 0.7, 0.2); chair.add(back);
    for (const [x, z] of [[-0.19, -0.19], [0.19, -0.19], [-0.19, 0.19], [0.19, 0.19]]) { const l = new T.Mesh(new T.BoxGeometry(0.04, 0.45, 0.04), cm); l.position.set(x, 0.225, z); chair.add(l); }
    chair.position.set(1.4, 0, -2.2); chair.rotation.y = 0.5; S.add(chair);
    this.objects.push({ name: 'chair', cls: 'chair', g: chair, size: [0.5, 0.93, 0.5], cy: 0.46, update() {} });
    // a person walking across the room and out of view, pausing at each end
    const person = new T.Group();
    const shirt = mat(canvasTex(128, 128, (g, w, h) => { for (let i = 0; i < 8; i++) { g.fillStyle = i % 2 ? '#1d4e89' : '#e8eef5'; g.fillRect(0, i * 16, w, 16); } speckle(g, w, h, rng(8), 500, 0.3); }));
    const body = new T.Mesh(new T.CylinderGeometry(0.2, 0.17, 0.75, 20), shirt); body.position.y = 1.08; person.add(body);
    const legs = new T.Mesh(new T.CylinderGeometry(0.15, 0.12, 0.72, 16), new T.MeshLambertMaterial({ color: 0x2b2b33 })); legs.position.y = 0.36; person.add(legs);
    const head = new T.Mesh(new T.SphereGeometry(0.12, 20, 14), new T.MeshLambertMaterial({ color: 0xc58c64 })); head.position.y = 1.6; person.add(head);
    S.add(person);
    this.objects.push({ name: 'person', cls: 'person', g: person, size: [0.45, 1.72, 0.4], cy: 0.86, update(t) {
      const L = 6.4, v = 0.9, run = L / v, P = 2 * (run + 1.5), u = t % P;
      let x;
      if (u < 1.5) x = -3.2; else if (u < 1.5 + run) x = -3.2 + (u - 1.5) * v; else if (u < 3 + run) x = 3.2; else x = 3.2 - (u - 3 - run) * v;
      this.g.position.set(x, 0, -4.0);
    } });
    const ball = new T.Mesh(new T.SphereGeometry(0.13, 24, 16), mat(canvasTex(128, 64, (g, w, h) => { g.fillStyle = '#e63946'; g.fillRect(0, 0, w, h); g.fillStyle = '#fff'; for (let i = 0; i < 4; i++) g.fillRect(i * 32, 0, 10, h); })));
    S.add(ball);
    this.objects.push({ name: 'ball', cls: 'sports ball', g: ball, size: [0.26, 0.26, 0.26], cy: 0, update(t) {
      const P = 9, u = (t % P) / P, x = u < 0.5 ? -2.6 + u * 2 * 5.2 : 2.6 - (u - 0.5) * 2 * 5.2;
      this.g.position.set(x, 0.13, -1.6); this.g.rotation.z = -x / 0.13;
    } });
  }
  /* true camera pose and the phase (still / rotate / walk) at time t */
  truth(t) {
    let i = 1;
    while (i < PATH.length - 1 && PATH[i][0] < t) i++;
    const a = PATH[i - 1], b = PATH[i], u = ease(Math.min(1, Math.max(0, (t - a[0]) / (b[0] - a[0]))));
    const x = a[1] + (b[1] - a[1]) * u, z = a[2] + (b[2] - a[2]) * u;
    let yaw = (a[3] + (b[3] - a[3]) * u) * DEG, pitch = (a[4] + (b[4] - a[4]) * u) * DEG, y = this.camH;
    const phase = t >= this.duration ? 'still' : b[5];
    // a hand-held camera is never perfectly still: tremor of ~0.15 degrees and ~2 mm
    yaw += 0.0025 * Math.sin(t * 7.3) + 0.0015 * Math.sin(t * 13.1 + 1);
    pitch += 0.002 * Math.sin(t * 8.9 + 2) + 0.001 * Math.sin(t * 17.7);
    const roll = 0.003 * Math.sin(t * 5.1);
    let ox = 0.002 * Math.sin(t * 6.1), oy = 0.002 * Math.sin(t * 4.7 + 1);
    if (phase === 'walk') { oy += 0.012 * Math.sin(t * 2 * Math.PI * 1.8); ox += 0.008 * Math.sin(t * Math.PI * 1.8); }
    return { C: [x + ox, y + oy, z], q: G.qYXZ(pitch, yaw, roll), phase };
  }
  step(dt) {
    this.t += dt;
    const p = this.truth(this.t);
    this.pose = p;
    this.hist.push({ t: this.t, q: p.q });
    if (this.hist.length > 10) this.hist.shift();
    this.cam.position.set(p.C[0], p.C[1], p.C[2]);
    this.cam.quaternion.set(p.q[0], p.q[1], p.q[2], p.q[3]);
    for (const o of this.objects) o.update(this.t);
    this.renderer.render(this.scene, this.cam);
  }
  /* gyroscope / orientation sensor: one frame late, slow heading drift, small noise */
  imu() {
    const h = this.hist.length > 1 ? this.hist[this.hist.length - 2] : this.hist[0];
    const n = () => (this.rand() - 0.5) * 2 * 0.12 * DEG;
    return G.qNorm(G.qMul(G.qMul(G.qAxisAngle([0, 1, 0], this.drift * this.t), h.q), G.qExp([n(), n(), n()])));
  }
  /* where an object truly is, and its image box (pixels of the W x H frame) */
  objectTruth(o) {
    o.g.updateMatrixWorld();
    const c = [o.g.position.x, o.cy || o.g.position.y, o.g.position.z];
    const hw = o.size[0] / 2, hh = o.size[1] / 2, hd = o.size[2] / 2, pts = [];
    const K = G.intrinsics(this.W, this.H, this.fovLong);
    let behind = 0;
    for (const sx of [-1, 1]) for (const sy of [-1, 1]) for (const sz of [-1, 1]) {
      const p = G.project(K, this.pose, [c[0] + sx * hw, c[1] + sy * hh, c[2] + sz * hd]);
      if (!p) behind++; else pts.push(p);
    }
    if (behind) return { c, visible: 0 };
    const xs = pts.map(p => p[0]), ys = pts.map(p => p[1]);
    const b = { x0: Math.min(...xs), y0: Math.min(...ys), x1: Math.max(...xs), y1: Math.max(...ys) };
    const cl = { x0: Math.max(0, b.x0), y0: Math.max(0, b.y0), x1: Math.min(this.W, b.x1), y1: Math.min(this.H, b.y1) };
    const area = (b.x1 - b.x0) * (b.y1 - b.y0), vis = cl.x1 > cl.x0 && cl.y1 > cl.y0 ? (cl.x1 - cl.x0) * (cl.y1 - cl.y0) / area : 0;
    // hidden behind furniture?
    let occluded = false;
    if (vis > 0) {
      const C = this.pose.C, d = G.unit(G.sub(c, C)), ray = new T.Raycaster(new T.Vector3(...C), new T.Vector3(...d), 0.05, G.dist(c, C) - 0.25);
      occluded = ray.intersectObjects(this.static, false).length > 0;
    }
    return { c, box: cl, visible: occluded ? 0 : vis };
  }
  /* detector: what is visible, with box noise and missed detections */
  detections() {
    const out = [];
    for (const o of this.objects) {
      const tr = this.objectTruth(o);
      if (tr.visible < 0.3 || this.rand() < 0.08) continue;
      const b = tr.box, w = b.x1 - b.x0, h = b.y1 - b.y0, j = () => (this.rand() - 0.5) * 0.06;
      if (w < 8 || h < 8) continue;
      out.push({ cls: o.cls, score: 0.6 + this.rand() * 0.35, bbox: [b.x0 + j() * w, b.y0 + j() * h, w * (1 + j()), h * (1 + j())] });
    }
    return out;
  }
  /* distance from C along unit direction d to the first static surface (for checking mapped points) */
  surfaceDistance(C, d) {
    const hit = new T.Raycaster(new T.Vector3(...C), new T.Vector3(...d), 0.05, 30).intersectObjects(this.static.concat(this.objects.filter(o => o.name === 'suitcase' || o.name === 'chair').map(o => o.g)), true)[0];
    return hit ? hit.distance : null;
  }
}
Sim.PATH = PATH;
root.SCM.Sim = Sim;
})(typeof window !== 'undefined' ? window : globalThis);
