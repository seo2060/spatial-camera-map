/* Spatial camera map: perception pipeline modelled on self-driving cars.
   sensors (camera + gyroscope) -> ego pose (visual-inertial odometry) -> mapping (triangulated points,
   observed space cells) -> objects (detection, 3D placement, Kalman tracking, outline corner points) -> display.
   The red sphere is always the estimated camera position; nothing but the sensors moves it. */
{
const $ = id => document.getElementById(id);
const T = THREE, { G, V, Seg, Tracker, Odometry, Sim } = window.SCM;
const DEG = Math.PI / 180;
const v3 = a => new T.Vector3(a[0], a[1], a[2]);

/* ---------- constants ---------- */
const PW = 320;                 // processing width
const CELL = 2, MAX_CELLS = 900, OCC_MIN = 6;
const MAXP = 60000, MAXL = 60000;
const C_OBJ = 0x5ad1ff, C_MOV = 0xff8a3d, C_RED = 0xff3b3b;
const KO = { person: '사람', chair: '의자', couch: '소파', bed: '침대', 'dining table': '테이블', tv: 'TV', laptop: '노트북', keyboard: '키보드',
  mouse: '마우스', 'cell phone': '휴대폰', cup: '컵', bottle: '병', book: '책', clock: '시계', 'potted plant': '화분', dog: '개', cat: '고양이',
  car: '자동차', bicycle: '자전거', backpack: '가방', handbag: '핸드백', remote: '리모컨', vase: '꽃병', refrigerator: '냉장고', sink: '싱크대',
  microwave: '전자레인지', oven: '오븐', umbrella: '우산', bench: '벤치', 'teddy bear': '곰인형', scissors: '가위', bowl: '그릇', suitcase: '여행가방',
  'sports ball': '공', moving: '움직이는 물체', toilet: '변기', 'wine glass': '와인잔', banana: '바나나', apple: '사과', orange: '오렌지' };
/* typical [width, height] in metres: monocular distance from apparent size, as driving stacks do */
const PRIOR = { person: [0.5, 1.7], chair: [0.5, 0.9], couch: [1.8, 0.85], bed: [1.6, 0.6], 'dining table': [1.2, 0.75], tv: [0.9, 0.55],
  laptop: [0.33, 0.23], keyboard: [0.44, 0.04], mouse: [0.06, 0.04], 'cell phone': [0.075, 0.15], cup: [0.08, 0.1], bottle: [0.08, 0.25],
  book: [0.16, 0.23], clock: [0.3, 0.3], 'potted plant': [0.35, 0.5], dog: [0.6, 0.55], cat: [0.4, 0.3], backpack: [0.32, 0.45],
  handbag: [0.32, 0.25], suitcase: [0.44, 0.66], 'sports ball': [0.22, 0.22], vase: [0.15, 0.3], bowl: [0.16, 0.07], remote: [0.05, 0.17],
  refrigerator: [0.7, 1.75], microwave: [0.5, 0.3], bicycle: [1.7, 1.0], car: [4.4, 1.5], bench: [1.5, 0.8], 'teddy bear': [0.3, 0.35], 'wine glass': [0.08, 0.2] };

/* ---------- state ---------- */
const S = { mode: null, paused: false, follow: true, camH: 1.2 };
const odo = new Odometry({ camH: S.camH });
let tracker = new Tracker();
let sim = null, metrics = null;

/* ---------- renderer & scene ---------- */
const canvas = $('gl');
const renderer = new T.WebGLRenderer({ canvas, antialias: true });
renderer.setPixelRatio(Math.min(devicePixelRatio || 1, 2));
const scene = new T.Scene();
scene.background = new T.Color(0x0b0d10);
scene.fog = new T.Fog(0x0b0d10, 18, 50);
const view = new T.PerspectiveCamera(60, 1, 0.05, 300);
const controls = new T.OrbitControls(view, canvas);
controls.enableDamping = true; controls.dampingFactor = 0.09;
controls.addEventListener('start', () => setFollow(false)); // the viewer's own camera only; never the Current Position
function resize() { renderer.setSize(innerWidth, innerHeight, false); view.aspect = innerWidth / innerHeight; view.updateProjectionMatrix(); }
addEventListener('resize', resize); resize();

[[1, 0, 0, 0xff6b6b], [0, 1, 0, 0x7be0a8], [0, 0, 1, 0x7fb0ff]].forEach(([x, y, z, c]) => scene.add(new T.ArrowHelper(new T.Vector3(x, y, z), new T.Vector3(), 0.6, c, 0.09, 0.045)));

/* ---------- space cells (occupancy grid): created where the camera has observed space ---------- */
function linesGeo(segs) {
  const p = [], c = [];
  for (const [a, b, k] of segs) { p.push(...a, ...b); c.push(k, k, k, k, k, k); }
  const g = new T.BufferGeometry();
  g.setAttribute('position', new T.Float32BufferAttribute(p, 3)); g.setAttribute('color', new T.Float32BufferAttribute(c, 3));
  return g;
}
const floorSegs = [];
for (let i = 0; i <= 4; i++) { const a = i / 4 * CELL, k = (i === 0 || i === 4) ? 0.5 : 0.24; floorSegs.push([[a, 0, 0], [a, 0, CELL], k], [[0, 0, a], [CELL, 0, a], k]); }
const frameSegs = floorSegs.slice();
for (const [x, z] of [[0, 0], [CELL, 0], [0, CELL], [CELL, CELL]]) frameSegs.push([[x, 0, z], [x, CELL, z], 0.34]);
const tp = [[0, 0], [CELL, 0], [CELL, CELL], [0, CELL], [0, 0]];
for (let i = 0; i < 4; i++) frameSegs.push([[tp[i][0], CELL, tp[i][1]], [tp[i + 1][0], CELL, tp[i + 1][1]], 0.2]);
const geoFree = linesGeo(floorSegs), geoOcc = linesGeo(frameSegs);
const cellMat = new T.LineBasicMaterial({ vertexColors: true, transparent: true, opacity: 0.75, depthWrite: false });
const FLASH = new T.Color(0x9fe8ff);
const cells = new Map(), spawning = [], cellGroup = new T.Group();
scene.add(cellGroup);
function cellAt(x, z, now) {
  const ix = Math.floor(x / CELL), iz = Math.floor(z / CELL), k = ix + ',' + iz;
  let c = cells.get(k);
  if (!c && cells.size < MAX_CELLS) {
    const m = new T.LineBasicMaterial({ vertexColors: true, transparent: true, opacity: 0, color: FLASH, depthWrite: false });
    const o = new T.LineSegments(geoFree, m);
    o.position.set(ix * CELL, 0, iz * CELL);
    cellGroup.add(o);
    c = { o, n: 0, occ: false };
    cells.set(k, c);
    spawning.push({ o, born: now });
  }
  return c;
}
function animateCells(now) {
  for (let i = spawning.length - 1; i >= 0; i--) {
    const s = spawning[i], k = Math.min(1, (now - s.born) / 700), e = 1 - (1 - k) ** 3;
    s.o.scale.y = Math.max(0.001, e);
    s.o.material.opacity = 0.75 * e;
    s.o.material.color.setRGB(1, 1, 1).lerp(FLASH, 1 - k);
    if (k >= 1) { s.o.material.dispose(); s.o.material = cellMat; spawning.splice(i, 1); }
  }
}
/* the ray from the camera to a mapped point crosses observed free space and ends in occupied space */
function observeRay(C, X, wall) {
  const now = performance.now(), d = G.dist(C, X), n = Math.max(1, Math.ceil(d / 0.7));
  for (let i = 0; i <= n; i++) { const u = i / n; cellAt(C[0] + (X[0] - C[0]) * u, C[2] + (X[2] - C[2]) * u, now); }
  if (wall) {
    const c = cellAt(X[0], X[2], now);
    if (c && ++c.n >= OCC_MIN && !c.occ) { c.occ = true; c.o.geometry = geoOcc; c.o.scale.y = 0.001; spawning.push({ o: c.o, born: now }); if (c.o.material === cellMat) c.o.material = new T.LineBasicMaterial({ vertexColors: true, transparent: true, opacity: 0, color: FLASH, depthWrite: false }); }
  }
}

/* ---------- map: triangulated points + thin lines between neighbours ---------- */
const pPos = new Float32Array(MAXP * 3), pCol = new Float32Array(MAXP * 3);
const pGeo = new T.BufferGeometry();
pGeo.setAttribute('position', new T.BufferAttribute(pPos, 3).setUsage(T.DynamicDrawUsage));
pGeo.setAttribute('color', new T.BufferAttribute(pCol, 3).setUsage(T.DynamicDrawUsage));
pGeo.setDrawRange(0, 0);
const points = new T.Points(pGeo, new T.PointsMaterial({ size: 0.03, vertexColors: true, transparent: true, opacity: 0.95, depthWrite: false }));
points.frustumCulled = false; scene.add(points);
const lPos = new Float32Array(MAXL * 6), lCol = new Float32Array(MAXL * 6);
const lGeo = new T.BufferGeometry();
lGeo.setAttribute('position', new T.BufferAttribute(lPos, 3).setUsage(T.DynamicDrawUsage));
lGeo.setAttribute('color', new T.BufferAttribute(lCol, 3).setUsage(T.DynamicDrawUsage));
lGeo.setDrawRange(0, 0);
const lines = new T.LineSegments(lGeo, new T.LineBasicMaterial({ vertexColors: true, transparent: true, opacity: 0.4, depthWrite: false }));
lines.frustumCulled = false; scene.add(lines);
let pN = 0, lN = 0;
const slotOf = new Map(), linesOf = new Map(), lineSet = new Set();
let cloudDirty = false;
function lift(c) { return [c[0] * 0.75 + 0.25, c[1] * 0.75 + 0.25, c[2] * 0.75 + 0.25]; }
function addPoint(m) {
  if (pN >= MAXP) return;
  const i = pN++;
  slotOf.set(m.id, i);
  pPos.set(m.X, i * 3); pCol.set(lift(m.col), i * 3);
  cloudDirty = true;
}
function movePoint(id, X) {
  const i = slotOf.get(id);
  if (i === undefined) return;
  pPos.set(X, i * 3);
  for (const l of linesOf.get(id) || []) lPos.set(X, l.slot * 6 + (l.end ? 3 : 0));
  cloudDirty = true;
}
function addLine(a, b) {
  const k = a < b ? a + '|' + b : b + '|' + a;
  if (lineSet.has(k) || lN >= MAXL) return;
  const ia = slotOf.get(a), ib = slotOf.get(b);
  if (ia === undefined || ib === undefined) return;
  lineSet.add(k);
  const s = lN++;
  lPos.set(pPos.subarray(ia * 3, ia * 3 + 3), s * 6); lPos.set(pPos.subarray(ib * 3, ib * 3 + 3), s * 6 + 3);
  for (let j = 0; j < 3; j++) { const c = (pCol[ia * 3 + j] + pCol[ib * 3 + j]) / 2; lCol[s * 6 + j] = c; lCol[s * 6 + 3 + j] = c; }
  if (!linesOf.has(a)) linesOf.set(a, []); if (!linesOf.has(b)) linesOf.set(b, []);
  linesOf.get(a).push({ slot: s, end: 0 }); linesOf.get(b).push({ slot: s, end: 1 });
  cloudDirty = true;
}
function flushCloud() {
  if (!cloudDirty) return;
  pGeo.attributes.position.needsUpdate = pGeo.attributes.color.needsUpdate = true; pGeo.setDrawRange(0, pN);
  lGeo.attributes.position.needsUpdate = lGeo.attributes.color.needsUpdate = true; lGeo.setDrawRange(0, lN * 2);
  cloudDirty = false;
}

/* ---------- the camera: red sphere, view pyramid, path ---------- */
const marker = new T.Mesh(new T.SphereGeometry(0.06, 20, 14), new T.MeshBasicMaterial({ color: C_RED }));
scene.add(marker);
const halo = new T.Mesh(new T.RingGeometry(0.09, 0.1, 40), new T.MeshBasicMaterial({ color: C_RED, transparent: true, opacity: 0.5, side: T.DoubleSide }));
halo.rotation.x = -Math.PI / 2; scene.add(halo);
const rig = new T.Group(); scene.add(rig);
const frustum = new T.LineSegments(new T.BufferGeometry(), new T.LineBasicMaterial({ color: 0xffffff, transparent: true, opacity: 0.75 }));
rig.add(frustum);
function buildFrustum(K) {
  const d = 0.4, x = K.w / 2 / K.f * d, y = K.h / 2 / K.f * d, p = [], c = [[-x, -y], [x, -y], [x, y], [-x, y]];
  for (let i = 0; i < 4; i++) { p.push(0, 0, 0, c[i][0], c[i][1], -d); p.push(c[i][0], c[i][1], -d, c[(i + 1) % 4][0], c[(i + 1) % 4][1], -d); }
  p.push(-x * 0.35, y * 1.15, -d, 0, y * 1.5, -d, 0, y * 1.5, -d, x * 0.35, y * 1.15, -d);
  frustum.geometry.dispose();
  frustum.geometry = new T.BufferGeometry().setAttribute('position', new T.Float32BufferAttribute(p, 3));
}
const stem = new T.Line(new T.BufferGeometry().setFromPoints([new T.Vector3(), new T.Vector3()]), new T.LineDashedMaterial({ color: C_RED, dashSize: 0.06, gapSize: 0.05, transparent: true, opacity: 0.6 }));
scene.add(stem);
function makeTrail(color, opacity) {
  const pos = new Float32Array(20000 * 3), g = new T.BufferGeometry().setAttribute('position', new T.BufferAttribute(pos, 3).setUsage(T.DynamicDrawUsage));
  g.setDrawRange(0, 0);
  const line = new T.Line(g, new T.LineBasicMaterial({ color, transparent: true, opacity }));
  line.frustumCulled = false; scene.add(line);
  return { line, pos, n: 0, last: null };
}
const trail = makeTrail(0xff7070, 0.7), gtTrail = makeTrail(0x7be0a8, 0.8);
function pushTrail(tr, C) {
  if (tr.last && G.dist(tr.last, C) < 0.02) return;
  if (tr.n >= 20000) return;
  tr.last = C.slice(); tr.pos.set([C[0], 0.01, C[2]], tr.n * 3); tr.n++;
  tr.line.geometry.setDrawRange(0, tr.n); tr.line.geometry.attributes.position.needsUpdate = true;
}
const gtCam = new T.Mesh(new T.SphereGeometry(0.035, 12, 8), new T.MeshBasicMaterial({ color: 0x7be0a8 }));
gtCam.visible = false; scene.add(gtCam);

/* ---------- objects: vector outline (corner points joined by thin lines, front and back), label, vector, motion arrow ---------- */
const labelsEl = $('labels');
const cropCv = document.createElement('canvas'); cropCv.width = cropCv.height = 64;
const cropCx = cropCv.getContext('2d', { willReadFrequently: true });
const BOX = [[0, 0], [1, 0], [1, 1], [0, 1]]; // outline used until the object's own outline is known
function makeVis(t) {
  const edges = new T.LineSegments(new T.BufferGeometry(), new T.LineBasicMaterial({ color: C_OBJ, transparent: true }));
  const verts = new T.Points(new T.BufferGeometry(), new T.PointsMaterial({ color: C_OBJ, size: 0.035, transparent: true, depthWrite: false }));
  const g = new T.Group(); g.add(edges, verts);
  const drop = new T.Line(new T.BufferGeometry().setFromPoints([new T.Vector3(), new T.Vector3()]), new T.LineBasicMaterial({ color: C_OBJ, transparent: true, opacity: 0.5 }));
  const vec = new T.Line(new T.BufferGeometry().setFromPoints([new T.Vector3(), new T.Vector3()]), new T.LineDashedMaterial({ color: C_OBJ, dashSize: 0.08, gapSize: 0.06, transparent: true, opacity: 0.5 }));
  const arrow = new T.ArrowHelper(new T.Vector3(1, 0, 0), new T.Vector3(), 0.5, C_MOV, 0.12, 0.07);
  arrow.line.material.transparent = arrow.cone.material.transparent = true;
  for (const o of [drop, vec, edges, verts]) o.frustumCulled = false;
  scene.add(g, drop, vec, arrow);
  const el = document.createElement('div'); el.className = 'tag'; labelsEl.appendChild(el);
  t.vis = { g, edges, verts, drop, vec, arrow, el, poly: null };
  setOutline(t, BOX);
}
function dropVis(t) {
  const v = t.vis; if (!v) return;
  scene.remove(v.g, v.drop, v.vec, v.arrow);
  for (const o of [v.edges, v.verts, v.drop, v.vec]) { o.geometry.dispose(); o.material.dispose(); }
  v.el.remove(); t.vis = null;
}
/* the outline's corner points on the object's front and back faces, joined around the outline and front to back */
function setOutline(t, poly) {
  const v = t.vis, n = poly.length;
  const depth = Math.min(0.8, Math.max(0.08, Math.min(t.size[0], t.size[1]) * 0.6)); // thickness, metres
  v.depth = depth; v.poly = poly;
  const P = (k, z) => [poly[k][0] - 0.5, 0.5 - poly[k][1], z];
  const seg = [], pts = [];
  for (let k = 0; k < n; k++) {
    const j = (k + 1) % n;
    seg.push(...P(k, 0.5), ...P(j, 0.5), ...P(k, -0.5), ...P(j, -0.5), ...P(k, 0.5), ...P(k, -0.5));
    pts.push(...P(k, 0.5), ...P(k, -0.5));
  }
  v.edges.geometry.dispose(); v.edges.geometry = new T.BufferGeometry(); v.edges.geometry.setAttribute('position', new T.Float32BufferAttribute(seg, 3));
  v.verts.geometry.dispose(); v.verts.geometry = new T.BufferGeometry(); v.verts.geometry.setAttribute('position', new T.Float32BufferAttribute(pts, 3));
}
function applyShape(t) {
  if (t.shape.poly && t.shape.poly.length >= 3) setOutline(t, t.shape.poly);
  t.shapeNew = false;
}
function shapeFor(src, box, scale, K) {
  const sx = box.x * scale, sy = box.y * scale, sw = Math.max(2, box.w * scale), sh = Math.max(2, box.h * scale);
  cropCx.clearRect(0, 0, 64, 64);
  cropCx.drawImage(src, sx, sy, sw, sh, 0, 0, 64, 64);
  const rgba = cropCx.getImageData(0, 0, 64, 64).data;
  const edge = { l: box.x < 3, r: box.x + box.w > K.w - 3, t: box.y < 3, b: box.y + box.h > K.h - 3 };
  const s = Seg.segment(rgba, 64, 64, edge);
  s.poly = s.ok ? Seg.outline(s.mask, 64, 64) : null; // corner points of the object's own outline
  return s;
}
const _p = new T.Vector3(), _q = new T.Vector3();
function drawObjects() {
  const C = odo.pose.C;
  let n = 0;
  for (const t of tracker.tracks) {
    if (t.state === 'tentative') continue;
    if (!t.vis) makeVis(t);
    const v = t.vis;
    if (t.shape && t.shapeNew && t.state === 'tracked') applyShape(t);
    const X = Tracker.drawPos(t), live = t.state === 'tracked', col = t.moving ? C_MOV : C_OBJ;
    if (live) n++;
    if (live) { v.g.position.set(X[0], X[1], X[2]); v.g.scale.set(t.size[0], t.size[1], v.depth); v.g.lookAt(t.from[0], t.from[1], t.from[2]); }
    v.edges.material.opacity = t.alpha; v.edges.material.color.setHex(col);
    v.verts.material.opacity = Math.min(1, t.alpha * 1.4); v.verts.material.color.setHex(col);
    const d = v.drop.geometry.attributes.position;
    d.setXYZ(0, X[0], X[1] - t.size[1] / 2, X[2]); d.setXYZ(1, X[0], 0, X[2]); d.needsUpdate = true;
    v.drop.material.opacity = 0.5 * t.alpha; v.drop.material.color.setHex(col);
    v.vec.visible = live;
    if (live) {
      const a = v.vec.geometry.attributes.position;
      a.setXYZ(0, C[0], C[1], C[2]); a.setXYZ(1, X[0], X[1], X[2]); a.needsUpdate = true;
      v.vec.computeLineDistances(); v.vec.material.color.setHex(col);
    }
    const sp = Math.hypot(t.kf.v[0], t.kf.v[2]);
    v.arrow.visible = live && t.moving && sp > 0.2;
    if (v.arrow.visible) {
      v.arrow.position.set(X[0], X[1], X[2]);
      v.arrow.setDirection(_q.set(t.kf.v[0], 0, t.kf.v[2]).normalize());
      v.arrow.setLength(Math.min(1.4, Math.max(0.25, sp * 0.8)), 0.12, 0.07);
    }
    const txt = (live ? '' : '마지막 위치 · ') + (KO[t.cls] || t.cls) + (t.src !== 'motion' ? ' ' + Math.round(t.score * 100) + '%' : '') + ' · ' + G.dist(X, C).toFixed(1) + 'm';
    if (v.el.textContent !== txt) v.el.textContent = txt;
    v.el.className = 'tag' + (t.moving ? ' mov' : '') + (live ? '' : ' lost');
    v.el.style.opacity = live ? 1 : t.alpha / Tracker.HOLD_ALPHA * 0.75;
    placeLabel(v.el, _p.set(X[0], X[1] + t.size[1] / 2 + 0.05, X[2]), 0);
  }
  return n;
}

/* ---------- labels pinned to 3D points ---------- */
const _s = new T.Vector3();
function placeLabel(el, p, lift) {
  _s.copy(p).project(view);
  if (_s.z > 1 || _s.z < -1) { el.style.display = 'none'; return; }
  el.style.display = '';
  el.style.transform = `translate(${Math.round((_s.x + 1) / 2 * innerWidth)}px,${Math.round((1 - _s.y) / 2 * innerHeight)}px) translate(-50%,calc(-100% - ${lift}px))`;
}

/* ---------- object detector ---------- */
let det = null, detBusy = false, lastDet = 0;
const pendingDets = [];
function loadScript(src) { return new Promise((ok, no) => { const s = document.createElement('script'); s.src = src; s.onload = ok; s.onerror = no; document.head.appendChild(s); }); }
async function loadDetector() {
  if (det || loadDetector.started) return;
  const cfg = window.DETECTOR === undefined ? { tf: 'lib/tf.min.js', coco: 'lib/coco-ssd.min.js', model: 'model/model.json' } : window.DETECTOR;
  if (!cfg || /[?&]nodet\b/.test(location.search)) { $('stDet').textContent = '움직임 감지만 사용'; return; }
  loadDetector.started = true;
  $('stDet').textContent = '모델 불러오는 중…';
  try {
    await loadScript(cfg.tf); await loadScript(cfg.coco);
    try { await tf.setBackend('webgl'); } catch (e) { }
    await tf.ready();
    det = await cocoSsd.load({ base: 'lite_mobilenet_v2', modelUrl: new URL(cfg.model, location.href).href });
    $('stDet').textContent = '사물(COCO-SSD) + 움직임';
  } catch (e) { console.warn(e); $('stDet').textContent = '움직임 감지만 사용'; }
}
function runDetector(src, sw, sh) {
  if (!det || detBusy || performance.now() - lastDet < 250) return;
  detBusy = true; lastDet = performance.now();
  det.detect(src, 10, 0.5).then(r => { pendingDets.push({ list: r, sw, sh }); }).catch(e => console.warn(e)).finally(() => { detBusy = false; });
}

/* ---------- 3D placement of a detection (box in processing pixels) ---------- */
const median = a => a.slice().sort((p, q) => p - q)[a.length >> 1];
function estimate(d) {
  const K = odo.K, pose = odo.pose, C = pose.C, b = d.box;
  const dC = G.rayWorld(K, pose.q, b.x + b.w / 2, b.y + b.h / 2);
  const edge = { l: b.x < 3, r: b.x + b.w > K.w - 3, t: b.y < 3, b: b.y + b.h > K.h - 3 };
  let num = 0, den = 0;
  const add = (D, w) => { if (D > 0.25 && D < 15) { num += Math.log(D) * w; den += w; } };
  if (d.src !== 'motion') { const ds = odo.depthsInBox(b); if (ds.length >= 4) add(median(ds), 3); }
  if (!edge.b) { // where the object stands on the floor (only when the contact point is clearly below the horizon)
    const dB = G.rayWorld(K, pose.q, b.x + b.w / 2, b.y + b.h), s = G.hitFloor(C, dB, 0);
    if (s > 0 && dB[1] < -0.09) add(G.dist(G.add(C, G.scale(dB, s)), C), 2);
  }
  const pr = PRIOR[d.cls];
  if (pr) { if (!edge.t && !edge.b) add(pr[1] * K.f / b.h, 1); else if (!edge.l && !edge.r) add(pr[0] * K.f / b.w, 1); }
  if (!den) return null; // range unknown: the object is not placed rather than guessed
  const D = Math.exp(num / den), s = 0.07 * D + 0.04;
  if (d.src === 'motion' && D > 8) return null;
  return Object.assign(d, { X: G.add(C, G.scale(dC, D)), size: [b.w / K.f * D, b.h / K.f * D], sig: [s, s, s], from: C.slice() });
}
function inView(t) {
  const K = odo.K, X = Tracker.drawPos(t), p = G.project(K, odo.pose, X);
  if (!p || p[2] < 0.15) return false;
  const hw = t.size[0] / 2 * K.f / p[2] * 0.5, hh = t.size[1] / 2 * K.f / p[2] * 0.5;
  return p[0] > -hw && p[0] < K.w + hw && p[1] > -hh && p[1] < K.h + hh;
}

/* ---------- frame processing ---------- */
const pc = document.createElement('canvas'), px = pc.getContext('2d', { willReadFrequently: true });
let PH = 0, gray = null, procN = 0, procT = performance.now(), procFps = 0;
function processFrame(src, sw, sh, now, imuQ, gt) {
  const ph = Math.round(PW * sh / sw);
  if (ph !== PH) { PH = ph; pc.width = PW; pc.height = PH; gray = new Float32Array(PW * PH); odo.setSize(PW, PH); buildFrustum(odo.K); sizeOverlay(sw, sh); }
  px.drawImage(src, 0, 0, PW, PH);
  const rgba = px.getImageData(0, 0, PW, PH).data;
  V.toGray(rgba, PW * PH, gray);
  const r = odo.step(gray, rgba, imuQ);
  if (r.recal) clearCloud(); // the lens model changed a lot: the map is rebuilt with the corrected lens
  if (S.mode === 'camera' && odo.calibrated && !odo.fovSaved) { try { localStorage.setItem(FOV_KEY, String(odo.fov)); } catch (e) { } odo.fovSaved = true; }
  // map
  const vis = odo.tracks.filter(t => t.mapped && !t.dyn && t.lm);
  for (const m of r.mapped) {
    addPoint(m);
    observeRay(odo.pose.C, m.X, m.X[1] > 0.15);
    // feature points are corners of outlines: join two of them only where an image outline runs between them
    const near = vis.filter(t => t.id !== m.id).map(t => ({ t, d: Math.hypot(t.x - m.x, t.y - m.y) })).filter(o => o.d > 3 && o.d < 48).sort((a, b) => a.d - b.d);
    let joined = 0;
    for (const o of near) {
      if (joined >= 3) break;
      if (G.dist(o.t.lm.X, m.X) > 0.7) continue;
      if (V.edgeSupport(gray, PW, PH, m.x, m.y, o.t.x, o.t.y) >= 0.8) { addLine(m.id, o.t.id); joined++; }
    }
  }
  for (const u of r.updated) movePoint(u.id, u.X);
  cellAt(odo.pose.C[0], odo.pose.C[2], performance.now());
  // detections
  const scale = sw / PW, dets = [];
  for (const b of r.boxes) dets.push({ cls: 'moving', label: 'moving', src: 'motion', box: b, score: 1 });
  while (pendingDets.length) {
    const p = pendingDets.shift(), k = PW / p.sw;
    for (const o of p.list) dets.push({ cls: o.class, label: o.class, src: p.src || 'coco', score: o.score, box: { x: o.bbox[0] * k, y: o.bbox[1] * k, w: o.bbox[2] * k, h: o.bbox[3] * k }, wantShape: true });
  }
  // a motion blob inside a recognised object is part of that object, not a second one
  const labelled = tracker.tracks.filter(t => t.src !== 'motion' && t.state === 'tracked' && now - t.seen < 700);
  const known = dets.filter(d => d.src !== 'motion').map(d => d.box);
  const inside = (a, k) => Math.max(0, Math.min(a.x + a.w, k.x + k.w) - Math.max(a.x, k.x)) * Math.max(0, Math.min(a.y + a.h, k.y + k.h) - Math.max(a.y, k.y)) / (a.w * a.h);
  const placed = [];
  for (const d of dets) {
    if (d.src === 'motion') {
      const owner = labelled.find(t => inside(d.box, t.box) > 0.3);
      if (owner) { owner.movingUntil = now + 700; continue; } // it is that object moving
      if (known.some(k => inside(d.box, k) > 0.3)) continue;
    }
    if (!estimate(d)) continue;
    if (d.wantShape || procN % 4 === 0) d.shape = shapeFor(src, d.box, scale, odo.K);
    placed.push(d);
  }
  tracker.update(now, placed);
  const gone = tracker.tick(now, inView);
  for (const t of gone) dropVis(t);
  if (metrics) metrics.frame(r, gt, now);
  // stats
  procN++;
  const wall = performance.now();
  if (wall - procT > 500) { procFps = Math.round(procN * 1000 / (wall - procT)); procN = 0; procT = wall; }
  $('stPose').textContent = r.ok ? (r.still ? '정지 (위치 고정)' : '이동 추정 중') + ` · 점 ${r.inliers}` : (odo.tracks.length ? '공간 측정 중 (회전만 반영)' : '특징점 찾는 중');
  lastResult = r;
}
let lastResult = null;

/* ---------- simulation metrics: estimate vs. truth ---------- */
class Metrics {
  constructor() { this.n = 0; this.se = 0; this.rse = 0; this.phase = null; this.start = null; this.still = 0; this.rot = 0; this.depth = []; this.obj = []; this.vis = {}; this.lat = []; this.ev = 0; this.hold = []; this.fade = []; this.done = false; }
  frame(r, gt, now) {
    const C = odo.pose.C, e = G.dist(C, gt.C);
    this.n++; this.se += e * e; this.rse += G.qAngle(odo.pose.q, gt.q) ** 2;
    if (gt.phase !== this.phase) { this.phase = gt.phase; this.start = C.slice(); this.gstart = gt.C.slice(); }
    const disp = G.dist(C, this.start);
    if (gt.phase === 'still') this.still = Math.max(this.still, disp);
    if (gt.phase === 'rotate') this.rot = Math.max(this.rot, Math.abs(disp - G.dist(gt.C, this.gstart)));
    this.cur = e;
    (window.__trace = window.__trace || []).push({ t: +(now / 1000).toFixed(3), ph: gt.phase, gt: gt.C.map(v => +v.toFixed(3)), est: C.map(v => +v.toFixed(3)),
      rot: +(G.qAngle(odo.pose.q, gt.q) / DEG).toFixed(2), ok: r.ok, inl: r.inliers, sig: Number.isFinite(r.sigmaC) ? +r.sigmaC.toFixed(4) : -1,
      nT: r.nTracks, nLm: r.nLm, still: r.still, boot: r.bootstrapped ? 1 : 0, dbg: odo.dbg,
      rerr: (() => { const d = G.qMul(odo.pose.q, G.qConj(gt.q)), s = d[3] < 0 ? -2 : 2; return [d[0] * s, d[1] * s, d[2] * s].map(v => +(v / DEG).toFixed(2)); })(),
      cerr: (() => { const d = G.qMul(odo.qc, G.qConj(gt.q)), s = d[3] < 0 ? -2 : 2; return [d[0] * s, d[1] * s, d[2] * s].map(v => +(v / DEG).toFixed(2)); })() });
    const K = odo.K, Kfull = G.intrinsics(sim.W, sim.H, sim.fovLong);
    for (const m of r.mapped) {
      const d = G.rayWorld(K, gt.q, m.x, m.y), truth = sim.surfaceDistance(gt.C, d);
      if (truth) this.depth.push(Math.abs(G.dist(m.X, C) - truth) / truth);
    }
    for (const o of sim.objects) {
      const tr = sim.objectTruth(o), visNow = tr.visible >= 0.3;
      if (this.vis[o.name] && !visNow) this.vis[o.name + 'Out'] = now;
      this.vis[o.name] = visNow;
      for (const t of tracker.tracks) if (t.state === 'tracked' && t.cls === o.cls && t.hits > 4) this.obj.push(Math.hypot(t.kf.x[0] - tr.c[0], t.kf.x[2] - tr.c[2]));
    }
    const evs = tracker.events;
    for (; this.ev < evs.length; this.ev++) {
      const e2 = evs[this.ev];
      if (e2.ev === 'lost') {
        const t = tracker.tracks.find(x => x.id === e2.id), o = t && sim.objects.find(x => x.cls === t.cls);
        if (o && this.vis[o.name + 'Out'] && now - this.vis[o.name + 'Out'] < 2000) { this.lat.push(Math.max(0, now - this.vis[o.name + 'Out'])); this.vis[o.name + 'Out'] = 0; }
      }
      if (e2.ev === 'fading') { const l = evs.slice(0, this.ev).reverse().find(x => x.id === e2.id && x.ev === 'lost'); if (l) this.hold.push(e2.t - l.t); }
      if (e2.ev === 'deleted') { const f = evs.slice(0, this.ev).reverse().find(x => x.id === e2.id && x.ev === 'fading'); if (f) this.fade.push(e2.t - f.t); }
    }
  }
  rows() {
    const mean = a => a.length ? a.reduce((p, q) => p + q, 0) / a.length : NaN, med = a => a.length ? median(a) : NaN;
    const ate = Math.sqrt(this.se / Math.max(1, this.n)), rot = Math.sqrt(this.rse / Math.max(1, this.n)) / DEG;
    const within = this.depth.length ? this.depth.filter(x => x < 0.1).length / this.depth.length : NaN;
    return [
      ['현재 위치 오차', this.cur, 'm', null],
      ['전체 위치 오차 (RMS)', ate, 'm', ate <= 0.2],
      ['정지 중 위치 흔들림 (최대)', this.still, 'm', this.still <= 0.03],
      ['제자리 회전 중 거짓 이동 (최대)', this.rot, 'm', this.rot <= 0.05],
      ['방향 오차 (RMS)', rot, '°', rot <= 1],
      ['지도 점 깊이 오차 (중앙값)', med(this.depth) * 100, '%', med(this.depth) <= 0.1],
      ['깊이 오차 10% 이내 비율', within * 100, '%', within >= 0.7],
      ['물체 위치 오차 (평균)', mean(this.obj), 'm', mean(this.obj) <= 0.35],
      ['화면 이탈 → 반투명 전환 지연', mean(this.lat) / 1000, 's', mean(this.lat) <= 500],
      ['반투명 유지 시간', mean(this.hold) / 1000, 's', Math.abs(mean(this.hold) - 1000) <= 50],
      ['페이드 아웃 시간', mean(this.fade) / 1000, 's', Math.abs(mean(this.fade) - 800) <= 50],
    ];
  }
  render() {
    const fmt = (v, u) => (Number.isFinite(v) ? (u === 'm' ? v.toFixed(3) : u === 's' ? v.toFixed(2) : v.toFixed(1)) : '—') + ' ' + u;
    $('vTable').tBodies[0].innerHTML = this.rows().map(([k, v, u, p]) =>
      `<tr><td>${k}</td><td>${fmt(v, u)}</td><td class="${p == null ? '' : p ? 'pass' : 'fail'}">${p == null || !Number.isFinite(v) ? '' : p ? '통과' : '미달'}</td></tr>`).join('');
    $('vTime').textContent = this.done ? '· 완료' : `· ${sim.t.toFixed(1)} / ${sim.duration} s`;
  }
  report() { return { frames: this.n, rows: this.rows().map(([k, v, u, p]) => ({ k, v, u, p })), nDepth: this.depth.length, nObj: this.obj.length, lat: this.lat, hold: this.hold, fade: this.fade }; }
}

/* ---------- sensors (iPad) ---------- */
const imuBuf = [];
let yaw0 = null, imuIgnored = false;
const q1 = [-Math.sqrt(0.5), 0, 0, Math.sqrt(0.5)];
const screenAngle = () => ((screen.orientation && screen.orientation.angle != null) ? screen.orientation.angle : (window.orientation || 0)) * DEG;
function onOrientation(e) {
  if (e.alpha == null || S.mode !== 'camera' || imuIgnored) return;
  let q = G.qMul(G.qMul(G.qYXZ(e.beta * DEG, e.alpha * DEG, -e.gamma * DEG), q1), G.qAxisAngle([0, 0, 1], -screenAngle()));
  if (yaw0 === null) {
    // a sensor that only starts after the map was begun without it would disagree with the map's
    // gravity direction, so it is left out for this session
    if (camFrames) { imuIgnored = true; return; }
    const f = G.qRot(q, [0, 0, -1]); yaw0 = Math.atan2(-f[0], -f[2]);
  }
  q = G.qMul(G.qAxisAngle([0, 1, 0], -yaw0), q);
  imuBuf.push({ t: performance.now(), q });
  if (imuBuf.length > 40) imuBuf.shift();
}
/* orientation at time t (camera frames arrive a little after they are captured) */
function imuAt(t) {
  if (!imuBuf.length || imuIgnored) return null;
  if (performance.now() - imuBuf[imuBuf.length - 1].t > 500) return null;
  for (let i = imuBuf.length - 1; i > 0; i--) {
    const a = imuBuf[i - 1], b = imuBuf[i];
    if (a.t <= t && t <= b.t) return G.qSlerp(a.q, b.q, (t - a.t) / Math.max(1, b.t - a.t));
  }
  return t < imuBuf[0].t ? imuBuf[0].q : imuBuf[imuBuf.length - 1].q;
}

/* ---------- sources ---------- */
const vid = $('vid');
let stream = null;
function stopSource() {
  if (stream) { stream.getTracks().forEach(t => t.stop()); stream = null; }
  vid.pause(); vid.srcObject = null;
  if (sim) { sim.canvas.remove(); sim.renderer.dispose(); sim = null; }
  metrics = null; S.mode = null;
  $('verify').hidden = true; gtCam.visible = false;
}
function clearCloud() { pN = lN = 0; slotOf.clear(); linesOf.clear(); lineSet.clear(); cloudDirty = true; flushCloud(); }
/* lens field of view: learned on this device by the self-calibration and kept for the next visit */
const FOV_KEY = 'scm.fov';
const storedFov = () => { try { const v = +localStorage.getItem(FOV_KEY); return v > 0.6 && v < 1.7 ? v : null; } catch (e) { return null; } };
function resetAll() {
  odo.camH = S.camH; odo.reset(); PH = 0;
  tracker.tracks.forEach(dropVis); tracker = new Tracker();
  clearCloud();
  for (const c of cells.values()) { cellGroup.remove(c.o); if (c.o.material !== cellMat) c.o.material.dispose(); }
  cells.clear(); spawning.length = 0;
  for (const tr of [trail, gtTrail]) { tr.n = 0; tr.last = null; tr.line.geometry.setDrawRange(0, 0); }
  imuBuf.length = 0; yaw0 = null; imuIgnored = false; pendingDets.length = 0;
  controls.target.set(0, S.camH, 0); view.position.set(0, S.camH + 2.4, 3.8);
  setFollow(true);
}
function begin(mode, label) {
  S.mode = mode; S.paused = false;
  $('bPause').classList.remove('on'); $('bPause').textContent = '일시정지';
  $('start').hidden = true; $('pip').hidden = false; $('bPip').classList.add('on');
  $('stSrc').textContent = label;
}
function msg(t) { $('sMsg').textContent = t; }

$('camH').oninput = e => { S.camH = +e.target.value; $('camHv').textContent = S.camH.toFixed(2) + ' m'; };

$('sCam').onclick = async () => {
  msg('');
  const perms = [];
  try { if (window.DeviceOrientationEvent && DeviceOrientationEvent.requestPermission) perms.push(DeviceOrientationEvent.requestPermission()); } catch (e) { }
  if (!navigator.mediaDevices || !navigator.mediaDevices.getUserMedia) {
    msg(window.isSecureContext ? '이 브라우저는 카메라를 지원하지 않습니다.' : '카메라는 HTTPS 주소에서만 열립니다.');
    return;
  }
  const camP = navigator.mediaDevices.getUserMedia({ audio: false, video: { facingMode: { ideal: 'environment' }, width: { ideal: 640 }, height: { ideal: 480 }, frameRate: { ideal: 30 } } });
  const res = await Promise.allSettled(perms);
  try {
    stopSource();
    stream = await camP;
    vid.srcObject = stream; vid.style.display = '';
    await vid.play().catch(() => { });
    S.camH = +$('camH').value;
    odo.fov = storedFov() || 63 * DEG; odo.calibrated = false; odo.fovSaved = false;
    resetAll();
    addEventListener('deviceorientation', onOrientation);
    begin('camera', '후면 카메라');
    const denied = perms.length && !res.every(r => r.status === 'fulfilled' && r.value === 'granted');
    sensorsExpected = !denied && 'DeviceOrientationEvent' in window; // only orientation is used
    $('stPose').textContent = denied ? '센서 권한 없음: 영상만으로 회전 추정' : '시작 중';
    loadDetector();
    cameraLoop();
  } catch (e) {
    console.warn(e);
    msg(e && e.name === 'NotAllowedError' ? '카메라가 허용되지 않았습니다. 설정 › Safari › 카메라에서 허용해 주세요. 미리보기 창에서는 카메라가 막혀 있으니 시뮬레이션 검증을 실행해 보세요.' : '카메라를 열 수 없습니다: ' + (e && e.message || e));
  }
};
let camFrames = 0, camStart = 0, sensorsExpected = false;
function cameraLoop() {
  camFrames = 0; camStart = performance.now();
  const useRVFC = 'requestVideoFrameCallback' in HTMLVideoElement.prototype;
  let lastTime = -1;
  const onFrame = (nowTs, meta) => {
    if (S.mode !== 'camera') return;
    if (!S.paused && vid.videoWidth) {
      const nowT = performance.now();
      // capture time of this frame; some browsers report it on another clock, so check it is plausible
      const capture = meta && meta.captureTime && Math.abs(nowT - meta.captureTime) < 300 ? meta.captureTime : nowT - 45;
      const imu = imuAt(capture);
      // gravity must be known before the first map point is placed; wait up to 2 s for the sensor
      if (!imu && !camFrames && nowT - camStart < (sensorsExpected ? 2000 : 600)) {
        $('stPose').textContent = '기울기 센서 기다리는 중';
      } else if (!meta || meta.mediaTime !== lastTime) {
        lastTime = meta ? meta.mediaTime : -1;
        camFrames++;
        processFrame(vid, vid.videoWidth, vid.videoHeight, nowT, imu, null);
        if (window.__camTrace) window.__camTrace.push({ mt: meta ? meta.mediaTime : -1, C: odo.pose.C.slice(), q: odo.pose.q.slice(), ok: lastResult.ok, still: lastResult.still, nPts: pN, nT: odo.tracks.length, inl: lastResult.inliers || 0, imu: !!imu, ign: imuIgnored, fov: +(odo.fov / DEG).toFixed(2), recal: lastResult.recal, dbg: odo.dbg, ws: odo.wasStill }); // test hook
        runDetector(vid, vid.videoWidth, vid.videoHeight);
      }
    }
    if (useRVFC) vid.requestVideoFrameCallback(onFrame); else setTimeout(() => onFrame(performance.now(), null), 33);
  };
  if (useRVFC) vid.requestVideoFrameCallback(onFrame); else onFrame(performance.now(), null);
}

$('sSim').onclick = () => {
  stopSource();
  S.camH = 1.25; // the simulated camera's true height: a known calibration, like a car's camera mount
  odo.fov = 63 * DEG; odo.calibrated = false; odo.fovSaved = true;
  resetAll();
  sim = new Sim({ camH: 1.25 });
  sim.canvas.className = 'src';
  vid.style.display = 'none';
  $('pip').prepend(sim.canvas);
  metrics = new Metrics();
  $('verify').hidden = false; gtCam.visible = true;
  begin('sim', '시뮬레이션 (정답과 비교)');
  $('stDet').textContent = '시뮬레이션 검출기 (정답 기반, 잡음·누락 포함)';
  simAcc = 0;
};
let simAcc = 0, simFrame = 0;
const FAST = /[?&]fast\b/.test(location.search);
function simTick(dtWall) {
  if (!sim || S.paused || metrics.done) return;
  simAcc += dtWall;
  let steps = FAST ? 1 : 0;
  while (!FAST && simAcc >= 1 / 30 && steps < 2) { simAcc -= 1 / 30; steps++; }
  if (simAcc > 0.2) simAcc = 0;
  for (let i = 0; i < steps; i++) {
    sim.step(1 / 30); simFrame++;
    const gt = sim.pose, now = sim.t * 1000;
    if (simFrame % 5 === 0) pendingDets.push({ list: sim.detections().map(d => ({ class: d.cls, score: d.score, bbox: d.bbox })), sw: sim.W, sh: sim.H, src: 'gt' });
    processFrame(sim.canvas, sim.W, sim.H, now, sim.imu(), gt);
    pushTrail(gtTrail, gt.C);
    gtCam.position.set(gt.C[0], gt.C[1], gt.C[2]);
    if (sim.t >= sim.duration) {
      metrics.done = true; S.paused = true;
      window.__report = metrics.report();
      $('bPause').textContent = '재개';
    }
  }
  if (simFrame % 6 === 0 || metrics.done) metrics.render();
}

/* ---------- camera-view overlay ---------- */
const ov = $('ov'), octx = ov.getContext('2d');
function sizeOverlay(sw, sh) {
  $('pip').style.aspectRatio = sw + '/' + sh;
  const r = $('pip').getBoundingClientRect(), d = Math.min(devicePixelRatio || 1, 2);
  ov.width = Math.max(1, Math.round(r.width * d)); ov.height = Math.max(1, Math.round(r.height * d));
}
function drawOverlay() {
  if ($('pip').hidden || !odo.K) return;
  const W = ov.width, H = ov.height, k = W / odo.K.w;
  octx.clearRect(0, 0, W, H);
  for (const t of odo.tracks) {
    octx.fillStyle = t.dyn ? '#ff8a3d' : t.lm ? (t.lm.src === 'tri' ? '#7be0a8' : '#c9d3dd') : 'rgba(255,255,255,.35)';
    octx.fillRect(t.x * k - 1, t.y * k - 1, 2.5, 2.5);
  }
  octx.lineWidth = Math.max(1, W / 300);
  octx.font = `${Math.round(W / 24)}px -apple-system,system-ui,sans-serif`;
  for (const t of tracker.tracks) {
    if (t.state !== 'tracked') continue;
    octx.strokeStyle = octx.fillStyle = t.moving ? '#ff8a3d' : '#5ad1ff';
    octx.strokeRect(t.box.x * k, t.box.y * k, t.box.w * k, t.box.h * k);
    octx.fillText(KO[t.cls] || t.cls, t.box.x * k + 3, Math.max(12, t.box.y * k - 4));
  }
}

/* ---------- render loop ---------- */
const curEl = $('cur'), curXYZ = $('curxyz');
let last = performance.now(), fpsT = last;
function frame(now) {
  requestAnimationFrame(frame);
  const dt = Math.min(0.1, (now - last) / 1000); last = now;
  if (S.mode === 'sim') simTick(dt);
  flushCloud();
  animateCells(now);
  const nObj = drawObjects();
  const C = odo.pose.C, q = odo.pose.q;
  if (S.mode) pushTrail(trail, C);
  marker.position.set(C[0], C[1], C[2]);
  halo.position.set(C[0], 0.005, C[2]);
  rig.position.set(C[0], C[1], C[2]); rig.quaternion.set(q[0], q[1], q[2], q[3]);
  const sa = stem.geometry.attributes.position;
  sa.setXYZ(0, C[0], C[1], C[2]); sa.setXYZ(1, C[0], 0, C[2]); sa.needsUpdate = true; stem.computeLineDistances();
  // the viewer's camera follows behind the estimated pose (viewing only)
  const k = 1 - Math.exp(-dt * 6);
  _p.set(C[0], C[1], C[2]).sub(controls.target).multiplyScalar(k);
  controls.target.add(_p); view.position.add(_p);
  if (S.follow) {
    const f = G.qRot(q, [0, 0, -1]); f[1] = 0;
    const fu = G.norm(f) > 1e-3 ? G.unit(f) : [0, 0, -1];
    _q.set(C[0] - fu[0] * 3.6, C[1] + 2.4, C[2] - fu[2] * 3.6);
    view.position.lerp(_q, 1 - Math.exp(-dt * 2));
  }
  controls.update();
  renderer.render(scene, view);
  placeLabel(curEl, _p.set(C[0], C[1], C[2]), 14);
  curXYZ.textContent = `${C[0].toFixed(2)}, ${C[1].toFixed(2)}, ${C[2].toFixed(2)}`;
  drawOverlay();
  if (now - fpsT > 500) {
    fpsT = now;
    $('nFps').textContent = procFps; $('nPts').textContent = pN.toLocaleString(); $('nCells').textContent = cells.size; $('nObj').textContent = nObj;
  }
}
requestAnimationFrame(frame);

/* ---------- buttons ---------- */
function setFollow(on) { S.follow = on; $('bFollow').classList.toggle('on', on); }
$('bFollow').onclick = () => setFollow(!S.follow);
$('bPip').onclick = () => { const p = $('pip'); p.hidden = !p.hidden; $('bPip').classList.toggle('on', !p.hidden); };
$('bPause').onclick = () => {
  if (S.mode === 'sim' && metrics && metrics.done) { $('sSim').onclick(); return; }
  S.paused = !S.paused; $('bPause').classList.toggle('on', S.paused); $('bPause').textContent = S.paused ? '재개' : '일시정지';
};
$('bReset').onclick = () => { if (S.mode === 'sim') $('sSim').onclick(); else { resetAll(); } };
$('bHome').onclick = () => { stopSource(); resetAll(); $('start').hidden = false; };
controls.target.set(0, S.camH, 0); view.position.set(0, S.camH + 2.4, 3.8);
if (/[?&]autosim\b/.test(location.search)) $('sSim').onclick();
}
