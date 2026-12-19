/* Spatial camera map — camera → 3D virtual space (thin-line point cloud, space cells, tracked objects). */
{
const $ = id => document.getElementById(id);
const T = THREE;
const V3 = (x = 0, y = 0, z = 0) => new T.Vector3(x, y, z);

/* ---------- constants ---------- */
const CAM_H = 1.4;          // assumed camera height above floor (m)
const WALL_D = 3.2;         // assumed distance to surroundings when a ray does not hit the floor (m)
const MAX_D = 6;
const FOV_LONG = 62 * Math.PI / 180; // field of view along the long side of the image
const CH = 2;               // size of one space cell (m)
const MAX_CELLS = 900;
const MAXP = 60000, MAXL = 50000;
const VOX = 0.06;           // point de-duplication grid (m)
const PW = 128;             // processing width (px)
const LOST_HOLD = 1000, LOST_FADE = 900, LOST_ALPHA = 0.35;
const C_OBJ = 0x5ad1ff, C_MOV = 0xff8a3d, C_RED = 0xff3b3b;

/* ---------- state ---------- */
const S = {
  mode: null, poseSrc: 'flow', paused: false, follow: true,
  pos: V3(0, CAM_H, 0), q: new T.Quaternion(), qInv: new T.Quaternion(),
  vel: V3(), accW: V3(), yaw: 0, pitch: 0,
  rotRate: 0, oriOK: false, yaw0: null, steps: 0, stepPending: 0,
  move: { f: 0, b: 0, l: 0, r: 0 },
};
let fx = Math.tan(FOV_LONG / 2), fy = fx * 0.75; // tan of half-FOV, x and y

/* ---------- renderer & scene ---------- */
const canvas = $('gl');
const renderer = new T.WebGLRenderer({ canvas, antialias: true });
renderer.setPixelRatio(Math.min(devicePixelRatio || 1, 2));
const scene = new T.Scene();
scene.background = new T.Color(0x0b0d10);
scene.fog = new T.Fog(0x0b0d10, 16, 46);
const view = new T.PerspectiveCamera(60, 1, 0.05, 300);
view.position.set(0, CAM_H + 2.2, 3.6);
const controls = new T.OrbitControls(view, canvas);
controls.enableDamping = true;
controls.dampingFactor = 0.09;
controls.target.copy(S.pos);
controls.addEventListener('start', () => setFollow(false));

function resize() {
  const w = innerWidth, h = innerHeight;
  renderer.setSize(w, h, false);
  view.aspect = w / h;
  view.updateProjectionMatrix();
}
addEventListener('resize', resize);
resize();

/* origin vectors (x, y, z) */
[[1, 0, 0, 0xff6b6b], [0, 1, 0, 0x7be0a8], [0, 0, 1, 0x7fb0ff]].forEach(([x, y, z, c]) =>
  scene.add(new T.ArrowHelper(V3(x, y, z), V3(), 0.7, c, 0.1, 0.05)));

/* ---------- space cells: new space generated where the camera goes / looks ---------- */
const cellGeo = (() => {
  const p = [], c = [], n = 4;
  const push = (a, b, k) => { p.push(...a, ...b); c.push(k, k, k, k, k, k); };
  for (let i = 0; i <= n; i++) {
    const a = i / n * CH, k = (i === 0 || i === n) ? 0.55 : 0.28;
    push([a, 0, 0], [a, 0, CH], k);
    push([0, 0, a], [CH, 0, a], k);
  }
  for (const [x, z] of [[0, 0], [CH, 0], [0, CH], [CH, CH]]) push([x, 0, z], [x, CH, z], 0.16);
  const tp = [[0, 0], [CH, 0], [CH, CH], [0, CH], [0, 0]];
  for (let i = 0; i < 4; i++) push([tp[i][0], CH, tp[i][1]], [tp[i + 1][0], CH, tp[i + 1][1]], 0.1);
  const g = new T.BufferGeometry();
  g.setAttribute('position', new T.Float32BufferAttribute(p, 3));
  g.setAttribute('color', new T.Float32BufferAttribute(c, 3));
  return g;
})();
const cellMat = new T.LineBasicMaterial({ vertexColors: true, transparent: true, opacity: 0.7, depthWrite: false });
const cells = new Map();
const cellGroup = new T.Group();
scene.add(cellGroup);
const spawning = [];
const FLASH = new T.Color(0x9fe8ff);

function addCell(ix, iz, now) {
  const k = ix + ',' + iz;
  if (cells.has(k) || cells.size >= MAX_CELLS) return;
  const m = new T.LineBasicMaterial({ vertexColors: true, transparent: true, opacity: 0, color: 0x9fe8ff, depthWrite: false });
  const o = new T.LineSegments(cellGeo, m);
  o.position.set(ix * CH, 0, iz * CH);
  o.scale.y = 0.001;
  cellGroup.add(o);
  cells.set(k, o);
  spawning.push({ o, born: now });
}

function animateCells(now) {
  for (let i = spawning.length - 1; i >= 0; i--) {
    const s = spawning[i], k = Math.min(1, (now - s.born) / 700), e = 1 - (1 - k) ** 3;
    s.o.scale.y = Math.max(0.001, e);
    s.o.material.opacity = 0.7 * e + 0.6 * (1 - k) * k * 4 * 0.25;
    s.o.material.color.setRGB(1, 1, 1).lerp(FLASH, 1 - k);
    if (k >= 1) { s.o.material.dispose(); s.o.material = cellMat; spawning.splice(i, 1); }
  }
}

const _r = V3();
function ensureCells(now) {
  const cx = Math.floor(S.pos.x / CH), cz = Math.floor(S.pos.z / CH);
  for (let a = -1; a <= 1; a++) for (let b = -1; b <= 1; b++) addCell(cx + a, cz + b, now);
  for (let i = 0; i < 5; i++) for (let j = 0; j < 3; j++) {
    rayDir(0.1 + 0.2 * i, 0.17 + 0.33 * j, _r);
    for (let t = 0.75; t <= WALL_D + 0.8; t += 0.75) {
      const y = S.pos.y + _r.y * t;
      addCell(Math.floor((S.pos.x + _r.x * t) / CH), Math.floor((S.pos.z + _r.z * t) / CH), now);
      if (y < 0 || y > CH) break;
    }
  }
}

/* ---------- environment cloud: points + thin contour lines ---------- */
const pPos = new Float32Array(MAXP * 3), pCol = new Float32Array(MAXP * 3);
const pGeo = new T.BufferGeometry();
pGeo.setAttribute('position', new T.BufferAttribute(pPos, 3).setUsage(T.DynamicDrawUsage));
pGeo.setAttribute('color', new T.BufferAttribute(pCol, 3).setUsage(T.DynamicDrawUsage));
pGeo.setDrawRange(0, 0);
const points = new T.Points(pGeo, new T.PointsMaterial({ size: 0.032, vertexColors: true, transparent: true, opacity: 0.95, depthWrite: false }));
points.frustumCulled = false;
scene.add(points);
const vox = new Map(), pKey = new Array(MAXP);
let pHead = 0, pCount = 0;

const lPos = new Float32Array(MAXL * 6), lCol = new Float32Array(MAXL * 6);
const lGeo = new T.BufferGeometry();
lGeo.setAttribute('position', new T.BufferAttribute(lPos, 3).setUsage(T.DynamicDrawUsage));
lGeo.setAttribute('color', new T.BufferAttribute(lCol, 3).setUsage(T.DynamicDrawUsage));
lGeo.setDrawRange(0, 0);
const lines = new T.LineSegments(lGeo, new T.LineBasicMaterial({ vertexColors: true, transparent: true, opacity: 0.45, depthWrite: false }));
lines.frustumCulled = false;
scene.add(lines);
const lSet = new Map(), lKey = new Array(MAXL);
let lHead = 0, lCount = 0;

function voxKey(x, y, z) { return Math.round(x / VOX) + ',' + Math.round(y / VOX) + ',' + Math.round(z / VOX); }

function addPoint(x, y, z, r, g, b) {
  const k = voxKey(x, y, z);
  let i = vox.get(k);
  if (i !== undefined) {
    pCol[i * 3] += (r - pCol[i * 3]) * 0.3; pCol[i * 3 + 1] += (g - pCol[i * 3 + 1]) * 0.3; pCol[i * 3 + 2] += (b - pCol[i * 3 + 2]) * 0.3;
    return k;
  }
  i = pHead;
  if (pKey[i] !== undefined) vox.delete(pKey[i]);
  pKey[i] = k; vox.set(k, i);
  pPos.set([x, y, z], i * 3); pCol.set([r, g, b], i * 3);
  pHead = (pHead + 1) % MAXP;
  pCount = Math.min(pCount + 1, MAXP);
  return k;
}

function addLine(a, b, ka, kb, r, g, bl) {
  const k = ka < kb ? ka + '|' + kb : kb + '|' + ka;
  if (lSet.has(k) || ka === kb) return;
  const i = lHead;
  if (lKey[i] !== undefined) lSet.delete(lKey[i]);
  lKey[i] = k; lSet.set(k, i);
  lPos.set([a.x, a.y, a.z, b.x, b.y, b.z], i * 6);
  lCol.set([r, g, bl, r, g, bl], i * 6);
  lHead = (lHead + 1) % MAXL;
  lCount = Math.min(lCount + 1, MAXL);
}

function flushCloud() {
  pGeo.attributes.position.needsUpdate = true; pGeo.attributes.color.needsUpdate = true; pGeo.setDrawRange(0, pCount);
  lGeo.attributes.position.needsUpdate = true; lGeo.attributes.color.needsUpdate = true; lGeo.setDrawRange(0, lCount * 2);
}

/* ---------- device camera rig: red sphere + frustum + trail ---------- */
const marker = new T.Mesh(new T.SphereGeometry(0.06, 20, 14), new T.MeshBasicMaterial({ color: C_RED }));
scene.add(marker);
const halo = new T.Mesh(new T.RingGeometry(0.09, 0.1, 40), new T.MeshBasicMaterial({ color: C_RED, transparent: true, opacity: 0.5, side: T.DoubleSide }));
halo.rotation.x = -Math.PI / 2;
scene.add(halo);
const rig = new T.Group();
scene.add(rig);
const frustum = new T.LineSegments(new T.BufferGeometry(), new T.LineBasicMaterial({ color: 0xffffff, transparent: true, opacity: 0.75 }));
rig.add(frustum);
function buildFrustum() {
  const d = 0.4, x = fx * d, y = fy * d, p = [];
  const c = [[-x, -y], [x, -y], [x, y], [-x, y]];
  for (let i = 0; i < 4; i++) { p.push(0, 0, 0, c[i][0], c[i][1], -d); p.push(c[i][0], c[i][1], -d, c[(i + 1) % 4][0], c[(i + 1) % 4][1], -d); }
  p.push(-x * 0.35, y * 1.15, -d, 0, y * 1.5, -d, 0, y * 1.5, -d, x * 0.35, y * 1.15, -d); // "up" mark
  frustum.geometry.dispose();
  frustum.geometry = new T.BufferGeometry().setAttribute('position', new T.Float32BufferAttribute(p, 3));
}
buildFrustum();
const groundDot = new T.Line(new T.BufferGeometry().setFromPoints([V3(), V3()]), new T.LineDashedMaterial({ color: C_RED, dashSize: 0.06, gapSize: 0.05, transparent: true, opacity: 0.6 }));
scene.add(groundDot);

const TRAIL = 5000;
const tPos = new Float32Array(TRAIL * 3);
const tGeo = new T.BufferGeometry().setAttribute('position', new T.BufferAttribute(tPos, 3).setUsage(T.DynamicDrawUsage));
tGeo.setDrawRange(0, 0);
const trail = new T.Line(tGeo, new T.LineBasicMaterial({ color: 0xff7070, transparent: true, opacity: 0.55 }));
trail.frustumCulled = false;
scene.add(trail);
let tN = 0;
const tLast = V3(1e9, 0, 0);
function pushTrail() {
  if (S.pos.distanceTo(tLast) < 0.04) return;
  tLast.copy(S.pos);
  if (tN >= TRAIL) { tPos.copyWithin(0, 3); tN = TRAIL - 1; }
  tPos.set([S.pos.x, 0.01, S.pos.z], tN * 3);
  tN++;
  tGeo.setDrawRange(0, tN);
  tGeo.attributes.position.needsUpdate = true;
}

/* ---------- projection helpers ---------- */
function setFov(w, h) {
  const t = Math.tan(FOV_LONG / 2), long = Math.max(w, h);
  fx = t * w / long; fy = t * h / long;
  buildFrustum();
  $('pip').style.aspectRatio = w + '/' + h;
}
function rayDir(u, v, out) { return out.set((u * 2 - 1) * fx, (1 - v * 2) * fy, -1).normalize().applyQuaternion(S.q); }
function depthFor(d) { return d.y < -0.03 ? Math.min(S.pos.y / -d.y, WALL_D) : WALL_D; }
const _iv = V3();
function inView(p) {
  _iv.copy(p).sub(S.pos).applyQuaternion(S.qInv);
  if (_iv.z > -0.1) return false;
  return Math.abs(_iv.x / -_iv.z) < fx * 1.08 && Math.abs(_iv.y / -_iv.z) < fy * 1.08;
}

/* ---------- frame processing ---------- */
const pc = document.createElement('canvas');
const px = pc.getContext('2d', { willReadFrequently: true });
let PH = 96, gray = null, prev = null, rgba = null, mask = null, mm = null, tmp = null, hasPrev = false;

/* separable [1 2 1] blur: removes resampling aliasing before differencing */
function blur121(src, dst) {
  const h = new Float32Array(src.length);
  for (let y = 0; y < PH; y++) {
    const r = y * PW;
    h[r] = src[r]; h[r + PW - 1] = src[r + PW - 1];
    for (let x = 1; x < PW - 1; x++) h[r + x] = (src[r + x - 1] + 2 * src[r + x] + src[r + x + 1]) * 0.25;
  }
  for (let x = 0; x < PW; x++) { dst[x] = h[x]; dst[(PH - 1) * PW + x] = h[(PH - 1) * PW + x]; }
  for (let y = 1; y < PH - 1; y++) for (let x = 0; x < PW; x++) { const i = y * PW + x; dst[i] = (h[i - PW] + 2 * h[i] + h[i + PW]) * 0.25; }
}

function srcEl() { return S.mode === 'demo' ? demoCv : $('vid'); }
function srcSize(el) { return [el.videoWidth || el.width || 0, el.videoHeight || el.height || 0]; }

function grab() {
  const el = srcEl(), [sw, sh] = srcSize(el);
  if (!sw || !sh || (el.readyState !== undefined && el.readyState < 2)) return false;
  const ph = Math.max(24, Math.round(PW * sh / sw));
  if (ph !== PH || !gray) {
    PH = ph; pc.width = PW; pc.height = PH;
    gray = new Float32Array(PW * PH); prev = new Float32Array(PW * PH);
    mask = new Uint8Array(PW * PH); mm = new Uint8Array(PW * PH); tmp = new Float32Array(PW * PH);
    hasPrev = false; setFov(sw, sh); sizeOverlay();
  } else { const t = prev; prev = gray; gray = t; }
  px.drawImage(el, 0, 0, PW, PH);
  rgba = px.getImageData(0, 0, PW, PH).data;
  for (let i = 0, j = 0; i < gray.length; i++, j += 4) tmp[i] = 0.299 * rgba[j] + 0.587 * rgba[j + 1] + 0.114 * rgba[j + 2];
  blur121(tmp, gray);
  return true;
}

/* whole-image shift between frames (camera rotation / pan), by block matching with sub-pixel refinement */
function sad(dx, dy, best) {
  const R = 7;
  let s = 0;
  for (let y = R; y < PH - R; y += 2) {
    const row = y * PW, prow = (y - dy) * PW - dx;
    for (let x = R; x < PW - R; x += 2) s += Math.abs(gray[row + x] - prev[prow + x]);
    if (s >= best) return Infinity;
  }
  return s;
}
function globalShift() {
  const R = 6;
  let best = Infinity, bx = 0, by = 0;
  for (let dy = -R; dy <= R; dy++) for (let dx = -R; dx <= R; dx++) {
    const s = sad(dx, dy, best) + (Math.abs(dx) + Math.abs(dy)) * 40;
    if (s < best) { best = s; bx = dx; by = dy; }
  }
  const s0 = sad(bx, by, Infinity);
  const sub = (m, p) => { const d = m - 2 * s0 + p; return isFinite(d) && d > 0 ? Math.max(-0.5, Math.min(0.5, (m - p) / (2 * d))) : 0; };
  const fxs = Math.abs(bx) < R ? sub(sad(bx - 1, by, Infinity), sad(bx + 1, by, Infinity)) : 0;
  const fys = Math.abs(by) < R ? sub(sad(bx, by - 1, Infinity), sad(bx, by + 1, Infinity)) : 0;
  return [bx + fxs, by + fys];
}

/* moving regions after compensating camera shift.
   Each pixel is compared with a 3x3 neighbourhood of the aligned previous frame, so edges that are
   misaligned by up to a pixel (rotation, rolling shutter, resampling) do not count as motion. */
function motionBlobs(dx, dy) {
  const N = PW * PH, TH = 22, rx = Math.round(dx), ry = Math.round(dy);
  let changed = 0;
  mask.fill(0);
  const M = 4; // ignore the border, where blur is partial and new content enters the frame
  for (let y = M; y < PH - M; y++) {
    const sy = y - ry;
    if (sy < M || sy >= PH - M) continue;
    for (let x = M; x < PW - M; x++) {
      const sx = x - rx;
      if (sx < M || sx >= PW - M) continue;
      const i = y * PW + x, j = sy * PW + sx, g = gray[i];
      let d = 255;
      for (let oy = -PW; oy <= PW && d > TH; oy += PW) for (let ox = -1; ox <= 1; ox++) {
        const e = Math.abs(g - prev[j + oy + ox]);
        if (e < d) { d = e; if (d <= TH) break; }
      }
      if (d > TH) { mask[i] = 1; changed++; }
    }
  }
  mm.fill(0);
  if (changed > N * 0.3 || changed < 6) return [];
  // opening: drop thin lines and specks, then grow what is left
  const er = new Uint8Array(N);
  for (let y = 1; y < PH - 1; y++) for (let x = 1; x < PW - 1; x++) {
    const i = y * PW + x;
    if (!mask[i]) continue;
    const c = mask[i - 1] + mask[i + 1] + mask[i - PW] + mask[i + PW] + mask[i - PW - 1] + mask[i - PW + 1] + mask[i + PW - 1] + mask[i + PW + 1];
    if (c >= 5) er[i] = 1;
  }
  for (let y = 2; y < PH - 2; y++) for (let x = 2; x < PW - 2; x++) {
    const i = y * PW + x;
    if (er[i] || er[i - 1] || er[i + 1] || er[i - PW] || er[i + PW] || er[i - PW - 1] || er[i - PW + 1] || er[i + PW - 1] || er[i + PW + 1]) mm[i] = 1;
  }
  const seen = new Uint8Array(N), blobs = [], st = [];
  for (let s = 0; s < N; s++) {
    if (!mm[s] || seen[s]) continue;
    let n = 0, x0 = PW, y0 = PH, x1 = 0, y1 = 0;
    st.push(s); seen[s] = 1;
    while (st.length) {
      const i = st.pop(), x = i % PW, y = (i / PW) | 0;
      n++; if (x < x0) x0 = x; if (x > x1) x1 = x; if (y < y0) y0 = y; if (y > y1) y1 = y;
      for (const j of [i - 1, i + 1, i - PW, i + PW]) if (j >= 0 && j < N && mm[j] && !seen[j]) { seen[j] = 1; st.push(j); }
    }
    if (n >= 20) blobs.push({ x0, y0, x1, y1, n });
  }
  // merge nearby fragments
  for (let merged = true; merged;) {
    merged = false;
    for (let a = 0; a < blobs.length && !merged; a++) for (let b = a + 1; b < blobs.length; b++) {
      const A = blobs[a], B = blobs[b], g = 4;
      if (A.x0 - g <= B.x1 && B.x0 - g <= A.x1 && A.y0 - g <= B.y1 && B.y0 - g <= A.y1) {
        A.x0 = Math.min(A.x0, B.x0); A.y0 = Math.min(A.y0, B.y0); A.x1 = Math.max(A.x1, B.x1); A.y1 = Math.max(A.y1, B.y1); A.n += B.n;
        blobs.splice(b, 1); merged = true; break;
      }
    }
  }
  return blobs.filter(b => b.n >= 24 && (b.x1 - b.x0 + 1) * (b.y1 - b.y0 + 1) < N * 0.5)
    .map(b => ({ x: b.x0 / PW, y: b.y0 / PH, w: (b.x1 - b.x0 + 1) / PW, h: (b.y1 - b.y0 + 1) / PH, label: '움직이는 물체', score: 1 }));
}

/* edges → world points and thin contour lines */
const _d = V3();
function mapFeatures() {
  const C = 5, gw = Math.floor((PW - 2) / C), gh = Math.floor((PH - 2) / C);
  const cell = new Array(gw * gh);
  let added = 0;
  for (let cy = 0; cy < gh; cy++) for (let cx = 0; cx < gw; cx++) {
    let best = 95, bi = -1;
    for (let y = 1 + cy * C; y < 1 + (cy + 1) * C; y++) for (let x = 1 + cx * C; x < 1 + (cx + 1) * C; x++) {
      const i = y * PW + x, g = gray;
      const gx = g[i - PW + 1] + 2 * g[i + 1] + g[i + PW + 1] - g[i - PW - 1] - 2 * g[i - 1] - g[i + PW - 1];
      const gy = g[i + PW - 1] + 2 * g[i + PW] + g[i + PW + 1] - g[i - PW - 1] - 2 * g[i - PW] - g[i - PW + 1];
      const m = Math.abs(gx) + Math.abs(gy);
      if (m > best) { best = m; bi = i; }
    }
    if (bi < 0 || mm[bi]) continue;
    const x = bi % PW, y = (bi / PW) | 0;
    rayDir((x + 0.5) / PW, (y + 0.5) / PH, _d);
    const t = depthFor(_d);
    const w = V3(S.pos.x + _d.x * t, Math.max(0, S.pos.y + _d.y * t), S.pos.z + _d.z * t);
    const r = rgba[bi * 4] / 255 * 0.8 + 0.2, g = rgba[bi * 4 + 1] / 255 * 0.8 + 0.2, b = rgba[bi * 4 + 2] / 255 * 0.8 + 0.2;
    cell[cy * gw + cx] = { w, k: addPoint(w.x, w.y, w.z, r, g, b), r, g, b };
    added++;
  }
  for (let cy = 0; cy < gh; cy++) for (let cx = 0; cx < gw; cx++) {
    const a = cell[cy * gw + cx];
    if (!a) continue;
    for (const [ox, oy] of [[1, 0], [0, 1], [1, 1]]) {
      if (cx + ox >= gw || cy + oy >= gh) continue;
      const b = cell[(cy + oy) * gw + cx + ox];
      if (b && a.w.distanceTo(b.w) < 0.38) addLine(a.w, b.w, a.k, b.k, (a.r + b.r) / 2, (a.g + b.g) / 2, (a.b + b.b) / 2);
    }
  }
  if (added) flushCloud();
}

/* ---------- object tracks ---------- */
const tracks = [];
let tid = 1;
const labelsEl = $('labels');
const boxGeo = new T.EdgesGeometry(new T.BoxGeometry(1, 1, 1));

function iou(a, b) {
  const x0 = Math.max(a.x, b.x), y0 = Math.max(a.y, b.y), x1 = Math.min(a.x + a.w, b.x + b.w), y1 = Math.min(a.y + a.h, b.y + b.h);
  const i = Math.max(0, x1 - x0) * Math.max(0, y1 - y0);
  return i / (a.w * a.h + b.w * b.h - i + 1e-9);
}
function cdist(a, b) { return Math.hypot(a.x + a.w / 2 - b.x - b.w / 2, a.y + a.h / 2 - b.y - b.h / 2); }

function observe(dets, src, now) {
  const used = new Set();
  for (const d of dets) {
    if (src === 'motion') {
      const c = tracks.find(t => t.state === 'active' && t.src === 'coco' && iou(t.box, d) > 0.2);
      if (c) { c.movingUntil = now + 700; continue; }
    }
    let best = null, bs = 0;
    for (const t of tracks) {
      if (t.state !== 'active' || t.src !== src || used.has(t)) continue;
      if (src === 'coco' && t.label !== d.label) continue;
      const s = iou(t.box, d) + Math.max(0, 0.18 - cdist(t.box, d));
      if (s > bs) { bs = s; best = t; }
    }
    if (best && bs > 0.08) {
      for (const k of ['x', 'y', 'w', 'h']) best.box[k] += (d[k] - best.box[k]) * 0.55;
      best.seen = now; best.hits++; best.score = d.score;
      used.add(best);
      place(best, now);
    } else {
      const t = { id: tid++, src, label: d.label, score: d.score, box: { x: d.x, y: d.y, w: d.w, h: d.h }, seen: now, hits: 1,
        state: 'active', pos: null, vel: V3(), size: V3(1, 1, 1), movingUntil: 0, vis: null };
      tracks.push(t); used.add(t);
      place(t, now);
    }
  }
}

const _a = V3(), _b = V3();
function place(t, now) {
  const b = t.box, cu = b.x + b.w / 2;
  rayDir(cu, Math.min(1, b.y + b.h), _a);
  let dist = _a.y < -0.03 ? S.pos.y / -_a.y : (t.dist || 2.4);
  dist = Math.min(WALL_D, Math.max(0.6, dist)); // same depth rule as the mapped surroundings
  t.dist = t.dist ? t.dist + (dist - t.dist) * 0.4 : dist;
  rayDir(cu, b.y + b.h / 2, _b);
  const p = S.pos.clone().addScaledVector(_b, t.dist);
  const w = Math.min(2.4, Math.max(0.12, b.w * 2 * fx * t.dist)), h = Math.min(2.2, Math.max(0.12, b.h * 2 * fy * t.dist));
  p.y = Math.max(h / 2, p.y);
  t.size.set(w, h, Math.max(0.12, Math.min(w, 1.2) * 0.6));
  if (t.pos) {
    const dt = Math.max(0.03, (now - (t.at || now)) / 1000);
    const np = t.pos.clone().lerp(p, 0.45);
    t.vel.lerp(np.clone().sub(t.pos).divideScalar(dt), 0.3);
    t.pos.copy(np);
  } else t.pos = p;
  t.at = now;
}

function makeVis(t) {
  const col = t.src === 'motion' ? C_MOV : C_OBJ;
  const g = new T.Group();
  const box = new T.LineSegments(boxGeo, new T.LineBasicMaterial({ color: col, transparent: true, opacity: 0.95, depthWrite: false }));
  g.add(box);
  const vec = new T.Line(new T.BufferGeometry().setFromPoints([V3(), V3()]),
    new T.LineDashedMaterial({ color: col, dashSize: 0.08, gapSize: 0.06, transparent: true, opacity: 0.55 }));
  vec.frustumCulled = false;
  const arrow = new T.ArrowHelper(V3(1, 0, 0), V3(), 0.5, C_MOV, 0.12, 0.07);
  arrow.line.material.transparent = arrow.cone.material.transparent = true;
  scene.add(g, vec, arrow);
  const el = document.createElement('div');
  el.className = 'tag';
  labelsEl.appendChild(el);
  t.vis = { g, box, vec, arrow, el };
}
function dropVis(t) {
  if (!t.vis) return;
  scene.remove(t.vis.g, t.vis.vec, t.vis.arrow);
  t.vis.box.material.dispose(); t.vis.vec.geometry.dispose(); t.vis.vec.material.dispose();
  t.vis.el.remove(); t.vis = null;
}

const _p = V3();
const need = t => t.src === 'motion' ? 3 : 2; // detections needed before a track is shown
function updateTracks(now) {
  for (let i = tracks.length - 1; i >= 0; i--) {
    const t = tracks[i];
    if (t.state === 'active') {
      const lim = t.src === 'motion' ? 450 : 900;
      const gone = now - t.seen > lim || (t.pos && now - t.seen > 120 && !inView(t.pos));
      if (gone) {
        if (t.hits < need(t)) { dropVis(t); tracks.splice(i, 1); continue; }
        t.state = 'lost'; t.lostAt = now; // stays at its last known position, half-transparent
      }
    }
    if (t.hits < need(t) || !t.pos) continue;
    if (!t.vis) makeVis(t);
    const v = t.vis;
    const moving = t.src === 'motion' || now < t.movingUntil || t.vel.length() > 0.35;
    const col = moving ? C_MOV : C_OBJ;
    let alpha = 0.95;
    if (t.state === 'lost') {
      const age = now - t.lostAt;
      alpha = age < LOST_HOLD ? LOST_ALPHA : LOST_ALPHA * (1 - (age - LOST_HOLD) / LOST_FADE);
      if (alpha <= 0) { dropVis(t); tracks.splice(i, 1); continue; }
    }
    v.g.position.copy(t.pos);
    v.g.scale.copy(t.size);
    v.g.rotation.y = Math.atan2(S.pos.x - t.pos.x, S.pos.z - t.pos.z);
    v.box.material.color.setHex(col);
    v.box.material.opacity = alpha;
    const live = t.state === 'active';
    v.vec.visible = live;
    if (live) {
      const a = v.vec.geometry.attributes.position;
      a.setXYZ(0, S.pos.x, S.pos.y, S.pos.z); a.setXYZ(1, t.pos.x, t.pos.y, t.pos.z); a.needsUpdate = true;
      v.vec.computeLineDistances();
      v.vec.material.color.setHex(col);
    }
    const sp = t.vel.length();
    v.arrow.visible = live && moving && sp > 0.15;
    if (v.arrow.visible) {
      v.arrow.position.copy(t.pos);
      v.arrow.setDirection(_p.copy(t.vel).normalize());
      v.arrow.setLength(Math.min(1.4, Math.max(0.25, sp * 0.7)), 0.12, 0.07);
    }
    const dist = t.pos.distanceTo(S.pos);
    const txt = (t.state === 'lost' ? '마지막 위치 · ' : '') + t.label + (t.src === 'coco' ? ' ' + Math.round(t.score * 100) + '%' : '') + ' · ' + dist.toFixed(1) + 'm';
    if (v.el.textContent !== txt) v.el.textContent = txt;
    v.el.className = 'tag' + (moving ? ' mov' : '') + (live ? '' : ' lost');
    v.el.style.opacity = live ? 1 : Math.min(1, alpha / LOST_ALPHA) * 0.6;
    placeLabel(v.el, _p.copy(t.pos).setY(t.pos.y + t.size.y / 2 + 0.05), 0);
  }
}

/* HTML labels pinned to 3D points */
const _s = V3();
function placeLabel(el, p, lift) {
  _s.copy(p).project(view);
  if (_s.z > 1 || _s.z < -1) { el.style.display = 'none'; return; }
  el.style.display = '';
  const x = (_s.x + 1) / 2 * innerWidth, y = (1 - _s.y) / 2 * innerHeight;
  el.style.transform = `translate(${Math.round(x)}px,${Math.round(y)}px) translate(-50%,calc(-100% - ${lift}px))`;
}

/* ---------- object detector (COCO-SSD, optional) ---------- */
let det = null, detBusy = false, lastDet = 0;
function loadScript(src) {
  return new Promise((ok, no) => { const s = document.createElement('script'); s.src = src; s.onload = ok; s.onerror = no; document.head.appendChild(s); });
}
async function loadDetector() {
  if (det || loadDetector.started) return;
  // window.DETECTOR (set in the page) can point at other copies of the scripts, or be null to skip detection
  const cfg = window.DETECTOR === undefined ? { tf: 'lib/tf.min.js', coco: 'lib/coco-ssd.min.js', model: 'model/model.json' } : window.DETECTOR;
  if (!cfg || /[?&]nodet\b/.test(location.search)) { $('stDet').textContent = '움직임 감지만 사용'; return; }
  loadDetector.started = true;
  $('stDet').textContent = '모델 불러오는 중…';
  try {
    await loadScript(cfg.tf);
    await loadScript(cfg.coco);
    try { await tf.setBackend('webgl'); } catch (e) { /* fall back to default */ }
    await tf.ready();
    det = await cocoSsd.load({ base: 'lite_mobilenet_v2', modelUrl: new URL(cfg.model, location.href).href });
    $('stDet').textContent = '사물 + 움직임 (' + tf.getBackend() + ')';
  } catch (e) {
    console.warn(e);
    $('stDet').textContent = '움직임 감지만 사용';
  }
}
const KO = { person: '사람', chair: '의자', couch: '소파', bed: '침대', 'dining table': '테이블', tv: 'TV', laptop: '노트북', keyboard: '키보드',
  mouse: '마우스', 'cell phone': '휴대폰', cup: '컵', bottle: '병', book: '책', clock: '시계', 'potted plant': '화분', dog: '개', cat: '고양이',
  car: '자동차', bicycle: '자전거', backpack: '가방', handbag: '핸드백', remote: '리모컨', vase: '꽃병', refrigerator: '냉장고', sink: '싱크대',
  toilet: '변기', microwave: '전자레인지', oven: '오븐', umbrella: '우산', bench: '벤치', 'teddy bear': '곰인형', scissors: '가위', bowl: '그릇' };
function runDetector(now) {
  if (!det || detBusy || now - lastDet < 280) return;
  const el = srcEl(), [sw, sh] = srcSize(el);
  if (!sw) return;
  detBusy = true; lastDet = now;
  det.detect(el, 12, 0.5).then(r => {
    const t = performance.now();
    observe(r.map(o => ({ x: o.bbox[0] / sw, y: o.bbox[1] / sh, w: o.bbox[2] / sw, h: o.bbox[3] / sh, label: KO[o.class] || o.class, score: o.score })), 'coco', t);
  }).catch(e => console.warn(e)).finally(() => { detBusy = false; });
}

/* ---------- pose: device sensors / image flow / simulation ---------- */
const qTmp = new T.Quaternion(), eul = new T.Euler(), zee = V3(0, 0, 1), up = V3(0, 1, 0);
const qScreen = new T.Quaternion(), q1 = new T.Quaternion(-Math.sqrt(0.5), 0, 0, Math.sqrt(0.5));
const screenAngle = () => ((screen.orientation && screen.orientation.angle != null) ? screen.orientation.angle : (window.orientation || 0)) * Math.PI / 180;

function onOrientation(e) {
  if (e.alpha == null || S.mode !== 'camera') return;
  const D = Math.PI / 180;
  eul.set(e.beta * D, e.alpha * D, -e.gamma * D, 'YXZ');
  qTmp.setFromEuler(eul).multiply(q1).multiply(qScreen.setFromAxisAngle(zee, -screenAngle()));
  if (S.yaw0 === null) {
    const f = V3(0, 0, -1).applyQuaternion(qTmp);
    S.yaw0 = Math.atan2(-f.x, -f.z);
  }
  qTmp.premultiply(qScreen.setFromAxisAngle(up, -S.yaw0));
  if (!S.oriOK) { S.oriOK = true; S.q.copy(qTmp); setPoseSrc('sensor'); }
  else S.q.slerp(qTmp, 0.6);
}

let lp = 9.81, stepUp = false, lastStep = 0;
function onMotion(e) {
  if (S.mode !== 'camera') return;
  const rr = e.rotationRate;
  if (rr) S.rotRate = Math.hypot(rr.alpha || 0, rr.beta || 0, rr.gamma || 0);
  const a = e.acceleration;
  if (a && a.x != null && S.oriOK) {
    const o = screenAngle(), c = Math.cos(o), s = Math.sin(o);
    S.accW.set(a.x * c - a.y * s, a.x * s + a.y * c, a.z).applyQuaternion(S.q);
    S.accW.y = 0;
    if (S.accW.length() < 0.18) S.accW.set(0, 0, 0);
  }
  const g = e.accelerationIncludingGravity;
  if (g && g.x != null) { // step detection → pedestrian dead reckoning
    const m = Math.hypot(g.x, g.y, g.z);
    lp = lp * 0.8 + m * 0.2;
    const now = performance.now();
    if (!stepUp && lp > 11.0 && now - lastStep > 330) { stepUp = true; lastStep = now; S.steps++; S.stepPending += 0.6; }
    else if (stepUp && lp < 10.2) stepUp = false;
  }
}

function setPoseSrc(s) {
  S.poseSrc = s;
  $('stPose').textContent = { sensor: '자이로 + 걸음 추정', flow: '영상 흐름 추정', sim: '데모 시뮬레이션' }[s];
  $('pad').hidden = s === 'sensor';
}

function flowPose(dx, dy) {
  S.yaw += dx * (2 * Math.atan(fx) / PW);
  S.pitch = Math.max(-1.2, Math.min(1.2, S.pitch + dy * (2 * Math.atan(fy) / PH)));
  S.q.setFromEuler(eul.set(S.pitch, S.yaw, 0, 'YXZ'));
}

const _f = V3(), _side = V3();
function integrate(dt) {
  _f.set(0, 0, -1).applyQuaternion(S.q); _f.y = 0;
  if (_f.lengthSq() < 1e-4) _f.set(0, 0, -1);
  _f.normalize();
  _side.crossVectors(_f, up);
  if (S.poseSrc === 'sensor') {
    S.vel.addScaledVector(S.accW, dt).multiplyScalar(Math.exp(-dt * 4));
    S.pos.addScaledVector(S.vel, dt);
  }
  if (S.stepPending > 0) { const d = Math.min(S.stepPending, dt * 1.6); S.stepPending -= d; S.pos.addScaledVector(_f, d); }
  const mv = S.move, sp = 0.9 * dt;
  if (mv.f || mv.b || mv.l || mv.r) S.pos.addScaledVector(_f, (mv.f - mv.b) * sp).addScaledVector(_side, (mv.r - mv.l) * sp);
  S.pos.y = CAM_H;
  S.qInv.copy(S.q).invert();
}

/* ---------- demo source: a procedural room seen through a virtual camera ---------- */
const demoCv = document.createElement('canvas');
demoCv.id = 'demoCv'; demoCv.width = 640; demoCv.height = 480;
const dctx = demoCv.getContext('2d');
const PAN = document.createElement('canvas');
const DFX = Math.tan(FOV_LONG / 2);
PAN.width = Math.round(2 * Math.PI / (2 * Math.atan(DFX)) * 640); PAN.height = 480;
(function paintRoom() {
  const g = PAN.getContext('2d'), W = PAN.width;
  let seed = 7;
  const rnd = () => (seed = (seed * 16807) % 2147483647) / 2147483647;
  const wall = g.createLinearGradient(0, 0, 0, 300);
  wall.addColorStop(0, '#cfd6dc'); wall.addColorStop(1, '#aab4bd');
  g.fillStyle = wall; g.fillRect(0, 0, W, 300);
  const fl = g.createLinearGradient(0, 300, 0, 480);
  fl.addColorStop(0, '#6d5a48'); fl.addColorStop(1, '#3e3128');
  g.fillStyle = fl; g.fillRect(0, 300, W, 180);
  g.strokeStyle = 'rgba(0,0,0,.35)'; g.lineWidth = 2;
  for (let x = 0; x < W; x += 90) { g.beginPath(); g.moveTo(x, 300); g.lineTo(x + (x % 180 ? -40 : 40), 480); g.stroke(); }
  g.fillStyle = '#58616a'; g.fillRect(0, 292, W, 10);
  const things = [['#3d6e9e', 120, 110, 160, 140], ['#7a4b2a', 420, 150, 70, 150], ['#e8e2d0', 640, 70, 220, 120], ['#2f3b46', 980, 170, 260, 130],
    ['#a23b3b', 1330, 120, 90, 180], ['#f1c453', 1600, 90, 140, 90], ['#365a40', 1880, 140, 120, 160], ['#5b4a7a', 2150, 60, 200, 170],
    ['#2a2a2a', 2500, 200, 300, 100], ['#c97b3a', 2900, 110, 110, 190], ['#d6dde3', 3200, 60, 260, 150], ['#44505c', 3520, 150, 150, 150]];
  for (const [c, x, y, w, h] of things) {
    g.fillStyle = c; g.fillRect(x, y, w, h);
    g.strokeStyle = 'rgba(0,0,0,.6)'; g.lineWidth = 3; g.strokeRect(x, y, w, h);
    g.strokeStyle = 'rgba(255,255,255,.5)'; g.lineWidth = 2;
    for (let k = 1; k < 3; k++) { g.beginPath(); g.moveTo(x, y + h * k / 3); g.lineTo(x + w, y + h * k / 3); g.stroke(); }
    if (rnd() > 0.5) { g.beginPath(); g.moveTo(x + w / 2, y); g.lineTo(x + w / 2, y + h); g.stroke(); }
  }
})();
let demoT0 = 0;
function drawDemo(now) {
  const t = (now - demoT0) / 1000;
  S.yaw = 0.95 * Math.sin(t * 0.13) + t * 0.035;
  S.pitch = -0.08 + 0.06 * Math.sin(t * 0.21);
  S.q.setFromEuler(eul.set(S.pitch, S.yaw, 0, 'YXZ'));
  S.pos.addScaledVector(V3(0, 0, -1).applyQuaternion(S.q).setY(0).normalize(), 0.12 * Math.min(0.1, S.dtLast || 0.016));
  const W = PAN.width, c = ((-S.yaw / (2 * Math.PI)) * W % W + W) % W;
  let x0 = c - 320;
  const yOff = Math.round(S.pitch / Math.atan(DFX * 0.75) * 240);
  dctx.fillStyle = '#000'; dctx.fillRect(0, 0, 640, 480);
  for (const k of [-1, 0, 1]) dctx.drawImage(PAN, x0 + k * W, 0, 640, 480, 0, 0 + yOff, 640, 480);
  if (yOff < 0) { dctx.fillStyle = '#3e3128'; dctx.fillRect(0, 480 + yOff, 640, -yOff); }
  // moving objects: a rolling ball and a walking figure, which leave the frame and come back
  const objs = [{ az: Math.sin(t * 0.33) * 1.5 + 0.2, y: 360, r: 30, c: '#ff4f6a' }, { az: -Math.sin(t * 0.21 + 1) * 1.2, y: 260, r: 0, c: '#1d3557' }];
  for (const o of objs) {
    const rel = o.az - S.yaw;
    if (Math.cos(rel) < 0.2) continue;
    const sx = 320 - Math.tan(rel) / DFX * 320;
    if (o.r) {
      dctx.fillStyle = o.c; dctx.beginPath(); dctx.arc(sx, o.y + yOff + Math.sin(t * 5) * 6, o.r, 0, 7); dctx.fill();
    } else {
      dctx.fillStyle = o.c; dctx.fillRect(sx - 28, o.y - 120 + yOff, 56, 190);
      dctx.beginPath(); dctx.arc(sx, o.y - 150 + yOff, 26, 0, 7); dctx.fill();
    }
  }
}

/* ---------- PIP overlay ---------- */
const ov = $('ov'), octx = ov.getContext('2d');
function sizeOverlay() {
  const r = $('pip').getBoundingClientRect(), d = Math.min(devicePixelRatio || 1, 2);
  ov.width = Math.max(1, Math.round(r.width * d)); ov.height = Math.max(1, Math.round(r.height * d));
}
addEventListener('resize', sizeOverlay);
function drawOverlay(now) {
  if ($('pip').hidden) return;
  const W = ov.width, H = ov.height;
  octx.clearRect(0, 0, W, H);
  octx.lineWidth = Math.max(1, W / 240);
  octx.font = `${Math.round(W / 22)}px -apple-system,system-ui,sans-serif`;
  for (const t of tracks) {
    if (t.state !== 'active' || t.hits < need(t)) continue;
    const moving = t.src === 'motion' || now < t.movingUntil;
    octx.strokeStyle = octx.fillStyle = moving ? '#ff8a3d' : '#5ad1ff';
    octx.strokeRect(t.box.x * W, t.box.y * H, t.box.w * W, t.box.h * H);
    octx.fillText(t.label, t.box.x * W + 3, Math.max(12, t.box.y * H - 4));
  }
}

/* ---------- main loop ---------- */
const curEl = $('cur'), curXYZ = $('curxyz');
let last = performance.now(), lastProc = 0, lastMap = 0, fpsN = 0, fpsT = last, frameN = 0;
function tick(now) {
  requestAnimationFrame(tick);
  const dt = Math.min(0.1, (now - last) / 1000);
  last = now; S.dtLast = dt;
  if (S.mode && !S.paused) {
    if (S.mode === 'demo') drawDemo(now);
    if (now - lastProc > 66 && grab()) {
      lastProc = now; frameN++;
      const pt0 = performance.now();
      let dx = 0, dy = 0, blobs = [];
      if (hasPrev) {
        [dx, dy] = globalShift();
        if (S.poseSrc === 'flow') flowPose(dx, dy);
        S.qInv.copy(S.q).invert();
        if (S.rotRate < 80 && S.stepPending <= 0 && Math.abs(dx) + Math.abs(dy) < 7) blobs = motionBlobs(dx, dy);
        observe(blobs, 'motion', now);
      }
      hasPrev = true;
      if (now - lastMap > 280 && S.rotRate < 100 && frameN > 2) { lastMap = now; mapFeatures(); }
      ensureCells(now);
      S.procMs = (S.procMs || 0) * 0.9 + (performance.now() - pt0) * 0.1;
    }
    runDetector(now);
    integrate(dt);
    pushTrail();
  }
  animateCells(now);
  updateTracks(now);
  // rig
  marker.position.copy(S.pos);
  halo.position.set(S.pos.x, 0.005, S.pos.z);
  rig.position.copy(S.pos); rig.quaternion.copy(S.q);
  const ga = groundDot.geometry.attributes.position;
  ga.setXYZ(0, S.pos.x, S.pos.y, S.pos.z); ga.setXYZ(1, S.pos.x, 0, S.pos.z); ga.needsUpdate = true;
  groundDot.computeLineDistances();
  // view follows the device
  const k = 1 - Math.exp(-dt * 6);
  _p.copy(S.pos).sub(controls.target).multiplyScalar(k);
  controls.target.add(_p); view.position.add(_p);
  if (S.follow) {
    _f.set(0, 0, -1).applyQuaternion(S.q).setY(0);
    if (_f.lengthSq() < 1e-4) _f.set(0, 0, -1);
    _f.normalize();
    const want = S.pos.clone().addScaledVector(_f, -3.4).add(V3(0, 2.3, 0));
    view.position.lerp(want, 1 - Math.exp(-dt * 2.2));
  }
  controls.update();
  renderer.render(scene, view);
  placeLabel(curEl, _p.copy(S.pos), 14);
  curXYZ.textContent = `${S.pos.x.toFixed(2)}, ${S.pos.y.toFixed(2)}, ${S.pos.z.toFixed(2)}`;
  drawOverlay(now);
  fpsN++;
  if (now - fpsT > 500) {
    $('nFps').textContent = Math.round(fpsN * 1000 / (now - fpsT)); fpsN = 0; fpsT = now;
    $('nPts').textContent = pCount.toLocaleString();
    $('nCells').textContent = cells.size;
    $('nObj').textContent = tracks.filter(t => t.state === 'active' && t.hits >= need(t)).length;
  }
}
requestAnimationFrame(tick);

/* ---------- controls / UI ---------- */
function setFollow(on) { S.follow = on; $('bFollow').classList.toggle('on', on); }
$('bFollow').onclick = () => setFollow(!S.follow);
$('bRecenter').onclick = () => {
  if (S.poseSrc === 'sensor') S.yaw0 = null;
  else { S.yaw = 0; S.pitch = 0; S.q.identity(); }
  setFollow(true);
};
$('bPip').onclick = () => { const p = $('pip'); p.hidden = !p.hidden; $('bPip').classList.toggle('on', !p.hidden); if (!p.hidden) sizeOverlay(); };
$('bPause').onclick = () => {
  S.paused = !S.paused;
  $('bPause').classList.toggle('on', S.paused);
  $('bPause').textContent = S.paused ? '재개' : '일시정지';
};
function resetMap() {
  vox.clear(); pKey.fill(undefined); pHead = pCount = 0;
  lSet.clear(); lKey.fill(undefined); lHead = lCount = 0;
  flushCloud();
  for (const o of cells.values()) { cellGroup.remove(o); if (o.material !== cellMat) o.material.dispose(); }
  cells.clear(); spawning.length = 0;
  for (const t of tracks) dropVis(t);
  tracks.length = 0;
  tN = 0; tGeo.setDrawRange(0, 0); tLast.set(1e9, 0, 0);
  S.pos.set(0, CAM_H, 0); S.vel.set(0, 0, 0); S.stepPending = 0;
  controls.target.copy(S.pos);
  view.position.set(0, CAM_H + 2.2, 3.6);
  setFollow(true);
}
$('bReset').onclick = () => { resetMap(); if (S.poseSrc === 'sensor') S.yaw0 = null; };
$('bHome').onclick = () => { stopSource(); resetMap(); $('start').hidden = false; };

for (const b of document.querySelectorAll('#pad button')) {
  const m = b.dataset.m;
  const on = e => { e.preventDefault(); S.move[m] = 1; b.classList.add('on'); };
  const off = () => { S.move[m] = 0; b.classList.remove('on'); };
  b.addEventListener('pointerdown', on); b.addEventListener('pointerup', off);
  b.addEventListener('pointerleave', off); b.addEventListener('pointercancel', off);
}
const keyMap = { KeyW: 'f', ArrowUp: 'f', KeyS: 'b', ArrowDown: 'b', KeyA: 'l', ArrowLeft: 'l', KeyD: 'r', ArrowRight: 'r' };
addEventListener('keydown', e => { if (keyMap[e.code]) S.move[keyMap[e.code]] = 1; });
addEventListener('keyup', e => { if (keyMap[e.code]) S.move[keyMap[e.code]] = 0; });

/* ---------- sources ---------- */
const vid = $('vid');
let stream = null, fileUrl = null;
function stopSource() {
  if (stream) { stream.getTracks().forEach(t => t.stop()); stream = null; }
  if (fileUrl) { URL.revokeObjectURL(fileUrl); fileUrl = null; }
  vid.pause(); vid.removeAttribute('src'); vid.srcObject = null;
  demoCv.remove();
  S.mode = null; gray = null; hasPrev = false;
  $('stSrc').textContent = '대기';
}
function begin(mode, label) {
  S.mode = mode; S.paused = false;
  S.yaw = S.pitch = 0; S.q.identity(); S.yaw0 = null;
  $('start').hidden = true;
  $('pip').hidden = false; $('bPip').classList.add('on');
  $('stSrc').textContent = label;
  vid.style.display = mode === 'demo' ? 'none' : '';
  sizeOverlay();
  loadDetector();
}
function msg(t) { $('sMsg').textContent = t; }

$('sCam').onclick = async () => {
  msg('');
  // iOS: permission prompts must start inside the tap, before any await
  const perms = [];
  try { if (window.DeviceOrientationEvent && DeviceOrientationEvent.requestPermission) perms.push(DeviceOrientationEvent.requestPermission()); } catch (e) { }
  try { if (window.DeviceMotionEvent && DeviceMotionEvent.requestPermission) perms.push(DeviceMotionEvent.requestPermission()); } catch (e) { }
  if (!navigator.mediaDevices || !navigator.mediaDevices.getUserMedia) {
    msg(window.isSecureContext ? '이 브라우저는 카메라를 지원하지 않습니다.' : '카메라는 HTTPS 주소에서만 열립니다. HTTPS 링크로 다시 열어 주세요.');
    return;
  }
  const camP = navigator.mediaDevices.getUserMedia({ audio: false, video: { facingMode: { ideal: 'environment' }, width: { ideal: 640 }, height: { ideal: 480 } } });
  const res = await Promise.allSettled(perms);
  try {
    stopSource();
    stream = await camP;
    vid.srcObject = stream;
    await vid.play().catch(() => { });
    const sensorsOK = res.every(r => r.status === 'fulfilled' && r.value === 'granted');
    addEventListener('deviceorientation', onOrientation);
    addEventListener('devicemotion', onMotion);
    S.oriOK = false;
    begin('camera', '후면 카메라');
    setPoseSrc('flow');
    if (perms.length && !sensorsOK) $('stPose').textContent = '영상 흐름 추정 (센서 권한 거부됨)';
  } catch (e) {
    console.warn(e);
    msg(e && e.name === 'NotAllowedError'
      ? '카메라가 허용되지 않았습니다. 설정 › Safari › 카메라에서 허용하거나, 이 창이 카메라를 막는 화면(미리보기 프레임)인지 확인하세요. 데모나 동영상 파일로도 볼 수 있습니다.'
      : '카메라를 열 수 없습니다: ' + (e && e.message || e));
  }
};

$('sFile').onchange = async e => {
  const f = e.target.files && e.target.files[0];
  if (!f) return;
  stopSource();
  fileUrl = URL.createObjectURL(f);
  vid.src = fileUrl; vid.loop = true;
  await vid.play().catch(() => { });
  begin('file', '동영상: ' + f.name);
  setPoseSrc('flow');
  e.target.value = '';
};

$('sDemo').onclick = () => {
  stopSource();
  $('pip').prepend(demoCv);
  demoT0 = performance.now();
  begin('demo', '데모 장면');
  setPoseSrc('sim');
};

$('stDet').textContent = '시작 전';
}
