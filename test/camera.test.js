/* Camera-path test: the recorded simulator video (test/record.js) is fed to the app as Chromium's
   fake camera, and device-orientation events are dispatched in real time from the recorded
   gyroscope readings, so the app runs exactly as on the iPad: "카메라로 시작", <video>,
   requestVideoFrameCallback, sensor conversion and timing.  The estimated pose is compared with
   the recorded truth.   node test/camera.test.js rec_dir [url]   */
const { chromium } = require('playwright');
const fs = require('fs'), path = require('path');
(async () => {
  const dir = process.argv[2], url = process.argv[3] || 'http://localhost:8765/';
  const truth = JSON.parse(fs.readFileSync(path.join(dir, 'sim_truth.json')));
  const F = truth.frames, N = F.length, FPS = truth.fps;
  const b = await chromium.launch({ args: ['--use-fake-ui-for-media-stream', '--use-fake-device-for-media-stream',
    '--use-file-for-fake-video-capture=' + path.join(dir, 'sim.y4m'), '--enable-unsafe-swiftshader', '--ignore-gpu-blocklist'] });
  const ctx = await b.newContext({ viewport: { width: 1180, height: 820 }, permissions: ['camera', 'accelerometer', 'gyroscope', 'magnetometer'] });
  await ctx.addInitScript(([ORI, N, FPS, det]) => {
    if (!det) window.DETECTOR = null; // the model is too slow on the software renderer here
    window.__camTrace = [];
    let k0 = null, t0 = 0;
    const orig = HTMLVideoElement.prototype.requestVideoFrameCallback;
    HTMLVideoElement.prototype.requestVideoFrameCallback = function (cb) {
      return orig.call(this, (now, m) => { k0 = m.mediaTime * FPS; t0 = m.captureTime || now; cb(now, m); });
    };
    // the orientation sensor runs on its own 60 Hz clock, like the iPad's
    setInterval(() => {
      if (k0 === null) return;
      const k = Math.floor(k0 + (performance.now() - t0) * FPS / 1000);
      if (k >= N) return;
      const o = ORI[Math.max(0, k)];
      window.dispatchEvent(new DeviceOrientationEvent('deviceorientation', { alpha: o.alpha, beta: o.beta, gamma: o.gamma, absolute: false }));
    }, 16);
  }, [F.map(f => f.ori), N, FPS, !!process.env.DET]);
  const p = await ctx.newPage();
  const errs = [];
  p.on('pageerror', e => { errs.push(e.message); console.error('PAGEERROR', e.message); });
  await p.goto(url);
  await p.fill('#camH', String(truth.camH)).catch(() => {});
  await p.evaluate(h => { const e = document.getElementById('camH'); e.value = h; e.dispatchEvent(new Event('input')); }, truth.camH);
  await p.click('#sCam');
  let shot = 0;
  for (;;) {
    await p.waitForTimeout(1000);
    const st = await p.evaluate(() => { const tr = window.__camTrace, l = tr[tr.length - 1]; return { n: tr.length, mt: l ? l.mt : 0, pose: document.getElementById('stPose').textContent, pts: document.getElementById('nPts').textContent, fps: document.getElementById('nFps').textContent }; });
    process.stderr.write(`${st.mt.toFixed(1)} s  frames ${st.n}  fps ${st.fps}  pts ${st.pts}  ${st.pose}\n`);
    if (process.env.SHOTS && st.mt > shot * 8 + 4) await p.screenshot({ path: `cam_${String(shot++).padStart(2, '0')}.png` });
    if (st.mt * FPS >= N - 3 || errs.length) break;
  }
  await p.screenshot({ path: 'cam_final.png' });
  const tr = (await p.evaluate(() => window.__camTrace)).filter(r => r.mt * FPS < N - 1);
  await b.close();
  // compare with the truth
  const DEG = Math.PI / 180, dist = (a, c) => Math.hypot(a[0] - c[0], a[1] - c[1], a[2] - c[2]);
  const qAng = (a, c) => { const d = Math.abs(a[0] * c[0] + a[1] * c[1] + a[2] * c[2] + a[3] * c[3]); return 2 * Math.acos(Math.min(1, d)); };
  let se = 0, sr = 0, n = 0, still = 0, rot = 0, okN = 0, seg = null;
  const rows = [];
  for (const r of tr) {
    const k = Math.min(N - 1, Math.round(r.mt * FPS)), g = F[k];
    const e = dist(r.C, g.C); se += e * e; sr += qAng(r.q, g.q) ** 2; n++; okN += r.ok ? 1 : 0;
    if (!seg || seg.phase !== g.phase) seg = { phase: g.phase, C: r.C, G: g.C };
    const disp = dist(r.C, seg.C);
    if (g.phase === 'still') still = Math.max(still, disp);
    if (g.phase === 'rotate') rot = Math.max(rot, Math.abs(disp - dist(g.C, seg.G)));
    rows.push({ t: +(k / FPS).toFixed(2), ph: g.phase, gt: g.C.map(v => +v.toFixed(3)), est: r.C.map(v => +v.toFixed(3)), e: +e.toFixed(3), ok: r.ok, nPts: r.nPts, nT: r.nT, inl: r.inl, imu: r.imu, ign: r.ign, fov: r.fov, recal: r.recal, dbg: r.dbg, ws: r.ws, rerr: +(qAng(r.q, g.q) / DEG).toFixed(2) });
  }
  fs.writeFileSync('cam_trace.json', JSON.stringify(rows));
  const last = tr[tr.length - 1], lastG = F[Math.min(N - 1, Math.round(last.mt * FPS))];
  const res = [
    ['처리한 프레임', n, '', n > N * 0.5],
    ['위치 추정 성공 비율', okN / n * 100, '%', okN / n > 0.8],
    ['현재 위치 오차', dist(last.C, lastG.C), 'm', null],
    ['전체 위치 오차 (RMS)', Math.sqrt(se / n), 'm', Math.sqrt(se / n) <= 0.2],
    ['정지 중 위치 흔들림 (최대)', still, 'm', still <= 0.03],
    ['제자리 회전 중 거짓 이동 (최대)', rot, 'm', rot <= 0.05],
    ['방향 오차 (RMS)', Math.sqrt(sr / n) / DEG, '°', Math.sqrt(sr / n) / DEG <= 1],
    ['지도 점 개수', last.nPts, '', last.nPts > 100],
  ];
  for (const [k, v, u, ok] of res) console.log(`${ok == null ? '  ' : ok ? 'OK' : 'NG'}  ${k}: ${typeof v === 'number' ? +v.toFixed(3) : v} ${u}`);
  if (errs.length) console.log('page errors:', errs);
})();
