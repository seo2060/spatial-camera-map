/* Records the simulator as a camera video (.y4m, 320x240 @ 30 fps) plus, per frame, the true
   pose and the gyroscope reading, so the real camera path can be tested with Chromium's fake
   camera:  node test/record.js out_dir [url]   (SEED env picks the noise seed) */
const { chromium } = require('playwright');
const fs = require('fs'), path = require('path');
(async () => {
  const out = process.argv[2] || '.', url = (process.argv[3] || 'http://localhost:8765/') + '?nodet' + (process.env.SEED ? '&seed=' + process.env.SEED : '') + (process.env.ROOM ? '&room=' + process.env.ROOM : '') + (process.env.FOV ? '&fov=' + process.env.FOV : '');
  const W = 320, H = 240, FPS = 30;
  const b = await chromium.launch({ args: ['--enable-unsafe-swiftshader', '--ignore-gpu-blocklist'] });
  const p = await b.newPage();
  p.on('pageerror', e => console.error('PAGEERROR', e.message));
  await p.goto(url);
  await p.evaluate(([W, H]) => {
    const sim = new SCM.Sim({ camH: 1.25 });
    const c = document.createElement('canvas'); c.width = W; c.height = H;
    const g = c.getContext('2d', { willReadFrequently: true });
    const DEG = Math.PI / 180, q1c = [Math.sqrt(0.5), 0, 0, Math.sqrt(0.5)]; // conj of the app's q1
    const E = new THREE.Euler(), Q = new THREE.Quaternion();
    window.__rec = { sim, next() {
      sim.step(1 / 30);
      g.drawImage(sim.canvas, 0, 0, W, H);
      const d = g.getImageData(0, 0, W, H).data, n = W * H, yuv = new Uint8Array(n * 3 / 2);
      for (let i = 0; i < n; i++) yuv[i] = (0.257 * d[4 * i] + 0.504 * d[4 * i + 1] + 0.098 * d[4 * i + 2] + 16) | 0;
      for (let y = 0; y < H / 2; y++) for (let x = 0; x < W / 2; x++) {
        let r = 0, gg = 0, bb = 0;
        for (const [dx, dy] of [[0, 0], [1, 0], [0, 1], [1, 1]]) { const k = 4 * ((2 * y + dy) * W + 2 * x + dx); r += d[k]; gg += d[k + 1]; bb += d[k + 2]; }
        r /= 4; gg /= 4; bb /= 4;
        yuv[n + y * W / 2 + x] = (-0.148 * r - 0.291 * gg + 0.439 * bb + 128) | 0;
        yuv[n * 5 / 4 + y * W / 2 + x] = (0.439 * r - 0.368 * gg - 0.071 * bb + 128) | 0;
      }
      // device orientation that the app's conversion turns back into this gyroscope reading (portrait, angle 0)
      const qi = sim.imu(), M = SCM.G.qMul(qi, q1c);
      Q.set(M[0], M[1], M[2], M[3]); E.setFromQuaternion(Q, 'YXZ');
      const ori = { alpha: E.y / DEG, beta: E.x / DEG, gamma: -E.z / DEG };
      let s = ''; for (let i = 0; i < yuv.length; i += 8192) s += String.fromCharCode.apply(null, yuv.subarray(i, i + 8192));
      return { frame: btoa(s), t: sim.t, C: sim.pose.C, q: sim.pose.q, phase: sim.pose.phase, imu: qi, ori };
    } };
  }, [W, H]);
  const dur = await p.evaluate(() => __rec.sim.duration);
  const N = Math.round(dur * FPS);
  const fd = fs.openSync(path.join(out, 'sim.y4m'), 'w');
  fs.writeSync(fd, `YUV4MPEG2 W${W} H${H} F${FPS}:1 Ip A1:1 C420jpeg\n`);
  const meta = [];
  for (let k = 0; k < N; k++) {
    const r = await p.evaluate(() => __rec.next());
    fs.writeSync(fd, 'FRAME\n'); fs.writeSync(fd, Buffer.from(r.frame, 'base64'));
    delete r.frame; meta.push(r);
    if (k % 150 === 0) process.stderr.write(`frame ${k}/${N}\n`);
  }
  fs.closeSync(fd);
  fs.writeFileSync(path.join(out, 'sim_truth.json'), JSON.stringify({ fps: FPS, W, H, camH: 1.25, frames: meta }));
  await b.close();
})();
