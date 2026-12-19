/* End-to-end check: runs the simulator in a headless browser and prints the verification table.
   node test/sim.test.js [url]   (default http://localhost:8765/) */
const { chromium } = require('playwright');
(async () => {
  const url = (process.argv[2] || 'http://localhost:8765/') + '?autosim&fast&nodet' + (process.env.SEED ? '&seed=' + process.env.SEED : '');
  const b = await chromium.launch({ args: ['--use-gl=swiftshader', '--enable-unsafe-swiftshader'] });
  const p = await (await b.newContext({ viewport: { width: 1180, height: 820 } })).newPage();
  const errs = [];
  p.on('pageerror', e => errs.push('pageerror: ' + e.message));
  p.on('console', m => { if (m.type() === 'error') errs.push('console: ' + m.text()); });
  await p.goto(url);
  const t0 = Date.now();
  let rep = null, shots = 0;
  while (Date.now() - t0 < (+process.env.SIM_TIMEOUT || 900000)) {
    await p.waitForTimeout(5000);
    rep = await p.evaluate(() => window.__report || null);
    const st = await p.evaluate(() => document.getElementById('vTime').textContent + ' | ' + document.getElementById('stPose').textContent + ' | pts ' + document.getElementById('nPts').textContent + ' | fps ' + document.getElementById('nFps').textContent);
    process.stderr.write(st + '\n');
    if (process.env.SHOTS && shots < 12) await p.screenshot({ path: `sim_${String(shots++).padStart(2, '0')}.png` });
    if (rep || errs.length) break;
  }
  await p.screenshot({ path: 'sim_final.png' });
  require('fs').writeFileSync('trace.json', JSON.stringify(await p.evaluate(() => window.__trace || [])));
  if (errs.length) console.log(errs.slice(0, 10).join('\n'));
  if (rep) {
    for (const r of rep.rows) console.log(`${r.p == null ? '  ' : r.p ? 'OK' : 'NG'}  ${r.k}: ${Number.isFinite(r.v) ? r.v.toFixed(3) : r.v} ${r.u}`);
    console.log(JSON.stringify({ frames: rep.frames, nDepth: rep.nDepth, nObj: rep.nObj, lat: rep.lat, hold: rep.hold, fade: rep.fade }));
  }
  await b.close();
  process.exit(rep && rep.rows.every(r => r.p !== false) ? 0 : 1);
})();
