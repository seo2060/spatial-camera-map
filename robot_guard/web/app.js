'use strict';
// Device names come from other people on the network, so they are only ever set as text, never as HTML.
const $ = s => document.querySelector(s);
function h(tag, props, ...kids) {
  const e = document.createElement(tag);
  for (const [k, v] of Object.entries(props || {})) {
    if (v === undefined || v === null || v === false) continue;
    if (k.startsWith('on')) e.addEventListener(k.slice(2), v);
    else if (k in e && k !== 'list') e[k] = v;
    else e.setAttribute(k, v);
  }
  e.append(...kids.flat().filter(x => x !== null && x !== undefined && x !== false));
  return e;
}

let S = null, busy = '', revealTimer = 0, toastTimer = 0, touched = 0, hiddenAt = 0;
// Where you left off: the open page and a device alias. Holds no address or name.
let { view = 'devices', sel = null } = (() => { try { return JSON.parse(localStorage.getItem('resume')) || {}; } catch { return {}; } })();
const drafts = {};           // device id -> { lang, code, dirty }. Memory only; the server keeps the saved copy
let job = null, jobFor = '', jobTimer = 0, saveTimer = 0;
const RISK = { high: 'High risk', mid: 'Caution', ok: 'OK' };

// ---------- iPad app: Face ID and the Secure Enclave key live on the native side ----------
const bridge = window.webkit && window.webkit.messageHandlers && window.webkit.messageHandlers.robotGuard;
const native = (op, more) => bridge.postMessage({ op, ...more });
let padId = null;
async function sign(purpose) {
  const { nonce } = await api('nonce');
  return { pad: padId, nonce, sig: await native('sign', { purpose, nonce }) };
}

function toast(msg) {
  $('#toast').textContent = msg;
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => { $('#toast').textContent = ''; }, 5000);
}
const remember = () => { try { localStorage.setItem('resume', JSON.stringify({ view, sel })); } catch { /* private browsing */ } };

async function api(path, body) {
  let r;
  try {
    r = await fetch('/api/' + path, body === undefined ? {} :
      { method: 'POST', headers: { 'Content-Type': 'application/json', 'X-RG': '1' }, body: JSON.stringify(body) });
  } catch { throw new Error('Cannot reach the server. Check that it is running and on the same Wi-Fi.'); }
  const d = await r.json().catch(() => ({}));
  if (!r.ok) {
    const e = new Error(d.error || 'The request failed.');
    e.need = d.need;
    throw e;
  }
  return d;
}

function setState(d) {
  S = d;
  clearTimeout(revealTimer);
  if (d.reveal) revealTimer = setTimeout(refresh, d.reveal * 1000 + 300);
  render();
}
async function refresh() {
  try {
    const d = await api('state');
    // redrawing would close the keyboard while you type
    if (document.activeElement && ['code', 'fcode'].includes(document.activeElement.id)) { S = d; return; }
    setState(d);
  } catch (e) { fail(e); }
}
function fail(e) {
  if (e.need === 'login') { if (S) showLogin('Locked. Log in to continue where you left off.'); return; }
  toast(e.message);
}
async function run(label, path, body, done) {
  if (busy) return;
  busy = label; render();
  try {
    const d = await api(path, body);
    busy = '';
    setState(d);
    if (done) toast(done);
  } catch (e) { busy = ''; if (S) render(); fail(e); }
}

// ---------- Login ----------
function showLogin(msg) {
  S = null; busy = ''; job = null; jobFor = '';
  clearTimeout(revealTimer); clearTimeout(jobTimer);
  document.querySelectorAll('dialog').forEach(d => d.remove());
  const err = h('p', { className: 'err', role: 'alert' }, msg || '');
  const pw = h('input', { type: 'password', autocomplete: 'current-password', required: true, maxLength: 256 });
  const btn = h('button', { className: padId ? '' : 'main', type: 'submit' }, padId ? 'Use password' : 'Log in');
  const enter = async get => {
    btn.disabled = true; err.textContent = '';
    try { const d = await api('login', await get()); pw.value = ''; touched = Date.now(); setState(d); }
    catch (e) {
      if (e.need === 'pair') { padId = null; await native('unpaired'); return showLogin(e.message); }
      err.textContent = e.message;
    }
    btn.disabled = false;
  };
  const face = padId && h('button', { className: 'main', type: 'button', onclick: () => enter(() => sign('login')) }, 'Unlock with Face ID');
  $('#app').replaceChildren(h('div', { className: 'login' }, h('form', {
    className: 'sheet', onsubmit: ev => { ev.preventDefault(); enter(async () => ({ password: pw.value })); } },
  h('h1', {}, 'Robot Guard'),
  h('p', {}, 'Privacy mode turns on when you log in. Device addresses and names stay hidden.'),
  face, h('label', {}, 'Password', pw), err, btn)));
  if (face) { if (!document.hidden && !msg) face.click(); } else if (!msg) pw.focus();
}
async function logout() {
  await saveDraft();
  try { await api('logout', {}); } catch { /* lock the screen even if the server is off */ }
  showLogin();
}

// ---------- Dialogs ----------
function dialog(...kids) {
  const d = h('dialog', { onclose: () => d.remove() }, ...kids);
  document.body.append(d);
  d.showModal();
  return d;
}
/** Turn on admin access if needed (Face ID or password), then run `then`. */
async function admin(then) {
  const go = async () => { try { await then(); } catch (e) { if (e.need === 'admin') { S.admin = 0; return admin(then); } fail(e); } };
  if (S.admin) return go();
  const err = h('p', { className: 'err', role: 'alert' });
  const pw = h('input', { type: 'password', autocomplete: 'current-password', required: true, maxLength: 256 });
  const btn = h('button', { className: padId ? '' : 'main', type: 'submit' }, padId ? 'Use password' : 'Turn on');
  const enter = async get => {
    btn.disabled = true; err.textContent = '';
    try { const r = await api('admin', await get()); d.close(); setState(r); await go(); }
    catch (e) { if (e.need === 'login') return fail(e); err.textContent = e.message; }
    btn.disabled = false;
  };
  const d = dialog(h('form', { onsubmit: ev => { ev.preventDefault(); enter(async () => ({ password: pw.value })); } },
    h('h2', {}, 'Turn on admin access'),
    h('p', {}, 'For 15 minutes you can show addresses, issue keys, set up remote access and run programs on your approved devices.'),
    padId && h('button', { type: 'button', className: 'main', onclick: () => enter(() => sign('admin')) }, 'Use Face ID'),
    h('label', {}, 'Password', pw), err,
    h('div', { className: 'row' }, btn, h('button', { type: 'button', onclick: () => d.close() }, 'Cancel'))));
}
function ask(title, text, ok, then) {
  const d = dialog(h('form', { onsubmit: ev => { ev.preventDefault(); d.close(); then(); } }, h('h2', {}, title), h('p', {}, text),
    h('div', { className: 'row' }, h('button', { className: 'danger' }, ok), h('button', { type: 'button', onclick: () => d.close() }, 'Cancel'))));
}
const copy = value => h('button', { type: 'button', onclick: async () => {
  try { await navigator.clipboard.writeText(value); toast('Copied.'); } catch { toast('Touch and hold the text to copy it.'); }
} }, 'Copy');
function showSecret(title, text, value) {
  dialog(h('form', { method: 'dialog' }, h('h2', {}, title), h('p', {}, text), h('output', {}, value),
    h('div', { className: 'row' }, copy(value), h('button', { className: 'main' }, 'Done'))));
}
const reveal = () => admin(async () => setState(await api('reveal', { on: true })));
const unlock = () => admin(async () => setState(await api('lock', { on: false })));
const issue = () => admin(async () => {
  const d = await api('token', {});
  refresh(); showSecret('Program token', 'Shown only once. Do not put it in code or on GitHub.', d.token);
});
const showKey = x => admin(async () => {
  const d = await api('key', { id: x.id });
  showSecret(`Device key for ${x.name}`, 'Enter it in the receiver program on the robot.', d.key);
});
const pair = () => admin(async () => {
  const { pub, name } = await native('key');
  const { id } = await api('pair', { pub, name });
  await native('paired', { id });
  padId = id;
  toast('Paired. Next time, unlock with Face ID.');
  refresh();
});

function setupSsh(x) {
  const err = h('p', { className: 'err', role: 'alert' });
  const user = h('input', { autocapitalize: 'none', autocomplete: 'off', spellcheck: false, required: true, maxLength: 32, placeholder: 'pi' });
  const btn = h('button', { className: 'main' }, 'Continue');
  const d = dialog(h('form', { onsubmit: async ev => {
    ev.preventDefault(); btn.disabled = true; err.textContent = '';
    try {
      const r = await api('ssh/setup', { id: x.id, user: user.value.trim() });
      d.close(); trustSsh(x, r);
    } catch (e) { err.textContent = e.message; btn.disabled = false; }
  } }, h('h2', {}, `Remote access to ${x.name}`),
  h('p', {}, 'SSH must be on, and you need to be able to log in to the device yourself once.'),
  h('label', {}, 'Login name on the device', user), err,
  h('div', { className: 'row' }, btn, h('button', { type: 'button', onclick: () => d.close() }, 'Cancel'))));
}
function trustSsh(x, r) {
  const err = h('p', { className: 'err', role: 'alert' });
  const btn = h('button', { className: 'main' }, 'They match, connect');
  const d = dialog(h('form', { onsubmit: async ev => {
    ev.preventDefault(); btn.disabled = true; err.textContent = '';
    try { const s = await api('ssh/trust', { id: x.id, fingerprint: r.fingerprint }); d.close(); setState(s); toast('Remote access is on.'); }
    catch (e) { err.textContent = e.message; btn.disabled = false; }
  } }, h('h2', {}, 'Allow this server on the device'),
  h('p', {}, '1. Log in to the device yourself and run this. It adds a key for this server.'),
  h('output', {}, r.command), h('div', { className: 'row' }, copy(r.command)),
  h('p', {}, '2. On the device, run ssh-keygen -lf /etc/ssh/ssh_host_ed25519_key.pub and compare it with:'),
  h('output', {}, r.fingerprint), err,
  h('div', { className: 'row' }, btn, h('button', { type: 'button', onclick: () => d.close() }, 'Cancel'))));
}

// ---------- Shared pieces ----------
const title = d => d.approved ? d.name : d.self ? 'This server' : d.here ? 'This iPad' : d.vendor;
const hid = (v, size) => S.reveal ? h('span', { className: 'mono' }, v || 'None')
  : h('span', { className: 'redact ' + size, role: 'img', 'aria-label': 'Hidden' });
const when = t => t ? new Date(t * 1000).toLocaleString('en', { month: 'short', day: 'numeric', hour: 'numeric', minute: '2-digit' }) : '';
const count = (n, one, many) => `${n} ${n === 1 ? one : many}`;
function uptime(s) {
  if (s == null) return '—';
  const d = Math.floor(s / 86400), hr = Math.floor(s % 86400 / 3600), m = Math.floor(s % 3600 / 60);
  return d ? `${d}d ${hr}h` : hr ? `${hr}h ${m}m` : `${m}m`;
}

function triad() {
  const mine = S.devices.filter(d => d.approved);
  const probed = mine.filter(d => d.probed);
  const risky = mine.filter(d => d.findings.some(f => f.risk === 'high')).length;
  const conf = S.devices.filter(d => d.conflict).length;
  const on = mine.filter(d => d.online).length;
  const cell = (name, text, c) => h('div', {}, h('h2', {}, name), h('p', { className: c }, text));
  return h('div', { className: 'triad' },
    !probed.length ? cell('Confidentiality', 'No devices checked', '') : risky ? cell('Confidentiality', count(risky, 'device', 'devices') + ' at high risk', 'bad')
      : cell('Confidentiality', `No high risks in ${count(probed.length, 'device', 'devices')}`, 'good'),
    !S.audit_ok ? cell('Integrity', 'Log was altered', 'bad') : conf ? cell('Integrity', count(conf, 'identity', 'identities') + ' in doubt', 'bad')
      : cell('Integrity', 'Log intact', 'good'),
    S.locked ? cell('Availability', 'Robot access blocked', 'bad') : !mine.length ? cell('Availability', 'No approved devices', '')
      : !S.scanned ? cell('Availability', 'Scan needed', '') : cell('Availability', `${on} of ${mine.length} online`, on === mine.length ? 'good' : 'bad'));
}

// ---------- Devices ----------
function devices() {
  const row = d => {
    const hi = d.findings.filter(f => f.risk === 'high').length;
    const st = d.conflict ? 'Identity in doubt' : hi ? count(hi, 'high risk', 'high risks') : '';
    return h('li', {}, h('button', { 'aria-pressed': String(sel === d.id), onclick: () => { sel = d.id; remember(); render(); if (innerWidth <= 860) $('#detail').scrollIntoView(); } },
      h('b', {}, title(d)), h('span', { className: st ? 'bad' : 'note' }, st || (d.approved ? (d.online ? 'Online' : S.scanned ? 'Offline' : '') : '')),
      h('span', { className: 'note' }, d.approved ? `${S.roles[d.role]}, ${d.vendor}` : `Alias ${d.id}`)));
  };
  const mine = S.devices.filter(d => d.approved), rest = S.devices.filter(d => !d.approved);
  const cur = S.devices.find(d => d.id === sel);
  const scan = h('button', { className: 'main', disabled: !!busy, onclick: () => run('scan', 'scan', {}) }, busy === 'scan' ? 'Scanning…' : S.scanned ? 'Scan again' : 'Scan network');
  return h('div', { className: 'view split' },
    h('div', { className: 'col', id: 'devcol' },
      h('div', { className: 'head' }, h('div', {}, h('h1', {}, 'Devices'), h('p', { className: 'note' }, S.scanned ? `Scanned ${when(S.scanned)}` : 'This network has not been scanned yet.')), scan),
      mine.length ? [h('h2', { className: 'group' }, 'Approved'), h('ul', { className: 'list' }, mine.map(row))] : null,
      rest.length ? [h('h2', { className: 'group' }, 'Not approved'), h('ul', { className: 'list' }, rest.map(row)),
        h('p', { className: 'note' }, 'Unapproved devices are never checked or saved to disk. This list is cleared when you log out.')] : null),
    h('div', { className: 'col', id: 'detail' }, cur ? detail(cur) : S.devices.length
      ? h('p', { className: 'note' }, 'Select a device to see its details and security check.') : null));
}

function detail(d) {
  const info = h('dl', {}, ...[['Vendor', d.vendor], ['Alias', h('span', { className: 'mono' }, d.id)], ['IP address', hid(d.ip, 's')],
    ['MAC address', hid(d.mac, 'm')], ['Network name', hid(d.host, 'm')]].flatMap(([k, v]) => [h('dt', {}, k), h('dd', {}, v)]));
  return h('article', { className: 'paper' },
    h('div', {}, h('h2', {}, title(d)), h('p', { className: 'note' }, d.approved ? S.roles[d.role] : 'Not approved')),
    d.conflict ? h('p', { className: 'warn' }, d.conflict) : null, info, d.approved ? [checked(d), ownership(d), remote(d), manage(d)] : approveForm(d));
}

function ownership(d) {
  return h('div', { className: 'form' }, h('h3', {}, 'Ownership'),
    h('label', { className: 'check' },
      h('input', { type: 'checkbox', checked: d.owned,
        onchange: () => admin(() => run('attest', 'attest', { id: d.id, owned: !d.owned },
          d.owned ? 'Ownership confirmation withdrawn.' : 'Ownership confirmed.')) }),
      h('span', {}, 'I own this device, or I am authorized over it. I confirm before controlling it.')),
    h('p', { className: 'note' }, d.owned
      ? 'Confirmed, and recorded in the activity log. Control still needs the device to have installed this server’s key.'
      : 'Not confirmed. Remote access and running programs stay off until you confirm. This checkbox is only a record — it never opens anyone else’s device.'));
}

function checked(d) {
  return h('div', { className: 'form' }, h('h3', {}, 'Security check'),
    h('p', { className: 'note' }, !d.probed ? 'Checks whether ports common on robots are open. It never tries to log in or attack.'
      : d.findings.length ? `Checked ${when(d.probed)}. Services are guessed from the port number.` : `Checked ${when(d.probed)}. No open ports found.`),
    d.findings.length ? h('div', {}, d.findings.map(f => h('div', { className: 'find' },
      h('b', {}, h('span', { className: 'risk-' + f.risk }, RISK[f.risk]), ` ${f.service} (port ${f.port})`), h('span', {}, f.why), h('span', { className: 'note' }, f.fix)))) : null,
    h('div', { className: 'row' }, h('button', { className: 'main', disabled: !!busy, onclick: () => run('probe', 'probe', { id: d.id }) }, busy === 'probe' ? 'Checking…' : d.probed ? 'Check again' : 'Check device')));
}
function remote(d) {
  const on = d.ssh && d.ssh.ready;
  return h('div', { className: 'form' }, h('h3', {}, 'Remote access'),
    h('p', { className: 'note' }, on ? `On. Signs in as ${d.ssh.user} (${d.ssh.system}).` : 'Off. Turn it on to write and run programs on this device from the iPad.'),
    h('div', { className: 'row' }, on
      ? [h('button', { className: 'main', onclick: () => go('program') }, 'Open Program'),
        h('button', { onclick: () => go('fleet') }, 'Fleet'),
        h('button', { onclick: () => ask('Turn off remote access?', 'The key is deleted here. Also remove the line ending in robot-guard from ~/.ssh/authorized_keys on the device.', 'Turn off', () => run('ssh', 'ssh/forget', { id: d.id })) }, 'Turn off')]
      : d.owned ? h('button', { onclick: () => admin(async () => setupSsh(d)) }, 'Set up')
        : h('span', { className: 'note' }, 'Confirm ownership above to set up remote access.')));
}
function manage(d) {
  return h('div', { className: 'row' }, h('button', { onclick: () => showKey(d) }, 'Show device key'),
    h('button', { disabled: !!busy, onclick: () => ask(`Remove approval for ${d.name}?`, 'Its device key and remote access stop working.', 'Remove', () => run('remove', 'remove', { id: d.id }, 'Approval removed.')) }, 'Remove approval'));
}

function approveForm(d) {
  const name = h('input', { id: 'f-name', maxLength: 40, required: true, placeholder: 'Desk robot arm', autocomplete: 'off' });
  const role = h('select', { id: 'f-role' }, Object.entries(S.roles).map(([k, v]) => h('option', { value: k }, v)));
  const ok = h('input', { id: 'f-ok', type: 'checkbox', required: true });
  return h('form', { className: 'form', onsubmit: ev => {
    ev.preventDefault();
    run('approve', 'approve', { id: d.id, name: name.value, role: role.value, consent: ok.checked }, 'Approved.');
  } }, h('h3', {}, 'Approve as my device'), h('label', {}, 'Name', name), h('label', {}, 'Role', role),
  h('label', { className: 'check' }, ok, h('span', {}, 'I own this device, or its owner allows me to check and control it.')),
  h('div', { className: 'row' }, h('button', { className: 'main', disabled: !!busy }, 'Approve')));
}

// ---------- Program: write and run code on a device ----------
const STARTER = { python: 'import platform\n\nprint("Hello from", platform.node())\n', shell: 'uname -a\nuptime\n' };
let editor = null, editorFor = '';

async function saveDraft() {
  clearTimeout(saveTimer);
  for (const [id, d] of Object.entries(drafts)) {
    if (!d.dirty) continue;
    d.dirty = false;
    try { await api('draft', { id, lang: d.lang, code: d.code }); } catch { d.dirty = true; }
  }
}
function changed(id) {
  drafts[id].code = editor.value; drafts[id].dirty = true;
  clearTimeout(saveTimer);
  saveTimer = setTimeout(saveDraft, 1000);
}
const QUOTES = { '\u201c': '"', '\u201d': '"', '\u2018': "'", '\u2019': "'" };
function makeEditor(id) {
  editorFor = id;
  editor = h('textarea', { id: 'code', 'aria-label': 'Program', spellcheck: false, autocapitalize: 'none', autocomplete: 'off', autocorrect: 'off', maxLength: 32000,
    value: drafts[id].code,
    oninput: ev => {
      const q = QUOTES[ev.data], at = editor.selectionStart;      // the iPad keyboard types curly quotes, which break code
      if (q && at) editor.setRangeText(q, at - 1, at, 'end');
      changed(id);
    },
    onkeydown: ev => {
      if (ev.key !== 'Tab' || ev.shiftKey || ev.isComposing) return;
      ev.preventDefault(); editor.setRangeText('    ', editor.selectionStart, editor.selectionEnd, 'end'); changed(id);
    } });
}
function program() {
  const ready = S.devices.filter(d => d.ssh && d.ssh.ready);
  if (!ready.length) return h('div', { className: 'view' }, h('div', { className: 'text' }, h('section', {}, h('h1', {}, 'Program'),
    h('p', {}, 'Write a program here and run it on your robot. First approve a device and set up its remote access.'),
    h('div', { className: 'row' }, h('button', { className: 'main', onclick: () => go('devices') }, 'Choose a device')))));
  const d = ready.find(x => x.id === sel) || ready[0];
  if (sel !== d.id) { sel = d.id; remember(); }
  if (jobFor !== d.id) { jobFor = d.id; job = null; poll(); }
  const draft = drafts[d.id];
  if (draft && editorFor !== d.id) makeEditor(d.id);
  const running = job && job.state === 'running';
  return h('div', { className: 'view program' }, h('h1', { className: 'head' }, 'Program'),
    h('div', { className: 'bar' },
      h('label', {}, 'Device', h('select', { onchange: ev => { sel = ev.target.value; remember(); render(); } }, ready.map(x => h('option', { value: x.id, selected: x.id === d.id }, x.name)))),
      h('label', {}, 'Language', h('select', { disabled: !draft, onchange: ev => {
        const fresh = draft.code === STARTER[draft.lang];
        draft.lang = ev.target.value;
        if (fresh) { draft.code = STARTER[draft.lang]; editorFor = ''; }
        draft.dirty = true; saveDraft(); render();
      } }, [['python', 'Python 3'], ['shell', 'Shell']].map(([k, v]) => h('option', { value: k, selected: !!draft && draft.lang === k }, v)))),
      h('span', { className: 'grow' }),
      running ? h('button', { className: 'danger', onclick: () => run('', 'stop', { id: d.id }).then(poll) }, 'Stop program')
        : h('button', { className: 'main', disabled: !draft || !!busy || S.locked, onclick: () => start(d) }, 'Run')),
    draft ? editor : h('p', { className: 'note' }, 'Loading…'),
    h('p', { id: 'jobline', className: 'note', role: 'status' }, jobText()),
    h('pre', { id: 'out', tabIndex: 0, 'aria-label': 'Output' }, job ? job.out : ''));
}
function jobText() {
  if (S.locked) return 'Robot access is blocked. Allow it on the Access page to run programs.';
  if (!job) return 'Output appears here. The program keeps running if you leave the app, for up to 30 minutes.';
  if (job.state === 'running') return `Running since ${when(job.start)}. It keeps running if you leave the app.`;
  return job.why || (job.code ? `Ended with exit code ${job.code}.` : `Finished ${when(job.end)}.`);
}
const start = d => admin(async () => {
  clearTimeout(saveTimer);
  const x = drafts[d.id];
  const s = await api('run', { id: d.id, lang: x.lang, code: x.code });
  x.dirty = false; job = null; editor.blur();
  setState(s); poll();
});
async function poll() {
  clearTimeout(jobTimer);
  const id = jobFor;
  if (!S || view !== 'program' || !id || document.hidden) return;
  try {
    const r = await api('job', { id });
    if (id !== jobFor || !S || view !== 'program') return;
    const was = job && job.state;
    job = r.job;
    const fresh = !drafts[id];
    if (fresh) drafts[id] = r.draft ? { ...r.draft } : { lang: 'python', code: STARTER.python };
    if (fresh || was !== (job && job.state)) render();
    else if (job && $('#out').textContent !== job.out) {
      const o = $('#out'), end = o.scrollHeight - o.scrollTop - o.clientHeight < 30;
      o.textContent = job.out;
      if (end) o.scrollTop = o.scrollHeight;
    }
    if (job && job.state === 'running') jobTimer = setTimeout(poll, 700);
  } catch (e) { fail(e); if (S) jobTimer = setTimeout(poll, 5000); }
}

// ---------- Access ----------
function access() {
  const mine = S.devices.filter(d => d.approved);
  const n = (mine.find(d => d.role === 'arm') || mine[0] || { name: 'My robot arm' }).name;
  return h('div', { className: 'view' }, h('div', { className: 'text' },
    h('section', {}, h('h1', {}, 'Access'), h('h2', {}, 'Admin access'),
      h('p', {}, S.admin ? 'On. You have full control of your approved devices until it ends, 15 minutes after you turned it on.' : 'Off. It turns on when an action needs it, after Face ID or your password.'),
      h('div', { className: 'row' }, S.admin ? h('button', { onclick: () => run('admin', 'admin', { on: false }) }, 'Turn off now') : h('button', { className: 'main', onclick: () => admin(async () => {}) }, 'Turn on')),
      h('p', { className: 'note' }, 'Admin access covers devices you approved and installed a key on. It cannot open anyone else’s devices.')),
    h('section', {}, h('h2', {}, 'Robot access'),
      h('p', {}, S.locked ? 'Blocked. No program can connect to any device.' : 'Allowed. Programs with the token, and programs you run here, can reach approved devices.'),
      h('div', { className: 'row' }, S.locked ? h('button', { className: 'main', onclick: unlock }, 'Allow robot access')
        : h('button', { className: 'danger', disabled: !!busy, onclick: () => run('lock', 'lock', { on: true }, 'Robot access blocked. Running programs were stopped.') }, 'Block all robots')),
      h('p', { className: 'note' }, 'This is not an emergency stop. A robot that could hurt someone needs a physical button that cuts its power.')),
    h('section', {}, h('h2', {}, 'Paired iPads'),
      S.pads.length ? h('table', {}, h('tbody', {}, S.pads.map(p => h('tr', {}, h('td', {}, p.name + (p.id === padId ? ' (this iPad)' : '')), h('td', { className: 'note' }, `Paired ${when(p.t)}`),
        h('td', {}, h('button', { onclick: () => admin(async () => { const s = await api('unpair', { id: p.id }); if (p.id === padId) { padId = null; await native('unpaired'); } setState(s); }) }, 'Remove'))))))
        : h('p', {}, 'None.'),
      bridge && !padId ? h('div', { className: 'row' }, h('button', { className: 'main', onclick: pair }, 'Pair this iPad'))
        : !bridge ? h('p', { className: 'note' }, 'Face ID login needs the Robot Guard iPad app. In a browser, use the password.') : null),
    h('section', {}, h('h2', {}, 'Token for Python programs'), h('p', {}, S.token ? 'Issued. If it was lost or leaked, issue a new one.' : 'Not issued yet.'),
      h('div', { className: 'row' }, h('button', { onclick: issue }, S.token ? 'Issue new token' : 'Issue token')),
      h('pre', {}, `from link import Guard, Link\n\nguard = Guard('${location.origin}', token, 'ca.crt')\narm = guard.device(${JSON.stringify(n)})\n\nwith Link(arm['ip'], arm['key'], guard=guard) as link:\n    link.send([0.0, 1.45, -1.48, 0.0, -1.54, -3.14])`),
      h('p', { className: 'note' }, 'Every command is signed and numbered, so the robot refuses forged and replayed ones. It also stops after 0.3 seconds without a command. Run Receiver from link.py on the robot.'))));
}

// ---------- Privacy ----------
function privacy() {
  const ul = (...a) => h('ul', {}, a.map(x => h('li', {}, x)));
  return h('div', { className: 'view' }, h('div', { className: 'text' },
    h('section', {}, h('h1', {}, 'Privacy mode'), h('p', {}, 'It turns on the moment you log in. Inside this app it means:'),
      ul('IP addresses, MAC addresses and network names are hidden. Devices appear by alias.', 'Your iPad’s IP address is never logged.', 'Nothing is sent to outside servers.',
        'No addresses or names are saved on the iPad. The screen is covered when you leave the app, and after 1 minute away you unlock again.')),
    h('section', {}, h('h2', {}, 'What this app cannot do'),
      h('p', {}, 'No app can make an iPad impossible to track. Your router can see that the iPad is connected, and this app cannot change the IP address that other apps and websites see. These iPad settings reduce that.')),
    h('section', {}, h('h2', {}, 'Settings to turn on yourself'),
      h('ol', {}, ['Settings > Wi-Fi > ⓘ next to your network > Private Wi-Fi Address: Fixed or Rotating. Rotating reduces tracking more on public Wi-Fi.',
        'On the same screen, Limit IP Address Tracking: on. This hides your IP address from known trackers.',
        'Settings > your name > iCloud > Private Relay: on. This hides your IP address from sites you visit in Safari. It needs iCloud+ and is not available everywhere.',
        'To hide the IP address of every app, you need a VPN you trust. The VPN company can then see your connections.'].map(x => h('li', {}, x)))),
    h('section', {}, h('h2', {}, 'Rules this app enforces'),
      ul('Only devices you own or may manage are checked and controlled. The server refuses the rest.', 'Other people’s devices are never saved.',
        'When it finds a weakness, it explains the fix, not the attack.', 'Important actions are logged, and changes to the log show. That includes your own actions.'))));
}

// ---------- Log ----------
function log() {
  return h('div', { className: 'view' }, h('div', { className: 'text' }, h('section', {}, h('h1', {}, 'Log'),
    h('p', { className: S.audit_ok ? 'note' : 'warn' }, S.audit_ok ? 'Entries are chained together, so a warning appears here if any are edited or deleted. Shows the latest 100.'
      : 'Entries were edited or deleted. Check whether someone else used the server computer, then change the password.'),
    h('table', {}, h('thead', {}, h('tr', {}, ['Time', 'Action', 'Details'].map(x => h('th', { scope: 'col' }, x)))),
      h('tbody', {}, S.audit.map(a => h('tr', {}, h('td', { className: 'mono' }, when(a.t)), h('td', {}, a.event), h('td', {}, a.detail + (a.ok ? '' : ' (altered)')))))))));
}

// ---------- Fleet: every enrolled host, managed together ----------
// A neutral in-app badge (this app's own shield), top-left. Not the emblem of any real agency.
const BADGE_SVG = '<svg viewBox="0 0 24 24" width="18" height="18" aria-hidden="true" focusable="false">'
  + '<path d="M12 2 20 5v6c0 5-3.4 8.3-8 11-4.6-2.7-8-6-8-11V5z" fill="none" stroke="currentColor" stroke-width="1.6" stroke-linejoin="round"/>'
  + '<path d="M8.4 12.2 11 14.8 15.8 9.6" fill="none" stroke="currentColor" stroke-width="1.6" stroke-linecap="round" stroke-linejoin="round"/></svg>';
function brand() {
  const e = h('span', { className: 'brand', 'aria-label': 'Robot Guard' });
  e.innerHTML = BADGE_SVG;                      // constant literal, no user data
  e.append('Robot Guard');
  return e;
}

let picked = new Set();                                   // selected device ids, memory only
let fcmd = { lang: 'shell', code: 'uptime\ndf -h /\n' };  // the command, memory only (nothing stored on the iPad)
const runStatus = ready => run('status', 'status', { ids: [...(picked.size ? picked : new Set(ready.map(d => d.id)))] });
const runFleet = ready => admin(async () => {
  const ids = [...(picked.size ? picked : new Set(ready.map(d => d.id)))];
  busy = 'fleet'; render();
  try { setState(await api('fleet/run', { ids, lang: fcmd.lang, code: fcmd.code })); busy = ''; }
  catch (e) { busy = ''; if (S) render(); fail(e); }
});
function fleet() {
  const ready = S.devices.filter(d => d.ssh && d.ssh.ready);
  picked = new Set([...picked].filter(id => ready.some(d => d.id === id)));
  if (!ready.length) return h('div', { className: 'view' }, h('div', { className: 'text' }, h('section', {}, h('h1', {}, 'Fleet'),
    h('p', {}, 'Manage all your enrolled hosts together: see their status at a glance and run one command across them.'),
    h('p', { className: 'note' }, 'No hosts are connected yet. Approve a computer and set up its remote access on the Devices page.'),
    h('div', { className: 'row' }, h('button', { className: 'main', onclick: () => go('devices') }, 'Go to Devices')))));
  const allOn = ready.every(d => picked.has(d.id));
  const cell = (v, cls) => h('td', { className: cls || '' }, v == null || v === '' ? '—' : v);
  const row = d => {
    const st = d.ssh.status, err = st && st.error;
    return h('tr', {},
      h('td', {}, h('input', { type: 'checkbox', checked: picked.has(d.id), 'aria-label': `Select ${d.name}`,
        onchange: e => { e.target.checked ? picked.add(d.id) : picked.delete(d.id); render(); } })),
      h('td', {}, h('b', {}, d.name), ' ', h('span', { className: 'note' }, S.roles[d.role])),
      err ? h('td', { className: 'bad' }, 'Offline') : cell(st && st.kernel, 'mono'),
      cell(st && !err ? uptime(st.up) : null), cell(st && !err ? st.load : null),
      cell(st && !err && st.disk != null ? st.disk + '%' : null, st && st.disk >= 90 ? 'bad' : ''),
      cell(st && !err && st.mem != null ? st.mem + '%' : null, st && st.mem >= 90 ? 'bad' : ''),
      h('td', {}, d.ssh.running ? h('span', { className: 'badge good' }, 'running') : ''));
  };
  const code = h('textarea', { id: 'fcode', 'aria-label': 'Command', spellcheck: false, autocapitalize: 'none', autocomplete: 'off', autocorrect: 'off',
    maxLength: 32000, value: fcmd.code, oninput: e => { fcmd.code = e.target.value; } });
  const n = picked.size || ready.length;
  return h('div', { className: 'view' }, h('div', { className: 'text wide' },
    h('div', { className: 'head' }, h('h1', {}, 'Fleet'),
      h('button', { disabled: !!busy, onclick: () => runStatus(ready) }, busy === 'status' ? 'Checking…' : 'Refresh status')),
    h('div', { className: 'scroll-x' }, h('table', { className: 'fleet' },
      h('thead', {}, h('tr', {}, h('th', {}, h('input', { type: 'checkbox', checked: allOn, 'aria-label': 'Select all',
        onchange: e => { picked = e.target.checked ? new Set(ready.map(d => d.id)) : new Set(); render(); } })),
      ...['Host', 'System', 'Uptime', 'Load', 'Disk', 'Memory', ''].map(x => h('th', { scope: 'col' }, x)))),
      h('tbody', {}, ready.map(row)))),
    h('section', {}, h('h2', {}, 'Run a command on the fleet'),
      h('div', { className: 'bar' },
        h('label', {}, 'Language', h('select', { onchange: e => { fcmd.lang = e.target.value; render(); } }, [['shell', 'Shell'], ['python', 'Python 3']].map(([k, v]) => h('option', { value: k, selected: fcmd.lang === k }, v)))),
        h('span', { className: 'grow' }),
        h('button', { className: 'main', disabled: !!busy || S.locked, onclick: () => runFleet(ready) }, busy === 'fleet' ? `Running on ${n}…` : picked.size ? `Run on ${n} selected` : `Run on all ${ready.length}`)),
      code,
      h('p', { className: 'note' }, S.locked ? 'Robot access is blocked. Allow it on the Access page to run commands.' : 'Runs on every selected host at once, each up to 60 seconds. Output is collected below.')),
    S.fleet ? h('section', {}, h('h2', {}, 'Results'),
      S.fleet.results.map(r => { const d = ready.find(x => x.id === r.alias); return h('details', { open: r.code !== 0 },
        h('summary', {}, h('b', {}, d ? d.name : r.alias), ' ', h('span', { className: r.code ? 'bad' : 'good' }, r.code ? `exit code ${r.code}` : 'OK')),
        h('pre', {}, r.out || '(no output)')); }),
      h('p', { className: 'note' }, `Ran ${when(S.fleet.t)}.`)) : null));
}

// ---------- Security: the self-test score (performance weighting) ----------
function security() {
  const r = S.selftest;
  const cmd = `python3 audit.py --url ${location.origin} --ca ~/.robot_guard/ca.crt --password …`;
  return h('div', { className: 'view' }, h('div', { className: 'text' },
    h('section', {}, h('h1', {}, 'Security self-test'),
      h('p', {}, 'A separate tool, audit.py, fires known abnormal and unauthorized access attempts at this server — password guessing, forged requests, replayed tokens, acting without authorization — and scores how well the design blocks and logs them. It does not break in; it checks that each attempt is refused.'),
      h('p', { className: 'note' }, 'Run it on the server computer, then reload this page:'),
      h('pre', {}, cmd)),
    r ? [
      h('section', {}, h('h2', {}, 'Performance weighting'),
        h('div', { className: 'score' }, h('div', { className: 'score-n ' + (r.score >= 90 ? 'good' : r.score >= 70 ? '' : 'bad') }, r.score), h('div', {}, h('b', {}, '/ 100'), h('br'), h('span', { className: 'note' }, `${r.passed} of ${r.total} defenses held${r.had_password ? '' : ' — run with --password for the full set'}`))),
        r.categories.map(c => h('div', { className: 'meter' },
          h('div', { className: 'meter-head' }, h('span', {}, c.name), h('span', { className: 'note' }, c.pct + '%')),
          h('div', { className: 'bar-track' }, h('div', { className: 'bar-fill ' + (c.pct >= 90 ? 'good' : c.pct >= 70 ? '' : 'bad'), style: `width:${c.pct}%` }))))),
      r.failures.length ? h('section', {}, h('h2', { className: 'bad' }, 'Defenses that failed'),
        h('p', { className: 'note' }, 'An attempt got through. Fix these before relying on the server.'),
        h('ul', {}, r.failures.map(f => h('li', { className: 'bad' }, f)))) : h('p', { className: 'good' }, 'Every attempt was blocked.'),
      h('p', { className: 'note' }, `Last run ${when(r.t)}.`),
    ] : h('p', { className: 'note' }, 'No self-test has been run yet.')));
}

// ---------- Defense: watch, block and keep a record of attackers hitting this server ----------
let blockIp = '';
let fw = '';                 // the firewall block list, shown after you ask for it
function defense() {
  const d = (S.defense || { sources: [], threshold: 8 });
  const rows = d.sources || [];
  const blocked = rows.filter(r => r.blocked);
  const doBlock = () => { if (!blockIp.trim()) return; admin(async () => { const r = await api('block', { ip: blockIp }); blockIp = ''; setState(r); }); };
  const doUnblock = ip => admin(async () => setState(await api('unblock', { ip })));
  const showFirewall = () => admin(async () => { fw = (await api('defense/export', {})).firewall; render(); });
  return h('div', { className: 'view' }, h('div', { className: 'text' },
    h('section', {}, h('h1', {}, 'Defense'),
      h('p', {}, 'This watches for abnormal access to this server — wrong passwords, forged requests, DNS rebinding, wrong tokens, tries to reach server files. After ' + d.threshold + ' tries from one address it blocks that address and records what it did, so you can block it at your firewall and report it.'),
      h('p', { className: 'note' }, 'It only refuses incoming traffic. It never scans, reaches, or controls anyone else\u2019s computer \u2014 hacking back would be illegal. This is defense, not counter-attack.')),
    h('section', {},
      h('h2', {}, 'Block an address'),
      h('div', { className: 'blockrow' },
        h('input', { id: 'f-blockip', type: 'text', inputMode: 'decimal', placeholder: '192.168.0.42',
          value: blockIp, oninput: e => { blockIp = e.target.value; } }),
        h('button', { onclick: doBlock }, 'Block')),
      h('p', { className: 'note' }, 'Your own computer is never blocked, and a good sign-in clears an address.')),
    h('section', {},
      h('div', { className: 'head-row' }, h('h2', {}, `Sources (${rows.length})`),
        blocked.length ? h('button', { className: 'small', onclick: showFirewall }, 'Firewall block list') : null),
      rows.length ? h('div', { className: 'scroll-x' }, h('table', { className: 'fleet' },
        h('thead', {}, h('tr', {}, ['Address', 'Tries', 'What they tried', 'Last seen', ''].map(t => h('th', {}, t)))),
        h('tbody', {}, rows.map(r => h('tr', {},
          h('td', {}, h('code', {}, r.ip)),
          h('td', {}, String(r.count)),
          h('td', {}, (r.rules || []).join('; ')),
          h('td', {}, when(r.last)),
          h('td', {}, r.blocked
            ? h('button', { className: 'small', onclick: () => doUnblock(r.ip) }, 'Unblock')
            : h('span', { className: 'badge' }, 'watching'))))))) : h('p', { className: 'note' }, 'No abnormal access seen yet.')),
    fw ? h('section', {}, h('h2', {}, 'Firewall block list'),
      h('p', { className: 'note' }, 'Review, then run these on the server computer as Administrator (Windows) or root (Linux). They block only incoming traffic from these addresses.'),
      h('pre', { className: 'wrap' }, fw)) : null));
}

const VIEWS = { devices: ['Devices', devices], fleet: ['Fleet', fleet], program: ['Program', program], access: ['Access', access], defense: ['Defense', defense], security: ['Security', security], privacy: ['Privacy', privacy], log: ['Log', log] };
if (!VIEWS[view]) view = 'devices';
function go(v) { view = v; remember(); render(); if (v === 'program') poll(); }
function render() {
  if (!S) return;
  // keep typed values, focus and scroll position across redraws
  const keep = [...document.querySelectorAll('#app .paper [id^=f-]')].map(e => [e.id, e.type === 'checkbox' ? e.checked : e.value]);
  const same = $('.paper') && $('.paper').dataset.id === sel, focus = document.activeElement && document.activeElement.id;
  const top = ['#devcol', '#detail', '.view', '.scroll-x', '#code', '#out'].map(q => [q, $(q) ? $(q).scrollTop : 0]), was = $('.shell') && $('.shell').dataset.view;
  const band = h('div', { className: 'band' + (S.reveal ? ' open' : '') }, brand(),
    h('span', {}, S.reveal ? 'Addresses showing, hiding again soon' : 'Privacy mode on'), S.admin ? h('span', {}, 'Admin access on') : null,
    h('span', {}, S.demo ? 'Preview with a fake network' : 'Private network only'), h('span', { className: 'grow' }),
    S.reveal ? h('button', { onclick: () => run('reveal', 'reveal', { on: false }) }, 'Hide now') : h('button', { onclick: reveal }, 'Show addresses'));
  $('#app').replaceChildren(h('div', { className: 'shell', 'data-view': view }, band, triad(), h('div', { className: 'body' },
    h('nav', { 'aria-label': 'Main' }, Object.entries(VIEWS).map(([k, [t]]) => h('button', { 'aria-current': k === view ? 'page' : null, onclick: () => go(k) }, t)),
      h('button', { className: 'end', onclick: logout }, 'Log out')), VIEWS[view][1]())));
  if ($('.paper')) $('.paper').dataset.id = sel;
  if (same) for (const [id, v] of keep) { const e = document.getElementById(id); if (e) e[e.type === 'checkbox' ? 'checked' : 'value'] = v; }
  if (was === view) for (const [q, y] of top) if ($(q)) $(q).scrollTop = y;
  if (focus && document.getElementById(focus)) document.getElementById(focus).focus({ preventScroll: true });
}

// ---------- Auto-lock and resume ----------
for (const ev of ['pointerdown', 'keydown']) addEventListener(ev, () => {
  if (S && Date.now() - touched > 60000) { touched = Date.now(); api('touch', {}).catch(fail); }
}, { passive: true });
document.addEventListener('visibilitychange', async () => {
  if (document.hidden) {
    hiddenAt = Date.now(); $('#cover').hidden = false; document.body.classList.add('covered');
    if (S) saveDraft();
    return;
  }
  if (S && Date.now() - hiddenAt > 60000) await logout();
  else if (S) { refresh(); poll(); }
  $('#cover').hidden = true;
  document.body.classList.remove('covered');
});
setInterval(() => {
  if (!S) return;
  if (document.hidden) { if (Date.now() - hiddenAt > 60000) logout(); } else if (!busy) refresh();
}, 30000);

(async () => {
  if (bridge) { try { padId = (await native('info')).pad || null; } catch { /* use the password */ } }
  else if ('serviceWorker' in navigator) navigator.serviceWorker.register('/sw.js').catch(() => {});
  try { setState(await api('state')); if (view === 'program') poll(); } catch (e) { showLogin(e.need ? '' : e.message); }
})();
