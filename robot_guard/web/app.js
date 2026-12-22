'use strict';
// 기기 이름은 네트워크의 남이 정한 글자이므로 항상 textContent 로만 넣는다 (innerHTML 사용 안 함).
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

let S = null, view = 'devices', sel = null, busy = '', revealTimer = 0, toastTimer = 0, touched = 0, hiddenAt = 0;
const RISK = { high: '위험', mid: '주의', ok: '양호' };

function toast(msg) {
  $('#toast').textContent = msg;
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => { $('#toast').textContent = ''; }, 5000);
}

async function api(path, body) {
  let r;
  try {
    r = await fetch('/api/' + path, body === undefined ? {} :
      { method: 'POST', headers: { 'Content-Type': 'application/json', 'X-RG': '1' }, body: JSON.stringify(body) });
  } catch { throw new Error('서버에 연결할 수 없습니다. 서버가 켜져 있고 같은 Wi-Fi 인지 확인하세요.'); }
  const d = await r.json().catch(() => ({}));
  if (!r.ok) {
    const e = new Error(d.error || '요청이 실패했습니다.');
    e.code = r.status;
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
  try { setState(await api('state')); } catch (e) { fail(e); }
}
function fail(e) {
  if (e.code === 401 && S && e.message.includes('로그인')) return showLogin('자동으로 잠겼습니다. 다시 로그인하세요.');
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

// ---------- 로그인 ----------
function showLogin(msg) {
  S = null; sel = null; busy = ''; view = 'devices';
  clearTimeout(revealTimer);
  document.querySelectorAll('dialog').forEach(d => d.remove());
  const err = h('p', { className: 'err', role: 'alert' }, msg || '');
  const pw = h('input', { type: 'password', autocomplete: 'current-password', required: true, maxLength: 256 });
  const btn = h('button', { className: 'main', type: 'submit' }, '로그인');
  $('#app').replaceChildren(h('div', { className: 'login' }, h('form', {
    className: 'sheet', onsubmit: async ev => {
      ev.preventDefault();
      btn.disabled = true; err.textContent = '';
      try { const d = await api('login', { password: pw.value }); pw.value = ''; touched = Date.now(); setState(d); }
      catch (e) { err.textContent = e.message; pw.select(); }
      btn.disabled = false;
    } },
  h('h1', {}, '로봇 가드'),
  h('p', {}, '로그인하면 프라이버시 모드로 시작합니다. 기기의 주소와 이름을 가립니다.'),
  h('label', {}, '비밀번호', pw), err, btn)));
  if (!msg) pw.focus();
}
async function logout() {
  try { await api('logout', {}); } catch { /* 서버가 꺼졌어도 화면은 잠근다 */ }
  showLogin();
}

// ---------- 비밀번호 확인 창 ----------
function askPassword(title, text, ok, send) {
  const err = h('p', { className: 'err', role: 'alert' });
  const pw = h('input', { type: 'password', autocomplete: 'current-password', required: true, maxLength: 256 });
  const btn = h('button', { className: 'main', type: 'submit' }, ok);
  const d = h('dialog', { onclose: () => d.remove() }, h('form', {
    onsubmit: async ev => {
      ev.preventDefault();
      btn.disabled = true; err.textContent = '';
      try { const r = await send(pw.value); d.close(); if (r) r(); }
      catch (e) { if (e.code === 401 && e.message.includes('로그인')) return fail(e); err.textContent = e.message; pw.select(); }
      btn.disabled = false;
    } }, h('h2', {}, title), h('p', {}, text), h('label', {}, '비밀번호', pw), err,
  h('div', { className: 'row' }, btn, h('button', { type: 'button', onclick: () => d.close() }, '취소'))));
  document.body.append(d);
  d.showModal();
}
function showSecret(title, text, value) {
  const d = h('dialog', { onclose: () => d.remove() }, h('form', { method: 'dialog' },
    h('h2', {}, title), h('p', {}, text), h('output', {}, value), h('div', { className: 'row' },
      h('button', { type: 'button', className: 'main', onclick: async () => {
        try { await navigator.clipboard.writeText(value); toast('복사했습니다.'); } catch { toast('길게 눌러 직접 복사하세요.'); }
      } }, '복사'), h('button', {}, '닫기'))));
  document.body.append(d);
  d.showModal();
}
const reveal = () => askPassword('주소와 이름 보기', '60초 동안 IP, MAC, 기기 이름을 보여 준 뒤 다시 가립니다.', '60초 보기',
  async p => { const d = await api('reveal', { on: true, password: p }); return () => setState(d); });
const unlock = () => askPassword('로봇 연결 허용', '로봇 프로그램이 승인된 기기에 다시 연결할 수 있게 됩니다.', '연결 허용',
  async p => { const d = await api('lock', { on: false, password: p }); return () => setState(d); });
const issue = () => askPassword('프로그램 토큰 발급', '전에 발급한 토큰은 바로 쓸 수 없게 됩니다.', '발급',
  async p => { const d = await api('token', { password: p }); return () => { refresh(); showSecret('프로그램 토큰', '지금 한 번만 보입니다. 코드나 GitHub 에 적지 마세요.', d.token); }; });
const showKey = x => askPassword(`${x.name}의 기기 키`, '이 키를 아는 프로그램만 이 로봇에 명령할 수 있습니다.', '키 보기',
  async p => { const d = await api('key', { id: x.id, password: p }); return () => { refresh(); showSecret(`${x.name}의 기기 키`, '로봇 쪽 수신 프로그램에 입력하세요.', d.key); }; });

// ---------- 공통 조각 ----------
const title = d => d.approved ? d.name : d.self ? '이 서버' : d.here ? '이 iPad' : d.vendor;
const hid = (v, size) => S.reveal ? h('span', { className: 'mono' }, v || '없음')
  : h('span', { className: 'redact ' + size, role: 'img', 'aria-label': '가려짐' });
const when = t => t ? new Date(t * 1000).toLocaleString('ko-KR', { month: 'numeric', day: 'numeric', hour: 'numeric', minute: '2-digit' }) : '';

function triad() {
  const mine = S.devices.filter(d => d.approved);
  const probed = mine.filter(d => d.probed);
  const risky = mine.filter(d => d.findings.some(f => f.risk === 'high')).length;
  const conf = S.devices.filter(d => d.conflict).length;
  const on = mine.filter(d => d.online).length;
  const cell = (name, text, c) => h('div', {}, h('h2', {}, name), h('p', { className: c }, text));
  return h('div', { className: 'triad' },
    !probed.length ? cell('기밀성', '점검한 기기 없음', '') : risky ? cell('기밀성', `위험한 통로가 있는 기기 ${risky}대`, 'bad')
      : cell('기밀성', `점검한 ${probed.length}대에서 위험 없음`, 'good'),
    !S.audit_ok ? cell('무결성', '기록이 변조됨', 'bad') : conf ? cell('무결성', `신원이 의심되는 기기 ${conf}대`, 'bad')
      : cell('무결성', '기록 변조 없음', 'good'),
    S.locked ? cell('가용성', '로봇 연결 차단됨', 'bad') : !mine.length ? cell('가용성', '승인한 기기 없음', '')
      : !S.scanned ? cell('가용성', '기기 찾기 필요', '') : cell('가용성', `승인 기기 ${mine.length}대 중 ${on}대 응답`, on === mine.length ? 'good' : 'bad'));
}

// ---------- 기기 ----------
function devices() {
  const row = d => {
    const hi = d.findings.filter(f => f.risk === 'high').length;
    const st = d.conflict ? '신원 의심' : hi ? `위험 ${hi}` : '';
    return h('li', {}, h('button', { 'aria-pressed': String(sel === d.id), onclick: () => { sel = d.id; render(); if (innerWidth <= 860) $('#detail').scrollIntoView(); } },
      h('b', {}, title(d)), h('span', { className: st ? 'bad' : 'note' }, st || (d.approved ? (d.online ? '응답함' : S.scanned ? '응답 없음' : '') : '')),
      h('span', { className: 'note' }, d.approved ? `${S.roles[d.role]}, ${d.vendor}` : `가명 ${d.id}`)));
  };
  const mine = S.devices.filter(d => d.approved), rest = S.devices.filter(d => !d.approved);
  const cur = S.devices.find(d => d.id === sel);
  const scan = h('button', { className: 'main', disabled: !!busy, onclick: () => run('scan', 'scan', {}) }, busy === 'scan' ? '찾는 중…' : S.scanned ? '다시 찾기' : '기기 찾기');
  return h('div', { className: 'view split' },
    h('div', { className: 'col', id: 'devcol' },
      h('div', { className: 'head' }, h('div', {}, h('h1', {}, '기기'), h('p', { className: 'note' }, S.scanned ? `${when(S.scanned)}에 찾음` : '이 네트워크를 아직 찾아보지 않았습니다.')), scan),
      mine.length ? [h('h2', { className: 'group' }, '내가 승인한 기기'), h('ul', { className: 'list' }, mine.map(row))] : null,
      rest.length ? [h('h2', { className: 'group' }, '승인하지 않은 기기'), h('ul', { className: 'list' }, rest.map(row)),
        h('p', { className: 'note' }, '승인하지 않은 기기는 점검하지 않고 파일에도 저장하지 않습니다. 로그아웃하면 이 목록은 지워집니다.')] : null),
    h('div', { className: 'col', id: 'detail' }, cur ? detail(cur) : S.devices.length
      ? h('p', { className: 'note' }, '기기를 고르면 정보와 점검 결과가 여기에 나옵니다.') : null));
}

function detail(d) {
  const info = h('dl', {}, ...[['제조사', d.vendor], ['가명', h('span', { className: 'mono' }, d.id)], ['IP 주소', hid(d.ip, 's')],
    ['MAC 주소', hid(d.mac, 'm')], ['기기 이름', hid(d.host, 'm')]].flatMap(([k, v]) => [h('dt', {}, k), h('dd', {}, v)]));
  return h('article', { className: 'paper' },
    h('div', {}, h('h2', {}, title(d)), h('p', { className: 'note' }, d.approved ? S.roles[d.role] : '승인하지 않음')),
    d.conflict ? h('p', { className: 'warn' }, d.conflict) : null, info, d.approved ? checked(d) : approveForm(d));
}

function checked(d) {
  return h('div', { className: 'form' },
    h('div', { className: 'form' }, h('h3', {}, '보안 점검'),
      h('p', { className: 'note' }, !d.probed ? '로봇에서 자주 쓰는 포트가 열려 있는지만 확인합니다. 로그인이나 공격은 시도하지 않습니다.'
        : d.findings.length ? `${when(d.probed)} 결과. 서비스 이름은 포트 번호로 짐작한 것입니다.` : `${when(d.probed)} 점검에서 열린 포트를 찾지 못했습니다.`)),
    d.findings.length ? h('div', {}, d.findings.map(f => h('div', { className: 'find' },
      h('b', {}, h('span', { className: 'risk-' + f.risk }, RISK[f.risk]), ` ${f.service} (포트 ${f.port})`), h('span', {}, f.why), h('span', { className: 'note' }, f.fix)))) : null,
    h('div', { className: 'row' },
      h('button', { className: 'main', disabled: !!busy, onclick: () => run('probe', 'probe', { id: d.id }) }, busy === 'probe' ? '점검 중…' : d.probed ? '다시 점검' : '점검하기'),
      h('button', { disabled: !!busy, onclick: () => showKey(d) }, '기기 키 보기'),
      h('button', { disabled: !!busy, onclick: () => { if (confirm(`${d.name}의 승인을 취소할까요? 기기 키가 무효가 됩니다.`)) run('remove', 'remove', { id: d.id }, '승인을 취소했습니다.'); } }, '승인 취소')));
}

function approveForm(d) {
  const name = h('input', { id: 'f-name', maxLength: 40, required: true, placeholder: '예: 책상 로봇팔', autocomplete: 'off' });
  const role = h('select', { id: 'f-role' }, Object.entries(S.roles).map(([k, v]) => h('option', { value: k }, v)));
  const ok = h('input', { id: 'f-ok', type: 'checkbox', required: true });
  return h('form', { className: 'form', onsubmit: ev => {
    ev.preventDefault();
    run('approve', 'approve', { id: d.id, name: name.value, role: role.value, consent: ok.checked }, '승인했습니다.');
  } }, h('h3', {}, '내 기기로 승인'), h('label', {}, '이름', name), h('label', {}, '역할', role),
  h('label', { className: 'check' }, ok, h('span', {}, '내가 소유하거나, 주인에게 점검과 제어를 허락받은 기기입니다.')),
  h('div', { className: 'row' }, h('button', { className: 'main', disabled: !!busy }, '승인')));
}

// ---------- 로봇 연결 ----------
function robot() {
  const names = S.devices.filter(d => d.approved);
  const n = (names.find(d => d.role === 'arm') || names[0] || { name: '내 로봇팔' }).name;
  return h('div', { className: 'view' }, h('div', { className: 'text' },
    h('section', {}, h('h1', {}, '로봇 연결'),
      h('p', {}, S.locked ? '차단됨. 로봇 프로그램은 어떤 기기에도 연결할 수 없습니다.' : '허용됨. 토큰이 있는 프로그램이 승인된 기기에 연결할 수 있습니다.'),
      h('div', { className: 'row' }, S.locked ? h('button', { className: 'main', onclick: unlock }, '연결 허용')
        : h('button', { className: 'danger', disabled: !!busy, onclick: () => run('lock', 'lock', { on: true }, '모든 로봇 연결을 차단했습니다.') }, '모든 로봇 연결 차단')),
      h('p', { className: 'note' }, '비상 정지 장치가 아닙니다. 사람이 다칠 수 있는 로봇에는 전원을 끊는 물리 버튼을 따로 두세요.')),
    h('section', {}, h('h2', {}, '프로그램 토큰'), h('p', {}, S.token ? '발급되어 있습니다. 잃어버렸거나 새어 나갔으면 다시 발급하세요.' : '아직 발급하지 않았습니다.'),
      h('div', { className: 'row' }, h('button', { onclick: issue }, S.token ? '다시 발급' : '발급'))),
    h('section', {}, h('h2', {}, 'Python 에서 쓰기'),
      h('pre', {}, `from link import Guard, Link\n\nguard = Guard('${location.origin}', token, 'ca.crt')\narm = guard.device(${JSON.stringify(n)})\n\nwith Link(arm['ip'], arm['key'], guard=guard) as link:\n    link.send([0.0, 1.45, -1.48, 0.0, -1.54, -3.14])`),
      h('p', { className: 'note' }, '명령마다 서명과 순번이 붙어, 키가 없는 사람의 명령이나 녹음해 다시 보낸 명령은 로봇이 거부합니다. 0.3초 동안 명령이 없어도 멈춥니다. 로봇 쪽에서 link.py 의 Receiver 를 실행해야 합니다.'))));
}

// ---------- 프라이버시 ----------
function privacy() {
  const ul = (...a) => h('ul', {}, a.map(x => h('li', {}, x)));
  return h('div', { className: 'view' }, h('div', { className: 'text' },
    h('section', {}, h('h1', {}, '프라이버시 모드'), h('p', {}, '로그인하는 순간 켜지며, 이 앱 안에서 다음을 지킵니다.'),
      ul('모든 기기의 IP, MAC, 이름을 가리고 가명으로만 표시합니다.', '접속한 iPad 의 IP 를 기록하지 않습니다.', '외부 서버로 아무것도 보내지 않습니다.',
        'iPad 에 기기 정보를 저장하지 않고, 앱을 벗어나면 화면을 가립니다. 1분 넘게 벗어나면 다시 로그인해야 합니다.')),
    h('section', {}, h('h2', {}, '이 앱이 할 수 없는 것'),
      h('p', {}, '완전히 추적되지 않게 만드는 방법은 없습니다. 공유기는 연결된 iPad 를 볼 수 있고, 다른 앱과 웹사이트가 보는 IP 는 이 앱이 바꿀 수 없습니다. 그 부분은 아래 iPad 설정으로 줄이세요.')),
    h('section', {}, h('h2', {}, 'iPad 에서 직접 켤 설정'),
      h('ol', {}, ['설정 > Wi-Fi > 연결된 네트워크의 ⓘ > 비공개 Wi-Fi 주소: ‘고정’ 또는 ‘변경’. 공용 Wi-Fi 에서는 ‘변경’이 추적을 더 줄입니다.',
        '같은 화면의 ‘IP 주소 추적 제한’: 켬. 알려진 추적기에게 IP 를 숨깁니다.',
        '설정 > 내 이름 > iCloud > 비공개 릴레이: 켬. Safari 가 방문하는 사이트에 실제 IP 를 숨깁니다. iCloud+ 구독이 필요하고 지역에 따라 없을 수 있습니다.',
        '모든 앱의 IP 를 숨기려면 믿을 수 있는 VPN 이 필요합니다. 이때는 VPN 회사가 접속 내역을 볼 수 있습니다.'].map(x => h('li', {}, x)))),
    h('section', {}, h('h2', {}, '이 앱의 윤리 원칙'),
      ul('내 것이거나 허락받은 기기만 점검하고 제어합니다. 승인하지 않으면 서버가 거부합니다.', '다른 사람의 기기는 저장하지 않습니다.',
        '약점을 찾으면 공격 방법이 아니라 고치는 방법을 알려 줍니다.', '중요한 동작은 모두 기록하고, 기록을 고치면 드러납니다. 나 자신도 예외가 아닙니다.'))));
}

// ---------- 기록 ----------
function log() {
  return h('div', { className: 'view' }, h('div', { className: 'text' }, h('section', {}, h('h1', {}, '기록'),
    h('p', { className: S.audit_ok ? 'note' : 'warn' }, S.audit_ok ? '기록끼리 해시로 이어져 있어, 지우거나 고치면 여기에 경고가 나옵니다. 최근 100개를 보여 줍니다.'
      : '기록이 지워지거나 고쳐졌습니다. 서버 컴퓨터에 다른 사람이 접근했는지 확인하고 비밀번호를 바꾸세요.'),
    h('table', {}, h('thead', {}, h('tr', {}, ['시각', '동작', '내용'].map(x => h('th', { scope: 'col' }, x)))),
      h('tbody', {}, S.audit.map(a => h('tr', {}, h('td', { className: 'mono' }, when(a.t)), h('td', {}, a.event), h('td', {}, a.detail + (a.ok ? '' : ' (변조됨)')))))))));
}

const VIEWS = { devices: ['기기', devices], robot: ['로봇 연결', robot], privacy: ['프라이버시', privacy], log: ['기록', log] };
function render() {
  if (!S) return;
  // 다시 그려도 입력하던 값, 초점, 스크롤 위치를 잃지 않게 한다
  const keep = [...document.querySelectorAll('#app .paper [id^=f-]')].map(e => [e.id, e.type === 'checkbox' ? e.checked : e.value]);
  const same = $('.paper') && $('.paper').dataset.id === sel, focus = document.activeElement && document.activeElement.id;
  const top = ['#devcol', '#detail', '.view'].map(q => [q, $(q) ? $(q).scrollTop : 0]), was = $('.shell') && $('.shell').dataset.view;
  const band = h('div', { className: 'band' + (S.reveal ? ' open' : '') },
    h('span', {}, S.reveal ? '주소 표시 중, 곧 다시 가립니다' : '프라이버시 모드 켜짐'), h('span', {}, S.demo ? '미리 보기용 가짜 네트워크' : '내부 네트워크 전용'), h('span', { className: 'grow' }),
    S.reveal ? h('button', { onclick: () => run('reveal', 'reveal', { on: false }) }, '지금 가리기') : h('button', { onclick: reveal }, '주소와 이름 보기'));
  $('#app').replaceChildren(h('div', { className: 'shell', 'data-view': view }, band, triad(), h('div', { className: 'body' },
    h('nav', { 'aria-label': '메뉴' }, Object.entries(VIEWS).map(([k, [t]]) => h('button', { 'aria-current': k === view ? 'page' : null, onclick: () => { view = k; render(); } }, t)),
      h('button', { className: 'end', onclick: logout }, '로그아웃')), VIEWS[view][1]())));
  if ($('.paper')) $('.paper').dataset.id = sel;
  if (same) for (const [id, v] of keep) { const e = document.getElementById(id); if (e) e[e.type === 'checkbox' ? 'checked' : 'value'] = v; }
  if (was === view) for (const [q, y] of top) if ($(q)) $(q).scrollTop = y;
  if (focus && document.getElementById(focus)) document.getElementById(focus).focus({ preventScroll: true });
}

// ---------- 자동 잠금 ----------
for (const ev of ['pointerdown', 'keydown']) addEventListener(ev, () => {
  if (S && Date.now() - touched > 60000) { touched = Date.now(); api('touch', {}).catch(fail); }
}, { passive: true });
document.addEventListener('visibilitychange', () => {
  if (document.hidden) { hiddenAt = Date.now(); $('#cover').hidden = false; document.body.classList.add('covered'); return; }
  if (S && Date.now() - hiddenAt > 60000) logout();
  else if (S) refresh();
  $('#cover').hidden = true;
  document.body.classList.remove('covered');
});
setInterval(() => {
  if (!S) return;
  if (document.hidden) { if (Date.now() - hiddenAt > 60000) logout(); } else if (!busy) refresh();
}, 30000);

if ('serviceWorker' in navigator) navigator.serviceWorker.register('/sw.js').catch(() => {});
api('state').then(setState).catch(e => showLogin(e.code === 401 ? '' : e.message));
