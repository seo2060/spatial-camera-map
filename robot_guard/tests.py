"""Component tests:  python3 tests.py   (runs only inside this computer, never touches the real network)"""
import http.client
import json
import base64
import getpass
import os
import shutil
import ssl
import subprocess
import sys
import tempfile
import threading
import time

import certs
import netscan
import server
from remote import Remote
from link import Guard, Link, LinkError, Receiver, _put, _Reader, _sign
from store import Store
import socket

ok_all = True


def check(name, cond, detail=''):
    global ok_all
    ok_all &= bool(cond)
    print(('PASS ' if cond else 'FAIL ') + name + (f'  ({detail})' if detail else ''))


def raises(fn, exc=Exception, text=''):
    try:
        fn()
    except exc as e:
        return text in str(e)
    return False


# ---------- 1. Discovery ----------
LINUX = '''IP address       HW type     Flags       HW address            Mask     Device
192.168.0.1      0x1         0x2         58:86:94:10:20:30     *        wlan0'''
MAC = '? (192.168.0.7) at 0:1c:42:0:0:8 on en0 ifscope [ethernet]\n? (192.168.0.9) at (incomplete) on en0\n? (224.0.0.251) at 1:0:5e:0:0:fb on en0'
WIN = '  192.168.0.255         ff-ff-ff-ff-ff-ff     static\r\n  192.168.0.21          2c-cf-67-0a-0b-0c     dynamic'
check('Reads ARP tables: Linux, macOS, Windows',
      netscan.parse_arp(LINUX) == {'192.168.0.1': '58:86:94:10:20:30'} and netscan.parse_arp(MAC) == {'192.168.0.7': '00:1c:42:00:00:08'}
      and netscan.parse_arp(WIN) == {'192.168.0.21': '2c:cf:67:0a:0b:0c'})
check('Vendor: Raspberry Pi, private MAC', netscan.vendor('2c:cf:67:0a:0b:0c') == 'Raspberry Pi' and 'Private' in netscan.vendor('da:12:34:56:78:9a'))
check('Refuses public addresses and wide ranges', raises(lambda: netscan.check_subnet('8.8.8.0/24'), ValueError) and
      raises(lambda: netscan.check_subnet('10.0.0.0/16'), ValueError) and raises(lambda: netscan.Scanner().probe('8.8.8.8'), ValueError))
q = netscan._qname('5.0.168.192.in-addr.arpa')
ans = b'\0\0\x84\0\0\0\0\1\0\0\0\0' + q + b'\0\x0c\0\1\0\0\0\x0a\0\x0b\x03arm\x05local\0'
loop = b'\0\0\x84\0\0\0\0\1\0\0\0\0\xc0\x0c'
check('Reads mDNS names, survives loops and truncated replies', netscan.parse_ptr(ans) == [('5.0.168.192.in-addr.arpa', 'arm.local')]
      and netscan.parse_ptr(loop) == [] and netscan.parse_ptr(ans[:30]) == [] and netscan.parse_ptr(b'') == [])

# ---------- Start the server ----------
tmp = tempfile.TemporaryDirectory()
D = tmp.name
PW = 'correct horse battery é'
now = [1000.0]


class Fake(netscan.DemoScanner):
    swap = False
    probed = []

    def discover(self):
        out = super().discover()
        if self.swap:       # another device takes over the arm's address
            next(d for d in out if d['ip'] == '192.168.0.21')['mac'] = '02:66:66:66:66:66'
        return out

    def mac_at(self, ip):
        return '02:66:66:66:66:66' if self.swap and ip == '192.168.0.21' else super().mac_at(ip)

    def probe(self, ip):
        self.probed.append(ip)
        return super().probe(ip)


st = Store(D)
check('Refuses a short password', raises(lambda: st.set_password('short'), ValueError))
st.set_password(PW)
certs.ensure(D, '127.0.0.1')
sc = Fake()
remote = Remote(D, resolve=lambda ip: '127.0.0.1')
app = server.App(st, sc, clock=lambda: now[0], remote=remote)
srv = server.build(app, D, '127.0.0.1', 0, '127.0.0.1')
threading.Thread(target=srv.serve_forever, daemon=True).start()
PORT = srv.server_address[1]
BASE = f'https://localhost:{PORT}'
CTX = ssl.create_default_context(cafile=os.path.join(D, 'ca.crt'))
jar = ['']


def req(path, body=None, method=None, **hd):
    c = http.client.HTTPSConnection('localhost', PORT, context=CTX, timeout=10)
    head = {'Cookie': jar[0], 'Origin': BASE, 'X-RG': '1', **{k.replace('_', '-'): v for k, v in hd.items()}}
    c.request(method or ('GET' if body is None else 'POST'), path, None if body is None else json.dumps(body), head)
    r = c.getresponse()
    data = r.read()
    if r.getheader('Set-Cookie'):
        jar[0] = r.getheader('Set-Cookie').split(';')[0]
    c.close()
    return r.status, (json.loads(data) if 'json' in r.getheader('Content-Type', '') and path.startswith('/api') else data), r


# ---------- 2. TLS and access limits ----------
check('TLS: connects with certificate checks on', req('/')[0] == 200)
check('CA private key is gone', 'ca.key' not in ' '.join(f for _, _, fs in os.walk(D) for f in fs))
if os.name == 'posix':
    check('Only the owner can read secret files', all(os.stat(os.path.join(D, f)).st_mode & 0o077 == 0 for f in ('state.json', 'srv.key', 'audit.jsonl') if os.path.exists(os.path.join(D, f))))
check('Refuses without login', req('/api/state')[0] == 401 and req('/api/scan', {})[0] == 401 and req('/api/robot/devices')[0] == 401)
check('Refuses requests from other sites (CSRF)', req('/api/login', {'password': PW}, Origin='https://evil.example')[0] == 403)
check('Refuses other host names (DNS rebinding)', req('/', Host='evil.example')[0] == 421)
check('Refuses path traversal', req('/../store.py')[0] == 404 and req('/%2e%2e/store.py')[0] == 404)
check('Refuses clients on public addresses', not server.Handler.allow_peer('8.8.8.8') and server.Handler.allow_peer('192.168.0.5'))
check('CSP blocks outside connections', "default-src 'none'" in req('/')[2].getheader('Content-Security-Policy'))
s0 = socket.create_connection(('127.0.0.1', PORT))      # never completes the TLS handshake
t0 = time.time()
check('A stalled connection does not block the server', req('/')[0] == 200 and time.time() - t0 < 2)
s0.close()

# ---------- 3. Password ----------
codes = [req('/api/login', {'password': f'wrong{i}'})[0] for i in range(6)]
check('After 5 wrong tries even the right password waits', codes == [401] * 5 + [429] and req('/api/login', {'password': PW})[0] == 429)
now[0] += 31
code, S, r = req('/api/login', {'password': PW})
ck = r.getheader('Set-Cookie')
check('Logs in after waiting, cookie is protected', code == 200 and all(x in ck for x in ('Secure', 'HttpOnly', 'SameSite=Strict')))
check('Password is not stored as text', PW not in open(os.path.join(D, 'state.json'), encoding='utf-8').read())

# ---------- 4. Privacy and approval ----------
code, S, _ = req('/api/scan', {})
raw = json.dumps(S, ensure_ascii=False)
check('Addresses and names are hidden by the server right after login', code == 200 and len(S['devices']) == 7 and '192.168.0.21' not in raw
      and '2c:cf:67' not in raw and 'robot-arm' not in raw)
arm = next(d for d in S['devices'] if d['vendor'] == 'Raspberry Pi' and not d['self'])
A = dict(id=arm['id'], name='My robot arm', role='arm')
check('Refuses to check an unapproved device', req('/api/probe', {'id': arm['id']})[0] == 404 and sc.probed == [])
check('Refuses approval without the ownership box', req('/api/approve', A)[0] == 400)
code, S, _ = req('/api/approve', {**A, 'consent': True})
disk = open(os.path.join(D, 'state.json'), encoding='utf-8').read() + open(os.path.join(D, 'audit.jsonl'), encoding='utf-8').read()
check('Stores approved devices only, not other devices or client addresses', code == 200 and '2c:cf:67:0a:0b:0c' in disk and '08:ed:ed' not in disk and '127.0.0.1' not in disk)
code, S, _ = req('/api/probe', {'id': arm['id']})
f = next(d for d in S['devices'] if d['id'] == arm['id'])['findings']
check('Check marks ROS 1 and rosbridge as high risk', {x['port'] for x in f if x['risk'] == 'high'} == {9090, 11311})
check('Showing addresses needs admin access', req('/api/reveal', {'on': True})[0] == 403)
req('/api/admin', {'password': PW})
_, S, _ = req('/api/reveal', {'on': True})
shown = '192.168.0.21' in json.dumps(S)
now[0] += 61
check('Hides again after 60 seconds', shown and '192.168.0.21' not in json.dumps(req('/api/state')[1]))

# ---------- 5. Robot programs ----------
tok = req('/api/token', {})[1]['token']
g = Guard(BASE, tok, os.path.join(D, 'ca.crt'))
d = g.device('My robot arm')
check('Token reads approved devices', d['ip'] == '192.168.0.21' and len(d['key']) == 64)
check('Key matches the one shown in the app', req('/api/key', {'id': arm['id']})[1]['key'] == d['key'])
check('Refuses a wrong token and unapproved devices', raises(lambda: Guard(BASE, 'x', os.path.join(D, 'ca.crt')).devices(), LinkError) and raises(lambda: g.device('unknown'), LinkError))
sc.swap = True
_, S, _ = req('/api/scan', {})
check('Hijacked address: warns, and excludes it from checks and robot links', any('impersonating' in x['conflict'] for x in S['devices'])
      and req('/api/probe', {'id': arm['id']})[0] == 409 and g.devices() == [])
sc.swap = False
req('/api/scan', {})

moves, stops = [], []
rx = Receiver(d['key'], moves.append, lambda: stops.append(time.monotonic()), [(-1, 1)] * 2, [0, 0], bind='127.0.0.1', port=0)
threading.Thread(target=rx.serve, daemon=True).start()
with Link('127.0.0.1', d['key'], rx.port) as l:
    for i in range(5):
        time.sleep(0.02)
        l.send([0.01 * i, 0])
    t0 = time.monotonic()
    time.sleep(0.5)
check('Runs signed commands, stops when they pause', len(moves) == 5 and len(stops) == 1 and 0.2 < stops[0] - t0 < 0.45, f'{stops[0] - t0:.2f} s later')
check('Refuses a different key', raises(lambda: Link('127.0.0.1', '00' * 32, rx.port), LinkError, 'verify'))


def bad(q):
    def go():
        with Link('127.0.0.1', d['key'], rx.port) as l:
            l.send(q)
    return go


n = len(moves)
check('Refuses out of range, too fast, NaN and wrong joint count', raises(bad([5, 0]), LinkError, 'limits') and raises(bad([0.9, 0]), LinkError, 'fast')
      and raises(bad([float('nan'), 0]), LinkError, 'not a number') and raises(bad([0]), LinkError, 'number of joints') and len(moves) == n)


def raw_send(*frames):
    """Send hand-made frames and count the robot's replies. frames: (sid) -> message."""
    s = socket.create_connection(('127.0.0.1', rx.port))
    r, k = _Reader(s), 0
    _put(s, dict(cn='a'))
    sid = 'a|' + r.get(2)['dn']
    try:
        for fr in frames:
            _put(s, fr(sid))
            r.get(1)
            k += 1
    except (OSError, LinkError):
        pass
    s.close()
    return k


p = '[0.04, 0]'
good = lambda sid: dict(seq=1, q=p, sig=_sign(d['key'], 'move', sid, '1', p))
old = good('a|earlier')
check('Refuses repeated, replayed and altered commands', raw_send(good, good) == 1 and raw_send(lambda s: old) == 0
      and raw_send(lambda s: {**good(s), 'q': '[0.05, 0]'}) == 0)

now[0] += 1
with Link('127.0.0.1', d['key'], rx.port) as l:      # uses a stand-in guard because the link compares addresses
    class G2:
        def devices(self):
            return [{**x, 'ip': '127.0.0.1'} for x in g.devices()]
    threading.Thread(target=l._watch, args=(G2(), '127.0.0.1', 0.1), daemon=True).start()

    def stream():
        for _ in range(100):
            l.send([0.04, 0])
            time.sleep(0.02)
    threading.Timer(0.4, lambda: req('/api/lock', {'on': True})).start()
    t0 = time.monotonic()
    check("Blocking in the app cuts a moving robot's link", raises(stream, LinkError, 'blocked'), f'{time.monotonic() - t0:.2f} s, blocked at 0.4 s')
req('/api/admin', {'on': False})
check('Unblocking needs admin access', req('/api/lock', {'on': False})[0] == 403 and req('/api/admin', {'password': PW})[0] == 200 and req('/api/lock', {'on': False})[0] == 200)
rx.close()

# ---------- 6. Paired iPad and admin access ----------
def ossl(*a, data=None):
    return subprocess.run(['openssl', *a], input=data, capture_output=True, check=True, cwd=D).stdout


ossl('ecparam', '-name', 'prime256v1', '-genkey', '-noout', '-out', 'pad.key')
pub = base64.b64encode(ossl('pkey', '-in', 'pad.key', '-pubout', '-outform', 'DER')).decode()
HOST = f'localhost:{PORT}'


def signed(purpose, host=HOST, nonce=None):
    n = nonce or req('/api/nonce')[1]['nonce']
    sig = ossl('dgst', '-sha256', '-sign', 'pad.key', data=f'robot-guard\n{purpose}\n{host}\n{n}'.encode())
    return dict(pad=pad, nonce=n, sig=base64.b64encode(sig).decode())


app.sessions[jar[0].split('=')[1]]['admin'] = 0
check('Admin actions are refused without admin access', all(req(p, {'id': arm['id']})[0] == 403 for p in sorted(server.App.NEEDS_ADMIN)))
req('/api/admin', {'password': PW})
check('Refuses an invalid iPad key', req('/api/pair', {'pub': 'AAAA', 'name': 'x'})[0] == 400)
pad = req('/api/pair', {'pub': pub, 'name': 'Test iPad'})[1]['id']
old = signed('login')
check('Paired iPad logs in with its key', req('/api/login', old)[0] == 200)
check('Refuses a reused challenge, another purpose, another server', req('/api/login', old)[0] == 401 and
      req('/api/login', signed('admin'))[0] == 401 and req('/api/login', signed('login', 'evil.local:8443'))[0] == 401)
check('Paired iPad turns on admin access', req('/api/run', {'id': arm['id']})[2].status == 403 and req('/api/admin', signed('admin'))[1]['admin'] == 900)


def wait(cond, sec=8):
    end = time.monotonic() + sec
    while time.monotonic() < end:
        j = req('/api/job', {'id': arm['id']})[1]['job']
        if j and cond(j):
            return j
        time.sleep(0.05)
    return j


def start(code, lang='python'):
    return req('/api/run', {'id': arm['id'], 'lang': lang, 'code': code})


if shutil.which('sshd') and shutil.which('ssh-keyscan') and os.name == 'posix':
    E = os.path.join(D, 'sshd')
    os.makedirs(os.path.join(E, 'home'))
    subprocess.run(['ssh-keygen', '-q', '-t', 'ed25519', '-N', '', '-f', os.path.join(E, 'host')], check=True)
    with socket.create_server(('127.0.0.1', 0)) as s0:
        remote.port = s0.getsockname()[1]
    with open(os.path.join(E, 'conf'), 'w') as fh:
        fh.write(f'''Port {remote.port}
ListenAddress 127.0.0.1
HostKey {E}/host
AuthorizedKeysFile {E}/keys
StrictModes no
UsePAM no
PidFile none
PermitRootLogin prohibit-password
SetEnv HOME={E}/home
''')
    if os.getuid() == 0:
        os.makedirs('/run/sshd', exist_ok=True)
    daemon = subprocess.Popen([shutil.which('sshd'), '-D', '-e', '-f', os.path.join(E, 'conf')], stderr=subprocess.DEVNULL)
    time.sleep(0.5)
    try:
        U = {'id': arm['id'], 'user': getpass.getuser()}
        check('Control refused until ownership is confirmed', req('/api/ssh/setup', U)[0] == 403)
        check('Confirming ownership is recorded', req('/api/attest', {'id': arm['id'], 'owned': True})[0] == 200)
        check('Refuses an unsafe login name', req('/api/ssh/setup', {**U, 'user': '-oProxyCommand=x'})[0] == 400)
        c, r, _ = req('/api/ssh/setup', U)
        F = {'id': arm['id'], 'fingerprint': r['fingerprint']}
        real = subprocess.run(['ssh-keygen', '-lf', os.path.join(E, 'host.pub')], capture_output=True, text=True).stdout.split()[1]
        check('Shows the real host fingerprint', r['fingerprint'] == real)
        check('No access until the owner installs the key', req('/api/ssh/trust', F)[0] == 502 and start('print(1)')[0] == 400)
        with open(os.path.join(E, 'keys'), 'w') as fh:
            fh.write(r['command'].split("'")[1] + '\n')
        c, S, _ = req('/api/ssh/trust', F)
        check('Access works after the owner installs the key', c == 200 and next(d for d in S['devices'] if d['id'] == arm['id'])['ssh']['ready'])
        start('import sys\nprint("héllo", 6*7)\nsys.exit(3)')
        j = wait(lambda j: j['state'] == 'done')
        check('Runs Python on the device, returns output and exit code', j['out'].strip() == 'héllo 42' and j['code'] == 3, repr(j['out']))
        start('echo $((40+2))', 'shell')
        check('Runs a shell script', wait(lambda j: j['state'] == 'done')['out'].strip() == '42')
        LOOP = 'import os, time\nprint(os.getpid(), flush=True)\nwhile True: time.sleep(0.1)'

        def alive(pid):
            try:
                os.kill(pid, 0)
                return open(f'/proc/{pid}/stat').read().split()[2] != 'Z' if os.path.exists('/proc/self') else True
            except (OSError, FileNotFoundError):
                return False

        def ends(action):
            start(LOOP)
            pid = int(wait(lambda j: j['out'].strip())['out'])
            was, t0 = alive(pid), time.monotonic()
            action()
            while alive(pid) and time.monotonic() - t0 < 5:
                time.sleep(0.05)
            return was and not alive(pid)
        check('One program at a time per device', start(LOOP)[0] == 200 and start(LOOP)[0] == 502)
        req('/api/stop', {'id': arm['id']})
        wait(lambda j: j['state'] == 'done')
        check('Stop ends the program on the device', ends(lambda: req('/api/stop', {'id': arm['id']})))
        wait(lambda j: j['state'] == 'done')
        check('Blocking robot access ends the program on the device', ends(lambda: req('/api/lock', {'on': True})) and start('1')[0] == 423)
        req('/api/lock', {'on': False})
        wait(lambda j: j['state'] == 'done')
        log = open(os.path.join(D, 'audit.jsonl'), encoding='utf-8').read()
        check('Log records programs by hash, not content', 'Program started' in log and 'getpid' not in log)
        # ---------- Fleet: a second host, then both at once ----------
        two = next(d for d in req('/api/state')[1]['devices'] if not d['approved'] and not d['self'])
        req('/api/approve', {'id': two['id'], 'name': 'Web server', 'role': 'server', 'consent': True})
        req('/api/attest', {'id': two['id'], 'owned': True})
        _, r2, _ = req('/api/ssh/setup', {'id': two['id'], 'user': getpass.getuser()})
        with open(os.path.join(E, 'keys'), 'a') as fh:
            fh.write(r2['command'].split("'")[1] + '\n')
        req('/api/ssh/trust', {'id': two['id'], 'fingerprint': r2['fingerprint']})
        app.sessions[jar[0].split('=')[1]]['admin'] = 0
        _, S2, _ = req('/api/status', {})           # reading status is like a port check, no admin
        hosts = [d for d in S2['devices'] if d['ssh'] and d['ssh']['ready']]
        check('Status dashboard reads every connected host', len(hosts) == 2
              and all(d['ssh']['status'] and d['ssh']['status'].get('cpu') for d in hosts))
        ids = [d['id'] for d in hosts]
        check('Running a command on the fleet needs admin', req('/api/fleet/run', {'ids': ids, 'lang': 'shell', 'code': 'echo hi'})[0] == 403)
        req('/api/admin', {'password': PW})
        _, S2, _ = req('/api/fleet/run', {'ids': ids, 'lang': 'shell', 'code': 'echo host-$$ ok; exit 0'})
        res = {r['alias']: r for r in S2['fleet']['results']}
        check('Fleet command runs on every selected host', len(res) == 2 and all(r['code'] == 0 and ' ok' in r['out'] for r in res.values()))
        _, S2, _ = req('/api/fleet/run', {'ids': ids[:1], 'lang': 'python', 'code': 'import sys; print("x"); sys.exit(4)'})
        check('Fleet keeps each host exit code and output', len(S2['fleet']['results']) == 1
              and S2['fleet']['results'][0]['code'] == 4 and 'x' in S2['fleet']['results'][0]['out'])
        req('/api/lock', {'on': True})
        check('Fleet refuses to run while robot access is blocked', req('/api/fleet/run', {'ids': ids, 'lang': 'shell', 'code': 'echo'})[0] == 423)
        req('/api/lock', {'on': False})
        req('/api/remove', {'id': two['id']})
        # an impostor with another host key at the same address
        daemon.terminate(); daemon.wait()
        os.remove(os.path.join(E, 'host')); os.remove(os.path.join(E, 'host.pub'))
        subprocess.run(['ssh-keygen', '-q', '-t', 'ed25519', '-N', '', '-f', os.path.join(E, 'host')], check=True)
        daemon = subprocess.Popen([shutil.which('sshd'), '-D', '-e', '-f', os.path.join(E, 'conf')], stderr=subprocess.DEVNULL)
        time.sleep(0.5)
        start('print("sent to impostor")')
        j = wait(lambda j: j['state'] == 'done')
        check('Refuses an impostor with a different host key', 'impostor' not in j['out'] and 'verification failed' in j['why'], j['why'][-60:])
    finally:
        daemon.terminate()
        daemon.wait()
    alias = arm['id']
    req('/api/ssh/forget', {'id': arm['id']})
    check('Removing remote access deletes the key', not os.path.exists(os.path.join(D, 'ssh', alias)) and start('1')[0] == 400)
else:
    print('SKIP  Remote access tests (sshd is not installed)')
now[0] += 901
app.sessions[jar[0].split('=')[1]]['last'] = now[0]
check('Admin access ends after 15 minutes', req('/api/token', {})[0] == 403)
req('/api/admin', {'password': PW})
req('/api/unpair', {'id': pad})
check('Removing an iPad signs it out', req('/api/state')[0] == 401 and req('/api/login', signed('login'))[0] == 401)
req('/api/login', {'password': PW})

# ---------- 7. Log and auto-lock ----------
req('/api/remove', {'id': arm['id']})
req('/api/scan', {})
req('/api/approve', {**A, 'consent': True})
check('Removing and re-approving changes the key', g.device('My robot arm')['key'] != d['key'])
rows, ok = st.read_audit()
af = os.path.join(D, 'audit.jsonl')
orig = open(af, encoding='utf-8').read()
open(af, 'w', encoding='utf-8').write(orig.replace('Login blocked', 'Login allowed'))
edited = st.read_audit()[1]
open(af, 'w', encoding='utf-8').write(''.join(orig.splitlines(True)[:-1]))
cut = st.read_audit()[1]
open(af, 'w', encoding='utf-8').write(orig)
check('Edits and cuts in the log show', ok and not edited and not cut and st.read_audit()[1], f'entries:{len(rows)}')
now[0] += 601
check('Locks after 10 idle minutes and clears the scan', req('/api/state')[0] == 401 and app.seen == [])
req('/api/login', {'password': PW})

# ---------- 8. Defense: block and record attackers ----------
tnow = [1000]
W = server.Watch(lambda: tnow[0], lambda *a: None, threshold=3, ban=100)
check('Loopback is never blocked', not (W.offense('127.0.0.1', 'password') or W.blocked('127.0.0.1')))
for _ in range(3):
    W.offense('198.51.100.7', 'password')
check('Auto-blocks a source after the threshold', W.blocked('198.51.100.7'))
tnow[0] += 101
check('An auto-block expires after its window', not W.blocked('198.51.100.7'))
W.offense('198.51.100.8', 'csrf')
W.clear('198.51.100.8')
check('A good sign-in clears an address', not any(r['ip'] == '198.51.100.8' for r in W.dossier()))
W.block('203.0.113.4')
check('Manual block holds and exports', W.blocked('203.0.113.4') and '203.0.113.4' in W.export())
try:
    W.block('127.0.0.1'); loop_ok = False
except server.Err:
    loop_ok = True
check('Refuses to block this computer', loop_ok)
# Live API, from the logged-in session.
check('Blocking an address needs admin', req('/api/block', {'ip': '203.0.113.9'})[0] == 403)
req('/api/admin', {'password': PW})
check('Rejects a bad address', req('/api/block', {'ip': 'not-an-ip'})[0] == 400)
sc, body, _ = req('/api/block', {'ip': '203.0.113.9'})
src = {r['ip']: r for r in body.get('defense', {}).get('sources', [])}
check('A blocked address shows in the dossier', sc == 200 and src.get('203.0.113.9', {}).get('blocked'))
fwtext = req('/api/defense/export', {})[1].get('firewall', '')
check('Firewall export lists the address', all(x in fwtext for x in ('203.0.113.9', 'netsh', 'iptables')))
src2 = {r['ip']: r for r in req('/api/unblock', {'ip': '203.0.113.9'})[1].get('defense', {}).get('sources', [])}
check('Unblock clears the dossier flag', not src2.get('203.0.113.9', {}).get('blocked'))
req('/api/admin', {'on': False})

old = jar[0]
req('/api/logout', {})
jar[0] = old
check('A logged-out cookie no longer works', req('/api/state')[0] == 401)

# ---------- 9. Security self-test (an adversary scores the live server; brute-force locks last) ----------
import audit  # noqa: E402
rep = audit.run_audit(BASE, os.path.join(D, 'ca.crt'), password=PW)
check('Self-test blocks every abnormal access attempt and scores 100', rep['failures'] == [] and rep['score'] == 100,
      f"score {rep['score']}, failures {rep['failures']}")
check('Self-test covers every category', {p['category'] for p in rep['probes']} ==
      {'auth', 'authz', 'forgery', 'transport', 'integrity', 'audit'})
with open(os.path.join(D, 'audit_report.json'), 'w', encoding='utf-8') as fh:
    json.dump(rep, fh)
sv = app._selftest()
check('Security page reads the self-test report', bool(sv) and sv['score'] == 100 and len(sv['categories']) == 6)

srv.shutdown()
srv.server_close()
tmp.cleanup()
sys.exit(0 if ok_all else 1)
