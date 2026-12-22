"""Robot Guard server: find, approve and check robot hardware on your network, then program it.

    python3 server.py            # set a password on first run, then open the printed address on the iPad
    python3 server.py --demo     # preview with a fake network (password: demo-password)

Use it only on a network you manage. It never talks to outside servers.
"""
import argparse
import getpass
import hashlib
import http.server
import ipaddress
import json
import os
import secrets
import ssl
import sys
import tempfile
import threading
import time

import certs
import netscan
from remote import LANGS, USER, DemoRemote, Remote, RemoteError
from store import Store

HERE = os.path.dirname(os.path.abspath(__file__))
WEB = os.path.join(HERE, 'web')
STATIC = {'/': ('index.html', 'text/html; charset=utf-8'),
          '/app.js': ('app.js', 'text/javascript; charset=utf-8'),
          '/style.css': ('style.css', 'text/css; charset=utf-8'),
          '/sw.js': ('sw.js', 'text/javascript; charset=utf-8'),
          '/manifest.webmanifest': ('manifest.webmanifest', 'application/manifest+json'),
          '/icon-180.png': ('icon-180.png', 'image/png'),
          '/icon-512.png': ('icon-512.png', 'image/png')}
ROLES = {'server': 'Server', 'computer': 'Computer', 'pi': 'Single-board (Pi)', 'nas': 'NAS / storage',
         'arm': 'Robot arm', 'gripper': 'Gripper', 'mobile': 'Mobile robot', 'camera': 'Camera',
         'sensor': 'Sensor', 'controller': 'Controller', 'other': 'Other'}
IDLE, MAX_AGE, REVEAL, ADMIN = 600, 8 * 3600, 60, 900     # seconds
MAX_BODY, MAX_CODE = 128 * 1024, 32 * 1024
COOKIE = '__Host-rg'


class Err(Exception):
    def __init__(self, code, msg, need='', attack=''):
        super().__init__(msg)
        self.code, self.msg, self.need = code, msg, need       # need: 'login' or 'admin'
        self.attack = attack                                   # if set, a defensive 'offence' to record


class Watch:
    """Defence: watches abnormal access to THIS server, blocks repeat offenders by source address, and
    keeps a record (who, when, what they tried) so the operator can block them at the firewall and report.
    It only ever refuses incoming traffic. It never reaches out to, scans, or controls anyone's computer —
    hacking back would itself be illegal unauthorized access. Blocking is defence, not counter-attack."""
    RULES = {'off-network': 'Connected from outside the private network',
             'rebind': 'Wrong Host header (DNS rebinding)', 'csrf': 'Request forged from another site',
             'password': 'Wrong password', 'token': 'Wrong program token',
             'traversal': 'Tried to reach server files'}
    CAP = 512

    def __init__(self, clock, audit, window=600, threshold=8, ban=1800):
        self.clock, self.audit = clock, audit
        self.window, self.threshold, self.ban = window, threshold, ban
        self.rec = {}       # ip -> record. In memory only, gone when the server stops
        self.lock = threading.Lock()

    @staticmethod
    def _local(ip):
        return ip in ('127.0.0.1', '::1', 'localhost')        # never block this computer or the operator

    def _rec(self, ip, now):
        r = self.rec.get(ip)
        if not r:
            if len(self.rec) >= self.CAP:                      # drop the stalest record
                old = min(self.rec, key=lambda k: self.rec[k]['last'])
                if not self.rec[old]['manual'] and now >= self.rec[old]['auto_until']:
                    self.rec.pop(old, None)
            r = dict(count=0, first=now, last=now, firstw=time.time(), lastw=time.time(),
                     rules=set(), auto_until=0, manual=False)
            self.rec[ip] = r
        return r

    def offense(self, ip, rule):
        if self._local(ip):
            return
        now = self.clock()
        with self.lock:
            r = self._rec(ip, now)
            if r['count'] and now - r['last'] > self.window and not r['manual'] and now >= r['auto_until']:
                r['count'], r['first'], r['firstw'], r['rules'] = 0, now, time.time(), set()
            r['count'] += 1
            r['last'], r['lastw'] = now, time.time()
            r['rules'].add(rule)
            if r['count'] >= self.threshold and r['auto_until'] <= now and not r['manual']:
                r['auto_until'] = now + self.ban
                self.audit('Attacker blocked', f'{ip}: {r["count"]} attempts ({", ".join(sorted(r["rules"]))})')

    def hit(self, ip):
        if self._local(ip):
            return
        now = self.clock()
        with self.lock:
            self._rec(ip, now)['last'] = now

    def blocked(self, ip):
        if self._local(ip):
            return False
        now = self.clock()
        with self.lock:
            r = self.rec.get(ip)
            return bool(r and (r['manual'] or now < r['auto_until']))

    def block(self, ip):
        if self._local(ip):
            raise Err(400, 'This computer cannot be blocked.')
        now = self.clock()
        with self.lock:
            self._rec(ip, now)['manual'] = True
        self.audit('Address blocked', ip)

    def unblock(self, ip):
        with self.lock:
            r = self.rec.get(ip)
            if r:
                r['manual'], r['auto_until'] = False, 0
        self.audit('Address unblocked', ip)

    def clear(self, ip):
        """A good sign-in from an address clears its offences, so the operator never blocks themselves."""
        with self.lock:
            r = self.rec.get(ip)
            if r and not r['manual']:
                self.rec.pop(ip, None)

    def dossier(self):
        now = self.clock()
        with self.lock:
            rows = sorted(self.rec.items(), key=lambda kv: kv[1]['lastw'], reverse=True)
            return [dict(ip=ip, count=r['count'], first=int(r['firstw']), last=int(r['lastw']),
                         rules=[self.RULES.get(x, x) for x in sorted(r['rules'])],
                         blocked=bool(r['manual'] or now < r['auto_until']), manual=r['manual'])
                    for ip, r in rows]

    def export(self):
        now = self.clock()
        with self.lock:
            ips = [ip for ip, r in self.rec.items() if r['manual'] or now < r['auto_until']]
        out = ['# Robot Guard - block these source addresses at your OS firewall.',
               '# They repeatedly sent abnormal or unauthorized requests to your server.',
               '# Review them, then run as Administrator (Windows) or with sudo (Linux).',
               '# This blocks incoming traffic only. It does not touch the other computer.', '']
        if not ips:
            out.append('# No addresses are blocked right now.')
            return '\n'.join(out) + '\n'
        out.append('REM Windows (Command Prompt as Administrator):')
        out += [f'netsh advfirewall firewall add rule name="RobotGuard {ip}" dir=in action=block remoteip={ip}'
                for ip in ips]
        out += ['', '# Linux (root):']
        out += [f'iptables -A INPUT -s {ip} -j DROP' for ip in ips]
        return '\n'.join(out) + '\n'


class App:
    def __init__(self, store, scanner, demo=False, clock=time.monotonic, remote=None):
        self.st, self.sc, self.demo, self.clock = store, scanner, demo, clock
        self.remote = remote or Remote(store.dir)
        self.sessions = {}      # token -> times. In memory only, gone when the server stops
        self.fails = {}         # client address -> (failures, retry time). In memory only
        self.nonces = {}        # one-time challenges for paired iPads
        self.seen = []          # latest scan. In memory only
        self.scanned = None
        self.status_cache = {}  # alias -> status dict. In memory only
        self.fleet = None       # last command run across hosts. In memory only
        self.watch = Watch(self.clock, self.st.audit)   # blocks repeat attackers, keeps a record
        self.lock = threading.RLock()
        self.scan_lock = threading.Lock()

    # ---------- Sign-in ----------
    def nonce(self):
        now = self.clock()
        with self.lock:
            self.nonces = {n: t for n, t in self.nonces.items() if now - t < 60}
            if len(self.nonces) >= 100:
                raise Err(429, 'Too many sign-in requests. Try again in a minute.')
            n = secrets.token_hex(32)
            self.nonces[n] = now
            return n

    def verify(self, b, peer, host, purpose):
        """Password, or a signature made by a paired iPad after Face ID. Returns the pad id or None."""
        if 'sig' in b:
            with self.lock:
                t = self.nonces.pop(str(b.get('nonce')), None)
            if t is None or self.clock() - t > 60:
                raise Err(401, 'The sign-in request expired. Try again.')
            if not self.st.check_signature(b.get('pad'), f'robot-guard\n{purpose}\n{host}\n{b["nonce"]}', b['sig']):
                raise Err(401, 'This iPad is not paired. Use the password.', 'pair')
            return b['pad']
        now = self.clock()
        with self.lock:
            n, until = self.fails.get(peer, (0, 0))
            if now < until:
                raise Err(429, f'Too many tries. Wait {int(until - now) + 1} seconds.', attack='password')
            # count it as a failure first so parallel tries are counted too, and clear it if correct
            n += 1
            self.fails[peer] = (n, now + min(30 * 2 ** (n - 5), 3600) if n >= 5 else 0)
        if not self.st.check_password(b.get('password')):
            if n >= 5:
                self.st.audit('Login blocked', f'{n} wrong passwords')
            raise Err(401, 'Wrong password.', attack='password')
        with self.lock:
            self.fails.pop(peer, None)

    def login(self, b, peer, host):
        pad = self.verify(b, peer, host, 'login')
        t = secrets.token_urlsafe(32)
        now = self.clock()
        with self.lock:
            self.sessions[t] = dict(start=now, last=now, reveal=0, admin=0, pad=pad)     # starts in privacy mode
        self.watch.clear(peer)     # a good sign-in clears this address, so the operator never self-blocks
        self.st.audit('Login', ('Paired iPad' if pad else 'Password') + ', privacy mode on')
        return t

    def session(self, t):
        now = self.clock()
        with self.lock:
            for k in [k for k, s in self.sessions.items() if now - s['last'] > IDLE or now - s['start'] > MAX_AGE]:
                self._drop(k)
            s = self.sessions.get(t or '')
            if not s:
                raise Err(401, 'Please log in.', 'login')
            return s

    def need_admin(self, s):
        if self.clock() >= s['admin']:
            raise Err(403, 'This needs admin access.', 'admin')

    def _drop(self, t):
        self.sessions.pop(t, None)
        if not self.sessions:      # nobody is watching: forget other people's devices
            self.seen, self.scanned = [], None

    def logout(self, t):
        with self.lock:
            self._drop(t)
        self.st.audit('Logout')

    # ---------- State shown in the app ----------
    def conflicts(self):
        """Suspicious identities: another device on an approved address, or one device answering on many (ARP spoofing)."""
        at = {d['ip']: d['mac'] for d in self.seen}
        macs = set(at.values())
        out = {}
        for mac, d in self.st.s['devices'].items():
            if d['ip'] in at and at[d['ip']] != mac and mac not in macs:
                out[mac] = 'Another device is using this address. The hardware was replaced, or something is impersonating it.'
        for mac in macs:
            if sum(m == mac for m in at.values()) > 1:
                out[mac] = 'One device answers on several addresses. This can be ARP spoofing, or normal for a router or repeater.'
        return out

    def state(self, s, peer):
        with self.lock, self.st.lock:
            now = self.clock()
            shown = now < s['reveal']
            conf = self.conflicts()
            online = {d['mac']: d for d in self.seen}
            devs = []
            for mac in list(dict.fromkeys(list(self.st.s['devices']) + list(online))):
                d, o = self.st.s['devices'].get(mac), online.get(mac)
                ip = o['ip'] if o else d['ip']
                f = [dict(port=p, service=netscan.PORTS[p][0], risk=netscan.PORTS[p][1], why=netscan.PORTS[p][2],
                          fix=netscan.PORTS[p][3]) for p in (d or {}).get('ports') or [] if p in netscan.PORTS]
                devs.append(dict(
                    id=self.st.alias(mac), approved=bool(d), online=bool(o), self=bool(o and o['self']),
                    here=ip == peer and not (o and o['self']),
                    name=d['name'] if d else '', role=d['role'] if d else '',
                    vendor=o['vendor'] if o else netscan.vendor(mac),
                    # device names often contain a person's name (Sam's iPhone), so hide them too
                    host=(o['host'] if o else '') if shown else '',
                    ip=ip if shown else '.'.join(ip.split('.')[:1] + ['•••'] * 3),
                    mac=mac if shown else '••:••:••:••:••:••',
                    probed=(d or {}).get('probed'), findings=f, conflict=conf.get(mac, ''),
                    owned=bool((d or {}).get('owned')), ssh=self._ssh_view(mac, d)))
            log, ok = self.st.read_audit()
            return dict(devices=devs, scanned=self.scanned, roles=ROLES, locked=self.st.s['locked'],
                        token=bool(self.st.s['token']), reveal=max(0, int(s['reveal'] - now)), audit=log,
                        audit_ok=ok, demo=self.demo, admin=max(0, int(s['admin'] - now)), pad=s['pad'],
                        pads=[dict(id=k, name=p['name'], t=p['t']) for k, p in self.st.s['pads'].items()],
                        fleet=self.fleet, selftest=self._selftest(),
                        defense=dict(threshold=self.watch.threshold, sources=self.watch.dossier()))

    def _selftest(self):
        """The latest security self-test report written by audit.py, if any (read-only, defensive)."""
        try:
            with open(os.path.join(self.st.dir, 'audit_report.json'), encoding='utf-8') as f:
                r = json.load(f)
        except (OSError, ValueError):
            return None
        if not isinstance(r, dict):
            return None
        cats = r.get('categories') if isinstance(r.get('categories'), dict) else {}
        return dict(t=r.get('t'), score=int(r.get('score', 0)), passed=int(r.get('passed', 0)),
                    total=int(r.get('total', 0)), had_password=bool(r.get('had_password')),
                    failures=[str(x)[:80] for x in (r.get('failures') or [])][:20],
                    categories=[dict(name=str(c.get('name'))[:40], pct=int(c.get('pct', 0)))
                                for c in cats.values() if isinstance(c, dict)])

    def _ssh_view(self, mac, d):
        x = (d or {}).get('ssh')
        if not x:
            return None
        alias = self.st.alias(mac)
        j = self.remote.jobs.get(alias)
        return dict(user=x['user'], ready=x['ready'], system=x.get('system', ''),
                    running=bool(j and j.state == 'running'), status=self.status_cache.get(alias))

    # ---------- Actions ----------
    def scan(self):
        if not self.scan_lock.acquire(blocking=False):
            raise Err(409, 'A scan is already running.')
        try:
            seen = self.sc.discover()
        except (OSError, ValueError) as e:
            raise Err(400, str(e))
        finally:
            self.scan_lock.release()
        with self.lock:
            if not self.sessions:      # logged out during the scan: discard it
                return
            self.seen, self.scanned = seen, int(time.time())
            for d in seen:
                if d['mac'] in self.st.s['devices']:
                    self.st.s['devices'][d['mac']]['ip'] = d['ip']
        self.st.audit('Scan', f'{len(seen)} devices answered')

    def _find(self, id_, approved):
        pool = self.st.s['devices'] if approved else {d['mac']: d for d in self.seen}
        for mac in pool:
            if secrets.compare_digest(self.st.alias(mac).encode(), str(id_).encode()):
                return mac, pool[mac]
        raise Err(404, 'Device not found. Scan again.')

    def approve(self, b):
        with self.lock:
            mac, d = self._find(b.get('id'), False)
            name = str(b.get('name', '')).strip()
            if b.get('consent') is not True:
                raise Err(400, 'Confirm that you own this device or have permission to manage it.')
            if not 1 <= len(name) <= 40 or not name.isprintable():
                raise Err(400, 'Enter a name of 1 to 40 characters.')
            if b.get('role') not in ROLES:
                raise Err(400, 'Choose a role.')
            if any(o['name'] == name for m, o in self.st.s['devices'].items() if m != mac):
                raise Err(400, 'Another device already has this name.')
            old = self.st.s['devices'].get(mac, {})
            self.st.s['devices'][mac] = dict(name=name, role=b['role'], ip=d['ip'], ports=old.get('ports'),
                                             probed=old.get('probed'), salt=old.get('salt') or secrets.token_hex(16),
                                             ssh=old.get('ssh'), draft=old.get('draft'), owned=old.get('owned', False))
        self.st.audit('Device approved', f'{name} ({ROLES[b["role"]]})')

    def remove(self, b):
        with self.lock:
            mac, d = self._find(b.get('id'), True)
            del self.st.s['devices'][mac]
        self.remote.forget(self.st.alias(mac))
        self.st.audit('Approval removed', d['name'])

    def attest(self, b):
        """Record that the operator confirms they own, or are authorized over, this device.
        Controlling a device (remote access, running programs) is refused until this is on. The
        checkbox is an attestation kept in the audit log; it never grants access by itself - the
        device must also have installed this server's key."""
        with self.lock:
            mac, d = self._find(b.get('id'), True)
            owned = b.get('owned') is True
            d['owned'] = owned
            self.st.save()
        self.st.audit('Ownership confirmed' if owned else 'Ownership confirmation withdrawn', d['name'])

    def _owned(self, d):
        if not d.get('owned'):
            raise Err(403, 'Confirm you own or are authorized over this device (check the ownership box) '
                           'before controlling it.', attack='')

    def probe(self, b):
        with self.lock:
            mac, d = self._find(b.get('id'), True)       # approved devices only
            ip, mine = d['ip'], any(o['self'] and o['mac'] == mac for o in self.seen)
        if not mine and self.sc.mac_at(ip) != mac:
            raise Err(409, 'Not checked: this device is off, or another device now uses its address. Scan again.')
        try:
            ports = self.sc.probe(ip)
        except ValueError as e:
            raise Err(400, str(e))
        with self.lock:
            if self.st.s['devices'].get(mac) is not d:
                raise Err(409, 'The approval changed during the check.')
            d['ports'], d['probed'] = ports, int(time.time())
        self.st.audit('Security check', f'{d["name"]}: {len(ports)} open ports')

    def robot_devices(self):
        with self.lock, self.st.lock:
            if self.st.s['locked']:
                raise Err(423, 'Robot access is blocked.')
            conf = self.conflicts()
            return dict(devices=[dict(name=d['name'], role=d['role'], ip=d['ip'], key=self.st.link_key(m))
                                 for m, d in self.st.s['devices'].items() if m not in conf])

    # ---------- Admin access to approved devices ----------
    def _target(self, b, ready=True):
        with self.lock:
            mac, d = self._find(b.get('id'), True)
            if self.st.s['locked']:
                raise Err(423, 'Robot access is blocked. Allow it first.')
            if mac in self.conflicts():
                raise Err(409, 'The identity of this device is in doubt. Scan again before connecting.')
            if ready and not (d.get('ssh') or {}).get('ready'):
                raise Err(400, 'Set up remote access for this device first.')
            return self.st.alias(mac), d

    def ssh_setup(self, b):
        alias, d = self._target(b, ready=False)
        self._owned(d)
        user = b.get('user')
        if not isinstance(user, str) or not USER.fullmatch(user):
            raise Err(400, 'Enter the login name used on the device, such as pi.')
        pub = self.remote.public_key(alias)
        key, fp = self.remote.host_key(d['ip'])
        with self.lock:
            d['ssh'] = dict(user=user, key=key, fp=fp, ready=False)
            self.st.save()
        self.st.audit('Remote access setup started', d['name'])
        # restrict: this key cannot forward ports or agents
        return dict(fingerprint=fp, command="mkdir -p ~/.ssh && chmod 700 ~/.ssh && echo 'restrict,pty " + pub +
                    "' >> ~/.ssh/authorized_keys && chmod 600 ~/.ssh/authorized_keys")

    def ssh_trust(self, b):
        alias, d = self._target(b, ready=False)
        x = d.get('ssh')
        if not x or b.get('fingerprint') != x['fp']:
            raise Err(400, 'The fingerprint changed. Start the setup again.')
        self.remote.pin(alias, x['key'])
        x['system'] = self.remote.test(alias, x['user'], d['ip'])
        x['ready'] = True
        self.st.audit('Remote access on', d['name'])

    def ssh_forget(self, b):
        with self.lock:
            mac, d = self._find(b.get('id'), True)
            d['ssh'] = None
        self.remote.forget(self.st.alias(mac))
        self.st.audit('Remote access off', d['name'])

    def draft(self, b):
        with self.lock:
            _, d = self._find(b.get('id'), True)
            lang, code = b.get('lang'), b.get('code')
            if lang not in LANGS or not isinstance(code, str) or len(code) > MAX_CODE:
                raise Err(400, 'The program is too long (32,000 characters at most).')
            d['draft'] = dict(lang=lang, code=code)
            self.st.save()
            return d

    def run(self, b):
        alias, d = self._target(b)
        self._owned(d)
        self.draft(b)
        self.remote.run(alias, d['ssh']['user'], d['ip'], b['lang'], b['code'])
        # the program may contain secrets, so log only its size and hash
        self.st.audit('Program started', f'{d["name"]}: {b["lang"]}, {len(b["code"])} characters, '
                      f'SHA-256 {hashlib.sha256(b["code"].encode()).hexdigest()[:12]}')

    def job(self, b):
        with self.lock:
            mac, d = self._find(b.get('id'), True)
        j = self.remote.jobs.get(self.st.alias(mac))
        return dict(job=j.view() if j else None, draft=d.get('draft'))

    # ---------- Fleet: the hosts you have enrolled, managed together ----------
    def _ready_targets(self, ids):
        """(alias, user, ip, name) for connected hosts, optionally limited to the given ids."""
        ids = set(ids) if isinstance(ids, list) else None
        with self.lock:
            if self.st.s['locked']:
                raise Err(423, 'Robot access is blocked. Allow it first.')
            conf = self.conflicts()
            out = []
            for mac, d in self.st.s['devices'].items():
                x = d.get('ssh')
                alias = self.st.alias(mac)
                if x and x['ready'] and d.get('owned') and mac not in conf and (ids is None or alias in ids):
                    out.append((alias, x['user'], d['ip'], d['name']))
        if not out:
            raise Err(400, 'No connected, owner-confirmed hosts selected. Set up remote access and confirm '
                           'ownership on a device first.')
        return out

    def refresh_status(self, b):
        targets = self._ready_targets(b.get('ids'))
        res = self.remote.status_all([t[:3] for t in targets])
        now = int(time.time())
        with self.lock:
            for alias, st in res.items():
                self.status_cache[alias] = dict(t=now, **st)
        self.st.audit('Status checked', f'{len(targets)} hosts')

    def fleet_run(self, b):
        lang, code = b.get('lang'), b.get('code')
        if lang not in LANGS or not isinstance(code, str) or len(code) > MAX_CODE:
            raise Err(400, 'The program is too long (32,000 characters at most).')
        targets = self._ready_targets(b.get('ids'))
        names = {t[0]: t[3] for t in targets}
        res = self.remote.collect([t[:3] for t in targets], lang, code)
        for r in res:
            r['name'] = names.get(r['alias'], '')
        with self.lock:
            self.fleet = dict(t=int(time.time()), lang=lang, results=res)
        self.st.audit('Fleet command', f'{len(targets)} hosts, {lang}, '
                      f'SHA-256 {hashlib.sha256(code.encode()).hexdigest()[:12]}')

    def unpair(self, b):
        with self.lock:
            p = self.st.s['pads'].pop(str(b.get('id')), None)
            if not p:
                raise Err(404, 'This iPad is not paired.')
            self.st.save()
            for t in [t for t, s in self.sessions.items() if s['pad'] == b['id']]:
                self._drop(t)
        self.st.audit('iPad removed', p['name'])

    # what each action needs. 'admin' asks for Face ID or the password again, then lasts 15 minutes
    NEEDS_ADMIN = {'/api/token', '/api/key', '/api/pair', '/api/unpair', '/api/ssh/setup', '/api/ssh/trust',
                   '/api/run', '/api/fleet/run', '/api/block', '/api/unblock', '/api/defense/export', '/api/attest'}

    def act(self, path, b, s, peer, host):
        if path in self.NEEDS_ADMIN:
            self.need_admin(s)
        if path == '/api/admin':
            if b.get('on') is False:
                s['admin'] = 0
            else:
                self.verify(b, peer, host, 'admin')
                s['admin'] = self.clock() + ADMIN
                self.st.audit('Admin access on', f'{ADMIN // 60} minutes')
        elif path == '/api/scan':
            self.scan()
        elif path == '/api/approve':
            self.approve(b)
        elif path == '/api/remove':
            self.remove(b)
        elif path == '/api/attest':
            self.attest(b)
        elif path == '/api/probe':
            self.probe(b)
        elif path == '/api/reveal':
            if b.get('on') is True:
                self.need_admin(s)
                s['reveal'] = self.clock() + REVEAL
                self.st.audit('Addresses shown', f'{REVEAL} seconds')
            else:
                s['reveal'] = 0
        elif path == '/api/lock':
            on = b.get('on') is not False
            if not on:
                self.need_admin(s)       # blocking is instant, allowing needs admin
            self.st.s['locked'] = on
            if on:
                self.remote.stop_all('Robot access was blocked.')
            self.st.audit('Robot access blocked' if on else 'Robot access allowed')
        elif path == '/api/token':
            t = self.st.new_token()
            self.st.audit('Program token issued', 'The previous token no longer works')
            return dict(token=t)
        elif path == '/api/key':
            with self.lock:
                mac, d = self._find(b.get('id'), True)
                key = self.st.link_key(mac)
            self.st.audit('Device key shown', d['name'])
            return dict(key=key)
        elif path == '/api/pair':
            name = str(b.get('name', '')).strip()[:40]
            try:
                id_ = self.st.pair(b.get('pub', ''), name if name.isprintable() and name else 'iPad')
            except (ValueError, TypeError):
                raise Err(400, 'The iPad sent an invalid key.')
            s['pad'] = id_
            self.st.audit('iPad paired', self.st.s['pads'][id_]['name'])
            return dict(id=id_)
        elif path == '/api/unpair':
            self.unpair(b)
        elif path == '/api/ssh/setup':
            return self.ssh_setup(b)
        elif path == '/api/ssh/trust':
            self.ssh_trust(b)
        elif path == '/api/ssh/forget':
            self.ssh_forget(b)
        elif path == '/api/draft':
            self.draft(b)
            return {}
        elif path == '/api/run':
            self.run(b)
        elif path == '/api/status':          # read-only probe, like a port check
            self.refresh_status(b)
        elif path == '/api/fleet/run':
            self.fleet_run(b)
        elif path == '/api/stop':            # stopping never needs admin
            with self.lock:
                mac, d = self._find(b.get('id'), True)
            self.remote.stop(self.st.alias(mac), 'Stopped from the app.')
            self.st.audit('Program stopped', d['name'])
        elif path == '/api/block':
            self.watch.block(self._ip(b.get('ip')))
        elif path == '/api/unblock':
            self.watch.unblock(self._ip(b.get('ip')))
        elif path == '/api/defense/export':
            return dict(firewall=self.watch.export())
        else:
            raise Err(404, 'Not found.')
        return self.state(s, peer)

    @staticmethod
    def _ip(value):
        try:
            return str(ipaddress.ip_address(str(value).strip()))
        except ValueError:
            raise Err(400, 'Enter a valid IP address.')


class Handler(http.server.BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'
    timeout = 20
    app = None
    hosts = ()
    ca = None
    secure = True       # False in the on-this-computer desktop window: plain HTTP on loopback only
    allow_peer = staticmethod(lambda ip: ip == '127.0.0.1' or netscan.is_private(ip))

    def version_string(self):
        return 'rg'

    def cookie_name(self):
        return COOKIE if self.secure else 'rg'      # __Host- needs HTTPS; loopback HTTP cannot use it

    def set_cookie(self, value, clear=False):
        attrs = '; Secure' if self.secure else ''
        tail = '; Max-Age=0' if clear else ''
        return ('Set-Cookie', f'{self.cookie_name()}={value}; Path=/{attrs}; HttpOnly; SameSite=Strict{tail}')

    def log_message(self, *a):      # never print or store client addresses
        pass

    def reply(self, code, body, ctype='application/json; charset=utf-8', extra=()):
        if not isinstance(body, bytes):
            body = json.dumps(body, ensure_ascii=False).encode()
        self.send_response(code)
        for k, v in (('Content-Type', ctype), ('Content-Length', str(len(body))), ('Cache-Control', 'no-store'),
                     ('X-Content-Type-Options', 'nosniff'), ('Referrer-Policy', 'no-referrer'),
                     ('Strict-Transport-Security', 'max-age=31536000'), ('Cross-Origin-Opener-Policy', 'same-origin'),
                     ('Cross-Origin-Resource-Policy', 'same-origin'),
                     ('Permissions-Policy', 'camera=(), microphone=(), geolocation=()'),
                     ('Content-Security-Policy', "default-src 'none'; script-src 'self'; style-src 'self'; img-src 'self'; "
                      "connect-src 'self'; manifest-src 'self'; worker-src 'self'; base-uri 'none'; form-action 'none'; "
                      "frame-ancestors 'none'"), *extra):
            self.send_header(k, v)
        self.end_headers()
        self.wfile.write(body)

    def cookie(self):
        for c in self.headers.get('Cookie', '').split(';'):
            k, _, v = c.strip().partition('=')
            if k == self.cookie_name():
                return v
        return ''

    def handle_req(self, post):
        peer = self.client_address[0]
        try:
            if self.app.watch.blocked(peer):
                self.app.watch.hit(peer)
                raise Err(403, 'This address is blocked.')
            if not self.allow_peer(peer):
                raise Err(403, 'Only clients on the same private network can connect.', attack='off-network')
            raw = b''
            if post:       # read the body even when refusing, or the browser never gets the error message
                n = self.headers.get('Content-Length', '')
                if not n.isdecimal() or int(n) > MAX_BODY:
                    raise Err(400, 'Invalid request.')
                raw = self.rfile.read(int(n))
            host = self.headers.get('Host', '')
            if host not in self.hosts:            # stops DNS rebinding
                raise Err(421, 'Use the address printed by the server.', attack='rebind')
            body = {}
            if post:
                scheme = 'https' if self.secure else 'http'
                if self.headers.get('Origin') != scheme + '://' + host or self.headers.get('X-RG') != '1':
                    raise Err(403, 'The request came from another site.', attack='csrf')     # stops CSRF
                try:
                    body = json.loads(raw or b'{}')
                except ValueError:
                    body = None
                if not isinstance(body, dict):
                    raise Err(400, 'Invalid request.')
            self.route(post, self.path.split('?')[0], body, peer, host)
        except RemoteError as e:
            self.reply(502, dict(error=str(e)))
        except Err as e:
            if e.attack:
                self.app.watch.offense(peer, e.attack)
            self.close_connection = True
            self.reply(e.code, dict(error=e.msg, need=e.need))

    def route(self, post, path, body, peer, host):
        app, tok = self.app, self.cookie()
        if '..' in self.path or '%2e' in self.path.lower():        # path traversal probe
            raise Err(404, 'Not found.', attack='traversal')
        if not post:
            if path in STATIC:
                name, ctype = STATIC[path]
                with open(os.path.join(WEB, name), 'rb') as f:
                    return self.reply(200, f.read(), ctype)
            if path == '/ca.crt' and self.ca:
                with open(self.ca, 'rb') as f:
                    return self.reply(200, f.read(), 'application/x-x509-ca-cert')
            if path == '/api/robot/devices':
                t = self.headers.get('Authorization', '')
                if not t.startswith('Bearer ') or not app.st.check_token(t[7:]):
                    raise Err(401, 'Wrong program token.', attack='token')
                return self.reply(200, app.robot_devices())
            if path == '/api/nonce':
                return self.reply(200, dict(nonce=app.nonce()))
            if path == '/api/state':
                s = app.session(tok)
                return self.reply(200, app.state(s, peer))      # refreshing does not delay the auto-lock
            raise Err(404, 'Not found.')
        if path == '/api/login':
            t = app.login(body, peer, host)
            return self.reply(200, app.state(app.session(t), peer), extra=[self.set_cookie(t)])
        s = app.session(tok)
        if path == '/api/logout':
            app.logout(tok)
            return self.reply(200, {}, extra=[self.set_cookie('', clear=True)])
        if path == '/api/job':             # polling output does not delay the auto-lock either
            return self.reply(200, app.job(body))
        s['last'] = app.clock()
        if path == '/api/touch':
            return self.reply(200, {})
        self.reply(200, app.act(path, body, s, peer, host))

    def do_GET(self):
        self.handle_req(False)

    def do_POST(self):
        self.handle_req(True)


class Server(http.server.ThreadingHTTPServer):
    daemon_threads = True

    def __init__(self, addr, handler, ctx):
        super().__init__(addr, handler)
        self.ctx = ctx

    def finish_request(self, request, client_address):
        # handshake in the per-connection thread, so one slow client cannot stall the server
        request.settimeout(10)
        with self.ctx.wrap_socket(request, server_side=True) as tls:
            self.RequestHandlerClass(tls, client_address, self)

    def handle_error(self, request, client_address):
        e = sys.exc_info()[1]
        if not isinstance(e, OSError):      # ignore dropped connections, report only bugs (without addresses)
            print('Internal error:', type(e).__name__, e, file=sys.stderr)


def build(app, path, bind, port, cert_ip):
    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    ctx.minimum_version = ssl.TLSVersion.TLSv1_2
    ctx.load_cert_chain(os.path.join(path, 'srv.crt'), os.path.join(path, 'srv.key'))
    h = type('H', (Handler,), dict(app=app, ca=os.path.join(path, 'ca.crt')))
    srv = Server((bind, port), h, ctx)
    dns, ips = certs.names(cert_ip)
    h.hosts = {f'{n}:{srv.server_address[1]}' for n in dns + ips + [bind]}
    return srv


def build_local(app, port=0):
    """Plain HTTP on 127.0.0.1 only, for the desktop window on this computer (no TLS, no openssl).
    Loopback traffic never leaves the machine, and only this computer may connect."""
    h = type('H', (Handler,), dict(app=app, secure=False,
                                   allow_peer=staticmethod(lambda ip: ip == '127.0.0.1')))
    srv = http.server.ThreadingHTTPServer(('127.0.0.1', port), h)
    srv.daemon_threads = True
    h.hosts = {f'{n}:{srv.server_address[1]}' for n in ('127.0.0.1', 'localhost')}
    return srv


def main():
    ap = argparse.ArgumentParser(description='Robot Guard server')
    ap.add_argument('--port', type=int, default=8443)
    ap.add_argument('--subnet', help='network to scan (default: /24 of this computer)')
    ap.add_argument('--data', default=os.path.join(os.path.expanduser('~'), '.robot_guard'))
    ap.add_argument('--set-password', action='store_true', help='set a new password (also removes paired iPads)')
    ap.add_argument('--renew-cert', action='store_true', help='create a new certificate (iPads must trust it again)')
    ap.add_argument('--demo', action='store_true', help='preview with a fake network (this computer only)')
    a = ap.parse_args()
    if a.demo:
        a.data = tempfile.mkdtemp(prefix='robot_guard_demo_')
        scanner, bind = netscan.DemoScanner(), '127.0.0.1'
    else:
        if a.subnet:
            try:
                netscan.check_subnet(a.subnet)
            except ValueError as e:
                sys.exit(str(e))
        scanner = netscan.Scanner(a.subnet)
        bind = scanner.ip
        if not netscan.is_private(bind):
            sys.exit('Not started: this computer is not on a private network such as home Wi-Fi.')
    st = Store(a.data)
    if a.demo:
        st.set_password('demo-password')
    elif a.set_password or not st.s['pw']:
        pw = getpass.getpass('New password (12 characters or more): ')
        if pw != getpass.getpass('Again: '):
            sys.exit('The passwords do not match.')
        try:
            st.set_password(pw)
        except ValueError as e:
            sys.exit(str(e))
        st.audit('Password set')
    try:
        new, cert_ip = certs.ensure(a.data, bind, a.renew_cert)
    except RuntimeError as e:
        sys.exit(str(e))
    srv = build(App(st, scanner, a.demo, remote=DemoRemote(a.data) if a.demo else None), a.data, bind, a.port, cert_ip)
    dns = certs.names(bind)[0][0]
    if a.demo:
        print(f'Preview: https://localhost:{a.port}   Password: demo-password')
    else:
        print(f'iPad app address:  {dns}:{a.port}   (or {cert_ip}:{a.port})')
        print(f'In Safari:         https://{dns}:{a.port}')
        if new:
            print('New certificate. For Safari, install this file on the iPad:', os.path.join(a.data, 'ca.crt'))
        if cert_ip != bind:
            print(f'This computer moved from {cert_ip} to {bind}. Use the .local address, or run again with --renew-cert.')
        print('Server fingerprint (compare in the iPad app):')
        fp = certs.fingerprint(a.data).replace(':', '')
        for i in range(0, 64, 32):
            print('   ', ' '.join(fp[j:j + 4] for j in range(i, i + 32, 4)))
    print('Press Ctrl+C to quit')
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        srv.RequestHandlerClass.app.remote.stop_all('The server stopped.')


if __name__ == '__main__':
    main()
