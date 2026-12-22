"""로봇 가드 서버: 내 네트워크의 로봇 하드웨어를 찾고, 승인하고, 점검하고, 프로그램에 연결한다.

    python3 server.py            # 첫 실행에 비밀번호를 정하고, 화면에 나온 주소를 iPad 에서 연다
    python3 server.py --demo     # 가짜 네트워크로 화면 미리 보기 (비밀번호: demo-password)

집·학교·연구실의 '내가 관리하는' 네트워크에서만 쓴다. 외부 서버와는 통신하지 않는다.
"""
import argparse
import getpass
import http.server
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
ROLES = {'arm': '로봇팔', 'gripper': '그리퍼', 'mobile': '이동 로봇', 'camera': '카메라', 'sensor': '센서',
         'controller': '제어 컴퓨터', 'other': '기타'}
IDLE, MAX_AGE, REVEAL = 600, 8 * 3600, 60     # 초
COOKIE = '__Host-rg'


class Err(Exception):
    def __init__(self, code, msg):
        super().__init__(msg)
        self.code, self.msg = code, msg


class App:
    def __init__(self, store, scanner, demo=False, clock=time.monotonic):
        self.st, self.sc, self.demo, self.clock = store, scanner, demo, clock
        self.sessions = {}      # 토큰 → 시각들. 메모리에만 있고 서버를 끄면 사라진다
        self.fails = {}         # 접속 주소 → (실패 횟수, 풀리는 시각). 메모리에만 둔다
        self.seen = []          # 마지막 찾기 결과. 메모리에만 둔다
        self.scanned = None
        self.lock = threading.RLock()
        self.scan_lock = threading.Lock()

    # ---------- 인증 ----------
    def verify(self, pw, peer):
        now = self.clock()
        with self.lock:
            n, until = self.fails.get(peer, (0, 0))
            if now < until:
                raise Err(429, f'시도가 너무 많습니다. {int(until - now) + 1}초 뒤에 다시 하세요.')
            # 확인하는 동안의 동시 시도도 세도록 먼저 실패로 적고, 맞으면 지운다
            n += 1
            self.fails[peer] = (n, now + min(30 * 2 ** (n - 5), 3600) if n >= 5 else 0)
        if not self.st.check_password(pw):
            if n >= 5:
                self.st.audit('로그인 차단', f'비밀번호 {n}회 틀림')
            raise Err(401, '비밀번호가 맞지 않습니다.')
        with self.lock:
            self.fails.pop(peer, None)

    def login(self, pw, peer):
        self.verify(pw, peer)
        t = secrets.token_urlsafe(32)
        now = self.clock()
        with self.lock:
            self.sessions[t] = dict(start=now, last=now, reveal=0)     # reveal=0: 프라이버시 모드로 시작
        self.st.audit('로그인', '프라이버시 모드로 시작')
        return t

    def session(self, t):
        now = self.clock()
        with self.lock:
            for k in [k for k, s in self.sessions.items() if now - s['last'] > IDLE or now - s['start'] > MAX_AGE]:
                self._drop(k)
            s = self.sessions.get(t or '')
            if not s:
                raise Err(401, '로그인이 필요합니다.')
            return s

    def _drop(self, t):
        self.sessions.pop(t, None)
        if not self.sessions:      # 아무도 보고 있지 않으면 다른 사람 기기의 흔적을 지운다
            self.seen, self.scanned = [], None

    def logout(self, t):
        with self.lock:
            self._drop(t)
        self.st.audit('로그아웃')

    # ---------- 화면 상태 ----------
    def conflicts(self):
        """신원이 의심스러운 주소: 승인 기기의 주소를 다른 기기가 쓰거나, 한 기기가 여러 주소로 답함(ARP 속임의 흔적)."""
        at = {d['ip']: d['mac'] for d in self.seen}
        macs = set(at.values())
        out = {}
        for mac, d in self.st.s['devices'].items():
            if d['ip'] in at and at[d['ip']] != mac and mac not in macs:
                out[mac] = '이 기기가 쓰던 주소를 다른 기기가 쓰고 있습니다. 기기가 바뀌었거나 누군가 흉내 내는 중일 수 있습니다.'
        for mac in macs:
            if sum(m == mac for m in at.values()) > 1:
                out[mac] = '한 기기가 여러 주소로 응답합니다. ARP 속임이거나, 공유기·중계기의 정상 동작일 수 있습니다.'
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
                    # 기기 이름에는 사람 이름이 들어가는 일이 많아(○○의 iPhone) 함께 가린다
                    host=(o['host'] if o else '') if shown else '',
                    ip=ip if shown else '.'.join(ip.split('.')[:1] + ['•••'] * 3),
                    mac=mac if shown else '••:••:••:••:••:••',
                    probed=(d or {}).get('probed'), findings=f, conflict=conf.get(mac, '')))
            log, ok = self.st.read_audit()
            return dict(devices=devs, scanned=self.scanned, roles=ROLES, locked=self.st.s['locked'],
                        token=bool(self.st.s['token']), reveal=max(0, int(s['reveal'] - now)), audit=log,
                        audit_ok=ok, demo=self.demo, idle=IDLE)

    # ---------- 동작 ----------
    def scan(self):
        if not self.scan_lock.acquire(blocking=False):
            raise Err(409, '이미 찾는 중입니다.')
        try:
            seen = self.sc.discover()
        except (OSError, ValueError) as e:
            raise Err(400, str(e))
        finally:
            self.scan_lock.release()
        with self.lock:
            if not self.sessions:      # 찾는 동안 로그아웃했으면 버린다
                return
            self.seen, self.scanned = seen, int(time.time())
            for d in seen:
                if d['mac'] in self.st.s['devices']:
                    self.st.s['devices'][d['mac']]['ip'] = d['ip']
        self.st.audit('기기 찾기', f'{len(seen)}대 응답')

    def _find(self, id_, approved):
        pool = self.st.s['devices'] if approved else {d['mac']: d for d in self.seen}
        for mac in pool:
            if secrets.compare_digest(self.st.alias(mac).encode(), str(id_).encode()):
                return mac, pool[mac]
        raise Err(404, '기기를 찾을 수 없습니다. 다시 찾기를 눌러 주세요.')

    def approve(self, b):
        with self.lock:
            mac, d = self._find(b.get('id'), False)
            name = str(b.get('name', '')).strip()
            if b.get('consent') is not True:
                raise Err(400, '내가 소유하거나 관리 허락을 받은 기기인지 확인해 주세요.')
            if not 1 <= len(name) <= 40 or not name.isprintable():
                raise Err(400, '이름은 1~40자로 적어 주세요.')
            if b.get('role') not in ROLES:
                raise Err(400, '역할을 골라 주세요.')
            if any(o['name'] == name for m, o in self.st.s['devices'].items() if m != mac):
                raise Err(400, '같은 이름의 기기가 이미 있습니다.')
            old = self.st.s['devices'].get(mac, {})
            self.st.s['devices'][mac] = dict(name=name, role=b['role'], ip=d['ip'], ports=old.get('ports'),
                                             probed=old.get('probed'), salt=old.get('salt') or secrets.token_hex(16))
        self.st.audit('기기 승인', f'{name} ({ROLES[b["role"]]})')

    def remove(self, b):
        with self.lock:
            mac, d = self._find(b.get('id'), True)
            del self.st.s['devices'][mac]
        self.st.audit('승인 취소', d['name'])

    def probe(self, b):
        with self.lock:
            mac, d = self._find(b.get('id'), True)       # 승인한 기기만
            ip, mine = d['ip'], any(o['self'] and o['mac'] == mac for o in self.seen)
        if not mine and self.sc.mac_at(ip) != mac:
            raise Err(409, '지금 이 주소를 쓰는 기기가 승인한 기기와 다르거나 꺼져 있어 점검하지 않았습니다. 다시 찾기를 눌러 주세요.')
        try:
            ports = self.sc.probe(ip)
        except ValueError as e:
            raise Err(400, str(e))
        with self.lock:
            if self.st.s['devices'].get(mac) is not d:
                raise Err(409, '점검하는 동안 기기 승인이 바뀌었습니다.')
            d['ports'], d['probed'] = ports, int(time.time())
        self.st.audit('보안 점검', f'{d["name"]}: 열린 포트 {len(ports)}개')

    def robot_devices(self):
        with self.lock, self.st.lock:
            if self.st.s['locked']:
                raise Err(423, '로봇 연결이 차단되어 있습니다.')
            conf = self.conflicts()
            return dict(devices=[dict(name=d['name'], role=d['role'], ip=d['ip'], key=self.st.link_key(m))
                                 for m, d in self.st.s['devices'].items() if m not in conf])

    def act(self, path, b, s, tok, peer):
        if path == '/api/scan':
            self.scan()
        elif path == '/api/approve':
            self.approve(b)
        elif path == '/api/remove':
            self.remove(b)
        elif path == '/api/probe':
            self.probe(b)
        elif path == '/api/reveal':
            if b.get('on') is True:
                self.verify(b.get('password'), peer)
                s['reveal'] = self.clock() + REVEAL
                self.st.audit('주소 표시', f'{REVEAL}초 동안')
            else:
                s['reveal'] = 0
        elif path == '/api/lock':
            on = b.get('on') is not False
            if not on:
                self.verify(b.get('password'), peer)     # 차단은 바로, 해제는 비밀번호로
            self.st.s['locked'] = on
            self.st.audit('로봇 연결 차단' if on else '로봇 연결 차단 해제')
        elif path == '/api/token':
            self.verify(b.get('password'), peer)
            t = self.st.new_token()
            self.st.audit('프로그램 토큰 발급', '이전 토큰은 무효')
            return dict(token=t)
        elif path == '/api/key':
            self.verify(b.get('password'), peer)
            with self.lock:
                mac, d = self._find(b.get('id'), True)
                key = self.st.link_key(mac)
            self.st.audit('기기 키 표시', d['name'])
            return dict(key=key)
        else:
            raise Err(404, '없는 주소입니다.')
        return self.state(s, peer)


class Handler(http.server.BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'
    timeout = 20
    app = None
    hosts = ()
    ca = None
    allow_peer = staticmethod(lambda ip: ip == '127.0.0.1' or netscan.is_private(ip))

    def version_string(self):
        return 'rg'

    def log_message(self, *a):      # 접속 주소를 화면에도 파일에도 남기지 않는다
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
            if k == COOKIE:
                return v
        return ''

    def handle_req(self, post):
        try:
            peer = self.client_address[0]
            if not self.allow_peer(peer):
                raise Err(403, '같은 사설 네트워크에서만 접속할 수 있습니다.')
            raw = b''
            if post:       # 거부하더라도 본문은 먼저 읽는다. 안 읽고 닫으면 브라우저가 오류 메시지를 못 받는다
                n = self.headers.get('Content-Length', '')
                if not n.isdecimal() or int(n) > 4096:
                    raise Err(400, '잘못된 요청입니다.')
                raw = self.rfile.read(int(n))
            host = self.headers.get('Host', '')
            if host not in self.hosts:            # DNS 리바인딩 차단
                raise Err(421, '서버에 표시된 주소로 접속하세요.')
            body = {}
            if post:
                if self.headers.get('Origin') != 'https://' + host or self.headers.get('X-RG') != '1':
                    raise Err(403, '다른 사이트에서 온 요청입니다.')     # CSRF 차단
                try:
                    body = json.loads(raw or b'{}')
                except ValueError:
                    body = None
                if not isinstance(body, dict):
                    raise Err(400, '잘못된 요청입니다.')
            self.route(post, self.path.split('?')[0], body, peer)
        except Err as e:
            self.close_connection = True
            self.reply(e.code, dict(error=e.msg))

    def route(self, post, path, body, peer):
        app, tok = self.app, self.cookie()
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
                    raise Err(401, '프로그램 토큰이 맞지 않습니다.')
                return self.reply(200, app.robot_devices())
            if path == '/api/state':
                s = app.session(tok)
                return self.reply(200, app.state(s, peer))      # 화면 갱신은 자동 잠금 시간을 늘리지 않는다
            raise Err(404, '없는 주소입니다.')
        if path == '/api/login':
            t = app.login(body.get('password'), peer)
            return self.reply(200, app.state(app.session(t), peer), extra=[
                ('Set-Cookie', f'{COOKIE}={t}; Path=/; Secure; HttpOnly; SameSite=Strict')])
        s = app.session(tok)
        if path == '/api/logout':
            app.logout(tok)
            return self.reply(200, {}, extra=[('Set-Cookie', f'{COOKIE}=; Path=/; Secure; HttpOnly; SameSite=Strict; Max-Age=0')])
        s['last'] = app.clock()
        if path == '/api/touch':
            return self.reply(200, {})
        self.reply(200, app.act(path, body, s, tok, peer))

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
        # TLS 악수를 연결별 스레드에서 한다: 느린 접속 하나가 서버 전체를 멈추지 못하게
        request.settimeout(10)
        with self.ctx.wrap_socket(request, server_side=True) as tls:
            self.RequestHandlerClass(tls, client_address, self)

    def handle_error(self, request, client_address):
        e = sys.exc_info()[1]
        if not isinstance(e, OSError):      # 끊긴 연결은 무시하고, 버그만 (주소 없이) 알린다
            print('내부 오류:', type(e).__name__, e, file=sys.stderr)


def build(app, path, bind, port, cert_ip):
    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    ctx.minimum_version = ssl.TLSVersion.TLSv1_2
    ctx.load_cert_chain(os.path.join(path, 'srv.crt'), os.path.join(path, 'srv.key'))
    h = type('H', (Handler,), dict(app=app, ca=os.path.join(path, 'ca.crt')))
    srv = Server((bind, port), h, ctx)
    dns, ips = certs.names(cert_ip)
    h.hosts = {f'{n}:{srv.server_address[1]}' for n in dns + ips + [bind]}
    return srv


def main():
    ap = argparse.ArgumentParser(description='로봇 가드 서버')
    ap.add_argument('--port', type=int, default=8443)
    ap.add_argument('--subnet', help='찾을 네트워크 (기본: 내 주소의 /24)')
    ap.add_argument('--data', default=os.path.join(os.path.expanduser('~'), '.robot_guard'))
    ap.add_argument('--set-password', action='store_true', help='비밀번호를 새로 정한다')
    ap.add_argument('--renew-cert', action='store_true', help='인증서를 새로 만든다 (iPad 에 다시 설치해야 함)')
    ap.add_argument('--demo', action='store_true', help='가짜 네트워크로 화면만 본다 (이 컴퓨터에서만 접속)')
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
            sys.exit('사설 네트워크(Wi-Fi 공유기 등)에 연결되어 있지 않아 시작하지 않습니다.')
    st = Store(a.data)
    if a.demo:
        st.set_password('demo-password')
    elif a.set_password or not st.s['pw']:
        pw = getpass.getpass('새 비밀번호 (12자 이상): ')
        if pw != getpass.getpass('한 번 더: '):
            sys.exit('두 비밀번호가 다릅니다.')
        try:
            st.set_password(pw)
        except ValueError as e:
            sys.exit(str(e))
        st.audit('비밀번호 설정')
    try:
        new, cert_ip = certs.ensure(a.data, bind, a.renew_cert)
    except RuntimeError as e:
        sys.exit(str(e))
    srv = build(App(st, scanner, a.demo), a.data, bind, a.port, cert_ip)
    dns = certs.names(bind)[0][0]
    if a.demo:
        print(f'미리 보기: https://localhost:{a.port}   비밀번호: demo-password')
    else:
        print(f'iPad 에서 열 주소:  https://{dns}:{a.port}   (안 되면 https://{cert_ip}:{a.port})')
        if new:
            print('새 인증서를 만들었습니다. iPad 에 설치하세요:', os.path.join(a.data, 'ca.crt'))
        if cert_ip != bind:
            print(f'내 주소가 {cert_ip} 에서 {bind} 로 바뀌었습니다. .local 주소를 쓰거나 --renew-cert 로 다시 만드세요.')
        print('인증서 지문(SHA-256):', certs.fingerprint(a.data))
    print('끝내려면 Ctrl+C')
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
