"""구성 요소 검사:  python3 tests.py   (실제 네트워크는 건드리지 않고 이 컴퓨터 안에서만 돈다)"""
import http.client
import json
import os
import ssl
import subprocess
import sys
import tempfile
import threading
import time

import certs
import netscan
import server
from link import Guard, Link, LinkError, Receiver, _put, _Reader, _sign
from store import Store
import socket

ok_all = True


def check(name, cond, detail=''):
    global ok_all
    ok_all &= bool(cond)
    print(('통과 ' if cond else '실패 ') + name + (f'  ({detail})' if detail else ''))


def raises(fn, exc=Exception, text=''):
    try:
        fn()
    except exc as e:
        return text in str(e)
    return False


# ---------- 1. 네트워크 찾기 ----------
LINUX = '''IP address       HW type     Flags       HW address            Mask     Device
192.168.0.1      0x1         0x2         58:86:94:10:20:30     *        wlan0'''
MAC = '? (192.168.0.7) at 0:1c:42:0:0:8 on en0 ifscope [ethernet]\n? (192.168.0.9) at (incomplete) on en0\n? (224.0.0.251) at 1:0:5e:0:0:fb on en0'
WIN = '  192.168.0.255         ff-ff-ff-ff-ff-ff     static\r\n  192.168.0.21          2c-cf-67-0a-0b-0c     dynamic'
check('ARP 표 읽기: Linux, macOS, Windows',
      netscan.parse_arp(LINUX) == {'192.168.0.1': '58:86:94:10:20:30'} and netscan.parse_arp(MAC) == {'192.168.0.7': '00:1c:42:00:00:08'}
      and netscan.parse_arp(WIN) == {'192.168.0.21': '2c:cf:67:0a:0b:0c'})
check('제조사: 라즈베리파이, 비공개 MAC', netscan.vendor('2c:cf:67:0a:0b:0c') == 'Raspberry Pi' and '비공개' in netscan.vendor('da:12:34:56:78:9a'))
check('공인 주소와 넓은 범위는 찾기 거부', raises(lambda: netscan.check_subnet('8.8.8.0/24'), ValueError) and
      raises(lambda: netscan.check_subnet('10.0.0.0/16'), ValueError) and raises(lambda: netscan.Scanner().probe('8.8.8.8'), ValueError))
q = netscan._qname('5.0.168.192.in-addr.arpa')
ans = b'\0\0\x84\0\0\0\0\1\0\0\0\0' + q + b'\0\x0c\0\1\0\0\0\x0a\0\x0b\x03arm\x05local\0'
loop = b'\0\0\x84\0\0\0\0\1\0\0\0\0\xc0\x0c'
check('mDNS 이름 읽기, 순환·잘린 응답에도 멈추지 않음', netscan.parse_ptr(ans) == [('5.0.168.192.in-addr.arpa', 'arm.local')]
      and netscan.parse_ptr(loop) == [] and netscan.parse_ptr(ans[:30]) == [] and netscan.parse_ptr(b'') == [])

# ---------- 서버 띄우기 ----------
tmp = tempfile.TemporaryDirectory()
D = tmp.name
PW = 'correct horse 배터리'
now = [1000.0]


class Fake(netscan.DemoScanner):
    swap = False
    probed = []

    def discover(self):
        out = super().discover()
        if self.swap:       # 로봇팔 주소를 다른 기기가 차지함
            next(d for d in out if d['ip'] == '192.168.0.21')['mac'] = '02:66:66:66:66:66'
        return out

    def mac_at(self, ip):
        return '02:66:66:66:66:66' if self.swap and ip == '192.168.0.21' else super().mac_at(ip)

    def probe(self, ip):
        self.probed.append(ip)
        return super().probe(ip)


st = Store(D)
check('짧은 비밀번호 거부', raises(lambda: st.set_password('short'), ValueError))
st.set_password(PW)
certs.ensure(D, '127.0.0.1')
sc = Fake()
app = server.App(st, sc, clock=lambda: now[0])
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


# ---------- 2. TLS 와 접속 제한 ----------
check('TLS: 인증서 검증을 켠 채로 접속', req('/')[0] == 200)
check('CA 개인 키가 남아 있지 않음', 'ca.key' not in ' '.join(f for _, _, fs in os.walk(D) for f in fs))
if os.name == 'posix':
    check('비밀 파일은 소유자만 읽음', all(os.stat(os.path.join(D, f)).st_mode & 0o077 == 0 for f in ('state.json', 'srv.key', 'audit.jsonl') if os.path.exists(os.path.join(D, f))))
check('로그인 없이는 거부', req('/api/state')[0] == 401 and req('/api/scan', {})[0] == 401 and req('/api/robot/devices')[0] == 401)
check('다른 사이트의 요청 거부 (CSRF)', req('/api/login', {'password': PW}, Origin='https://evil.example')[0] == 403)
check('다른 도메인 이름으로 접속 거부 (DNS 리바인딩)', req('/', Host='evil.example')[0] == 421)
check('경로 벗어나기 거부', req('/../store.py')[0] == 404 and req('/%2e%2e/store.py')[0] == 404)
check('공인 주소에서 접속 거부', not server.Handler.allow_peer('8.8.8.8') and server.Handler.allow_peer('192.168.0.5'))
check('외부 연결을 막는 CSP', "default-src 'none'" in req('/')[2].getheader('Content-Security-Policy'))
s0 = socket.create_connection(('127.0.0.1', PORT))      # TLS 악수를 하지 않는 연결
t0 = time.time()
check('멈춘 연결이 서버를 막지 않음', req('/')[0] == 200 and time.time() - t0 < 2)
s0.close()

# ---------- 3. 비밀번호 ----------
codes = [req('/api/login', {'password': f'wrong{i}'})[0] for i in range(6)]
check('5번 틀리면 맞는 비밀번호도 잠시 거부', codes == [401] * 5 + [429] and req('/api/login', {'password': PW})[0] == 429)
now[0] += 31
code, S, r = req('/api/login', {'password': PW})
ck = r.getheader('Set-Cookie')
check('기다린 뒤 로그인, 쿠키 보호', code == 200 and all(x in ck for x in ('Secure', 'HttpOnly', 'SameSite=Strict')))
check('비밀번호가 파일에 그대로 없음', PW not in open(os.path.join(D, 'state.json'), encoding='utf-8').read())

# ---------- 4. 프라이버시와 승인 ----------
code, S, _ = req('/api/scan', {})
raw = json.dumps(S, ensure_ascii=False)
check('로그인 직후 주소·이름이 서버에서부터 가려짐', code == 200 and len(S['devices']) == 7 and '192.168.0.21' not in raw
      and '2c:cf:67' not in raw and 'robot-arm' not in raw)
arm = next(d for d in S['devices'] if d['vendor'] == 'Raspberry Pi' and not d['self'])
A = dict(id=arm['id'], name='내 로봇팔', role='arm')
check('승인하지 않은 기기는 점검 거부', req('/api/probe', {'id': arm['id']})[0] == 404 and sc.probed == [])
check('소유 확인 없이 승인 거부', req('/api/approve', A)[0] == 400)
code, S, _ = req('/api/approve', {**A, 'consent': True})
disk = open(os.path.join(D, 'state.json'), encoding='utf-8').read() + open(os.path.join(D, 'audit.jsonl'), encoding='utf-8').read()
check('승인한 기기만 저장, 남의 기기와 접속 주소는 저장 안 함', code == 200 and '2c:cf:67:0a:0b:0c' in disk and '08:ed:ed' not in disk and '127.0.0.1' not in disk)
code, S, _ = req('/api/probe', {'id': arm['id']})
f = next(d for d in S['devices'] if d['id'] == arm['id'])['findings']
check('점검: ROS 1 과 rosbridge 를 위험으로 표시', {x['port'] for x in f if x['risk'] == 'high'} == {9090, 11311})
check('주소 보기는 비밀번호 필요', req('/api/reveal', {'on': True, 'password': 'x'})[0] == 401)
_, S, _ = req('/api/reveal', {'on': True, 'password': PW})
shown = '192.168.0.21' in json.dumps(S)
now[0] += 61
check('60초 뒤 자동으로 다시 가림', shown and '192.168.0.21' not in json.dumps(req('/api/state')[1]))

# ---------- 5. 로봇 프로그램 ----------
tok = req('/api/token', {'password': PW})[1]['token']
g = Guard(BASE, tok, os.path.join(D, 'ca.crt'))
d = g.device('내 로봇팔')
check('토큰으로 승인 기기 읽기', d['ip'] == '192.168.0.21' and len(d['key']) == 64)
check('키가 화면의 기기 키와 같음', req('/api/key', {'id': arm['id'], 'password': PW})[1]['key'] == d['key'])
check('틀린 토큰, 승인 안 한 기기 거부', raises(lambda: Guard(BASE, 'x', os.path.join(D, 'ca.crt')).devices(), LinkError) and raises(lambda: g.device('모르는 기기'), LinkError))
sc.swap = True
_, S, _ = req('/api/scan', {})
check('주소를 가로챈 기기: 경고하고, 점검과 로봇 연결에서 뺌', any('흉내' in x['conflict'] for x in S['devices'])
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
check('서명된 명령 실행, 명령이 끊기면 정지', len(moves) == 5 and len(stops) == 1 and 0.2 < stops[0] - t0 < 0.45, f'{stops[0] - t0:.2f}초 뒤')
check('키가 다르면 연결 거부', raises(lambda: Link('127.0.0.1', '00' * 32, rx.port), LinkError, '신원'))


def bad(q):
    def go():
        with Link('127.0.0.1', d['key'], rx.port) as l:
            l.send(q)
    return go


n = len(moves)
check('범위 밖, 너무 빠름, NaN, 관절 수 오류 거부', raises(bad([5, 0]), LinkError, '범위') and raises(bad([0.9, 0]), LinkError, '빠름')
      and raises(bad([float('nan'), 0]), LinkError, '숫자') and raises(bad([0]), LinkError, '관절 수') and len(moves) == n)


def raw_send(*frames):
    """손으로 만든 프레임을 보내고 로봇이 답한 개수를 센다. frames: (sid) → 메시지."""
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
old = good('a|이전연결')
check('같은 명령 반복, 이전 연결의 명령, 고친 명령 거부', raw_send(good, good) == 1 and raw_send(lambda s: old) == 0
      and raw_send(lambda s: {**good(s), 'q': '[0.05, 0]'}) == 0)

now[0] += 1
with Link('127.0.0.1', d['key'], rx.port) as l:      # 승인 기기 목록의 주소와 비교하므로 감시용 가짜를 쓴다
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
    check('화면에서 차단하면 움직이던 로봇 연결이 끊김', raises(stream, LinkError, '차단'), f'{time.monotonic() - t0:.2f}초, 차단은 0.4초에 누름')
check('차단 해제는 비밀번호 필요', req('/api/lock', {'on': False})[0] == 401 and req('/api/lock', {'on': False, 'password': PW})[0] == 200)
rx.close()

# ---------- 6. 기록과 자동 잠금 ----------
req('/api/remove', {'id': arm['id']})
req('/api/scan', {})
req('/api/approve', {**A, 'consent': True})
check('승인을 취소했다 다시 하면 키가 바뀜', g.device('내 로봇팔')['key'] != d['key'])
rows, ok = st.read_audit()
af = os.path.join(D, 'audit.jsonl')
orig = open(af, encoding='utf-8').read()
open(af, 'w', encoding='utf-8').write(orig.replace('로그인 차단', '로그인 성공'))
edited = st.read_audit()[1]
open(af, 'w', encoding='utf-8').write(''.join(orig.splitlines(True)[:-1]))
cut = st.read_audit()[1]
open(af, 'w', encoding='utf-8').write(orig)
check('기록을 고치거나 끝을 잘라내면 드러남', ok and not edited and not cut and st.read_audit()[1], f'기록 {len(rows)}개')
now[0] += 601
check('10분 동안 쓰지 않으면 잠기고 찾은 목록이 지워짐', req('/api/state')[0] == 401 and app.seen == [])
req('/api/login', {'password': PW})
old = jar[0]
req('/api/logout', {})
jar[0] = old
check('로그아웃한 쿠키는 다시 쓸 수 없음', req('/api/state')[0] == 401)

srv.shutdown()
srv.server_close()
tmp.cleanup()
sys.exit(0 if ok_all else 1)
