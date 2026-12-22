"""로봇 프로그램 쪽 연결: 승인된 기기만 찾고, 서명된 명령만 주고받는다.

제어 컴퓨터:   guard = Guard('https://이름.local:8443', token, 'ca.crt');  arm = guard.device('내 로봇팔')
              with Link(arm['ip'], arm['key'], guard=guard) as link: link.send([q1..q6])
로봇(라즈베리파이 등):   Receiver(key, on_move, on_stop, limits=...).serve()

막는 것: 키가 없는 사람의 명령, 명령 고치기, 녹음한 명령 다시 보내기, 가짜 로봇.
막지 않는 것: 엿보기. 관절각은 암호화하지 않는다.
이것은 비상 정지 장치가 아니다. 실제 로봇에는 전원을 끊는 물리 비상 정지 버튼이 반드시 있어야 한다.
"""
import hashlib
import hmac
import json
import math
import secrets
import socket
import ssl
import threading
import time
import urllib.error
import urllib.request

PORT = 8771
MAX_LINE = 2048


class LinkError(Exception):
    pass


class Guard:
    """로봇 가드 서버에서 승인 기기 목록을 읽는다. 차단 상태이거나 서버에 닿지 않으면 실패한다(안전한 쪽)."""

    def __init__(self, url, token, ca):
        self.url, self.token = url.rstrip('/'), token
        self.op = urllib.request.build_opener(
            urllib.request.ProxyHandler({}), urllib.request.HTTPSHandler(context=ssl.create_default_context(cafile=ca)))

    def devices(self):
        r = urllib.request.Request(self.url + '/api/robot/devices', headers={'Authorization': 'Bearer ' + self.token})
        try:
            with self.op.open(r, timeout=2) as f:
                return json.load(f)['devices']
        except urllib.error.HTTPError as e:
            raise LinkError(json.load(e).get('error', str(e)))
        except OSError as e:
            raise LinkError(f'로봇 가드 서버에 연결할 수 없습니다: {e}')

    def device(self, name):
        for d in self.devices():
            if d['name'] == name:
                return d
        raise LinkError(f'승인된 기기가 아닙니다: {name}')


def _sign(key, *parts):
    return hmac.new(bytes.fromhex(key), '|'.join(parts).encode(), hashlib.sha256).hexdigest()


def _put(s, obj):
    s.sendall(json.dumps(obj).encode() + b'\n')


class _Reader:
    """한 줄 전체에 시간 제한을 건다: 한 바이트씩 흘려보내 감시 시간을 피하는 것을 막는다."""

    def __init__(self, s):
        self.s, self.buf = s, b''

    def get(self, limit):
        end = time.monotonic() + limit
        while b'\n' not in self.buf:
            left = end - time.monotonic()
            if left <= 0:
                raise LinkError('응답 시간이 지났습니다.')
            self.s.settimeout(left)
            b = self.s.recv(4096)
            if not b:
                raise LinkError('연결이 끊겼습니다.')
            self.buf += b
            if len(self.buf) > MAX_LINE:
                raise LinkError('메시지가 너무 깁니다.')
        line, self.buf = self.buf.split(b'\n', 1)
        try:
            d = json.loads(line)
        except ValueError:
            d = None
        if not isinstance(d, dict):
            raise LinkError('잘못된 메시지입니다.')
        return d


def _same(a, b):
    return isinstance(a, str) and hmac.compare_digest(a.encode(), b.encode())


class Link:
    def __init__(self, ip, key, port=PORT, guard=None, recheck=0.5):
        self.key, self.seq, self.why = key, 0, ''
        self.s = socket.create_connection((ip, port), timeout=2)
        try:
            self.s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.f = _Reader(self.s)
            cn = secrets.token_hex(16)
            _put(self.s, dict(cn=cn))
            h = self.f.get(2)
            self.sid = f'{cn}|{h.get("dn")}'
            if not _same(h.get('sig'), _sign(key, 'hello', self.sid)):
                raise LinkError('로봇의 신원을 확인할 수 없습니다. 키가 다르거나 가짜 로봇입니다.')
        except BaseException:
            self.s.close()
            raise
        self.done = threading.Event()
        if guard:
            threading.Thread(target=self._watch, args=(guard, ip, recheck), daemon=True).start()

    def _watch(self, guard, ip, dt):
        """보내는 동안 계속 확인: 차단하거나 승인을 취소하면 곧바로 연결을 끊는다."""
        while not self.done.wait(dt):
            try:
                if not any(d['ip'] == ip and d['key'] == self.key for d in guard.devices()):
                    raise LinkError('기기 승인이 취소되었습니다.')
            except LinkError as e:
                self.why = str(e)
                self.close()

    def send(self, q):
        """관절 목표(rad)를 보내고 로봇의 서명된 답을 기다린다."""
        if self.done.is_set():
            raise LinkError(self.why or '연결이 닫혔습니다.')
        self.seq += 1
        p = json.dumps([float(x) for x in q])
        try:
            _put(self.s, dict(seq=self.seq, q=p, sig=_sign(self.key, 'move', self.sid, str(self.seq), p)))
            r = self.f.get(2)
        except (OSError, ValueError, LinkError) as e:
            self.close()
            raise LinkError(self.why or str(e))
        if not _same(r.get('sig'), _sign(self.key, 'ack', self.sid, str(self.seq), str(r.get('err')))):
            self.close()
            raise LinkError('로봇의 답이 위조되었습니다.')
        if r.get('err'):
            self.close()
            raise LinkError(f'로봇이 명령을 거부했습니다: {r["err"]}')

    def close(self):
        self.done.set()
        try:
            self.s.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        self.s.close()

    def __enter__(self):
        return self

    def __exit__(self, *a):
        self.close()


class Receiver:
    """로봇 쪽 참조 구현. on_move(q) 에 서보 구동 코드를, on_stop() 에 정지 코드를 넣는다.

    limits: 관절별 (최소, 최대) rad.  v_max: 최대 속도 rad/s.  q0: 시작할 때의 실제 관절각.
    명령이 watchdog 초 동안 끊기거나, 하나라도 잘못되면 멈춘다. 한 번에 제어자 한 명만 받는다.
    """

    def __init__(self, key, on_move, on_stop, limits, q0, v_max=2.0, watchdog=0.3, bind='0.0.0.0', port=PORT):
        self.key, self.on_move, self.on_stop = key, on_move, on_stop
        self.limits, self.q, self.v_max, self.watchdog = limits, list(q0), v_max, watchdog
        self.srv = socket.create_server((bind, port))
        self.port = self.srv.getsockname()[1]

    def _bad(self, q, dt):
        if not isinstance(q, list) or len(q) != len(self.limits):
            return '관절 수가 다름'
        if not all(type(x) in (int, float) and math.isfinite(x) for x in q):
            return '숫자가 아님'
        if any(not lo <= x <= hi for x, (lo, hi) in zip(q, self.limits)):
            return '관절 범위를 벗어남'
        if any(abs(a - b) > self.v_max * dt + 1e-6 for a, b in zip(q, self.q)):
            return '너무 빠름'
        return ''

    def handle(self, c):
        moving = False
        try:
            f = _Reader(c)
            sid = f'{f.get(2).get("cn")}|{secrets.token_hex(16)}'
            _put(c, dict(dn=sid.rsplit('|', 1)[1], sig=_sign(self.key, 'hello', sid)))
            seq, last = 0, time.monotonic()
            while True:
                m = f.get(self.watchdog)
                p = m.get('q')
                if m.get('seq') != seq + 1 or not isinstance(p, str) or \
                        not _same(m.get('sig'), _sign(self.key, 'move', sid, str(seq + 1), p)):
                    return                      # 서명이 틀리거나 순서가 다르면 답 없이 끊는다
                seq += 1
                now = time.monotonic()
                q = json.loads(p)
                err = self._bad(q, min(now - last, self.watchdog))
                last = now
                if not err:
                    moving = True
                    self.on_move(q)
                    self.q = q
                _put(c, dict(err=err, sig=_sign(self.key, 'ack', sid, str(seq), err)))
                if err:
                    return
        except (OSError, LinkError, ValueError):
            pass
        finally:
            c.close()
            if moving:
                self.on_stop()

    def serve(self):
        while True:
            try:
                c, _ = self.srv.accept()
            except OSError:
                return
            self.handle(c)

    def close(self):
        self.srv.close()
