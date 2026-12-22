"""Connection for robot programs: finds approved devices only and exchanges signed commands only.

Control computer:  guard = Guard('https://NAME.local:8443', token, 'ca.crt');  arm = guard.device('My robot arm')
              with Link(arm['ip'], arm['key'], guard=guard) as link: link.send([q1..q6])
Robot (Raspberry Pi etc.):  Receiver(key, on_move, on_stop, limits=...).serve()

Blocks: commands from anyone without the key, altered commands, replayed commands, fake robots.
Does not block: eavesdropping. Joint angles are not encrypted.
This is not an emergency stop. A real robot must have a physical button that cuts its power.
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
    """Reads approved devices from the Robot Guard server. Fails safe if blocked or unreachable."""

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
            raise LinkError(f'Cannot reach the Robot Guard server: {e}')

    def device(self, name):
        for d in self.devices():
            if d['name'] == name:
                return d
        raise LinkError(f'Not an approved device: {name}')


def _sign(key, *parts):
    return hmac.new(bytes.fromhex(key), '|'.join(parts).encode(), hashlib.sha256).hexdigest()


def _put(s, obj):
    s.sendall(json.dumps(obj).encode() + b'\n')


class _Reader:
    """Puts one time limit on a whole line, so sending a byte at a time cannot dodge the watchdog."""

    def __init__(self, s):
        self.s, self.buf = s, b''

    def get(self, limit):
        end = time.monotonic() + limit
        while b'\n' not in self.buf:
            left = end - time.monotonic()
            if left <= 0:
                raise LinkError('Timed out waiting for a reply.')
            self.s.settimeout(left)
            b = self.s.recv(4096)
            if not b:
                raise LinkError('The connection was closed.')
            self.buf += b
            if len(self.buf) > MAX_LINE:
                raise LinkError('The message is too long.')
        line, self.buf = self.buf.split(b'\n', 1)
        try:
            d = json.loads(line)
        except ValueError:
            d = None
        if not isinstance(d, dict):
            raise LinkError('Invalid message.')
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
                raise LinkError('Cannot verify the robot. The key is different or the robot is fake.')
        except BaseException:
            self.s.close()
            raise
        self.done = threading.Event()
        if guard:
            threading.Thread(target=self._watch, args=(guard, ip, recheck), daemon=True).start()

    def _watch(self, guard, ip, dt):
        """Keep checking while sending: blocking or removing the device closes the connection at once."""
        while not self.done.wait(dt):
            try:
                if not any(d['ip'] == ip and d['key'] == self.key for d in guard.devices()):
                    raise LinkError('The device approval was removed.')
            except LinkError as e:
                self.why = str(e)
                self.close()

    def send(self, q):
        """Send joint targets (rad) and wait for the robot's signed reply."""
        if self.done.is_set():
            raise LinkError(self.why or 'The connection is closed.')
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
            raise LinkError("The robot's reply was forged.")
        if r.get('err'):
            self.close()
            raise LinkError(f'The robot refused the command: {r["err"]}')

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
    """Reference robot side. Put servo code in on_move(q) and stop code in on_stop().

    limits: (min, max) rad per joint.  v_max: top speed in rad/s.  q0: actual joint angles at start.
    Stops if commands pause for `watchdog` seconds or any command is invalid. Accepts one controller at a time.
    """

    def __init__(self, key, on_move, on_stop, limits, q0, v_max=2.0, watchdog=0.3, bind='0.0.0.0', port=PORT):
        self.key, self.on_move, self.on_stop = key, on_move, on_stop
        self.limits, self.q, self.v_max, self.watchdog = limits, list(q0), v_max, watchdog
        self.srv = socket.create_server((bind, port))
        self.port = self.srv.getsockname()[1]

    def _bad(self, q, dt):
        if not isinstance(q, list) or len(q) != len(self.limits):
            return 'wrong number of joints'
        if not all(type(x) in (int, float) and math.isfinite(x) for x in q):
            return 'not a number'
        if any(not lo <= x <= hi for x, (lo, hi) in zip(q, self.limits)):
            return 'outside the joint limits'
        if any(abs(a - b) > self.v_max * dt + 1e-6 for a, b in zip(q, self.q)):
            return 'too fast'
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
                    return                      # wrong signature or order: hang up without replying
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
