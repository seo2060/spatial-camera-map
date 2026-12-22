"""비밀번호, 승인 기기, 변조 감지 기록. 저장 위치는 저장소 밖(~/.robot_guard)이다.

승인하지 않은 기기(가족이나 이웃의 기기일 수 있음)는 파일에 절대 쓰지 않는다.
"""
import hashlib
import hmac
import json
import os
import secrets
import threading
import time

MIN_PW = 12
KEEP_AUDIT = 100


def _scrypt(pw, salt):
    return hashlib.scrypt(pw.encode(), salt=salt, n=2 ** 15, r=8, p=1, maxmem=2 ** 26, dklen=32)


class Store:
    def __init__(self, path):
        self.dir = path
        self.lock = threading.RLock()
        self._pw_lock = threading.Lock()       # scrypt 는 메모리를 많이 쓰므로 한 번에 하나만
        os.makedirs(path, mode=0o700, exist_ok=True)
        os.chmod(path, 0o700)
        self.file = os.path.join(path, 'state.json')
        self.audit_file = os.path.join(path, 'audit.jsonl')
        if os.path.exists(self.file):
            with open(self.file, encoding='utf-8') as f:
                self.s = json.load(f)
        else:
            self.s = dict(pw=None, key=secrets.token_hex(32), devices={}, token=None, locked=False,
                          audit=dict(n=0, head='0' * 64))
            self.save()

    def save(self):
        with self.lock:
            tmp = self.file + '.tmp'
            with open(os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600), 'w', encoding='utf-8') as f:
                json.dump(self.s, f, ensure_ascii=False)
                f.flush()
                os.fsync(f.fileno())
            os.replace(tmp, self.file)

    # ---------- 비밀번호 ----------
    def set_password(self, pw):
        if len(pw) < MIN_PW:
            raise ValueError(f'비밀번호는 {MIN_PW}자 이상이어야 합니다.')
        salt = secrets.token_bytes(16)
        self.s['pw'] = dict(salt=salt.hex(), hash=_scrypt(pw, salt).hex())
        self.save()

    def check_password(self, pw):
        p = self.s['pw']
        if not p or not isinstance(pw, str) or len(pw) > 256:
            return False
        with self._pw_lock:
            return hmac.compare_digest(_scrypt(pw, bytes.fromhex(p['salt'])), bytes.fromhex(p['hash']))

    # ---------- 파생 값 ----------
    def _mac(self, *parts):
        return hmac.new(bytes.fromhex(self.s['key']), '|'.join(parts).encode(), hashlib.sha256).hexdigest()

    def alias(self, mac):
        """MAC 대신 쓰는 가명. 비밀 키가 없으면 MAC 으로 되돌릴 수 없다."""
        return self._mac('alias', mac)[:8].upper()

    def link_key(self, mac):
        """로봇 명령 서명용 기기별 키."""
        return self._mac('link', mac, self.s['devices'][mac]['salt'])

    # ---------- 로봇 프로그램용 토큰 ----------
    def new_token(self):
        t = secrets.token_urlsafe(32)
        self.s['token'] = hashlib.sha256(t.encode()).hexdigest()
        self.save()
        return t

    def check_token(self, t):
        return bool(self.s['token']) and hmac.compare_digest(hashlib.sha256(t.encode()).hexdigest(), self.s['token'])

    # ---------- 기록: 앞 기록의 해시를 이어 붙여, 지우거나 고치면 드러난다 ----------
    def audit(self, event, detail=''):
        with self.lock:
            a = self.s['audit']
            e = dict(n=a['n'] + 1, t=int(time.time()), event=event, detail=detail, prev=a['head'])
            e['hash'] = self._mac('audit', json.dumps(e, sort_keys=True, ensure_ascii=False))
            with open(os.open(self.audit_file, os.O_WRONLY | os.O_CREAT | os.O_APPEND, 0o600), 'a', encoding='utf-8') as f:
                f.write(json.dumps(e, ensure_ascii=False) + '\n')
            self.s['audit'] = dict(n=e['n'], head=e['hash'])
            self.save()

    def read_audit(self):
        """(최근 기록, 사슬이 온전한가)."""
        with self.lock:
            rows, prev, ok = [], '0' * 64, True
            try:
                with open(self.audit_file, encoding='utf-8') as f:
                    for i, line in enumerate(f, 1):
                        e = json.loads(line)
                        h = e.pop('hash')
                        good = e['n'] == i and e['prev'] == prev and hmac.compare_digest(
                            h, self._mac('audit', json.dumps(e, sort_keys=True, ensure_ascii=False)))
                        ok &= good
                        prev = h
                        rows.append(dict(n=e['n'], t=e['t'], event=e['event'], detail=e['detail'], ok=good))
            except FileNotFoundError:
                pass
            except (ValueError, KeyError, TypeError):
                ok = False
            ok &= len(rows) == self.s['audit']['n'] and prev == self.s['audit']['head']
            return rows[-KEEP_AUDIT:][::-1], ok
