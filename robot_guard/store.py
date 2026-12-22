"""Passwords, approved devices and the tamper-evident log. Stored outside the repository (~/.robot_guard).

Devices you have not approved (they may belong to family or neighbours) are never written to disk.
"""
import base64
import hashlib
import hmac
import certs
import json
import os
import secrets
import shutil
import subprocess
import tempfile
import threading
import time

MIN_PW = 12
KEEP_AUDIT = 100
P256_HEAD = bytes.fromhex('3059301306072a8648ce3d020106082a8648ce3d030107034200' '04')


def _scrypt(pw, salt):
    return hashlib.scrypt(pw.encode(), salt=salt, n=2 ** 15, r=8, p=1, maxmem=2 ** 26, dklen=32)


class Store:
    def __init__(self, path):
        self.dir = path
        self.lock = threading.RLock()
        self._pw_lock = threading.Lock()       # scrypt uses a lot of memory, so run one at a time
        os.makedirs(path, mode=0o700, exist_ok=True)
        os.chmod(path, 0o700)
        self.file = os.path.join(path, 'state.json')
        self.audit_file = os.path.join(path, 'audit.jsonl')
        if os.path.exists(self.file):
            with open(self.file, encoding='utf-8') as f:
                self.s = json.load(f)
            self.s.setdefault('pads', {})
        else:
            self.s = dict(pw=None, key=secrets.token_hex(32), devices={}, pads={}, token=None, locked=False,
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

    # ---------- Password ----------
    def set_password(self, pw):
        if len(pw) < MIN_PW:
            raise ValueError(f'The password must be at least {MIN_PW} characters.')
        salt = secrets.token_bytes(16)
        self.s['pw'] = dict(salt=salt.hex(), hash=_scrypt(pw, salt).hex())
        self.s['pads'] = {}        # a new password also signs out every paired iPad
        self.save()

    def check_password(self, pw):
        p = self.s['pw']
        if not p or not isinstance(pw, str) or len(pw) > 256:
            return False
        with self._pw_lock:
            return hmac.compare_digest(_scrypt(pw, bytes.fromhex(p['salt'])), bytes.fromhex(p['hash']))

    # ---------- Paired iPads: the private key never leaves the iPad's Secure Enclave ----------
    def pair(self, pub, name):
        der = base64.b64decode(pub, validate=True)
        # SubjectPublicKeyInfo of an uncompressed P-256 point: fixed 26-byte header + 65 bytes
        if len(der) != 91 or der[:27] != P256_HEAD:
            raise ValueError('not a P-256 public key')
        id_ = hashlib.sha256(der).hexdigest()[:16]
        self.s['pads'][id_] = dict(name=name, pub=pub, t=int(time.time()))
        self.save()
        return id_

    def check_signature(self, id_, msg, sig):
        p = self.s['pads'].get(id_) if isinstance(id_, str) else None
        if not p or not isinstance(sig, str) or len(sig) > 200:
            return False
        try:
            raw = base64.b64decode(sig, validate=True)
        except ValueError:
            return False
        with tempfile.TemporaryDirectory() as d:
            for n, b in (('pub', base64.b64decode(p['pub'])), ('sig', raw), ('msg', msg.encode())):
                with open(os.path.join(d, n), 'wb') as f:
                    f.write(b)
            exe = certs.openssl_exe()
            if not exe:
                return False
            r = subprocess.run([exe, 'dgst', '-sha256', '-verify', 'pub', '-keyform', 'DER',
                                '-signature', 'sig', 'msg'], cwd=d, capture_output=True, timeout=10)
        return r.returncode == 0

    # ---------- Derived values ----------
    def _mac(self, *parts):
        return hmac.new(bytes.fromhex(self.s['key']), '|'.join(parts).encode(), hashlib.sha256).hexdigest()

    def alias(self, mac):
        """Alias shown instead of the MAC. It cannot be reversed without the secret key."""
        return self._mac('alias', mac)[:8].upper()

    def link_key(self, mac):
        """Per-device key that signs robot commands."""
        return self._mac('link', mac, self.s['devices'][mac]['salt'])

    # ---------- Token for robot programs ----------
    def new_token(self):
        t = secrets.token_urlsafe(32)
        self.s['token'] = hashlib.sha256(t.encode()).hexdigest()
        self.save()
        return t

    def check_token(self, t):
        return bool(self.s['token']) and hmac.compare_digest(hashlib.sha256(t.encode()).hexdigest(), self.s['token'])

    # ---------- Log: each entry includes the previous entry's hash, so edits and deletions show ----------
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
        """(recent entries, whether the chain is intact)."""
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
