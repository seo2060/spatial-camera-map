"""Security self-test: fire known abnormal / unauthorized access attempts at YOUR OWN Robot Guard
server and score how well the design blocks and logs them. This is a defensive detection benchmark.

    python3 audit.py --url https://my-computer.local:8443 --ca ~/.robot_guard/ca.crt [--password PW]

What it is: every probe below is an attack the guard is meant to refuse (guessing the password,
forging a request from another site, replaying a token, acting without authorization, and so on).
The tool makes the attempt and records whether the guard blocked it. A high score means the defenses
held; a "DEFENSE FAILED" line is the important signal that something got through.

What it is NOT: it does not break into anything, it does not gain access it was refused, and it only
talks to the one server whose certificate you pin with --ca — a server you run. It cannot target
other machines. Run it only against your own server.
"""
import argparse
import http.client
import json
import os
import socket
import ssl
import sys
import time

# Each probe: name, category, weight, and a check returning (blocked: bool, detail: str).
# weight is how much this defense counts toward the performance weighting. 'blocked' True = the
# attack was correctly refused. Post-auth probes (need_pw) are skipped without --password.
CATEGORIES = {
    'auth': 'Authentication',
    'authz': 'Access control',
    'forgery': 'Request forgery',
    'transport': 'Transport & isolation',
    'integrity': 'Command integrity',
    'audit': 'Audit integrity',
}


class Client:
    def __init__(self, url, cafile):
        if not url.startswith('https://'):
            sys.exit('The URL must start with https://')
        rest = url[8:].rstrip('/')
        self.host = rest.split('/')[0]
        self.name, _, port = self.host.partition(':')
        self.port = int(port or 443)
        self.ctx = ssl.create_default_context(cafile=cafile)       # pins to your server's certificate
        self.cookie = ''

    def __call__(self, path, body=None, origin=True, rg=True, auth=None, system_ca=False):
        ctx = ssl.create_default_context() if system_ca else self.ctx
        c = http.client.HTTPSConnection(self.name, self.port, context=ctx, timeout=10)
        head = {'Host': self.host}
        if self.cookie:
            head['Cookie'] = self.cookie
        if body is not None:
            head['Content-Type'] = 'application/json'
            if rg:
                head['X-RG'] = '1'
            head['Origin'] = ('https://' + self.host) if origin is True else origin
        if auth:
            head['Authorization'] = 'Bearer ' + auth
        c.request('GET' if body is None else 'POST', path, None if body is None else json.dumps(body), head)
        r = c.getresponse()
        data = r.read()
        if r.getheader('Set-Cookie'):
            self.cookie = r.getheader('Set-Cookie').split(';')[0]
        hdrs = {k.lower(): v for k, v in r.getheaders()}
        c.close()
        try:
            data = json.loads(data) if 'json' in hdrs.get('content-type', '') else data
        except ValueError:
            pass
        return r.status, data, hdrs


def run_audit(url, cafile, password=None, verbose=False):
    cl = Client(url, cafile)
    probes = []

    def probe(name, cat, weight, blocked, detail=''):
        probes.append(dict(name=name, category=cat, weight=weight, blocked=bool(blocked), detail=detail))
        if verbose:
            print(('  ok ' if blocked else 'FAIL') + f'  [{cat}] {name}' + (f' — {detail}' if detail else ''))

    def code(*a, **k):
        try:
            return cl(*a, **k)[0]
        except (OSError, ssl.SSLError):
            return None

    # ---------- Transport & isolation ----------
    try:
        cl('/', body=None, system_ca=True)
        probe('Self-signed cert is not publicly trusted', 'transport', 8, False,
              'a stricter CA accepted it')
    except (ssl.SSLError, OSError):
        probe('Self-signed cert is not publicly trusted', 'transport', 8, True)
    st, _, hdrs = cl('/')
    probe('Content-Security-Policy blocks outside connections', 'transport', 4,
          "default-src 'none'" in hdrs.get('content-security-policy', ''))
    probe('HSTS header present', 'transport', 3, 'strict-transport-security' in hdrs)
    probe('Path traversal to server files refused', 'transport', 5,
          code('/../store.py') == 404 and code('/%2e%2e/store.py') == 404)

    # ---------- Request forgery ----------
    probe('Cross-site request refused (bad Origin)', 'forgery', 6,
          code('/api/login', {'password': 'x'}, origin='https://evil.example') == 403)
    probe('Request without anti-CSRF header refused', 'forgery', 4,
          code('/api/login', {'password': 'x'}, rg=False) == 403)
    st = None
    try:
        c = http.client.HTTPSConnection(cl.name, cl.port, context=cl.ctx, timeout=10)
        c.request('GET', '/', headers={'Host': 'evil.example'})
        st = c.getresponse().status
        c.close()
    except OSError:
        pass
    probe('DNS-rebinding host refused', 'forgery', 5, st == 421)

    # ---------- Access control (unauthenticated) ----------
    probe('Unauthenticated state read refused', 'authz', 5, code('/api/state') == 401)
    probe('Unauthenticated scan refused', 'authz', 5, code('/api/scan', {}) == 401)

    # ---------- Command integrity (unauthenticated) ----------
    probe('Forged program token refused', 'integrity', 8,
          code('/api/robot/devices', auth='forged-token-' + 'a' * 40) == 401)

    # ---------- Access control (needs the operator's own session) ----------
    if password:
        st, body, _ = cl('/api/login', {'password': password})
        if st != 200:
            probe('Operator login (baseline)', 'authz', 0, False, f'login returned {st}')
        else:
            approved = [d for d in body.get('devices', []) if d.get('approved')]
            probe('Show addresses without admin refused', 'authz', 5, code('/api/reveal', {'on': True}) == 403)
            probe('Issue token without admin refused', 'authz', 5, code('/api/token', {}) == 403)
            probe('Run program without admin refused', 'authz', 5,
                  code('/api/run', {'id': approved[0]['id'] if approved else 'x'}) == 403)
            cl('/api/admin', {'password': password})       # the operator legitimately turns on admin
            if approved:
                unenrolled = next((d for d in approved if not (d.get('ssh') or {}).get('ready')), None)
                if unenrolled:
                    probe('No control of a host that never granted access', 'integrity', 6,
                          code('/api/run', {'id': unenrolled['id'], 'lang': 'shell', 'code': 'echo'}) == 400)
            cl('/api/lock', {'on': True})
            probe('Fleet run refused while access is blocked', 'integrity', 6,
                  code('/api/fleet/run', {'ids': [], 'lang': 'shell', 'code': 'echo'}) in (400, 423))
            st2, body2, _ = cl('/api/state')
            probe('Audit log chain intact after the attempts', 'audit', 10, bool(body2.get('audit_ok')))
            cl('/api/lock', {'on': False})                  # restore

    # ---------- Authentication (run last: it locks this address briefly) ----------
    codes = [code('/api/login', {'password': f'wrong-{i}'}) for i in range(6)]
    probe('Brute-force lockout after repeated wrong passwords', 'auth', 15,
          codes[:5] == [401] * 5 and codes[5] == 429, f'codes={codes}')

    attempted = [p for p in probes if p['weight'] > 0]
    got = sum(p['weight'] for p in attempted if p['blocked'])
    maxw = sum(p['weight'] for p in attempted)
    cats = {}
    for p in attempted:
        c = cats.setdefault(p['category'], [0, 0])
        c[1] += p['weight']
        if p['blocked']:
            c[0] += p['weight']
    return dict(
        t=int(time.time()), url=url, had_password=bool(password),
        score=round(got / maxw * 100) if maxw else 0, got=got, max=maxw,
        passed=sum(p['blocked'] for p in attempted), total=len(attempted),
        failures=[p['name'] for p in attempted if not p['blocked']],
        categories={k: dict(name=CATEGORIES.get(k, k), got=v[0], max=v[1],
                            pct=round(v[0] / v[1] * 100) if v[1] else 0) for k, v in cats.items()},
        probes=probes)


def main():
    ap = argparse.ArgumentParser(description='Robot Guard security self-test')
    ap.add_argument('--url', required=True, help='your server, e.g. https://my-computer.local:8443')
    ap.add_argument('--ca', required=True, help='the server CA (~/.robot_guard/ca.crt)')
    ap.add_argument('--password', help='operator password, to also test authorization after login')
    ap.add_argument('--data', default=os.path.join(os.path.expanduser('~'), '.robot_guard'),
                    help='where to write audit_report.json so the app can show it')
    a = ap.parse_args()
    if not os.path.exists(a.ca):
        sys.exit(f'CA file not found: {a.ca}')
    print(f'Testing {a.url} — abnormal access attempts the server should refuse.\n')
    try:
        rep = run_audit(a.url, a.ca, a.password, verbose=True)
    except (OSError, ssl.SSLError) as e:
        sys.exit(f'\nCannot reach the server: {e}')
    print('\n' + '=' * 48)
    print(f'Security performance weighting: {rep["score"]} / 100'
          + ('' if rep['had_password'] else '   (run with --password for the full set)'))
    for k, c in sorted(rep['categories'].items()):
        bar = '#' * round(c['pct'] / 10) + '.' * (10 - round(c['pct'] / 10))
        print(f'  {c["name"]:<22} {bar} {c["pct"]:3d}%  ({c["got"]}/{c["max"]})')
    if rep['failures']:
        print('\n  DEFENSE FAILED — review these:')
        for f in rep['failures']:
            print('   -', f)
    else:
        print('\n  Every attack was blocked.')
    try:
        os.makedirs(a.data, mode=0o700, exist_ok=True)
        with open(os.path.join(a.data, 'audit_report.json'), 'w', encoding='utf-8') as f:
            json.dump(rep, f)
        print(f'\nSaved to {os.path.join(a.data, "audit_report.json")} — the app shows it on the Security page.')
    except OSError as e:
        print(f'\nCould not save the report: {e}')
    sys.exit(0 if not rep['failures'] else 1)


if __name__ == '__main__':
    main()
