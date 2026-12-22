"""Admin access to your own devices over SSH: sign in, run programs, stop them.

Access exists only where the owner installed this server's key on the device. There is no password
guessing and no way around a device's own login. Each device gets its own key, and its host key is
pinned after the owner compares the fingerprint, so an impostor at the same address is refused.
"""
import codecs
import os
import re
import shutil
import subprocess
import threading
import time
from concurrent.futures import ThreadPoolExecutor

USER = re.compile(r'[a-z_][a-z0-9_-]{0,31}')
LANGS = {'python': ('job.py', 'exec python3 -u'), 'shell': ('job.sh', 'exec sh')}
KEEP = 64 * 1024          # characters of output kept per job
MAX_RUN = 30 * 60         # seconds
JOBS = '"$HOME/.robot_guard_jobs"'
FLEET = 16                # most hosts contacted at once

# A read-only one-liner for the status dashboard. Linux (servers, Raspberry Pi); blank fields elsewhere.
STATUS_CMD = (
    'echo "host=$(uname -n)"; echo "kernel=$(uname -sm)"; '
    'echo "up=$(cut -d. -f1 /proc/uptime 2>/dev/null)"; '
    'echo "load=$(cut -d\' \' -f1 /proc/loadavg 2>/dev/null)"; '
    'echo "cpu=$(nproc 2>/dev/null)"; '
    'echo "disk=$(df -P / 2>/dev/null | awk \'NR==2{gsub("%","",$5);print $5}\')"; '
    'echo "mem=$(awk \'/MemTotal/{t=$2}/MemAvailable/{a=$2}END{if(t)printf "%d",(t-a)*100/t}\' /proc/meminfo 2>/dev/null)"'
)


class RemoteError(Exception):
    pass


class Job:
    def __init__(self, lang):
        self.lang, self.out, self.state, self.code = lang, '', 'running', None
        self.start, self.end, self.why = int(time.time()), None, ''
        self.proc = None
        self.lock = threading.Lock()

    def view(self):
        return dict(lang=self.lang, out=self.out, state=self.state, code=self.code, why=self.why,
                    start=self.start, end=self.end)

    def add(self, text):
        self.out = (self.out + text.replace('\r', ''))[-KEEP:]

    def stop(self, why):
        """Closing the SSH connection hangs up the remote terminal, which ends the program (SIGHUP)."""
        with self.lock:
            if self.state != 'running' or self.why:
                return
            self.why = why
            if self.proc:
                self.proc.terminate()


class Remote:
    def __init__(self, path, port=22, resolve=lambda ip: ip):
        self.dir = os.path.join(path, 'ssh')
        self.port, self.resolve = port, resolve
        self.jobs = {}         # device alias -> latest Job, in memory only
        self.lock = threading.Lock()

    def _file(self, alias, ext=''):
        return os.path.join(self.dir, alias + ext)

    def public_key(self, alias):
        if not shutil.which('ssh-keygen'):
            raise RemoteError('Install the OpenSSH client on the server computer first.')
        os.makedirs(self.dir, mode=0o700, exist_ok=True)
        if not os.path.exists(self._file(alias)):
            subprocess.run(['ssh-keygen', '-q', '-t', 'ed25519', '-N', '', '-C', 'robot-guard', '-f', self._file(alias)],
                           check=True, capture_output=True)
        with open(self._file(alias, '.pub')) as f:
            return f.read().strip()

    def host_key(self, ip):
        """(key line, fingerprint) the device presents now. Trusted only after the owner compares it."""
        r = subprocess.run(['ssh-keyscan', '-T', '4', '-t', 'ed25519', '-p', str(self.port), self.resolve(ip)],
                           capture_output=True, text=True, timeout=15)
        for line in r.stdout.splitlines():
            p = line.split()
            if len(p) == 3 and p[1] == 'ssh-ed25519':
                fp = subprocess.run(['ssh-keygen', '-lf', '-'], input=line, capture_output=True, text=True)
                if fp.returncode == 0:
                    return f'{p[1]} {p[2]}', fp.stdout.split()[1]
        raise RemoteError('SSH did not answer. Turn on SSH on the device and try again.')

    def pin(self, alias, key):
        with open(os.open(self._file(alias, '.hosts'), os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600), 'w') as f:
            f.write(f'{alias} {key}\n')

    def forget(self, alias):
        self.stop(alias, 'Remote access was removed.')
        for ext in ('', '.pub', '.hosts'):
            try:
                os.remove(self._file(alias, ext))
            except FileNotFoundError:
                pass

    def _cmd(self, alias, user, ip, *extra):
        o = dict(BatchMode='yes', IdentitiesOnly='yes', StrictHostKeyChecking='yes', HostKeyAlias=alias,
                 HostKeyAlgorithms='ssh-ed25519', UserKnownHostsFile='"' + self._file(alias, '.hosts') + '"',
                 GlobalKnownHostsFile='none', PreferredAuthentications='publickey', ForwardAgent='no',
                 ClearAllForwardings='yes', ConnectTimeout='5', ServerAliveInterval='2', ServerAliveCountMax='3',
                 LogLevel='ERROR')
        return ['ssh', '-F', 'none', '-i', self._file(alias), '-p', str(self.port),
                *(x for k, v in o.items() for x in ('-o', f'{k}={v}')), *extra, f'{user}@{self.resolve(ip)}']

    def _once(self, alias, user, ip, cmd, data=''):
        try:
            r = subprocess.run(self._cmd(alias, user, ip) + [cmd], input=data.encode(), capture_output=True, timeout=20)
        except subprocess.TimeoutExpired:
            raise RemoteError('The device did not answer in time.')
        if r.returncode:
            raise RemoteError(r.stderr.decode('utf-8', 'replace').strip()[-300:] or 'The SSH connection failed.')
        return r.stdout.decode('utf-8', 'replace')

    def test(self, alias, user, ip):
        return self._once(alias, user, ip, 'uname -sm').strip()[:80]

    def _sh(self, alias, user, ip, cmd, data='', timeout=60):
        """Run one command and keep its output and exit code, even on failure (for the fleet view)."""
        try:
            r = subprocess.run(self._cmd(alias, user, ip) + [cmd], input=data.encode(), capture_output=True, timeout=timeout)
        except subprocess.TimeoutExpired as e:
            return 124, ((e.stdout or b'') + (e.stderr or b'')).decode('utf-8', 'replace') + '\n[timed out]'
        return r.returncode, (r.stdout + r.stderr).decode('utf-8', 'replace')

    # ---------- Fleet: the same read or command across many hosts ----------
    def status(self, alias, user, ip):
        rc, out = self._sh(alias, user, ip, STATUS_CMD, timeout=15)
        if rc:
            return dict(error=out.strip().splitlines()[-1][:120] if out.strip() else 'No answer')
        d = dict(line.split('=', 1) for line in out.splitlines() if '=' in line)

        def num(k):
            try:
                return int(d[k])
            except (KeyError, ValueError):
                return None
        return dict(host=d.get('host', '')[:40], kernel=d.get('kernel', '')[:40], up=num('up'),
                    load=d.get('load', '')[:8], cpu=num('cpu'), disk=num('disk'), mem=num('mem'))

    def status_all(self, targets):
        """targets: (alias, user, ip). Returns {alias: status dict}."""
        if not targets:
            return {}
        with ThreadPoolExecutor(min(len(targets), FLEET)) as ex:
            return dict(ex.map(lambda t: (t[0], self.status(*t)), targets))

    def collect(self, targets, lang, code, timeout=60):
        """Run `code` on each host at once and return [{alias, code, out}]. Short commands only."""
        name, start = LANGS[lang]
        cmd = f'umask 077; mkdir -p {JOBS} && cat > {JOBS}/{name} && {start} {JOBS}/{name} 2>&1'

        def one(t):
            alias, user, ip = t
            rc, out = self._sh(alias, user, ip, cmd, code, timeout)
            return dict(alias=alias, code=rc, out=out[-KEEP:])
        if not targets:
            return []
        with ThreadPoolExecutor(min(len(targets), FLEET)) as ex:
            return list(ex.map(one, targets))

    def run(self, alias, user, ip, lang, code):
        with self.lock:
            j = self.jobs.get(alias)
            if j and j.state == 'running':
                raise RemoteError('A program is already running on this device. Stop it first.')
            j = self.jobs[alias] = Job(lang)
        threading.Thread(target=self._run, args=(j, alias, user, ip, code), daemon=True).start()

    def _run(self, j, alias, user, ip, code):
        name, start = LANGS[j.lang]
        timer = threading.Timer(MAX_RUN, j.stop, ['Stopped after 30 minutes.'])
        timer.daemon = True
        timer.start()
        try:
            self._once(alias, user, ip, f'umask 077; mkdir -p {JOBS} && cat > {JOBS}/{name}', code)
            with j.lock:
                if not j.why:
                    # -tt gives the program a terminal, so it ends when the connection does
                    j.proc = subprocess.Popen(self._cmd(alias, user, ip, '-tt') + [f'{start} {JOBS}/{name}'],
                                              stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
            if j.proc:
                dec = codecs.getincrementaldecoder('utf-8')('replace')
                while b := j.proc.stdout.read1(4096):
                    j.add(dec.decode(b))
                j.code = j.proc.wait()
                j.proc.stdin.close()
                j.proc.stdout.close()
                if j.code == 255 and not j.why:
                    j.why = 'The connection to the device was lost.'
        except (RemoteError, OSError) as e:
            j.why = j.why or str(e)
        finally:
            timer.cancel()
            with j.lock:
                j.end, j.state = int(time.time()), 'done'

    def stop(self, alias, why):
        j = self.jobs.get(alias)
        if j:
            j.stop(why)

    def stop_all(self, why):
        for j in list(self.jobs.values()):
            j.stop(why)


class DemoRemote(Remote):
    """Stand-in for the preview. Connects to nothing and runs nothing."""

    def public_key(self, alias):
        return 'ssh-ed25519 AAAA-preview-only robot-guard'

    def host_key(self, ip):
        return 'ssh-ed25519 AAAA', 'SHA256:preview-only-this-is-not-a-real-fingerprint'

    def pin(self, alias, key):
        pass

    def test(self, alias, user, ip):
        return 'Linux aarch64'

    def status(self, alias, user, ip):
        h = int(alias[:4], 16)
        return dict(host=alias.lower(), kernel='Linux aarch64', up=86400 * 3 + h % 9000,
                    load=f'{(h % 90) / 100:.2f}', cpu=4, disk=30 + h % 55, mem=25 + h % 60)

    def collect(self, targets, lang, code, timeout=60):
        time.sleep(0.4)
        return [dict(alias=a, code=0, out='Preview only, nothing runs on a real host.\n') for a, _, _ in targets]

    def _run(self, j, alias, user, ip, code):
        for i in range(1, 100):
            if j.why:
                break
            j.add(f'Preview only, nothing runs. Step {i}\n')
            time.sleep(0.5)
        j.end, j.state = int(time.time()), 'done'
