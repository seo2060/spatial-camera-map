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

USER = re.compile(r'[a-z_][a-z0-9_-]{0,31}')
LANGS = {'python': ('job.py', 'exec python3 -u'), 'shell': ('job.sh', 'exec sh')}
KEEP = 64 * 1024          # characters of output kept per job
MAX_RUN = 30 * 60         # seconds
JOBS = '"$HOME/.robot_guard_jobs"'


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

    def _run(self, j, alias, user, ip, code):
        for i in range(1, 100):
            if j.why:
                break
            j.add(f'Preview only, nothing runs. Step {i}\n')
            time.sleep(0.5)
        j.end, j.state = int(time.time()), 'done'
