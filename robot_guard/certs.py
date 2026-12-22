"""TLS certificate for this server only. Uses the openssl command.

A temporary certificate authority (CA) signs one server certificate, then its private key is deleted.
Even someone who steals this computer cannot issue another certificate that your iPad would trust.
"""
import os
import shutil
import socket
import subprocess
import tempfile

DAYS = '397'


def openssl_exe():
    """Find openssl on PATH, or in a standard Git for Windows install even if it is not on PATH."""
    exe = shutil.which('openssl')
    if exe:
        return exe
    if os.name == 'nt':
        bases = [os.environ.get('ProgramFiles'), os.environ.get('ProgramFiles(x86)'),
                 os.path.join(os.environ.get('LOCALAPPDATA', ''), 'Programs')]
        for base in filter(None, bases):
            for sub in (('Git', 'usr', 'bin'), ('Git', 'mingw64', 'bin')):
                cand = os.path.join(base, *sub, 'openssl.exe')
                if os.path.exists(cand):
                    return cand
    return None


NEED_OPENSSL = ('The openssl command is required.\n'
                'On Windows: install Git for Windows (https://git-scm.com/download/win) with the default '
                'options, then close this window and start Robot Guard again.')


def names(ip):
    host = socket.gethostname().split('.')[0].lower()
    return [host + '.local', 'localhost'], sorted({ip, '127.0.0.1'})


def make(path, ip):
    exe = openssl_exe()
    if not exe:
        raise RuntimeError(NEED_OPENSSL)
    dns, ips = names(ip)
    san = ','.join(['DNS:' + d for d in dns] + ['IP:' + i for i in ips])
    conf = f'''[req]
distinguished_name=dn
prompt=no
[dn]
CN=Robot Guard ({dns[0]})
[ca]
basicConstraints=critical,CA:TRUE,pathlen:0
keyUsage=critical,keyCertSign
subjectKeyIdentifier=hash
[srv]
basicConstraints=critical,CA:FALSE
keyUsage=critical,digitalSignature
extendedKeyUsage=serverAuth
authorityKeyIdentifier=keyid
subjectAltName={san}
'''

    def run(*a, cwd):
        subprocess.run([exe, *a], cwd=cwd, check=True, capture_output=True)
    # mkdtemp uses mode 0700, so other users never see the private keys, even briefly
    with tempfile.TemporaryDirectory(dir=path) as d:
        with open(os.path.join(d, 'c.cnf'), 'w', encoding='utf-8') as f:
            f.write(conf)
        for k in ('ca', 'srv'):
            run('ecparam', '-name', 'prime256v1', '-genkey', '-noout', '-out', k + '.key', cwd=d)
        run('req', '-x509', '-new', '-sha256', '-key', 'ca.key', '-config', 'c.cnf', '-extensions', 'ca',
            '-days', DAYS, '-out', 'ca.crt', cwd=d)
        run('req', '-new', '-sha256', '-key', 'srv.key', '-config', 'c.cnf', '-subj', '/CN=' + dns[0], '-out', 'srv.csr', cwd=d)
        run('x509', '-req', '-sha256', '-in', 'srv.csr', '-CA', 'ca.crt', '-CAkey', 'ca.key', '-set_serial',
            str(int.from_bytes(os.urandom(15), 'big')), '-days', DAYS, '-extfile', 'c.cnf', '-extensions', 'srv',
            '-out', 'srv.crt', cwd=d)
        os.chmod(os.path.join(d, 'srv.key'), 0o600)
        for f in ('ca.crt', 'srv.key', 'srv.crt'):
            os.replace(os.path.join(d, f), os.path.join(path, f))
    with open(os.path.join(path, 'cert_ip'), 'w') as f:
        f.write(ip)


def ensure(path, ip, renew=False):
    """Create the certificate if missing, close to expiry, or requested. Returns (created, ip in certificate)."""
    crt = os.path.join(path, 'srv.crt')
    if not renew and os.path.exists(crt):
        r = subprocess.run([openssl_exe() or 'openssl', 'x509', '-checkend', '604800', '-noout', '-in', crt],
                           capture_output=True)
        if r.returncode == 0:
            with open(os.path.join(path, 'cert_ip')) as f:
                return False, f.read().strip()
    make(path, ip)
    return True, ip


def fingerprint(path, name='srv.crt'):
    """SHA-256 of a certificate. The iPad app pins the one for srv.crt."""
    r = subprocess.run([openssl_exe() or 'openssl', 'x509', '-noout', '-fingerprint', '-sha256', '-in',
                        os.path.join(path, name)], capture_output=True, text=True, check=True)
    return r.stdout.strip().split('=', 1)[1]
