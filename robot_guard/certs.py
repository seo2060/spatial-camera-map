"""이 서버만을 위한 TLS 인증서. openssl 명령을 쓴다.

iPad 가 신뢰할 임시 인증 기관(CA)을 만들어 서버 인증서 하나에 서명한 뒤 CA 개인 키를 지운다.
그래서 누가 이 컴퓨터를 훔쳐도 iPad 를 속일 다른 인증서를 더 만들 수 없다.
"""
import os
import shutil
import socket
import subprocess
import tempfile

DAYS = '397'


def names(ip):
    host = socket.gethostname().split('.')[0].lower()
    return [host + '.local', 'localhost'], sorted({ip, '127.0.0.1'})


def make(path, ip):
    exe = shutil.which('openssl')
    if not exe:
        raise RuntimeError('openssl 명령이 필요합니다. (Windows 는 Git for Windows 에 들어 있습니다)')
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
    # mkdtemp 는 0700 이므로 개인 키가 잠시도 다른 사용자에게 보이지 않는다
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
    """인증서가 없거나, 만료가 가깝거나, 요청하면 새로 만든다. (새로 만들었는가, 인증서에 적힌 ip)"""
    crt = os.path.join(path, 'srv.crt')
    if not renew and os.path.exists(crt):
        r = subprocess.run([shutil.which('openssl') or 'openssl', 'x509', '-checkend', '604800', '-noout', '-in', crt],
                           capture_output=True)
        if r.returncode == 0:
            with open(os.path.join(path, 'cert_ip')) as f:
                return False, f.read().strip()
    make(path, ip)
    return True, ip


def fingerprint(path):
    r = subprocess.run([shutil.which('openssl'), 'x509', '-noout', '-fingerprint', '-sha256', '-in',
                        os.path.join(path, 'ca.crt')], capture_output=True, text=True, check=True)
    return r.stdout.strip().split('=', 1)[1]
