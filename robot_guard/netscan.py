"""내 네트워크의 기기 찾기와 점검 (표준 라이브러리만 사용, 관리자 권한 불필요).

찾기(discover): 같은 서브넷의 주소마다 1바이트 UDP 를 보내 운영체제가 ARP 로 묻게 한 뒤 ARP 표를 읽는다.
               이름은 mDNS 로 같은 네트워크 안에서만 묻는다 (외부 DNS 로 나가는 질문 없음).
점검(probe):    사용자가 '내 기기'로 승인한 기기 한 대에만, 정해진 포트에 TCP 연결이 되는지만 본다.
               비밀번호 시도나 공격 코드는 없다.
"""
import ipaddress
import json
import os
import re
import socket
import struct
import subprocess
import sys
import time
import uuid
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
PRIVATE = [ipaddress.ip_network(n) for n in ('10.0.0.0/8', '172.16.0.0/12', '192.168.0.0/16')]
MAX_HOSTS = 256

with open(os.path.join(HERE, 'oui.json'), encoding='utf-8') as f:
    OUI = {p: name for name, ps in json.load(f).items() for p in ps.split()}

# 포트: (서비스, 위험도, 왜 위험한가, 고치는 방법). 위험도: high / mid / ok
PORTS = {
    21: ('FTP', 'high', '비밀번호와 파일이 암호화되지 않습니다.', 'FTP를 끄고 SFTP(SSH)를 쓰세요.'),
    22: ('SSH', 'ok', '암호화된 원격 접속입니다.', '비밀번호 로그인을 끄고 SSH 키만 허용하면 더 안전합니다.'),
    23: ('Telnet', 'high', '로그인과 명령이 암호화되지 않습니다.', 'Telnet을 끄고 SSH를 쓰세요.'),
    80: ('HTTP', 'mid', '설정 화면과 비밀번호가 암호화되지 않을 수 있습니다.', 'HTTPS를 켜거나 관리 화면을 끄세요.'),
    443: ('HTTPS', 'ok', '암호화된 웹 접속입니다.', '기본 비밀번호를 바꿨는지 확인하세요.'),
    502: ('Modbus/TCP', 'high', '인증이 없어 같은 네트워크의 누구나 값을 쓸 수 있습니다.', '제어 전용 네트워크로 분리하고 방화벽으로 제어 PC만 허용하세요.'),
    554: ('RTSP 카메라', 'mid', '카메라 영상이 암호화되지 않을 수 있습니다.', '카메라 비밀번호를 설정하고 필요 없으면 끄세요.'),
    1883: ('MQTT', 'high', '암호화가 없고, 설정에 따라 누구나 명령을 발행할 수 있습니다.', '8883(TLS)으로 바꾸고 계정과 ACL을 설정하세요.'),
    5900: ('VNC', 'mid', '화면 원격 조종이 약하게 보호될 수 있습니다.', 'SSH 터널로만 접속하게 하세요.'),
    8080: ('HTTP(보조)', 'mid', '관리 화면이나 영상이 암호화되지 않을 수 있습니다.', '필요 없으면 끄고, 필요하면 HTTPS로 바꾸세요.'),
    8883: ('MQTT(TLS)', 'ok', '암호화된 MQTT입니다.', '클라이언트마다 계정을 따로 쓰세요.'),
    9090: ('rosbridge', 'high', '기본 설정에서는 인증 없이 로봇 토픽을 발행할 수 있습니다.', '로컬 주소에만 열고 SSH 터널로 접속하세요.'),
    11311: ('ROS 1 마스터', 'high', 'ROS 1에는 인증이 없어 누구나 로봇에 명령할 수 있습니다.', 'ROS 2와 SROS2로 옮기거나 로봇 전용 네트워크로 분리하세요.'),
    29999: ('UR 대시보드', 'high', '로봇 전원과 프로그램을 인증 없이 조작할 수 있는 포트입니다.', '로봇 설정에서 끄거나 방화벽으로 제어 PC만 허용하세요.'),
    30002: ('UR 제어', 'high', '로봇 스크립트를 인증 없이 받는 포트입니다.', '로봇 설정에서 끄거나 방화벽으로 제어 PC만 허용하세요.'),
}


def is_private(ip):
    a = ipaddress.ip_address(ip)
    return a.version == 4 and any(a in n for n in PRIVATE)


def norm_mac(s):
    """'0:1c:42:0:0:8'(macOS), '00-1C-..'(Windows) → '00:1c:42:00:00:08'."""
    return ':'.join(p.zfill(2) for p in re.split('[:-]', s.lower()))


def vendor(mac):
    if int(mac[:2], 16) & 2:      # 로컬 관리 주소: 휴대폰·iPad 의 '비공개 Wi-Fi 주소' 등
        return '비공개 MAC (제조사 숨김)'
    return OUI.get(mac.replace(':', '')[:6], '알 수 없음')


def local_ip():
    """기본 경로의 내 주소. UDP connect 는 패킷을 보내지 않는다."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        try:
            s.connect(('10.255.255.255', 1))
            return s.getsockname()[0]
        except OSError:
            return '127.0.0.1'


def check_subnet(net):
    net = ipaddress.ip_network(net, strict=False)
    if net.version != 4 or not any(net.subnet_of(p) for p in PRIVATE):
        raise ValueError('사설 네트워크(10.x, 172.16~31.x, 192.168.x)만 찾을 수 있습니다.')
    if net.num_addresses > MAX_HOSTS:
        raise ValueError('한 번에 256개 주소(/24)까지만 찾을 수 있습니다.')
    return net


def parse_arp(text):
    """/proc/net/arp 또는 `arp -a` 출력에서 {ip: mac}."""
    out = {}
    for line in text.splitlines():
        ip = re.search(r'(?<![\d.])(\d{1,3}(?:\.\d{1,3}){3})(?![\d.])', line)
        mac = re.search(r'(?<![0-9a-fA-F:-])([0-9a-fA-F]{1,2}(?:[:-][0-9a-fA-F]{1,2}){5})(?![0-9a-fA-F:-])', line)
        if not ip or not mac:
            continue
        m = norm_mac(mac.group(1))
        if m == '00:00:00:00:00:00' or int(m[:2], 16) & 1:   # 응답 없음, 방송·멀티캐스트
            continue
        out[ip.group(1)] = m
    return out


def arp_table():
    if os.path.exists('/proc/net/arp'):
        with open('/proc/net/arp') as f:
            return parse_arp('\n'.join(l for l in f if len(l.split()) > 2 and l.split()[2] != '0x0'))
    r = subprocess.run(['arp', '-a'] if sys.platform == 'win32' else ['arp', '-an'],
                       capture_output=True, timeout=15)
    return parse_arp(r.stdout.decode('utf-8', 'replace'))


def _poke(ips):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        for ip in ips:
            try:
                s.sendto(b'\0', (ip, 9))      # discard 포트
            except OSError:
                pass
            time.sleep(0.002)


# ---------- mDNS 역방향 이름 ----------
def _qname(name):
    return b''.join(bytes([len(p)]) + p.encode() for p in name.split('.')) + b'\0'


def _read_name(b, i):
    parts, end, hops = [], None, 0
    while True:
        n = b[i]
        if n >= 0xC0:
            if end is None:
                end = i + 2
            i = ((n & 0x3F) << 8) | b[i + 1]
            hops += 1
            if hops > 20:
                raise ValueError('mDNS 이름 순환')
        elif n == 0:
            return '.'.join(parts), (i + 1 if end is None else end)
        else:
            parts.append(b[i + 1:i + 1 + n].decode('utf-8', 'replace'))
            i += 1 + n


def parse_ptr(b):
    """mDNS 응답에서 (질문한 이름, 기기 이름) 목록."""
    out = []
    try:
        qd, an = struct.unpack('>HH', b[4:8])
        i = 12
        for _ in range(qd):
            i = _read_name(b, i)[1] + 4
        for _ in range(an):
            name, i = _read_name(b, i)
            typ, _, _, ln = struct.unpack('>HHIH', b[i:i + 10])
            i += 10
            if typ == 12:
                out.append((name.lower().rstrip('.'), _read_name(b, i)[0]))
            i += ln
    except (IndexError, struct.error, ValueError):
        pass
    return out


def mdns_names(ips, src, wait=1.2):
    want = {'.'.join(reversed(ip.split('.'))) + '.in-addr.arpa': ip for ip in ips}
    names = {}
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        try:
            s.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(src))
            s.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 1)
            for q in want:
                s.sendto(struct.pack('>6H', 0, 0, 1, 0, 0, 0) + _qname(q) + struct.pack('>HH', 12, 0x8001),
                         ('224.0.0.251', 5353))
            end = time.monotonic() + wait
            while (left := end - time.monotonic()) > 0:
                s.settimeout(left)
                data, addr = s.recvfrom(4096)
                for q, name in parse_ptr(data):
                    if want.get(q) == addr[0]:     # 자기 주소에 대한 답만 믿는다
                        names[addr[0]] = name.rstrip('.')[:63]
        except OSError:
            pass
    return names


class Scanner:
    def __init__(self, subnet=None):
        self.ip = local_ip()
        self.net = subnet

    def discover(self):
        self.ip = local_ip()
        net = check_subnet(self.net or f'{self.ip}/24')
        hosts = [str(h) for h in net.hosts() if str(h) != self.ip]
        _poke(hosts)
        time.sleep(1.5)
        _poke([h for h in hosts if h not in arp_table()])   # 절전 중이던 기기를 위해 한 번 더
        time.sleep(2.0)
        found = {ip: m for ip, m in arp_table().items() if ipaddress.ip_address(ip) in net}
        found.pop(self.ip, None)
        names = mdns_names(found, self.ip)
        out = [dict(ip=ip, mac=m, vendor=vendor(m), host=names.get(ip, ''), self=False) for ip, m in found.items()]
        mine = ':'.join(f'{uuid.getnode():012x}'[i:i + 2] for i in range(0, 12, 2))
        out.append(dict(ip=self.ip, mac=mine, vendor=vendor(mine), host=socket.gethostname(), self=True))
        return out

    def mac_at(self, ip):
        """지금 이 주소를 쓰는 기기의 MAC (점검 직전 신원 확인용)."""
        _poke([ip])
        time.sleep(0.6)
        return arp_table().get(ip)

    def probe(self, ip):
        if not is_private(ip):
            raise ValueError('사설 네트워크의 기기만 점검할 수 있습니다.')

        def one(p):
            try:
                with socket.create_connection((ip, p), timeout=0.8):
                    return p
            except OSError:
                return None
        with ThreadPoolExecutor(5) as ex:
            return [p for p in ex.map(one, PORTS) if p]


class DemoScanner:
    """화면을 미리 보기 위한 가짜 네트워크. 실제 패킷을 보내지 않는다."""
    ip = '192.168.0.10'
    DEV = [('192.168.0.1', '58:86:94:10:20:30', 'router', []),
           ('192.168.0.21', '2c:cf:67:0a:0b:0c', 'robot-arm.local', [22, 11311, 9090]),
           ('192.168.0.22', '00:4b:12:77:88:99', 'esp32-gripper.local', [80, 1883]),
           ('192.168.0.23', '3c:6d:66:44:55:66', 'jetson-vision.local', [22, 554]),
           ('192.168.0.31', 'da:12:34:56:78:9a', 'iPad.local', []),
           ('192.168.0.40', '08:ed:ed:01:02:03', '', [])]

    def discover(self):
        time.sleep(0.8)
        return [dict(ip=i, mac=m, vendor=vendor(m), host=h, self=False) for i, m, h, _ in self.DEV] + [
            dict(ip=self.ip, mac='28:cd:c1:00:00:01', vendor='Raspberry Pi', host='guard', self=True)]

    def mac_at(self, ip):
        return next((m for i, m, _, _ in self.DEV if i == ip), None)

    def probe(self, ip):
        time.sleep(0.5)
        return next((p for i, _, _, p in self.DEV if i == ip), [])
