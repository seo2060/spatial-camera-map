"""Find and check devices on your own network (standard library only, no root needed).

discover: sends 1 UDP byte to each address in the subnet so the OS asks for it by ARP, then reads the ARP table.
          Names come from mDNS inside the network; nothing is asked of outside DNS servers.
probe:    for one device the user approved, checks whether a fixed list of TCP ports accepts a connection.
          It never tries passwords or exploits.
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

# port: (service, risk, why, how to fix). risk: high / mid / ok
PORTS = {
    21: ('FTP', 'high', 'Passwords and files are sent without encryption.', 'Turn off FTP and use SFTP (SSH).'),
    22: ('SSH', 'ok', 'Encrypted remote access.', 'Safer still: turn off password login and allow SSH keys only.'),
    23: ('Telnet', 'high', 'Logins and commands are sent without encryption.', 'Turn off Telnet and use SSH.'),
    80: ('HTTP', 'mid', 'Settings pages and passwords may be sent without encryption.', 'Turn on HTTPS or turn off the admin page.'),
    443: ('HTTPS', 'ok', 'Encrypted web access.', 'Make sure the default password was changed.'),
    502: ('Modbus/TCP', 'high', 'No authentication: anyone on the network can write values.', 'Move it to a control-only network and allow only the control PC through the firewall.'),
    554: ('RTSP camera', 'mid', 'Camera video may be sent without encryption.', 'Set a camera password, or turn it off if unused.'),
    1883: ('MQTT', 'high', 'No encryption, and depending on settings anyone can publish commands.', 'Switch to 8883 (TLS) and set accounts and ACLs.'),
    5900: ('VNC', 'mid', 'Remote screen control may be weakly protected.', 'Allow it only through an SSH tunnel.'),
    8080: ('HTTP (alternate)', 'mid', 'Admin pages or video may be sent without encryption.', 'Turn it off if unused, otherwise use HTTPS.'),
    8883: ('MQTT (TLS)', 'ok', 'Encrypted MQTT.', 'Use a separate account for each client.'),
    9090: ('rosbridge', 'high', 'By default anyone can publish robot topics without logging in.', 'Bind it to localhost and connect through an SSH tunnel.'),
    11311: ('ROS 1 master', 'high', 'ROS 1 has no authentication: anyone can command the robot.', 'Move to ROS 2 with SROS2, or isolate the robot network.'),
    29999: ('UR dashboard', 'high', 'Robot power and programs can be controlled without logging in.', 'Turn it off on the robot, or allow only the control PC through the firewall.'),
    30002: ('UR control', 'high', 'Accepts robot scripts without authentication.', 'Turn it off on the robot, or allow only the control PC through the firewall.'),
}


def is_private(ip):
    a = ipaddress.ip_address(ip)
    return a.version == 4 and any(a in n for n in PRIVATE)


def norm_mac(s):
    """'0:1c:42:0:0:8'(macOS), '00-1C-..'(Windows) → '00:1c:42:00:00:08'."""
    return ':'.join(p.zfill(2) for p in re.split('[:-]', s.lower()))


def vendor(mac):
    if int(mac[:2], 16) & 2:      # locally administered: phones and iPads with 'Private Wi-Fi Address'
        return 'Private MAC (vendor hidden)'
    return OUI.get(mac.replace(':', '')[:6], 'Unknown vendor')


def local_ip():
    """My address on the default route. A UDP connect sends no packet."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        try:
            s.connect(('10.255.255.255', 1))
            return s.getsockname()[0]
        except OSError:
            return '127.0.0.1'


def check_subnet(net):
    net = ipaddress.ip_network(net, strict=False)
    if net.version != 4 or not any(net.subnet_of(p) for p in PRIVATE):
        raise ValueError('Only private networks (10.x, 172.16-31.x, 192.168.x) can be scanned.')
    if net.num_addresses > MAX_HOSTS:
        raise ValueError('At most 256 addresses (/24) can be scanned at once.')
    return net


def parse_arp(text):
    """{ip: mac} from /proc/net/arp or `arp -a` output."""
    out = {}
    for line in text.splitlines():
        ip = re.search(r'(?<![\d.])(\d{1,3}(?:\.\d{1,3}){3})(?![\d.])', line)
        mac = re.search(r'(?<![0-9a-fA-F:-])([0-9a-fA-F]{1,2}(?:[:-][0-9a-fA-F]{1,2}){5})(?![0-9a-fA-F:-])', line)
        if not ip or not mac:
            continue
        m = norm_mac(mac.group(1))
        if m == '00:00:00:00:00:00' or int(m[:2], 16) & 1:   # no reply, broadcast or multicast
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
                s.sendto(b'\0', (ip, 9))      # discard port
            except OSError:
                pass
            time.sleep(0.002)


# ---------- Reverse mDNS names ----------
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
                raise ValueError('mDNS name loop')
        elif n == 0:
            return '.'.join(parts), (i + 1 if end is None else end)
        else:
            parts.append(b[i + 1:i + 1 + n].decode('utf-8', 'replace'))
            i += 1 + n


def parse_ptr(b):
    """(name asked, device name) pairs from an mDNS reply."""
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
                    if want.get(q) == addr[0]:     # trust a device only about its own address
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
        _poke([h for h in hosts if h not in arp_table()])   # once more for devices that were asleep
        time.sleep(2.0)
        found = {ip: m for ip, m in arp_table().items() if ipaddress.ip_address(ip) in net}
        found.pop(self.ip, None)
        names = mdns_names(found, self.ip)
        out = [dict(ip=ip, mac=m, vendor=vendor(m), host=names.get(ip, ''), self=False) for ip, m in found.items()]
        mine = ':'.join(f'{uuid.getnode():012x}'[i:i + 2] for i in range(0, 12, 2))
        out.append(dict(ip=self.ip, mac=mine, vendor=vendor(mine), host=socket.gethostname(), self=True))
        return out

    def mac_at(self, ip):
        """MAC now using this address (identity check just before probing)."""
        _poke([ip])
        time.sleep(0.6)
        return arp_table().get(ip)

    def probe(self, ip):
        if not is_private(ip):
            raise ValueError('Only devices on a private network can be checked.')

        def one(p):
            try:
                with socket.create_connection((ip, p), timeout=0.8):
                    return p
            except OSError:
                return None
        with ThreadPoolExecutor(5) as ex:
            return [p for p in ex.map(one, PORTS) if p]


class DemoScanner:
    """Fake network for previewing the app. Sends no packets."""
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
