# Robot Guard

Manage the computers and devices on your own network from one place: discover them, approve what is yours, check each for weak spots, watch their status, and run one command across the whole fleet — or write a program for a single host — from an iPad. Everything runs on your own server; nothing goes to the cloud.

![Fleet page](results/fleet.png)

Also drives robot hardware: see **Move a robot arm from Python** below.

The three cells at the top are the CIA triad of information security: Confidentiality, Integrity and Availability. The shield in the top-left corner is this app's own neutral badge. This project is not affiliated with and does not use the emblem of any government agency (for example the CIA or the NIS); using a real agency's mark would falsely imply its endorsement.

## How it fits together

```
iPad app ──HTTPS, pinned certificate──> your server (laptop or Raspberry Pi) ──scan, check──> devices on your Wi-Fi
 Face ID + Secure Enclave key                     │
                                                  ├── SSH, key you installed ──> run programs on approved devices
                                                  └── link.py, signed commands ──> robot joints
```

## 1. Start the server

You need Python 3.8 or later, the `openssl` command, and the OpenSSH client for remote access. There is nothing to install with pip (only `arm_demo.py` uses NumPy and SciPy). It runs on Linux, macOS and **Windows**.

```
cd robot_guard
python3 server.py --demo     # preview with a fake network: https://localhost:8443, password demo-password
python3 server.py            # real use; asks you to choose a password the first time
```

**On Windows:** install Python from python.org (tick "Add to PATH"), and install Git for Windows, which provides the `openssl` command the certificate needs (the server now finds it in a standard Git install even if it is not on PATH). Then run `py server.py`, or double-click `dist\launchers\start.bat`. Remote control of other hosts needs the built-in OpenSSH client (Settings > Apps > Optional features). The ready-to-run package under `dist/` has double-click launchers for every system. For a Windows **installer** (Start Menu / Desktop icons, uninstaller) that uses the system Python, run `dist/windows/build.sh` to build `RobotGuardSetup.exe` with NSIS.

### Desktop program (stand-alone `.exe`, no Python, no openssl)

`desktop.py` runs Robot Guard as its own window (Edge or Chrome in app mode) over plain HTTP on `127.0.0.1` only — loopback never leaves the computer, so it needs no TLS certificate and no `openssl`. The iPad/LAN server (`server.py`) is unchanged and still uses pinned HTTPS.

A Windows `.exe` can only be compiled on Windows, so the build runs on GitHub's Windows machines: open the repository's **Actions** tab → **Build Windows app (.exe)** → **Run workflow**, then download **RobotGuard-windows-exe** from that run's Artifacts. The result is a single `RobotGuard.exe` that needs no Python and no openssl. (Locally on Windows you can build the same with `pyinstaller --onefile --windowed --name RobotGuard --add-data "web;web" --add-data "oui.json;." desktop.py`.)

The server prints its address and a fingerprint. You need both in the next step.

To keep it running on a Raspberry Pi, set the password once as above, then save this as `~/.config/systemd/user/robot-guard.service` with your own path, and run `systemctl --user enable --now robot-guard` and `loginctl enable-linger`:

```
[Unit]
Description=Robot Guard
[Service]
ExecStart=/usr/bin/python3 %h/spatial-camera-map/robot_guard/server.py
Restart=on-failure
RestartSec=10
[Install]
WantedBy=default.target
```

## 2. Install the iPad app

For the **server**, a ready-to-run package with double-click launchers is built by `dist/package.sh` (macOS `.command`, Windows `.bat`, Linux `start.sh`, and `make_dmg.sh` to wrap it into a macOS `.dmg`). See `dist/INSTALL.txt`.

The app is in `ios/RobotGuard.swiftpm`. Apple controls how apps get onto an iPad, so pick the route that suits you:

| Route | You need | Result |
| --- | --- | --- |
| Xcode | A Mac and a free Apple Account | Own icon on the Home Screen. Reinstall every 7 days, or yearly with a paid developer account |
| Swift Playgrounds | Only the iPad | Runs inside Swift Playgrounds. A separate icon needs TestFlight |
| Safari, Add to Home Screen | Only the iPad | Own icon, full screen, no expiry. Password login only, no Face ID |

**Xcode:** open `RobotGuard.swiftpm`, choose your team under Signing, connect the iPad and press Run. The iPad asks you to turn on Developer Mode.

**Swift Playgrounds:** copy the `RobotGuard.swiftpm` folder to the iPad with AirDrop or Files, open it and press Run.

**Safari:** copy `~/.robot_guard/ca.crt` to the iPad and install the profile in Settings. Turn it on in Settings > General > About > Certificate Trust Settings. Open the server address in Safari, then Share > Add to Home Screen.

First run of the app:

1. Enter the server address and allow Local Network access.
2. Compare the fingerprint with the server's screen. The app then trusts only that certificate.
3. Log in with the password, open **Access** and choose **Pair this iPad**. From then on Face ID unlocks it.

### Host a page from the iPad (no computer server)

If you have no always-on computer yet, the app can serve a small page to other devices on the same Wi-Fi. On the first screen choose **Host from this iPad instead**, set a host password, and turn **Host on this network** on. Other devices open `http://<your-ipad>:8080`, enter the password, and see a status page and a note you type on the iPad.

An iPad cannot be the main server, and this mode is honest about it:

- It runs **only while the app is open and the screen is awake**. iPadOS suspends the app in the background, so the page goes offline then; the app stops the listener on purpose to match.
- It is **plain HTTP on your local network**, not the pinned HTTPS the computer server uses.
- It **cannot scan the network or reach other computers by SSH**. Those need `server.py` on a computer. The hosted page says so plainly.

For the full tool — discovery, risk checks, the fleet, remote programs — run `server.py` on a computer that stays on (a Raspberry Pi, a spare laptop, a Mac) and use the iPad as the console.

### Pick up where you left off

The app reopens on the same page and device. Drafts are saved on your server as you type. A running program keeps going while the app is closed or locked, for up to 30 minutes, and its output is there when you return.

## 3. Manage the fleet

Once two or more hosts are connected (step 4 below), the **Fleet** page manages them together:

- **Refresh status** reads each host at once and shows system, uptime, load, disk and memory. This is a read-only probe, like the port check, so it does not need admin access.
- Select hosts, type one shell or Python command, and **Run on selected**. Each host runs it in parallel (up to 60 seconds each) and the per-host output and exit code appear below. Running an arbitrary command needs admin access.

![Fleet command results](results/fleet-run.png)

A host appears here only after its owner enrolled it in step 4. The tool never reaches an IP whose owner has not installed the key, and it has no feature that scans for or guesses a way in — that would make it an attack tool.

## 4. Enroll a host (full access)

"Admin access" is full control of **hosts you enrolled**: show addresses, issue keys, and run any program as the login you choose. It needs Face ID or the password and ends after 15 minutes.

1. **Devices > Scan network**, select your device and approve it.
2. **Ownership**: tick "I own this device, or I am authorized over it." Remote access and running programs stay off until you do, and the confirmation (and any later withdrawal) is written to the activity log.
3. **Remote access > Set up**. Enter the login name you use on it.
4. Log in to the device yourself and run the command shown. It adds this server's key.
5. Compare the device's fingerprint and connect.
6. Open **Program**, write Python or shell, and press Run.

Two gates protect every controlled device. **Ownership** (step 2) is an attestation you record; it is a check, not a key — it never opens a device by itself. **Consent** (step 4) is the real access: you, the owner, install the server's key on the device. There is no way to reach a device whose owner has not done step 4, and no feature that guesses passwords, forces control, or bypasses a login. Programs have the rights of the login name you chose; use one without `sudo` where you can.

ESP32 and Arduino boards do not run SSH. Program them through the computer they are plugged into, or give them their own `link.py`-style receiver.

### Move a robot arm from Python

```
python3 arm_demo.py receive                     # on the robot
python3 arm_demo.py send --url https://NAME.local:8443 --ca ~/.robot_guard/ca.crt --name "My robot arm"
```

This sends the quintic trajectory from `robot_arm/` at about 50 Hz. Use **Show device key** for the robot and **Issue token** for the sender. To drive real servos, put your code in `on_move` and `on_stop` of `Receiver`, and set `limits`, `v_max` and `q0` to match the robot.

## Defense: block and record attackers

The **Defense** page watches for abnormal access to your own server — wrong passwords, forged (CSRF) requests, DNS rebinding, wrong program tokens, and tries to reach server files. After enough tries from one source address it **blocks that address** and keeps a record of what it did and when, so you can act on it.

![Defense page](results/defense.png)

- You can also block or unblock an address by hand (admin access).
- **Firewall block list** exports ready-to-run `netsh` (Windows) and `iptables` (Linux) commands so you can block the source at the OS firewall and keep the evidence for a report to your ISP or CERT.
- Your own computer is never blocked, and a successful sign-in clears an address, so you cannot lock yourself out.

**What it deliberately does not do.** It never scans, reaches into, or controls anyone else's computer. "Hacking back" or forcibly controlling an attacker's PC — even framed as white-hat counter-tracing — is itself unauthorized access and is illegal in Korea (Information and Communications Network Act) and most countries. Real finance and AI security teams block, isolate and report; they do not counter-attack. This tool follows that: defense and lawful attribution only.

## Security self-test (performance weighting)

`audit.py` is a defensive detection benchmark: it fires known **abnormal and unauthorized access attempts** at your own server and scores how well the design blocks and logs them. It does not break in — every probe is something the server is meant to refuse, and the tool records whether it was refused.

```
python3 audit.py --url https://my-computer.local:8443 --ca ~/.robot_guard/ca.crt --password <your password>
```

It prints a **performance weighting** out of 100 with a per-category breakdown (authentication, access control, request forgery, transport, command integrity, audit integrity) and lists any "DEFENSE FAILED" — the signal that an attempt got through. The score is also shown on the app's **Security** page.

![Security self-test](results/security.png)

It can only test the one server whose certificate you pin with `--ca`, which is a server you run. It does not scan or attack any other machine. The probes include: wrong-password lockout, cross-site and DNS-rebinding requests, path traversal, unauthenticated API calls, forged program tokens, actions without admin access, controlling a host that never granted access, and tampering checks on the log. A frank note: a self-test confirms the defenses it knows about; it is not proof the server is secure against every attack.

## Apple security features used

| Feature | Use |
| --- | --- |
| Secure Enclave | Holds the login key. It cannot be copied off the iPad |
| Face ID, Touch ID or passcode | Required each time that key signs |
| Keychain (this device only) | Holds the server address and certificate pin; not in backups to other devices |
| Certificate pinning | The app refuses any other server, even one with a valid certificate |
| Local Network permission | You decide whether the app may use the network |
| App switcher cover | Hides the screen when you leave the app |

## Privacy mode: what it does and does not do

It turns on when you log in. Showing addresses needs admin access and ends after 60 seconds.

| Does | Does not |
| --- | --- |
| Hides IP, MAC and names on the server, before they reach the iPad | Change or remove the iPad's own IP address |
| Never logs the iPad's IP address | Stop the router or provider from seeing connections |
| Talks to no outside server | Stop tracking by other apps and websites |

**No app can make an iPad untraceable.** Private Wi-Fi Address, Limit IP Address Tracking, Private Relay and a VPN reduce tracking; the Privacy page explains how to turn them on.

## Threats covered

| Threat | Defense |
| --- | --- |
| Password guessing | scrypt; after 5 wrong tries a lockout that doubles from 30 seconds |
| Eavesdropping, fake server | TLS 1.2 or later, pinned certificate |
| Stolen login message | One-time challenge tied to this server and purpose |
| Forged requests from other sites | Origin and Host checks, SameSite=Strict cookie |
| Fake device at a known address | MAC warning, pinned SSH host key, device proves its key |
| Forged, altered or replayed robot commands | HMAC-SHA256, fresh random values, sequence numbers |
| Bad robot commands | Joint, speed and number checks; stops after 0.3 s of silence |
| Lost iPad | Remove it on the Access page; it is signed out at once |
| Altered log | Hash chain; edits and deletions show a warning |

### Limits

- **This is not an emergency stop.** Network stops can fail. Use a physical button that cuts the robot's power.
- Stop and Block hang up the program's terminal. A program that ignores SIGHUP or starts a background process can keep running.
- Whoever controls the server computer controls your devices: the SSH keys are in `~/.robot_guard`, protected only by file permissions. Turn on disk encryption, and never put this folder in a shared or synced location.
- `link.py` commands are signed but not encrypted.
- The check covers 15 TCP ports. It does not find ROS 2 (DDS over UDP), weak passwords or firmware flaws. "No high risks" is not a guarantee.
- Sleeping devices, and Wi-Fi that isolates clients (schools, cafes, guest networks), do not show up in a scan.

## Ethics, enforced in code

A security tool can also be misused. That dilemma cannot be removed, but these rules are in the code rather than in a notice.

| Dilemma | Rule |
| --- | --- |
| A scan also shows other people's devices | They cannot be checked, are never saved, and are cleared at logout |
| Full access is powerful | Works only where the owner installed the key; expires after 15 minutes |
| A suspected attacker's device might be mislabelled, or be your own test box | Defense only **blocks that address from your network** and records it; it never reaches into, or takes over, the other machine |
| Controlling a device should be deliberate | Remote access and running programs are refused until you tick **Ownership** for that device; the attestation is logged, and it still cannot open a device that has not installed the key |
| An approved address may later belong to someone else | Identity is checked again before every check and connection |
| Knowing a weakness helps attackers too | Only looks for open ports and explains the fix |
| Anonymity weakens accountability | Addresses are hidden, but actions are logged |

Ownership relies on your honesty. On a school or work network, get the administrator's permission first.

## Tests

```
python3 tests.py      # 79 checks on this computer only; includes a real SSH server if sshd is installed
```

The interface was tested in Chromium at iPad Pro 11 size, with a stand-in for Face ID. **Not tested yet:** the Swift app (including iPad host mode) has only been checked for syntax and bracket balance, because building it needs Apple's tools, which are not available here. A real iPad, a home Wi-Fi scan and a real robot are also untested.

## Files

| File | Contents |
| --- | --- |
| `server.py` | HTTPS server, login, admin access, API |
| `netscan.py` | Discovery, vendors, port check, demo network |
| `remote.py` | SSH access and running programs |
| `store.py` | Password, approved devices, paired iPads, log |
| `certs.py` | The server's certificate |
| `link.py`, `arm_demo.py` | Signed robot commands and an example |
| `audit.py` | Security self-test that scores the design |
| `web/` | Interface shown in the app and in Safari |
| `ios/RobotGuard.swiftpm` | Native iPad app (console, and iPad host mode in `Host.swift`) |
| `oui.json` | MAC prefixes by vendor, from the public IEEE list through [oui-data](https://github.com/silverwind/oui-data) 2.1.85 (BSD-2-Clause) |
