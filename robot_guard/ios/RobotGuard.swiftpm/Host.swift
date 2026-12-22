import Network
import SwiftUI
import UIKit

/// Host mode: this iPad serves a small web page to other devices on the same Wi-Fi.
///
/// Honest limits, by design and by what iPadOS allows:
///  - It runs only while the app is open and the screen is awake. iPadOS suspends the app in the
///    background, so the page goes offline then; the app stops the listener on purpose to match that.
///  - It is plain HTTP on your local network, not the pinned HTTPS of the computer server.
///  - It cannot scan the network or reach other hosts by SSH. Those need server.py on a computer.
/// So host mode shares a status page and a note you type here — it is not the full console.
final class LanServer: ObservableObject {
    @Published private(set) var running = false
    @Published private(set) var served = 0        // requests answered
    @Published private(set) var signedIn = 0      // visitors who entered the host password
    @Published private(set) var lastError = ""
    @Published var port: UInt16 = 8080

    private let queue = DispatchQueue(label: "robot-guard.lan")
    private var listener: NWListener?
    private var tokens = Set<String>()
    private var note = ""
    private let name: String = {
        let n = UIDevice.current.name
        return n.isEmpty ? "This iPad" : n
    }()

    var hasPassword: Bool { Vault.hostAuth != nil }

    /// The note visitors see after they enter the password. Typed on the iPad; never a remote input.
    func setNote(_ s: String) { queue.async { self.note = String(s.prefix(2000)) } }

    func start() {
        queue.async {
            guard self.listener == nil else { return }
            guard Vault.hostAuth != nil else { self.set { self.lastError = "Set a host password first." }; return }
            let params = NWParameters.tcp
            params.allowLocalEndpointReuse = true
            guard let p = NWEndpoint.Port(rawValue: self.port) else {
                self.set { self.lastError = "Pick a port between 1024 and 65535." }; return
            }
            do {
                let l = try NWListener(using: params, on: p)
                l.newConnectionHandler = { [weak self] in self?.accept($0) }
                l.stateUpdateHandler = { [weak self] state in
                    guard let self else { return }
                    switch state {
                    case .ready: self.set { self.running = true; self.lastError = "" }
                    case .failed(let e): self.set { self.lastError = e.localizedDescription }; self.stop()
                    case .cancelled: self.set { self.running = false }
                    default: break
                    }
                }
                self.listener = l
                l.start(queue: self.queue)
            } catch {
                self.set { self.lastError = "Could not start on port \(self.port). Try another one." }
            }
        }
    }

    func stop() {
        queue.async {
            self.listener?.cancel()
            self.listener = nil
            self.tokens.removeAll()
            self.set { self.running = false; self.signedIn = 0 }
        }
    }

    // MARK: - Connections

    private func accept(_ conn: NWConnection) {
        conn.start(queue: queue)
        read(conn, Data())
    }

    private func read(_ conn: NWConnection, _ buffer: Data) {
        conn.receive(minimumIncompleteLength: 1, maximumLength: 1 << 16) { [weak self] data, _, done, error in
            guard let self else { conn.cancel(); return }
            var buf = buffer
            if let data, !data.isEmpty { buf.append(data) }
            guard let end = buf.range(of: Data("\r\n\r\n".utf8)) else {
                if error == nil && !done && buf.count < (1 << 20) { self.read(conn, buf) } else { conn.cancel() }
                return
            }
            let header = String(decoding: buf[buf.startIndex..<end.lowerBound], as: UTF8.self)
            let need = self.contentLength(header)
            let body = Data(buf[end.upperBound...])
            if body.count >= need {
                self.respond(conn, header: header, body: Data(body.prefix(need)))
            } else if error == nil && !done {
                self.read(conn, buf)
            } else {
                conn.cancel()
            }
        }
    }

    private func respond(conn: NWConnection, header: String, body: Data) {
        self.set { self.served += 1 }
        let request = header.split(separator: "\r\n", omittingEmptySubsequences: false).first.map(String.init) ?? ""
        let field = request.split(separator: " ")
        let method = field.first.map(String.init) ?? ""
        var path = field.count > 1 ? String(field[1]) : "/"
        if let q = path.firstIndex(of: "?") { path = String(path[..<q]) }
        let token = cookie("rg", header)

        switch (method, path) {
        case ("GET", "/"):
            send(conn, 200, "text/html; charset=utf-8", Data(Self.page.utf8))
        case ("GET", "/status"):
            send(conn, 200, "application/json", json(["name": name, "served": served, "signedIn": tokens.count]))
        case ("POST", "/unlock"):
            let pw = form("password", body)
            if !pw.isEmpty, Vault.verifyHost(pw) {
                let tok = Self.randomHex(16)
                tokens.insert(tok)
                set { self.signedIn = self.tokens.count }
                send(conn, 200, "application/json", json(["ok": true]),
                     cookie: "rg=\(tok); HttpOnly; SameSite=Strict; Path=/; Max-Age=3600")
            } else {
                send(conn, 401, "application/json", json(["ok": false]))
            }
        case ("GET", "/board"):
            if let token, tokens.contains(token) {
                send(conn, 200, "application/json",
                     json(["name": name, "note": note, "scan": false, "remote": false]))
            } else {
                send(conn, 401, "application/json", json(["ok": false]))
            }
        default:
            send(conn, 404, "text/plain", Data("Not found".utf8))
        }
    }

    // MARK: - HTTP helpers

    private func send(_ conn: NWConnection, _ status: Int, _ type: String, _ body: Data, cookie: String? = nil) {
        var head = "HTTP/1.1 \(status) \(Self.reason[status] ?? "OK")\r\n"
        head += "Content-Type: \(type)\r\n"
        head += "Content-Length: \(body.count)\r\n"
        head += "Connection: close\r\n"
        head += "Cache-Control: no-store\r\n"
        head += "X-Content-Type-Options: nosniff\r\n"
        head += "Referrer-Policy: no-referrer\r\n"
        if let cookie { head += "Set-Cookie: \(cookie)\r\n" }
        head += "\r\n"
        var out = Data(head.utf8)
        out.append(body)
        conn.send(content: out, completion: .contentProcessed { _ in conn.cancel() })
    }

    private func contentLength(_ header: String) -> Int {
        for line in header.split(separator: "\r\n") where line.lowercased().hasPrefix("content-length:") {
            return max(0, min(1 << 20, Int(line.split(separator: ":")[1].trimmingCharacters(in: .whitespaces)) ?? 0))
        }
        return 0
    }

    private func cookie(_ key: String, _ header: String) -> String? {
        for line in header.split(separator: "\r\n") where line.lowercased().hasPrefix("cookie:") {
            for pair in line.dropFirst(7).split(separator: ";") {
                let kv = pair.split(separator: "=", maxSplits: 1)
                if kv.count == 2, kv[0].trimmingCharacters(in: .whitespaces) == key {
                    return kv[1].trimmingCharacters(in: .whitespaces)
                }
            }
        }
        return nil
    }

    private func form(_ key: String, _ body: Data) -> String {
        for pair in String(decoding: body, as: UTF8.self).split(separator: "&") {
            let kv = pair.split(separator: "=", maxSplits: 1)
            if kv.count == 2, kv[0] == Substring(key) {
                return kv[1].removingPercentEncoding?.replacingOccurrences(of: "+", with: " ") ?? ""
            }
        }
        return ""
    }

    private func json(_ dict: [String: Any]) -> Data {
        (try? JSONSerialization.data(withJSONObject: dict)) ?? Data("{}".utf8)
    }

    private func set(_ block: @escaping () -> Void) { DispatchQueue.main.async(execute: block) }

    static func randomHex(_ bytes: Int) -> String {
        (0..<bytes).map { _ in String(format: "%02x", UInt8.random(in: 0...255)) }.joined()
    }

    private static let reason = [200: "OK", 401: "Unauthorized", 404: "Not Found"]

    /// The IPv4 address of the Wi-Fi interface, so the operator can tell visitors where to connect.
    static func wifiAddress() -> String? {
        var head: UnsafeMutablePointer<ifaddrs>?
        guard getifaddrs(&head) == 0, let first = head else { return nil }
        defer { freeifaddrs(head) }
        var found: String?
        var ptr: UnsafeMutablePointer<ifaddrs>? = first
        while let cur = ptr {
            let flags = Int32(cur.pointee.ifa_flags)
            let addr = cur.pointee.ifa_addr
            if let addr, addr.pointee.sa_family == UInt8(AF_INET),
               (flags & IFF_UP) == IFF_UP, (flags & IFF_LOOPBACK) == 0 {
                let iface = String(cString: cur.pointee.ifa_name)
                if iface == "en0" {
                    var host = [CChar](repeating: 0, count: Int(NI_MAXHOST))
                    if getnameinfo(addr, socklen_t(addr.pointee.sa_len), &host, socklen_t(host.count),
                                   nil, 0, NI_NUMERICHOST) == 0 {
                        found = String(cString: host)
                    }
                }
            }
            ptr = cur.pointee.ifa_next
        }
        return found
    }

    /// The page other devices load. Self-contained; the note is set with textContent, never as HTML.
    static let page = """
    <!doctype html><html lang="en"><head><meta charset="utf-8">
    <meta name="viewport" content="width=device-width, initial-scale=1">
    <title>Robot Guard host</title>
    <style>
    :root { color-scheme: dark; }
    * { box-sizing: border-box; }
    body { margin: 0; font: 16px/1.5 -apple-system, system-ui, sans-serif; background: #16191a; color: #f3f1ec; }
    main { max-width: 640px; margin: 0 auto; padding: 32px 20px 64px; }
    h1 { font-size: 26px; margin: 0 0 4px; }
    .sub { color: #9aa0a6; margin: 0 0 24px; }
    .card { background: #1e2224; border: 1px solid #2c3133; border-radius: 14px; padding: 18px; margin: 14px 0; }
    .warn { border-color: #6b5a2a; background: #241f12; }
    label { display: block; font-size: 14px; color: #9aa0a6; margin-bottom: 6px; }
    input { width: 100%; padding: 12px; border-radius: 10px; border: 1px solid #2c3133; background: #121516; color: #f3f1ec; font-size: 16px; }
    button { margin-top: 12px; width: 100%; padding: 12px; border: 0; border-radius: 10px; background: #c8a86a; color: #16191a; font-size: 16px; font-weight: 600; }
    .note { white-space: pre-wrap; word-break: break-word; }
    .muted { color: #9aa0a6; font-size: 14px; }
    .row { display: flex; gap: 14px; }
    .row > div { flex: 1; }
    .n { font-size: 24px; font-weight: 700; }
    ul { margin: 6px 0 0; padding-left: 20px; } li { margin: 4px 0; }
    </style></head><body><main>
    <h1>Robot Guard</h1>
    <p class="sub" id="who">hosted from an iPad</p>
    <div class="card warn">
      <b>What this host can and cannot do</b>
      <ul class="muted">
        <li>It is online only while the iPad app is open and awake.</li>
        <li>It shares this page over your local network (plain HTTP).</li>
        <li>It cannot scan the network or control other computers. Run server.py on a computer for that.</li>
      </ul>
    </div>
    <div class="card"><div class="row">
      <div><label>Requests served</label><div class="n" id="served">0</div></div>
      <div><label>Signed in</label><div class="n" id="in">0</div></div>
    </div></div>
    <div class="card" id="gate">
      <label for="pw">Host password</label>
      <input id="pw" type="password" autocomplete="off" autocapitalize="off">
      <button id="go">Sign in</button>
      <p class="muted" id="msg"></p>
    </div>
    <div class="card" id="boardcard" hidden>
      <label>Note from the host</label>
      <div class="note" id="note"></div>
    </div>
    <script>
    const $ = s => document.getElementById(s);
    async function status() {
      try {
        const r = await fetch("/status", { cache: "no-store" });
        const s = await r.json();
        $("who").textContent = "hosted from " + s.name;
        $("served").textContent = s.served;
        $("in").textContent = s.signedIn;
      } catch (e) {}
    }
    async function board() {
      try {
        const r = await fetch("/board", { cache: "no-store" });
        if (!r.ok) return false;
        const b = await r.json();
        $("note").textContent = b.note || "The host has not left a note.";
        $("gate").hidden = true;
        $("boardcard").hidden = false;
        return true;
      } catch (e) { return false; }
    }
    $("go").addEventListener("click", async () => {
      $("msg").textContent = "";
      const body = "password=" + encodeURIComponent($("pw").value);
      const r = await fetch("/unlock", { method: "POST", body, headers: { "Content-Type": "application/x-www-form-urlencoded" } });
      if (r.ok) { $("pw").value = ""; board(); }
      else { $("msg").textContent = "Wrong password."; }
    });
    status(); board();
    setInterval(status, 4000);
    </script>
    </main></body></html>
    """
}

/// The iPad's own screen for running host mode.
struct HostView: View {
    @ObservedObject var lan: LanServer
    let back: () -> Void

    @State private var password = ""
    @State private var confirm = ""
    @State private var note = ""
    @State private var portText = "8080"

    private var address: String {
        let host = LanServer.wifiAddress() ?? "your-ipad-name.local"
        return "http://\(host):\(lan.port)"
    }

    var body: some View {
        NavigationStack {
            Form {
                Section {
                    Label("Host mode runs only while this app is open and the screen is awake. It cannot scan the network or reach other computers — those need server.py on a computer.",
                          systemImage: "exclamationmark.triangle")
                        .font(.footnote)
                        .foregroundStyle(.secondary)
                }

                if !lan.hasPassword {
                    Section {
                        SecureField("Host password", text: $password)
                        SecureField("Repeat password", text: $confirm)
                        Button("Set password") {
                            Vault.setHostPassword(password)
                            password = ""; confirm = ""
                        }
                        .disabled(password.count < 4 || password != confirm)
                    } header: {
                        Text("Set a host password")
                    } footer: {
                        Text("Visitors on your network enter this to see your note. At least 4 characters.")
                    }
                } else {
                    Section {
                        TextField("Port", text: $portText)
                            .keyboardType(.numberPad)
                            .onChange(of: portText) { _, v in
                                if let p = UInt16(v), p >= 1024 { lan.port = p }
                            }
                            .disabled(lan.running)
                        Toggle("Host on this network", isOn: Binding(
                            get: { lan.running },
                            set: { on in on ? lan.start() : lan.stop() }))
                    } header: {
                        Text(lan.running ? "On" : "Off")
                    } footer: {
                        if lan.running {
                            Text("Open this on another device on the same Wi-Fi:\n\(address)")
                                .font(.system(.footnote, design: .monospaced))
                        } else if !lan.lastError.isEmpty {
                            Text(lan.lastError).foregroundStyle(.red)
                        } else {
                            Text("Turn this on to serve the page. Leaving the app stops it.")
                        }
                    }

                    if lan.running {
                        Section("Visitors") {
                            LabeledContent("Requests served", value: "\(lan.served)")
                            LabeledContent("Signed in", value: "\(lan.signedIn)")
                        }
                    }

                    Section {
                        TextField("A note for visitors", text: $note, axis: .vertical)
                            .lineLimit(2...6)
                            .onChange(of: note) { _, v in lan.setNote(v) }
                    } header: {
                        Text("Shared note")
                    } footer: {
                        Text("Shown to visitors after they enter the password.")
                    }

                    Section {
                        Button("Change host password", role: .destructive) {
                            Vault.clearHostPassword()
                            lan.stop()
                        }
                    }
                }
            }
            .navigationTitle("Host from iPad")
            .navigationBarTitleDisplayMode(.inline)
            .toolbar {
                ToolbarItem(placement: .cancellationAction) {
                    Button("Back") { lan.stop(); back() }
                }
            }
            .onAppear { portText = String(lan.port) }
        }
    }
}
