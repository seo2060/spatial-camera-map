import SwiftUI

@main
struct RobotGuardApp: App {
    @Environment(\.scenePhase) private var phase
    @State private var server = Vault.server
    @State private var hosting = false
    @StateObject private var lan = LanServer()

    var body: some Scene {
        WindowGroup {
            ZStack {
                if let server {
                    Console(server: server) {
                        Vault.reset()
                        self.server = nil
                    }
                    .id(server)
                } else if hosting {
                    HostView(lan: lan) { hosting = false }
                } else {
                    Connect(host: { hosting = true }) { new in
                        Vault.server = new
                        server = new
                    }
                }
                // Hides the screen in the app switcher
                if phase != .active { Cover() }
            }
            .preferredColorScheme(.dark)
            // Host mode is foreground-only: stop serving the moment the app leaves the screen.
            .onChange(of: phase) { _, now in
                if now != .active { lan.stop() }
            }
        }
    }
}

struct Cover: View {
    var body: some View {
        ZStack {
            Color(red: 0.086, green: 0.098, blue: 0.102).ignoresSafeArea()
            Text("Robot Guard").font(.title2.weight(.semibold))
        }
    }
}

/// First run: choose the server and compare its certificate fingerprint with the server's screen.
struct Connect: View {
    var host: () -> Void = {}
    let done: (Server) -> Void
    @State private var address = ""
    @State private var found: Server?
    @State private var error = ""
    @State private var busy = false

    var body: some View {
        Form {
            Section {
                TextField("my-computer.local:8443", text: $address)
                    .textInputAutocapitalization(.never)
                    .autocorrectionDisabled()
                    .keyboardType(.URL)
                    .onChange(of: address) { found = nil }
                Button(busy ? "Connecting…" : "Connect") { Task { await look() } }
                    .disabled(busy || address.isEmpty)
            } header: {
                Text("Server address")
            } footer: {
                Text(error.isEmpty ? "Start server.py on a computer on this Wi-Fi. It prints the address and a fingerprint." : error)
                    .foregroundStyle(error.isEmpty ? Color.secondary : Color.red)
            }
            if let found {
                Section {
                    Text(found.grouped).font(.system(.body, design: .monospaced))
                    Button("They match, use this server") { done(found) }
                    Button("They are different", role: .destructive) {
                        self.found = nil
                        error = "Do not connect. Something else is answering at this address."
                    }
                } header: {
                    Text("Compare with the server's screen")
                }
            }
            Section {
                Button("Host from this iPad instead") { host() }
            } footer: {
                Text("No computer server yet? This iPad can serve a page to other devices on this Wi-Fi while the app is open. It cannot scan the network or control other computers.")
            }
        }
    }

    private func look() async {
        busy = true
        error = ""
        defer { busy = false }
        var host = address.trimmingCharacters(in: .whitespaces).lowercased()
        if host.hasPrefix("https://") { host.removeFirst(8) }
        while host.hasSuffix("/") { host.removeLast() }
        if !host.contains(":") { host += ":8443" }
        guard let url = URL(string: "https://" + host), url.host != nil, url.port != nil, url.path.isEmpty else {
            error = "Enter an address such as my-computer.local:8443."
            return
        }
        if let pin = await CertificateReader.read(url) {
            found = Server(host: host, pin: pin)
        } else {
            error = "No answer. Check that the server is running, and that Local Network is on for this app in Settings."
        }
    }
}
