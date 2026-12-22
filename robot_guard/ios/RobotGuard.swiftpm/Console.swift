import SwiftUI
import WebKit

/// Shows the server's own interface, but only from the pinned server.
struct Console: View {
    let server: Server
    let forget: () -> Void
    @State private var problem: String?
    @State private var attempt = 0
    @State private var confirming = false

    var body: some View {
        WebConsole(server: server, problem: $problem)
            .id(attempt)
            .ignoresSafeArea()
            .overlay {
                if let problem {
                    ContentUnavailableView {
                        Label("Not connected", systemImage: "lock.trianglebadge.exclamationmark")
                    } description: {
                        Text(problem)
                    } actions: {
                        Button("Try again") {
                            self.problem = nil
                            attempt += 1
                        }
                        .buttonStyle(.borderedProminent)
                        Button("Use another server", role: .destructive) { confirming = true }
                    }
                    .background(Color(red: 0.086, green: 0.098, blue: 0.102))
                }
            }
            .confirmationDialog("Forget this server? You will need to pair this iPad again.", isPresented: $confirming, titleVisibility: .visible) {
                Button("Forget server", role: .destructive, action: forget)
            }
    }
}

struct WebConsole: UIViewRepresentable {
    let server: Server
    @Binding var problem: String?

    func makeCoordinator() -> Coordinator { Coordinator(server: server, problem: $problem) }

    func makeUIView(context: Context) -> WKWebView {
        let config = WKWebViewConfiguration()
        config.userContentController.addScriptMessageHandler(context.coordinator, contentWorld: .page, name: "robotGuard")
        let web = WKWebView(frame: .zero, configuration: config)
        web.navigationDelegate = context.coordinator
        web.scrollView.contentInsetAdjustmentBehavior = .never
        web.scrollView.bounces = false
        web.isOpaque = false
        web.backgroundColor = UIColor(red: 0.086, green: 0.098, blue: 0.102, alpha: 1)
        web.load(URLRequest(url: context.coordinator.home))
        return web
    }

    func updateUIView(_ view: WKWebView, context: Context) {}

    @MainActor
    final class Coordinator: NSObject, WKNavigationDelegate, WKScriptMessageHandlerWithReply {
        let server: Server
        let home: URL
        private var problem: Binding<String?>

        init(server: Server, problem: Binding<String?>) {
            self.server = server
            self.home = URL(string: "https://\(server.host)/")!
            self.problem = problem
        }

        private func isServer(_ host: String?, _ port: Int?) -> Bool {
            host?.lowercased() == home.host && port == home.port
        }

        // Accept exactly one certificate: the one compared when connecting.
        func webView(_ webView: WKWebView, respondTo challenge: URLAuthenticationChallenge) async
            -> (URLSession.AuthChallengeDisposition, URLCredential?) {
            let space = challenge.protectionSpace
            guard space.authenticationMethod == NSURLAuthenticationMethodServerTrust, let trust = space.serverTrust,
                  isServer(space.host, space.port), certificatePin(trust) == server.pin else {
                problem.wrappedValue = "The server's certificate changed. If you renewed it, choose Use another server and compare the new fingerprint. If not, something may be impersonating your server."
                return (.cancelAuthenticationChallenge, nil)
            }
            return (.useCredential, URLCredential(trust: trust))
        }

        // The app never opens any other site.
        func webView(_ webView: WKWebView, decidePolicyFor action: WKNavigationAction) async -> WKNavigationActionPolicy {
            let url = action.request.url
            return url?.scheme == "https" && isServer(url?.host, url?.port) ? .allow : .cancel
        }

        func webView(_ webView: WKWebView, didFailProvisionalNavigation navigation: WKNavigation!, withError error: Error) {
            if problem.wrappedValue == nil {
                problem.wrappedValue = "Cannot reach \(server.host). Check that the server is running and on the same Wi-Fi."
            }
        }

        // iPadOS may discard the page in the background. Reloading resumes from the saved page and draft.
        func webViewWebContentProcessDidTerminate(_ webView: WKWebView) {
            webView.load(URLRequest(url: home))
        }

        // Returns (reply, error) to the page.
        func userContentController(_ controller: WKUserContentController, didReceive message: WKScriptMessage) async -> (Any?, String?) {
            let origin = message.frameInfo.securityOrigin
            guard message.frameInfo.isMainFrame, origin.protocol == "https", isServer(origin.host, origin.port),
                  let body = message.body as? [String: Any], let op = body["op"] as? String else {
                return (nil, "Refused.")
            }
            switch op {
            case "info":
                return (["pad": Vault.pad ?? ""], nil)
            case "key":
                do {
                    return (["pub": try Vault.newKey(), "name": UIDevice.current.name], nil)
                } catch {
                    return (nil, error.localizedDescription)
                }
            case "paired":
                Vault.pad = body["id"] as? String
                return (true, nil)
            case "unpaired":
                Vault.pad = nil
                return (true, nil)
            case "sign":
                guard let purpose = body["purpose"] as? String, ["login", "admin"].contains(purpose),
                      let nonce = body["nonce"] as? String, nonce.count == 64, nonce.allSatisfy(\.isHexDigit) else {
                    return (nil, "Refused.")
                }
                // The host comes from the app, not the page, so a signature works on this server only.
                let text = "robot-guard\n\(purpose)\n\(server.host)\n\(nonce)"
                let reason = purpose == "admin" ? "Turn on admin access" : "Unlock Robot Guard"
                do {
                    return (try await Task.detached { try Vault.sign(text, reason: reason) }.value, nil)
                } catch {
                    return (nil, "Face ID did not finish. Try again or use the password.")
                }
            default:
                return (nil, "Refused.")
            }
        }
    }
}
