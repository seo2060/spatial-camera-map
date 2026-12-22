import CryptoKit
import Foundation
import LocalAuthentication
import Security

/// The one server this app talks to. `pin` is the SHA-256 of its certificate.
struct Server: Codable, Hashable {
    var host: String
    var pin: String

    var grouped: String {
        stride(from: 0, to: pin.count, by: 4).map { i -> String in
            let a = pin.index(pin.startIndex, offsetBy: i)
            let b = pin.index(a, offsetBy: 4, limitedBy: pin.endIndex) ?? pin.endIndex
            return String(pin[a..<b])
        }.joined(separator: " ")
    }
}

enum VaultError: LocalizedError {
    case message(String)
    var errorDescription: String? {
        switch self { case .message(let text): return text }
    }
}

/// Keychain storage and the Secure Enclave key.
/// The private key is created in the Secure Enclave, cannot be exported, and each use needs Face ID, Touch ID or the passcode.
enum Vault {
    static var server: Server? {
        get { load("server").flatMap { try? JSONDecoder().decode(Server.self, from: $0) } }
        set { save("server", newValue.flatMap { try? JSONEncoder().encode($0) }) }
    }

    static var pad: String? {
        get { load("pad").flatMap { String(data: $0, encoding: .utf8) } }
        set { save("pad", newValue.map { Data($0.utf8) }) }
    }

    static func reset() {
        server = nil
        pad = nil
        save("key", nil)
    }

    // MARK: - Host mode password (salt + slow SHA-256 hash, device-only Keychain)

    static var hostAuth: Data? {
        get { load("hostauth") }
        set { save("hostauth", newValue) }
    }

    static func setHostPassword(_ pw: String) {
        let salt = Data((0..<16).map { _ in UInt8.random(in: 0...255) })
        hostAuth = salt + slowHash(pw, salt)
    }

    static func clearHostPassword() { hostAuth = nil }

    static func verifyHost(_ pw: String) -> Bool {
        guard let d = hostAuth, d.count == 48 else { return false }
        return constantEqual(slowHash(pw, Data(d.prefix(16))), Data(d.suffix(32)))
    }

    private static func slowHash(_ pw: String, _ salt: Data) -> Data {
        var d = salt + Data(pw.utf8)
        for _ in 0..<100_000 { d = Data(SHA256.hash(data: d)) }
        return d
    }

    private static func constantEqual(_ a: Data, _ b: Data) -> Bool {
        guard a.count == b.count else { return false }
        var r: UInt8 = 0
        for i in 0..<a.count { r |= a[a.startIndex + i] ^ b[b.startIndex + i] }
        return r == 0
    }

    /// Creates a new key and returns the public half (DER, base64).
    static func newKey() throws -> String {
        guard SecureEnclave.isAvailable else { throw VaultError.message("This device has no Secure Enclave.") }
        var problem: Unmanaged<CFError>?
        guard let access = SecAccessControlCreateWithFlags(nil, kSecAttrAccessibleWhenPasscodeSetThisDeviceOnly,
                                                           [.privateKeyUsage, .userPresence], &problem) else {
            throw VaultError.message("Set a passcode on this iPad first.")
        }
        let key = try SecureEnclave.P256.Signing.PrivateKey(accessControl: access)
        save("key", key.dataRepresentation)
        return key.publicKey.derRepresentation.base64EncodedString()
    }

    /// Blocks while Face ID is on screen, so call it off the main thread.
    static func sign(_ text: String, reason: String) throws -> String {
        guard let data = load("key") else { throw VaultError.message("This iPad is not paired.") }
        let context = LAContext()
        context.localizedReason = reason
        let key = try SecureEnclave.P256.Signing.PrivateKey(dataRepresentation: data, authenticationContext: context)
        return try key.signature(for: Data(text.utf8)).derRepresentation.base64EncodedString()
    }

    private static func query(_ name: String) -> [String: Any] {
        [kSecClass as String: kSecClassGenericPassword,
         kSecAttrService as String: "robot-guard",
         kSecAttrAccount as String: name]
    }

    private static func load(_ name: String) -> Data? {
        var q = query(name)
        q[kSecReturnData as String] = true
        var out: CFTypeRef?
        return SecItemCopyMatching(q as CFDictionary, &out) == errSecSuccess ? out as? Data : nil
    }

    private static func save(_ name: String, _ data: Data?) {
        SecItemDelete(query(name) as CFDictionary)
        guard let data else { return }
        var q = query(name)
        q[kSecValueData as String] = data
        q[kSecAttrAccessible as String] = kSecAttrAccessibleWhenUnlockedThisDeviceOnly
        SecItemAdd(q as CFDictionary, nil)
    }
}

func certificatePin(_ trust: SecTrust) -> String? {
    guard let chain = SecTrustCopyCertificateChain(trust) as? [SecCertificate], let leaf = chain.first else { return nil }
    return SHA256.hash(data: SecCertificateCopyData(leaf) as Data).map { String(format: "%02X", $0) }.joined()
}

/// Reads the server's certificate and hangs up before sending anything.
final class CertificateReader: NSObject, URLSessionDelegate {
    private var pin: String?

    static func read(_ url: URL) async -> String? {
        let reader = CertificateReader()
        let config = URLSessionConfiguration.ephemeral
        config.timeoutIntervalForRequest = 8
        let session = URLSession(configuration: config, delegate: reader, delegateQueue: nil)
        _ = try? await session.data(from: url)
        session.invalidateAndCancel()
        return reader.pin
    }

    func urlSession(_ session: URLSession, didReceive challenge: URLAuthenticationChallenge,
                    completionHandler: @escaping (URLSession.AuthChallengeDisposition, URLCredential?) -> Void) {
        pin = challenge.protectionSpace.serverTrust.flatMap(certificatePin)
        completionHandler(.cancelAuthenticationChallenge, nil)
    }
}
