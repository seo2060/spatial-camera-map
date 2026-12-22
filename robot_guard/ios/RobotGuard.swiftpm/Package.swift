// swift-tools-version: 5.9
// Opens in Swift Playgrounds on iPad, or in Xcode on a Mac. No outside packages.
import PackageDescription
import AppleProductTypes

let package = Package(
    name: "Robot Guard",
    platforms: [.iOS("17.0")],
    products: [
        .iOSApplication(
            name: "Robot Guard",
            targets: ["AppModule"],
            displayVersion: "1.0",
            bundleVersion: "1",
            appIcon: .asset("AppIcon"),
            accentColor: .presetColor(.brown),
            supportedDeviceFamilies: [.pad, .phone],
            supportedInterfaceOrientations: [
                .portrait,
                .landscapeRight,
                .landscapeLeft,
                .portraitUpsideDown(.when(deviceFamilies: [.pad]))
            ],
            capabilities: [
                .localNetwork(purposeString: "Connects to your own Robot Guard server on this Wi-Fi, or hosts a page for other devices on it.", bonjourServiceTypes: []),
                .faceID(purposeString: "Unlocks Robot Guard and turns on admin access.")
            ],
            additionalInfoPlistContentFilePath: "Info.plist"
        )
    ],
    targets: [.executableTarget(name: "AppModule", path: ".")]
)
