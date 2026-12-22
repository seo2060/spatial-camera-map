#!/bin/bash
# Build a signed Robot Guard .ipa. RUN THIS ON A MAC with Xcode installed.
# It cannot run on Linux or in this cloud session: Apple's compiler and signing are macOS-only.
#
# Usage:   ./build_ipa.sh <TEAM_ID>
#   TEAM_ID is your Apple Developer Team ID (Xcode > Settings > Accounts, or
#   developer.apple.com > Membership). A free Apple ID has one too.
#
# Honest limits of the result:
#   - A free account signs a "development" build that installs only on devices
#     registered to your account, and it expires after 7 days (re-run to renew).
#   - iOS has no "double-click to install" .ipa. Install the .ipa with Xcode
#     (Window > Devices and Simulators > drag the .ipa), or Apple Configurator.
#   - A paid account ($99/yr) is needed for TestFlight or ad-hoc distribution to
#     other people's devices.
set -euo pipefail

TEAM="${1:-}"
if [ -z "$TEAM" ]; then echo "Usage: ./build_ipa.sh <TEAM_ID>"; exit 1; fi
if ! command -v xcodebuild >/dev/null 2>&1; then echo "xcodebuild not found. Run this on macOS with Xcode."; exit 1; fi

here="$(cd "$(dirname "$0")" && pwd)"
pkg="$here/RobotGuard.swiftpm"
build="$here/build"
rm -rf "$build"; mkdir -p "$build"

# Fill the Team ID into the export options.
sed "s/YOUR_TEAM_ID/$TEAM/" "$here/ExportOptions.plist" > "$build/ExportOptions.plist"

echo "Archiving…"
xcodebuild -scheme "Robot Guard" \
    -project "$pkg" \
    -configuration Release \
    -destination "generic/platform=iOS" \
    -archivePath "$build/RobotGuard.xcarchive" \
    DEVELOPMENT_TEAM="$TEAM" \
    CODE_SIGN_STYLE=Automatic \
    -allowProvisioningUpdates \
    archive

echo "Exporting .ipa…"
xcodebuild -exportArchive \
    -archivePath "$build/RobotGuard.xcarchive" \
    -exportOptionsPlist "$build/ExportOptions.plist" \
    -exportPath "$build/ipa" \
    -allowProvisioningUpdates

echo
echo "Done. Your .ipa is in: $build/ipa/"
ls -1 "$build/ipa"
echo "Install it with Xcode > Window > Devices and Simulators (drag the .ipa onto your iPad)."
