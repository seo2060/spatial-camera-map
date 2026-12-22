#!/bin/bash
# Run this ON A MAC to wrap the install folder into RobotGuard.dmg.
# A .dmg is a macOS disk image. It is not an iOS format and does not install on an iPad.
set -e
here="$(cd "$(dirname "$0")" && pwd)"
if ! command -v hdiutil >/dev/null 2>&1; then
  echo "hdiutil was not found. Run this on macOS."
  exit 1
fi
stage="$(mktemp -d)/Robot Guard"
mkdir -p "$stage"
cp -R "$here/app" "$stage/app"
for f in "Start Robot Guard.command" "Preview (demo).command" "start.sh" "start.bat" "INSTALL.txt"; do
  [ -e "$here/$f" ] && cp "$here/$f" "$stage/"
done
chmod +x "$stage"/*.command "$stage/start.sh" 2>/dev/null || true
out="$here/RobotGuard.dmg"
rm -f "$out"
hdiutil create -volname "Robot Guard" -srcfolder "$stage" -ov -format UDZO "$out"
echo "Built $out"
