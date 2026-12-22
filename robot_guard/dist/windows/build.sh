#!/bin/bash
# Build the Windows installer RobotGuardSetup.exe with NSIS (makensis). Runs on Linux or macOS.
# Usage: dist/windows/build.sh [output.exe]
set -e
win="$(cd "$(dirname "$0")" && pwd)"
root="$(cd "$win/../.." && pwd)"          # the robot_guard program directory
out="${1:-$win/RobotGuardSetup.exe}"

command -v makensis >/dev/null || { echo "makensis (NSIS) is required: apt-get install nsis"; exit 1; }

work="$(mktemp -d)"
mkdir -p "$work/app"

# Program files, leaving out caches, screenshots, the dist folder and the iPad source.
tar -C "$root" \
    --exclude='./dist' --exclude='./__pycache__' --exclude='./results' \
    --exclude='./ios' --exclude='*.pyc' \
    -cf - . | tar -C "$work/app" -xf -

# Launchers at the install root (they cd into app\).
cp "$win/../launchers/start.bat" "$work/Robot Guard.bat"
cp "$win/../INSTALL.txt" "$work/INSTALL.txt"
cat > "$work/Preview (demo).bat" <<'BAT'
@echo off
cd /d "%~dp0app"
set PY=
where py >nul 2>nul && set PY=py
if not defined PY (where python >nul 2>nul && set PY=python)
if not defined PY (
  echo Python 3 is required. Install it from https://www.python.org/downloads/ and run this again.
  pause
  exit /b 1
)
echo Starting the preview at https://localhost:8443 (password: demo-password).
start "" "https://localhost:8443"
%PY% server.py --demo
echo.
echo Preview stopped.
pause
BAT

# App icon from the 512px PNG (ImageMagick). Optional; the installer still builds without it.
if command -v convert >/dev/null; then
  convert "$root/web/icon-512.png" -define icon:auto-resize=256,128,64,48,32,16 "$work/app.ico" 2>/dev/null \
    || convert "$root/web/icon-512.png" -resize 256x256 "$work/app.ico" 2>/dev/null || :
fi
[ -f "$work/app.ico" ] || cp "$root/web/icon-512.png" "$work/app.ico"   # fallback so File succeeds

makensis -V2 -DAPPDIR="$work" -DOUT="$out" "$win/RobotGuard.nsi"
rm -rf "$work"
echo "Built $out"
