#!/bin/bash
# Build RobotGuard-install.zip: the runnable program plus double-click launchers.
# Usage: dist/package.sh [output.zip]
set -e
dist="$(cd "$(dirname "$0")" && pwd)"
root="$(cd "$dist/.." && pwd)"          # the robot_guard program directory
out="${1:-$dist/RobotGuard-install.zip}"

work="$(mktemp -d)"
top="$work/Robot Guard"
mkdir -p "$top/app"

# Copy the program, leaving out caches, screenshots, the dist folder and the iPad source.
tar -C "$root" \
    --exclude='./dist' --exclude='./__pycache__' --exclude='./results' \
    --exclude='./ios' --exclude='*.pyc' \
    -cf - . | tar -C "$top/app" -xf -

# Launchers at the top level, next to app/.
cp "$dist/launchers/Start Robot Guard.command" "$top/"
cp "$dist/launchers/Preview (demo).command" "$top/"
cp "$dist/launchers/start.sh" "$top/"
cp "$dist/launchers/start.bat" "$top/"
cp "$dist/INSTALL.txt" "$top/"
cp "$dist/make_dmg.sh" "$top/"
chmod +x "$top"/*.command "$top/start.sh" "$top/make_dmg.sh"

rm -f "$out"
( cd "$work" && zip -r -q "$out" "Robot Guard" )
rm -rf "$work"
echo "Built $out"
