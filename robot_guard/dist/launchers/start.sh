#!/bin/bash
# Linux / macOS: run the Robot Guard server from a terminal. Pass --demo to preview with a fake network.
cd "$(dirname "$0")/app" || { echo "Could not find the app folder next to this launcher."; exit 1; }
if ! command -v python3 >/dev/null 2>&1; then
  echo "Python 3 is required. Install it with your package manager (for example: sudo apt install python3)."
  exit 1
fi
exec python3 server.py "$@"
