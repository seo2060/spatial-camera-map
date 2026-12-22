#!/bin/bash
# Double-click on a Mac to preview Robot Guard with a fake network. Nothing real is scanned.
cd "$(dirname "$0")/app" || { echo "Could not find the app folder next to this launcher."; read -r _; exit 1; }
if ! command -v python3 >/dev/null 2>&1; then
  echo "Python 3 is required. Install it from https://www.python.org/downloads/ and run this again."
  read -r _; exit 1
fi
echo "Starting the preview. Your browser will open at https://localhost:8443 (password: demo-password)."
echo "Your browser will warn about the certificate because it is self-signed. That is expected for the preview."
( sleep 4; open "https://localhost:8443" >/dev/null 2>&1 ) &
python3 server.py --demo "$@"
echo
echo "Preview stopped. You can close this window."
read -r _
