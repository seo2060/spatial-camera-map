#!/bin/bash
# Double-click this on a Mac to start the Robot Guard server. It opens in Terminal.
cd "$(dirname "$0")/app" || { echo "Could not find the app folder next to this launcher."; read -r _; exit 1; }
if ! command -v python3 >/dev/null 2>&1; then
  echo "Python 3 is required. Install it from https://www.python.org/downloads/ and run this again."
  read -r _; exit 1
fi
echo "Starting Robot Guard."
echo "The first run asks you to set a password. Then it prints the address to open on the iPad."
echo
python3 server.py "$@"
echo
echo "Robot Guard has stopped. You can close this window."
read -r _
