@echo off
REM Windows: double-click to start the Robot Guard server. Add --demo to preview with a fake network.
cd /d "%~dp0app"
set PY=
where python >nul 2>nul && set PY=python
if not defined PY (where py >nul 2>nul && set PY=py -3)
if not defined PY (
  echo Python 3 is required. Install it from https://www.python.org/downloads/ and run this again.
  pause
  exit /b 1
)
echo Starting Robot Guard. The first run asks you to set a password.
%PY% server.py %*
echo.
echo Robot Guard has stopped.
pause
