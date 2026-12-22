"""Robot Guard as a desktop program: it opens in its own window, with no browser tabs, no address to
type, and no certificate warning.

It runs the server on 127.0.0.1 over plain HTTP (loopback never leaves this computer, and only this
computer can connect), so it needs no TLS certificate and no openssl. Then it opens the local page in
an app-mode window of Edge or Chrome (a plain window, no tabs or address bar). The iPad/LAN server
(server.py) is unchanged and still uses pinned HTTPS.

Build a stand-alone Windows .exe from this file with PyInstaller on Windows; see
.github/workflows/build-windows.yml. The built .exe needs no Python and no openssl.
"""
import os
import shutil
import subprocess
import sys
import tempfile
import threading

import netscan
import server
from store import Store


def _tk():
    import tkinter
    root = tkinter.Tk()
    root.withdraw()
    return tkinter, root


def ask_password(st):
    """First run only: ask for a password in a small window (no console needed)."""
    if st.s['pw']:
        return
    tkinter, root = _tk()
    from tkinter import messagebox, simpledialog
    try:
        while True:
            pw = simpledialog.askstring('Robot Guard', 'Create a password (12 characters or more):',
                                        show='*', parent=root)
            if pw is None:
                sys.exit(0)
            if pw != simpledialog.askstring('Robot Guard', 'Type the password again:', show='*', parent=root):
                messagebox.showwarning('Robot Guard', 'The passwords do not match. Try again.')
                continue
            try:
                st.set_password(pw)
                st.audit('Password set')
                return
            except ValueError as e:
                messagebox.showwarning('Robot Guard', str(e))
    finally:
        root.destroy()


def warn(msg):
    try:
        tkinter, root = _tk()
        from tkinter import messagebox
        messagebox.showwarning('Robot Guard', msg)
        root.destroy()
    except Exception:
        print(msg, file=sys.stderr)


def find_browser():
    """Edge or Chrome, for an app-mode window."""
    pf = os.environ.get('ProgramFiles', '')
    pfx = os.environ.get('ProgramFiles(x86)', '')
    la = os.environ.get('LOCALAPPDATA', '')
    for c in (os.path.join(pfx, 'Microsoft', 'Edge', 'Application', 'msedge.exe'),
              os.path.join(pf, 'Microsoft', 'Edge', 'Application', 'msedge.exe'),
              os.path.join(pf, 'Google', 'Chrome', 'Application', 'chrome.exe'),
              os.path.join(pfx, 'Google', 'Chrome', 'Application', 'chrome.exe'),
              os.path.join(la, 'Google', 'Chrome', 'Application', 'chrome.exe')):
        if c and os.path.exists(c):
            return c
    for name in ('msedge', 'google-chrome', 'chromium', 'chromium-browser', 'chrome'):
        p = shutil.which(name)
        if p:
            return p
    return None


def open_window(url):
    """Open the page as its own window and wait until it is closed. Returns False if no browser found."""
    browser = find_browser()
    if not browser:
        return False
    profile = tempfile.mkdtemp(prefix='robot_guard_app_')
    try:
        proc = subprocess.Popen([browser, f'--app={url}', '--window-size=1120,840',
                                 f'--user-data-dir={profile}', '--no-first-run', '--no-default-browser-check'])
        proc.wait()
    finally:
        shutil.rmtree(profile, ignore_errors=True)
    return True


def main():
    data = os.path.join(os.path.expanduser('~'), '.robot_guard')
    os.makedirs(data, exist_ok=True)
    st = Store(data)
    ask_password(st)

    try:
        scanner = netscan.Scanner()
        ok = netscan.is_private(scanner.ip)
    except Exception:
        scanner, ok = None, False
    if not ok:
        warn('This computer does not look like it is on a private network (home or dorm Wi-Fi), so '
             'scanning other devices may not work. Robot Guard will still open.')
        if scanner is None:
            scanner = netscan.DemoScanner()

    app = server.App(st, scanner)
    srv = server.build_local(app)
    url = f'http://127.0.0.1:{srv.server_address[1]}'
    threading.Thread(target=srv.serve_forever, daemon=True).start()

    try:
        if not open_window(url):
            import webbrowser
            warn('Opening Robot Guard in your browser. Keep this program running while you use it.\n\n' + url)
            webbrowser.open(url)
            threading.Event().wait()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            app.remote.stop_all('The app closed.')
        except Exception:
            pass
        srv.shutdown()


if __name__ == '__main__':
    main()
