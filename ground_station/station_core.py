#!/usr/bin/env python3
# shared core for both ground stations: the ssh layer, settings and the toml
# helpers - no gui code in here, so the tk app and the web app import the same
# logic and a fix lands in both at once.
#   ground_station.py  tk window version (laptop with a desktop)
#   web_station.py     browser version (same buttons, graphs, any device)
import json
import os
import re
import shlex
import sys
import threading
import time

import paramiko

APP_DIR = os.path.dirname(os.path.abspath(__file__))
SETTINGS_FILE = os.path.join(APP_DIR, "ground_station_settings.json")

DEFAULT_BUTTONS = [
    {"label": "status", "cmd": "uptime; free -h; df -h /; (vcgencmd measure_temp 2>/dev/null || cat /sys/class/thermal/thermal_zone0/temp 2>/dev/null); hostname -I", "timeout": 30},
    {"label": "check pixhawk link (never arms)", "cmd": "timeout 15 {PY} tools/check_link.py --url {URL}", "timeout": 25},
    {"label": "check bar30", "cmd": "timeout 15 {PY} tools/check_bar30.py --bus 1", "timeout": 25},
    {"label": "show pixhawk params (writes nothing)", "cmd": "{PY} tools/set_pixhawk_params.py", "timeout": 180},
    {"label": "ip + wifi", "cmd": "hostname -I; nmcli -t -f NAME,DEVICE,TYPE con show --active 2>/dev/null || ip -4 addr"},
    {"label": "list logs", "cmd": "ls -1t logs | head -12"},
    {"label": "tail newest run log", "cmd": "tail -n 50 logs/$(ls -1t logs | grep -v task2 | grep '^run_.*\\.log$' | head -1)"},
    {"label": "tail newest task2 log", "cmd": "tail -n 50 logs/$(ls -1t logs | grep '^task2_.*\\.log$' | head -1)"},
    {"label": "last telemetry csv (head)", "cmd": "head -5 logs/$(ls -1t logs | grep '^.*\\.csv$' | head -1)"},
]

DEFAULTS = {
    "host": "192.168.1.10",       # chnge: ur pi ip
    "port": 22,
    "user": "pi",
    "python": ".venv/bin/python3",  # chnge: python on the pi (venv of the repo). plain python3 works too
    "remote_dir": "/home/pi/ARKOBHAINOOB",  # chnge: repo path on the pi, every button cds here first
    "local_dir": os.path.expanduser("~"),
    "pixhawk_url": "/dev/ttyACM0",
    "wifi_if": "wlan0",
    "keyfile": "",
    "sudo_password": "",
    "strict_hostkey": False,      # true = refuse ssh to hosts not in known_hosts yet
    "telemetry_port": 14555,      # udp port the vehicle broadcasts run status on ([telemetry] in config.toml)
    "buttons": DEFAULT_BUTTONS,
}


def load_settings(path=None):
    st = dict(DEFAULTS)
    st["buttons"] = [dict(b) for b in DEFAULT_BUTTONS]
    try:
        with open(path or SETTINGS_FILE) as fh:
            saved = json.load(fh)
        st.update({k: saved[k] for k in st if k in saved})
    except (OSError, ValueError):
        pass
    st["port"] = int(st.get("port") or 22)
    return st


def save_settings(st, path=None):
    # passwords never go to disk (sudo password included)
    out = {k: v for k, v in st.items() if k != "sudo_password"}
    try:
        with open(path or SETTINGS_FILE, "w") as fh:
            json.dump(out, fh, indent=2)
    except OSError as exc:
        print(f"could not save settings: {exc}", file=sys.stderr)


# ---------------------------------------------------------------- toml editing
def toml_rows(text):
    """[(section, key, value_str, line_no)] for every scalar 'key = value' line."""
    rows, section = [], ""
    for i, line in enumerate(text.splitlines()):
        s = line.strip()
        m = re.match(r"^\[([^\]]+)\]$", s)
        if m:
            section = m.group(1)
            continue
        if not s or s.startswith("#"):
            continue
        m = re.match(r"^([A-Za-z0-9_]+)\s*=\s*(.+?)\s*$", s)
        if m and "#" not in m.group(1):
            rows.append((section, m.group(1), m.group(2), i))
    return rows


def set_toml_value(text, section, key, new_value):
    """Swap the value on the key's line, keep any trailing comment. Returns (text, err)."""
    v = new_value.strip()
    try:
        try:
            import tomllib
        except ImportError:
            import tomli as tomllib
        tomllib.loads(f"x = {v}")
    except Exception:
        return text, f"{key}: {v!r} is not valid toml"
    lines = text.splitlines()
    target_section = ""
    for i, line in enumerate(lines):
        s = line.strip()
        m = re.match(r"^\[([^\]]+)\]$", s)
        if m:
            target_section = m.group(1)
            continue
        m = re.match(rf"^{re.escape(key)}\s*=\s*(.+?)\s*$", s)
        if m and target_section == section:
            raw = m.group(1)
            h = raw.find("  #")
            if h < 0:
                h = raw.find("\t#")
            # keep the original trailing comment, but only when the new value
            # does not bring one of its own (no doubled comments)
            comment = ("  " + raw[h:].strip()) if (h >= 0 and "#" not in v) else ""
            lines[i] = f"{key} = {v}{comment}"
            return "\n".join(lines) + ("\n" if text.endswith("\n") else ""), ""
    return text, f"{section}.{key} not found"


def valid_toml(text):
    try:
        try:
            import tomllib
        except ImportError:
            import tomli as tomllib
        tomllib.loads(text)
        return ""
    except Exception as exc:
        return str(exc)


def parse_nmcli(text):
    """nmcli -t -f IN-USE,SSID,SIGNAL,SECURITY dev wifi list -> list of dicts."""
    nets = []
    for line in text.splitlines():
        if not line.strip():
            continue
        parts = re.split(r"(?<!\\):", line.strip())
        parts = [p.replace("\\:", ":") for p in parts]
        while len(parts) < 4:
            parts.append("")
        nets.append({"in_use": parts[0] == "*",
                     "ssid": parts[1] or "(hidden)",
                     "signal": parts[2] or "?",
                     "security": parts[3] or "open"})
    return nets


# ---------------------------------------------------------------- ssh layer
KNOWN_HOSTS_FILE = os.path.join(APP_DIR, "known_hosts")


class TofuPolicy(paramiko.MissingHostKeyPolicy):
    """Trust on first use, pinned to ground_station/known_hosts.

    The old AutoAddPolicy() silently accepted ANY host key on EVERY connect,
    which is exactly what a man-in-the-middle wants. Now: the first connect
    pins the key to known_hosts (with a loud warning in the log), and every
    later connect verifies against it - paramiko refuses a mismatched key
    with BadHostKeyException. Set strict_hostkey = true in the settings to
    refuse even the first connect until the key was pinned on purpose.
    """

    def __init__(self, path=KNOWN_HOSTS_FILE, log=print):
        self.path = path
        self.log = log

    @staticmethod
    def _fingerprint(key):
        return ":".join(f"{b:02x}" for b in key.get_fingerprint())

    def missing_host_key(self, client, hostname, key):
        self.log("SSH: first connection to this host - PINNING its key (trust on first use):")
        self.log(f"SSH:   {hostname} {key.get_name()} fingerprint {self._fingerprint(key)}")
        self.log(f"SSH:   verify this fingerprint out of band, then it is pinned in {self.path}.")
        self.log("SSH:   future mismatches will be REFUSED. Set strict_hostkey = true in "
                 "the settings to refuse first connections entirely.")
        client._host_keys.add(hostname, key.get_name(), key)
        try:
            with open(self.path, "a") as fh:
                fh.write(f"{hostname} {key.get_name()} {key.get_base64()}\n")
            os.chmod(self.path, 0o600)
        except OSError as exc:
            self.log(f"SSH: could not write {self.path}: {exc} - the key is pinned "
                     "for THIS session only; it will be asked again next time.")


class Ssh:
    def __init__(self):
        self.client = None
        self.sftp = None
        self.lock = threading.RLock()

    def is_up(self):
        c = self.client
        if c is None:
            return False
        t = c.get_transport()
        return t is not None and t.is_active()

    def connect(self, host, port, user, password, keyfile, timeout=12,
                strict_hostkey=False, known_hosts_path=None, log=print):
        cl = paramiko.SSHClient()
        kh_path = known_hosts_path or KNOWN_HOSTS_FILE
        if os.path.exists(kh_path):
            cl.load_host_keys(kh_path)     # pinned keys are verified strictly
        if strict_hostkey:
            cl.set_missing_host_key_policy(paramiko.RejectPolicy())
        else:
            cl.set_missing_host_key_policy(TofuPolicy(kh_path, log=log))
        kw = dict(hostname=host, port=port, username=user, timeout=timeout,
                  banner_timeout=timeout, auth_timeout=timeout,
                  allow_agent=False, look_for_keys=False)
        if keyfile:
            kw["key_filename"] = os.path.expanduser(keyfile)
            kw["look_for_keys"] = True
        if password:
            kw["password"] = password
        cl.connect(**kw)
        with self.lock:
            old_c, old_s = self.client, self.sftp
            self.client, self.sftp = cl, cl.open_sftp()
        for x in (old_s, old_c):
            try:
                x.close()
            except Exception:
                pass
        return cl

    def disconnect(self):
        with self.lock:
            s, c = self.sftp, self.client
            self.sftp = self.client = None
        for x in (s, c):
            try:
                x.close()
            except Exception:
                pass

    def run(self, cmd, timeout=60):
        with self.lock:
            if not self.is_up():
                raise RuntimeError("ssh not connected")
            stdin, stdout, stderr = self.client.exec_command(cmd, timeout=timeout)
            out = stdout.read().decode(errors="replace")
            err = stderr.read().decode(errors="replace")
            code = stdout.channel.recv_exit_status()
        return code, out, err

    def sudo_run(self, cmd, sudo_pass, timeout=60):
        wrapped = f"sudo -S -p '' sh -c {shlex.quote(cmd)}"
        with self.lock:
            if not self.is_up():
                raise RuntimeError("ssh not connected")
            stdin, stdout, stderr = self.client.exec_command(wrapped, timeout=timeout)
            if sudo_pass:
                stdin.write(sudo_pass + "\n")
                stdin.flush()
            out = stdout.read().decode(errors="replace")
            err = stderr.read().decode(errors="replace")
            code = stdout.channel.recv_exit_status()
        if code != 0 and "password" in (err or "").lower():
            return code, out, err + "\n(sudo password wrong or not set in the settings tab)"
        return code, out, err

    def stream(self, cmd, on_line, stop_event):
        """Stream a long command's stdout line by line until stop_event is set."""
        with self.lock:
            if not self.is_up():
                raise RuntimeError("ssh not connected")
            transport = self.client.get_transport()
            chan = transport.open_session()
            chan.settimeout(5.0)
            chan.exec_command(cmd)
        buf = b""
        try:
            while not stop_event.is_set():
                if chan.recv_ready():
                    buf += chan.recv(8192)
                    while b"\n" in buf:
                        raw, buf = buf.split(b"\n", 1)
                        on_line(raw.decode(errors="replace").rstrip("\r"))
                elif chan.exit_status_ready():
                    while chan.recv_ready():
                        buf += chan.recv(8192)
                        while b"\n" in buf:
                            raw, buf = buf.split(b"\n", 1)
                            on_line(raw.decode(errors="replace").rstrip("\r"))
                    if buf:
                        on_line(buf.decode(errors="replace"))
                    break
                else:
                    time.sleep(0.15)
        finally:
            try:
                chan.close()
            except Exception:
                pass

    # sftp ------------------------------------------------------------------
    def mkdir_p(self, rpath):
        parts = rpath.strip("/").split("/")
        cur = ""
        for p in parts:
            cur += "/" + p
            try:
                self.sftp.stat(cur)
            except FileNotFoundError:
                try:
                    self.sftp.mkdir(cur)
                except OSError as exc:
                    raise RuntimeError(f"cannot create {cur}: {exc}")

    def put(self, local, remote):
        self.mkdir_p(os.path.dirname(remote))
        self.sftp.put(local, remote)

    def get(self, remote, local):
        self.sftp.get(remote, local)

    def read_file(self, remote):
        with self.sftp.open(remote, "r") as fh:
            return fh.read().decode(errors="replace")

    def write_file(self, remote, text):
        self.mkdir_p(os.path.dirname(remote))
        with self.sftp.open(remote, "w") as fh:
            fh.write(text)

    def backup_file(self, remote):
        bak = remote + ".bak"
        try:
            data = self.read_file(remote)
        except FileNotFoundError:
            return None
        with self.sftp.open(bak, "w") as fh:
            fh.write(data)
        return bak

    def list_dir(self, rpath):
        """[{name, dir, size}] sorted, dirs first (for the web file browser)."""
        try:
            import stat as stat_mod
            out = []
            for a in self.sftp.listdir_attr(rpath):
                out.append({"name": a.filename,
                            "dir": stat_mod.S_ISDIR(a.st_mode or 0),
                            "size": 0 if stat_mod.S_ISDIR(a.st_mode or 0) else (a.st_size or 0)})
            return sorted(out, key=lambda e: (not e["dir"], e["name"].lower()))
        except PermissionError:
            return sorted(self.sftp.listdir(rpath))

    def walk_upload(self, local_dir, remote_dir, skip=(".git", ".venv", "__pycache__", "logs", ".idea", ".vscode")):
        n = 0
        for root, dirs, files in os.walk(local_dir):
            dirs[:] = [d for d in dirs if d not in skip]
            rel = os.path.relpath(root, local_dir)
            rdir = remote_dir if rel == "." else f"{remote_dir}/{rel.replace(os.sep, '/')}"
            self.mkdir_p(rdir)
            for f in files:
                if f.endswith((".pyc", ".bak")) or f == "ground_station_settings.json":
                    continue
                self.sftp.put(os.path.join(root, f), f"{rdir}/{f}")
                n += 1
        return n


def format_result(code, out, err):
    s = f"(exit {code})"
    if out.strip():
        s += "\n" + out.rstrip()
    if err.strip():
        s += "\n[stderr] " + err.rstrip()
    return s
