#!/usr/bin/env python3
# web ground station: everything ground_station.py does, in ur browser instead
# of a tk window - same buttons, same ssh, plus live graphs (depth gauge,
# compass, depth chart) and it works on a phone/tablet too.
#
#   python3 web_station.py                 # http://127.0.0.1:8090
#   python3 web_station.py --host 0.0.0.0 --port 8090   # reach it from the wifi
#
# ACCESS MODEL (no web password, by design):
#   the page itself is open - anyone on the network can open it. The REAL gate
#   is the vehicle: every command goes over ssh with the PI's user/password,
#   which only the operator types (in the header, sent to the pi, never saved).
#   Until Connect succeeds, buttons do nothing. So the pi's own ssh password
#   is the single credential - there is no second password to leak, lose or
#   paste into a chat.
#   Still in place (they need no password and are invisible in the browser):
#   * /api/run is an ALLOWLIST: it only runs commands configured as buttons -
#     no arbitrary shell from the browser
#   * every POST needs a per-visitor CSRF token + matching Origin, so a
#     hijacked web page on ANOTHER site cannot drive ur sub from ur browser
#   * ssh host keys are pinned trust-on-first-use to ground_station/known_hosts
#     (or strictly refused with strict_hostkey = true in the settings)
#   * --tls-cert/--tls-key serve https (encrypts the ssh password on the wifi)
#
# try it with no pi at all: run `python3 fake_pi.py` first, then in the web
# page connect to host 127.0.0.1, port 2222, user pi, password demo.
#
# how it fits together: the browser talks to THIS server (rest + websocket);
# this server talks ssh/sftp to the pi (station_core.Ssh) and listens to the
# vehicle's udp telemetry, pushing everything to the page live. the browser
# never needs paramiko - any device with a browser is a ground station.
from __future__ import annotations

import argparse
import asyncio
import collections
import json
import os
import re
import secrets
import shlex
import socket
import ssl
import sys
import tempfile
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from urllib.parse import urlparse

from aiohttp import web, WSMsgType

import station_core as core

APP_DIR = os.path.dirname(os.path.abspath(__file__))
STATIC_DIR = os.path.join(APP_DIR, "static")
WEB_PORT_DEFAULT = 8090
SESSION_COOKIE = "gs_session"
SESSION_TTL = 12 * 3600          # s, sliding
DANGEROUS_TIMEOUT = 300          # cap for /api/run timeouts the page asks for
PARAM_NAME_RE = r"^[A-Z0-9_]{1,32}$"
PARAM_VALUE_RE = r"^-?[A-Za-z0-9_.,+]{1,32}$"

# the dashboard's own buttons (static/index.html TPL + its helpers). /api/run
# only accepts commands from here plus the user-configured buttons - the page
# can no longer run arbitrary shell commands. Mirrors index.html; keep in sync.
# The mission buttons start the AUTO-capable runners (--auto: depth zeroed and
# GO done by themselves inside tmux, so losing the ssh connection after
# launching changes nothing). ENTER / GO remain for the interactive backup
# runners (backup_run_*.py).
PAGE_RUN_ALLOWLIST = [
    {"label": "start ALL missions (full auto)",
     "cmd": 'tmux kill-session -t run 2>/dev/null; tmux new-session -d -s run "cd {DIR} && {PY} run_all.py"',
     "timeout": 60},
    {"label": "start qualification run (auto)",
     "cmd": 'tmux kill-session -t run 2>/dev/null; tmux new-session -d -s run "cd {DIR} && {PY} run_mission.py --auto"',
     "timeout": 60},
    {"label": "start task2 run (auto)",
     "cmd": 'tmux kill-session -t run 2>/dev/null; tmux new-session -d -s run "cd {DIR} && {PY} run_task2.py --auto"',
     "timeout": 60},
    {"label": "start task3 run (auto)",
     "cmd": 'tmux kill-session -t run 2>/dev/null; tmux new-session -d -s run "cd {DIR} && {PY} run_task3.py --auto"',
     "timeout": 60},
    {"label": "start task4 run (auto)",
     "cmd": 'tmux kill-session -t run 2>/dev/null; tmux new-session -d -s run "cd {DIR} && {PY} run_task4.py --auto"',
     "timeout": 60},
    {"label": "start backup qualification run (interactive)",
     "cmd": 'tmux kill-session -t run 2>/dev/null; tmux new-session -d -s run "cd {DIR} && {PY} backup_run_mission.py"',
     "timeout": 60},
    {"label": "ENTER (zero depth)", "cmd": "tmux send-keys -t run Enter", "timeout": 60},
    {"label": "send GO", "cmd": "tmux send-keys -t run -l GO; tmux send-keys -t run Enter", "timeout": 60},
    {"label": "Ctrl-C run", "cmd": "tmux send-keys -t run C-c", "timeout": 60},
    {"label": "kill tmux",
     "cmd": "tmux kill-session -t run 2>/dev/null; pkill -f run_all.py 2>/dev/null; "
            "pkill -f run_mission.py 2>/dev/null; pkill -f run_task2.py 2>/dev/null; "
            "pkill -f run_task3.py 2>/dev/null; pkill -f run_task4.py 2>/dev/null; true",
     "timeout": 60},
    {"label": "is it armed? (tmux capture)", "cmd": "tmux capture-pane -t run -p | tail -15", "timeout": 60},
    {"label": "remove kill file", "cmd": "rm -f /tmp/auv_kill", "timeout": 60},
    {"label": "ABORT (touch the kill file)", "cmd": "touch /tmp/auv_kill", "timeout": 60},
    {"label": "apply standard params (thruster outputs + gains)",
     "cmd": "{PY} tools/set_pixhawk_params.py --apply", "timeout": 300},
    {"label": "show pixhawk params (writes nothing)", "cmd": "{PY} tools/set_pixhawk_params.py",
     "timeout": 180},
    {"label": "wifi: active connections", "cmd": "nmcli -t -f NAME,DEVICE,TYPE con show --active",
     "timeout": 60},
    {"label": "list newest logs",
     "cmd": "ls -1t {DIR}/logs/*.log {DIR}/logs/*.csv 2>/dev/null | head -4", "timeout": 20},
]


def clamp(v, lo, hi):
    try:
        v = int(v)
    except (TypeError, ValueError):
        return lo
    return max(lo, min(hi, v))


class Station:
    """One web ground station: settings, ssh session, udp telemetry, watchers."""

    def __init__(self, settings_path=None):
        self.settings_path = settings_path
        self.st = core.load_settings(self.settings_path)
        # no web password: the pi's ssh credentials are the single gate (they
        # live in the header form, go to the pi, and are never saved). sessions
        # below are per-VISITOR (anonymous) and exist only to carry a CSRF
        # token so another website cannot drive ur sub from ur browser.
        self.sessions: dict[str, dict] = {}
        self.pi_password = ""       # memory only, like the tk one (never saved)
        self.sudo_password = ""     # memory only
        self.ssh = core.Ssh()
        self.pool = ThreadPoolExecutor(max_workers=4)
        self.console = collections.deque(maxlen=800)
        self.clients = set()        # websockets of open dashboards
        self.outq: asyncio.Queue | None = None   # outbound fan-out queue
        self.tel_listening = False
        self.tel_stop = threading.Event()
        self.tel_thread = None
        self.tel_last_t = None
        self.tel_port = int(self.st.get("telemetry_port") or 14555)
        self.watch_stop = threading.Event()
        self.watch_thread = None
        self.watch_path = ""
        self.tls_on = False

    # ------------------------------------------------------------- access
    def session_of(self, request):
        sid = request.cookies.get(SESSION_COOKIE, "")
        sess = self.sessions.get(sid)
        if sess is None or sess["expires"] < time.time():
            return None
        sess["expires"] = time.time() + SESSION_TTL      # sliding
        return sess

    def new_session(self):
        sid, csrf = secrets.token_urlsafe(24), secrets.token_urlsafe(24)
        sess = {"csrf": csrf, "expires": time.time() + SESSION_TTL}
        self.sessions[sid] = sess
        # drop expired sessions so the dict cannot grow forever
        dead = [k for k, s in self.sessions.items() if s["expires"] < time.time()]
        for k in dead:
            self.sessions.pop(k, None)
        return sid, sess

    # ------------------------------------------------------------- plumbing
    def attach_loop(self, loop):
        """Called once the aiohttp loop is up: threads push events through it."""
        self.loop = loop
        self.outq = asyncio.Queue(maxsize=2000)
        loop.create_task(self._fanout())

    def say(self, text, tag="info"):
        """A line for the console panel: keep it + push it to every page."""
        text = str(text).rstrip("\n")
        self.console.append({"tag": tag, "text": text, "t": round(time.time(), 1)})
        self.push({"kind": "console", "tag": tag, "text": text})

    def push(self, obj):
        if self.outq is None:
            return
        try:
            self.loop.call_soon_threadsafe(self.outq.put_nowait, obj)
        except RuntimeError:
            pass    # server shutting down

    async def _fanout(self):
        while True:
            obj = await self.outq.get()
            data = json.dumps(obj)
            dead = []
            for ws in list(self.clients):
                try:
                    await ws.send_str(data)
                except Exception:
                    dead.append(ws)
            for ws in dead:
                self.clients.discard(ws)

    def status(self):
        return {"ssh": self.ssh.is_up(),
                "tel": self.tel_listening,
                "tel_age": (round(time.time() - self.tel_last_t, 1)
                            if self.tel_last_t else None),
                "host": self.st.get("host", ""),
                "remote_dir": self.st.get("remote_dir", "")}

    def push_status(self):
        self.push({"kind": "status", **self.status()})

    def public_settings(self):
        """Settings the page may see: no passwords."""
        out = {k: v for k, v in self.st.items() if k not in ("sudo_password",)}
        out["default_buttons"] = core.DEFAULT_BUTTONS
        return out

    def expand(self, cmd):
        return (str(cmd).replace("{DIR}", self.st["remote_dir"])
                        .replace("{PY}", self.st["python"])
                        .replace("{URL}", self.st["pixhawk_url"])
                        .replace("{WIFI_IF}", self.st["wifi_if"]))

    async def ssh_call(self, fn, *args):
        """Run a blocking station_core.Ssh call in the thread pool."""
        return await asyncio.get_running_loop().run_in_executor(self.pool, fn, *args)

    # ------------------------------------------------------------ ssh jobs
    async def shell(self, cmd, timeout=60, sudo=False, cd=True, quiet=False):
        """The one runner every button ends up in (mirrors the tk shell_job)."""
        full = self.expand(cmd)
        if cd and full:
            full = f"cd {shlex.quote(self.st['remote_dir'])} && " + full
        if not quiet:
            self.say(f"$ {full}", "cmd")
        if not self.ssh.is_up():
            self.say("not connected. hit Connect first.", "err")
            return {"ok": False, "error": "not connected"}
        def do():
            if sudo:
                return core.format_result(*self.ssh.sudo_run(full, self.sudo_password, timeout))
            return core.format_result(*self.ssh.run(full, timeout))
        try:
            text = await self.ssh_call(do)
        except Exception as exc:
            text = f"{type(exc).__name__}: {exc}"
        self.say(text)
        return {"ok": True, "output": text}

    def _watch_loop(self):
        try:
            self.ssh.stream(f"tail -n 30 -F {shlex.quote(self.watch_path)}",
                            lambda line: self.say(line, "watch"), self.watch_stop)
            self.say("watch stopped.")
        except Exception as exc:
            self.say(f"watch failed: {type(exc).__name__}: {exc}", "err")

    # ------------------------------------------------------- telemetry udp
    def _tel_loop(self, port):
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind(("", port))
            sock.settimeout(0.5)
        except OSError as exc:
            self.say(f"telemetry: cannot listen on udp {port}: {exc}", "err")
            self.tel_listening = False
            self.push_status()
            return
        self.tel_listening = True
        self.push_status()
        self.say(f"telemetry: listening on udp {port}")
        while not self.tel_stop.is_set():
            try:
                data, _addr = sock.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError:
                break
            try:
                pkt = json.loads(data.decode())
            except (ValueError, UnicodeDecodeError):
                continue
            self.tel_last_t = time.time()
            self.push({"kind": "tel", "packet": pkt})
        sock.close()
        self.tel_listening = False
        self.push_status()
        self.say("telemetry: stopped listening")

    # ---------------------------------------------------------- websocket
    async def ws_handler(self, request):
        ws = web.WebSocketResponse(heartbeat=25)
        await ws.prepare(request)
        self.clients.add(ws)
        await ws.send_str(json.dumps({"kind": "hello",
                                      "settings": self.public_settings(),
                                      "status": self.status(),
                                      "console": list(self.console)}))
        try:
            async for _msg in ws:       # the page only listens; ignore input
                pass
        finally:
            self.clients.discard(ws)
        return ws


def make_app(station: Station | None = None) -> web.Application:
    st = station or Station()
    routes = web.RouteTableDef()

    # ------------------------------------------------------------ access
    def session_of(request):
        sid = request.cookies.get(SESSION_COOKIE, "")
        sess = st.sessions.get(sid)
        if sess is None or sess["expires"] < time.time():
            return None
        sess["expires"] = time.time() + SESSION_TTL      # sliding
        return sess

    @web.middleware
    async def access_middleware(request, handler):
        """No login: every visitor gets an anonymous session carrying a CSRF
        token (so other websites cannot POST into the sub from ur browser).
        The real gate is the pi's ssh credentials - nothing runs until Connect
        succeeds with them."""
        request["new_session_cookie"] = None
        path = request.path
        # these serve the page itself (or bootstrap the token) - always open.
        # a fresh browser visit gets its anonymous session here, so the page
        # has a CSRF token before its first POST.
        if not (path.startswith("/api/") or path == "/ws"):
            if session_of(request) is None:
                sid, _sess = st.new_session()
                request["new_session_cookie"] = sid
            resp = await handler(request)
            if request["new_session_cookie"]:
                resp.set_cookie(SESSION_COOKIE, request["new_session_cookie"],
                                httponly=True, samesite="Strict",
                                max_age=int(SESSION_TTL), path="/", secure=st.tls_on)
            return resp
        sess = session_of(request)
        if sess is None:
            sid, sess = st.new_session()
            request["session"] = sess
            resp = await handler(request)
            resp.set_cookie(SESSION_COOKIE, sid, httponly=True, samesite="Strict",
                            max_age=int(SESSION_TTL), path="/", secure=st.tls_on)
            return resp
        request["session"] = sess
        if request.method == "POST":
            origin = request.headers.get("Origin")
            if origin and urlparse(origin).netloc != request.host:
                return web.json_response({"ok": False, "error": "cross-origin request blocked"},
                                         status=403)
            csrf = request.headers.get("X-CSRF-Token", "")
            if not secrets.compare_digest(csrf, sess["csrf"]):
                return web.json_response({"ok": False, "error": "missing or bad CSRF token"},
                                         status=403)
        return await handler(request)

    @routes.get("/api/whoami")
    async def api_whoami(request):
        sess = request["session"]
        return web.json_response({"ok": True, "authed": True, "csrf": sess["csrf"]})

    @routes.get("/")
    async def index(request):
        return web.FileResponse(os.path.join(STATIC_DIR, "index.html"))

    @routes.get("/auth.js")
    async def auth_js(request):
        return web.FileResponse(os.path.join(STATIC_DIR, "auth.js"))

    @routes.get("/ws")
    async def ws_route(request):
        return await st.ws_handler(request)

    @routes.get("/api/status")
    async def api_status(request):
        return web.json_response({"ok": True, **st.status()})

    @routes.get("/api/settings")
    async def api_settings_get(request):
        return web.json_response({"ok": True, "settings": st.public_settings(),
                                  "status": st.status()})

    @routes.post("/api/settings")
    async def api_settings_set(request):
        b = await request.json()
        keys = ("host", "port", "user", "python", "remote_dir", "local_dir",
                "pixhawk_url", "wifi_if", "keyfile", "telemetry_port")
        for k in keys:
            if k in b and b[k] is not None:
                st.st[k] = b[k]
        if "sudo_password" in b:
            st.sudo_password = str(b["sudo_password"] or "")   # memory only, never saved
        if "buttons" in b:
            btns = b["buttons"]
            if not isinstance(btns, list) or not all(
                    isinstance(x, dict) and x.get("label") and x.get("cmd") for x in btns):
                return web.json_response({"ok": False, "error": "buttons must be a list of {label, cmd, timeout}"}, status=400)
            st.st["buttons"] = [{"label": str(x["label"]), "cmd": str(x["cmd"]),
                                 "timeout": int(x.get("timeout") or 60)} for x in btns]
        st.st["port"] = int(st.st.get("port") or 22)
        st.st["telemetry_port"] = int(st.st.get("telemetry_port") or 14555)
        core.save_settings(st.st, st.settings_path)
        st.say("settings saved.")
        return web.json_response({"ok": True, "settings": st.public_settings()})

    @routes.post("/api/connect")
    async def api_connect(request):
        b = await request.json()
        for k in ("host", "user", "remote_dir", "python", "pixhawk_url", "wifi_if", "keyfile"):
            if str(b.get(k, "") or "").strip():
                st.st[k] = str(b[k]).strip()
        if b.get("port"):
            st.st["port"] = clamp(b["port"], 1, 65535)
        pw = str(b.get("password") or "")
        key = str(st.st.get("keyfile") or "")
        if pw:
            st.pi_password = pw
        if not key and not st.pi_password:
            return web.json_response({"ok": False, "error": "no password and no keyfile set"}, status=400)
        host, port, user = st.st["host"], st.st["port"], st.st["user"]
        st.say(f"connecting to {user}@{host}:{port} ...")
        strict = bool(st.st.get("strict_hostkey"))
        def do():
            st.ssh.connect(host, port, user, st.pi_password, key,
                           strict_hostkey=strict, log=st.say)
            core.save_settings(st.st, st.settings_path)
            return f"{user}@{host} connected"
        try:
            msg = await st.ssh_call(do)
        except Exception as exc:
            st.say(f"connect failed: {type(exc).__name__}: {exc}", "err")
            st.push_status()
            return web.json_response({"ok": False, "error": f"{type(exc).__name__}: {exc}"}, status=400)
        st.say(msg)
        await st.shell("echo connected as $(whoami)@$(hostname); ls", quiet=False)
        st.push_status()
        return web.json_response({"ok": True, "message": msg})

    @routes.post("/api/disconnect")
    async def api_disconnect(request):
        st.watch_stop.set()
        st.tel_stop.set()
        st.ssh.disconnect()
        st.pi_password = ""
        st.say("disconnected.")
        st.push_status()
        return web.json_response({"ok": True})

    @routes.post("/api/run")
    async def api_run(request):
        b = await request.json()
        cmd = str(b.get("cmd") or "").strip()
        label = str(b.get("label") or "")
        timeout = clamp(b.get("timeout") or 60, 1, DANGEROUS_TIMEOUT)
        sudo = bool(b.get("sudo"))
        cd = b.get("cd", True)
        # allowlist only: the browser may run commands that exist as configured
        # buttons or are part of the dashboard itself, nothing else.
        btn = next((x for x in st.st.get("buttons", [])
                    if x.get("cmd", "").strip() == cmd
                    and (not label or x.get("label") == label)), None)
        if btn is None:
            btn = next((x for x in PAGE_RUN_ALLOWLIST if x["cmd"] == cmd), None)
        if btn is None:
            st.say(f"REFUSED (allowlist): {cmd[:80]!r} is not a configured button", "err")
            return web.json_response(
                {"ok": False,
                 "error": "command not on the button allowlist - add it as a button in "
                          "the settings tab first (the page can no longer run arbitrary "
                          "shell commands)"},
                status=403)
        return web.json_response(await st.shell(cmd, timeout=timeout or btn.get("timeout", 60),
                                                sudo=sudo, cd=cd))

    @routes.post("/api/power")
    async def api_power(request):
        b = await request.json()
        action = b.get("action")
        if action not in ("reboot", "poweroff"):
            return web.json_response({"ok": False, "error": "action must be reboot or poweroff"}, status=400)
        return web.json_response(await st.shell(f"systemctl {action} -i", timeout=25,
                                                sudo=bool(st.sudo_password)))

    @routes.post("/api/watch/start")
    async def api_watch_start(request):
        if not st.ssh.is_up():
            return web.json_response({"ok": False, "error": "not connected"}, status=400)
        st.watch_stop.set()
        if st.watch_thread and st.watch_thread.is_alive():
            st.watch_thread.join(timeout=2)
        code, out, _err = await st.ssh_call(
            st.ssh.run, f"ls -1t {shlex.quote(st.st['remote_dir'])}/logs/*.log 2>/dev/null | head -1", 15)
        path = out.strip().splitlines()[0] if out.strip() else ""
        if code != 0 or not path:
            st.say("no logs yet. start a run first.", "err")
            return web.json_response({"ok": False, "error": "no logs yet"}, status=400)
        st.watch_stop.clear()
        st.watch_path = path
        st.say(f"$ tail -n 30 -F {path}", "cmd")
        st.watch_thread = threading.Thread(target=st._watch_loop, daemon=True)
        st.watch_thread.start()
        return web.json_response({"ok": True, "path": path})

    @routes.post("/api/watch/stop")
    async def api_watch_stop(request):
        st.watch_stop.set()
        return web.json_response({"ok": True})

    @routes.post("/api/tel/start")
    async def api_tel_start(request):
        b = await request.json()
        if b.get("port"):
            st.tel_port = clamp(b["port"], 1, 65535)
            st.st["telemetry_port"] = st.tel_port
            core.save_settings(st.st, st.settings_path)
        if st.tel_thread and st.tel_thread.is_alive():
            st.tel_stop.set()
            st.tel_thread.join(timeout=2)
        st.tel_stop.clear()
        st.tel_thread = threading.Thread(target=st._tel_loop, args=(st.tel_port,), daemon=True)
        st.tel_thread.start()
        return web.json_response({"ok": True, "port": st.tel_port})

    @routes.post("/api/tel/stop")
    async def api_tel_stop(request):
        st.tel_stop.set()
        return web.json_response({"ok": True})

    # ------------------------------------------------------------- files
    @routes.post("/api/files/list")
    async def api_files_list(request):
        b = await request.json()
        path = str(b.get("path") or st.st["remote_dir"])
        try:
            entries = await st.ssh_call(st.ssh.list_dir, path)
        except Exception as exc:
            return web.json_response({"ok": False, "error": f"{type(exc).__name__}: {exc}"}, status=400)
        st.say(f"$ ls {path}")
        st.say("\n".join(("d " if e["dir"] else "- ") + e["name"] for e in entries) or "(empty)")
        return web.json_response({"ok": True, "path": path, "entries": entries})

    @routes.post("/api/files/read")
    async def api_files_read(request):
        b = await request.json()
        path = str(b.get("path") or "")
        if not path:
            return web.json_response({"ok": False, "error": "no path"}, status=400)
        try:
            text = await st.ssh_call(st.ssh.read_file, path)
        except Exception as exc:
            return web.json_response({"ok": False, "error": f"{type(exc).__name__}: {exc}"}, status=400)
        st.say(f"read {path} ({len(text)} chars)")
        return web.json_response({"ok": True, "path": path, "text": text})

    @routes.post("/api/files/write")
    async def api_files_write(request):
        b = await request.json()
        path, text = str(b.get("path") or ""), b.get("text")
        if not path or text is None:
            return web.json_response({"ok": False, "error": "need path and text"}, status=400)
        def do():
            bak = st.ssh.backup_file(path)
            st.ssh.write_file(path, text)
            return bak
        try:
            bak = await st.ssh_call(do)
        except Exception as exc:
            st.say(f"save failed: {type(exc).__name__}: {exc}", "err")
            return web.json_response({"ok": False, "error": f"{type(exc).__name__}: {exc}"}, status=400)
        st.say(f"saved {path} ({len(text)} chars)" + (f" (backup: {bak})" if bak else ""))
        return web.json_response({"ok": True, "backup": bak})

    @routes.post("/api/files/delete")
    async def api_files_delete(request):
        b = await request.json()
        path = str(b.get("path") or "")
        if not path or path == "/":
            return web.json_response({"ok": False, "error": "no file to delete"}, status=400)
        def do():
            st.ssh.sftp.remove(path)
            return path
        try:
            await st.ssh_call(do)
        except Exception as exc:
            return web.json_response({"ok": False, "error": f"{type(exc).__name__}: {exc}"}, status=400)
        st.say(f"deleted {path}")
        return web.json_response({"ok": True})

    @routes.post("/api/files/push")
    async def api_files_push(request):
        """multipart upload. one part named 'file' = single file push (gets a
        .bak backup). parts named by their repo-relative path = push whole
        folder (overwrites same-name files, like the tk 'push WHOLE repo')."""
        if not st.ssh.is_up():
            return web.json_response({"ok": False, "error": "not connected"}, status=400)
        tmpdir = tempfile.mkdtemp(prefix="webstation_upload_")
        single_target = ""
        uploads = []    # (relpath_or_None, local_tmp)
        try:
            reader = await request.multipart()
            while True:
                part = await reader.next()
                if part is None:
                    break
                if part.name == "path":
                    single_target = (await part.read()).decode(errors="replace").strip()
                    continue
                if part.filename is None:
                    continue
                rel = part.name if part.name != "file" else os.path.basename(part.filename)
                rel = rel.replace("\\", "/").lstrip("/")
                if rel.startswith(".."):
                    return web.json_response({"ok": False, "error": "bad path in upload"}, status=400)
                local = os.path.join(tmpdir, f"{len(uploads)}_")
                size = 0
                with open(local, "wb") as fh:
                    while True:
                        chunk = await part.read_chunk(65536)
                        if not chunk:
                            break
                        fh.write(chunk)
                        size += len(chunk)
                uploads.append((rel, local, size))
            if not uploads:
                return web.json_response({"ok": False, "error": "no files in upload"}, status=400)

            def do():
                notes = []
                if len(uploads) == 1 and single_target:
                    # one file picked by hand: target it exactly, keep a .bak
                    rel, local, _size = uploads[0]
                    remote = single_target
                    if remote.endswith("/"):
                        remote += os.path.basename(rel)
                    bak = st.ssh.backup_file(remote)
                    st.ssh.put(local, remote)
                    notes.append(f"pushed -> {remote}" + (f" (old one saved as {bak})" if bak else ""))
                else:
                    # whole folder: webkitdirectory sends one part per file,
                    # named by the path inside the picked folder
                    base = st.st["remote_dir"]
                    for rel, local, _size in uploads:
                        st.ssh.put(local, f"{base}/{rel}")
                    notes.append(f"pushed {len(uploads)} file(s) to {base}")
                return notes

            try:
                notes = await st.ssh_call(do)
            except Exception as exc:
                st.say(f"push failed: {type(exc).__name__}: {exc}", "err")
                return web.json_response({"ok": False, "error": f"{type(exc).__name__}: {exc}"}, status=400)
        finally:
            for _rel, local, _s in uploads:
                try:
                    os.unlink(local)
                except OSError:
                    pass
            try:
                os.rmdir(tmpdir)
            except OSError:
                pass
        for note in notes:
            st.say(note)
        return web.json_response({"ok": True, "count": len(uploads), "notes": notes})

    @routes.get("/api/files/pull")
    async def api_files_pull(request):
        path = request.query.get("path", "")
        if not path:
            return web.json_response({"ok": False, "error": "no path"}, status=400)
        if not st.ssh.is_up():
            return web.json_response({"ok": False, "error": "not connected"}, status=400)
        fd, local = tempfile.mkstemp(prefix="webstation_pull_")
        os.close(fd)
        try:
            await st.ssh_call(st.ssh.get, path, local)
            with open(local, "rb") as fh:
                body = fh.read()
        except Exception as exc:
            st.say(f"pull failed: {type(exc).__name__}: {exc}", "err")
            return web.json_response({"ok": False, "error": f"{type(exc).__name__}: {exc}"}, status=400)
        finally:
            try:
                os.unlink(local)
            except OSError:
                pass
        st.say(f"pulled {path} (your browser saves it)")
        resp = web.Response(body=body, content_type="application/octet-stream")
        resp.headers["Content-Disposition"] = f'attachment; filename="{os.path.basename(path)}"'
        return resp

    # ------------------------------------------------------------ config
    @routes.post("/api/config/load")
    async def api_config_load(request):
        b = await request.json()
        path = str(b.get("path") or f"{st.st['remote_dir']}/config.toml")
        try:
            text = await st.ssh_call(st.ssh.read_file, path)
        except Exception as exc:
            return web.json_response({"ok": False, "error": f"{type(exc).__name__}: {exc}"}, status=400)
        rows = [{"sec": sec, "key": key, "val": val, "orig": val}
                for sec, key, val, _ln in core.toml_rows(text)]
        st.say(f"loaded {len(rows)} values from {path}")
        return web.json_response({"ok": True, "path": path, "rows": rows})

    @routes.post("/api/config/save")
    async def api_config_save(request):
        b = await request.json()
        path = str(b.get("path") or "")
        rows = b.get("rows") or []
        if not path or not rows:
            return web.json_response({"ok": False, "error": "need path and rows"}, status=400)
        def do():
            return st.ssh.read_file(path)
        try:
            text = await st.ssh_call(do)
        except Exception as exc:
            return web.json_response({"ok": False, "error": f"{type(exc).__name__}: {exc}"}, status=400)
        errs, changed = [], 0
        for row in rows:
            sec, key = str(row.get("sec") or ""), str(row.get("key") or "")
            orig = str(row.get("orig", row.get("val", "")))
            new = str(row.get("val") or "").strip()
            if new == orig or new == orig.strip() or not key:
                continue
            text, err = core.set_toml_value(text, sec, key, new)
            if err:
                errs.append(err)
            else:
                changed += 1
        if errs:
            st.say("not saving, fix these first:\n" + "\n".join(errs), "err")
            return web.json_response({"ok": False, "errors": errs}, status=400)
        if not changed:
            st.say("nothing changed.")
            return web.json_response({"ok": True, "changed": 0})
        err = core.valid_toml(text)
        if err:
            st.say(f"edited file is not valid toml, not saving: {err}", "err")
            return web.json_response({"ok": False, "error": f"not valid toml: {err}"}, status=400)
        def do2():
            bak = st.ssh.backup_file(path)
            st.ssh.write_file(path, text)
            return bak
        try:
            bak = await st.ssh_call(do2)
        except Exception as exc:
            return web.json_response({"ok": False, "error": f"{type(exc).__name__}: {exc}"}, status=400)
        st.say(f"saved {changed} value(s) to {path}" + (f" (backup: {bak})" if bak else ""))
        return web.json_response({"ok": True, "changed": changed})

    # -------------------------------------------------------------- wifi
    @routes.post("/api/wifi/scan")
    async def api_wifi_scan(request):
        if not st.ssh.is_up():
            return web.json_response({"ok": False, "error": "not connected"}, status=400)
        st.say("$ nmcli -t -f IN-USE,SSID,SIGNAL,SECURITY dev wifi list")
        def do():
            return st.ssh.run("nmcli -t -f IN-USE,SSID,SIGNAL,SECURITY dev wifi list 2>&1", timeout=40)
        code, out, err = await st.ssh_call(do)
        st.say(core.format_result(code, out, err))
        nets = core.parse_nmcli(out) if (code == 0 and "unknown" not in err.lower()) else []
        return web.json_response({"ok": True, "nets": nets})

    @routes.post("/api/wifi/connect")
    async def api_wifi_connect(request):
        b = await request.json()
        ssid = str(b.get("ssid") or "").strip()
        pw = str(b.get("password") or "")
        if not ssid:
            return web.json_response({"ok": False, "error": "pick a network first"}, status=400)
        ifn = st.st["wifi_if"]
        inner = (f"nmcli dev wifi connect {shlex.quote(ssid)} "
                 + (f"password {shlex.quote(pw)} " if pw else "")
                 + f"ifname {shlex.quote(ifn)} 2>&1")
        cmd = (f"printf '%s\\n' {shlex.quote(inner)} > /tmp/wifi_cmd.sh && "
               f"nohup sh /tmp/wifi_cmd.sh >/tmp/wifi_switch.log 2>&1 & echo switching...")
        st.say(f"wifi: connecting the pi to {ssid!r}; ur ssh will drop, "
               "wait ~15 s and hit Connect again.")
        return web.json_response(await st.shell(cmd, sudo=bool(st.sudo_password), cd=False))

    # ----------------------------------------------------------- pixhawk
    @routes.post("/api/thruster/test")
    async def api_thruster_test(request):
        """One motor at 15% for 3 s. Replaces the old dynamic /api/run string;
        the motor number is validated and the command is fixed."""
        b = await request.json()
        try:
            n = int(b.get("motor"))
        except (TypeError, ValueError):
            n = 0
        if not 1 <= n <= 8:
            return web.json_response({"ok": False, "error": "motor must be 1..8"}, status=400)
        st.say(f"thruster test: motor {n} at 15% for 3 s (clear of the propellers!)")
        return web.json_response(await st.shell(
            f"{{PY}} tools/motor_test.py {n} --pct 15 --seconds 3 --confirm", timeout=30))

    @routes.post("/api/param/get")
    async def api_param_get(request):
        b = await request.json()
        name = str(b.get("name") or "").strip().upper()
        if not name or not re.fullmatch(PARAM_NAME_RE, name):
            return web.json_response({"ok": False, "error": "type a parameter name "
                                      "(letters/digits/underscore)"}, status=400)
        return web.json_response(await st.shell(f"{{PY}} tools/set_pixhawk_params.py --get {name}", timeout=30))

    @routes.post("/api/param/set")
    async def api_param_set(request):
        b = await request.json()
        name = str(b.get("name") or "").strip().upper()
        value = str(b.get("value") or "").strip()
        if not name or not value:
            return web.json_response({"ok": False, "error": "need NAME and VALUE"}, status=400)
        # both go into a shell line unquoted - strict allowlists for the chars
        if not re.fullmatch(PARAM_NAME_RE, name) or not re.fullmatch(PARAM_VALUE_RE, value):
            return web.json_response({"ok": False,
                                      "error": "NAME and VALUE must be plain ArduPilot "
                                               "parameter syntax (no shell characters)"}, status=400)
        return web.json_response(await st.shell(
            f"{{PY}} tools/set_pixhawk_params.py --set {name}={value} --apply", timeout=60))

    app = web.Application(client_max_size=1024 * 1024 * 1024,   # repo uploads
                          middlewares=[access_middleware])
    app.add_routes(routes)
    app["station"] = st

    async def on_start(app):
        st.attach_loop(asyncio.get_running_loop())

    app.on_startup.append(on_start)
    return app


def main():
    ap = argparse.ArgumentParser(description="bengal sub web ground station")
    ap.add_argument("--host", default="127.0.0.1",
                    help="bind address (default 127.0.0.1; 0.0.0.0 = whole lan)")
    ap.add_argument("--port", type=int, default=WEB_PORT_DEFAULT)
    ap.add_argument("--tls-cert", default=None, help="TLS cert.pem -> serve https")
    ap.add_argument("--tls-key", default=None, help="TLS key.pem -> serve https")
    a = ap.parse_args()

    st = Station()
    app = make_app(st)
    st.tls_on = bool(a.tls_cert and a.tls_key)

    url = f"http{'s' if st.tls_on else ''}://{a.host}:{a.port}"
    print(f"web ground station:  {url}")
    print("  same buttons as the tk ground station + live telemetry graphs.")
    print("  no web password: the gate is the pi's own ssh login (header form).")
    print("  try it with no pi: python3 fake_pi.py, then connect to")
    print("  127.0.0.1 port 2222 user pi password demo.")
    if a.host != "127.0.0.1":
        print()
        print("  NOTE: the page itself is open - anyone on this network can OPEN it,")
        print("  but buttons do nothing until Connect succeeds with the pi's ssh")
        print("  user + password (which only u type). Keep it to a wifi u control;")
        print("  prefer --tls-cert/--tls-key (https) so the ssh password is not sent")
        print("  in the clear over the wifi.")

    kwargs = {}
    if st.tls_on:
        kwargs["ssl_context"] = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        kwargs["ssl_context"].load_cert_chain(a.tls_cert, a.tls_key)
    web.run_app(app, host=a.host, port=a.port, print=None, **kwargs)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
