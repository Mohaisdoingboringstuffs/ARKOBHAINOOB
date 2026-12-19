#!/usr/bin/env python3
# bengal sub ground station (tk window version). ssh gui: buttons run the
# commands, u dont type. the browser version lives in web_station.py; both
# share the ssh layer + settings + toml helpers in station_core.py.
# needs: pip install paramiko    (tkinter ships with python)
# try it without a pi: python3 fake_pi.py  (then connect to 127.0.0.1 user pi pass demo)
import json
import os
import queue
import shlex
import socket
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

from station_core import (DEFAULT_BUTTONS, Ssh, format_result, load_settings,
                          parse_nmcli, save_settings, set_toml_value,
                          toml_rows)

# ---------------------------------------------------------------- gui
class App:
    def __init__(self, root):
        self.root = root
        self.st = load_settings()
        self.ssh = Ssh()
        self.q = queue.Queue()
        self.watch_stop = threading.Event()
        self.cfg_rows = []          # (section, key, original_value, tk_var)
        root.title("BengalSub ground station")
        root.geometry("1080x760")
        self._build()
        self.root.after(80, self._poll)
        root.protocol("WM_DELETE_WINDOW", self._on_close)

    # --- plumbing ----------------------------------------------------------
    def out(self, text, tag="info"):
        self.console.configure(state="normal")
        self.console.insert("end", text.rstrip() + "\n", tag)
        self.console.see("end")
        self.console.configure(state="disabled")

    def _poll(self):
        if getattr(self, "tel_vars", None):
            last = getattr(self, "_tel_last_t", None)
            self.tel_vars["age"].set(f"{time.time() - last:.1f}" if last else "-")
        try:
            while True:
                kind, name, text = self.q.get_nowait()
                if kind == "line":
                    self.out(text)
                elif kind == "fn" and name == "wifi":
                    try:
                        nets = json.loads(text)
                    except ValueError:
                        continue
                    self.wifi_list.delete(0, "end")
                    for n in nets:
                        mark = "  *" if n["in_use"] else "   "
                        self.wifi_list.insert("end",
                                              f"{mark} {n['ssid']} | {n['signal']}% | {n['security']}")
                elif kind == "fn" and name == "telemetry":
                    self._on_tel_packet(text)
                else:
                    if kind == "fail" and name == "connect":
                        self._dot("#b00")
                    self.out(f"[{name}] {text}", "err" if kind == "fail" else "info")
        except queue.Empty:
            pass
        self.root.after(80, self._poll)

    def bg(self, fn, name):
        def wrap():
            try:
                result = fn()
                self.q.put(("done" if result else "info", name, result))
            except Exception as exc:
                self.q.put(("fail", name, f"{type(exc).__name__}: {exc}"))
        threading.Thread(target=wrap, daemon=True).start()

    def expand(self, cmd):
        return (cmd.replace("{DIR}", self.st["remote_dir"])
                   .replace("{PY}", self.st["python"])
                   .replace("{URL}", self.st["pixhawk_url"])
                   .replace("{WIFI_IF}", self.st["wifi_if"]))

    def need_ssh(self):
        if not self.ssh.is_up():
            self.out("not connected. hit Connect first.", "err")
            return False
        return True

    def sync_entries(self):
        self.st["host"] = self.v_host.get().strip()
        self.st["port"] = int(self.v_port.get() or 22)
        self.st["user"] = self.v_user.get().strip()
        self.st["python"] = self.v_py.get().strip()
        self.st["remote_dir"] = self.v_dir.get().strip()
        self.st["local_dir"] = self.v_local.get().strip()
        self.st["pixhawk_url"] = self.v_url.get().strip()
        self.st["wifi_if"] = self.v_wifi_if.get().strip()
        self.st["keyfile"] = self.v_key.get().strip()
        self.st["sudo_password"] = self.v_sudo.get()

    def shell_job(self, cmd, timeout=60, sudo=False, prefix=True):
        """Command runner used by every button: prints the cmd then its output."""
        full = self.expand(cmd)
        if prefix:
            full = f"cd {shlex.quote(self.st['remote_dir'])} && " + full
        self.out(f"$ {full}", "cmd")
        if not self.need_ssh():
            return ""
        def do():
            r = (self.ssh.sudo_run(full, self.st["sudo_password"], timeout) if sudo
                 else self.ssh.run(full, timeout))
            return format_result(*r)
        self.bg(do, "run")
        return ""

    # --- ui ----------------------------------------------------------------
    def _build(self):
        top = ttk.Frame(self.root, padding=6)
        top.pack(fill="x")
        ttk.Label(top, text="host").grid(row=0, column=0)
        self.v_host = tk.StringVar(value=self.st["host"])
        ttk.Entry(top, textvariable=self.v_host, width=16).grid(row=0, column=1)
        ttk.Label(top, text="port").grid(row=0, column=2)
        self.v_port = tk.StringVar(value=str(self.st["port"]))
        ttk.Entry(top, textvariable=self.v_port, width=5).grid(row=0, column=3)
        ttk.Label(top, text="user").grid(row=0, column=4)
        self.v_user = tk.StringVar(value=self.st["user"])
        ttk.Entry(top, textvariable=self.v_user, width=8).grid(row=0, column=5)
        ttk.Label(top, text="password").grid(row=0, column=6)
        self.v_pass = tk.StringVar()
        ttk.Entry(top, textvariable=self.v_pass, show="*", width=12).grid(row=0, column=7)
        self.b_conn = ttk.Button(top, text="Connect", command=self.connect_flow)
        self.b_conn.grid(row=0, column=8, padx=6)
        ttk.Button(top, text="Disconnect", command=self.disconnect).grid(row=0, column=9)
        self.v_dir = tk.StringVar(value=self.st["remote_dir"])
        ttk.Label(top, text="remote dir (all buttons cd here)").grid(row=1, column=0, columnspan=2, sticky="w")
        ttk.Entry(top, textvariable=self.v_dir, width=40).grid(row=1, column=2, columnspan=6, sticky="we")
        self.status_dot = tk.Canvas(top, width=14, height=14, highlightthickness=0)
        self.status_dot.grid(row=0, column=10, padx=4)
        self._dot("#b00")
        top.columnconfigure(7, weight=1)

        nb = ttk.Notebook(self.root)
        nb.pack(fill="both", expand=True, padx=6, pady=6)
        self.nb = nb
        self._tab_main(nb)
        self._tab_telemetry(nb)
        self._tab_files(nb)
        self._tab_config(nb)
        self._tab_thrusters(nb)
        self._tab_wifi(nb)
        self._tab_settings(nb)

        self.console = tk.Text(self.root, height=14, state="disabled", font=("TkFixedFont", 10))
        self.console.pack(fill="both", expand=True, padx=6, pady=(0, 6))
        self.console.tag_config("err", foreground="#c00")
        self.console.tag_config("cmd", foreground="#06c")

    def _dot(self, color):
        self.status_dot.delete("all")
        self.status_dot.create_oval(2, 2, 12, 12, fill=color, outline="")

    def _mk_btn(self, parent, label, cmd, timeout=60, sudo=False):
        b = ttk.Button(parent, text=label, command=lambda: self.shell_job(cmd, timeout, sudo))
        return b

    # --- main tab ----------------------------------------------------------
    def _tab_main(self, nb):
        f = ttk.Frame(nb, padding=8)
        nb.add(f, text=" run / buttons ")
        runs = ttk.LabelFrame(f, text=" mission runs (in tmux, survives ssh drop) ", padding=6)
        runs.pack(fill="x")
        self._mk_btn(runs, "start qualification run",
                     'tmux kill-session -t run 2>/dev/null; tmux new-session -d -s run "cd {DIR} && {PY} run_mission.py"').pack(side="left", padx=3)
        self._mk_btn(runs, "start task2 run",
                     'tmux kill-session -t run 2>/dev/null; tmux new-session -d -s run "cd {DIR} && {PY} run_task2.py"').pack(side="left", padx=3)
        self._mk_btn(runs, "ENTER (zero depth)", 'tmux send-keys -t run Enter').pack(side="left", padx=3)
        self._mk_btn(runs, "send GO", 'tmux send-keys -t run -l GO; tmux send-keys -t run Enter').pack(side="left", padx=3)
        self._mk_btn(runs, "Ctrl-C run", 'tmux send-keys -t run C-c').pack(side="left", padx=3)
        self._mk_btn(runs, "kill tmux", 'tmux kill-session -t run 2>/dev/null; pkill -f run_mission.py 2>/dev/null; pkill -f run_task2.py 2>/dev/null; true').pack(side="left", padx=3)

        kb = ttk.LabelFrame(f, text=" mission safety ", padding=6)
        kb.pack(fill="x", pady=4)
        ab = ttk.Button(kb, text="ABORT (touch kill file)", command=self.abort_run)
        ab.pack(side="left", padx=3)
        self._mk_btn(kb, "remove kill file", 'rm -f /tmp/auv_kill').pack(side="left", padx=3)
        self._mk_btn(kb, "is it armed? (tmux capture)", 'tmux capture-pane -t run -p | tail -15').pack(side="left", padx=3)
        ttk.Button(kb, text="watch log (stream)", command=self.watch_log).pack(side="left", padx=3)
        ttk.Button(kb, text="stop watching", command=self.stop_watch).pack(side="left", padx=3)
        ttk.Button(kb, text="pull newest log+csv", command=self.pull_latest_logs).pack(side="left", padx=3)

        sysb = ttk.LabelFrame(f, text=" system ", padding=6)
        sysb.pack(fill="x", pady=4)
        ttk.Button(sysb, text="reboot pi", command=self.reboot_pi).pack(side="left", padx=3)
        ttk.Button(sysb, text="shutdown pi", command=self.shutdown_pi).pack(side="left", padx=3)

        self.quick_frame = ttk.LabelFrame(f, text=" quick buttons (editable in the settings tab) ", padding=6)
        self.quick_frame.pack(fill="x", pady=4)
        self._build_quick_buttons()

        cc = ttk.LabelFrame(f, text=" any command u want (runs in remote dir) ", padding=6)
        cc.pack(fill="x", pady=4)
        self.v_custom = tk.StringVar()
        e = ttk.Entry(cc, textvariable=self.v_custom, width=70)
        e.pack(side="left", fill="x", expand=True)
        ttk.Button(cc, text="run", command=self.run_custom).pack(side="left", padx=4)
        e.bind("<Return>", lambda _e: self.run_custom())

    def _build_quick_buttons(self):
        for w in self.quick_frame.winfo_children():
            w.destroy()
        row = ttk.Frame(self.quick_frame)
        row.pack(fill="x")
        n = 0
        for b in self.st["buttons"]:
            if n and n % 4 == 0:
                row = ttk.Frame(self.quick_frame)
                row.pack(fill="x", pady=2)
            self._mk_btn(row, b["label"], b["cmd"], int(b.get("timeout") or 60)).pack(side="left", padx=3, pady=1)
            n += 1

    def abort_run(self):
        if not messagebox.askyesno("abort", "touch the kill file and stop the run?"):
            return
        self.shell_job('touch /tmp/auv_kill', sudo=False)

    def _power(self, action):
        # sudo -S when a sudo password is set, plain systemctl otherwise (works if
        # polkit allows it, else the error tells u what to do)
        if not self.need_ssh():
            return
        full = f"{action} -i"
        self.out(f"$ {full}", "cmd")
        def do():
            if self.st["sudo_password"]:
                r = self.ssh.sudo_run(full, self.st["sudo_password"], timeout=25)
            else:
                r = self.ssh.run(full, timeout=25)
            return format_result(*r)
        self.bg(do, action.split()[-1])

    def reboot_pi(self):
        if messagebox.askyesno("reboot", "reboot the pi now?"):
            self._power("systemctl reboot")

    def shutdown_pi(self):
        if messagebox.askyesno("shutdown", "power off the pi now? ur ssh dies with it."):
            self._power("systemctl poweroff")

    def run_custom(self):
        cmd = self.v_custom.get().strip()
        if cmd:
            self.shell_job(cmd)

    def watch_log(self):
        if not self.need_ssh():
            return
        self.watch_stop.clear()
        d = self.st["remote_dir"]
        find = f"ls -1t {shlex.quote(d)}/logs/*.log 2>/dev/null | head -1"
        try:
            code, out, _ = self.ssh.run(find)
            path = out.strip()
        except Exception as exc:
            self.out(f"watch: {exc}", "err")
            return
        if not path:
            self.out("no logs yet. start a run first.", "err")
            return
        self.out(f"$ tail -F {path}  (Ctrl this with [stop watching])", "cmd")

        def do():
            def on_line(line):
                self.q.put(("line", "watch", line))
            self.ssh.stream(f"tail -n 30 -F {shlex.quote(path)}", on_line, self.watch_stop)
            self.q.put(("info", "watch", "stopped"))
        self.bg(do, "watch")

    def stop_watch(self):
        self.watch_stop.set()

    def pull_latest_logs(self):
        if not self.need_ssh():
            return
        d = self.st["remote_dir"]
        local = self.st["local_dir"]
        def do():
            n = 0
            code, out, _ = self.ssh.run(f"ls -1t {shlex.quote(d)}/logs/*.log {shlex.quote(d)}/logs/*.csv 2>/dev/null | head -4")
            for rp in out.split():
                base = os.path.basename(rp)
                self.ssh.get(rp, os.path.join(local, base))
                n += 1
            return f"pulled {n} file(s) to {local}"
        self.bg(do, "pull")

    # --- connect ------------------------------------------------------------
    def connect_flow(self):
        self.sync_entries()
        host, port, user = self.st["host"], self.st["port"], self.st["user"]
        pw, key = self.v_pass.get(), self.st["keyfile"]
        if not key and not pw:
            self.out("no password and no keyfile set. type the pi password in the box up top.", "err")
            return
        self.out(f"connecting to {user}@{host}:{port} ...")
        self._dot("#fa0")
        def do():
            self.ssh.connect(host, port, user, pw, key)
            save_settings(self.st)
            return f"{user}@{host} connected"
        self.bg(do, "connect")

        def wait_up(attempt=0):
            if self.ssh.is_up():
                self._dot("#0b0")
                self.shell_job("echo connected as $(whoami)@$(hostname); ls")
            elif attempt < 40:      # ~20 s, connect itself times out at 12
                self.root.after(500, lambda: wait_up(attempt + 1))
        self.root.after(500, wait_up)

    def disconnect(self):
        self.watch_stop.set()
        self.ssh.disconnect()
        self._dot("#b00")
        self.out("disconnected.")

    # --- telemetry tab (udp listener, no ssh involved) -----------------------
    TEL_ROWS = ("state", "reason", "depth", "depth_sp", "depth_target", "bar30_depth",
                "heading", "heading_sp", "fwd", "vert", "yaw", "roll", "pitch", "mode",
                "dropped")

    def _tab_telemetry(self, nb):
        f = ttk.Frame(nb, padding=8)
        nb.add(f, text=" telemetry ")
        ttk.Label(f, text=("live run status. while a run is on, the vehicle broadcasts small udp packets "
                           "([telemetry] in config.toml); this tab listens and shows them. no ssh needed - "
                           "only the same wifi. test it without a run: python3 tools/telemetry_replay.py")).pack(anchor="w")
        r = ttk.Frame(f)
        r.pack(fill="x", pady=4)
        ttk.Label(r, text="udp port").pack(side="left")
        self.v_tel_port = tk.StringVar(value=str(self.st.get("telemetry_port", 14555)))
        ttk.Entry(r, textvariable=self.v_tel_port, width=7).pack(side="left", padx=4)
        self.b_tel = ttk.Button(r, text="start listening", command=self.telemetry_toggle)
        self.b_tel.pack(side="left", padx=6)
        self.tel_dot = tk.Canvas(r, width=12, height=12, highlightthickness=0)
        self.tel_dot.pack(side="left", padx=4)
        self._tel_dot("#888")
        grid = ttk.Frame(f)
        grid.pack(fill="x", pady=4)
        self.tel_vars = {}
        self.tel_armed = None
        for i, name in enumerate(self.TEL_ROWS):
            row, col = divmod(i, 2)
            ttk.Label(grid, text=name, width=14).grid(row=row, column=col * 2, sticky="e", padx=(8, 2))
            var = tk.StringVar(value="-")
            lbl = ttk.Label(grid, textvariable=var, width=16, font=("TkFixedFont", 10))
            lbl.grid(row=row, column=col * 2 + 1, sticky="w")
            self.tel_vars[name] = var
        r2 = ttk.Frame(grid)
        r2.grid(row=(len(self.TEL_ROWS) + 1) // 2, column=0, columnspan=4, sticky="w", pady=(4, 0))
        ttk.Label(r2, text="armed").pack(side="left")
        self.tel_armed = tk.Label(r2, text="-", font=("TkFixedFont", 10), fg="#444")
        self.tel_armed.pack(side="left", padx=6)
        ttk.Label(r2, text="age (s since last packet)").pack(side="left", padx=(16, 2))
        age_var = tk.StringVar(value="-")
        ttk.Label(r2, textvariable=age_var, width=8, font=("TkFixedFont", 10)).pack(side="left")
        self.tel_vars["age"] = age_var
        self.tel_vars["state"].set("(not listening)")
        lf = ttk.LabelFrame(f, text=" state changes ", padding=4)
        lf.pack(fill="both", expand=True, pady=4)
        self.tel_log = tk.Text(lf, height=10, font=("TkFixedFont", 10), state="disabled")
        self.tel_log.tag_configure("err", foreground="#b00")
        self.tel_log.pack(fill="both", expand=True)

    def _tel_dot(self, color):
        self.tel_dot.delete("all")
        self.tel_dot.create_oval(1, 1, 12, 12, fill=color, outline="")

    def telemetry_toggle(self):
        alive = getattr(self, "tel_thread", None) and self.tel_thread.is_alive()
        if alive:
            self.tel_stop.set()
            self.b_tel.config(text="start listening")
            self._tel_dot("#888")
            self.tel_vars["state"].set("(stopped)")
            return
        try:
            port = int(self.v_tel_port.get())
        except ValueError:
            self.out("telemetry: port must be a number", "err")
            return
        self.st["telemetry_port"] = port
        self.tel_stop = threading.Event()

        def listen():
            try:
                sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                sock.bind(("", port))
                sock.settimeout(0.5)
            except OSError as exc:
                self.q.put(("fail", "telemetry", f"cannot listen on udp {port}: {exc}"))
                return
            self.q.put(("info", "telemetry", f"listening on udp {port}"))
            while not self.tel_stop.is_set():
                try:
                    data, addr = sock.recvfrom(4096)
                except socket.timeout:
                    continue
                except OSError:
                    break
                try:
                    pkt = json.loads(data.decode())
                except (ValueError, UnicodeDecodeError):
                    continue
                self.q.put(("fn", "telemetry", json.dumps(pkt)))
            sock.close()

        self.tel_thread = threading.Thread(target=listen, daemon=True)
        self.tel_thread.start()
        self.b_tel.config(text="stop listening")
        self._tel_dot("#0b0")

    def _on_tel_packet(self, text):
        try:
            p = json.loads(text)
        except ValueError:
            return
        self._tel_last_t = time.time()
        self._tel_dot("#0b0")
        for name in self.TEL_ROWS:
            v = p.get(name)
            if name == "state":
                self.tel_vars[name].set(str(v))
                continue
            if name == "reason":
                self.tel_vars[name].set((v or "")[:46])
                continue
            if v is None:
                self.tel_vars[name].set("-")
            elif isinstance(v, float):
                self.tel_vars[name].set(f"{v:.3f}".rstrip("0").rstrip(".") or "0")
            else:
                self.tel_vars[name].set(str(v))
        armed = bool(p.get("armed"))
        self.tel_armed.config(text="ARMED" if armed else "disarmed",
                              fg="#b50" if armed else "#080")
        state = str(p.get("state", "?"))
        if state != getattr(self, "_tel_last_state", None):
            first = not hasattr(self, "_tel_last_state")
            self._tel_last_state = state
            t = p.get("t")
            stamp = f"[{t:6.1f}s] " if isinstance(t, (int, float)) else "[     - ] "
            self.tel_log.configure(state="normal")
            tag = "err" if state == "ABORT" else ()
            self.tel_log.insert("end", stamp + state + "\n", tag)
            self.tel_log.see("end")
            self.tel_log.configure(state="disabled")
            if first:
                self.out(f"[telemetry] first packet from the vehicle ({p.get('mode', '?')})")

    def _tab_files(self, nb):
        f = ttk.Frame(nb, padding=8)
        nb.add(f, text=" files ")
        row1 = ttk.Frame(f)
        row1.pack(fill="x", pady=2)
        ttk.Label(row1, text="remote file (full path)").pack(side="left")
        self._rfile_default = f"{self.st['remote_dir']}/config.toml"
        self._rfile_default_dir = self.st["remote_dir"]
        self.v_rfile = tk.StringVar(value=self._rfile_default)
        ttk.Entry(row1, textvariable=self.v_rfile, width=52).pack(side="left", fill="x", expand=True, padx=4)
        row2 = ttk.Frame(f)
        row2.pack(fill="x", pady=2)
        ttk.Label(row2, text="local dir").pack(side="left")
        self.v_local = tk.StringVar(value=self.st["local_dir"])
        ttk.Entry(row2, textvariable=self.v_local, width=40).pack(side="left", fill="x", expand=True, padx=4)

        b = ttk.Frame(f)
        b.pack(fill="x", pady=4)
        ttk.Button(b, text="push file to pi", command=self.push_file).pack(side="left", padx=3)
        ttk.Button(b, text="pull file from pi", command=self.pull_file).pack(side="left", padx=3)
        ttk.Button(b, text="edit remote file", command=self.edit_remote).pack(side="left", padx=3)
        ttk.Button(b, text="delete remote file", command=self.delete_remote).pack(side="left", padx=3)
        ttk.Button(b, text="list remote dir", command=lambda: self.shell_job("ls -la")).pack(side="left", padx=3)
        ttk.Button(b, text="push WHOLE repo dir", command=self.push_repo).pack(side="left", padx=3)
        ttk.Label(f, text=("edit: opens the file in a window, save writes it back with a .bak backup.\n"
                           "push whole repo: uploads everything except .git/.venv/logs/__pycache__ — overwrites same-name files.")).pack(anchor="w", pady=4)

    def push_file(self):
        if not self.need_ssh():
            return
        local = filedialog.askopenfilename(initialdir=self.st["local_dir"], title="pick a file to push")
        if not local:
            return
        cur_dir = self.st["remote_dir"]
        remote = self.v_rfile.get().strip()
        # auto-fill unless u deliberately typed a path in another folder
        if not remote or os.path.dirname(remote) in ("", cur_dir, self._rfile_default_dir):
            remote = f"{cur_dir}/{os.path.basename(local)}"
            self.v_rfile.set(remote)
        def do():
            bak = self.ssh.backup_file(remote)
            self.ssh.put(local, remote)
            return f"pushed {local} -> {remote}" + (f" (old one saved as {bak})" if bak else "")
        self.bg(do, "push")

    def pull_file(self):
        if not self.need_ssh():
            return
        remote = self.v_rfile.get().strip()
        if not remote:
            self.out("type the remote file path first", "err")
            return
        local = filedialog.asksaveasfilename(initialdir=self.st["local_dir"],
                                             initialfile=os.path.basename(remote))
        if not local:
            return
        def do():
            self.ssh.get(remote, local)
            return f"pulled {remote} -> {local}"
        self.bg(do, "pull")

    def edit_remote(self):
        if not self.need_ssh():
            return
        remote = self.v_rfile.get().strip()
        if not remote:
            self.out("type the remote file path first", "err")
            return
        try:
            text = self.ssh.read_file(remote)
        except Exception as exc:
            self.out(f"read failed: {exc}", "err")
            return
        win = tk.Toplevel(self.root)
        win.title(remote)
        txt = tk.Text(win, font=("TkFixedFont", 11), wrap="none")
        txt.pack(fill="both", expand=True)
        txt.insert("1.0", text)
        self._edit_win, self._edit_txt = win, txt
        def save():
            try:
                bak = self.ssh.backup_file(remote)
                self.ssh.write_file(remote, txt.get("1.0", "end-1c"))
                self.out(f"saved {remote} (backup: {bak})")
                win.destroy()
            except Exception as exc:
                self.out(f"save failed: {exc}", "err")
        ttk.Button(win, text="save to pi (with .bak backup)", command=save).pack(fill="x")

    def delete_remote(self):
        if not self.need_ssh():
            return
        remote = self.v_rfile.get().strip()
        if not remote or remote == "/":
            self.out("no file to delete", "err")
            return
        if not messagebox.askyesno("delete", f"rm {remote}?"):
            return
        def do():
            self.ssh.sftp.remove(remote)
            return f"deleted {remote}"
        self.bg(do, "rm")

    def push_repo(self):
        if not self.need_ssh():
            return
        local = filedialog.askdirectory(initialdir=self.st["local_dir"], title="pick the repo folder on this laptop")
        if not local:
            return
        if not messagebox.askyesno("push repo", f"upload everything in\n{local}\nto {self.st['remote_dir']} on the pi?\n(same-name files get overwritten)"):
            return
        def do():
            n = self.ssh.walk_upload(local, self.st["remote_dir"])
            return f"pushed {n} files to {self.st['remote_dir']}"
        self.bg(do, "push repo")

    # --- config editor tab --------------------------------------------------
    def _tab_config(self, nb):
        f = ttk.Frame(nb, padding=8)
        nb.add(f, text=" run file values ")
        top = ttk.Frame(f)
        top.pack(fill="x", pady=2)
        ttk.Label(top, text="file on the pi").pack(side="left")
        self.v_cfgfile = tk.StringVar(value=f"{self.st['remote_dir']}/config.toml")
        ttk.Entry(top, textvariable=self.v_cfgfile, width=48).pack(side="left", fill="x", expand=True, padx=4)
        ttk.Button(top, text="config.toml", command=lambda: self.v_cfgfile.set(f"{self.st['remote_dir']}/config.toml")).pack(side="left")
        ttk.Button(top, text="task2.toml", command=lambda: self.v_cfgfile.set(f"{self.st['remote_dir']}/task2.toml")).pack(side="left", padx=3)
        ttk.Button(top, text="load values", command=self.cfg_load).pack(side="left", padx=3)

        canvas = tk.Canvas(f, highlightthickness=0)
        sb = ttk.Scrollbar(f, orient="vertical", command=canvas.yview)
        self.cfg_inner = ttk.Frame(canvas)
        canvas.configure(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        canvas.pack(side="left", fill="both", expand=True)
        canvas.create_window((0, 0), window=self.cfg_inner, anchor="nw")
        self.cfg_inner.bind("<Configure>", lambda e: canvas.configure(scrollregion=canvas.bbox("all")))
        self.cfg_canvas = canvas

        bot = ttk.Frame(f)
        bot.pack(fill="x", pady=4)
        ttk.Button(bot, text="save changed values to pi", command=self.cfg_save).pack(side="left")
        ttk.Label(bot, text="(only lines u changed get written; a .bak backup is made first)").pack(side="left", padx=6)

    def cfg_load(self):
        if not self.need_ssh():
            return
        remote = self.v_cfgfile.get().strip()
        try:
            text = self.ssh.read_file(remote)
        except Exception as exc:
            self.out(f"read failed: {exc}", "err")
            return
        self.cfg_text, self.cfg_remote = text, remote
        for w in self.cfg_inner.winfo_children():
            w.destroy()
        self.cfg_rows = []
        for sec, key, val, _ln in toml_rows(text):
            lbl = f"{sec}.{key}" if sec else key
            ttk.Label(self.cfg_inner, text=lbl, width=30).pack(side="top", anchor="w")
            r = ttk.Frame(self.cfg_inner)
            r.pack(fill="x", pady=1)
            var = tk.StringVar(value=val)
            ttk.Entry(r, textvariable=var, width=18).pack(side="left")
            self.cfg_rows.append((sec, key, val, var))
        self.out(f"loaded {len(self.cfg_rows)} values from {remote}")

    def cfg_save(self):
        if not self.need_ssh() or not hasattr(self, "cfg_text"):
            self.out("nothing loaded. hit 'load values' first.", "err")
            return
        text, errs = self.cfg_text, []
        changed = 0
        for sec, key, orig, var in self.cfg_rows:
            new = var.get().strip()
            if new == orig or new == orig.strip():
                continue
            text, err = set_toml_value(text, sec, key, new)
            if err:
                errs.append(err)
            else:
                changed += 1
        if errs:
            self.out("fix these before saving:\n" + "\n".join(errs), "err")
            return
        if not changed:
            self.out("nothing changed.")
            return
        import tomllib
        try:
            tomllib.loads(text)
        except Exception as exc:
            self.out(f"edited file is not valid toml, not saving: {exc}", "err")
            return
        def do():
            bak = self.ssh.backup_file(self.cfg_remote)
            self.ssh.write_file(self.cfg_remote, text)
            return f"saved {changed} value(s) to {self.cfg_remote} (backup: {bak})"
        self.bg(do, "save")

    # --- thrusters tab ------------------------------------------------------
    def _tab_thrusters(self, nb):
        f = ttk.Frame(nb, padding=8)
        nb.add(f, text=" thrusters / pixhawk ")
        ttk.Label(f, text=("motor N = ardupilot frame numbering (1-8). direction buttons write MOT_n_DIRECTION (1 = cw, -1 = ccw).\n"
                           "spin button runs tools/motor_test.py (disarmed only, vehicle in water!). trim = SERVO(n+2)_TRIM us.")).pack(anchor="w")
        grid = ttk.Frame(f)
        grid.pack(fill="x", pady=4)
        for n in range(1, 9):
            r = ttk.Frame(grid)
            r.pack(fill="x", pady=1)
            ttk.Label(r, text=f"motor {n}", width=10).pack(side="left")
            self._mk_btn(r, "cw", f"{{PY}} tools/set_pixhawk_params.py --set MOT_{n}_DIRECTION=1 --apply").pack(side="left", padx=2)
            self._mk_btn(r, "ccw", f"{{PY}} tools/set_pixhawk_params.py --set MOT_{n}_DIRECTION=-1 --apply").pack(side="left", padx=2)
            self._mk_btn(r, "spin 15% 3s", f"{{PY}} tools/motor_test.py {n} --pct 15 --seconds 3 --confirm").pack(side="left", padx=8)
            ttk.Label(r, text="trim us").pack(side="left", padx=(12, 2))
            v = tk.StringVar(value="1500")
            ttk.Entry(r, textvariable=v, width=6).pack(side="left")
            def mk_trim(nn, vv):
                return lambda: self.shell_job(f"{{PY}} tools/set_pixhawk_params.py --set SERVO{nn + 2}_TRIM={vv.get()} --apply")
            ttk.Button(r, text="set trim", command=mk_trim(n, v)).pack(side="left", padx=2)

        p = ttk.LabelFrame(f, text=" pixhawk params ", padding=6)
        p.pack(fill="x", pady=6)
        self._mk_btn(p, "apply standard params (thruster outputs + gains)", "{PY} tools/set_pixhawk_params.py --apply", timeout=300).pack(side="left", padx=3)
        self._mk_btn(p, "show wanted vs current", "{PY} tools/set_pixhawk_params.py", timeout=180).pack(side="left", padx=3)
        r2 = ttk.Frame(p)
        r2.pack(fill="x", pady=3)
        ttk.Label(r2, text="get param").pack(side="left")
        self.v_get = tk.StringVar()
        ttk.Entry(r2, textvariable=self.v_get, width=16).pack(side="left", padx=3)
        ttk.Button(r2, text="read", command=self.get_param).pack(side="left", padx=2)
        ttk.Label(r2, text="   set param = value").pack(side="left")
        self.v_set = tk.StringVar()
        ttk.Entry(r2, textvariable=self.v_set, width=22).pack(side="left", padx=3)
        ttk.Button(r2, text="write", command=self.set_param).pack(side="left", padx=2)

    def get_param(self):
        name = self.v_get.get().strip().upper()
        if name:
            self.shell_job(f"{{PY}} tools/set_pixhawk_params.py --get {name}", timeout=30)

    def set_param(self):
        item = self.v_set.get().strip()
        if "=" not in item:
            self.out("type NAME=VALUE", "err")
            return
        if not messagebox.askyesno("set param", f"write {item.strip().upper()} to the pixhawk now?"):
            return
        self.shell_job(f"{{PY}} tools/set_pixhawk_params.py --set {item.strip().upper()} --apply", timeout=60)

    # --- wifi tab -----------------------------------------------------------
    def _tab_wifi(self, nb):
        f = ttk.Frame(nb, padding=8)
        nb.add(f, text=" wifi ")
        ttk.Label(f, text=("switching wifi kicks ur ssh off. after it switches, wait ~15 s and hit Connect again (same ip? "
                           "check the pi's new ip with a screen or the router page if it changes).")).pack(anchor="w")
        b = ttk.Frame(f)
        b.pack(fill="x", pady=4)
        ttk.Button(b, text="scan networks", command=self.wifi_scan).pack(side="left", padx=3)
        ttk.Button(b, text="current connection", command=lambda: self.shell_job("nmcli -t -f NAME,DEVICE,TYPE con show --active")).pack(side="left", padx=3)
        self.wifi_list = tk.Listbox(f, height=10, font=("TkFixedFont", 11))
        self.wifi_list.pack(fill="both", expand=True, pady=4)
        r = ttk.Frame(f)
        r.pack(fill="x")
        ttk.Label(r, text="password").pack(side="left")
        self.v_wifipw = tk.StringVar()
        ttk.Entry(r, textvariable=self.v_wifipw, show="*", width=20).pack(side="left", padx=4)
        ttk.Button(r, text="connect to selected", command=self.wifi_connect).pack(side="left", padx=6)

    def wifi_scan(self):
        if not self.need_ssh():
            return
        self.out("$ nmcli -t -f IN-USE,SSID,SIGNAL,SECURITY dev wifi list")
        def do():
            code, out, err = self.ssh.run("nmcli -t -f IN-USE,SSID,SIGNAL,SECURITY dev wifi list 2>&1", timeout=40)
            if code != 0 or "unknown" in err.lower():
                return format_result(code, out, err)
            nets = parse_nmcli(out)
            self.q.put(("fn", "wifi", json.dumps(nets)))
            return format_result(code, out, err)
        self.bg(do, "scan")

    def wifi_connect(self):
        if not self.need_ssh():
            return
        sel = self.wifi_list.curselection()
        if not sel:
            self.out("select a network from the list first", "err")
            return
        ssid = self.wifi_list.get(sel[0]).split(" | ")[0]
        pw = self.v_wifipw.get()
        if not messagebox.askyesno("wifi", f"connect the pi to {ssid!r}?\nur ssh will drop, reconnect after ~15 s."):
            return
        ifn = self.st["wifi_if"]
        inner = (f"nmcli dev wifi connect {shlex.quote(ssid)} "
                 + (f"password {shlex.quote(pw)} " if pw else "")
                 + f"ifname {shlex.quote(ifn)} 2>&1")
        # write the command to a file and run it detached, so the switch survives
        # the ssh channel closing (and no nested quote hell)
        cmd = (f"printf '%s\\n' {shlex.quote(inner)} > /tmp/wifi_cmd.sh && "
               f"nohup sh /tmp/wifi_cmd.sh >/tmp/wifi_switch.log 2>&1 & echo switching...")
        sudo = bool(self.st["sudo_password"])
        self.shell_job(cmd, sudo=sudo, prefix=False)
        self.out("wait ~15 s then hit Connect up top (same ip if the router remembers the pi).")

    # --- settings tab -------------------------------------------------------
    def _tab_settings(self, nb):
        f = ttk.Frame(nb, padding=8)
        nb.add(f, text=" settings ")
        grid = ttk.Frame(f)
        grid.pack(fill="x")
        rows = [("pi password (not saved to disk)", "v_pass"), ("sudo password (reboot/wifi)", "v_sudo"),
                ("python on pi", "v_py"), ("pixhawk url", "v_url"), ("wifi interface", "v_wifi_if"),
                ("ssh key file (instead of password)", "v_key")]
        for label, attr in rows:
            r = ttk.Frame(grid)
            r.pack(fill="x", pady=1)
            ttk.Label(r, text=label, width=36).pack(side="left")
            var = tk.StringVar()
            if attr == "v_pass":
                var = self.v_pass
            elif attr == "v_sudo":
                var = self.v_sudo = tk.StringVar(value=self.st["sudo_password"])
            elif attr == "v_py":
                var = self.v_py = tk.StringVar(value=self.st["python"])
            elif attr == "v_url":
                var = self.v_url = tk.StringVar(value=self.st["pixhawk_url"])
            elif attr == "v_wifi_if":
                var = self.v_wifi_if = tk.StringVar(value=self.st["wifi_if"])
            elif attr == "v_key":
                var = self.v_key = tk.StringVar(value=self.st["keyfile"])
            ttk.Entry(r, textvariable=var, width=44).pack(side="left", fill="x", expand=True)
        ttk.Label(f, text=("saved to ground_station_settings.json next to this script.\n"
                           "passwords (pi + sudo) are NOT saved, u type them once per session.")).pack(anchor="w", pady=3)

        lf = ttk.LabelFrame(f, text=" quick buttons (json list of label + cmd; {DIR} {PY} {URL} get swapped in) ", padding=6)
        lf.pack(fill="both", expand=True, pady=4)
        self.buttons_text = tk.Text(lf, height=14, font=("TkFixedFont", 10))
        self.buttons_text.pack(fill="both", expand=True)
        self.buttons_text.insert("1.0", json.dumps(self.st["buttons"], indent=1))
        br = ttk.Frame(f)
        br.pack(fill="x")
        ttk.Button(br, text="save settings + reload buttons", command=self.save_all).pack(side="left", padx=3)
        ttk.Button(br, text="reset buttons to default", command=self.reset_buttons).pack(side="left", padx=3)

    def save_all(self):
        self.sync_entries()
        try:
            self.st["buttons"] = json.loads(self.buttons_text.get("1.0", "end-1c"))
        except ValueError as exc:
            self.out(f"buttons json broken, not saved: {exc}", "err")
            return
        save_settings(self.st)
        self._build_quick_buttons()
        self.out("settings saved.")

    def reset_buttons(self):
        self.st["buttons"] = [dict(b) for b in DEFAULT_BUTTONS]
        self.buttons_text.delete("1.0", "end")
        self.buttons_text.insert("1.0", json.dumps(self.st["buttons"], indent=1))
        self._build_quick_buttons()
        self.out("buttons back to default.")

    # --- close ---------------------------------------------------------------
    def _on_close(self):
        if self.ssh.is_up() and not messagebox.askyesno("quit", "still connected. quit anyway?"):
            return
        self.watch_stop.set()
        if getattr(self, "tel_stop", None):
            self.tel_stop.set()
        self.ssh.disconnect()
        self.root.destroy()


def main():
    root = tk.Tk()
    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()

