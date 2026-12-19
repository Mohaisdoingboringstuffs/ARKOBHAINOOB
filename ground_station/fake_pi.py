#!/usr/bin/env python3
# fake pi: test the ground station with no hardware.
#   python3 fake_pi.py                     # fake repo at /tmp/fakepi/home/pi/BengalSub_SAUVC
#   python3 fake_pi.py --root <dir>        # serve ur own folder instead
# then in the ground station: host 127.0.0.1, port 2222, user pi, password demo.
# exec commands really run (in the fake dir), sftp really reads/writes, so every
# button works except the ones that need actual hardware (nmcli, pixhawk tools
# will just error like they would on a pi with nothing plugged in).
import argparse
import os
import socket
import subprocess
import threading
import time

import paramiko
from paramiko.sftp import SFTP_OK

USER, PASSWORD, PORT = "pi", "demo", 2222

HOST_KEY = paramiko.RSAKey.generate(2048)


class FakeSFTPInterface(paramiko.SFTPServerInterface):
    """paramiko only ships a stub interface (every op = unsupported), so this is
    the file-backed one, same idea as paramiko's demo_sftp_server."""

    def _abs(self, path):
        p = os.fsdecode(path)
        return p if p.startswith("/") else "/" + p

    def open(self, path, flags, attr):
        path = self._abs(path)
        try:
            if flags & (os.O_WRONLY | os.O_RDWR):
                if flags & os.O_APPEND:
                    f = open(path, "ab")
                elif (flags & os.O_CREAT) and (flags & os.O_TRUNC):
                    f = open(path, "wb")
                else:
                    f = open(path, "r+b")
            else:
                f = open(path, "rb")
        except OSError as e:
            return paramiko.SFTPServer.convert_errno(e.errno)
        handle = paramiko.SFTPHandle(flags)
        handle.filename = path
        handle.readfile = handle.writefile = f
        return handle

    def list_folder(self, path):
        path = self._abs(path)
        try:
            names = os.listdir(path)
        except OSError as e:
            return paramiko.SFTPServer.convert_errno(e.errno)
        out = []
        for n in names:
            full = os.path.join(path, n)
            try:
                st = os.lstat(full)
            except OSError:
                continue
            attr = paramiko.SFTPAttributes.from_stat(st)
            attr.filename = n
            out.append(attr)
        return out

    def stat(self, path):
        path = self._abs(path)
        try:
            return paramiko.SFTPAttributes.from_stat(os.stat(path))
        except OSError as e:
            return paramiko.SFTPServer.convert_errno(e.errno)

    def lstat(self, path):
        path = self._abs(path)
        try:
            return paramiko.SFTPAttributes.from_stat(os.lstat(path))
        except OSError as e:
            return paramiko.SFTPServer.convert_errno(e.errno)

    def remove(self, path):
        try:
            os.remove(self._abs(path))
        except OSError as e:
            return paramiko.SFTPServer.convert_errno(e.errno)
        return SFTP_OK

    def mkdir(self, path, attr):
        try:
            os.mkdir(self._abs(path), attr.st_mode or 0o777)
        except OSError as e:
            return paramiko.SFTPServer.convert_errno(e.errno)
        return SFTP_OK

    def rmdir(self, path):
        try:
            os.rmdir(self._abs(path))
        except OSError as e:
            return paramiko.SFTPServer.convert_errno(e.errno)
        return SFTP_OK

    def rename(self, path, newpath):
        try:
            os.rename(self._abs(path), self._abs(newpath))
        except OSError as e:
            return paramiko.SFTPServer.convert_errno(e.errno)
        return SFTP_OK

    def posix_rename(self, path, newpath):
        return self.rename(path, newpath)

    def chattr(self, path, attr):
        # chmod/chown not needed for the ground station, pretend it worked
        return SFTP_OK

    def canonicalize(self, path):
        return self._abs(path)


class FakePi(paramiko.ServerInterface):
    def __init__(self, root):
        self.root = root

    def get_allowed_auths(self, username):
        return "password,publickey"

    def check_auth_password(self, username, password):
        if username == USER and password == PASSWORD:
            return paramiko.AUTH_SUCCESSFUL
        return paramiko.AUTH_FAILED

    def check_channel_request(self, kind, chanid):
        return paramiko.OPEN_SUCCEEDED

    def check_channel_exec_request(self, channel, command):
        threading.Thread(target=self._exec, args=(channel, command), daemon=True).start()
        return True

    def _exec(self, channel, command):
        try:
            p = subprocess.Popen(command, shell=True, cwd=self.root,
                                 stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
            fd = p.stdout.fileno()
            while True:
                # os.read returns as soon as ANY data is there, unlike read(n)
                # which waits for the full n or eof (that would stall `tail -F`)
                chunk = os.read(fd, 512)
                if not chunk:
                    break
                channel.sendall(chunk)
            p.wait()
            channel.send_exit_status(p.returncode or 0)
        except Exception:
            try:
                channel.send_exit_status(1)
            except Exception:
                pass
        finally:
            try:
                channel.shutdown_write()
                channel.close()
            except Exception:
                pass

    def check_channel_subsystem_request(self, channel, name):
        if name == "sftp":
            sftp = paramiko.SFTPServer(channel, name, self, sftp_si=FakeSFTPInterface)
            sftp.start()    # spins its own serving thread
            return True
        return False


def make_fake_repo(root):
    """A tiny repo skeleton so ls / cat / the config editor have something real."""
    os.makedirs(f"{root}/logs", exist_ok=True)
    os.makedirs(f"{root}/tools", exist_ok=True)
    with open(f"{root}/config.toml", "w") as fh:
        fh.write("[depth]\ntarget_m = 0.45\nkp = 1.6  # chnge me\n\n[mission]\nforward_power = 0.5\n")
    with open(f"{root}/logs/run_20260101_000000.log", "w") as fh:
        fh.write("12:00:00  fake run log line 1\n12:00:01  fake run log line 2\n")
    with open(f"{root}/run_mission.py", "w") as fh:
        fh.write("print('fake mission')\n")
    with open(f"{root}/tools/demo.txt", "w") as fh:
        fh.write("hi\n")


def serve(root):
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("127.0.0.1", PORT))
    sock.listen(5)
    print(f"fake pi on 127.0.0.1:{PORT}  user {USER}  password {PASSWORD}  root {root}")
    print("in the ground station: host 127.0.0.1, port 2222, user pi, password demo,")
    print(f"remote dir {root}")
    while True:
        client, _addr = sock.accept()
        transport = paramiko.Transport(client)
        transport.add_server_key(HOST_KEY)
        server = FakePi(root)
        try:
            transport.start_server(server=server)
        except Exception as exc:
            print(f"handshake failed: {exc}")
            continue
        threading.Thread(target=_watch, args=(transport,), daemon=True).start()


def _watch(transport):
    while transport.is_active():
        time.sleep(1)
    transport.close()


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="fake pi for the ground station")
    ap.add_argument("--root", default="/tmp/fakepi/home/pi/BengalSub_SAUVC")
    a = ap.parse_args()
    os.makedirs(a.root, exist_ok=True)
    make_fake_repo(a.root)
    try:
        serve(a.root)
    except KeyboardInterrupt:
        pass
