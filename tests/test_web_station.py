"""The web ground station (web_station.py), end to end against the fake pi -
including the access model: no web password (the pi's ssh login is the single
gate), an anonymous per-visitor session whose CSRF token + origin check block
cross-site abuse, the /api/run allowlist, and the ssh host-key TOFU policy.

Starts fake_pi (an ssh server that behaves like the pi) and the aiohttp app
in-process, then drives the same api the dashboard page uses: connect, run
commands, files, the config editor, telemetry over the websocket and the
settings save. Skips silently when aiohttp/paramiko are not installed, so
`make test` still passes on a bare pi (`pip install -r ground_station/requirements.txt`
runs the whole thing).
"""
import asyncio
import json
import os
import socket
import sys
import tempfile
import threading
import time
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
GS = os.path.join(ROOT, "ground_station")
sys.path.insert(0, GS)

try:
    from aiohttp.test_utils import TestClient, TestServer  # noqa: E402
    HAVE_AIOHTTP = True
except ImportError:
    HAVE_AIOHTTP = False
try:
    import paramiko  # noqa: F401,E402
    HAVE_PARAMIKO = True
except ImportError:
    HAVE_PARAMIKO = False

if HAVE_AIOHTTP and HAVE_PARAMIKO:
    import fake_pi            # noqa: E402
    import web_station        # noqa: E402


@unittest.skipUnless(HAVE_AIOHTTP, "aiohttp missing (pip install -r ground_station/requirements.txt)")
@unittest.skipUnless(HAVE_PARAMIKO, "paramiko missing")
class TestWebStation(unittest.IsolatedAsyncioTestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.mkdtemp(prefix="webstation_test_")
        cls.root = os.path.join(cls.tmp, "fakepi")
        fake_pi.make_fake_repo(cls.root)
        free = socket.socket()
        free.bind(("127.0.0.1", 0))
        cls.pi_port = free.getsockname()[1]
        free.close()
        fake_pi.PORT = cls.pi_port
        threading.Thread(target=fake_pi.serve, args=(cls.root,), daemon=True).start()
        cls._wait_port(cls.pi_port)

    @staticmethod
    def _wait_port(port, timeout=10):
        dead = time.time() + timeout
        while time.time() < dead:
            try:
                with socket.create_connection(("127.0.0.1", port), 0.5):
                    return
            except OSError:
                time.sleep(0.1)
        raise RuntimeError("fake pi did not come up")

    async def asyncSetUp(self):
        settings = os.path.join(self.tmp, f"settings_{id(self)}.json")
        self.station = web_station.Station(settings_path=settings)
        self.client = TestClient(TestServer(web_station.make_app(self.station)))
        await self.client.start_server()
        self.csrf = None

    async def asyncTearDown(self):
        await self.client.close()

    # ------------------------------------------------------------- helpers
    async def session(self):
        """Bootstrap like the page does: GET /api/whoami hands out the
        anonymous session (no password anywhere) and its CSRF token."""
        r = await self.client.get("/api/whoami")
        j = await r.json()
        assert r.status == 200 and j["ok"], (r.status, j)
        self.csrf = j["csrf"]
        return j

    async def post(self, path, body=None, headers=None):
        h = dict(headers or {})
        if self.csrf is not None and "X-CSRF-Token" not in h:
            h["X-CSRF-Token"] = self.csrf
        r = await self.client.post(path, json=body or {}, headers=h)
        return await r.json(), r.status

    async def connect(self):
        j, code = await self.post("/api/connect", {
            "host": "127.0.0.1", "port": self.pi_port, "user": "pi",
            "password": "demo", "remote_dir": self.root})
        return j, code

    # ------------------------------------------------------------ access model
    async def test_no_password_needed_but_csrf_is(self):
        # the api is open - no login, no password endpoint at all
        r = await self.client.post("/api/login", json={"password": "x"})
        self.assertEqual(r.status, 404)
        j = await self.session()
        self.assertTrue(j["csrf"])
        # GETs just work once the session exists
        r = await self.client.get("/api/status")
        self.assertEqual(r.status, 200)
        # but a POST without the CSRF header is refused (cross-site defence)
        r = await self.client.post("/api/settings", json={"python": "python3"})
        self.assertEqual(r.status, 403)
        # and with a bad token too
        r = await self.client.post("/api/settings", json={"python": "python3"},
                                   headers={"X-CSRF-Token": "bad"})
        self.assertEqual(r.status, 403)
        # cross-origin POST -> refused even with the right csrf
        r = await self.client.post("/api/settings", json={"python": "python3"},
                                   headers={"X-CSRF-Token": self.csrf,
                                            "Origin": "http://evil.example.com"})
        self.assertEqual(r.status, 403)
        # same-origin with the right csrf -> ok (that is what the page does)
        j, code = await self.post("/api/settings", {"python": "python3"})
        self.assertEqual(code, 200)
        # the pi was NOT touched: without ssh credentials nothing runs anyway
        self.assertFalse(self.station.ssh.is_up())

    async def test_page_load_bootstrap_the_token(self):
        # GET / sets the session cookie like a fresh browser visit
        r = await self.client.get("/")
        self.assertEqual(r.status, 200)
        set_cookie = r.headers.get("Set-Cookie", "")
        self.assertTrue(set_cookie.startswith(web_station.SESSION_COOKIE + "="),
                        f"no session cookie on GET /: {set_cookie!r}")
        j = await self.session()
        self.assertTrue(j["csrf"])

    async def test_run_is_an_allowlist(self):
        await self.session()
        await self.connect()
        # an arbitrary command is refused
        j, code = await self.post("/api/run", {"cmd": "cat /etc/passwd"})
        self.assertEqual(code, 403)
        self.assertIn("allowlist", j["error"])
        # a dashboard button command (from the page allowlist) runs. use the
        # harmless log-listing one - earlier drafts ran the 'touch kill file'
        # entry and littered the host with /tmp/auv_kill.
        cmd = next(x["cmd"] for x in web_station.PAGE_RUN_ALLOWLIST
                   if x["label"] == "list newest logs")
        j, code = await self.post("/api/run", {"cmd": cmd})
        self.assertEqual(code, 200, j)
        # a user-configured button runs too
        j, code = await self.post("/api/settings", {
            "buttons": [{"label": "ls repo", "cmd": "ls", "timeout": 10}]})
        self.assertEqual(code, 200, j)
        j, code = await self.post("/api/run", {"cmd": "ls", "label": "ls repo"})
        self.assertEqual(code, 200, j)
        self.assertIn("config.toml", j["output"])

    async def test_param_api_rejects_shell_characters(self):
        await self.session()
        await self.connect()
        # shell metacharacters in the value are refused before any ssh call
        j, code = await self.post("/api/param/set",
                                  {"name": "FS_GCS_ENABLE", "value": "0; rm -rf /"})
        self.assertEqual(code, 400)
        # plain parameter syntax passes validation and reaches the pi
        j, code = await self.post("/api/param/set", {"name": "FS_GCS_ENABLE", "value": "2"})
        self.assertEqual(code, 200, j)
        # a bad NAME is refused too
        j, code = await self.post("/api/param/set", {"name": "BAD NAME", "value": "2"})
        self.assertEqual(code, 400)

    # ------------------------------------------------------------ main flow
    async def test_connect_run_and_console_ws(self):
        await self.session()
        j, code = await self.connect()
        self.assertEqual(code, 200, j)
        self.assertTrue(self.station.ssh.is_up())

        # the command and its output were broadcast to the console
        ws = await self.client.ws_connect("/ws")
        hello = json.loads((await ws.receive(timeout=5)).data)
        self.assertEqual(hello["kind"], "hello")
        self.assertIn("buttons", hello["settings"])
        await ws.close()

        # a configured button with template expansion
        j, code = await self.post("/api/settings", {
            "buttons": [{"label": "echo dir", "cmd": "echo DIR={DIR}", "timeout": 10}]})
        j, code = await self.post("/api/run", {"cmd": "echo DIR={DIR}", "label": "echo dir"})
        self.assertIn(self.root, j["output"])       # template expanded server side

        r = await self.client.get("/api/status")
        j = await r.json()
        self.assertTrue(j["ssh"])

    async def test_connect_bad_password_fails_cleanly(self):
        await self.session()
        j, code = await self.post("/api/connect", {
            "host": "127.0.0.1", "port": self.pi_port, "user": "pi",
            "password": "wrong", "remote_dir": self.root})
        self.assertEqual(code, 400, j)
        self.assertFalse(j["ok"])
        self.assertFalse(self.station.ssh.is_up())

    async def test_files_read_write_push_pull_delete(self):
        await self.session()
        await self.connect()
        cfg = os.path.join(self.root, "config.toml")

        j, _ = await self.post("/api/files/read", {"path": cfg})
        self.assertIn("[depth]", j["text"])

        j, _ = await self.post("/api/files/write", {"path": cfg, "text": "x = 1\n"})
        self.assertTrue(j["ok"], j)
        self.assertTrue(os.path.exists(cfg + ".bak"))     # backup of the old one
        j, _ = await self.post("/api/files/read", {"path": cfg})
        self.assertEqual(j["text"], "x = 1\n")

        # single-file push (multipart) lands exactly at the given path
        form = aiohttp_like_form("pushed.toml", b"[mission]\nforward_power = 0.4\n")
        r = await self.client.post("/api/files/push", data=form)
        j = await r.json()
        self.assertEqual(r.status, 403)     # multipart POST needs the csrf header too
        form = aiohttp_like_form("pushed.toml", b"[mission]\nforward_power = 0.4\n")
        r = await self.client.post("/api/files/push", data=form,
                                   headers={"X-CSRF-Token": self.csrf})
        j = await r.json()
        self.assertTrue(j["ok"], j)
        j, _ = await self.post("/api/files/read", {"path": os.path.join(self.root, "pushed.toml")})
        self.assertIn("forward_power = 0.4", j["text"])

        # pull = download with the same bytes
        r = await self.client.get("/api/files/pull", params={"path": cfg})
        self.assertEqual(r.status, 200)
        self.assertIn(b"x = 1", await r.read())

        j, _ = await self.post("/api/files/delete", {"path": os.path.join(self.root, "pushed.toml")})
        self.assertTrue(j["ok"], j)
        self.assertFalse(os.path.exists(os.path.join(self.root, "pushed.toml")))

    async def test_config_save_only_changed_lines(self):
        await self.session()
        await self.connect()
        cfg = os.path.join(self.root, "config.toml")
        j, _ = await self.post("/api/config/load", {"path": cfg})
        rows = j["rows"]
        self.assertTrue(all("orig" in r for r in rows))
        row = next(r for r in rows if r["key"] == "kp")     # has a trailing comment
        row["val"] = "9.5"
        j, code = await self.post("/api/config/save", {"path": cfg, "rows": rows})
        self.assertEqual(code, 200, j)
        self.assertEqual(j["changed"], 1)
        text = open(cfg).read()
        self.assertIn("kp = 9.5", text)
        self.assertIn("# chnge me", text)                   # comment survived

        # a value typed WITH its own comment does not get the old one doubled
        j2, _ = await self.post("/api/config/load", {"path": cfg})
        row = next(r for r in j2["rows"] if r["key"] == "kp")
        row["val"] = "10.0  # tuned in the pool"
        _, code = await self.post("/api/config/save", {"path": cfg, "rows": j2["rows"]})
        self.assertEqual(code, 200)
        self.assertIn("kp = 10.0  # tuned in the pool", open(cfg).read())
        self.assertNotIn("# tuned in the pool  #", open(cfg).read())

        # an invalid value is refused, file untouched (still the 10.0 save)
        j2, _ = await self.post("/api/config/load", {"path": cfg})
        row = next(r for r in j2["rows"] if r["key"] == "kp")
        row["val"] = ">>> not toml <<<"
        _, code = await self.post("/api/config/save", {"path": cfg, "rows": j2["rows"]})
        self.assertEqual(code, 400)
        self.assertIn("kp = 10.0  # tuned in the pool", open(cfg).read())

    async def test_telemetry_udp_to_ws(self):
        await self.session()
        free = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        free.bind(("127.0.0.1", 0))
        port = free.getsockname()[1]
        free.close()
        j, _ = await self.post("/api/tel/start", {"port": port})
        self.assertTrue(j["ok"], j)
        await asyncio.sleep(0.3)

        ws = await self.client.ws_connect("/ws")
        pkt = {"t": 3.2, "state": "DESCEND", "depth": 0.31, "armed": False, "mode": "STABILIZE"}
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.sendto((json.dumps(pkt) + "\n").encode(), ("127.0.0.1", port))
        sock.close()
        got_tel = None
        for _ in range(20):
            msg = await ws.receive(timeout=5)
            m = json.loads(msg.data)
            if m.get("kind") == "tel":
                got_tel = m["packet"]
                break
        await ws.close()
        self.assertIsNotNone(got_tel, "telemetry packet never reached the websocket")
        self.assertEqual(got_tel["state"], "DESCEND")
        self.assertEqual(got_tel["depth"], 0.31)

    async def test_settings_passwords_never_saved(self):
        await self.session()
        j, _ = await self.post("/api/settings", {
            "python": "python3", "sudo_password": "hunter2",
            "buttons": [{"label": "hi", "cmd": "echo hi", "timeout": 10}]})
        self.assertTrue(j["ok"], j)
        self.assertEqual(j["settings"]["buttons"][0]["label"], "hi")
        self.assertNotIn("hunter2", json.dumps(j["settings"]))
        self.assertEqual(self.station.sudo_password, "hunter2")     # in memory only
        disk = open(self.station.settings_path).read()
        self.assertNotIn("hunter2", disk)                           # never on disk

    async def test_dashboard_page_served(self):
        text = await (await self.client.get("/")).text()
        self.assertIn("BengalSub web ground station", text)
        self.assertIn("/ws", text)          # the page actually speaks the api
        self.assertIn("auth.js", text)      # the login gate is wired in


@unittest.skipUnless(HAVE_PARAMIKO, "paramiko missing")
class TestHostKeyPolicy(unittest.TestCase):
    def test_tofu_pins_key_to_known_hosts(self):
        import io
        from types import SimpleNamespace
        import station_core as core
        kh = os.path.join(tempfile.mkdtemp(), "known_hosts")
        buf = io.StringIO()
        pol = core.TofuPolicy(kh, log=buf.write)
        host, key = "192.0.2.10", FakeKey()
        client = SimpleNamespace(_host_keys=paramiko.HostKeys())
        pol.missing_host_key(client, host, key)
        out = buf.getvalue()
        self.assertIn("PINNING", out)
        self.assertIn(FakeKey.fp, out)
        pinned = open(kh).read()
        self.assertIn(host, pinned)
        self.assertIn(FakeKey.b64, pinned)
        self.assertEqual(oct(os.stat(kh).st_mode & 0o777), "0o600")
        # the client now knows the host for this session too
        self.assertTrue(client._host_keys.lookup(host) is not None)

    def test_strict_mode_uses_reject_policy(self):
        # behaviour contract: Ssh.connect(strict_hostkey=True) refuses unknown
        # hosts instead of pinning them - checked on the policy wiring level.
        import inspect
        import station_core as core
        src = inspect.getsource(core.Ssh.connect)
        self.assertIn("RejectPolicy", src)
        self.assertIn("load_host_keys", src)


class FakeKey:
    """Minimal paramiko PKey stand-in for the policy test."""
    name = "ssh-ed25519"
    fp = "aa:bb:cc"
    b64 = "FAKEBASE64"

    def get_name(self):
        return self.name

    def get_fingerprint(self):
        return b"\xaa\xbb\xcc"

    def get_base64(self):
        return self.b64


def aiohttp_like_form(name, payload):
    """multipart form one would get from the page's file push."""
    from aiohttp import FormData
    form = FormData()
    form.add_field(name, payload, filename=name.split("/")[-1],
                   content_type="application/octet-stream")
    return form


if __name__ == "__main__":
    unittest.main()
