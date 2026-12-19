"""The dashboard's TPL commands (static/index.html) and the server's
PAGE_RUN_ALLOWLIST (web_station.py) must stay in sync: a button the page
shows but the allowlist refuses would fail at runtime with a 403."""
import os
import re
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
GS = os.path.join(ROOT, "ground_station")
sys.path.insert(0, GS)
sys.path.insert(0, ROOT)

try:
    import web_station                     # noqa: E402  (needs aiohttp + paramiko)
    HAVE_WS = True
except ImportError:
    HAVE_WS = False

with open(os.path.join(GS, "static", "index.html")) as fh:
    INDEX = fh.read()


def tpl_cmds():
    m = re.search(r"const TPL = \{(.*?)\n\};", INDEX, re.S)
    assert m, "TPL block not found in index.html"
    out = {}
    for key, cmd in re.findall(r"(\w+):\s*[\"'](.+?)[\"'],\s*\n", m.group(1)):
        out[key] = cmd
    return out


@unittest.skipUnless(HAVE_WS, "aiohttp/paramiko missing (pip install -r ground_station/requirements.txt)")
class TestButtonSync(unittest.TestCase):
    def test_every_tpl_command_is_allowlisted(self):
        allowlist = {x["cmd"] for x in web_station.PAGE_RUN_ALLOWLIST}
        tpl = tpl_cmds()
        self.assertTrue(tpl, "no TPL entries parsed")
        for key, cmd in tpl.items():
            self.assertIn(cmd, allowlist,
                          f"TPL.{key} is not on PAGE_RUN_ALLOWLIST (keep them in sync)")

    def test_key_buttons_exist(self):
        tpl = tpl_cmds()
        for key in ("all", "qual", "task2", "task3", "task4", "enter", "go",
                    "ctrlc", "killtmux", "rmkill", "armed"):
            self.assertIn(key, tpl, f"TPL.{key} missing from index.html")

    def test_run_all_is_first_allowlist_entry(self):
        self.assertIn("run_all.py", web_station.PAGE_RUN_ALLOWLIST[0]["cmd"])

    def test_killtmux_covers_every_runner(self):
        kill = next(x["cmd"] for x in web_station.PAGE_RUN_ALLOWLIST
                    if x["label"] == "kill tmux")
        for runner in ("run_all.py", "run_mission.py", "run_task2.py",
                       "run_task3.py", "run_task4.py"):
            self.assertIn(f"pkill -f {runner}", kill)


if __name__ == "__main__":
    unittest.main()
