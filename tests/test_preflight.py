"""Preflight checklist: the software checks pass on this repo and fail on a broken config."""
import importlib.util
import os
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
sys.path.insert(0, ROOT)

_spec = importlib.util.spec_from_file_location("preflight", os.path.join(ROOT, "tools", "preflight.py"))
preflight = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(preflight)


class TestPreflight(unittest.TestCase):
    def test_repo_config_passes_software_checks(self):
        checks = preflight.run_checks(os.path.join(ROOT, "config.toml"), hardware=False,
                                      url="/dev/null", baud=115200)
        failed = [c for c in checks if not c[1]]
        self.assertEqual(failed, [], failed)
        names = [c[0] for c in checks]
        self.assertIn("kill file absent", names)
        self.assertIn("logs/ writable", names)
        detail = {c[0]: c[2] for c in checks}
        self.assertIn("[skip]", detail["bar30 on i2c answers"])
        self.assertIn("[skip]", detail["pixhawk link + params"])

    def test_broken_config_fails_and_stops(self):
        path = os.path.join(tempfile.mkdtemp(), "bad.toml")
        with open(path, "w") as fh:
            fh.write("[depth]\ntarget_mm = 0.5\n")     # typo, like the loader rejects
        checks = preflight.run_checks(path, hardware=False, url="/dev/null", baud=115200)
        self.assertFalse(checks[2][1])                 # the config check
        self.assertIn("unknown keys", checks[2][2])
        # the hardware checks must not even be attempted
        self.assertEqual(len(checks), 3)

    def test_missing_config_file(self):
        checks = preflight.run_checks(os.path.join(tempfile.mkdtemp(), "nope.toml"),
                                      hardware=False, url="/dev/null", baud=115200)
        self.assertFalse(checks[2][1])

    def test_bad_telemetry_config_rejected(self):
        cfg_checks = []
        try:
            cfg = preflight.load(os.path.join(ROOT, "config.toml"))
            cfg.telemetry.port = 80
            cfg.validate()
        except ValueError as exc:
            cfg_checks.append(str(exc))
        self.assertTrue(any("telemetry.port" in s for s in cfg_checks))


if __name__ == "__main__":
    unittest.main()
