"""Offline test for rxlog v3.6.1: CLOCK_STEP note and time_sync in START (2026-12-02).

Run from repository root:
    python3 -m unittest discover -s Python/tests -p 'test_rxlog_clock_step_20261202.py' -v

No hardware, serial port or Raspberry Pi required.
Background: a Pi without an RTC starts with a stale wall clock; NTP corrects it after boot, so
wall_time jumps inside one log file (seen on 2026-12-02: +101 s). mono_s is not affected.
"""
import csv
import importlib.util
import pathlib
import tempfile
import time
import unittest
from unittest.mock import patch

ROOT = pathlib.Path(__file__).resolve().parents[2]
SRC = ROOT / "Python" / "NTC_1A_rxlog_v3_6_beta.py"


def load_module():
    spec = importlib.util.spec_from_file_location("ntc_rxlog_under_test", SRC)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def read_rows(path):
    with open(path, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


class ClockStepTest(unittest.TestCase):
    def setUp(self):
        self.mod = load_module()
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.offset = 0.0
        # the module reads the wall clock only through _wall_now(), so a test can move it
        p1 = patch.object(self.mod, "_wall_now", lambda: time.time() + self.offset)
        p2 = patch.object(self.mod, "STATUS_POLL_SEC", 0.02)
        p3 = patch.object(self.mod, "_time_sync_state", lambda: "no")
        for p in (p1, p2, p3):
            p.start()
            self.addCleanup(p.stop)

    def run_logger(self, jumps):
        lg = self.mod.RxLogger(log_dir=self.tmp.name, meta={"gui": "test"}, get_status=lambda: "WAIT")
        self.assertTrue(lg.start())
        for jump in jumps:
            time.sleep(0.15)
            self.offset += jump
            time.sleep(0.3)
        time.sleep(0.1)
        lg.stop()
        files = sorted(pathlib.Path(self.tmp.name).glob("rxlog_*.csv"))
        self.assertEqual(len(files), 1)
        return lg, read_rows(files[0])

    def test_start_row_has_time_sync(self):
        _, rows = self.run_logger([])
        start = [r for r in rows if r["event"] == "START"][0]
        self.assertIn("time_sync=no", start["detail"])
        self.assertIn("rxlog=v3.6.1-beta", start["detail"])

    def test_forward_jump_is_noted(self):
        lg, rows = self.run_logger([101.2])
        steps = [r for r in rows if r["event"] == "NOTE" and "CLOCK_STEP" in r["detail"]]
        self.assertEqual(len(steps), 1, rows)
        self.assertIn("+101.2s", steps[0]["detail"])
        self.assertIn("time_sync=no", steps[0]["detail"])
        self.assertEqual(lg.clock_steps, 1)
        stop = [r for r in rows if r["event"] == "STOP"][0]
        self.assertIn("clock_steps=1", stop["detail"])

    def test_backward_jump_and_two_jumps(self):
        _, rows = self.run_logger([30.0, -45.0])
        steps = [r["detail"] for r in rows if r["event"] == "NOTE" and "CLOCK_STEP" in r["detail"]]
        self.assertEqual(len(steps), 2, steps)
        self.assertIn("+30.0s", steps[0])
        self.assertIn("-45.0s", steps[1])

    def test_no_jump_no_note(self):
        lg, rows = self.run_logger([])
        self.assertFalse([r for r in rows if "CLOCK_STEP" in r["detail"]])
        self.assertEqual(lg.clock_steps, 0)
        stop = [r for r in rows if r["event"] == "STOP"][0]
        self.assertNotIn("clock_steps", stop["detail"])

    def test_sub_threshold_jump_is_ignored(self):
        _, rows = self.run_logger([0.4])
        self.assertFalse([r for r in rows if "CLOCK_STEP" in r["detail"]])

    def test_mono_s_stays_monotonic_across_a_jump(self):
        _, rows = self.run_logger([101.2])
        mono = [float(r["mono_s"]) for r in rows]
        self.assertEqual(mono, sorted(mono))


class TimeSyncStateTest(unittest.TestCase):
    def test_returns_n_a_when_timedatectl_is_missing(self):
        mod = load_module()
        with patch.object(mod.subprocess, "run", side_effect=FileNotFoundError):
            self.assertEqual(mod._time_sync_state(), "n/a")

    def test_parses_yes_and_no(self):
        mod = load_module()

        class R:
            def __init__(self, out):
                self.stdout = out

        for out, want in (("yes\n", "yes"), ("no\n", "no"), ("", "n/a"), ("weird", "n/a")):
            with patch.object(mod.subprocess, "run", return_value=R(out)):
                self.assertEqual(mod._time_sync_state(), want)


if __name__ == "__main__":
    unittest.main()
