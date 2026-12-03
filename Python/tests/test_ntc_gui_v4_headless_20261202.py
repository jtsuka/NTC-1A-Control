"""Headless regression for GUI v4.0 (needs pygame + pyserial; no display or serial hardware).

Run:  python3 -m unittest discover -s Python/tests -p 'test_ntc_gui_v4_headless_20261202.py' -v
What it checks (see docs/GUI_2ch_spec_v0.3.md):
  - user mode: SEND is one tap, RESET / SENS ADJ need the confirm dialog, CANCEL sends nothing
  - mode switch: user->maint asks, maint->user does not; typed values and the log are kept
  - maint mode: SEND CH2 / RESET CH2 do nothing while CH2 is not connected (stage 1)
  - SHUTDOWN: the evidence log already has NOTE SHUTDOWN and STOP when `systemctl poweroff` is called
  - refused poweroff: the log is reopened and the GUI keeps running
  - startup: a previous log without STOP is noted as PREV_LOG_NO_STOP
"""
import json
import os
import pathlib
import subprocess
import sys
import tempfile
import unittest

try:
    import pygame  # noqa: F401
    import serial  # noqa: F401
    HAVE = True
except ImportError:
    HAVE = False

HERE = pathlib.Path(__file__).resolve().parent
GUI = HERE.parent / "ntc_pygame_ui.py"
HARNESS = HERE / "gui_v4_headless_harness.py"


def run(scenario, extra=(), env_extra=None, prelog=None):
    out = pathlib.Path(tempfile.mkdtemp(prefix="ntcgui_"))
    if prelog:
        (out / "logs").mkdir()
        (out / "logs" / "rxlog_20261201_100000.csv").write_text(prelog, encoding="utf-8")
    env = dict(os.environ, SDL_VIDEODRIVER="dummy", SDL_AUDIODRIVER="dummy", NTC_SCREEN_SIZE="800x480")
    env.update(env_extra or {})
    r = subprocess.run([sys.executable, str(HARNESS), str(GUI), scenario, str(out), *extra],
                       capture_output=True, text=True, timeout=120, env=env, cwd=str(GUI.parent))
    facts = json.loads((out / "facts.json").read_text(encoding="utf-8")) if (out / "facts.json").exists() else {}
    return r, facts


@unittest.skipUnless(HAVE, "pygame / pyserial not installed")
class GuiV4(unittest.TestCase):
    def test_user_mode_send_reset_adj(self):
        r, f = run("user_main")
        self.assertEqual(f["errors"], [], r.stderr)
        self.assertEqual(f["vals"]["1"], {"tens": "20", "preset": "500000"})
        self.assertEqual(f["send_writes"], 1)                      # SEND = one tap
        self.assertTrue(f["reset_dialog_open"])
        self.assertEqual(f["reset_writes_before_ok"], 0)           # RESET waits for the dialog
        self.assertEqual(f["reset_writes_after_cancel"], 0)
        self.assertEqual(f["reset_writes_after_ok"], 1)
        self.assertTrue(f["tx_adj"]["ok"])

    def test_manual_shots_scenario_saves_all_screens(self):
        out = pathlib.Path(tempfile.mkdtemp(prefix="ntcms_"))
        env = dict(os.environ, SDL_VIDEODRIVER="dummy", SDL_AUDIODRIVER="dummy", NTC_SCREEN_SIZE="800x480")
        r = subprocess.run([sys.executable, str(HARNESS), str(GUI), "manual_shots", str(out)],
                           capture_output=True, text=True, timeout=120, env=env, cwd=str(GUI.parent))
        f = json.loads((out / "facts.json").read_text(encoding="utf-8"))
        self.assertEqual(f["errors"], [], r.stderr)
        self.assertEqual(len(list(out.glob("ms*.png"))), 17)

    def test_user_mode_shows_last_action(self):
        # E11: the user sees what was sent last and whether it went out
        r, f = run("user_main")
        self.assertEqual(f["errors"], [], r.stderr)
        self.assertEqual(f["action_after_adj"]["label"], "SENS ADJ")
        self.assertTrue(f["action_after_adj"]["ok"])
        self.assertEqual(f["action_after_send"]["label"], "SEND")
        self.assertTrue(f["action_after_send"]["ok"])
        self.assertEqual(f["action_after_failed_send"]["label"], "SEND")
        self.assertFalse(f["action_after_failed_send"]["ok"])

    def test_cursor_hidden_and_audio_dummy(self):
        # E8: no mouse cursor on the kiosk screen; E9: SDL audio is off unless the environment says otherwise
        r, f = run("user_main", env_extra={"NTC_TEST_UNSET_AUDIO": "1"})
        self.assertEqual(f["errors"], [], r.stderr)
        self.assertFalse(f["cursor_visible"])
        self.assertEqual(f["audio_env"], "dummy")

    def test_cursor_can_be_shown_for_pc_check(self):
        r, f = run("user_main", env_extra={"NTC_SHOW_CURSOR": "1"})
        self.assertEqual(f["errors"], [], r.stderr)
        self.assertTrue(f["cursor_visible"])

    def test_mode_switch(self):
        r, f = run("mode_switch")
        self.assertEqual(f["errors"], [], r.stderr)
        self.assertTrue(f["maint_dialog"])
        self.assertEqual(f["mode_after_cancel"], "user")
        self.assertEqual(f["mode_after_yes"], "maint")
        self.assertEqual(f["vals_kept"]["1"], {"tens": "20", "preset": "50"})
        self.assertEqual(f["send_ch2_writes"], 0)                   # CH2 is not connected (stage 1)
        self.assertEqual(f["send_ch1_writes"], 1)
        self.assertTrue(f["dropdown_open"])                         # opens on press only
        self.assertEqual(f["mode_back_to_user"], "user")
        self.assertFalse(f["confirm_on_return"])                    # maint -> user: no dialog
        self.assertEqual(f["vals_after_return"]["1"], {"tens": "20", "preset": "50"})
        notes = f["final_log"]
        self.assertIn("UI MODE user->maint (menu)", notes)
        self.assertIn("UI MODE maint->user (menu)", notes)

    def test_maint_start_option(self):
        r, f = run("maint_start", extra=["--maint"])
        self.assertEqual(f["mode"], "maint", r.stderr)
        r, f = run("maint_start")
        self.assertEqual(f["mode"], "user")

    def test_shutdown_closes_log_first(self):
        r, f = run("poweroff")
        self.assertEqual(f["errors"], [], r.stderr)
        self.assertEqual(f["cmds"], [["systemctl", "poweroff", "--no-ask-password"]])
        at_cmd = f["csv_at_power_cmd"]
        self.assertIn("SHUTDOWN", at_cmd)                           # NOTE written ...
        self.assertIn(",STOP,", at_cmd)                             # ... and the log already closed
        self.assertEqual(f["power_requested"], "poweroff")

    def test_poweroff_refused_reopens_log(self):
        r, f = run("poweroff_refused", env_extra={"FAKE_SYSTEMCTL_RC": "1"})
        self.assertEqual(f["errors"], [], r.stderr)
        self.assertEqual(len(f["cmds"]), 2)                         # plain, then sudo -n
        self.assertIsNone(f["power_requested"])
        self.assertTrue(f["logger_alive"])
        self.assertIn("SHUTDOWN FAILED", f["final_log"])

    def test_previous_log_without_stop_is_noted(self):
        prelog = ("wall_time,mono_s,event,hex,wind_length,actual_tension,rx_status,detail\n"
                  "2026-12-01T10:00:00.000,0.001,START,,,,,x\n")
        r, f = run("prev_unclean", prelog=prelog)
        self.assertIn("PREV_LOG_NO_STOP rxlog_20261201_100000.csv", f["log"], r.stderr)

    def test_english_fallback_runs(self):
        r, f = run("maint_start", extra=["--maint"], env_extra={"NTC_JP_FONT": "none"})
        self.assertEqual(f["mode"], "maint", r.stderr)


if __name__ == "__main__":
    unittest.main()
