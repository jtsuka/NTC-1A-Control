"""CH2 (stage 2, 2026-12-06): ChannelLink parsing/TX, rxlog ch=2 tagging, and the GUI with a fake second port.
Run: python3 -m unittest test_ntc_ch2_link_20261206.py   (from Python/tests)"""
import json, os, pathlib, subprocess, sys, tempfile, unittest, time
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
try:
    import pygame, serial  # noqa: F401
    HAVE = True
except ImportError:
    HAVE = False
GUI, HARNESS = HERE.parent / "ntc_pygame_ui.py", HERE / "gui_v4_headless_harness.py"


def run(scn, *extra):
    out = pathlib.Path(tempfile.mkdtemp(prefix="ntcch2_"))
    env = dict(os.environ, SDL_VIDEODRIVER="dummy", SDL_AUDIODRIVER="dummy", NTC_SCREEN_SIZE="800x480")
    r = subprocess.run([sys.executable, str(HARNESS), str(GUI), scn, str(out), *extra], capture_output=True,
                       text=True, timeout=120, env=env, cwd=str(GUI.parent))
    return r, json.loads((out / "facts.json").read_text(encoding="utf-8"))


@unittest.skipUnless(HAVE, "pygame / pyserial not installed")
class ChannelLinkUnit(unittest.TestCase):
    def setUp(self):
        import NTC_1A_channel_link as m
        self.l = m.ChannelLink(2)
        self.events = []
        self.l.set_log_hook(lambda k, d, i: self.events.append((k, bytes(d), dict(i))))

    def test_frame_decoded_and_tagged(self):
        self.assertEqual(self.l.get_telemetry()["rx_status"], "WAIT")
        self.l.feed(bytes([0x17, 0x05, 0x01, 0x07, 0x03, 0x7F]))
        t = self.l.get_telemetry()
        self.assertEqual((t["wind_length"], t["actual_tension"], t["rx_status"]), (10523, 37, "OK"))
        self.assertTrue(all(i["ch"] == 2 for _, _, i in self.events))

    def test_split_frame_and_noise(self):
        self.l.feed(bytes([0x17, 0x05, 0x01])); self.assertIsNone(self.l.get_telemetry()["wind_length"])
        self.l.feed(bytes([0x07, 0x03, 0x7F])); self.assertEqual(self.l.get_telemetry()["actual_tension"], 37)

    def test_lost_after_timeout(self):
        self.l.feed(bytes([0x17, 0x05, 0x01, 0x07, 0x03, 0x7F]))
        self.l._telemetry["last_rx_time"] = time.monotonic() - 3600
        self.assertEqual(self.l.get_telemetry()["rx_status"], "LOST")

    def test_tx_without_port_fails(self):
        self.assertFalse(self.l.send_tension(10))
        self.assertFalse(self.l.send_reset(100, 10))

    def test_bad_port_does_not_raise(self):
        self.assertFalse(self.l.start("/dev/does-not-exist-ntc"))
        self.assertFalse(self.l.is_open())

    def test_range_check(self):
        class S:
            is_open = True
            def __init__(s): s.o = []
            def write(s, b): s.o.append(list(b))
            def flush(s): pass
        self.l.ser = S()
        self.assertFalse(self.l.send_tension(256)); self.assertFalse(self.l.send_reset(16777216, 1))
        self.assertTrue(self.l.send_tension(255)); self.assertEqual(len(self.l.ser.o), 1)


@unittest.skipUnless(HAVE, "pygame / pyserial not installed")
class GuiCh2(unittest.TestCase):
    def test_user_mode_ch2(self):
        r, f = run("ch2_user"); self.assertEqual(f["errors"], [], r.stderr)
        self.assertEqual((f["link_before"], f["link_after"]), (1, 2))
        self.assertEqual(f["ch2_status"], "OK"); self.assertEqual(f["ch2_tel"]["wind_length"], 10523)
        self.assertEqual((f["ch1_send_writes"], f["ch2_send_writes"]), (1, 1))
        self.assertEqual(f["ch2_after_adj_writes"], 2); self.assertEqual(f["ch2_status_lost"], "LOST")
        self.assertIn(",ch=2 ", f["log"])

    def test_maint_mode_ch2_and_port_none(self):
        r, f = run("ch2_maint", "--maint"); self.assertEqual(f["errors"], [], r.stderr)
        self.assertEqual((f["send2_ch1_writes"], f["send2_ch2_writes"]), (0, 1))   # CH2 button never writes CH1
        self.assertEqual(f["reset2_ch1_writes"], 0)
        self.assertTrue(f["dd2_expanded"]); self.assertEqual(f["dd2_options"][0], "(none)")
        self.assertFalse(f["ch2_open_after_none"])

    def test_no_ch2_device(self):
        r, f = run("ch2_none"); self.assertEqual(f["errors"], [], r.stderr)
        self.assertFalse(f["ch2_on"]); self.assertEqual(f["link"], 1); self.assertEqual(f["writes"], 1)


if __name__ == "__main__":
    unittest.main()
