"""Headless harness for ntc_pygame_ui.py (v4.0): scripted touch events, SDL dummy video, fake serial write and
fake systemctl. Used by test_ntc_gui_v4_headless_20261202.py; can also be run by hand to get screenshots:
  python3 gui_v4_headless_harness.py <path/to/ntc_pygame_ui.py> <scenario> <outdir> [extra gui args, e.g. --maint]
Scenarios: user_main mode_switch maint_start poweroff poweroff_refused prev_unclean manual_shots ch2_user ch2_maint ch2_none"""
import os, sys, json, time, types, subprocess, pathlib, shutil
os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
if not os.environ.get("NTC_TEST_UNSET_AUDIO"):
    os.environ.setdefault("SDL_AUDIODRIVER", "dummy")   # NTC_TEST_UNSET_AUDIO=1: leave it to the GUI (E9 check)
GUI, SCEN, OUT = sys.argv[1], sys.argv[2], pathlib.Path(sys.argv[3]); EXTRA = sys.argv[4:]
OUT.mkdir(parents=True, exist_ok=True)
os.environ.setdefault("NTC_SCREEN_SIZE", "800x480")
sys.path.insert(0, str(pathlib.Path(GUI).resolve().parent))
import pygame
import NTC_1A_serial_comm_v3_6_beta as comm

facts = {"writes": [], "cmds": [], "csv_at_power_cmd": None, "errors": []}
comm._write_bytes = lambda tx, tag="TX": (facts["writes"].append(list(tx)) or True)
class FakeSer: is_open = True
class FakeSer2:
    """CH2 の USB-TTL の代わり(書き込みを覚える)。"""
    is_open = True; port = "/dev/ttyUSB1"
    def __init__(self): self.out = []
    def write(self, b): self.out.append(list(b)); return len(b)
    def flush(self): pass
    def close(self): self.is_open = False
FRAME_OK = bytes([0x17, 0x05, 0x01, 0x07, 0x03, 0x7F])      # WIND 10523 / TENSION 37
LOGDIR = OUT / "logs"
SYS_RC = int(os.environ.get("FAKE_SYSTEMCTL_RC", "0"))
_real_run = subprocess.run
def fake_run(cmd, *a, **k):
    if cmd and cmd[0] in ("systemctl", "sudo"):
        facts["cmds"].append(list(cmd))
        files = sorted(LOGDIR.glob("rxlog_*.csv"))
        if files and facts["csv_at_power_cmd"] is None:
            facts["csv_at_power_cmd"] = files[-1].read_text(encoding="utf-8", errors="replace")
        return subprocess.CompletedProcess(cmd, SYS_RC, "", "refused" if SYS_RC else "")
    return _real_run(cmd, *a, **k)
subprocess.run = fake_run

g = {"__name__": "__main__", "__file__": str(pathlib.Path(GUI).resolve())}
def click(x, y):
    pos = (round(x * g["SX"]), round(y * g["SY"]))
    return [pygame.event.Event(pygame.MOUSEBUTTONDOWN, pos=pos, button=1), pygame.event.Event(pygame.MOUSEBUTTONUP, pos=pos, button=1)]
def shot(name):
    pygame.image.save(pygame.display.get_surface(), str(OUT / f"{name}.png"))
def snap(name, val): facts[name] = val

# 画面上のボタンの中心(設計座標)
USER = dict(k7=(54, 226), k0=(151, 388), k2=(152, 334), k5=(152, 280), enter=(431, 334), clear=(431, 280),
            adj=(431, 226), menu=(431, 388), send=(675, 253), reset=(675, 361))
MAINT = dict(k7=(54, 248), k0=(151, 410), k2=(152, 358), k5=(152, 304), enter=(431, 358), clear=(431, 304),
             adj=(431, 250), menu=(431, 410), send1=(614, 275), send2=(736, 275), reset1=(614, 383), reset2=(736, 383))
MENU = dict(back=(716, 28), mode=(133, 86), wifi=(133, 138), wsetup=(133, 190), reboot=(133, 242), poweroff=(133, 294),
            run=(309, 138), stop=(395, 138), mark=(481, 138), safe_on=(331, 190), port=(395, 84), test=(395, 242))
DLG = dict(cancel=(278, 298), yes=(518, 298))

def keep_rx(wl=118520, adc=512):
    comm._telemetry = {"wind_length": wl, "actual_tension": adc, "last_rx_time": time.monotonic()}

def keep_rx2(wl=20310, adc=240):
    g["ch2_link"]._telemetry = {"wind_length": wl, "actual_tension": adc, "last_rx_time": time.monotonic()}

def _clean_log():
    g["log_lines"].clear()
    g["port_dropdown"].options = ["/dev/ttyUSB1"]                       # 実機の表示に合わせる(撮影用): CH1 = FTDI
    g["port_dropdown"].active_option = 0
    g["port2_dropdown"].options = ["(none)", "/dev/ttyUSB0", "/dev/ttyUSB1"]   # CH2 = Prolific
    g["port2_dropdown"].active_option = 1

def logtext():
    files = sorted(LOGDIR.glob("rxlog_*.csv"))
    return "".join(f.read_text(encoding="utf-8", errors="replace") for f in files)

def S_user_main():
    comm.ser = FakeSer(); keep_rx()
    yield []; keep_rx(); yield []
    shot("user_main")
    snap("cursor_visible", pygame.mouse.get_visible()); snap("audio_env", os.environ.get("SDL_AUDIODRIVER"))
    yield click(*USER["k2"]); yield click(*USER["k0"]); yield []          # SET TENSION = 20
    yield click(*USER["enter"])                                           # -> PRESET
    for _ in range(1): yield click(*USER["k5"])
    yield click(*USER["k0"]); yield click(*USER["k0"]); yield click(*USER["k0"]); yield click(*USER["k0"]); yield click(*USER["k0"]); yield []
    snap("vals", dict(g["ch_vals"]))
    shot("user_typed")
    n0 = len(facts["writes"]); yield click(*USER["send"]); yield []
    snap("action_after_first_send", dict(g["last_action"]) if g["last_action"] else None)
    snap("send_writes", len(facts["writes"]) - n0)
    n0 = len(facts["writes"]); yield click(*USER["reset"]); yield []
    snap("reset_dialog_open", g["confirm_dlg"] is not None); snap("reset_writes_before_ok", len(facts["writes"]) - n0)
    shot("user_reset_confirm")
    yield click(*DLG["cancel"]); yield []
    snap("reset_writes_after_cancel", len(facts["writes"]) - n0)
    yield click(*USER["reset"]); yield click(*DLG["yes"]); yield []
    snap("reset_writes_after_ok", len(facts["writes"]) - n0)
    yield click(*USER["adj"]); yield []; shot("user_adj_confirm"); yield click(*DLG["yes"]); yield []
    snap("tx_adj", g["last_tx"]["adj"])
    snap("action_after_adj", dict(g["last_action"]))
    yield click(*USER["send"]); yield []; keep_rx(); yield []
    snap("action_after_send", dict(g["last_action"])); shot("user_after_send")
    comm._write_bytes = lambda tx, tag="TX": False                          # the port refuses: SEND must say so
    yield click(*USER["send"]); yield []; keep_rx(); yield []
    snap("action_after_failed_send", dict(g["last_action"])); shot("user_send_failed")

def S_mode_switch():
    comm.ser = FakeSer(); keep_rx(); yield []; keep_rx()
    yield click(*USER["k2"]); yield click(*USER["k0"]); yield []
    yield click(*USER["menu"]); yield []; snap("screen_after_menu", g["ui_screen"]); shot("menu_user")
    yield click(*MENU["mode"]); yield []; snap("maint_dialog", g["confirm_dlg"] is not None); shot("maint_confirm")
    yield click(*DLG["cancel"]); yield []; snap("mode_after_cancel", g["ui_mode"])
    yield click(*MENU["mode"]); yield click(*DLG["yes"]); yield []; keep_rx(); yield []
    snap("mode_after_yes", g["ui_mode"]); snap("screen_after_yes", g["ui_screen"]); snap("vals_kept", dict(g["ch_vals"]))
    shot("maint_main")
    yield click(*MAINT["enter"]); yield click(*MAINT["k5"]); yield click(*MAINT["k0"]); yield []
    n0 = len(facts["writes"]); yield click(*MAINT["send2"]); yield []; snap("send_ch2_writes", len(facts["writes"]) - n0)
    yield click(*MAINT["send1"]); yield []; snap("send_ch1_writes", len(facts["writes"]) - n0); keep_rx(); yield []
    shot("maint_after_send")
    yield click(*MAINT["reset1"]); yield []; shot("maint_reset_confirm"); yield click(*DLG["yes"]); yield []
    yield click(*MAINT["menu"]); yield []; shot("menu_maint")
    yield click(*MENU["wifi"]); yield []; shot("menu_maint_wifi_on"); yield click(*MENU["wifi"]); yield []
    yield click(*MENU["port"]); yield []; shot("menu_maint_port_open"); snap("dropdown_open", g["port_dropdown"].expanded)
    yield click(*MENU["port"]); yield []
    yield click(*MENU["mark"]); yield []
    yield click(*MENU["mode"]); yield []; snap("mode_back_to_user", g["ui_mode"]); snap("confirm_on_return", g["confirm_dlg"] is not None)
    snap("vals_after_return", dict(g["ch_vals"])); snap("log", logtext())

def S_maint_start():
    comm.ser = FakeSer(); keep_rx(); yield []; keep_rx(); yield []
    snap("mode", g["ui_mode"]); shot("maint_start")

def S_poweroff():
    comm.ser = FakeSer(); keep_rx(); yield []
    yield click(*USER["menu"]); yield []; yield click(*MENU["poweroff"]); yield []; shot("poweroff_confirm")
    yield click(*DLG["yes"]); yield []; yield []
    snap("power_requested", g["power_requested"]); shot("poweroff_overlay"); snap("log", logtext())

def S_poweroff_refused():
    comm.ser = FakeSer(); keep_rx(); yield []
    yield click(*USER["menu"]); yield []; yield click(*MENU["poweroff"]); yield []
    yield click(*DLG["yes"]); yield []; yield []
    snap("power_requested", g["power_requested"]); snap("logger_alive", g["logger"] is not None and g["logger"].healthy)
    snap("log", logtext()); shot("poweroff_refused")

def S_prev_unclean():
    yield []; yield []; snap("log", logtext())

def S_manual_shots():
    """マニュアル用の画面を一括で保存する(実機の GUI コードそのものを描いた画像。カメラ写真ではない)。
    v4.1.0: CH2 がつながった状態(CH2 = 疑似ポート)で撮る。CH2 が未接続の画面は ms01b / ms01c。"""
    comm.TELEMETRY_LOST_TIMEOUT_SEC = 600.0            # 遅い Pi でも、撮影の途中で LOST にならないように
    comm.ser = FakeSer(); comm._telemetry = {}
    l2 = g["ch2_link"]
    yield []; yield []; _clean_log(); shot("ms01b_user_ch2_nolink")                 # CH2 は未接続、CH1 は WAIT
    l2.ser = FakeSer2(); l2.port = "/dev/ttyUSB0"; l2._telemetry = {"wind_length": None, "actual_tension": None, "last_rx_time": None}
    g["port2_dropdown"].select("/dev/ttyUSB0")
    yield []; yield []; _clean_log(); shot("ms00_user_wait")
    keep_rx(); keep_rx2(); yield []; keep_rx(); keep_rx2(); yield []
    _clean_log(); shot("ms01_user_ok")
    yield click(*USER["k5"]); yield click(*USER["k0"]); yield []
    yield click(*USER["enter"]); yield click(*USER["enter"]); yield click(*USER["k2"]); yield click(*USER["k5"]); yield []
    yield click(*USER["enter"]); yield click(*USER["enter"]); yield []; _clean_log(); shot("ms02_user_typed")
    yield click(*USER["send"]); yield []; keep_rx(); keep_rx2(); yield []; _clean_log(); shot("ms03_user_after_send")
    yield click(*USER["reset"]); yield []; _clean_log(); shot("ms04_user_reset_confirm"); yield click(*DLG["cancel"]); yield []
    yield click(*USER["adj"]); yield []; _clean_log(); shot("ms05_user_adj_confirm"); yield click(*DLG["cancel"]); yield []
    keep_rx(); comm._telemetry["last_rx_time"] = time.monotonic() - 3600; keep_rx2()
    yield []; yield []; _clean_log(); shot("ms06b_user_ch1_lost")                    # CH1 だけ LOST
    keep_rx(); l2._telemetry["last_rx_time"] = time.monotonic() - 3600
    yield []; yield []; _clean_log(); shot("ms06c_user_ch2_lost")                    # CH2 だけ LOST
    comm._telemetry["last_rx_time"] = time.monotonic() - 3600
    yield []; yield []; _clean_log(); shot("ms06_user_rx_lost")                      # 両方 LOST
    keep_rx(); keep_rx2(); g["clock_state"]["sync"] = False; yield []; _clean_log(); shot("ms07_user_time_unsynced")
    g["clock_state"]["sync"] = True
    yield click(*USER["menu"]); yield []; _clean_log(); shot("ms08_menu_user")
    yield click(*MENU["reboot"]); yield []; _clean_log(); shot("ms09_reboot_confirm"); yield click(*DLG["cancel"]); yield []
    yield click(*MENU["poweroff"]); yield []; _clean_log(); shot("ms10_poweroff_confirm"); yield click(*DLG["cancel"]); yield []
    yield click(*MENU["mode"]); yield []; _clean_log(); shot("ms11_maint_confirm"); yield click(*DLG["yes"]); yield []; keep_rx(); keep_rx2(); yield []
    _clean_log(); shot("ms12_maint_main")
    for tag, wl, adc in (("ms12a_maint_adc91", 0, 91), ("ms12b_maint_adc162", 0, 162), ("ms12c_maint_adc1023", 12, 1023)):
        keep_rx(wl, adc); keep_rx2(wl, adc); yield []; keep_rx(wl, adc); keep_rx2(wl, adc); yield []; _clean_log(); shot(tag)
    keep_rx(); keep_rx2(); yield []
    yield click(*MAINT["send1"]); yield []; keep_rx(); keep_rx2(); yield []; _clean_log(); shot("ms13_maint_after_send")
    yield click(*MAINT["send2"]); yield []; keep_rx(); keep_rx2(); yield []; _clean_log(); shot("ms13b_maint_after_send_ch2")
    yield click(*MAINT["reset1"]); yield []; _clean_log(); shot("ms14_maint_reset_confirm"); yield click(*DLG["yes"]); yield []; keep_rx(); keep_rx2(); yield []
    _clean_log(); shot("ms15_maint_after_reset")
    yield click(*MAINT["menu"]); yield []; _clean_log(); shot("ms16_menu_maint")
    yield click(268 + 125, 296); yield []; _clean_log(); yield []; shot("ms16b_menu_ch2_port_open")
    yield click(268 + 125, 296); yield []; g["port_dropdown"].expanded = False; g["port2_dropdown"].expanded = False
    yield click(*MENU["wifi"]); yield []; yield []; _clean_log(); shot("ms17_menu_maint_wifi")
    yield click(*MENU["back"]); yield []; yield click(*USER["menu"]); yield []
    yield click(*MENU["wsetup"]); yield []; yield []; yield []; _clean_log(); shot("ms18_wifi_setup")

def ch2_up():
    """CH2 のポートが開いた状態にして、受信を 1 フレーム入れる。"""
    l = g["ch2_link"]; l.ser = FakeSer2(); l.port = "/dev/ttyUSB1"; l.feed(FRAME_OK)
    return l

def S_ch2_user():
    comm.ser = FakeSer(); keep_rx(); yield []
    snap("link_before", g["link_count"]()); snap("ch2_on_before", g["ch2_on"]()); shot("ch2u_01_unused")
    l = ch2_up(); keep_rx(); yield []; keep_rx(); yield []
    snap("link_after", g["link_count"]()); snap("ch2_on_after", g["ch2_on"]()); snap("ch2_status", l.get_telemetry()["rx_status"])
    snap("ch2_tel", {k: v for k, v in l.get_telemetry().items() if k != "last_rx_time"})
    shot("ch2u_02_ok")
    yield click(*USER["k2"]); yield click(*USER["k0"]); yield []                 # SET TENSION = 20 (CH1)
    yield click(*USER["enter"]); yield click(*USER["enter"])                      # -> CH2 tens
    yield click(*USER["k5"]); yield click(*USER["k0"]); yield []
    snap("vals", dict(g["ch_vals"])); shot("ch2u_03_typed")
    n0 = len(facts["writes"]); l.ser.out.clear()
    yield click(*USER["send"]); yield []
    snap("ch1_send_writes", len(facts["writes"]) - n0); snap("ch2_send_writes", len(l.ser.out))
    yield click(*USER["adj"]); yield click(*DLG["yes"]); yield []
    snap("ch2_after_adj_writes", len(l.ser.out))
    l._telemetry["last_rx_time"] = time.monotonic() - 3600; yield []; yield []; keep_rx(); shot("ch2u_04_lost")
    snap("ch2_status_lost", l.get_telemetry()["rx_status"])
    snap("log", logtext())

def S_ch2_maint():
    comm.ser = FakeSer(); keep_rx(); yield []
    l = ch2_up(); keep_rx(); yield []; keep_rx(); yield []
    shot("ch2m_01_main")
    yield click(*MAINT["enter"]); yield click(*MAINT["enter"]); yield click(*MAINT["k7"]); yield []
    n0 = len(facts["writes"]); l.ser.out.clear()
    yield click(*MAINT["send2"]); yield []
    snap("send2_ch1_writes", len(facts["writes"]) - n0); snap("send2_ch2_writes", len(l.ser.out)); snap("tx2", g["last_tx"][2])
    yield click(*MAINT["reset2"]); yield click(*DLG["yes"]); yield []
    snap("reset2_ch2_writes", len(l.ser.out)); snap("reset2_ch1_writes", len(facts["writes"]) - n0)
    yield click(*MAINT["menu"]); yield []; shot("ch2m_02_menu")
    yield click(268 + 125, 296); yield []; shot("ch2m_03_ch2_dropdown_open")
    snap("dd2_expanded", g["port2_dropdown"].expanded); snap("dd2_options", list(g["port2_dropdown"].options))
    yield click(268 + 125, 296 + 40); yield []                                    # first entry = (none)
    snap("ch2_open_after_none", g["ch2_on"]()); shot("ch2m_04_after_none")
    yield click(*MENU["back"]); yield []; keep_rx(); yield []; shot("ch2m_05_main_disconnected")
    snap("send2_disabled", g["ch2_on"]() is False)
    snap("log", logtext())

def S_ch2_none():
    comm.ser = FakeSer(); keep_rx(); yield []; keep_rx(); yield []
    snap("ch2_on", g["ch2_on"]()); snap("link", g["link_count"]()); snap("allowed", g["CH2_ALLOWED"]); shot("ch2n_01")
    n0 = len(facts["writes"])
    yield click(*USER["send"]); yield []; snap("writes", len(facts["writes"]) - n0)

SC = {"ch2_user": S_ch2_user, "ch2_maint": S_ch2_maint, "ch2_none": S_ch2_none, "user_main": S_user_main, "mode_switch": S_mode_switch, "maint_start": S_maint_start, "poweroff": S_poweroff,
      "poweroff_refused": S_poweroff_refused, "prev_unclean": S_prev_unclean, "manual_shots": S_manual_shots}
gen = SC[SCEN]()
def fake_get():
    try:
        return next(gen)
    except StopIteration:
        raise SystemExit
    except Exception as e:           # a scenario error must not hang the GUI
        import traceback; facts["errors"].append(traceback.format_exc()); raise SystemExit
pygame.event.get = fake_get
# テストは本物のシリアルポートを開かない(Pi では by-path の実機アダプタが見えるため)。存在しないポートを既定にする。
_pre = []
if "--port" not in EXTRA: _pre += ["--port", "/dev/ntc-test-none"]
if "--port2" not in EXTRA and "--no-ch2" not in EXTRA: _pre += ["--port2", "/dev/ntc-test-none2"]
sys.argv = [GUI, "--log-dir", str(LOGDIR)] + _pre + EXTRA
try:
    exec(compile(open(GUI, encoding="utf-8").read(), GUI, "exec"), g)
except SystemExit:
    pass
facts["final_log"] = logtext()
(OUT / "facts.json").write_text(json.dumps(facts, ensure_ascii=False, indent=1, default=str), encoding="utf-8")
print("DONE", SCEN, "errors:", len(facts["errors"]))
