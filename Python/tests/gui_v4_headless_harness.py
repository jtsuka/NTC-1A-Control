"""Headless harness for ntc_pygame_ui.py (v4.0): scripted touch events, SDL dummy video, fake serial write and
fake systemctl. Used by test_ntc_gui_v4_headless_20261202.py; can also be run by hand to get screenshots:
  python3 gui_v4_headless_harness.py <path/to/ntc_pygame_ui.py> <scenario> <outdir> [extra gui args, e.g. --maint]
Scenarios: user_main mode_switch maint_start poweroff poweroff_refused prev_unclean manual_shots"""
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

def keep_rx():
    comm._telemetry = {"wind_length": 118520, "actual_tension": 512, "last_rx_time": time.monotonic()}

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
    """マニュアル用の画面を一括で保存する(実機の GUI コードそのものを描いた画像。カメラ写真ではない)。"""
    comm.ser = FakeSer(); keep_rx(); yield []; keep_rx(); yield []
    shot("ms01_user_wait_or_ok")
    yield click(*USER["k5"]); yield click(*USER["k0"]); yield []; shot("ms02_user_typed")
    yield click(*USER["send"]); yield []; keep_rx(); yield []; shot("ms03_user_after_send")
    yield click(*USER["reset"]); yield []; shot("ms04_user_reset_confirm"); yield click(*DLG["cancel"]); yield []
    yield click(*USER["adj"]); yield []; shot("ms05_user_adj_confirm"); yield click(*DLG["cancel"]); yield []
    comm._telemetry = {"wind_length": 118520, "actual_tension": 512, "last_rx_time": time.monotonic() - 3600}
    yield []; yield []; shot("ms06_user_rx_lost")
    keep_rx(); g["clock_state"]["sync"] = False; yield []; shot("ms07_user_time_unsynced")
    g["clock_state"]["sync"] = True
    yield click(*USER["menu"]); yield []; shot("ms08_menu_user")
    yield click(*MENU["reboot"]); yield []; shot("ms09_reboot_confirm"); yield click(*DLG["cancel"]); yield []
    yield click(*MENU["poweroff"]); yield []; shot("ms10_poweroff_confirm"); yield click(*DLG["cancel"]); yield []
    yield click(*MENU["mode"]); yield []; shot("ms11_maint_confirm"); yield click(*DLG["yes"]); yield []; keep_rx(); yield []
    shot("ms12_maint_main")
    yield click(*MAINT["send1"]); yield []; keep_rx(); yield []; shot("ms13_maint_after_send")
    yield click(*MAINT["reset1"]); yield []; shot("ms14_maint_reset_confirm"); yield click(*DLG["yes"]); yield []; keep_rx(); yield []
    shot("ms15_maint_after_reset")
    yield click(*MAINT["menu"]); yield []; shot("ms16_menu_maint")
    yield click(*MENU["wifi"]); yield []; yield []; shot("ms17_menu_maint_wifi")

SC = {"user_main": S_user_main, "mode_switch": S_mode_switch, "maint_start": S_maint_start, "poweroff": S_poweroff,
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
sys.argv = [GUI, "--log-dir", str(LOGDIR)] + EXTRA
try:
    exec(compile(open(GUI, encoding="utf-8").read(), GUI, "exec"), g)
except SystemExit:
    pass
facts["final_log"] = logtext()
(OUT / "facts.json").write_text(json.dumps(facts, ensure_ascii=False, indent=1, default=str), encoding="utf-8")
print("DONE", SCEN, "errors:", len(facts["errors"]))
