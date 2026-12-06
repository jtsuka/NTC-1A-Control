#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# ntc_pygame_ui.py  (single file name from v3.9.3; versions are Git tags, see below)
# NTC-1A メインコントローラ GUI(v4.0 から 2ch 画面。v4.1 から CH2 の通信も動く)。
#
# v4.1.0 BETA (2026-12-06): 段階2。CH2 に 2 本目の USB-TTL をつなぎ、CH2 の状態を出す。
# - 通信は CH ごとに 1 つの部品(NTC_1A_channel_link.ChannelLink)。CH1 は従来の通信モジュールのまま(変更なし)。
# - 起動時のポート: CH1 は --port、なければ USB の口 1.1(by-path、FTDI)、なければ従来の自動検出。CH2 は --port2、なければ USB の口 1.2(by-path、Prolific)。
#   by-path は「Pi のどの USB の口か」で決まる名前。ttyUSB0/1 は起動のたびに入れ替わりうるので、起動時に by-path から解決する。
#   CH2 を使わないときは --no-ch2。
# - 状態帯: CH2 RX が OK / WAIT / LOST を出す(つながっていないときは 未接続 / 未使用)。LINK はつながっている数。
# - 保守モードの MENU: CH1 PORT と CH2 PORT を別々に選べる(CH2 は切り離しもできる)。同じポートは両方に選べない。
# - SEND / RESET は CH2 がつながっているときだけ押せる。利用者モードの SEND / RESET / SENS ADJ は、つながっている CH すべてへ送る。
# - CH2 の送り方(HYPOTHESIS、2 台目の ESP32 で未確認): CH2 の値を、フレームの CH1 の欄に入れて、2 本目のポートへ送る。
# - ログ: CH2 の行は detail が `ch=2 ` で始まる(CH1 の行は従来どおり)。STATUS も CH2 の分が出る。
#
# v4.0.2 BETA (2026-12-03): 利用者モードの画面下に「最後の操作」の 1 行を追加(E11)。SEND / RESET / SENS ADJ の名前と時刻、
#   「送信しました」(緑)/「送信できませんでした。保守担当へ」(赤)。送信しましたは Pi が送り出したという意味で、TC106 の受領ではない。
#
# v4.0.1 BETA (2026-12-02): マウスカーソルを消す(E8。PC 確認用は NTC_SHOW_CURSOR=1)。SDL の音声を dummy にして
#   ALSA underrun の警告を止める(E9。SDL_AUDIODRIVER を先に指定すればそちらが優先)。画面・通信・ログは変更なし。
#
# v4.0.0 BETA (2026-12-02; BASE = v3.9.3 BETA): 2ch 画面 / 利用者・保守モード / 日本語 / SHUTDOWN
# - 画面を 800x480 の設計座標(実画面へ拡大縮小)で作り直した。上段=状態帯、中段=CH1/CH2 の枠、
#   下段=テンキーとボタン。通信モジュール(NTC_1A_serial_comm_v3_6_beta)は変更していない。
#   段階1のため送信は CH1 のみ。CH2 は「未使用/未接続(デモ)」の破線枠で、押せない。
# - 2 つのモード: 利用者モード(既定)と保守モード(--maint で起動、または MENU から実行中に切替)。
#   利用者→保守は確認画面つき、保守→利用者は1タップ。切替で通信・ログ・入力値は止めない/消さない。
#   切替はログに NOTE として残る。保守モードは TENS ADC(0..1023、gf 換算しない)と COUNT(受信した
#   巻取り長)を読み取り専用で表示し、SEND/RESET を CH 別にする。
# - 日本語表示: 日本語フォントを探して使う(NTC_JP_FONT 環境変数 > Python/fonts/ > OS のフォント)。
#   見つからなければ英語表記にする(画面が出なくなることはない)。導入手順は Pi/install_jp_font.sh。
# - EXIT ボタンは廃止し、MENU に「電源断(SHUTDOWN)」を置いた。確認画面のあと、ログを閉じて
#   (NOTE SHUTDOWN -> STOP/SUMMARY -> fsync -> sync)から systemctl poweroff を呼ぶ。
#   REBOOT も同じ手順(MENU から)。電源断/再起動が OS に断られたときは、ログを開き直して続行する。
#   (v3.9.3 までは、60 秒待ちで UI が戻ってもログが閉じたままだった。これも開き直す。)
# - 起動時に、直前のログ(~/ntc_logs の最新ファイル)に STOP 行があるかを調べ、無ければ
#   NOTE PREV_LOG_NO_STOP としてログに残す(電源を直接切った/落ちた疑いの目印)。
# - ESC キーは従来どおりで、確認画面/MENU を閉じ、メイン画面では GUI を終了する(ログは閉じる)。
# - ポート選択のドロップダウンは、タッチの「押す」だけで開閉する(従来のコードは、離すときにも反応するため、
#   開いてすぐ閉じる読みだった。実機未確認)。保守モードの MENU にある。
# - SET COUNT 欄は廃止した(従来から送信には使われていなかった)。入力は SET TENSION と PRESET
#   (= 従来の SET LENGTH)。TENS ADC の名前と単位なしの扱いは従来どおり。
# - 試験用: 環境変数 NTC_SCREEN_SIZE=800x480 で画面サイズを指定できる(PC での確認用)。
#
# v3.9.3 BETA (2026-11-28; BASE = v3.9.2 BETA, tag gui-v3.9.2-beta):
# - The GUI is now ONE file, ntc_pygame_ui.py. Which revision runs is shown by the
#   build id = `git describe --tags --always --dirty` (small text, bottom-left;
#   also in the log START line as build=...). No behaviour change otherwise.
#   Older GUI files are in Python/OLD/gui/ (history stays in Git).
#
# v3.9.2 BETA (2026-11-28; BASE = v3.9.1 BETA, SHA256 prefix 22968d3a6b363444):
# - REBOOT: close the evidence log BEFORE asking the OS to reboot. On the real
#   Pi (v3.9.1) the CSV ended at NOTE,REBOOT with no STOP/SUMMARY because
#   logind stops the GUI session as soon as the reboot starts (journal 18:13:22),
#   while a SIGTERM sent alone does write STOP (tested on the real Pi).
#   New order: NOTE REBOOT -> detach hook -> logger.stop -> os.sync -> 0.5 s
#   wait -> reboot command. If the OS refuses, a new log part is opened and
#   REBOOT FAILED is noted. The SIGTERM handler is kept as a backup.
#
# v3.9.1 BETA (2026-11-28; BASE = v3.9 BETA, SHA256 abe1e9dd17a4bc2c):
# - Fix WIFI SETUP SAVE for a NEW network. The `connection add` call passed the
#   internal label 'psk' as wifi-sec.key-mgmt, which nmcli rejects ("failed to
#   modify 802-11-wireless-security.key-mgmt ... not valid"); NetworkManager's
#   value for WPA/WPA2-personal is 'wpa-psk' ('sae' for WPA3 was already right).
#   Found on the real Pi on 2026-11-28; the v3.9 headless test used an nmcli
#   stand-in that did not validate values (now it does). Nothing else changed.
#
# v3.9 BETA (2026-11-28; BASE = v3.8 BETA, SHA256 6fe255d2c88f9453):
# - Add WIFI SETUP: a full-screen page to join a Wi-Fi network from the touch
#   panel alone (no keyboard, no ssh). Step 1: pick an SSID from the list of
#   networks around the Pi (2.4 GHz only, because the Pi Zero 2 W has no 5 GHz;
#   strongest first; duplicates merged), or MANUAL to type one. Step 2: type the
#   password on an on-screen ANSI (US) keyboard (SHIFT, CAPS, symbols, SHOW
#   toggle). SAVE only stores the network as a NetworkManager profile and does
#   not touch the current connection; CONNECT NOW stores it and switches to it
#   (the current connection, and any ssh session, drops).
# - Implemented with `nmcli` (NetworkManager). If nmcli is refused for lack of
#   privilege it is retried once with `sudo -n`; any failure is shown on screen
#   and nothing else changes. The password is passed to nmcli as an argument
#   (visible to `ps` for a moment), is masked on screen, is never written to
#   the log / evidence log / stdout, and is cleared when the page closes. The
#   page closes by itself after 180 s without input.
# - Limits: ASCII only (ANSI keyboard), 2.4 GHz only, WPA/WPA2/WPA3-personal
#   and open networks only (802.1X / WEP rows are greyed out and refused).
#   Typing is accepted on touch release so a duplicate touch+mouse event pair
#   cannot type a key twice.
# - Layout only: EXIT / REBOOT / WIFI SCAN / WIFI SETUP are now evenly spaced
#   (pitch 0.13 of the screen height). REBOOT moved from y=0.18 to y=0.15 and
#   WIFI SCAN from y=0.36 to y=0.28; WIFI SETUP is at y=0.41. The gap between
#   EXIT and REBOOT is therefore 0.07 (was 0.10); REBOOT still needs a
#   confirmation tap.
# - Everything else is unchanged from v3.8.
#
# v3.8 BETA (2026-11-28; BASE = v3.7 BETA, SHA256 66a05427623de68d):
# - Add a WIFI SCAN button two steps below REBOOT, and a small readout panel
#   to its left. Tapping the button starts a live Wi-Fi link monitor (signal
#   strength in dBm with a GOOD / FAIR / WEAK / BAD label, SSID, frequency,
#   rx / tx bitrate, min..max signal since start, tx-failed count since
#   start); tapping it again (WIFI STOP) stops it and hides the panel.
#   Use it with the Pi on a battery to find where the signal is good enough.
# - The monitor only READS the link state of this Pi (`iw dev wlan0 link` and
#   `iw dev wlan0 station dump`, once per second, in a background thread). It
#   does not send anything to the ESP32 / TC106, does not change the Wi-Fi
#   settings, and does not touch the evidence log. Nothing runs until the
#   button is tapped.
# - The quality labels are a rough guide chosen for this project (GOOD >= -60,
#   FAIR >= -70, WEAK >= -80 dBm), not a standard.
# - Everything else (layout of existing parts, REBOOT, command path, RX
#   parsing, logging format, startup port selection) is unchanged from v3.7.
#
# v3.7 BETA (2026-11-25; BASE = v3.6 BETA, SHA256 cf23e596145e70bd):
# - 2026-11-26: the REBOOT button was moved one step further down (y 0.09 ->
#   0.18) so it is not easily hit by mistake next to EXIT. Layout only.
# - Add a REBOOT button under EXIT. It reboots this Raspberry Pi (the kiosk
#   host), nothing else: no command is sent to the ESP32 / TC106, and the
#   ESP32 and TC106 keep running while the Pi restarts.
# - Tapping REBOOT only opens a confirmation dialog (CANCEL / REBOOT). The
#   dialog cancels itself after 10 s and on ESC. Nothing is rebooted by a
#   single stray tap.
# - Reboot is requested with `systemctl reboot --no-ask-password`, falling
#   back to `sudo -n systemctl reboot`. If both are refused (e.g. missing
#   privilege) the GUI stays up, keeps logging and shows REBOOT FAILED.
# - SIGTERM / SIGHUP now end the GUI the same way EXIT does, so the
#   evidence log (CSV) is stopped, flushed and fsync'ed before the OS goes
#   down. (Before, a SIGTERM killed the process without closing the log.)
# - A NOTE line `REBOOT` is written to the evidence log when reboot is
#   accepted. Everything else (layout of existing parts, command path, RX
#   parsing, logging format, startup port selection) is unchanged from v3.6.
#
# v3.6 BETA (2026-11-23; successor of v2.6; BASE = v2.6):
# - Add receive/transmit evidence logging (NTC_1A_rxlog_v3_6_beta): raw bytes,
#   parsed Direction-B frames, RX status changes, dropped bytes, commands sent,
#   operator marks. CSV files under ~/ntc_logs (see --log-dir / --no-log).
# - Select NTC_1A_serial_comm_v3_6_beta (parsing identical to v1.3.5 BETA;
#   adds only an optional observer hook used by the logger).
# - Add three small mark buttons (RUN / STOP / MARK) that write NOTE lines.
# - Rename the on-screen label ACTUAL TENSION -> TENS ADC. The value is the
#   TC106's 16-sample average of the tension-sensor ADC input (tens_actual,
#   10-bit count 0..1023, not zero-corrected, not a force in gf). Only the
#   label text changes; the internal field key and all logic are unchanged.
# - Startup port selection (USB tty auto-detect, --port priority), command
#   path (SEND / RESET / SENS.ADJ / SAFE), layout of the existing fields,
#   hidden test panel and the 0..1023 tension display are unchanged from v2.6.
# - This file does not change the launcher, v2.4, v2.5 BETA or v2.6.
#
# v2.6 (2026-11-04):
# - 変更点は「起動時のシリアルポート選択」のみ。
#   --port を省略した場合、最初に見つかったUSB tty
#   (/dev/ttyACM* を優先、次に /dev/ttyUSB*)を起動時に開き、
#   ポート選択ドロップダウンの先頭にも表示する。
#   USB tty が無ければ v2.5 と同じく /dev/serial0 を使う。
#   --port を明示した場合は、常にその指定を優先する。
# - ドロップダウンの並び順は「起動ポート、USB tty、/dev/serial0、その他」。
# - 通信プロトコル、画面レイアウト、各コマンド、テレメトリ処理、
#   隠しTESTパネルは v2.5 から変更なし。
# - シリアル層は従来どおり NTC_1A_serial_comm_v1_3_5_beta を使用(未変更)。
#
# v2.5 BETA (2026-10-24):
# - NTC_1A_serial_comm_v1_3_5_beta を選択(方向B テンション 0..1023)。
# - 読み取り専用の ACTUAL_TENSION 表示を、既存のモニタ値ボックスに収める。
# - v2.4 のレイアウト、全コマンド、隠しTESTパネルの動作は維持。
# - 本ファイルは既定のGUIランチャーおよび v2.4 を変更しない。
#
# v2.4:
# - v2.3 の機能をベースに、プロトコルは変更しない。
# - 右側の ACTUAL/MONITOR 値ボックスだけを少し右へ移動し、
#   ラベルとの重なり(特に ACTUAL TENSION)を防ぐ。
# - 左側の SETTING 入力位置、テレメトリ処理、Boot Magic の扱い、
#   隠しPhase3回帰試験パネルは変更なし。
#
# 歴史的注記:
# 原典の Main ASM には実測値の表示ルーチンがあるが、調査した
# zhukongban.asm では disp_ten/disp_len を設定する経路に到達不能な
# 部分がある。本GUIは TC106 で確認済みのテレメトリ形式を直接使用しており、
# 原典のハードウェアが実行時に必ずそれらの表示モードに入っていたとは
# 主張しない。

import pygame, sys
import argparse
import os
import pathlib
import re
import signal
import subprocess
import threading
import time
import serial.tools.list_ports
from collections import deque
import NTC_1A_utils
import NTC_1A_serial_comm_v3_6_beta as comm
import NTC_1A_rxlog_v3_6_beta as rxlog
import NTC_1A_channel_link as chlink
from NTC_1A_serial_comm_v3_6_beta import (
    start_serial_thread, stop_serial, get_telemetry,
    send_phase3_reset, send_phase3_tension, send_phase3_safe, send_phase3_sensadj,
    send_test_checksum_ng, send_test_invalid_command,
    send_test_reset_early_detect, send_test_stage1_false_packet,
    send_raw_hex,
)

GUI_REVISION = "v4.1.0-beta"
GUI_BASE = "v3.9.3-beta"


def get_build_id():
    """`git describe --tags --always --dirty` of the checkout this file lives in.
    'nogit' when git or the repository is unavailable (never raises)."""
    try:
        r = subprocess.run(['git', '-C', os.path.dirname(os.path.abspath(__file__)),
                            'describe', '--tags', '--always', '--dirty'],
                           stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=3)
        out = (r.stdout or '').strip()
        return out if r.returncode == 0 and out else 'nogit'
    except Exception:
        return 'nogit'


BUILD_ID = get_build_id()

# ==========================================
# 0. 起動オプション
# ==========================================
DEFAULT_UART_PORT = "/dev/serial0"
USB_TTY_PREFIXES = ("/dev/ttyACM", "/dev/ttyUSB")


def _natural_key(name):
    return [int(t) if t.isdigit() else t for t in re.split(r"(\d+)", name)]


def order_ports(devices, startup=None):
    """Return a de-duplicated port list: startup, USB ttys, serial0, others."""
    devs = list(dict.fromkeys(devices))
    usb = sorted((d for d in devs if d.startswith(USB_TTY_PREFIXES)), key=_natural_key)
    ordered = []
    for p in [startup] + usb + [DEFAULT_UART_PORT] + devs:
        if p and p not in ordered:
            ordered.append(p)
    return ordered


BYPATH_DIR = "/dev/serial/by-path"
# この Pi(Zero 2 W、ベンチ)の USB の口。2026-12-06 に ssh で確認: 1.1 = FTDI(ttyUSB1)、1.2 = Prolific(ttyUSB0)。
# 同日の指示で、FTDI を CH1、Prolific を CH2 にした(FTDI が ESP32 につながっているため)。
CH1_BYPATH = "platform-3f980000.usb-usb-0:1.1:1.0-port0"
CH2_BYPATH = "platform-3f980000.usb-usb-0:1.2:1.0-port0"


def resolve_bypath(name):
    """/dev/serial/by-path/<name> が指す本当のデバイス(例 /dev/ttyUSB1)。無ければ None。"""
    path = os.path.join(BYPATH_DIR, name)
    try:
        return os.path.realpath(path) if os.path.exists(path) else None
    except OSError:
        return None


def detect_usb_tty():
    """First USB tty (ttyACM before ttyUSB, natural order), or None."""
    try:
        devs = [p.device for p in serial.tools.list_ports.comports()]
    except Exception:
        return None
    usb = sorted((d for d in devs if d.startswith(USB_TTY_PREFIXES)), key=_natural_key)
    return usb[0] if usb else None


parser = argparse.ArgumentParser(description="NTC-1A Main Controller UI")
parser.add_argument(
    "--test-mode",
    action="store_true",
    help="Enable the hidden Phase3 parser regression-test UI."
)
parser.add_argument(
    "--port",
    default=None,
    help="Serial port to open at startup. Default: first USB tty "
         "(/dev/ttyACM*, /dev/ttyUSB*) if present, else /dev/serial0."
)
parser.add_argument(
    "--log-dir",
    default=None,
    help="Directory for receive/transmit evidence logs (default: ~/ntc_logs)."
)
parser.add_argument(
    "--no-log",
    action="store_true",
    help="Disable the receive/transmit evidence log."
)
parser.add_argument(
    "--maint",
    action="store_true",
    help="Start in maintenance mode (default: user mode). The mode can also be switched "
         "from MENU while running."
)
parser.add_argument(
    "--port2",
    default=None,
    help="Serial port of channel 2. Default: the Pi USB socket 1.1 (by-path), if a device is there."
)
parser.add_argument(
    "--no-ch2",
    action="store_true",
    help="Do not use channel 2 at all (CH2 stays 'unused')."
)
args = parser.parse_args()

TEST_MODE_ENABLED = args.test_mode
MAINT_AT_START = args.maint
if args.port:
    STARTUP_PORT, STARTUP_PORT_SRC = args.port, "--port"
elif resolve_bypath(CH1_BYPATH):
    STARTUP_PORT, STARTUP_PORT_SRC = resolve_bypath(CH1_BYPATH), "by-path CH1"
else:
    _usb = detect_usb_tty()
    if _usb:
        STARTUP_PORT, STARTUP_PORT_SRC = _usb, "auto USB"
    else:
        STARTUP_PORT, STARTUP_PORT_SRC = DEFAULT_UART_PORT, "fallback"

# CH2: 使わない指定、同じポートの指定、デバイスが無い、のいずれかなら None(CH2 は「未使用」)
CH2_ALLOWED = not args.no_ch2
STARTUP_PORT2, STARTUP_PORT2_SRC = None, "none"
if CH2_ALLOWED:
    if args.port2:
        STARTUP_PORT2, STARTUP_PORT2_SRC = args.port2, "--port2"
    elif resolve_bypath(CH2_BYPATH):
        STARTUP_PORT2, STARTUP_PORT2_SRC = resolve_bypath(CH2_BYPATH), "by-path CH2"
    if STARTUP_PORT2 and os.path.realpath(STARTUP_PORT2) == os.path.realpath(STARTUP_PORT):
        STARTUP_PORT2, STARTUP_PORT2_SRC = None, "same as CH1"

# ==========================================
# 1. ログ・通信の初期設定
# ==========================================
log_lines = deque(maxlen=8)

def log_callback(msg):
    log_lines.append(msg)

NTC_1A_utils.out = log_callback

# Evidence logger. Registered BEFORE the port is opened so the first events
# (port open, ESP32 Boot Magic) are captured. A logger failure never stops the GUI.
logger = None
ch2_link = chlink.ChannelLink(2)       # CH2 の通信(ポートは、下の start のところで開く)


def attach_log_hooks():
    if logger is not None:
        comm.set_log_hook(logger.hook)
        ch2_link.set_log_hook(logger.hook)


def detach_log_hooks():
    comm.set_log_hook(None)
    ch2_link.set_log_hook(None)


def start_logger():
    """Create and start the evidence logger (also used to reopen after a refused REBOOT)."""
    global logger
    try:
        logger = rxlog.RxLogger(
            log_dir=args.log_dir,
            meta={"gui": GUI_REVISION, "build": BUILD_ID, "base": GUI_BASE, "comm": comm.REVISION,
                  "port": STARTUP_PORT, "port_src": STARTUP_PORT_SRC,
                  "port2": STARTUP_PORT2 or "none", "port2_src": STARTUP_PORT2_SRC, "channel_link": chlink.REVISION,
                  "mode": 'TEST' if TEST_MODE_ENABLED else 'NORMAL',
                  "ui_mode": 'MAINT' if MAINT_AT_START else 'USER'},
            get_status=lambda: get_telemetry()["rx_status"],
            get_status2=lambda: ch2_link.get_telemetry()["rx_status"] if ch2_link.is_open() else None,
        )
        if logger.start():
            attach_log_hooks()
            NTC_1A_utils.out(f"[LOG] {logger.path}")
        else:
            NTC_1A_utils.out(f"[LOG] disabled: {logger.disabled_reason}")
    except Exception as e:
        logger = None
        NTC_1A_utils.out(f"[LOG] disabled: {e}")



def previous_log_end(log_dir):
    """Look at the newest evidence log BEFORE a new one is opened.
    Returns (file name, ended_cleanly), or None if there is no earlier log.
    'Clean' = the file contains the STOP event the logger writes on a normal close."""
    try:
        d = pathlib.Path(log_dir) if log_dir else rxlog.DEFAULT_LOG_DIR
        files = sorted(d.glob(rxlog.FILE_PREFIX + '*.csv'), key=lambda p: p.stat().st_mtime)
        if not files:
            return None
        last = files[-1]
        size = last.stat().st_size
        with open(last, 'rb') as f:
            f.seek(max(0, size - 16384))
            tail = f.read().decode('utf-8', errors='replace')
        return last.name, (',STOP,' in tail)
    except Exception:
        return None


_prev_log = None if args.no_log else previous_log_end(args.log_dir)
if not args.no_log:
    start_logger()
    if logger is not None and _prev_log is not None and not _prev_log[1]:
        # 直前のログに STOP 行が無い = 電源を直接切った/落ちた疑い(正常終了なら STOP が残る)
        logger.note(f'PREV_LOG_NO_STOP {_prev_log[0]}')
        NTC_1A_utils.out(f'[LOG] previous log has no STOP: {_prev_log[0]}')


start_serial_thread(STARTUP_PORT)
if STARTUP_PORT2:
    ch2_link.start(STARTUP_PORT2)
NTC_1A_utils.out(f"[UI] mode={'TEST' if TEST_MODE_ENABLED else 'NORMAL'} ui={'MAINT' if MAINT_AT_START else 'USER'} port={STARTUP_PORT} ({STARTUP_PORT_SRC}) port2={STARTUP_PORT2 or 'none'} ({STARTUP_PORT2_SRC})")

# ==========================================
# 2. Pygame 基本設定
# ==========================================
# E9(v4.0.1): この GUI は音を鳴らさない。SDL の音声を無効にして、ALSA underrun の警告が
# ~/ntc_gui.log に大量に出るのを止める。pygame.init() より前に決める必要がある。環境変数で上書き可。
os.environ.setdefault("SDL_AUDIODRIVER", "dummy")
pygame.init()
info = pygame.display.Info()
SCREEN_W, SCREEN_H = info.current_w, info.current_h
_env_size = os.environ.get("NTC_SCREEN_SIZE", "")          # e.g. 800x480 (PC check only)
if re.fullmatch(r"\d{3,4}x\d{3,4}", _env_size):
    SCREEN_W, SCREEN_H = (int(v) for v in _env_size.split("x"))
screen = pygame.display.set_mode((SCREEN_W, SCREEN_H))
# E8(v4.0.1): タッチ画面なのでマウスカーソルは出さない。PC で確認するときだけ NTC_SHOW_CURSOR=1。
CURSOR_VISIBLE = os.environ.get("NTC_SHOW_CURSOR", "") == "1"
pygame.mouse.set_visible(CURSOR_VISIBLE)
pygame.display.set_caption(f"NTC-1A Main Controller UI {GUI_REVISION} ({BUILD_ID})")

FONT_SIZE = int(SCREEN_H * 0.05)
font = pygame.font.Font(None, FONT_SIZE)
small_font = pygame.font.Font(None, int(FONT_SIZE * 0.7))
tiny_font = pygame.font.Font(None, max(16, int(FONT_SIZE * 0.55)))
clock = pygame.time.Clock()

# ------------------------------------------
# 日本語フォント(v4.0)。見つからなければ英語表記にする。
# 優先順: NTC_JP_FONT 環境変数 > Python/fonts/ 内のフォント > OS に入っているフォント。
# ------------------------------------------
_HERE = os.path.dirname(os.path.abspath(__file__))
JP_FONT_CANDIDATES = (
    "/usr/share/fonts/opentype/ipafont-gothic/ipag.ttf",
    "/usr/share/fonts/truetype/fonts-japanese-gothic.ttf",
    "/usr/share/fonts/truetype/takao-gothic/TakaoGothic.ttf",
    "/usr/share/fonts/truetype/vlgothic/VL-Gothic-Regular.ttf",
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
    "/usr/share/fonts/truetype/noto/NotoSansCJK-Regular.ttc",
    "C:/Windows/Fonts/meiryo.ttc",
    "C:/Windows/Fonts/YuGothR.ttc",
    "C:/Windows/Fonts/msgothic.ttc",
)
JP_FONT_NAMES = ("ipagothic", "ipaexgothic", "takaogothic", "vlgothic",
                 "notosanscjkjp", "notosansjp", "meiryo", "yugothic", "msgothic")


def find_jp_font():
    env = os.environ.get("NTC_JP_FONT", "")
    if env.lower() == "none":          # 日本語フォントを使わない(英語表記の確認用)
        return None
    if env and os.path.isfile(env):
        return env
    fdir = os.path.join(_HERE, "fonts")
    if os.path.isdir(fdir):
        for name in sorted(os.listdir(fdir)):
            if name.lower().endswith((".ttf", ".otf", ".ttc")):
                return os.path.join(fdir, name)
    for p in JP_FONT_CANDIDATES:
        if os.path.isfile(p):
            return p
    try:
        return pygame.font.match_font(list(JP_FONT_NAMES))
    except Exception:
        return None


def _jp_font_usable(path):
    """True if the font file loads and really draws Japanese (not tofu boxes)."""
    if not path:
        return False
    try:
        f = pygame.font.Font(path, 20)
        a, b = f.render("保", True, (255, 255, 255)), f.render("\uffff", True, (255, 255, 255))
        return a.get_width() > 0 and pygame.image.tostring(a, "RGBA") != pygame.image.tostring(b, "RGBA")
    except Exception:
        return False


JP_FONT_PATH = find_jp_font()
USE_JP = _jp_font_usable(JP_FONT_PATH)
if not USE_JP:
    JP_FONT_PATH = None


def tr(jp, en):
    """Japanese text when a Japanese font is available, else English."""
    return jp if USE_JP else en


_font_cache = {}


def ui_font(px, bold=False):
    key = (px, bold)
    f = _font_cache.get(key)
    if f is None:
        f = pygame.font.Font(JP_FONT_PATH, px) if USE_JP else pygame.font.Font(None, max(8, int(px * 1.0)))
        f.set_bold(bool(bold))
        _font_cache[key] = f
    return f


# ------------------------------------------
# 設計座標(800x480)から実画面への変換
# ------------------------------------------
DW, DH = 800, 480
SX, SY = SCREEN_W / DW, SCREEN_H / DH
FS = min(SX, SY)


def R(x, y, w, h):
    return pygame.Rect(round(x * SX), round(y * SY), max(1, round(w * SX)), max(1, round(h * SY)))


def F(px, bold=False):
    return ui_font(max(8, round(px * FS)), bold)


# ==========================================
# 3. 汎用UIクラス定義
# ==========================================
class Button:
    def __init__(self, rect_ratio, label, action, color=(70,130,180), text_font=None):
        self.rect = pygame.Rect(
            rect_ratio[0] * SCREEN_W, rect_ratio[1] * SCREEN_H,
            rect_ratio[2] * SCREEN_W, rect_ratio[3] * SCREEN_H
        )
        self.label = label
        self.action = action
        self.pressed = False
        self.base_color = color
        self.text_font = text_font or font

    def draw(self, surf):
        color = (30,90,140) if self.pressed else self.base_color
        pygame.draw.rect(surf, color, self.rect, 0, 5)
        txt = self.text_font.render(self.label, True, (255,255,255))
        surf.blit(txt, (self.rect.centerx - txt.get_width()//2, self.rect.centery - txt.get_height()//2))

    def handle(self, pos, is_down):
        if is_down and self.rect.collidepoint(pos):
            self.pressed = True
        elif (not is_down) and self.pressed:
            self.pressed = False
            if self.rect.collidepoint(pos):
                self.action()


class Dropdown:
    NONE_LABEL = '(none)'      # none_label を使う Dropdown(CH2)の「つながない」の選択肢

    def __init__(self, rect_ratio, font, startup=None, with_none=False):
        self.rect = pygame.Rect(
            rect_ratio[0] * SCREEN_W, rect_ratio[1] * SCREEN_H,
            rect_ratio[2] * SCREEN_W, rect_ratio[3] * SCREEN_H
        )
        self.font = font
        self.startup = startup if startup is not None else STARTUP_PORT
        self.with_none = with_none
        self.options = [self.startup] if self.startup else [self.NONE_LABEL]
        self.active_option = 0
        self.expanded = False
        self.refresh_ports()

    def refresh_ports(self):
        current = self.options[self.active_option] if self.options else self.startup
        ports = serial.tools.list_ports.comports()
        opts = order_ports([p.device for p in ports], self.startup)
        if self.with_none:
            opts = [self.NONE_LABEL] + [o for o in opts if o != DEFAULT_UART_PORT or o == self.startup]
        self.options = opts
        self.active_option = self.options.index(current) if current in self.options else 0

    def select(self, value):
        """表示だけを value に合わせる(開いているポートに追従させる用)。"""
        if value is None:
            value = self.NONE_LABEL
        if value not in self.options:
            self.options = list(self.options) + [value]
        self.active_option = self.options.index(value)

    def draw(self, surf):
        color = (50, 50, 60) if not self.expanded else (80, 80, 90)
        pygame.draw.rect(surf, color, self.rect, 0, 3)
        txt = self.font.render(self.options[self.active_option], True, (255, 255, 255))
        surf.blit(txt, (self.rect.x + 10, self.rect.centery - txt.get_height()//2))
        if self.expanded:
            for i, opt in enumerate(self.options):
                opt_rect = self.rect.copy()
                opt_rect.y += self.rect.height * (i + 1)
                pygame.draw.rect(surf, (40, 40, 45), opt_rect)
                opt_txt = self.font.render(opt, True, (255, 255, 255))
                surf.blit(opt_txt, (opt_rect.x + 10, opt_rect.centery - opt_txt.get_height()//2))

    def handle(self, pos):
        if self.rect.collidepoint(pos):
            self.expanded = not self.expanded
            if self.expanded:
                self.refresh_ports()
            return None
        if self.expanded:
            for i in range(len(self.options)):
                opt_rect = self.rect.copy()
                opt_rect.y += self.rect.height * (i + 1)
                if opt_rect.collidepoint(pos):
                    self.active_option = i
                    self.expanded = False
                    return self.options[i]
            self.expanded = False
        return None


def log_note(text):
    """Write an operator mark into the evidence log (no effect on control)."""
    if logger is not None:
        logger.note(text)
        NTC_1A_utils.out(f"[LOG] NOTE {text}")
    else:
        NTC_1A_utils.out("[LOG] off: mark not recorded")


# ==========================================
# 4b. Pi の再起動 / 電源断 (v3.7 REBOOT; v4.0 で SHUTDOWN を追加し EXIT を廃止)
# ==========================================
CONFIRM_TIMEOUT_S = 15.0          # 確認画面は、操作がなければ自分で閉じる
POWER_WAIT_TIMEOUT_S = 60.0       # 受け付けられたのに SIGTERM が来ない -> UI とログを戻す
POWER_PRE_WAIT_S = 1.0            # ログを閉じて sync したあと、コマンドを出すまでの待ち
POWER_COMMANDS = {
    'reboot': (
        ['systemctl', 'reboot', '--no-ask-password'],
        ['sudo', '-n', 'systemctl', 'reboot', '--no-ask-password'],
    ),
    'poweroff': (
        ['systemctl', 'poweroff', '--no-ask-password'],
        ['sudo', '-n', 'systemctl', 'poweroff', '--no-ask-password'],
    ),
}
POWER_NOTE = {'reboot': 'REBOOT', 'poweroff': 'SHUTDOWN'}

power_requested = None            # None / 'reboot' / 'poweroff'(OS が受け付けたあと)
power_requested_at = 0.0
power_logger_closed = False       # True の間、ログは閉じている(受け付けられなければ開き直す)


def run_power(kind):
    """Pi の再起動/電源断を OS に依頼する。ログを先に閉じる(NOTE -> STOP/SUMMARY -> fsync -> sync)。
    OS が受け付けると、systemd がこのセッションを SIGTERM で止め、終了処理(finally)に入る。
    断られた場合は、ログを開き直して GUI を続ける。"""
    global power_requested, power_requested_at, power_logger_closed
    note = POWER_NOTE[kind]
    last_error = 'no command ran'
    had_logger = logger is not None
    if had_logger:
        log_note(note)
        detach_log_hooks()
        logger.stop()
        power_logger_closed = True
        try:
            os.sync()
        except (AttributeError, OSError):
            pass
        time.sleep(POWER_PRE_WAIT_S)
    for cmd in POWER_COMMANDS[kind]:
        try:
            r = subprocess.run(cmd, stdin=subprocess.DEVNULL, capture_output=True,
                               text=True, timeout=10)
        except Exception as e:  # コマンドが無い、時間切れ、など
            last_error = f"{cmd[0]}: {e}"
            continue
        if r.returncode == 0:
            NTC_1A_utils.out(f'[UI] {note} accepted by OS')
            power_requested = kind
            power_requested_at = time.monotonic()
            return True
        tail = (r.stderr or r.stdout or '').strip().splitlines()
        last_error = f"{' '.join(cmd[:2])} rc={r.returncode} {tail[-1] if tail else ''}".strip()
    NTC_1A_utils.out(f"[UI] {note} FAILED: {last_error[:60]}")
    resume_logger(f'{note} FAILED')
    return False


def resume_logger(note_text):
    """閉じたログを、新しいファイルとして開き直す(電源断/再起動が成立しなかったとき)。"""
    global power_logger_closed
    if power_logger_closed and not args.no_log:
        start_logger()
        log_note(note_text)
    power_logger_closed = False


# 確認画面(設計座標)。confirm_dlg が None でなければ、表示中。
confirm_dlg = None


def open_confirm(title, lines, yes_label, yes_action, danger=True):
    global confirm_dlg
    confirm_dlg = {
        'title': title, 'lines': lines, 'yes_label': yes_label, 'yes': yes_action,
        'danger': danger, 'deadline': time.monotonic() + CONFIRM_TIMEOUT_S,
    }


def close_confirm():
    global confirm_dlg
    confirm_dlg = None


def confirm_yes():
    global confirm_dlg
    dlg, confirm_dlg = confirm_dlg, None
    if dlg:
        dlg['yes']()


# ==========================================
# 4c. WIFI signal monitor (v3.8)
# ==========================================
WIFI_IFACE = 'wlan0'
WIFI_POLL_S = 1.0          # one reading per second while the monitor is on
WIFI_STALE_S = 5.0         # no new reading for this long -> show STALE
WIFI_IW_CANDIDATES = ('iw', '/usr/sbin/iw')

wifi_monitor_on = False
wifi_stop_event = threading.Event()
wifi_state = {'status': 'OFF'}   # replaced as a whole by the worker thread
wifi_thread = None


def _first(pattern, text):
    m = re.search(pattern, text, re.M)
    return m.group(1) if m else None


def parse_wifi(link_text, station_text):
    """Parse `iw dev <if> link` and `iw dev <if> station dump` text.
    Returns a dict, or None when there is no signal value (not connected)."""
    link = link_text or ''
    sta = station_text or ''
    sig = _first(r'^\s*signal:\s*(-?\d+)', sta) or _first(r'^\s*signal:\s*(-?\d+)', link)
    if sig is None:
        return None
    rx = _first(r'rx bitrate:\s*([\d.]+)', sta) or _first(r'rx bitrate:\s*([\d.]+)', link)
    tx = _first(r'tx bitrate:\s*([\d.]+)', sta) or _first(r'tx bitrate:\s*([\d.]+)', link)
    failed = _first(r'tx failed:\s*(\d+)', sta)
    return {
        'signal': int(sig),
        'rx': float(rx) if rx else None,
        'tx': float(tx) if tx else None,
        'failed': int(failed) if failed else None,
        'ssid': _first(r'^\s*SSID:\s*(.+?)\s*$', link),
        'freq': _first(r'^\s*freq:\s*(\d+)', link),
    }


def _run_iw(args):
    """Run iw and return its stdout, or None if iw cannot be run at all."""
    for exe in WIFI_IW_CANDIDATES:
        try:
            r = subprocess.run([exe] + args, stdin=subprocess.DEVNULL, capture_output=True,
                               text=True, timeout=3)
            return r.stdout or ''
        except FileNotFoundError:
            continue
        except Exception:
            return None
    return None


def _wifi_worker(stop_event):
    global wifi_state
    smin = smax = base_failed = None
    while not stop_event.is_set():
        link = _run_iw(['dev', WIFI_IFACE, 'link'])
        sta = _run_iw(['dev', WIFI_IFACE, 'station', 'dump'])
        if link is None and sta is None:
            new_state = {'status': 'NO IW', 't': time.time()}
        else:
            info = parse_wifi(link, sta)
            if info is None:
                new_state = {'status': 'NO LINK', 't': time.time()}
            else:
                sig = info['signal']
                smin = sig if smin is None else min(smin, sig)
                smax = sig if smax is None else max(smax, sig)
                if base_failed is None and info['failed'] is not None:
                    base_failed = info['failed']
                delta = None
                if info['failed'] is not None and base_failed is not None:
                    delta = max(0, info['failed'] - base_failed)
                info.update({'status': 'OK', 'smin': smin, 'smax': smax,
                             'fail_delta': delta, 't': time.time()})
                new_state = info
        if stop_event.is_set():
            break
        wifi_state = new_state
        stop_event.wait(WIFI_POLL_S)


def toggle_wifi_monitor():
    global wifi_monitor_on, wifi_stop_event, wifi_state, wifi_thread
    if wifi_monitor_on:
        wifi_stop_event.set()
        wifi_monitor_on = False
        wifi_state = {'status': 'OFF'}
    else:
        wifi_stop_event = threading.Event()
        wifi_state = {'status': 'WAIT'}
        wifi_thread = threading.Thread(target=_wifi_worker, args=(wifi_stop_event,), daemon=True)
        wifi_thread.start()
        wifi_monitor_on = True


def wifi_quality(dbm):
    """Rough guide for this project (not a standard)."""
    if dbm >= -60:
        return 'GOOD', (110, 210, 120)
    if dbm >= -70:
        return 'FAIR', (230, 210, 90)
    if dbm >= -80:
        return 'WEAK', (240, 150, 60)
    return 'BAD', (235, 80, 80)


# Readout panel: left of the WIFI SCAN button, above the key pad (y < 0.52),
# right of the monitor value boxes (x > 0.57).
WIFI_PANEL_RECT = pygame.Rect(int(SCREEN_W*0.60), int(SCREEN_H*0.27),
                              int(SCREEN_W*0.24), int(SCREEN_H*0.23))


def draw_wifi_panel(surf):
    if not wifi_monitor_on:
        return
    st = wifi_state
    r = WIFI_PANEL_RECT
    pygame.draw.rect(surf, (36, 36, 42), r, 0, 6)
    pygame.draw.rect(surf, (90, 110, 125), r, 2, 6)
    x = r.x + 8
    y = r.y + 5
    status = st.get('status')
    if status == 'OK' and time.time() - st.get('t', 0) > WIFI_STALE_S:
        status = 'STALE'
    line_h = int(SCREEN_H * 0.037)
    if status == 'OK':
        label, col = wifi_quality(st['signal'])
        big = font.render(f"{st['signal']} dBm", True, col)
        surf.blit(big, (x, y))
        tag = small_font.render(label, True, col)
        surf.blit(tag, (r.right - tag.get_width() - 8, y + (big.get_height() - tag.get_height()) // 2))
        y += big.get_height() + 3
        rx = '--' if st.get('rx') is None else f"{st['rx']:.0f}"
        tx = '--' if st.get('tx') is None else f"{st['tx']:.0f}"
        delta = '--' if st.get('fail_delta') is None else f"+{st['fail_delta']}"
        lines = [
            (st.get('ssid') or '-')[:22],
            f"{st.get('freq') or '--'} MHz  {rx}/{tx} Mb/s",
            f"range {st['smin']}..{st['smax']}",
            f"tx failed {delta}",
        ]
        for line in lines:
            surf.blit(tiny_font.render(line, True, (200, 200, 205)), (x, y))
            y += line_h
    else:
        msg = {'WAIT': ('measuring...', (200, 200, 205)),
               'NO LINK': ('NO LINK', (235, 80, 80)),
               'NO IW': ('iw not found', (235, 80, 80)),
               'STALE': ('STALE', (240, 150, 60))}.get(status, (str(status), (200, 200, 205)))
        surf.blit(font.render(msg[0], True, msg[1]), (x, y))



# ==========================================
# 4d. WIFI SETUP (v3.9): SSID list + on-screen ANSI keyboard + nmcli
# ==========================================
WSETUP_IDLE_S = 180.0            # close by itself after this long without input
WSETUP_SCAN_TIMEOUT_S = 25
WSETUP_CMD_TIMEOUT_S = 20
WSETUP_CONNECT_TIMEOUT_S = 45
WSETUP_MAX_ROWS = 6
SSID_MAX_BYTES = 32
PSK_MIN, PSK_MAX = 8, 63
SHIFT_MAP = dict(zip("`1234567890-=[]\\;',./", '~!@#$%^&*()_+{}|:"<>?'))
GREEN, RED, ORANGE, GREY = (110, 210, 120), (235, 80, 80), (240, 150, 60), (200, 200, 205)

wsetup_open = False
wsetup_mode = 'LIST'             # 'LIST' (pick a network) or 'INPUT' (SSID / password)
wsetup_nets = []                 # [{'ssid','signal','sec','dbm','in_use'}]
wsetup_scroll = 0
wsetup_ssid = ''
wsetup_pass = ''
wsetup_sec = None                # None = typed by hand (security unknown), else nmcli SECURITY text
wsetup_focus = 'PASS'
wsetup_show_pass = False
wsetup_shift = False
wsetup_caps = False
wsetup_msg = ''
wsetup_msg_color = GREY
wsetup_busy = ''                 # '' or a label such as 'scanning'
wsetup_last_input = 0.0
wsetup_token = 0                 # a worker result is used only if its token is still current
wsetup_pressed_key = None
wsetup_row_down = None


def _split_terse(line):
    """Split one `nmcli -t` line on unescaped ':' and undo the escaping."""
    parts = re.split(r'(?<!\\):', line)
    return [p.replace('\\:', ':').replace('\\\\', '\\') for p in parts]


def parse_nm_wifi_list(text):
    """Parse `nmcli -t -f IN-USE,SSID,SIGNAL,SECURITY,FREQ dev wifi list`.
    2.4 GHz only, hidden (empty) SSIDs dropped, duplicate SSIDs merged to the
    strongest, sorted strongest first. dbm is the usual NetworkManager
    percent<->dBm approximation (percent = 2 * (dBm + 100))."""
    best = {}
    for line in (text or '').splitlines():
        f = _split_terse(line)
        if len(f) < 5:
            continue
        in_use, ssid, sig, sec, freq = f[0], f[1], f[2], f[3], f[4]
        if not ssid:
            continue
        try:
            sig_i = max(0, min(100, int(sig)))
        except ValueError:
            sig_i = 0
        m = re.match(r'\s*(\d+)', freq)
        if m and int(m.group(1)) >= 3000:
            continue
        sec = (sec or '').strip()
        if sec == '--':
            sec = ''
        cur = best.get(ssid)
        if cur is None or sig_i > cur['signal']:
            best[ssid] = {'ssid': ssid, 'signal': sig_i, 'sec': sec,
                          'dbm': sig_i // 2 - 100, 'in_use': in_use.strip() == '*'}
    return sorted(best.values(), key=lambda n: (-n['signal'], n['ssid']))


def wsetup_key_mgmt(sec):
    """'open' | 'psk' | 'sae' | 'unsupported' from an nmcli SECURITY string."""
    tokens = (sec or '').upper().split()
    if not tokens:
        return 'open'
    if '802.1X' in tokens or 'WEP' in tokens:
        return 'unsupported'
    if 'WPA3' in tokens and not ({'WPA', 'WPA1', 'WPA2'} & set(tokens)):
        return 'sae'
    return 'psk'


# NetworkManager's names for the labels used here ('psk' is not a valid value).
NM_KEY_MGMT = {'psk': 'wpa-psk', 'sae': 'sae'}


def wsetup_kind():
    if wsetup_sec is None:                        # typed by hand
        return 'psk' if wsetup_pass else 'open'
    return wsetup_key_mgmt(wsetup_sec)


def wsetup_pass_editable():
    return wsetup_sec is None or wsetup_key_mgmt(wsetup_sec) in ('psk', 'sae')


def _redact(text, secrets):
    for sec in secrets:
        if sec:
            text = text.replace(sec, '***')
    return text


def _nm_run(args, timeout, secrets=()):
    """Run nmcli; retry once with `sudo -n` only when it is refused for lack of
    privilege. Returns (ok, stdout, message); message never contains a secret."""
    for attempt, prefix in enumerate(([], ['sudo', '-n'])):
        cmd = prefix + ['nmcli'] + args
        try:
            r = subprocess.run(cmd, stdin=subprocess.DEVNULL, capture_output=True,
                               text=True, timeout=timeout)
        except FileNotFoundError:
            return False, '', f'{cmd[0]}: not found'
        except subprocess.TimeoutExpired:
            return False, '', 'timed out'
        except Exception as e:
            return False, '', type(e).__name__
        if r.returncode == 0:
            return True, r.stdout or '', ''
        text = (r.stderr or r.stdout or '').strip()
        low = text.lower()
        if attempt == 0 and any(k in low for k in ('privilege', 'not authorized', 'permission', 'polkit')):
            continue
        tail = text.splitlines()[-1] if text else f'rc={r.returncode}'
        return False, '', _redact(tail, secrets)[:70]
    return False, '', 'sudo refused'


def _wsetup_set_msg(text, color=GREY):
    global wsetup_msg, wsetup_msg_color
    wsetup_msg, wsetup_msg_color = text, color


def _wsetup_start(label, fn):
    """Run fn(token) in a background thread; one job at a time."""
    global wsetup_busy
    if wsetup_busy:
        return False
    wsetup_busy = label
    token = wsetup_token

    def run():
        global wsetup_busy
        try:
            fn(token)
        except Exception as e:  # never let a worker kill the GUI
            if token == wsetup_token:
                _wsetup_set_msg(f'error: {type(e).__name__}', RED)
        finally:
            wsetup_busy = ''

    threading.Thread(target=run, daemon=True).start()
    return True


def _wsetup_scan_worker(token):
    global wsetup_nets, wsetup_scroll
    fields = ['-t', '-f', 'IN-USE,SSID,SIGNAL,SECURITY,FREQ', 'dev', 'wifi', 'list']
    ok, out, msg = _nm_run(fields + ['--rescan', 'yes'], WSETUP_SCAN_TIMEOUT_S)
    if not ok:                                    # a forced rescan needs more rights
        ok, out, msg = _nm_run(fields, WSETUP_SCAN_TIMEOUT_S)
    if token != wsetup_token:
        return
    if not ok:
        _wsetup_set_msg(f'scan failed: {msg}', RED)
        return
    wsetup_nets = parse_nm_wifi_list(out)
    wsetup_scroll = 0
    _wsetup_set_msg(f'{len(wsetup_nets)} network(s), 2.4 GHz' if wsetup_nets
                    else 'no 2.4 GHz network found', GREY if wsetup_nets else ORANGE)


def wsetup_rescan():
    _wsetup_start('scanning', _wsetup_scan_worker)


def _wsetup_save_worker(token, ssid, pw, kind, connect):
    secrets = (pw,)
    ok, out, msg = _nm_run(['-t', '-f', 'NAME', 'connection', 'show'], WSETUP_CMD_TIMEOUT_S)
    names = set(_split_terse(l)[0] for l in out.splitlines()) if ok else set()
    if ssid in names and kind == 'psk':           # same network again: just update the password
        ok, _o, msg = _nm_run(['connection', 'modify', ssid, 'wifi-sec.key-mgmt', 'wpa-psk',
                               'wifi-sec.psk', pw], WSETUP_CMD_TIMEOUT_S, secrets)
    else:
        if ssid in names:                         # other kind: replace the profile
            ok, _o, msg = _nm_run(['connection', 'delete', ssid], WSETUP_CMD_TIMEOUT_S, secrets)
            if not ok:
                if token == wsetup_token:
                    _wsetup_set_msg(f'save failed: {msg}', RED)
                return
        args = ['connection', 'add', 'type', 'wifi', 'ifname', WIFI_IFACE, 'con-name', ssid,
                'ssid', ssid, 'connection.autoconnect', 'yes']
        if kind in ('psk', 'sae'):
            args += ['wifi-sec.key-mgmt', NM_KEY_MGMT[kind], 'wifi-sec.psk', pw]
        ok, _o, msg = _nm_run(args, WSETUP_CMD_TIMEOUT_S, secrets)
    if not ok:
        if token == wsetup_token:
            _wsetup_set_msg(f'save failed: {msg}', RED)
        NTC_1A_utils.out('[UI] WIFI SETUP: save failed')
        return
    NTC_1A_utils.out('[UI] WIFI SETUP: profile saved')
    if not connect:
        if token == wsetup_token:
            _wsetup_set_msg('SAVED (not connected yet)', GREEN)
        return
    ok, _o, msg = _nm_run(['-w', str(WSETUP_CONNECT_TIMEOUT_S - 5), 'connection', 'up', ssid],
                          WSETUP_CONNECT_TIMEOUT_S, secrets)
    NTC_1A_utils.out('[UI] WIFI SETUP: connected' if ok else '[UI] WIFI SETUP: connect failed')
    if token == wsetup_token:
        _wsetup_set_msg('CONNECTED' if ok else f'saved, but connect failed: {msg}',
                        GREEN if ok else ORANGE)


def wsetup_validate():
    """Returns (kind, error). kind is None when the input cannot be used."""
    if not wsetup_ssid:
        return None, 'SSID is empty'
    if len(wsetup_ssid.encode('utf-8')) > SSID_MAX_BYTES:
        return None, 'SSID is longer than 32 bytes'
    kind = wsetup_kind()
    if kind == 'unsupported':
        return None, 'not supported (802.1X / WEP)'
    if kind in ('psk', 'sae') and not (PSK_MIN <= len(wsetup_pass) <= PSK_MAX):
        return None, f'password must be {PSK_MIN}-{PSK_MAX} characters'
    return kind, ''


def wsetup_submit(connect):
    if wsetup_busy:
        return
    kind, err = wsetup_validate()
    if kind is None:
        _wsetup_set_msg(err, RED)
        return
    ssid = wsetup_ssid
    pw = wsetup_pass if kind in ('psk', 'sae') else ''
    _wsetup_set_msg('')
    _wsetup_start('connecting' if connect else 'saving',
                  lambda tok: _wsetup_save_worker(tok, ssid, pw, kind, connect))


def open_wsetup():
    global wsetup_open, wsetup_mode, wsetup_token, wsetup_last_input
    global wsetup_nets, wsetup_scroll, wsetup_ssid, wsetup_pass, wsetup_sec
    global wsetup_show_pass, wsetup_shift, wsetup_caps
    wsetup_open = True
    wsetup_mode = 'LIST'
    wsetup_token += 1
    wsetup_last_input = time.monotonic()
    wsetup_nets, wsetup_scroll = [], 0
    wsetup_ssid = wsetup_pass = ''
    wsetup_sec = None
    wsetup_show_pass = wsetup_shift = wsetup_caps = False
    _wsetup_set_msg('')
    wsetup_rescan()


def close_wsetup():
    global wsetup_open, wsetup_token, wsetup_pass, wsetup_ssid
    wsetup_open = False
    wsetup_token += 1                              # ignore any result still on its way
    wsetup_pass = ''                               # do not keep the password around
    wsetup_ssid = ''


def wsetup_back():
    global wsetup_mode, wsetup_pass
    wsetup_mode = 'LIST'
    wsetup_pass = ''
    _wsetup_set_msg('')


def wsetup_manual():
    global wsetup_mode, wsetup_ssid, wsetup_pass, wsetup_sec, wsetup_focus, wsetup_show_pass
    wsetup_mode = 'INPUT'
    wsetup_ssid = wsetup_pass = ''
    wsetup_sec = None
    wsetup_focus = 'SSID'
    wsetup_show_pass = False
    _wsetup_set_msg('type the SSID, then the password')


def wsetup_select(idx):
    global wsetup_mode, wsetup_ssid, wsetup_pass, wsetup_sec, wsetup_focus, wsetup_show_pass
    if not (0 <= idx < len(wsetup_nets)):
        return
    net = wsetup_nets[idx]
    if wsetup_key_mgmt(net['sec']) == 'unsupported':
        _wsetup_set_msg('not supported (802.1X / WEP)', RED)
        return
    wsetup_mode = 'INPUT'
    wsetup_ssid, wsetup_pass, wsetup_sec = net['ssid'], '', net['sec']
    wsetup_show_pass = False
    wsetup_focus = 'PASS' if wsetup_pass_editable() else ''
    _wsetup_set_msg('' if wsetup_pass_editable() else 'open network: no password')


def wsetup_scroll_by(delta):
    global wsetup_scroll
    top = max(0, len(wsetup_nets) - WSETUP_MAX_ROWS)
    wsetup_scroll = max(0, min(top, wsetup_scroll + delta))


def wsetup_toggle_show():
    global wsetup_show_pass
    wsetup_show_pass = not wsetup_show_pass


def wsetup_type(ch):
    global wsetup_ssid, wsetup_pass
    if wsetup_focus == 'SSID' and wsetup_sec is None:
        if len((wsetup_ssid + ch).encode('utf-8')) <= SSID_MAX_BYTES:
            wsetup_ssid += ch
    elif wsetup_focus == 'PASS' and wsetup_pass_editable():
        if len(wsetup_pass) < PSK_MAX:
            wsetup_pass += ch
    _wsetup_set_msg('')


def wsetup_backspace():
    global wsetup_ssid, wsetup_pass
    if wsetup_focus == 'SSID' and wsetup_sec is None:
        wsetup_ssid = wsetup_ssid[:-1]
    elif wsetup_focus == 'PASS' and wsetup_pass_editable():
        wsetup_pass = wsetup_pass[:-1]


def wsetup_clear_field():
    global wsetup_ssid, wsetup_pass
    if wsetup_focus == 'SSID' and wsetup_sec is None:
        wsetup_ssid = ''
    elif wsetup_focus == 'PASS' and wsetup_pass_editable():
        wsetup_pass = ''


def wsetup_enter():
    global wsetup_focus
    if wsetup_focus == 'SSID' and wsetup_pass_editable():
        wsetup_focus = 'PASS'


def _ws_layout():
    """ANSI (US) keyboard: 5 rows x 15 units wide, in the lower half of the screen."""
    rows = [
        (0.0, [(c, 1.0) for c in "`1234567890-="] + [('BKSP', 2.0)]),
        (0.5, [(c, 1.0) for c in "qwertyuiop[]"] + [('\\', 1.5)]),
        (0.75, [(c, 1.0) for c in "asdfghjkl;'"] + [('ENTER', 2.25)]),
        (0.0, [('SHIFT', 2.25)] + [(c, 1.0) for c in "zxcvbnm,./"] + [('SHIFT', 2.75)]),
        (0.0, [('CAPS', 1.75), ('SPACE', 11.25), ('CLR', 2.0)]),
    ]
    u = SCREEN_W * 0.92 / 15.0
    x0 = SCREEN_W * 0.04
    kh = SCREEN_H * 0.095
    y0 = SCREEN_H * 0.43
    pitch = SCREEN_H * 0.105
    keys = []
    for r, (off, items) in enumerate(rows):
        x = x0 + off * u
        for label, wu in items:
            rect = pygame.Rect(int(x), int(y0 + r * pitch), max(8, int(wu * u) - 3), int(kh))
            keys.append({'rect': rect, 'kind': 'char' if len(label) == 1 else label, 'base': label})
            x += wu * u
    return keys


wsetup_keys = _ws_layout()


def _ws_char_for(base):
    if base.isalpha():
        return base.upper() if (wsetup_shift != wsetup_caps) else base
    return SHIFT_MAP.get(base, base) if wsetup_shift else base


def wsetup_press_key(k):
    global wsetup_shift, wsetup_caps
    kind = k['kind']
    if kind == 'char':
        wsetup_type(_ws_char_for(k['base']))
        wsetup_shift = False                       # SHIFT applies to one key
    elif kind == 'SPACE':
        wsetup_type(' ')
    elif kind == 'BKSP':
        wsetup_backspace()
    elif kind == 'CLR':
        wsetup_clear_field()
    elif kind == 'ENTER':
        wsetup_enter()
    elif kind == 'SHIFT':
        wsetup_shift = not wsetup_shift
    elif kind == 'CAPS':
        wsetup_caps = not wsetup_caps


# --- geometry shared by drawing and touch handling -----------------------------------------
def _ws_row_rect(i):
    return pygame.Rect(int(SCREEN_W*0.04), int(SCREEN_H*(0.14 + i*0.10)),
                       int(SCREEN_W*0.80), int(SCREEN_H*0.09))


SSID_RECT = pygame.Rect(int(SCREEN_W*0.04), int(SCREEN_H*0.115), int(SCREEN_W*0.66), int(SCREEN_H*0.08))
PASS_RECT = pygame.Rect(int(SCREEN_W*0.04), int(SCREEN_H*0.235), int(SCREEN_W*0.66), int(SCREEN_H*0.08))

wsetup_buttons_list = [
    Button((0.86, 0.14, 0.10, 0.12), 'UP', lambda: wsetup_scroll_by(-3), color=(70, 75, 90), text_font=small_font),
    Button((0.86, 0.61, 0.10, 0.12), 'DN', lambda: wsetup_scroll_by(3), color=(70, 75, 90), text_font=small_font),
    Button((0.04, 0.82, 0.22, 0.10), 'RESCAN', wsetup_rescan, color=(60, 110, 130), text_font=small_font),
    Button((0.30, 0.82, 0.22, 0.10), 'MANUAL', wsetup_manual, color=(80, 90, 120), text_font=small_font),
    Button((0.74, 0.82, 0.22, 0.10), 'CLOSE', close_wsetup, color=(120, 80, 70), text_font=small_font),
]
wsetup_buttons_input = [
    Button((0.72, 0.115, 0.12, 0.08), 'BACK', wsetup_back, color=(120, 80, 70), text_font=small_font),
    Button((0.72, 0.235, 0.12, 0.08), 'SHOW', wsetup_toggle_show, color=(80, 90, 120), text_font=small_font),
    Button((0.04, 0.335, 0.20, 0.075), 'SAVE', lambda: wsetup_submit(False), color=(60, 110, 130), text_font=small_font),
    Button((0.27, 0.335, 0.26, 0.075), 'CONNECT NOW', lambda: wsetup_submit(True), color=(50, 140, 90), text_font=small_font),
]


def wsetup_click(pos, is_down):
    global wsetup_pressed_key, wsetup_row_down, wsetup_focus, wsetup_last_input
    wsetup_last_input = time.monotonic()
    if wsetup_mode == 'LIST':
        for b in wsetup_buttons_list:
            b.handle(pos, is_down)
        idx = None
        for i in range(WSETUP_MAX_ROWS):
            if wsetup_scroll + i < len(wsetup_nets) and _ws_row_rect(i).collidepoint(pos):
                idx = wsetup_scroll + i
        if is_down:
            wsetup_row_down = idx
        else:
            if idx is not None and idx == wsetup_row_down:
                wsetup_select(idx)
            wsetup_row_down = None
    else:
        for b in wsetup_buttons_input:
            b.handle(pos, is_down)
        if is_down:
            if SSID_RECT.collidepoint(pos) and wsetup_sec is None:
                wsetup_focus = 'SSID'
            elif PASS_RECT.collidepoint(pos) and wsetup_pass_editable():
                wsetup_focus = 'PASS'
            wsetup_pressed_key = next((k for k in wsetup_keys if k['rect'].collidepoint(pos)), None)
        else:
            k, wsetup_pressed_key = wsetup_pressed_key, None
            if k is not None and k['rect'].collidepoint(pos):
                wsetup_press_key(k)


def wsetup_keydown(ev):
    """Physical keyboard (optional) and ESC while the page is open."""
    global wsetup_last_input, wsetup_focus
    wsetup_last_input = time.monotonic()
    if ev.key == pygame.K_ESCAPE:
        if wsetup_mode == 'INPUT':
            wsetup_back()
        else:
            close_wsetup()
    elif wsetup_mode == 'INPUT':
        if ev.key == pygame.K_BACKSPACE:
            wsetup_backspace()
        elif ev.key == pygame.K_RETURN:
            wsetup_enter()
        elif ev.key == pygame.K_TAB:
            if wsetup_focus == 'SSID' and wsetup_pass_editable():
                wsetup_focus = 'PASS'
            elif wsetup_focus == 'PASS' and wsetup_sec is None:
                wsetup_focus = 'SSID'
        elif ev.unicode and len(ev.unicode) == 1 and 32 <= ord(ev.unicode) <= 126:
            wsetup_type(ev.unicode)


# --- drawing -------------------------------------------------------------------------------------
def _fit_tail(text, fnt, max_w):
    while text and fnt.size(text)[0] > max_w:
        text = text[1:]
    return text


def _fit_head(text, fnt, max_w):
    while text and fnt.size(text)[0] > max_w:
        text = text[:-1]
    return text


def _ws_draw_field(surf, rect, text, masked, focused, editable):
    pygame.draw.rect(surf, (22, 22, 26) if editable else (46, 46, 52), rect, 0, 4)
    pygame.draw.rect(surf, (255, 255, 255) if focused else (110, 110, 120), rect, 2, 4)
    shown = ('*' * len(text)) if masked else text
    if focused and int(time.time() * 2) % 2 == 0:
        shown += '|'
    shown = _fit_tail(shown, font, rect.w - 14)
    t = font.render(shown, True, (255, 255, 255) if editable else (170, 170, 175))
    surf.blit(t, (rect.x + 7, rect.centery - t.get_height() // 2))


def draw_wsetup(surf):
    surf.fill((28, 28, 34))
    title = font.render('WIFI SETUP', True, (255, 255, 255))
    surf.blit(title, (int(SCREEN_W * 0.04), int(SCREEN_H * 0.025)))
    sub = tiny_font.render('2.4 GHz only (Pi Zero 2 W)', True, (150, 150, 155))
    surf.blit(sub, (int(SCREEN_W * 0.04) + title.get_width() + 14, int(SCREEN_H * 0.04)))

    if wsetup_mode == 'LIST':
        status = (wsetup_busy + '...') if wsetup_busy else wsetup_msg
        color = ORANGE if wsetup_busy else wsetup_msg_color
        surf.blit(tiny_font.render(status[:70], True, color), (int(SCREEN_W * 0.04), int(SCREEN_H * 0.098)))
        for i in range(WSETUP_MAX_ROWS):
            n = wsetup_scroll + i
            if n >= len(wsetup_nets):
                break
            net = wsetup_nets[n]
            r = _ws_row_rect(i)
            ok = wsetup_key_mgmt(net['sec']) != 'unsupported'
            pygame.draw.rect(surf, (52, 56, 70) if ok else (40, 40, 44), r, 0, 5)
            info = f"~{net['dbm']} dBm  {net['sec'] or 'OPEN'}"
            it = tiny_font.render(info, True, (190, 190, 195) if ok else (120, 120, 125))
            surf.blit(it, (r.right - it.get_width() - 10, r.centery - it.get_height() // 2))
            name = ('* ' if net['in_use'] else '') + net['ssid']
            name = _fit_head(name, font, r.w - it.get_width() - 30)
            nt = font.render(name, True, (255, 255, 255) if ok else (130, 130, 135))
            surf.blit(nt, (r.x + 10, r.centery - nt.get_height() // 2))
        if len(wsetup_nets) > WSETUP_MAX_ROWS:
            pos = tiny_font.render(f'{wsetup_scroll + 1}-{min(len(wsetup_nets), wsetup_scroll + WSETUP_MAX_ROWS)}'
                                   f'/{len(wsetup_nets)}', True, (170, 170, 175))
            surf.blit(pos, (int(SCREEN_W * 0.86), int(SCREEN_H * 0.40)))
        for b in wsetup_buttons_list:
            b.draw(surf)
    else:
        surf.blit(tiny_font.render('SSID', True, (170, 170, 175)), (SSID_RECT.x, SSID_RECT.y - int(SCREEN_H * 0.03)))
        surf.blit(tiny_font.render('PASSWORD', True, (170, 170, 175)), (PASS_RECT.x, PASS_RECT.y - int(SCREEN_H * 0.03)))
        _ws_draw_field(surf, SSID_RECT, wsetup_ssid, False, wsetup_focus == 'SSID', wsetup_sec is None)
        editable = wsetup_pass_editable()
        _ws_draw_field(surf, PASS_RECT, wsetup_pass if editable else '', not wsetup_show_pass,
                       wsetup_focus == 'PASS', editable)
        for b in wsetup_buttons_input:
            b.draw(surf)
        status = (wsetup_busy + '...') if wsetup_busy else wsetup_msg
        color = ORANGE if wsetup_busy else wsetup_msg_color
        surf.blit(tiny_font.render(_fit_head(status, tiny_font, int(SCREEN_W * 0.43)), True, color),
                  (int(SCREEN_W * 0.55), int(SCREEN_H * 0.355)))
        for k in wsetup_keys:
            kind = k['kind']
            active = (kind == 'SHIFT' and wsetup_shift) or (kind == 'CAPS' and wsetup_caps)
            if k is wsetup_pressed_key:
                col = (30, 90, 140)
            elif active:
                col = (60, 130, 90)
            else:
                col = (70, 75, 90) if kind == 'char' else (52, 58, 76)
            pygame.draw.rect(surf, col, k['rect'], 0, 4)
            if kind == 'char':
                ch = _ws_char_for(k['base'])
                txt = font.render(ch, True, (255, 255, 255))
            else:
                txt = small_font.render(kind, True, (230, 230, 235))
            surf.blit(txt, (k['rect'].centerx - txt.get_width() // 2, k['rect'].centery - txt.get_height() // 2))



def _graceful_signal(signum, frame):
    """SIGTERM/SIGHUP (e.g. system shutdown) end the GUI like EXIT does."""
    raise SystemExit


for _sig_name in ('SIGTERM', 'SIGHUP'):
    try:
        signal.signal(getattr(signal, _sig_name), _graceful_signal)
    except (AttributeError, ValueError, OSError):
        pass


TEST_PANEL_RECT = pygame.Rect(int(SCREEN_W*0.03), int(SCREEN_H*0.43), int(SCREEN_W*0.54), int(SCREEN_H*0.21))
RAW_RECT = pygame.Rect(int(SCREEN_W*0.23), int(SCREEN_H*0.565), int(SCREEN_W*0.24), int(SCREEN_H*0.052))

test_buttons = [
    Button((0.05, 0.455, 0.13, 0.052), 'CHK NG', send_test_checksum_ng, color=(100,80,80), text_font=tiny_font),
    Button((0.20, 0.455, 0.13, 0.052), 'CMD 99', send_test_invalid_command, color=(100,80,80), text_font=tiny_font),
    Button((0.35, 0.455, 0.13, 0.052), 'EARLY', send_test_reset_early_detect, color=(100,80,80), text_font=tiny_font),
    Button((0.05, 0.525, 0.13, 0.052), 'STAGE1', send_test_stage1_false_packet, color=(100,80,80), text_font=tiny_font),
]


def raw_send_action():
    global raw_hex_text
    if raw_hex_text.strip():
        send_raw_hex(raw_hex_text)


test_buttons.append(Button((0.49, 0.565, 0.07, 0.052), 'RAW', raw_send_action, color=(90,80,110), text_font=tiny_font))



# ==========================================
# 5. 画面の状態・部品(v4.0)
# ==========================================
# 配色(画面イメージ NTC-1A_2ch_GUI_*.svg に合わせる)
C_BG = (20, 24, 28)
C_PANEL = (29, 36, 43)
C_PANEL2 = (23, 28, 33)
C_BORDER = (51, 64, 74)
C_BORDER2 = (74, 90, 102)
C_KEY = (42, 52, 61)
C_TEXT = (232, 237, 241)
C_DIM = (159, 176, 188)
C_DIM2 = (125, 142, 154)
C_OK = (61, 220, 151)
C_ACCENT = (43, 179, 154)
C_WARN = (255, 199, 102)
C_WARN_BG = (58, 44, 16)
C_WARN_BD = (240, 160, 48)
C_RED = (181, 68, 46)
C_ERR = (255, 107, 90)
C_INPUT_BG = (16, 21, 26)
C_SEL_BG = (15, 43, 39)

MAINT_IDLE_RETURN_S = 0       # >0: 保守モード(画面操作で入った場合のみ)を、この秒数の無操作で利用者モードへ戻す。既定は無効
MAX_DIGITS = {'tens': 3, 'preset': 8}   # TC106 へ送る範囲: 張力 0..255、長さ 0..16777215(通信モジュールが検査する)

ui_mode = 'maint' if MAINT_AT_START else 'user'     # 'user' / 'maint'
ui_screen = 'main'                                  # 'main' / 'menu' / 'test'
ch_vals = {1: {'tens': '', 'preset': ''}, 2: {'tens': '', 'preset': ''}}
sel_field = (1, 'tens')
last_tx = {1: None, 2: None, 'adj': None}           # {'text', 'time', 'ok'}
field_rects = []                                    # 描画のたびに作り直す: [((ch, key), Rect)]
last_input_t = time.monotonic()

test_panel_open = False       # ui_screen == 'test' のとき True(従来の変数名を残す)
raw_hex_text = ""
raw_input_active = False

# 時刻同期の状態(timedatectl を 30 秒ごとに読むだけ。何も変更しない)
clock_state = {'sync': None}


def _clock_worker():
    while True:
        sync = None
        try:
            r = subprocess.run(['timedatectl', 'show', '-p', 'NTPSynchronized', '--value'],
                               stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=3)
            v = (r.stdout or '').strip().lower()
            sync = True if v == 'yes' else False if v == 'no' else None
        except Exception:
            sync = None
        clock_state['sync'] = sync
        time.sleep(30.0)


threading.Thread(target=_clock_worker, name='clock-state', daemon=True).start()


def ch2_on():
    """CH2 の通信ポートが開いているか(開いていれば CH2 は動く)。"""
    return ch2_link.is_open()


def editable_fields():
    out = [(1, 'tens'), (1, 'preset')]
    if ch2_on():
        out += [(2, 'tens'), (2, 'preset')]
    return out


def port_is_open():
    s = getattr(comm, 'ser', None)
    try:
        return bool(s is not None and s.is_open)
    except Exception:
        return False


def link_count():
    return (1 if port_is_open() else 0) + (1 if ch2_on() else 0)


def connected_channels():
    return [1] + ([2] if ch2_on() else [])


last_action = None                                   # 利用者モードの「最後の操作」行用: {'label', 'time', 'ok'}


def _note_action(label, ok):
    global last_action
    last_action = {'label': label, 'time': time.strftime('%H:%M:%S'), 'ok': bool(ok)}


def _record_tx(chn, text, ok):
    last_tx[chn] = {'text': text, 'time': time.strftime('%H:%M:%S'), 'ok': bool(ok)}
    _note_action(text.split()[0].split('=')[0], ok)       # 'SEND' / 'RESET'


def do_send(chn):
    """SEND. CH1 は従来の通信モジュール、CH2 は ChannelLink(値は CH1 の欄に入れて 2 本目のポートへ送る。HYPOTHESIS)。"""
    if chn not in connected_channels():
        return False
    v = ch_vals[chn]
    tens = int(v['tens'] or 0)
    ok = send_phase3_tension(tens, 0) if chn == 1 else ch2_link.send_tension(tens)
    _record_tx(chn, f"SEND TENSION={tens}", ok)
    return ok


def do_reset(chn):
    if chn not in connected_channels():
        return False
    v = ch_vals[chn]
    preset, tens = int(v['preset'] or 0), int(v['tens'] or 0)
    ok = send_phase3_reset(preset, tens, 0, 0) if chn == 1 else ch2_link.send_reset(preset, tens)
    _record_tx(chn, f"RESET PRESET={preset} TENSION={tens}", ok)
    return ok


def do_sensadj():
    ok = send_phase3_sensadj()
    if ch2_on():
        ok = bool(ch2_link.send_sensadj()) and bool(ok)
    last_tx['adj'] = {'text': 'SENS ADJ', 'time': time.strftime('%H:%M:%S'), 'ok': bool(ok)}
    _note_action('SENS ADJ', ok)
    return ok


def send_all():
    for c in connected_channels():
        do_send(c)


def ask_reset(chn=None):
    chs = connected_channels() if chn is None else [chn]
    names = '・'.join(f'CH{c}' for c in chs)
    other = [c for c in (1, 2) if c not in chs]
    lines = [tr(f'{names} の PRESET と SET TENSION を送り、RESET します。',
                f'Send PRESET and SET TENSION of {names} and RESET.')]
    if other and not ch2_on():
        lines.append(tr('CH2 は未使用のため送りません。', 'CH2 is not in use and is not sent.'))
    open_confirm(tr('RESET を送信しますか?', 'Send RESET?'), lines,
                 tr('RESET を送る', 'Send RESET'), lambda: [do_reset(c) for c in chs])


def ask_sensadj():
    open_confirm(tr('SENS ADJ を送信しますか?', 'Send SENS ADJ?'),
                 [tr('SENS ADJ コマンドを TC106 へ送ります。' + ('(CH1・CH2)' if ch2_on() else '(CH1 のみ)'),
                     'Sends the SENS ADJ command to the TC106.' + (' (CH1, CH2)' if ch2_on() else ' (CH1 only)'))],
                 tr('SENS ADJ を送る', 'Send SENS ADJ'), do_sensadj)


def on_digit(d):
    c, k = sel_field
    if len(ch_vals[c][k]) < MAX_DIGITS[k]:
        ch_vals[c][k] += d


def on_clear():
    c, k = sel_field
    ch_vals[c][k] = ''


def on_enter():
    global sel_field
    order = editable_fields()
    sel_field = order[(order.index(sel_field) + 1) % len(order)] if sel_field in order else order[0]


def set_ui_mode(new, how):
    """モード切替。通信・ログ・入力値には触れない。切替はログに NOTE として残す。"""
    global ui_mode, ui_screen, last_input_t
    if new == ui_mode:
        return
    old, ui_mode, ui_screen = ui_mode, new, 'main'
    last_input_t = time.monotonic()
    log_note(f'UI MODE {old}->{new} ({how})')
    rebuild_main_buttons()
    rebuild_menu_buttons()


def go_maint_confirm():
    open_confirm(tr('保守モードにしますか?', 'Switch to maintenance mode?'),
                 [tr('保守・試験用の画面です。通信とログは続きます。', 'For maintenance and tests. Communication and logging continue.'),
                  tr('SEND / RESET は CH ごとに押します。', 'SEND / RESET are per channel.')],
                 tr('保守モードにする', 'Maintenance mode'), lambda: set_ui_mode('maint', 'menu'), danger=False)


class DButton:
    """設計座標(800x480)で置くボタン。label / enabled は関数でもよい。"""
    def __init__(self, rect, label, action, color=C_KEY, fg=C_TEXT, size=16, bold=True,
                 enabled=True, border=C_BORDER2):
        self.rect = R(*rect)
        self.label, self.action, self.color, self.fg = label, action, color, fg
        self.size, self.bold, self.enabled, self.border = size, bold, enabled, border
        self.pressed = False

    def is_enabled(self):
        return self.enabled() if callable(self.enabled) else self.enabled

    def draw(self, surf):
        en = self.is_enabled()
        col = self.color() if callable(self.color) else self.color
        fg = self.fg
        if not en:
            col, fg = (34, 38, 44), (105, 116, 125)
        elif self.pressed:
            col = tuple(max(0, int(c * 0.7)) for c in col)
        pygame.draw.rect(surf, col, self.rect, 0, 8)
        if self.border and en:
            pygame.draw.rect(surf, self.border, self.rect, 1, 8)
        text = self.label() if callable(self.label) else self.label
        lines = text.split('\n')
        f = F(self.size, self.bold)
        imgs = [f.render(t, True, fg) for t in lines]
        total = sum(i.get_height() for i in imgs)
        y = self.rect.centery - total // 2
        for img in imgs:
            surf.blit(img, (self.rect.centerx - img.get_width() // 2, y))
            y += img.get_height()

    def handle(self, pos, is_down):
        if not self.is_enabled():
            self.pressed = False
            return
        if is_down and self.rect.collidepoint(pos):
            self.pressed = True
        elif (not is_down) and self.pressed:
            self.pressed = False
            if self.rect.collidepoint(pos):
                self.action()


def text_at(surf, text, x, cy, size, color, align='l', bold=False):
    """設計座標の (x, 縦の中心 cy) に文字を置く。align: l / c / r。"""
    img = F(size, bold).render(text, True, color)
    X, Y = round(x * SX), round(cy * SY) - img.get_height() // 2
    if align == 'c':
        X -= img.get_width() // 2
    elif align == 'r':
        X -= img.get_width()
    surf.blit(img, (X, Y))
    return img.get_width() / SX


# ---- メイン画面のボタン(モードごと) ----
main_buttons = []


def rebuild_main_buttons():
    global main_buttons
    b = []
    geo = GEOM[ui_mode]
    py = geo['pad_y']
    keys = [['7', '8', '9'], ['4', '5', '6'], ['1', '2', '3']]
    for ri, row in enumerate(keys):
        for ci, k in enumerate(row):
            b.append(DButton((8 + ci * 98, py + ri * 54, 92, 48), k, lambda d=k: on_digit(d), size=22))
    b.append(DButton((8, py + 162, 286, 48), '0', lambda: on_digit('0'), size=22))
    b.append(DButton((312, py, 238, 48), 'SENS ADJ', ask_sensadj, color=C_PANEL, size=15))
    b.append(DButton((312, py + 54, 238, 48), 'CLEAR', on_clear, color=C_PANEL, size=15))
    b.append(DButton((312, py + 108, 238, 48), 'ENTER', on_enter, color=C_PANEL, size=15))
    b.append(DButton((312, py + 162, 238, 48), tr('MENU(Wi-Fi・電源)', 'MENU'),
                     lambda: open_screen('menu'), color=C_PANEL2, fg=C_DIM, size=14, bold=False, border=C_BORDER))
    if ui_mode == 'user':
        b.append(DButton((556, py, 238, 102), 'SEND', send_all, color=C_ACCENT, fg=(6, 32, 27), size=24, border=None))
        b.append(DButton((556, py + 108, 238, 102), 'RESET', lambda: ask_reset(None), color=C_RED,
                         fg=(255, 255, 255), size=24, border=None))
    else:
        for ci, c in enumerate((1, 2)):
            x = 556 + ci * 122
            en = (lambda c=c: c in connected_channels())
            b.append(DButton((x, py, 116, 102), f'SEND\nCH{c}', lambda c=c: do_send(c), color=C_ACCENT,
                             fg=(6, 32, 27), size=21, enabled=en, border=None))
            b.append(DButton((x, py + 108, 116, 102), f'RESET\nCH{c}', lambda c=c: ask_reset(c), color=C_RED,
                             fg=(255, 255, 255), size=21, enabled=en, border=None))
    main_buttons = b


GEOM = {
    'user': {'panel_y': 46, 'panel_h': 150, 'row0': 78, 'pitch': 38, 'row_h': 32, 'pad_y': 202, 'rows': 3},
    'maint': {'panel_y': 50, 'panel_h': 168, 'row0': 78, 'pitch': 34, 'row_h': 28, 'pad_y': 224, 'rows': 4},
}


def open_screen(name):
    global ui_screen, test_panel_open, raw_input_active
    ui_screen = name
    test_panel_open = (name == 'test')
    if name != 'test':
        raw_input_active = False


rebuild_main_buttons()


# ---- 描画の部品 ----
UNIT_TENS, UNIT_LEN = 'gf', 'm'   # 承認済みの画面イメージに合わせた表記。実機の単位は要確認(TC106 の設定値)
UNIT_ADC = 'ADC'                  # TENS ADC は 0..1023 の ADC 値。gf には換算しない(校正が済むまで)


def dashed_rect(surf, rect, color, width=1, dash=6, gap=4):
    x0, y0, x1, y1 = rect.left, rect.top, rect.right - 1, rect.bottom - 1
    for (ax, ay, bx, by) in ((x0, y0, x1, y0), (x0, y1, x1, y1), (x0, y0, x0, y1), (x1, y0, x1, y1)):
        length = max(abs(bx - ax), abs(by - ay))
        pos = 0
        while pos < length:
            end = min(length, pos + dash)
            t0, t1 = pos / length, end / length
            pygame.draw.line(surf, color, (ax + (bx - ax) * t0, ay + (by - ay) * t0),
                             (ax + (bx - ax) * t1, ay + (by - ay) * t1), width)
            pos += dash + gap


def chip(surf, x, parts, dot=None, fill=C_PANEL, border=C_BORDER):
    imgs = [F(14, b).render(t, True, c) for (t, c, b) in parts]
    tw = sum(i.get_width() for i in imgs) / SX
    w = tw + 24 + (16 if dot else 0)
    rect = R(x, 12, w, 32)
    pygame.draw.rect(surf, fill, rect, 0, 6)
    pygame.draw.rect(surf, border, rect, 1, 6)
    cx = x + 12
    if dot:
        kind, color = dot
        center = (round((cx + 5) * SX), round(28 * SY))
        if kind == 'fill':
            pygame.draw.circle(surf, color, center, max(3, round(5 * FS)))
        else:
            pygame.draw.circle(surf, color, center, max(3, round(4 * FS)), 2)
        cx += 16
    px = round(cx * SX)
    for img in imgs:
        surf.blit(img, (px, rect.centery - img.get_height() // 2))
        px += img.get_width()
    return x + w + 8


def rx_chip_style(status):
    if status == 'OK':
        return ('fill', C_OK), C_OK
    if status == 'LOST':
        return ('fill', C_ERR), C_ERR
    return ('ring', C_WARN), C_WARN


def draw_status_band(surf, tel, tel2):
    text_at(surf, 'NTC-1A', 8, 28, 20, C_TEXT, 'l', True)
    x = 96
    dot, col = rx_chip_style(tel['rx_status'])
    x = chip(surf, x, [('CH1 RX ', C_TEXT, False), (tel['rx_status'], col, True)], dot=dot)
    if ch2_on():
        dot, col = rx_chip_style(tel2['rx_status'])
        x = chip(surf, x, [('CH2 RX ', C_TEXT, False), (tel2['rx_status'], col, True)], dot=dot)
    elif CH2_ALLOWED:
        x = chip(surf, x, [('CH2 RX ', C_WARN, False), (tr('未接続', 'NO LINK'), C_WARN, True)],
                 dot=('ring', C_WARN), fill=C_WARN_BG, border=C_WARN_BD)
    else:
        x = chip(surf, x, [('CH2 RX ', C_TEXT, False), (tr('未使用', 'UNUSED'), C_DIM, True)], dot=('ring', C_DIM))
    x = chip(surf, x, [('LINK ', C_TEXT, False), (f'{link_count()}/2', C_TEXT, True)])
    sync = clock_state['sync']
    if sync:
        x = chip(surf, x, [(tr('時刻 ', 'TIME '), C_TEXT, False), (tr('同期', 'SYNC'), C_OK, True)])
    else:
        x = chip(surf, x, [(tr('時刻 ', 'TIME '), C_WARN, False), (tr('未同期', 'NO SYNC') if sync is False else tr('不明', 'UNKNOWN'), C_WARN, True)],
                 fill=C_WARN_BG, border=C_WARN_BD)
    if ui_mode == 'maint':
        x = chip(surf, x, [(tr('保守', 'MAINT'), C_WARN, True)], fill=C_WARN_BG, border=C_WARN_BD)
        st = wifi_state if wifi_monitor_on else {}
        if st.get('status') == 'OK':
            lab, wcol = wifi_quality(st['signal'])
            parts = [('Wi-Fi ', C_TEXT, False), (str(st['signal']), wcol, True)]
        else:
            parts = [('Wi-Fi ', C_DIM, False), ('--', C_DIM, True)]
        chip(surf, x, parts)
    # REC / ログの状態(右端)
    if logger is None:
        text_at(surf, 'LOG OFF', 792, 28, 14, C_DIM, 'r')
    elif logger.healthy:
        w = text_at(surf, 'REC', 792, 28, 14, C_DIM, 'r')
        pygame.draw.circle(surf, C_ERR, (round((792 - w - 12) * SX), round(28 * SY)), max(3, round(5 * FS)))
    else:
        text_at(surf, 'LOG ERR', 792, 28, 14, C_ERR, 'r', True)


def draw_panel(surf, c, tel):
    geo = GEOM[ui_mode]
    x = 8 if c == 1 else 404
    enabled = c in connected_channels()
    rect = R(x, geo['panel_y'], 388, geo['panel_h'])
    pygame.draw.rect(surf, C_PANEL if enabled else C_PANEL2, rect, 0, 8)
    if enabled:
        pygame.draw.rect(surf, C_BORDER, rect, 1, 8)
    else:
        dashed_rect(surf, rect, C_BORDER2, 1, 7, 5)
    text_at(surf, f'CH{c}', x + 8, geo['panel_y'] + 18, 18, C_TEXT if enabled else (203, 214, 222), 'l', True)
    if enabled:
        text_at(surf, ('TC106 列' if USE_JP else 'TC106 ') + ('A' if c == 1 else 'B'), x + 380, geo['panel_y'] + 18, 12, C_DIM, 'r')
    elif c == 2:
        tag = R(x + 276, geo['panel_y'] + 3, 104, 20)
        pygame.draw.rect(surf, C_WARN_BD if CH2_ALLOWED else C_BORDER2, tag, 1, 4)
        text_at(surf, tr('未接続', 'NO LINK') if CH2_ALLOWED else tr('未使用', 'UNUSED'), x + 328, geo['panel_y'] + 13, 12,
                C_WARN if CH2_ALLOWED else C_DIM, 'c')
    rows = [('SET TENSION', 'tens', UNIT_TENS, False), ('PRESET', 'preset', UNIT_LEN, False), ('COUNT', 'count', UNIT_LEN, True)]
    if ui_mode == 'maint':
        rows.append(('TENS ADC', 'adc', UNIT_ADC, True))
    dim = tel['rx_status'] != 'OK'
    for i, (label, key, unit, ro) in enumerate(rows):
        top = geo['row0'] + i * geo['pitch']
        text_at(surf, label, x + 8, top + geo['row_h'] / 2, 13, C_DIM)
        box = R(x + 108, top, 228, geo['row_h'])
        selected = enabled and (c, key) == sel_field
        if not enabled or ro:
            dashed_rect(surf, box, C_BORDER2, 1, 4, 3)
            if not enabled:
                val = '------'
            elif key == 'count':
                val = '------' if ui_mode == 'user' else ('---' if tel['wind_length'] is None else str(tel['wind_length']))
            else:
                val = '---' if tel['actual_tension'] is None else str(tel['actual_tension'])
            vcol = C_DIM2 if (not enabled or dim or val.strip('-') == '') else (203, 214, 222)
        else:
            pygame.draw.rect(surf, C_SEL_BG if selected else C_INPUT_BG, box, 0, 5)
            pygame.draw.rect(surf, C_ACCENT if selected else C_BORDER2, box, 2 if selected else 1, 5)
            val = ch_vals[c][key]
            vcol = C_TEXT
            field_rects.append(((c, key), box))
        img = F(20, True).render(val, True, vcol)
        vx = box.right - round(8 * SX) - img.get_width()
        surf.blit(img, (vx, box.centery - img.get_height() // 2))
        if selected and int(time.monotonic() * 2) % 2 == 0:
            cx = box.right - round(5 * SX)
            pygame.draw.line(surf, C_ACCENT, (cx, box.top + round(5 * SY)), (cx, box.bottom - round(5 * SY)), max(2, round(2 * FS)))
        text_at(surf, unit, x + 342, top + geo['row_h'] / 2 - 1, 12, C_DIM)


def draw_tx_line(surf):
    rect = R(8, 438, 784, 24)
    pygame.draw.rect(surf, C_PANEL2, rect, 0, 5)
    pygame.draw.rect(surf, C_BORDER, rect, 1, 5)
    x = 16
    x += text_at(surf, tr('最終送信', 'LAST TX'), x, 450, 12, C_DIM) + 14
    for c in (1, 2):
        t = last_tx[c]
        x += text_at(surf, f'CH{c}', x, 450, 12, C_OK if c in connected_channels() else C_DIM2, 'l', True) + 6
        if c not in connected_channels() or t is None:
            x += text_at(surf, '--', x, 450, 12, C_DIM2) + 18
        else:
            res = tr('送出OK', 'TX OK') if t['ok'] else tr('送出失敗', 'TX FAIL')
            x += text_at(surf, f"{t['text']} {t['time']} ", x, 450, 12, C_TEXT)
            x += text_at(surf, res, x, 450, 12, C_OK if t['ok'] else C_ERR, 'l', True) + 18
    t = last_tx['adj']
    if t:
        text_at(surf, f"ADJ {t['time']} " + ('OK' if t['ok'] else 'FAIL'), 784, 450, 12, C_DIM, 'r')


def draw_user_result(surf):
    """利用者モード: 最後に押した操作の結果を 1 行で出す(E11)。
    『送信しました』は Pi が送り出したという意味で、TC106 が受け取った証拠ではない(保守モードの『送出OK』と同じ)。"""
    rect = R(8, 438, 784, 24)
    pygame.draw.rect(surf, C_PANEL2, rect, 0, 5)
    pygame.draw.rect(surf, C_BORDER, rect, 1, 5)
    x = 16
    x += text_at(surf, tr('最後の操作', 'LAST'), x, 450, 12, C_DIM) + 14
    t = last_action
    if t is None:
        text_at(surf, '--', x, 450, 12, C_DIM2)
        return
    x += text_at(surf, f"{t['label']}  {t['time']}  ", x, 450, 12, C_TEXT)
    if t['ok']:
        text_at(surf, tr('送信しました', 'SENT'), x, 450, 12, C_OK, 'l', True)
    else:
        text_at(surf, tr('送信できませんでした。保守担当へ', 'NOT SENT - call maintenance'), x, 450, 13, C_ERR, 'l', True)


def draw_main(surf, tel, tel2):
    field_rects.clear()
    draw_status_band(surf, tel, tel2)
    draw_panel(surf, 1, tel)
    draw_panel(surf, 2, tel2)
    for b in main_buttons:
        b.draw(surf)
    if ui_mode == 'maint':
        draw_tx_line(surf)
        hint = list(log_lines)[-1] if log_lines else ''
        text_at(surf, hint[:90], 792, 474, 11, C_DIM2, 'r')
    else:
        draw_user_result(surf)
        text_at(surf, tr('設定欄を選んで数字を入力 → ENTER で確定 → SEND で送信',
                         'Select a field, type digits, ENTER, then SEND'), 792, 474, 11, C_DIM2, 'r')


# ---- MENU / TEST 画面 ----
WIFI_PANEL_RECT = R(530, 64, 262, 214)
port_dropdown = Dropdown((270 / DW, 64 / DH, 250 / DW, 40 / DH), small_font)
port2_dropdown = Dropdown((270 / DW, 276 / DH, 250 / DW, 40 / DH), small_font, startup=STARTUP_PORT2, with_none=True)
port2_dropdown.select(STARTUP_PORT2 if ch2_link.is_open() else None)
menu_buttons = []


def ask_power(kind):
    if kind == 'poweroff':
        open_confirm(tr('電源を切りますか?', 'Shut down the Raspberry Pi?'),
                     [tr('ログを保存して閉じてから、電源断にします。', 'The log is saved and closed first, then the Pi powers off.'),
                      tr('画面が消えて数秒たってから、電源を切ってください。', 'Wait a few seconds after the screen goes dark.'),
                      tr('ESP32 / TC106 は動き続けます。', 'ESP32 / TC106 keep running.')],
                     tr('電源断', 'Shut down'), lambda: run_power('poweroff'))
    else:
        open_confirm(tr('再起動しますか?', 'Reboot the Raspberry Pi?'),
                     [tr('ログを保存して閉じてから、再起動します。', 'The log is saved and closed first, then the Pi reboots.'),
                      tr('ESP32 / TC106 は動き続けます。', 'ESP32 / TC106 keep running.')],
                     tr('再起動', 'Reboot'), lambda: run_power('reboot'))


def switch_mode_from_menu():
    if ui_mode == 'user':
        go_maint_confirm()
    else:
        set_ui_mode('user', 'menu')


def rebuild_menu_buttons():
    global menu_buttons
    b = []
    b.append(DButton((640, 8, 152, 40), tr('戻る', 'BACK'), lambda: open_screen('main'), size=16))
    b.append(DButton((8, 64, 250, 44),
                     lambda: tr('保守モードへ', 'To maintenance') if ui_mode == 'user' else tr('利用者モードへ', 'To user mode'),
                     switch_mode_from_menu, color=(52, 70, 96), size=15))
    b.append(DButton((8, 116, 250, 44),
                     lambda: tr('Wi-Fi 電波モニタ ', 'Wi-Fi monitor ') + ('ON' if wifi_monitor_on else 'OFF'),
                     toggle_wifi_monitor, color=lambda: (50, 140, 90) if wifi_monitor_on else (50, 110, 130), size=15))
    b.append(DButton((8, 168, 250, 44), tr('Wi-Fi 設定', 'WIFI SETUP'), open_wsetup, color=(110, 90, 150), size=15))
    b.append(DButton((8, 220, 250, 44), tr('再起動', 'REBOOT'), lambda: ask_power('reboot'), color=(190, 110, 40), size=15))
    b.append(DButton((8, 272, 250, 44), tr('電源断(SHUTDOWN)', 'SHUTDOWN'), lambda: ask_power('poweroff'),
                     color=C_RED, fg=(255, 255, 255), size=15, border=None))
    for i, m in enumerate(('RUN', 'STOP', 'MARK')):
        col = {'RUN': (60, 110, 80), 'STOP': (120, 80, 70), 'MARK': (80, 90, 120)}[m]
        b.append(DButton((270 + i * 86, 116, 78, 44), m, lambda m=m: log_note(m), color=col, size=14))
    if ui_mode == 'maint':
        b.append(DButton((270, 168, 122, 44), 'SAFE ON', lambda: send_phase3_safe(True), color=(90, 90, 110), size=14))
        b.append(DButton((398, 168, 122, 44), 'SAFE OFF', lambda: send_phase3_safe(False), color=(90, 90, 110), size=14))
        if TEST_MODE_ENABLED:
            b.append(DButton((270, 220, 250, 44), tr('試験パネル(--test-mode)', 'TEST PANEL'),
                             lambda: open_screen('test'), color=(90, 90, 110), size=14))
    menu_buttons = b


rebuild_menu_buttons()


def draw_menu(surf):
    text_at(surf, 'MENU', 16, 28, 20, C_TEXT, 'l', True)
    text_at(surf, tr('現在: ', 'Now: ') + (tr('保守モード', 'MAINTENANCE') if ui_mode == 'maint' else tr('利用者モード', 'USER')),
            140, 28, 14, C_WARN if ui_mode == 'maint' else C_DIM, 'l', True)
    for b in menu_buttons:
        b.draw(surf)
    if ui_mode == 'maint':
        text_at(surf, 'CH1 PORT', 270, 56, 11, C_DIM2)
        text_at(surf, 'CH2 PORT', 270, 268, 11, C_DIM2)
    if wifi_monitor_on:
        draw_wifi_panel(surf)
    else:
        pygame.draw.rect(surf, C_PANEL2, WIFI_PANEL_RECT, 0, 6)
        dashed_rect(surf, WIFI_PANEL_RECT, C_BORDER2, 1, 5, 4)
        text_at(surf, tr('Wi-Fi 電波モニタ: OFF', 'Wi-Fi monitor: OFF'), 661, 171, 13, C_DIM, 'c')
    for i, line in enumerate(list(log_lines)[-5:]):
        text_at(surf, line[:100], 8, 336 + i * 22, 12, C_DIM2)
    port_dropdown_visible = ui_mode == 'maint'
    if port_dropdown_visible:
        port2_dropdown.draw(surf)
        port_dropdown.draw(surf)


test_back_btn = DButton((640, 8, 152, 40), tr('戻る', 'BACK'), lambda: open_screen('menu'), size=16)


def draw_test_screen(surf):
    text_at(surf, tr('試験パネル', 'TEST PANEL'), 16, 28, 20, C_TEXT, 'l', True)
    text_at(surf, tr('保守用。TC106 パーサの回帰試験(--test-mode)', 'Phase3 parser regression tests (--test-mode)'), 160, 28, 12, C_DIM)
    test_back_btn.draw(surf)
    pygame.draw.rect(surf, (42, 42, 48), TEST_PANEL_RECT, 0, 6)
    pygame.draw.rect(surf, (105, 105, 120), TEST_PANEL_RECT, 2, 6)
    screen_title = tiny_font.render("Phase3 parser regression tests", True, (220, 220, 220))
    surf.blit(screen_title, (TEST_PANEL_RECT.x + 8, TEST_PANEL_RECT.y + 4))
    for b in test_buttons:
        b.draw(surf)
    pygame.draw.rect(surf, (25, 25, 28), RAW_RECT, 0, 3)
    pygame.draw.rect(surf, (255, 255, 255) if raw_input_active else (120, 120, 120), RAW_RECT, 2, 3)
    raw_txt = tiny_font.render(raw_hex_text[-34:] or "HEX...", True, (255, 255, 0) if raw_input_active else (190, 190, 190))
    surf.blit(raw_txt, (RAW_RECT.x + 5, RAW_RECT.centery - raw_txt.get_height() // 2))


# ---- 確認画面・電源断中の表示 ----
confirm_cancel_btn = DButton((164, 270, 228, 56), tr('キャンセル', 'CANCEL'), close_confirm, size=20)
confirm_yes_btn = DButton((404, 270, 228, 56), 'OK', confirm_yes, color=C_RED, fg=(255, 255, 255), size=20, border=None)


def draw_confirm(surf):
    dlg = confirm_dlg
    dim = pygame.Surface((SCREEN_W, SCREEN_H), pygame.SRCALPHA)
    dim.fill((5, 8, 10, 184))
    surf.blit(dim, (0, 0))
    box = R(140, 120, 520, 240)
    pygame.draw.rect(surf, C_PANEL, box, 0, 12)
    pygame.draw.rect(surf, C_RED if dlg['danger'] else C_ACCENT, box, 2, 12)
    text_at(surf, dlg['title'], 164, 152, 24, C_TEXT, 'l', True)
    for i, line in enumerate(dlg['lines'][:3]):
        text_at(surf, line, 164, 188 + i * 24, 15, (203, 214, 222))
    confirm_yes_btn.label = dlg['yes_label']
    confirm_yes_btn.color = C_RED if dlg['danger'] else C_ACCENT
    confirm_cancel_btn.draw(surf)
    confirm_yes_btn.draw(surf)
    left = max(0, int(dlg['deadline'] - time.monotonic()) + 1)
    text_at(surf, tr(f'{left} 秒で自動キャンセル', f'Auto-cancel in {left} s'), 400, 342, 12, C_DIM2, 'c')


def draw_power_overlay(surf):
    surf.fill((20, 20, 24))
    if power_requested == 'poweroff':
        text_at(surf, tr('電源を切っています…', 'Shutting down...'), 400, 210, 28, C_WARN, 'c', True)
        text_at(surf, tr('画面が消えて数秒たってから、電源を切ってください。', 'Wait a few seconds after the screen goes dark.'),
                400, 262, 16, (203, 214, 222), 'c')
    else:
        text_at(surf, tr('再起動しています…', 'Rebooting...'), 400, 230, 28, C_WARN, 'c', True)


# ==========================================
# 6. メインループ
# ==========================================
def handle_keydown(ev):
    """ESC: 確認画面 -> 閉じる、MENU/試験パネル -> 戻る、メイン画面 -> 終了(ログは閉じる)。"""
    global raw_hex_text, ui_screen, raw_input_active
    if ev.key == pygame.K_ESCAPE:
        if confirm_dlg is not None:
            close_confirm()
        elif power_requested:
            pass
        elif ui_screen == 'test':
            open_screen('menu')
        elif ui_screen == 'menu':
            open_screen('main')
        else:
            raise SystemExit
    elif ui_screen == 'test' and raw_input_active:
        if ev.key == pygame.K_RETURN:
            raw_send_action()
        elif ev.key == pygame.K_BACKSPACE:
            raw_hex_text = raw_hex_text[:-1]
        else:
            chx = ev.unicode.upper()
            if chx in "0123456789ABCDEF ":
                raw_hex_text += chx


def _same_dev(a, b):
    return bool(a and b and os.path.realpath(a) == os.path.realpath(b))


def change_port1(new_port):
    """CH1 のポートを切り替える。CH2 が使っているポートは選べない(表示を元に戻す)。"""
    if ch2_on() and _same_dev(new_port, ch2_link.port):
        NTC_1A_utils.out(f"[UI] CH1 port {new_port} is used by CH2: not changed")
        port_dropdown.select(getattr(comm, 'ser', None) and comm.ser.port or STARTUP_PORT)
        return
    NTC_1A_utils.out(f"[UI] CH1 port change: {new_port}")
    log_note(f"CH1_PORT {new_port}")
    stop_serial()
    start_serial_thread(new_port)


def change_port2(new_port):
    """CH2 のポートを切り替える。(none) なら切り離す。CH1 が使っているポートは選べない。"""
    if new_port == Dropdown.NONE_LABEL:
        NTC_1A_utils.out("[UI] CH2 port: disconnected")
        log_note("CH2_PORT none")
        ch2_link.stop()
        return
    cur1 = getattr(getattr(comm, 'ser', None), 'port', None) or STARTUP_PORT
    if port_is_open() and _same_dev(new_port, cur1):
        NTC_1A_utils.out(f"[UI] CH2 port {new_port} is used by CH1: not changed")
        port2_dropdown.select(ch2_link.port if ch2_on() else None)
        return
    NTC_1A_utils.out(f"[UI] CH2 port change: {new_port}")
    log_note(f"CH2_PORT {new_port}")
    ch2_link.start(new_port)
    if not ch2_on():
        port2_dropdown.select(None)


def handle_click(pos, is_down):
    global sel_field, raw_input_active
    if confirm_dlg is not None:
        confirm_cancel_btn.handle(pos, is_down)
        if confirm_dlg is not None:          # キャンセルで閉じた後は、OK を処理しない
            confirm_yes_btn.handle(pos, is_down)
        return
    if ui_screen == 'main':
        if is_down:
            for key, rect in field_rects:
                if rect.collidepoint(pos):
                    sel_field = key
        for b in main_buttons:
            b.handle(pos, is_down)
    elif ui_screen == 'menu':
        if ui_mode == 'maint' and is_down:
            if port2_dropdown.expanded:
                new_port2 = port2_dropdown.handle(pos)
                if new_port2:
                    change_port2(new_port2)
            else:
                new_port = port_dropdown.handle(pos)
                if new_port:
                    change_port1(new_port)
                elif not port_dropdown.expanded:
                    new_port2 = port2_dropdown.handle(pos)
                    if new_port2:
                        change_port2(new_port2)
        if not (ui_mode == 'maint' and (port_dropdown.expanded or port2_dropdown.expanded)):
            for b in menu_buttons:
                b.handle(pos, is_down)
    elif ui_screen == 'test':
        test_back_btn.handle(pos, is_down)
        if is_down:
            raw_input_active = RAW_RECT.collidepoint(pos)
        for b in test_buttons:
            b.handle(pos, is_down)


try:
    while True:
        now = time.monotonic()
        telemetry = get_telemetry()
        telemetry2 = ch2_link.get_telemetry()

        for ev in pygame.event.get():
            if ev.type == pygame.QUIT:
                raise SystemExit

            if ev.type == pygame.KEYDOWN and wsetup_open:
                wsetup_keydown(ev)
                continue
            if ev.type == pygame.KEYDOWN:
                handle_keydown(ev)

            click_pos = None
            is_down = False
            if ev.type in (pygame.MOUSEBUTTONDOWN, pygame.MOUSEBUTTONUP):
                click_pos = ev.pos
                is_down = (ev.type == pygame.MOUSEBUTTONDOWN)
            elif ev.type in (pygame.FINGERDOWN, pygame.FINGERUP):
                click_pos = (int(ev.x * SCREEN_W), int(ev.y * SCREEN_H))
                is_down = (ev.type == pygame.FINGERDOWN)

            if click_pos:
                last_input_t = now
                if power_requested:
                    continue
                if wsetup_open:
                    wsetup_click(click_pos, is_down)
                    continue
                handle_click(click_pos, is_down)

        if confirm_dlg is not None and now > confirm_dlg['deadline']:
            close_confirm()
        if wsetup_open and not wsetup_busy and now - wsetup_last_input > WSETUP_IDLE_S:
            close_wsetup()
            NTC_1A_utils.out('[UI] WIFI SETUP: closed (idle)')
        if power_requested and now - power_requested_at > POWER_WAIT_TIMEOUT_S:
            NTC_1A_utils.out(f'[UI] {POWER_NOTE[power_requested]}: no shutdown signal within 60 s, UI resumed')
            power_requested = None
            resume_logger('POWER REQUEST TIMEOUT')
        if (MAINT_IDLE_RETURN_S > 0 and ui_mode == 'maint' and not MAINT_AT_START
                and now - last_input_t > MAINT_IDLE_RETURN_S and confirm_dlg is None and not wsetup_open):
            set_ui_mode('user', 'idle')

        # --- 描画 ---
        screen.fill(C_BG)
        if power_requested:
            draw_power_overlay(screen)
        elif wsetup_open:
            draw_wsetup(screen)
        else:
            if ui_screen == 'main':
                draw_main(screen, telemetry, telemetry2)
            elif ui_screen == 'menu':
                draw_menu(screen)
            else:
                draw_test_screen(screen)
            bt = tiny_font.render(f'{GUI_REVISION}  {BUILD_ID}', True, (110, 110, 120))
            screen.blit(bt, (6, SCREEN_H - bt.get_height() - 3))
            if confirm_dlg is not None:
                draw_confirm(screen)

        pygame.display.flip()
        clock.tick(30)

except SystemExit:
    pass
finally:
    wifi_stop_event.set()
    wsetup_token += 1
    stop_serial()
    ch2_link.stop()
    detach_log_hooks()
    if logger is not None:
        logger.stop()
    try:
        os.sync()   # push the closed CSV to disk before the OS goes down
    except (AttributeError, OSError):
        pass
    pygame.quit()
    sys.exit(0)
