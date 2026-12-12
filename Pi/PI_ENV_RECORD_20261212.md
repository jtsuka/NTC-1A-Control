# Pi の環境の記録(実機から取得、2026-12-12)

対象: ベンチの Raspberry Pi Zero 2 W(ユーザー `ntc`、ホスト名 `raspberrypi`)。区分: すべて CONFIRMED(実機のコマンド出力)。
取得: 2026-12-12 16:17 JST、SSH、`~/pi_env_report_20261212.txt` に保存。SSID・パスワードは含まない。

## 要点
| 項目 | 内容 |
|---|---|
| OS | Raspbian GNU/Linux 12 (bookworm)、32bit(armhf)、カーネル 6.12.115+rpt-rpi-v7(armv7l) |
| Python | 3.11.2(OS 標準と、`/home/ntc/kivy-venv` は同じ版) |
| 仮想環境の主なパッケージ | pygame 2.6.1(SDL 2.26.5)、pyserial 3.5、gpiozero 2.0.1.post3、colorzero 2.0、Cython 3.1.2、pip 26.2.1、setuptools 80.9.0、wheel 0.45.1。**Kivy は入っていない** |
| GUI のコード | `git describe` = `gui-v3.9.2-beta-29-g7ee9a70`(コミット 7ee9a70、GUI v4.1.0-beta、未変更) |
| 起動の既定 | `multi-user.target`(画面なしの構成。GUI は tty1 自動ログイン経由) |
| 画面 | フレームバッファ 1024×600、DRM は `card0-HDMI-A-1`(HDMI) |
| `config.txt` の場所 | `/boot/firmware/config.txt`(bookworm) |
| 旧設定 | `hdmi_cvt` / `hdmi_group` / `hdmi_mode` は**ない**。KMS(`dtoverlay=vc4-kms-v3d`)が有効 |
| UART | `enable_uart=1`([all] の中) |
| Wi-Fi の地域 | `cfg80211.ieee80211_regdom=JP`(`cmdline.txt`) |

メモ(DERIVED / HYPOTHESIS)
- 1024×600 になる仕組みは、KMS が画面側の情報から自動で選んでいると推定(HYPOTHESIS)。`hdmi_cvt` は、旧(legacy)のグラフィック用の設定で、KMS では使われない(DERIVED)。
- 仮想環境の名前 `kivy-venv` は、Kivy を試した名残と推定(HYPOTHESIS)。今は、Kivy は入っていない(CONFIRMED)。
- この記録は「今の動いている Pi」の状態。新しい Pi を作るときは、この版に合わせると、再現しやすい。

## `config.txt`(/boot/firmware/config.txt の全文)
```
# For more options and information see
# http://rptl.io/configtxt
# Some settings may impact device functionality. See link above for details

# Uncomment some or all of these to enable the optional hardware interfaces
#dtparam=i2c_arm=on
#dtparam=i2s=on
#dtparam=spi=on

# Enable audio (loads snd_bcm2835)
dtparam=audio=on

# Additional overlays and parameters are documented
# /boot/firmware/overlays/README

# Automatically load overlays for detected cameras
camera_auto_detect=1

# Automatically load overlays for detected DSI displays
display_auto_detect=1

# Automatically load initramfs files, if found
auto_initramfs=1

# Enable DRM VC4 V3D driver
dtoverlay=vc4-kms-v3d
max_framebuffers=2

# Don't have the firmware create an initial video= setting in cmdline.txt.
# Use the kernel's default instead.
disable_fw_kms_setup=1

# Disable compensation for displays with overscan
disable_overscan=1

# Run as fast as firmware / board allows
arm_boost=1

[cm4]
# Enable host mode on the 2711 built-in XHCI USB controller.
# This line should be removed if the legacy DWC2 controller is required
# (e.g. for USB device mode) or if USB support is not required.
otg_mode=1

[cm5]
dtoverlay=dwc2,dr_mode=host

[all]
enable_uart=1
```

## `cmdline.txt`
```
console=tty1 root=PARTUUID=24204cad-02 rootfstype=ext4 fsck.repair=yes rootwait cfg80211.ieee80211_regdom=JP
```

## 取得に使ったコマンド
```bash
{
echo "=== DATE ==="; date
echo "=== os-release ==="; cat /etc/os-release
echo "=== uname ==="; uname -a
echo "=== arch ==="; dpkg --print-architecture; getconf LONG_BIT
echo "=== config.txt ==="
if [ -f /boot/firmware/config.txt ]; then echo "(path: /boot/firmware/config.txt)"; cat /boot/firmware/config.txt; else echo "(path: /boot/config.txt)"; cat /boot/config.txt; fi
echo "=== cmdline.txt ==="
if [ -f /boot/firmware/cmdline.txt ]; then cat /boot/firmware/cmdline.txt; else cat /boot/cmdline.txt; fi
echo "=== python (system) ==="; python3 --version
echo "=== python (venv) ==="; /home/ntc/kivy-venv/bin/python3 --version
echo "=== pip list (venv) ==="; /home/ntc/kivy-venv/bin/python3 -m pip list 2>&1
echo "=== pygame / SDL ==="; /home/ntc/kivy-venv/bin/python3 -c "import pygame; print(pygame.version.ver, pygame.get_sdl_version())" 2>&1 | tail -1
echo "=== systemd default ==="; systemctl get-default
echo "=== git ==="; git -C /home/ntc/NTC-1A-Control describe --tags --always --dirty 2>&1
echo "=== display mode ==="; cat /sys/class/graphics/fb0/virtual_size 2>&1; ls /sys/class/drm/ 2>&1
} 2>&1 | tee ~/pi_env_report_$(date +%Y%m%d).txt
```

---

# 追記: 再現用の情報(2026-12-12 16:19 取得、量産の準備用)

## 元のイメージとパッケージ
| 項目 | 内容 | 区分 |
|---|---|---|
| 元のイメージ | `Raspberry Pi reference 2025-05-13`(pi-gen、stage2 = Lite 版) | CONFIRMED(stage2 = Lite は DERIVED) |
| Python の外部パッケージ(venv) | colorzero 2.0 / Cython 3.1.2 / gpiozero 2.0.1.post3 / pygame 2.6.1 / pyserial 3.5(全文: `Pi/requirements_freeze_20261212.txt`) | CONFIRMED |
| apt で手動で入れたもの | 321 件(全文: `Pi/apt_manual_20261212.txt`) | CONFIRMED |
| 日本語フォント | `fonts-ipafont-gothic`(apt) | CONFIRMED |
| ユーザー | `ntc`(uid 1000)。`dialout`(シリアル)、`gpio`、`video`、`input` などに所属 | CONFIRMED |
| ホスト名 | `raspberrypi` | CONFIRMED |

## 気づいた点
- 手動 apt に `python3-kivy`、`python3-pygame`、`python3-serial` が入っている。GUI は venv の Python で動き(起動の流れ、CONFIRMED)、venv は OS 側のパッケージを見ない設定(`include-system-site-packages = false`、CONFIRMED)なので、OS 側のこれらは GUI からは使われない(DERIVED)。`kivy-venv` の名前の由来と合わせて、試作の名残と推定(HYPOTHESIS)。
- `build-essential`、`libsdl2-dev` 系、`gdb` なども入っている。開発用の道具が残っている(CONFIRMED)。製品版で外すかは未決定。
- 動作中の自動起動: `cups`、`cups-browsed`、`bluetooth`、`hciuart`、`ModemManager`、`avahi-daemon`、`triggerhappy`、`vncserver-x11-serviced`、`tailscaled`、`sshswitch` など(CONFIRMED)。GUI 専用の systemd は無い。
- 製品に不要かもしれないサービスがある(HYPOTHESIS)。止めてよいかは、GUI・UART・起動の試験をしてから決める(未実施、未決定)。
- 自動時刻: RTC が無いので `fake-hwclock` が有効(CONFIRMED)。

## 量産の注意(提案、未決定)
- 作り方は、動作確認済みの SD カードを丸ごと複製(イメージ化)する方が確実(提案)。上の一覧は、複製したものが同じかを確かめる材料に使う。
- 複製の前に、機器ごとに違うべき情報や、入れてはいけない情報を消す必要がある(DERIVED)。
  - Tailscale の機器の識別情報(複製すると、同じ機器として重なる)
  - Wi-Fi の接続情報(NetworkManager)
  - SSH のホスト鍵、シェルの履歴、`~/ntc_logs`、`~/ntc_gui.log`、`~/pi_env_report_*.txt`
  - 旧ページの初期パスワードの扱い
- 具体的な手順は、まだ決めていない(UNRESOLVED)。

## 未確認・解決済み
- U-P1(解決、2026-12-12 16:21): `kivy-venv` は `include-system-site-packages = false`(CONFIRMED)。OS 側の `python3-pygame` などは、GUI からは見えない。venv は `/usr/bin/python3 -m venv` で作成(Python 3.11.2)。
- U-P2: 日本語フォントの検出コマンドは、私の書き間違い(`head 5` → 正しくは `head -5`)で出力なし。フォント自体は apt の一覧に有る。
