#!/bin/sh
# マニュアル用の画面画像を、Pi の上でまとめて作る(2026-12-03)。
#   画面: 実機と同じ GUI コードを、画面なし(SDL dummy)で動かして、PNG に保存する。Pi の本物の GUI・シリアル・ログには触らない。
#   ターミナル: 下のコマンドを実際に実行し、その出力を PNG にする(IP アドレスは x.x.x.x に伏せる)。
# 使い方(Pi で。GUI が動いたままでよい):
#   cd ~/NTC-1A-Control && sh Python/tools/capture_manual_screens.sh
# 出力: ~/manual_shots/*.png
set -e
REPO="$(cd "$(dirname "$0")/../.." && pwd)"
OUT="${1:-$HOME/manual_shots}"
PY="${NTC_PY:-$HOME/kivy-venv/bin/python}"
[ -x "$PY" ] || PY=python3
mkdir -p "$OUT"
"$PY" "$REPO/Python/tests/gui_v4_headless_harness.py" "$REPO/Python/ntc_pygame_ui.py" manual_shots "$OUT/screens"
"$PY" "$REPO/Python/tools/render_terminal_shots.py" "$OUT/terminal" "$REPO"
echo "できました: $OUT"
ls "$OUT/screens"/*.png "$OUT/terminal"/*.png
