#!/bin/bash
# NTC-1A GUI v4.0: install a Japanese font on the Pi (run once; needs network and sudo).
# The GUI looks for a Japanese font by itself (NTC_JP_FONT env > Python/fonts/ > OS fonts).
# Without one it falls back to English labels, so skipping this step never breaks the GUI.
#
# Offline alternative: copy a .ttf/.otf/.ttc font file into Python/fonts/ next to ntc_pygame_ui.py.
set -e

# Skip only if the GUI can actually use an installed font. (v4.0.1: the old check used `fc-list :lang=ja`,
# which also matches Droid Sans Fallback; that font is not in the GUI's candidate list, so the GUI stayed English.)
HERE="$(cd "$(dirname "$0")" && pwd)"
for f in /usr/share/fonts/opentype/ipafont-gothic/ipag.ttf \
         /usr/share/fonts/truetype/fonts-japanese-gothic.ttf \
         /usr/share/fonts/truetype/takao-gothic/TakaoGothic.ttf \
         /usr/share/fonts/truetype/vlgothic/VL-Gothic-Regular.ttf \
         /usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc \
         /usr/share/fonts/truetype/noto/NotoSansCJK-Regular.ttc; do
    if [ -f "$f" ]; then
        echo "A Japanese font the GUI can use is already installed: $f"
        exit 0
    fi
done
if ls "$HERE"/../Python/fonts/*.tt[fc] "$HERE"/../Python/fonts/*.otf >/dev/null 2>&1; then
    echo "A font file is already in Python/fonts/."
    exit 0
fi

sudo apt-get update
sudo apt-get install -y fonts-ipafont-gothic

echo "Installed. Japanese fonts now visible to the system:"
fc-list :lang=ja | head -3
echo "Restart the GUI (reboot the Pi, or log out of tty1) to use it."
