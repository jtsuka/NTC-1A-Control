#!/bin/bash
# NTC-1A GUI v4.0: install a Japanese font on the Pi (run once; needs network and sudo).
# The GUI looks for a Japanese font by itself (NTC_JP_FONT env > Python/fonts/ > OS fonts).
# Without one it falls back to English labels, so skipping this step never breaks the GUI.
#
# Offline alternative: copy a .ttf/.otf/.ttc font file into Python/fonts/ next to ntc_pygame_ui.py.
set -e

if fc-list :lang=ja 2>/dev/null | grep -q .; then
    echo "A Japanese font is already installed:"
    fc-list :lang=ja | head -3
    exit 0
fi

sudo apt-get update
sudo apt-get install -y fonts-ipafont-gothic

echo "Installed. Japanese fonts now visible to the system:"
fc-list :lang=ja | head -3
echo "Restart the GUI (reboot the Pi, or log out of tty1) to use it."
