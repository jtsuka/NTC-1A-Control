# Pi-side deployment files

`start_ntc_gui.sh` — kiosk launcher of the Pi GUI. Copy of the file used on the bench Pi
(`/home/ntc/start_ntc_gui.sh`, 394 bytes, supplied by the operator 2026-11-28). Contents: it changes
to `/home/ntc/NTC-1A-Control/Python`, sets `SDL_VIDEODRIVER=kmsdrm`, waits 5 s, and runs
`ntc_pygame_ui.py` with `/home/ntc/kivy-venv/bin/python3`, appending stdout/stderr to
`/home/ntc/ntc_gui.log`.

- The **Git copy is a record**; the file on the Pi is what runs. After changing one, update the other.
- **Boot chain (CONFIRMED from the bench Pi, 2026-11-28):**
  1. `/etc/systemd/system/getty@tty1.service.d/override.conf` auto-logs `ntc` in on tty1
     (copy: `getty-tty1-override.conf`).
  2. `~/.bash_profile` runs `/home/ntc/start_ntc_gui.sh` only when not over SSH and the terminal is
     `/dev/tty1` (copy: `bash_profile.snippet`; the real file has only this block). So an ssh login
     never starts a second GUI.
  3. The script `exec`s the GUI (see above). No autostart entry, no systemd unit for the GUI.
  Consequence (DERIVED): the GUI runs in the tty1 login session; stopping that session (logout, reboot)
  stops the GUI, and `exit` of the GUI ends the session, after which getty logs in again and restarts it.
- Contains no secrets (no SSID, password or key). Keep it that way.
- To restore on a new Pi: copy it to `/home/ntc/start_ntc_gui.sh` and `chmod +x`.

## GUI v4.0 additions (2026-12-02)

- `install_jp_font.sh`: installs a Japanese font (`fonts-ipafont-gothic`) once. The GUI finds it by itself; without
  it the labels are English. Offline: put a font file in `Python/fonts/`. On the real Pi (2026-12-02) the first version of the
  script skipped the install because Droid Sans Fallback was present, which the GUI does not use; the script now checks the same
  font paths as the GUI. IPA Gothic was installed by hand with `sudo apt install -y fonts-ipafont-gothic`.
- The GUI has no EXIT button any more. MENU has SHUTDOWN (log closed first, then `systemctl poweroff`) and REBOOT.
  Because the GUI no longer exits by itself, getty will not restart it after a shutdown request; ESC on a keyboard
  still ends the GUI (and getty then restarts it). Both worked on the real Pi on 2026-12-02.
- `--maint` starts in maintenance mode (add it to `start_ntc_gui.sh` only on a bench Pi); the default is user mode.
- The Pi has no RTC. The wall clock is stale after boot and jumps when NTP syncs; the evidence log notes this as
  `CLOCK_STEP` (rxlog v3.6.1) and START carries `time_sync=`. Use `mono_s` for time differences.

