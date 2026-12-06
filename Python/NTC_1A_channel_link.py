# NTC_1A_channel_link.py - v0.1 BETA (NOT PRODUCTION)
# One serial link per channel (stage 2 of the 2ch GUI).
#
# Why a separate file: NTC_1A_serial_comm_v3_6_beta.py keeps ONE port, ONE RX thread and ONE telemetry
# snapshot as module globals. It is the CH1 path that was confirmed on the real device, so it is left
# untouched. A ChannelLink is the same thing as an object, so a second one can run beside it (CH2).
#
# What is copied from the v3.6 module (parsing rules are NOT redefined here; the constants and helpers
# are imported from it, so the two paths cannot drift apart):
#   - Direction-B frame: 6 bytes, footer 0x7F, length groups base-100, tens_actual = b4*10 + b3 (0..1023)
#   - ESP32 Boot Magic DE AD BE EF 01 7F
#   - legacy checksum7 frames (12 / 8 bytes)
#   - RX status WAIT / OK / LOST, LOST after TELEMETRY_LOST_TIMEOUT_SEC without a valid frame
#
# TX convention for CH2 (HYPOTHESIS, not yet confirmed on the real second ESP32):
#   The ESP32 firmware forwards only the CH1 fields of a Pi->ESP32 frame to the TC106 side; the CH2
#   fields are parsed and ignored (second data is 0). So a ChannelLink with value_slot=1 puts ITS OWN
#   values into the CH1 fields of the frame and sends zeros in the CH2 fields. The ESP32 on the CH2 USB
#   line therefore sees an ordinary "CH1" command. Confirm with the Nano emulator / logic analyser.
#
# The log hook is called as fn(kind, data: bytes, info: dict) like the v3.6 hook, and info always
# contains ch=<channel number>. Exceptions raised by the hook are swallowed.

import threading
import time

import serial

import NTC_1A_serial_comm_v3_6_beta as base
import NTC_1A_utils

REVISION = "v0.1-beta"


class ChannelLink:
    def __init__(self, ch, baud=None, value_slot=1):
        self.ch = int(ch)
        self.baud = baud or base.BAUD
        self.value_slot = value_slot          # 1: put own values into the CH1 fields of the frame
        self.port = None
        self.ser = None
        self.last_error = None
        self._running = False
        self._thread = None
        self._buffer = bytearray()
        self._hook = None
        self._telemetry = {"wind_length": None, "actual_tension": None, "last_rx_time": None}

    # ---------------- logging hook ----------------
    def set_log_hook(self, fn):
        self._hook = fn

    def _emit(self, kind, data=b"", **info):
        hook = self._hook
        if hook is None:
            return
        info["ch"] = self.ch
        try:
            hook(kind, bytes(data), info)
        except Exception:
            pass  # logging must never disturb communication

    def _out(self, text):
        NTC_1A_utils.out(f"[CH{self.ch}] {text}")

    # ---------------- state ----------------
    def is_open(self):
        s = self.ser
        try:
            return bool(s is not None and s.is_open)
        except Exception:
            return False

    def get_telemetry(self):
        snap = dict(self._telemetry)
        last = snap.get("last_rx_time")
        if last is None:
            snap["rx_status"] = "WAIT"
        elif (time.monotonic() - last) <= base.TELEMETRY_LOST_TIMEOUT_SEC:
            snap["rx_status"] = "OK"
        else:
            snap["rx_status"] = "LOST"
        return snap

    # ---------------- open / close ----------------
    def start(self, port):
        """Open `port` and start the RX thread. Returns True on success; never raises."""
        self.stop()
        self.port = port
        try:
            self.ser = serial.serial_for_url(port, baudrate=self.baud, timeout=0.1, write_timeout=1)
            self.ser.reset_input_buffer()
            self.ser.reset_output_buffer()
        except Exception as e:
            self.ser = None
            self.last_error = str(e)
            self._out(f"[ERROR] Port open failed: {e}")
            return False
        self.last_error = None
        self._buffer = bytearray()
        self._telemetry = {"wind_length": None, "actual_tension": None, "last_rx_time": None}
        self._running = True
        self._thread = threading.Thread(target=self._rx_loop, name=f"rx-ch{self.ch}", daemon=True)
        self._thread.start()
        self._out(f"[INFO] Port open: {port}")
        self._emit("port_open", port=port)
        return True

    def stop(self):
        self._running = False
        t = self._thread
        try:
            if t is not None and t.is_alive() and t is not threading.current_thread():
                t.join(timeout=0.3)
        except Exception:
            pass
        s = self.ser
        try:
            if s is not None and s.is_open:
                s.close()
                self._out("[INFO] Serial port closed.")
                self._emit("port_close")
        except Exception as e:
            self._out(f"[ERR] Close failed: {e}")
        finally:
            self.ser = None
            self._thread = None

    # ---------------- receive ----------------
    def feed(self, chunk):
        """Parse received bytes (also used directly by the tests, without a serial port)."""
        buf = self._buffer
        buf += chunk
        self._emit("rx_raw", chunk)
        T = base.TELEMETRY_LEN
        while len(buf) >= T:
            first6 = bytes(buf[:T])
            if first6 == base.BOOT_MAGIC:
                self._out(f"[BOOT MAGIC] {' '.join(f'{x:02X}' for x in first6)}")
                self._emit("rx_boot", first6)
                del buf[:T]
                continue
            if base._is_direction_b_telemetry(first6):
                b0, b1, b2, b3, b4, _ = first6
                self._telemetry = {
                    "wind_length": b2 * 10000 + b1 * 100 + b0,
                    "actual_tension": b4 * 10 + b3,
                    "last_rx_time": time.monotonic(),
                }
                snap = self._telemetry
                self._emit("rx_frame", first6, wind_length=snap["wind_length"],
                           actual_tension=snap["actual_tension"])
                self._out(f"[RX TELEMETRY] {' '.join(f'{x:02X}' for x in first6)}")
                del buf[:T]
                continue
            matched = False
            for length in (12, 8):
                if len(buf) >= length:
                    pkt = bytes(buf[:length])
                    if pkt[-1] == base.checksum7(pkt[:-1]):
                        self._out(f"[RX OK] {' '.join(f'{x:02X}' for x in pkt)}")
                        self._emit("rx_legacy", pkt)
                        del buf[:length]
                        matched = True
                        break
            if matched:
                continue
            if len(buf) < 12:
                break
            self._emit("rx_drop", bytes((buf[0],)))
            buf.pop(0)

    def _rx_loop(self):
        while self._running:
            try:
                s = self.ser
                if not s or not s.in_waiting:
                    time.sleep(0.02)
                    continue
                self.feed(s.read(s.in_waiting))
            except Exception as e:
                if self._running:
                    self._out(f"[RX ERR] {e}")
                    self._emit("rx_err", b"", error=str(e))
                time.sleep(0.1)

    # ---------------- transmit ----------------
    def _write(self, data, label="TX"):
        s = self.ser
        if not s or not s.is_open:
            self._out(f"[{label} ERROR] Serial port is not open")
            return False
        try:
            raw = bytes(data)
            s.write(raw)
            s.flush()
            self._out(f"[{label}] {' '.join(f'{x:02X}' for x in raw)}")
            self._emit("tx", raw, label=label)
            return True
        except Exception as e:
            self._out(f"[{label} ERROR] {e}")
            self._emit("tx_err", b"", label=label, error=str(e))
            return False

    def _send_packet(self, payload):
        pkt = base.build_packet(payload)
        tx = [base.reverse_bits(b) for b in pkt] if base.USE_LSB else pkt
        return self._write(tx, "TX")

    def send_tension(self, tension):
        """SEND: set tension (0..255). Own value goes into the CH1 slot (see the header note)."""
        t = base._check_u8("TENSION", tension)
        if t is None:
            return False
        return self._send_packet([0x02, t, 0x00, 0x00, 0x00])

    def send_reset(self, length, tension):
        """RESET: PRESET length (0..16777215) and tension (0..255). Own values go into the CH1 slots."""
        ln = base._check_u24("LENGTH", length)
        t = base._check_u8("TENSION", tension)
        if None in (ln, t):
            return False
        payload = [0x01, (ln >> 16) & 0xFF, (ln >> 8) & 0xFF, ln & 0xFF, t,
                   0x00, 0x00, 0x00, 0x00, 0x00, 0x00]
        return self._send_packet(payload)

    def send_sensadj(self):
        return self._send_packet([0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00])
