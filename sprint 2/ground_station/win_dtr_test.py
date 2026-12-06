#!/usr/bin/env python3
r"""
Find out which DTR strategy makes the Nano ESP32 talk on Windows.

The ground board only writes to USB while it believes the laptop has the port open
(`if (!Serial) return false;` in usb/usb_link.cpp). On an ESP32-S3 TinyUSB CDC port,
that belief tracks the DTR line.

pyserial asserts DTR differently per platform:
  macOS/Linux  open() -> ioctl(TIOCMBIS, TIOCM_DTR)  = a real line transition
  Windows      open() -> SetCommState(fDtrControl=ENABLE) only; EscapeCommFunction(SETDTR)
               is NOT called. If the driver treats DTR as already-set, no
               SET_CONTROL_LINE_STATE transition reaches the board, and it stays mute.

This tries four strategies and reports which produce bytes.

Run:  .venv\Scripts\python.exe win_dtr_test.py
      .venv\Scripts\python.exe win_dtr_test.py --port COM12

Safe: every command sent is the default disarmed one (SAFE, valve shut, go=False).
"""

import argparse
import collections
import struct
import sys
import time

import serial
from serial.tools import list_ports

from protocol import (MSG_GAINS, MSG_TELEMETRY, Command, Deframer, board_mac, encode_cmd,
                      frame)

MSG_GROUND_DIAG = 0x7E
LISTEN_S = 4.0


def find_port():
    ground = board_mac("GROUND_MAC")
    for p in sorted(list_ports.comports(), key=lambda p: p.device):
        if ground and (p.serial_number or "").upper().startswith(ground):
            return p.device
    return None


def listen(s, seconds, poke=False):
    """Read for `seconds`. Returns (raw_bytes, Counter of packet types)."""
    dfr = Deframer()
    kinds = collections.Counter()
    raw = 0
    seq = 0
    t_end = time.monotonic() + seconds
    next_cmd = time.monotonic()
    while time.monotonic() < t_end:
        if poke and time.monotonic() >= next_cmd:
            # A disarmed command. Harmless, and it gives the board USB traffic to react to.
            try:
                s.write(frame(encode_cmd(Command(), seq, 0)))
                seq += 1
            except serial.SerialTimeoutException:
                pass
            next_cmd += 0.02
        data = s.read(max(1, s.in_waiting))
        raw += len(data)
        for p in dfr.feed(data):
            kinds[p[0]] += 1
    return raw, kinds


def describe(kinds):
    if not kinds:
        return "no frames"
    bits = []
    for k, n in sorted(kinds.items()):
        name = {MSG_TELEMETRY: "TELEMETRY", MSG_GAINS: "GAINS",
                MSG_GROUND_DIAG: "DIAG"}.get(k, f"0x{k:02X}")
        bits.append(f"{name}x{n}")
    return ", ".join(bits)


def attempt(port, label, setup, poke=False):
    print(f"\n--- {label} ---")
    s = serial.Serial()
    s.port, s.baudrate = port, 115200
    s.timeout, s.write_timeout = 0.05, 0.1
    try:
        setup(s)
    except Exception as e:
        print(f"  setup failed: {e}")
        return False
    try:
        raw, kinds = listen(s, LISTEN_S, poke=poke)
    except Exception as e:
        print(f"  read failed: {e}")
        try:
            s.close()
        except Exception:
            pass
        return False
    try:
        s.close()
    except Exception:
        pass
    ok = raw > 0
    print(f"  raw bytes: {raw:6d}   frames: {describe(kinds)}   "
          f"{'<<< BYTES ARRIVED' if ok else 'silent'}")
    return ok


def s_current(s):
    """What the dashboard does today: DTR set before open()."""
    s.dtr, s.rts = True, False
    s.open()


def s_toggle(s):
    """Set DTR before open, then force a real low->high transition after open."""
    s.dtr, s.rts = True, False
    s.open()
    s.dtr = False
    time.sleep(0.15)
    s.dtr = True      # EscapeCommFunction(SETDTR): a genuine line transition
    time.sleep(0.30)


def s_after(s):
    """Open with DTR low, raise it only once the port is open."""
    s.dtr, s.rts = False, False
    s.open()
    time.sleep(0.15)
    s.dtr = True
    time.sleep(0.30)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port")
    args = ap.parse_args()

    port = args.port or find_port()
    if not port:
        print("No port matched GROUND_MAC. Pass --port COMxx.")
        return 1
    print(f"Testing {port}. Close the dashboard and Arduino Serial Monitor first.")
    print(f"Each strategy listens {LISTEN_S:.0f}s. The board should emit a DIAG packet "
          "twice a second.")

    results = {}
    results["1. DTR before open (what the dashboard does now)"] = attempt(
        port, "1. DTR before open  (current behaviour)", s_current)
    results["2. DTR toggled low->high after open"] = attempt(
        port, "2. DTR toggled low->high after open", s_toggle)
    results["3. DTR raised only after open"] = attempt(
        port, "3. DTR raised only after open", s_after)
    results["4. DTR toggled + commands sent"] = attempt(
        port, "4. DTR toggled after open + 50Hz disarmed commands", s_toggle, poke=True)

    print("\n" + "=" * 62)
    for k, v in results.items():
        print(f"  {'BYTES' if v else ' mute'}   {k}")
    print("=" * 62)

    winners = [k for k, v in results.items() if v]
    if not winners:
        print("\nNothing worked on any strategy.")
        print("The board is enumerating but never writes to USB. That is no longer")
        print("a DTR question -- suspect the flashed firmware predates the DIAG packet")
        print("(commit 6d41747), or the sketch on the board is not ground.ino.")
        print("Reflash firmware-arduino/ground and re-run.")
    elif results["1. DTR before open (what the dashboard does now)"]:
        print("\nStrategy 1 worked, so DTR is NOT your problem -- the board does talk")
        print("to this laptop. Re-run win_diag.py and look at the DIAG counters.")
    else:
        print("\nCONFIRMED: this is the Windows DTR asymmetry.")
        print("The board talks only once DTR genuinely transitions after open().")
        print("Fix link.py to toggle DTR after open() -- see the patch I can apply.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
