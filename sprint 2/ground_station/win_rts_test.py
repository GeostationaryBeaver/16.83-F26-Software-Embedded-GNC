#!/usr/bin/env python3
"""Test whether the ground board needs RTS high as well as DTR.

In the installed ESP32 core (2.0.18-arduino.5, cores/esp32/USBCDC.cpp line 237):

    if (dtr && rts && !connected) { connected = true; ... }

USBCDC::operator bool() returns that `connected` flag, and the ground firmware gates
every USB write on it (`if (!Serial) return false;` in usb/usb_link.cpp). So with RTS
low the board believes nothing has the port open and drops all telemetry -- and
link.py sets rts=False today.

Run:  .venv\\Scripts\\python.exe win_rts_test.py
"""

import argparse
import collections
import sys
import time

import serial
from serial.tools import list_ports

from protocol import MSG_GAINS, MSG_TELEMETRY, Deframer, board_mac

MSG_GROUND_DIAG = 0x7E
LISTEN_S = 4.0


def find_port():
    g = board_mac("GROUND_MAC")
    for p in sorted(list_ports.comports(), key=lambda q: q.device):
        if g and (p.serial_number or "").upper().startswith(g):
            return p.device
    return None


def describe(kinds):
    if not kinds:
        return "no frames"
    names = {MSG_TELEMETRY: "TELEMETRY", MSG_GAINS: "GAINS", MSG_GROUND_DIAG: "DIAG"}
    return ", ".join("%sx%d" % (names.get(k, hex(k)), n) for k, n in sorted(kinds.items()))


def attempt(port, label, dtr, rts, after=False):
    print("\n--- %s ---" % label)
    s = serial.Serial()
    s.port, s.baudrate = port, 115200
    s.timeout, s.write_timeout = 0.05, 0.1
    s.dtr, s.rts = (False, False) if after else (dtr, rts)
    try:
        s.open()
    except Exception as e:
        print("  could not open: %s" % e)
        return False
    if after:
        time.sleep(0.1)
        s.dtr, s.rts = dtr, rts
        time.sleep(0.3)

    dfr, kinds, raw = Deframer(), collections.Counter(), 0
    end = time.monotonic() + LISTEN_S
    try:
        while time.monotonic() < end:
            data = s.read(max(1, s.in_waiting))
            raw += len(data)
            for p in dfr.feed(data):
                kinds[p[0]] += 1
    except Exception as e:
        print("  read failed: %s" % e)
    finally:
        try:
            s.close()
        except Exception:
            pass

    print("  dtr=%s rts=%s  raw bytes: %6d  frames: %s  %s"
          % (dtr, rts, raw, describe(kinds), "<<< BYTES ARRIVED" if raw else ""))
    return raw > 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port")
    args = ap.parse_args()
    port = args.port or find_port()
    if not port:
        print("No port matched GROUND_MAC. Pass --port COMxx.")
        return 1

    print("Testing %s. The board should emit a DIAG packet twice a second." % port)
    print("If the board ends up in its bootloader, unplug and replug it: the firmware")
    print("is intact and a power cycle brings it back.")

    r = {}
    r["dtr=1 rts=0  (link.py today)"] = attempt(port, "1. DTR only (current link.py)", True, False)
    r["dtr=1 rts=1  before open"] = attempt(port, "2. DTR + RTS before open", True, True)
    r["dtr=1 rts=1  after open"] = attempt(port, "3. DTR + RTS after open", True, True, after=True)

    print("\n" + "=" * 60)
    for k, v in r.items():
        print("  %s   %s" % ("BYTES" if v else " mute", k))
    print("=" * 60)

    if r["dtr=1 rts=1  before open"] or r["dtr=1 rts=1  after open"]:
        print("\nCONFIRMED: the board needs DTR *and* RTS high (USBCDC.cpp:237).")
        print("Fix: set rts=True in link.py line 80.")
    elif r["dtr=1 rts=0  (link.py today)"]:
        print("\nRTS is not it -- DTR alone worked this time.")
    else:
        print("\nStill nothing. Next suspect: USB Mode on the board")
        print("(Normal/TinyUSB vs Debug/Hardware CDC).")
    return 0


if __name__ == "__main__":
    sys.exit(main())
