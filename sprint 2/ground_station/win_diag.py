#!/usr/bin/env python3
r"""
Windows telemetry diagnostic for the hopper ground station.

Answers one question: are framed packets reaching this laptop over USB at all?

The ground board sends a status packet (type 0x7E) twice a second NO MATTER WHAT --
it does not need the hopper to be powered, and it does not need the radio to work.
So:
  * 0x7E packets arriving  -> USB, DTR and framing are all fine on Windows.
                              Your problem is the radio or the hopper, not Windows.
  * nothing arriving       -> the USB path is the problem (or wrong COM port).
  * plain ASCII text       -> you are on the HOPPER's port, not the ground board's.

Run:  .venv\Scripts\python.exe win_diag.py            (auto-pick)
      .venv\Scripts\python.exe win_diag.py --port COM5
"""

import argparse
import collections
import struct
import sys
import time

import serial
from serial.tools import list_ports

from protocol import MSG_GAINS, MSG_TELEMETRY, TELEMETRY_FMT, Deframer, board_mac

MSG_GROUND_DIAG = 0x7E
DIAG_FMT = struct.Struct("<B" "3I" "5I" "2i" "B" "2I" "i" "I")
DIAG_FIELDS = ["type", "uptime_ms", "loops", "max_loop_us", "rx_bytes", "rx_packets",
               "rx_bad", "tx_dropped", "tx_queued", "serial_available", "serial_room",
               "serial_connected", "radio_ok", "radio_fail", "radio_last_err",
               "rx_queue_waiting"]


def show_ports():
    ground, hopper = board_mac("GROUND_MAC"), board_mac("HOPPER_MAC")
    print(f"firmware GROUND_MAC = {ground}   HOPPER_MAC = {hopper}")
    if ground is None:
        print("  !! could not read firmware-arduino/ground/src/protocol.h -- "
              "auto port-pick in the dashboard CANNOT work from this folder")
    print("\nAll serial ports Windows can see:")
    rows = list(list_ports.comports())
    if not rows:
        print("  (none at all -- driver or cable problem)")
    for p in sorted(rows, key=lambda p: p.device):
        sn = (p.serial_number or "").upper()
        tag = ""
        if ground and sn.startswith(ground):
            tag = "  <= GROUND BOARD (use this one)"
        elif hopper and sn.startswith(hopper):
            tag = "  <= hopper (NOT this one)"
        print(f"  {p.device:8s} vid={p.vid and hex(p.vid)} pid={p.pid and hex(p.pid)} "
              f"serial={p.serial_number!r}{tag}")
        print(f"           desc={p.description!r}")
    return rows


def pick(rows):
    ground = board_mac("GROUND_MAC")
    for p in sorted(rows, key=lambda p: p.device):
        if ground and (p.serial_number or "").upper().startswith(ground):
            return p.device
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port")
    ap.add_argument("--seconds", type=float, default=10.0)
    args = ap.parse_args()

    rows = show_ports()
    port = args.port or pick(rows)
    if not port:
        print("\nNo port matched GROUND_MAC. Re-run with --port COMx to force one.")
        return 1

    print(f"\nOpening {port} for {args.seconds:.0f}s ... "
          "(close the Arduino Serial Monitor and any dashboard first)\n")
    s = serial.Serial()
    s.port, s.baudrate = port, 115200
    s.timeout, s.write_timeout = 0.05, 0.1
    s.dtr, s.rts = True, False
    try:
        s.open()
    except Exception as e:
        print(f"could not open {port}: {e}")
        print("  -> busy (Serial Monitor / dashboard still open) or wrong port")
        return 1

    print(f"opened. dtr={s.dtr} rts={s.rts} cts={s.cts} dsr={s.dsr}\n")

    dfr = Deframer()
    kinds = collections.Counter()
    raw_total = 0
    ascii_sample = b""
    last_diag = None
    t_end = time.monotonic() + args.seconds

    while time.monotonic() < t_end:
        data = s.read(max(1, s.in_waiting))
        if data:
            raw_total += len(data)
            if len(ascii_sample) < 200:
                ascii_sample += data
        for p in dfr.feed(data):
            kinds[p[0]] += 1
            if p[0] == MSG_GROUND_DIAG and len(p) == DIAG_FMT.size:
                last_diag = dict(zip(DIAG_FIELDS, DIAG_FMT.unpack(p)))
    s.close()

    print(f"raw bytes read      : {raw_total}")
    print(f"framed packets      : {sum(kinds.values())}")
    for k, n in sorted(kinds.items()):
        name = {MSG_TELEMETRY: "TELEMETRY", MSG_GAINS: "GAINS",
                MSG_GROUND_DIAG: "GROUND DIAG"}.get(k, "unknown")
        print(f"   type 0x{k:02X} {name:12s} x{n}")

    print()
    if raw_total == 0:
        print("VERDICT: nothing at all arrived over USB.")
        print("  The ground board is not sending, or DTR is not reaching it.")
        print("  Check: is this really the ground board's port? Is its power LED on?")
    elif not kinds:
        print("VERDICT: bytes arrived but NO valid frames. Wrong port or wrong firmware.")
        print(f"  first bytes: {ascii_sample[:120]!r}")
        if sum(32 <= b < 127 or b in b'\r\n' for b in ascii_sample) > len(ascii_sample) * 0.8:
            print("  That is plain TEXT -> you are on the HOPPER's port. "
                  "Use the ground board's port instead.")
    elif MSG_GROUND_DIAG in kinds and MSG_TELEMETRY not in kinds:
        print("VERDICT: USB IS FINE ON WINDOWS. Ground board is talking to this laptop,")
        print("  but it is NOT hearing the hopper. This is a radio/hopper problem,")
        print("  not a Windows problem.")
    elif MSG_TELEMETRY in kinds:
        print("VERDICT: TELEMETRY IS ARRIVING. The link works; the problem is in the")
        print("  dashboard UI layer, not the serial link.")

    if last_diag:
        print("\nGround board status (its own report):")
        for k in DIAG_FIELDS[1:]:
            print(f"   {k:18s} {last_diag[k]}")
        print()
        if last_diag["radio_fail"] and not last_diag["radio_ok"]:
            print("   !! every radio send FAILED (radio_last_err) -- "
                  "ESP-NOW peer/channel problem")
        if not last_diag["serial_connected"]:
            print("   !! the board thinks NOTHING has the port open (DTR not seen) "
                  "-- it is dropping all telemetry")
        if last_diag["tx_dropped"]:
            print(f"   !! {last_diag['tx_dropped']} frames dropped: laptop not reading fast enough")
    return 0


if __name__ == "__main__":
    sys.exit(main())
