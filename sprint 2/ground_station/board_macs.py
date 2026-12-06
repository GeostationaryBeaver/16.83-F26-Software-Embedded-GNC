#!/usr/bin/env python3
"""
Identify the Arduino Nano ESP32 boards that are plugged in, and set HOPPER_MAC /
GROUND_MAC in the firmware from what they report.

A Nano ESP32 reports its MAC address as its USB serial number, so a board that is
merely plugged in already tells you its MAC - no sketch, no upload, no esptool.

    python board_macs.py                   # list what is connected, and what the firmware says
    python board_macs.py --set-hopper      # the one connected board becomes HOPPER_MAC
    python board_macs.py --set-ground      # ... becomes GROUND_MAC
    python board_macs.py --set-hopper E8F60AD51434   # set it from a MAC you already know

Writing updates BOTH copies of protocol.h (hopper and ground), which must stay
identical, and backs each up to protocol.h.bak first. After writing, reflash BOTH
boards: each one only talks to the MAC compiled into it.
"""
import argparse
import re
import sys
from pathlib import Path

from serial.tools import list_ports

SCRIPT_DIR = Path(__file__).resolve().parent
PROTOCOL_HEADERS = [
    SCRIPT_DIR.parent / "firmware-arduino" / "hopper" / "src" / "protocol.h",
    SCRIPT_DIR.parent / "firmware-arduino" / "ground" / "src" / "protocol.h",
]
# Nano ESP32: 2341 = Arduino (bootloader//DFU composite), 303A = Espressif (sketch's own USB)
USB_VIDS = {0x2341, 0x303A}


def connected() -> list[tuple[str, str]]:
    """(mac, port description) for every plugged-in board that reports a MAC-shaped serial."""
    out = []
    for p in sorted(list_ports.comports(), key=lambda p: p.device):
        sn = (p.serial_number or "").upper()
        if p.vid in USB_VIDS and re.fullmatch(r"[0-9A-F]{12}", sn):
            out.append((sn, f"{p.device}  ({p.description})"))
    # The same board can show up on more than one port node; keep one row per MAC
    seen, uniq = set(), []
    for mac, desc in out:
        if mac not in seen:
            seen.add(mac)
            uniq.append((mac, desc))
    return uniq


def pretty(mac: str) -> str:
    return ":".join(mac[i:i + 2] for i in range(0, 12, 2))


def as_c_literal(mac: str) -> str:
    return "{" + ", ".join(f"0x{mac[i:i + 2]}" for i in range(0, 12, 2)) + "}"


def read_firmware_mac(name: str, path: Path) -> str | None:
    text = path.read_bytes().decode("utf-8")
    m = re.search(rf"#define\s+{name}\s*\{{([^}}]*)\}}", text)
    if not m:
        return None
    octets = [int(x, 16) for x in m.group(1).split(",")]
    return "".join(f"{o:02X}" for o in octets)


def set_firmware_mac(name: str, mac: str) -> None:
    for path in PROTOCOL_HEADERS:
        # Bytes in, bytes out: these files are CRLF, and read_text/write_text would
        # convert every line ending and show the whole file as changed in git.
        raw = path.read_bytes()
        new, n = re.subn(rf"(#define\s+{name}\s*)\{{[^}}]*\}}",
                         lambda m: m.group(1) + as_c_literal(mac), raw.decode("utf-8"))
        if n != 1:
            sys.exit(f"error: found {n} definitions of {name} in {path}, expected exactly 1")
        path.with_suffix(".h.bak").write_bytes(raw)
        path.write_bytes(new.encode("utf-8"))
        print(f"  {name} = {as_c_literal(mac)}   in {path.relative_to(SCRIPT_DIR.parent)}")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--set-hopper", nargs="?", const=True, metavar="MAC",
                    help="set HOPPER_MAC (no value = the one connected board)")
    ap.add_argument("--set-ground", nargs="?", const=True, metavar="MAC",
                    help="set GROUND_MAC (no value = the one connected board)")
    args = ap.parse_args()

    boards = connected()
    current = {n: read_firmware_mac(n, PROTOCOL_HEADERS[0]) for n in ("HOPPER_MAC", "GROUND_MAC")}

    print("Firmware says:")
    for name, mac in current.items():
        print(f"  {name:12} {pretty(mac) if mac else '(not filled in)'}")

    print("\nPlugged in now:" if boards else "\nPlugged in now: nothing (check the USB cable)")
    for mac, desc in boards:
        role = next((n.replace("_MAC", "") for n, v in current.items() if v == mac), "UNKNOWN - a new board")
        print(f"  {pretty(mac)}   {role:28} {desc}")

    for name, want in (("HOPPER_MAC", args.set_hopper), ("GROUND_MAC", args.set_ground)):
        if not want:
            continue
        if want is True:
            if len(boards) != 1:
                sys.exit(f"\nerror: {len(boards)} boards connected; plug in only the one you mean, "
                         f"or pass its MAC explicitly")
            mac = boards[0][0]
        else:
            mac = want.upper().replace(":", "").replace("-", "")
            if not re.fullmatch(r"[0-9A-F]{12}", mac):
                sys.exit(f"\nerror: {want!r} is not a 12-hex-digit MAC")
        if current[name] == mac:
            print(f"\n{name} is already {pretty(mac)}, nothing to do")
            continue
        print(f"\nSetting {name}: {pretty(current[name]) if current[name] else 'unset'} -> {pretty(mac)}")
        set_firmware_mac(name, mac)
        print("  (previous contents saved as protocol.h.bak)")
        print("\nNow reflash BOTH boards - each only talks to the MAC compiled into it.")


if __name__ == "__main__":
    main()
