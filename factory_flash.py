#!/usr/bin/env python3
"""Factory-flash a harness box (XIAO RP2350) from a Windows or Linux PC over USB.

Writes the A/B partition table and the first firmware image. After this, field
updates go over CAN-FD (tools/harness_box.py ota); the box is never on USB in a car.

Steps (the XIAO must be in BOOTSEL: hold BOOT while plugging in USB, or tap RESET
while holding BOOT):
  1. picotool partition create partition_table.json -> pt.uf2
  2. picotool load pt.uf2, then reboot back into BOOTSEL so the table is active
  3. picotool load -x pico_flexray.uf2  (goes into partition A; -x does a
     flash-update boot, which an unconfirmed TBYB image needs)
  4. optionally (--console PORT, needs pyserial) watch the USB console until the
     image confirms itself ("TBYB: explicit buy -> 0")

Usage:
  python tools/factory_flash.py --uf2 build/pico_flexray.uf2 [--picotool PATH] [--console COM5]
"""
from __future__ import annotations

import argparse
import os
import shutil
import subprocess
import sys
import tempfile
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def find_picotool(explicit: str | None) -> str:
  if explicit:
    return explicit
  p = shutil.which("picotool")
  if p:
    return p
  home = os.path.expanduser("~/.pico-sdk/picotool")
  if os.path.isdir(home):
    for ver in sorted(os.listdir(home), reverse=True):
      for name in ("picotool.exe", "picotool"):
        cand = os.path.join(home, ver, "picotool", name)
        if os.path.exists(cand):
          return cand
  sys.exit("picotool not found; pass --picotool")


def run(cmd: list[str]) -> None:
  print("+", " ".join(cmd))
  subprocess.run(cmd, check=True)


def wait_for_bootsel(picotool: str, timeout: float = 15) -> None:
  deadline = time.monotonic() + timeout
  while time.monotonic() < deadline:
    # "info -d" (device info only): plain "info" also parses the flash contents and
    # exits non-zero (picotool 2.2.0-a4: "vector::reserve") while a partition is
    # still empty, i.e. exactly right after the partition table is written.
    if subprocess.run([picotool, "info", "-d"], capture_output=True).returncode == 0:
      return
    time.sleep(0.5)
  sys.exit("device did not come back in BOOTSEL mode")


def watch_console(port: str, timeout: float) -> bool:
  try:
    import serial  # type: ignore
  except ImportError:
    print("pyserial not installed; skipping console check")
    return True
  deadline = time.monotonic() + timeout
  while time.monotonic() < deadline:
    try:
      with serial.Serial(port, 115200, timeout=0.5) as s:
        while time.monotonic() < deadline:
          line = s.readline().decode(errors="replace").strip()
          if line:
            print("  |", line)
          if "TBYB: explicit buy -> 0" in line:
            return True
          if line.startswith("Box:") and "buy_pending=0" in line:
            return True
    except Exception:  # port not enumerated yet
      time.sleep(0.5)
  return False


def main() -> int:
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("--uf2", required=True, help="firmware UF2 (build/pico_flexray.uf2)")
  ap.add_argument("--partition-table", default=os.path.join(ROOT, "partition_table.json"))
  ap.add_argument("--picotool")
  ap.add_argument("--console", help="USB CDC console port of the box (e.g. COM5, /dev/ttyACM0)")
  args = ap.parse_args()

  picotool = find_picotool(args.picotool)
  wait_for_bootsel(picotool, timeout=5)

  with tempfile.TemporaryDirectory() as tmp:
    pt_uf2 = os.path.join(tmp, "pt.uf2")
    run([picotool, "partition", "create", args.partition_table, pt_uf2])
    run([picotool, "load", pt_uf2])
    run([picotool, "reboot", "-u"])
    time.sleep(1.0)
    wait_for_bootsel(picotool)
    run([picotool, "partition", "info"])
    run([picotool, "load", "-v", "-x", args.uf2])

  if args.console:
    print("waiting for the image to confirm itself (TBYB buy, ~3 s after boot)...")
    if not watch_console(args.console, timeout=20):
      print("FAILED: did not see the image confirm itself. If the box is not running, the")
      print("flash-update boot did not happen: copy the UF2 onto the RP2350 BOOTSEL drive instead.")
      return 1
    print("OK: image confirmed")
  print("done. The box boots in bypass after this (non-power-on reset); power-cycle it to")
  print("check the normal power-on path (self-check -> MITM).")
  return 0


if __name__ == "__main__":
  sys.exit(main())
