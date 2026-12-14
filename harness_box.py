#!/usr/bin/env python3
"""Talk to the Polestar harness box over CAN-FD through a panda (bus 1).

Runs on the comma 4 itself (stop openpilot first so pandad releases the panda) or
on a PC with a red/tres panda wired to the box's J1 B10/B11 pair. Uses panda's
allOutput safety mode, which needs a debug-capable panda firmware.

  harness_box.py sniff [--seconds N]        decode heartbeats + count forwarded traffic
  harness_box.py status                     STATUS pages 0 and 1
  harness_box.py mitm | bypass              ENTER_MITM / ENTER_BYPASS
  harness_box.py injector on|off
  harness_box.py subscribe all|none|ID[:MASK:BASE] ...
  harness_box.py rate 2m|5m                 data-rate handshake (box first, then panda)
  harness_box.py reboot
  harness_box.py log [--verbose] [--seconds N]   stream the box's console log (dev/test only)
  harness_box.py inventory [vehicle|ecu|bypass ...]   frame IDs the box has received, with their cycles
  harness_box.py ota build/pico_flexray.bin --version X.Y.Z

--obd on routes panda bus 1 to the harness's OBD/CAN3 pins, where the rev1 box's link is (needed on a comma 4
with a rev1 box); --obd auto listens on the normal pins first and switches if no heartbeat shows up.
--safety selects the panda safety mode (default allOutput).

Protocol: docs/canfd_protocol.md. Wire helpers: harness_box_protocol.py.
"""
from __future__ import annotations

import argparse
import hashlib
import os
import sys
import threading
import time
from collections import Counter

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import harness_box_protocol as P  # noqa: E402

SAFETY_ALL_OUTPUT = 17   # CarParams.SafetyModel.allOutput


class Box:
  def __init__(self, data_rate_kbps: int = 2000, safety: int = SAFETY_ALL_OUTPUT, obd: str = "off"):
    from panda import Panda  # imported lazily so --help works without panda installed
    self.p = Panda()
    # With the car off, pandad leaves the panda in power save, and every CAN re-init (speed changes below) turns
    # the transceivers back off, which silently kills bus 1.
    self.p.set_power_save(0)
    self.p.set_safety_mode(safety)
    self.p.set_obd(obd == "on")
    self.p.set_can_speed_kbps(P.BUS, 500)
    self.p.set_can_data_speed_kbps(P.BUS, data_rate_kbps)
    self.p.can_clear(0xFFFF)
    self._seq = 0
    self._lock = threading.Lock()
    self._hb_stop = threading.Event()
    self._hb_thread: threading.Thread | None = None
    if obd == "auto" and self.wait_heartbeat(1.5) is None:
      # The box heartbeats at 10 Hz while it hasn't heard a comma, so 1.5 s of silence means wrong pins (or no box)
      self.p.set_obd(True)
      self.p.can_clear(0xFFFF)
      if self.wait_heartbeat(1.5) is not None:
        print("box found on the OBD/CAN3 pins (rev1 harness box)")

  # --- low level ---
  def send(self, can_id: int, data: bytes, fd: bool = True) -> None:
    with self._lock:
      self.p.can_send(can_id, P.pad_to_canfd_len(data), P.BUS, fd=fd)

  def recv(self):
    with self._lock:
      msgs = self.p.can_recv()
    return [(addr, bytes(dat)) for addr, dat, bus in msgs if bus == P.BUS]

  def wait_for(self, can_id: int, timeout: float, predicate=lambda d: True) -> bytes | None:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
      for addr, dat in self.recv():
        if addr == can_id and predicate(dat):
          return dat
      time.sleep(0.002)
    return None

  # --- host heartbeat (keeps the box's injection host-liveness check happy and
  # marks the comma as present, which also gates TBYB buy after an OTA) ---
  def start_host_heartbeat(self, period: float = 0.1) -> None:
    def run():
      n = 0
      while not self._hb_stop.is_set():
        # 12 bytes: sent as CAN-FD with BRS, so it also confirms a data-rate switch.
        self.send(P.CANID_HOST_HEARTBEAT, bytes([n & 0xFF]) + bytes(11))
        n += 1
        self._hb_stop.wait(period)
    self._hb_thread = threading.Thread(target=run, daemon=True)
    self._hb_thread.start()

  def stop_host_heartbeat(self) -> None:
    self._hb_stop.set()
    if self._hb_thread:
      self._hb_thread.join()

  # --- commands ---
  def cmd(self, cmd: int, args: bytes = b"", timeout: float = 0.5) -> P.CmdAck | None:
    self._seq = (self._seq + 1) & 0xFF
    seq = self._seq
    for _ in range(3):
      self.send(P.CANID_CMD, P.build_cmd(cmd, seq, args))
      dat = self.wait_for(P.CANID_CMD_ACK, timeout, lambda d: len(d) >= 3 and d[0] == cmd and d[1] == seq)
      if dat is not None:
        return P.decode_cmd_ack(dat)
    return None

  def status(self, page: int) -> dict | None:
    # The box queues the STATUS frame ahead of the CMD_ACK, so wait for STATUS
    # directly rather than going through cmd() (which would discard it).
    for _ in range(3):
      self._seq = (self._seq + 1) & 0xFF
      self.send(P.CANID_CMD, P.build_cmd(P.CMD_GET_STATUS, self._seq, bytes([page])))
      dat = self.wait_for(P.CANID_STATUS, 0.5, lambda d: len(d) == 64 and d[0] == page)
      if dat:
        return P.decode_status(dat)
    return None

  def inventory(self, source: int) -> tuple[list[P.InventoryEntry], int, bool] | None:
    """All entries for one source, paging by next_start_id: (entries, total, table_full)."""
    entries: list[P.InventoryEntry] = []
    full = False
    start = 0
    for _ in range(100):
      self._seq = (self._seq + 1) & 0xFF
      seq = self._seq
      self.send(P.CANID_CMD, P.build_cmd(P.CMD_GET_INVENTORY, seq, P.build_get_inventory(source, start)))
      page: list[P.InventoryEntry] = []
      ack = None
      deadline = time.monotonic() + 1.0
      while ack is None and time.monotonic() < deadline:
        for addr, dat in self.recv():
          if addr == P.CANID_INVENTORY:
            inv = P.decode_inventory(dat)
            if inv and inv[0] == source:
              page += inv[2]
              full |= bool(inv[1] & P.INVENTORY_FLAG_TABLE_FULL)
          elif addr == P.CANID_CMD_ACK and len(dat) >= 3 and dat[0] == P.CMD_GET_INVENTORY and dat[1] == seq:
            ack = P.decode_cmd_ack(dat)
        time.sleep(0.002)
      if ack is None or ack.status != 0:
        print(f"GET_INVENTORY @{start}: {ack.status_name if ack else 'no reply'}")
        return None
      nxt = P.decode_inventory_ack(ack.reply)
      if nxt is None:
        return None
      entries += page
      start, total = nxt
      if start == 0:
        return entries, total, full
    return None

  def wait_heartbeat(self, timeout: float = 2.5) -> P.Heartbeat | None:
    dat = self.wait_for(P.CANID_HEARTBEAT, timeout, lambda d: P.decode_heartbeat(d) is not None)
    return P.decode_heartbeat(dat) if dat else None


def print_ack(name: str, ack: P.CmdAck | None) -> int:
  if ack is None:
    print(f"{name}: no reply")
    return 1
  extra = f" reply={ack.reply.hex()}" if ack.reply else ""
  print(f"{name}: {ack.status_name}{extra}")
  return 0 if ack.status == 0 else 1


def cmd_sniff(box: Box, seconds: float) -> int:
  counts: Counter = Counter()
  reasm = P.SegmentReassembler()
  end = time.monotonic() + seconds
  last_print = 0.0
  while time.monotonic() < end:
    for addr, dat in box.recv():
      if addr == P.CANID_HEARTBEAT:
        hb = P.decode_heartbeat(dat)
        print(f"HEARTBEAT {hb}" if hb else f"HEARTBEAT (bad CRC) {dat.hex()}")
      else:
        f = P.decode_fwd_canid(addr)
        if f is None:
          continue
        tag, src, fid, cyc = f
        if tag == P.FWD_TAG_SEGMENTED and reasm.feed(src, fid, cyc, dat) is None:
          continue
        counts[(P.FWD_SRC_NAMES[src], fid)] += 1
    if time.monotonic() - last_print > 5 and counts:
      last_print = time.monotonic()
      top = ", ".join(f"{s}:0x{fid:03x}={n}" for (s, fid), n in counts.most_common(12))
      print(f"forwarded frames (top): {top}  [{sum(counts.values())} total, {len(counts)} ids]")
    time.sleep(0.001)
  return 0


def cmd_rate(box: Box, rate: str) -> int:
  code = P.DATA_RATE_CODES[rate]
  ack = box.cmd(P.CMD_SET_DATA_RATE, bytes([code]))
  if print_ack("SET_DATA_RATE", ack):
    return 1
  # The box switches right after acking; follow it, then prove the new rate with
  # BRS frames (the host heartbeat) within its 3 s confirmation window.
  box.p.set_can_data_speed_kbps(P.BUS, P.DATA_RATE_KBPS[code])
  box.start_host_heartbeat()
  time.sleep(0.5)
  hb = box.wait_heartbeat()
  box.stop_host_heartbeat()
  if hb is None or hb.data_rate_code != code:
    print(f"heartbeat after switch: {hb}")
    print("rate switch NOT confirmed (box falls back to 2M by itself after 3 s)")
    return 1
  print(f"data rate now {rate.upper()} on both sides")
  return 0


def cmd_ota(box: Box, path: str, version: tuple[int, int, int]) -> int:
  image = open(path, "rb").read()
  sha = hashlib.sha256(image).digest()
  print(f"image {path}: {len(image)} bytes, sha256 {sha.hex()}, version {version}")

  hb = box.wait_heartbeat()
  if hb is None:
    print("no heartbeat from the box")
    return 1
  print(f"box is running {hb.fw_version}, tbyb_pending={hb.tbyb_pending}")

  box.start_host_heartbeat()
  try:
    box.send(P.CANID_OTA_CTRL, P.build_ota_begin(len(image), sha, version))
    dat = box.wait_for(P.CANID_OTA_ACK, 3.0, lambda d: d[0] == P.OTA_ACK_BEGIN)
    ack = P.decode_ota_ack(dat) if dat else None
    if ack is None or ack.status != 0:
      print(f"BEGIN failed: {ack.status_name if ack else 'no reply'}")
      return 1

    frames = P.ota_data_frames(image)
    t0 = time.monotonic()
    sector_starts = sorted({off - off % P.OTA_SECTOR_SIZE for off, _ in frames})
    for s in sector_starts:
      expect = min(s + P.OTA_SECTOR_SIZE, len(image))
      sector_frames = [f for f in frames if s <= f[0] < expect]
      for attempt in range(5):
        for _, payload in sector_frames:
          box.send(P.CANID_OTA_DATA, payload)
        dat = box.wait_for(P.CANID_OTA_ACK, 2.0, lambda d: d[0] == P.OTA_ACK_PROGRESS)
        ack = P.decode_ota_ack(dat) if dat else None
        if ack and ack.status == 0 and ack.next_offset == expect:
          break
        if ack and ack.status not in (0, 9):   # anything but OUT_OF_ORDER is fatal
          print(f"\nsector @{s:#x} failed: {ack.status_name}")
          return 1
      else:
        print(f"\nsector @{s:#x}: no progress after retries")
        box.send(P.CANID_OTA_CTRL, bytes([P.OTA_OP_ABORT]))
        return 1
      print(f"\r{expect}/{len(image)} bytes", end="", flush=True)
    print(f"\ntransferred in {time.monotonic() - t0:.1f} s")

    box.send(P.CANID_OTA_CTRL, bytes([P.OTA_OP_COMMIT]))
    dat = box.wait_for(P.CANID_OTA_ACK, 5.0, lambda d: d[0] == P.OTA_ACK_COMMIT)
    ack = P.decode_ota_ack(dat) if dat else None
    if ack is None or ack.status != 0:
      print(f"COMMIT failed: {ack.status_name if ack else 'no reply'}")
      return 1
    print("committed; box is rebooting into the new image")

    # Keep the host heartbeat running: the new image only confirms itself (TBYB
    # buy) after hearing from the comma; otherwise it rolls back in ~16 s.
    deadline = time.monotonic() + 25
    while time.monotonic() < deadline:
      hb = box.wait_heartbeat(1.5)
      if hb and hb.fw_version == version and not hb.tbyb_pending:
        print(f"update confirmed: running {hb.fw_version} (box stays in bypass until 'mitm')")
        return 0
      if hb:
        print(f"  heartbeat: version {hb.fw_version} tbyb_pending={hb.tbyb_pending}")
    print("update NOT confirmed (rolled back or no heartbeat)")
    return 1
  finally:
    box.stop_host_heartbeat()


def cmd_log(box: Box, verbose: bool, seconds: float) -> int:
  level = P.LOG_LEVEL_VERBOSE if verbose else P.LOG_LEVEL_NORMAL
  # The box turns streaming off by itself if it stops hearing from us.
  box.start_host_heartbeat()
  try:
    if print_ack("SET_LOG", box.cmd(P.CMD_SET_LOG, bytes([level]))):
      return 1
    reasm = P.LogReassembler()
    end = time.monotonic() + seconds if seconds > 0 else float("inf")
    try:
      while time.monotonic() < end:
        for addr, dat in box.recv():
          if addr == P.CANID_LOG:
            sys.stdout.write(reasm.feed(dat))
            sys.stdout.flush()
        time.sleep(0.002)
    except KeyboardInterrupt:
      pass
    print()
    return print_ack("SET_LOG off", box.cmd(P.CMD_SET_LOG, bytes([P.LOG_LEVEL_OFF])))
  finally:
    box.stop_host_heartbeat()


def cmd_inventory(box: Box, sources: list[str]) -> int:
  rc = 0
  for name in sources or ["vehicle", "ecu", "bypass"]:
    res = box.inventory(P.INVENTORY_SOURCES[name])
    if res is None:
      rc = 1
      continue
    entries, total, full = res
    note = " (table full: more IDs exist than the box tracks)" if full else ""
    missing = f", but only {len(entries)} received" if len(entries) != total else ""
    print(f"{name}: {total} frame IDs{missing}{note}")
    for e in entries:
      flag = " length changed" if e.length_changed else ""
      print(f"  {e.frame_id:4d} (0x{e.frame_id:03x})  {e.len_words * 2:3d} B  data {P.cycles_str(e.data_cycles):<10s}"
            f"  null {P.cycles_str(e.null_cycles)}{flag}")
  return rc


def parse_version(s: str) -> tuple[int, int, int]:
  parts = tuple(int(x) for x in s.split("."))
  if len(parts) != 3:
    raise argparse.ArgumentTypeError("version must be X.Y.Z")
  return parts  # type: ignore[return-value]


def main() -> int:
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("--data-rate", choices=["2m", "5m"], default="2m",
                  help="panda data rate to start with (must match the box)")
  ap.add_argument("--obd", choices=["off", "on", "auto"], default="off",
                  help="route panda bus 1 to the OBD/CAN3 pins (rev1 box on a comma 4); auto = only if needed")
  ap.add_argument("--safety", type=int, default=SAFETY_ALL_OUTPUT, help="panda safety mode number")
  sub = ap.add_subparsers(dest="cmd", required=True)
  s = sub.add_parser("sniff"); s.add_argument("--seconds", type=float, default=30)
  sub.add_parser("status")
  sub.add_parser("mitm")
  sub.add_parser("bypass")
  s = sub.add_parser("injector"); s.add_argument("state", choices=["on", "off"])
  s = sub.add_parser("subscribe"); s.add_argument("what", nargs="+")
  s = sub.add_parser("rate"); s.add_argument("rate", choices=["2m", "5m"])
  sub.add_parser("reboot")
  s = sub.add_parser("log"); s.add_argument("--verbose", action="store_true")
  s.add_argument("--seconds", type=float, default=0, help="0 = until Ctrl-C")
  s = sub.add_parser("ota"); s.add_argument("image"); s.add_argument("--version", type=parse_version, required=True)
  s = sub.add_parser("inventory"); s.add_argument("sources", nargs="*", help="vehicle, ecu and/or bypass (default: all)")
  args = ap.parse_args()
  if args.cmd == "inventory" and any(s not in P.INVENTORY_SOURCES for s in args.sources):
    ap.error("inventory sources: vehicle, ecu, bypass")

  box = Box(data_rate_kbps=P.DATA_RATE_KBPS[P.DATA_RATE_CODES[args.data_rate]], safety=args.safety, obd=args.obd)

  if args.cmd == "sniff":
    return cmd_sniff(box, args.seconds)
  if args.cmd == "status":
    for page in (0, 1):
      st = box.status(page)
      print(st if st else f"page {page}: no reply")
    return 0
  if args.cmd == "mitm":
    return print_ack("ENTER_MITM", box.cmd(P.CMD_ENTER_MITM))
  if args.cmd == "bypass":
    return print_ack("ENTER_BYPASS", box.cmd(P.CMD_ENTER_BYPASS))
  if args.cmd == "injector":
    box.start_host_heartbeat()
    time.sleep(0.2)
    rc = print_ack("INJECTOR_ENABLE", box.cmd(P.CMD_INJECTOR_ENABLE, bytes([args.state == "on"])))
    if args.state == "on" and rc == 0:
      print("injector stays armed while this tool keeps sending HOST_HEARTBEAT; Ctrl-C to stop")
      try:
        while True:
          time.sleep(1)
      except KeyboardInterrupt:
        pass
    box.stop_host_heartbeat()
    return rc
  if args.cmd == "subscribe":
    if args.what == ["all"]:
      return print_ack("SUBSCRIBE", box.cmd(P.CMD_SUBSCRIBE, P.build_subscribe(P.SUB_MODE_ALL)))
    if args.what == ["none"]:
      return print_ack("SUBSCRIBE", box.cmd(P.CMD_SUBSCRIBE, P.build_subscribe(P.SUB_MODE_NONE)))
    entries = []
    for w in args.what:
      parts = [int(x, 0) for x in w.split(":")]
      entries.append((parts[0], parts[1] if len(parts) > 1 else 0, parts[2] if len(parts) > 2 else 0))
    rc = 0
    for i in range(0, len(entries), 14):
      mode = P.SUB_MODE_LIST_REPLACE if i == 0 else P.SUB_MODE_LIST_APPEND
      rc |= print_ack("SUBSCRIBE", box.cmd(P.CMD_SUBSCRIBE, P.build_subscribe(mode, entries[i:i + 14])))
    return rc
  if args.cmd == "rate":
    return cmd_rate(box, args.rate)
  if args.cmd == "reboot":
    return print_ack("REBOOT", box.cmd(P.CMD_REBOOT, bytes([0x5A])))
  if args.cmd == "log":
    return cmd_log(box, args.verbose, args.seconds)
  if args.cmd == "ota":
    return cmd_ota(box, args.image, args.version)
  if args.cmd == "inventory":
    return cmd_inventory(box, args.sources)
  return 1


if __name__ == "__main__":
  sys.exit(main())
