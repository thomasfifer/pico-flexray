#!/usr/bin/env python3
"""
Convert a .frlog (tools/flexray_usb_logger.py) into an openpilot route that cabana opens offline.

  PYTHONPATH=<openpilot checkout>[:<its opendbc_repo>:<its msgq_repo>] python3 frlog_to_rlog.py FILE.frlog OUT_DIR
  tools/cabana/cabana --data_dir OUT_DIR "<route name printed by this script>"

Layout matches the cabana-flexray fork's live panda stream and earlier FlexRay routes: every FlexRay frame becomes a
CAN message with address = frame ID, src = side (1 = ECU side / FR1 / J3, 2 = vehicle side / FR2 / J4), and
data = [cycle_count] + payload, so DBCs use byte 0 as the cycle multiplexer. Null frames are left out (their payload
carries no data). Times come from the FlexRay cycle counter (5.000 ms per cycle); frames are batched into one `can`
event per 4 cycles (20 ms), and the route is split into 60 s segments (<route>--0, --1, ...).
"""
import os
import sys
from datetime import datetime

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from flexray_usb_logger import iter_chunks, iter_frames  # noqa: E402

CYCLE_NS = 5_000_000
BATCH_CYCLES = 4
SEGMENT_S = 60
BASE_NS = 1_000_000_000


def main():
  if len(sys.argv) != 3:
    sys.exit(__doc__)
  src_path, out_dir = sys.argv[1], sys.argv[2]
  from openpilot.cereal import log  # needs an openpilot checkout on PYTHONPATH

  start_wall_ns = next(iter_chunks(src_path))[0]
  route = datetime.fromtimestamp(start_wall_ns / 1e9).strftime("%Y-%m-%d--%H-%M-%S")

  seg, seg_file = -1, None
  batch, batch_cycle = [], None
  n_cycles, last_cyc = 0, None
  total = 0

  def flush():
    nonlocal batch
    if not batch:
      return
    ev = log.Event.new_message()
    ev.logMonoTime = BASE_NS + batch_cycle * CYCLE_NS
    ev.valid = True
    can = ev.init('can', len(batch))
    for i, (fid, src, dat) in enumerate(batch):
      can[i].address = fid
      can[i].src = src
      can[i].dat = dat
    seg_file.write(ev.to_bytes())
    batch = []

  def open_segment(n):
    nonlocal seg_file
    if seg_file:
      seg_file.close()
    d = os.path.join(out_dir, f"{route}--{n}")
    os.makedirs(d, exist_ok=True)
    seg_file = open(os.path.join(d, "rlog"), "wb")

  for _t, src, ind, fid, _plw, _hcrc, cyc, payload, _fcrc in iter_frames(src_path):
    if last_cyc is not None and cyc != last_cyc:
      n_cycles += ((cyc - last_cyc) % 64) or 64
    last_cyc = cyc
    this_batch = n_cycles - n_cycles % BATCH_CYCLES
    if batch_cycle is None or this_batch != batch_cycle:
      if seg_file:
        flush()
      batch_cycle = this_batch
      want_seg = (batch_cycle * CYCLE_NS) // (SEGMENT_S * 1_000_000_000)
      if want_seg != seg:
        seg = want_seg
        open_segment(seg)
    if ((ind >> 2) & 1) == 0:
      continue  # null frame
    batch.append((fid, src, bytes([cyc]) + bytes(payload)))
    total += 1
  if seg_file:
    flush()
    seg_file.close()
  print(f"{total} frames, {seg + 1} segment(s), {n_cycles * CYCLE_NS / 1e9:.1f} s")
  print(f'route: "{route}"  (cabana --data_dir {out_dir} "{route}")')


if __name__ == "__main__":
  main()
